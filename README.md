[![Release](https://img.shields.io/github/v/release/liblaser/liblaser)](https://github.com/liblaser/liblaser/releases/latest)
[![Build: Meson](https://img.shields.io/badge/build-Meson-informational?logo=meson)](https://mesonbuild.com)
<img src="https://img.shields.io/badge/platforms-Android-lightgrey" />
[![CI](https://img.shields.io/github/actions/workflow/status/liblaser/liblaser/ci.yml?branch=master&label=CI)](https://github.com/liblaser/liblaser/actions/workflows/ci.yml)

# LASER — Library for Accessing SCSI External Readers

## 1. Goal

Let VLC for Android — and [Laser Media Player](https://github.com/liblaser/LaserMediaPlayer),
a standalone player built on libVLC — play optical discs — CD-Audio, Video CD,
DVD-Video, DVD-Audio and Blu-ray, and the files of a burned data disc — from a USB
drive attached to the phone or Smart TV Box, on unrooted stock Android, and on
**any hardware that conforms to the applicable standards** rather than on a list
of blessed models.

Android grants userspace access to a USB device as a file descriptor obtained
through `UsbManager`. There is no block device, no mount point, and no
`/dev/sr0`: everything VLC's optical stack normally relies on is absent. The
work is therefore to give that stack a path to a drive it can only reach by
sending [SCSI](#6-acronyms) command blocks over USB bulk endpoints itself.

## 2. Approach

Four decisions shape everything else.

**The fd is the token.** The descriptor Kotlin obtains from
`UsbDeviceConnection.getFileDescriptor()` is carried, as a decimal number
inside an [MRL](#6-acronyms), all the way down to the transport, where it identifies the
device in a small registry. No parallel handle type, no registration call from
the Java side, no lifecycle to keep in sync. It stays an ordinary argument the
whole way down: each library between the MRL and the transport takes it as the
target of its open call, so nothing carries it out of band. The cost is that the token is
meaningful only within one process and one connection, which makes a
laser MRL a *session-scoped* name: it may never enter a persistent store,
and the connection behind it needs an owner that outlives the screen that
opened it.

**One shared contrib, not per-module code.** `liblaser` owns the
device registry (`registry.c`), the USB interface and endpoint discovery
(`usb.c`), the Mass Storage Bulk-Only transport (`bot.c`), the SCSI command
layer (`scsi.c`, with `ready.c`, `read.c` and `medium.c` beside it), the
identification of the disc in the drive (`disc.c`) and a data disc's folders
and files (`fs.c`) — one file per concern.
The VLC access module, libdvdcss, libdvdread/libdvdnav and the CD-Audio module
all reach the drive through it. Retry policy, [LUN](#6-acronyms) selection, sense-code
interpretation, error semantics and the record of the blocks a disc will not
give exist once. libbluray is the one consumer
that needs none of it: it reads through the access module's stream.

**Standards as the specification, hardware as the test.** Where a device could
differ, the code follows what the specification prescribes and degrades
predictably when a device does not — rather than special-casing the drive on
the desk. Interface and endpoints are resolved from the configuration
descriptor instead of assuming interface 0; `GET MAX LUN` stalling is treated
as the class specification says it must be; transfer size is negotiated
downwards at runtime instead of being fixed at a value safe for the worst
bridge. The deviations met so far — a status phase stalled before every CSW,
a status sent in place of the data, data left queued by the drive's previous
owner — are handled generically, as Linux's usb-storage handles them, and
logged once. Per-device workarounds remain possible — every log line carries
`vid:pid:bcd` — but none has been needed so far.

**VLC's architecture is the frame, not an obstacle.** Everything here is an
ordinary module with a capability and a shortcut, selected by an ordinary MRL
and built by the existing contrib and build machinery. Nothing
short-circuits libVLC to reach the Java side: **the VLC for Android
integration adds no new JNI call at all.** Laser Media Player, a standalone
application, is the exception: it polls the drive for media changes through
liblaser directly, from its own JNI file. The constraint is load-bearing — the fd travels inside an MRL
because an MRL is a string libVLC already carries end to end, and the
connection's lifetime is reconciled from events libVLC already emits. It
also decides what does *not* get written: where a behaviour is missing it is
added in the shape VLC already uses, in the module that owns it, rather than
routed around from outside — hence the small, local patches to `cdda.c`,
`dvdread.c`, `libdvdcss`, `libdvdread` and `libdvdnav`.

## 3. Architecture

### Global architecture

```
        Kotlin (VLC-Android or Laser Media Player)  —  opens the drive, owns the fd
          │
          │   the fd travels inside the MRL
          v
        libVLC  —  standard MRL and module loading
          │
          ├─────────────────────┬─────────────────────┐
          v                     v                     v
  ┌────────────────┐   ┌──────────────────┐  ┌─────────────────┐
  │    access      │   │     demux        │  │  access_demux   │
  │    "laser"     │   │ dvd / dvdsimple  │  │     "cdda"      │
  │  "laser-dir"   │◄──│  dvda / bluray   │  │  access "vcd"   │
  │                │   │                  │  │    / "svcd"     │
  └────────────────┘   └──────────────────┘  └─────────────────┘
  lists the disc,      blocks: from the      raw CD sectors,
  reads its sectors,   access module         direct via cdrom.c
  a data disc's        CSS keys: below
  folders and files
          │                     │                     │
          └─────────────────────┴─────────────────────┘
                                v
          ┌───────────────────────────────────────────┐
          │             contrib liblaser              │
          │    token registry · Bulk-Only transport   │
          │   SCSI commands · retries · CSS session   │
          │            disc identification            │
          └───────────────────────────────────────────┘
```

The fd is carried as a decimal number inside the MRL, and which MRL decides
which of the three paths above is taken:

| MRL                                                                                      | Purpose                                                                                                                                                                                                                                                                                                  |
|------------------------------------------------------------------------------------------|----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `laser-dir://<fd>`                                                                       | Classification. A shortcut of its own, because a playback MRL reaches the access as `laser://<fd>` and the access cannot tell a listing from a byte stream by the location alone.                                                                                                                        |
| `laser/dvd://<fd>`, `laser/dvdsimple://<fd>`, `laser/dvda://<fd>`, `laser/bluray://<fd>` | Video and DVD-Audio playback. libVLC reads this as access `laser` plus a demuxer name. A DVD-Video is offered under two of them — with menus and without — and a universal disc under `dvda` and `dvd`, one per zone, told apart by their icon alone.                                                    |
| `cdda://laser/<fd>`, `vcd://laser/<fd>`, `svcd://laser/<fd>`                             | CD-Audio, Video CD and Super Video CD, read as raw CD sectors: the drive is the URI's *authority*, and `cdda` or `vcd` reaches the contrib through `cdrom.c`. CD-Audio expands into one MRL per track, `…/Track%20NN`. A Video CD is video yet takes this path: the sector decides.                      |
| `laser-dir://<fd>/<path>`                                                                | A data disc's folder — `laser-dir://<fd>/`, its root, is the row classification lists for the disc. Listed through `fs.c`: its folders as `laser-dir://` items, its files as `laser://` items, each with its size in bytes, as the `size` stat and as the extra metadata `laser-size`, which libvlcjni can read. The path's components are URI-encoded one by one. |
| `laser://<fd>/<path>`                                                                    | A data disc's file, a byte stream read where `fs.c` says its blocks lie, by whichever demuxer takes it — a disc image among them. A subtitle or audio file beside a video is added to it under this MRL, as a slave.                                                                                    |


### Inside the contrib

```
  consumers, out of tree:  VLC access "laser" · cdrom.c · libdvdcss
                              │  entering at disc.c, the SCSI
                              v  layer or registry.c - see below
 ┌────────────────┐   ┌────────────────┐
 │   registry.c   │   │ disc.c · fs.c  │  what is in the drive:
 │                │   └────────────────┘  profile, TOC, ISO9660, UDF;
 │  tokens and    │           │           a data disc's folders, files
 │  claims, CSS   │           v
 │  session,      │   ┌────────────────┐
 │  log sink      ├───┤ read.c         │  chunked reads, bad blocks
 │                │   │ medium.c       │  media poll, tray, region
 │  owns the      │   │ ready.c        │  LUN probe, spin-up wait
 │  entry every   │   ├────────────────┤
 │  box here      │   │     scsi.c     │  one CDB in, sense out:
 │  reads         │   └────────────────┘  retries
 │                │           │
 │                │           v
 │                │   ┌────────────────┐
 │                │   │     bot.c      │  one transaction:
 │                │   └────────────────┘  CBW → data → CSW
 │                │           │ reset only
 │                │           v
 │                │   ┌────────────────┐
 │                ├───┤     usb.c      │  endpoints; Mass Storage
 └────────────────┘   └────────────────┘  Reset
                              │
                              v
                       libusb (contrib/)
```

**Read downwards and the vocabulary changes once per box.** `disc.c` and
`fs.c` speak filesystems and know no [CDB](#6-acronyms); the SCSI layer speaks CDBs
and sense keys and knows no [CBW](#6-acronyms); `bot.c` speaks CBW, data, [CSW](#6-acronyms) 
and knows no sense code and no retry; `usb.c` speaks descriptors and endpoints
and never builds a command at all.

**The SCSI layer is four files around one primitive.** `scsi.c` holds what
every command needs — sense classification, the retry policy of
`laser_scsi_cdb()`, the abort check — and the three above it build on it:
`ready.c` brings a drive up (the LUN probe at registration, the tray unlock,
the bounded wait for the medium, again on `laser_token_settle()` — and once
more there for a drive still answering nothing when its wait ran out),
`read.c` cuts a read into transfers the bridge accepts, tells a stream from a
read that lands — after a seek, or on a stream left idle for 20 seconds,
which waits for the drive — and skips and remembers the stretches that do not
read, and `medium.c` answers about the disc in the tray: media poll, lock,
eject, capacity, DVD region. What they share and nothing else needs — the
sense codes, the commands below the retries — is in `scsi_internal.h`.

**A consumer can enter the stack at three different heights**, which is why
`laser.h` publishes read helpers and not just an identification call. The
access module enters at the top for classification and in the middle for
playback, taking sectors straight from `read.c`; `cdrom.c` enters in the middle
only, since a raw CD sector is a command and not a filesystem; libdvdcss enters
at `registry.c` for the session bracket — `laser_acquire()` then
`laser_css_session_begin()` in `dvdcss_open_common()`, unwound in both close
paths —
and at `scsi.c` for its key commands, every one of which goes through the
single `LaserSend()` wrapper in `ioctl.c`. Nothing enters at `bot.c` or below.

**Two libraries are deliberately absent.** libbluray
takes its blocks from the access module's stream and needs no token.
libaacs has no edge either, for a different reason: its Android
patch is `dirs_android.c` alone, which decides where `KEYDB.cfg` is read from
and where the key cache is written — a storage-location problem that exists on
Android whether or not a USB drive is involved, and one that touches no [MMC](#6-acronyms)
code. `aacs.c` is untouched and still opens a drive by *path*, through
`mmc_open()`, which is exactly what a `UsbDeviceConnection` fd cannot provide.
Giving it the treatment libdvdcss got would add the same two edges as
libdvdcss has — `registry.c` for a session bracket, `scsi.c` for the Volume ID
and the rest of the handshake — and that is the work §4 describes, not
something the drawing above is missing.

**The filesystems are read by vendored code, and the UDF reader is
patched.** `disc.c` and `fs.c` read ISO 9660 themselves and UDF through
libudfread, vendored as released in `contrib/libudfread/` and given their own
SCSI-backed block input. libudfread was written for authored discs: a
DVD-Video's UDF 1.02, a BD-ROM's 2.50 and its metadata partition. A burned
disc may use what those never do: Windows writes UDF 2.01 on a rewritable
disc (DVD±RW, CD-RW, BD-RE) with a *sparable* partition — its defects remapped
through a sparing table — numbered 8192 rather than 0, and libudfread refused
both. `contrib/libudfread-patches/0001-…` makes it read them: the first
partition whatever its number, the sparable map as the data partition, a
block whose packet was moved read where the sparing table says, and deleted
files left out of a directory. Meson applies it to a copy of `udfread.c` in
the build directory, so the vendored tree stays upstream's, and the patch is
the form in which it can go upstream.

**`registry.c` is not a layer in that stack** — it sits beside it, and every
box reads the entry it owns. It is also the only thing that runs the stack out
of order: registration is not a separate public call but the first
`laser_acquire()` on an unknown token, which resolves the endpoints through
`usb.c`, resets the Bulk-Only state machine, then probes the logical unit and
waits for the medium through `ready.c`, skipping the two boxes in between. 
Everything after that goes down the stack normally.

**Two edges do not point downwards, and both are deliberate.** Every public
call looks its token up again in `registry.c` — `laser_pin()`, released when
the call returns — rather than holding the entry it was given, so that a
device torn down between two calls is discovered at the next one instead of
dereferenced; the teardown raises a cancellation that the calls in flight
check, and waits for their pins to go. And `bot.c` calls `laser_mass_storage_reset()` in
`usb.c` directly, for Reset Recovery: that request is a class request on the
interface rather than a command on the bulk pipes, so it belongs to the USB
layer, beside the registration and teardown that use it too. Note what that
arrow does *not* carry: `bot.c`'s bulk transfers go straight to libusb, so the
only thing crossing from `bot.c` into `usb.c` is the reset.

## 4. Remaining work

### Functional

- **AACS from the drive, for the discs a key database does not cover.**
  libbluray reaches the disc through the stream, but the AACS handshake needs
  MMC commands of its own — the Volume ID above all — which a stream cannot
  carry. Making those discs play means giving libaacs the treatment libdvdcss
  got: a device handle routed through the contrib, plus the equivalent of the
  CSS session exclusion.

- **UDF with a virtual allocation table.** Incremental writing on a
  write-once disc — a CD-R, DVD±R or BD-R written in Windows' "like a USB
  flash drive" mode, or by packet writing — leaves a UDF whose partition is
  *virtual*, mapped through a [VAT](#6-acronyms) at the end of the last track. libudfread
  does not read it: such a disc is "unrecognised". Supporting it is a
  libudfread patch of about the sparable one's size — find the VAT, then map
  the virtual blocks through it — for which UDFclient's code is a reference
  (§5). Discs burned in "mastered" mode, Windows' "with a CD/DVD player"
  included, do not need it.
- **A file whose packet was moved.** `fs.c` takes a file's run of blocks to
  be contiguous when its two ends are. On a sparable partition whose sparing
  table holds entries — a worn rewritable disc — a packet in the middle may
  lie elsewhere, and the run would read the old place. A disc whose table is
  empty, the usual case, is read right.

### Dormant

- **Layer break awareness.** `READ DVD STRUCTURE` format `00h` gives the layer
  break address and the [PTP](#6-acronyms)/[OTP](#6-acronyms) direction of a dual-layer disc. Aligning
  windows so they do not straddle it would avoid a mechanical seek per
  crossing. With the drive idle 95% of the time, this is theoretical.
- **Recovery of refusals recorded before a successful authentication.** A
  block refused as scrambled three times before CSS engaged is answered
  without the drive until the disc changes, or until the drive reports no key
  (`LASER_ERR_NO_KEY`). Forgetting the refused blocks once an authentication
  succeeds would close that gap. Rarely reachable in practice, since
  authentication happens during open.
- **Video CD in a later session.** The ISO9660 walk finds the PVD at sector 16
  of the first data track, whose start LBA comes from the table of contents
  already fetched, at no extra command; the extents in it are absolute, as
  multi-session mastering writes them. What is still out of reach is a filesystem living in a later
  *session* of a multi-session disc — format 0 of `READ TOC` reports tracks,
  not sessions, so finding the last session's first track needs format `01h`,
  a second command. Such a disc yields "unrecognised" rather than a wrong
  answer, which is the right failure.
- **Mixed-mode CD.** A disc whose track 1 is data and whose later tracks are
  audio is classified as "not audio", falls through every probe and is
  presented as a plain data disc. An Enhanced CD — audio first, data session
  last — is classified as audio, which is the useful answer. The correct
  handling of a true mixed-mode disc is ambiguous enough (play the audio
  tracks? mount the data track?) that guessing would be worse.

## 5. Reference documents

### Platform — how the descriptor arrives

- **Android USB host API** — `UsbManager`, permission intents,
  `UsbDeviceConnection.getFileDescriptor()`. The whole "fd is the token"
  design rests on what this returns and on who owns it.
  <https://developer.android.com/guide/topics/connectivity/usb/host>

### Transport — how to talk to the drive

- **USB Mass Storage Class — Bulk-Only Transport ([BBB](#6-acronyms)), rev 1.0** — CBW/CSW
  framing, the thirteen host/device data-transfer cases, stall recovery, Reset
  Recovery, Phase Error semantics. Governs `bot.c`, and the interface and
  endpoint discovery and Mass Storage Reset in `usb.c`.
  <https://www.usb.org/document-library/mass-storage-bulk-only-10>
  (PDF: <https://www.usb.org/sites/default/files/usbmassbulk_10.pdf>)
- **USB Mass Storage Class Specification Overview, rev 1.4** — subclass and
  protocol code assignments; what makes an interface the mass-storage one.
  <https://www.usb.org/sites/default/files/Mass_Storage_Specification_Overview_v1.4_2-19-2010.pdf>
- **[INCITS](#6-acronyms) [T10](#6-acronyms) MMC / [SPC](#6-acronyms) / [SBC](#6-acronyms)** — the SCSI command set itself: `READ(10)` and
  `READ CD`, `READ TOC`, `REPORT KEY` / `SEND KEY`, `READ DISC STRUCTURE`
  (`READ DVD STRUCTURE` in earlier editions, and the command that would carry
  a BD Volume ID), `GET CONFIGURATION`, `REQUEST SENSE`, and the sense key /
  [ASC](#6-acronyms) / [ASCQ](#6-acronyms) tables. Working drafts are freely downloadable; ratified INCITS
  editions are not, and the final draft matches the published text for our
  purposes. Pin a revision when citing: the project relies on MMC-3 or later.
  <https://www.t10.org/drafts.htm>
- **T10 ASC/ASCQ assignment list** — the authoritative sense-code table. Every
  sense code in this project has been checked against it, including the six
  distinct meanings under ASC `6Fh`.
  <https://www.t10.org/lists/asc-num.txt>

### Content protection

- **AACS — *Advanced Access Content System*, Common Cryptographic Elements**
  — the specification libaacs implements: Volume ID, Media Key Block, [VUK](#6-acronyms),
  and the fact that the Volume ID is obtained by an MMC command and not read
  from the filesystem, which is the whole reason a key database and a drive
  handshake are two separate paths (§4).
  <https://aacsla.com/specifications/>
- **Android storage** — scoped storage, primary shared storage, and
  `MANAGE_EXTERNAL_STORAGE`. What decides where a key database can live on a
  modern device, and why `dirs_android.c` resolves one root under four names.
  <https://developer.android.com/training/data-storage>

### Media — what comes back from the disc

- **ECMA-267, *120 mm DVD — Read-Only Disk*** (3rd ed., April 2001; ISO/IEC 16448)
  — physical format, sector layout, the Physical Format Information and
  Copyright Management Information returned by `READ DVD STRUCTURE`, PTP/OTP
  numbering and the layer break. Free.
  <https://ecma-international.org/publications-and-standards/standards/ecma-267/>
- **ECMA TR/71, *DVD Read-Only Disk — File System Specifications*** (Feb 1998)
  — the bridge between the physical layout and the file system: where logical
  sector 0 sits, where the Anchor Volume Descriptor Pointers are. Short and
  free.
  <https://ecma-international.org/publications-and-standards/technical-reports/ecma-tr-71/>
- **ECMA-167, *Volume and file structure … non-sequential recording*** (3rd ed.;
  ISO/IEC 13346) — the normative base for UDF. Free.
  <https://ecma-international.org/publications-and-standards/standards/ecma-167/>
- **[OSTA](#6-acronyms) UDF** — 1.02 is the profile a DVD-Video actually requires, in
  UDF/ISO 9660 bridge form, which is why an ECMA-119 (ISO 9660) structure is
  present on the same volume; a BD-ROM requires 2.50. Both are what libudfread
  implements, and libbluray reads a BD volume through it, on top of the access
  module's sector reads. A burned disc may use 1.50's additions too: the
  sparing table of a rewritable disc (2.2.9, 2.2.11, 2.2.12 in UDF 2.60),
  which the libudfread patch implements, and the VAT of a write-once disc
  written incrementally (2.2.10), which it does not.
  <https://www.osta.org/specs/>
- **UDFclient** — a userland implementation of all of UDF, VAT and sparing
  tables included, by the author of NetBSD's UDF. A program rather than a
  library, under the Clarified Artistic Licence: the reference to check a VAT
  reader against, not code to vendor.
  <https://www.13thmonkey.org/udfclient/>
- **ECMA-130** — the CD equivalent of ECMA-267, for the CD-Audio work, and the
  normative description of the CD sector modes a Video CD's payload uses. Free;
  the Red Book (IEC 60908) is not.
  <https://ecma-international.org/publications-and-standards/standards/ecma-130/>
- **ECMA-119, *Volume and File Structure of CD-ROM*** (ISO 9660) — the volume
  descriptor at sector 16, the `CD001` identifier, the directory record layout
  and the Volume Identifier field. This is what the Video CD probe in `disc.c`
  implements two levels of, and the reference to check its offsets against.
  Free.
  <https://ecma-international.org/publications-and-standards/standards/ecma-119/>
- **Video CD 2.0 ("White Book")** and **IEC 62107 (Super Video CD)** — the
  `/VCD` and `/SVCD` directory layouts, `INFO.VCD` / `INFO.SVD` and their
  signatures, and the Mode 2 Form 2 track structure. Neither is free, and
  neither was needed to build this: the identification agrees with what VLC's
  own `vcd` module reads, which is the check that actually matters. Listed for
  anyone extending beyond identification — the `ENTRIES` and `LOT` structures
  in particular are described nowhere else.

## 6. Acronyms

| Acronym      | Meaning |
| ------------ | ------- |
| AACS         | Advanced Access Content System. Blu-ray's content protection, implemented by libaacs. |
| ASC / ASCQ   | Additional Sense Code and its Qualifier. The two bytes that say what a SCSI command actually failed on; the sense key alone rarely does. |
| BBB          | Bulk/Bulk/Bulk. The USB Mass Storage specification's own name for Bulk-Only Transport, and the reason its protocol code is what it is. |
| BD-J         | Blu-ray Disc Java. Menus and applications written as Java programs (Xlets) stored on the disc, run by libbluray on a Java VM. |
| BOT          | Bulk-Only Transport. The USB Mass Storage transport this library speaks, and what `bot.c` is named after. |
| CBW / CSW    | Command Block Wrapper and Command Status Wrapper. The header that carries a CDB out and the trailer that reports what happened, one pair per transaction. |
| CDB          | Command Descriptor Block. The SCSI command itself, 6 to 16 bytes, riding inside a CBW. |
| CSS          | Content Scramble System. DVD-Video's protection. Nothing to do with stylesheets. |
| HDMV         | High Definition Movie mode. Blu-ray's command-based menus and navigation, interpreted by libbluray itself without Java. |
| JVM          | Java Virtual Machine. Here the desktop one libbluray loads from `libjvm.so`, which Android's ART is not. |
| LBA          | Logical Block Address. A sector number, counted from the start of the medium unless something says otherwise. |
| LUN          | Logical Unit Number. Which unit behind one USB device a command is addressed to; an optical drive is rarely LUN 0 on a multi-slot bridge. |
| MMC          | Multi-Media Commands. The SCSI command set for optical drives. Not MultiMediaCard, which is a different thing entirely. |
| MRL          | Media Resource Locator. VLC's URI-like string naming both what to open and which module opens it. |
| OSTA         | Optical Storage Technology Association. Publishes UDF. |
| PTP / OTP    | Parallel Track Path and Opposite Track Path. Which direction the second layer of a dual-layer DVD is read in. |
| PVD          | Primary Volume Descriptor. ISO9660's volume header, holding the root directory record, at sector 16 of the track carrying the filesystem. |
| SBC / SPC    | SCSI Block Commands and SCSI Primary Commands. The two command sets MMC sits on top of. |
| SCSI         | Small Computer System Interface. The command language, still spoken by every optical drive whatever it is plugged into. |
| T10 / INCITS | The technical committee that publishes the SCSI standards, and the body it belongs to. |
| TOC          | Table of Contents. A CD's track list, read with one command. Drives make one up for a DVD or a BD, so it says what a CD holds, not whether the medium is one. |
| UDF          | Universal Disk Format. The filesystem on every DVD and Blu-ray, and the one libdvdread actually reads; libudfread here, for classification and a data disc's files. |
| VAT          | Virtual Allocation Table. How UDF lets a write-once disc be written file by file: a table, rewritten at the end of the last track, mapping the volume's virtual blocks to where they were written. |
| VCD / SVCD   | Video CD and Super Video CD. MPEG-1 and MPEG-2 video on a CD, read through ISO9660. |
| VUK          | Volume Unique Key. The per-disc key AACS derives before anything can be decrypted. |
