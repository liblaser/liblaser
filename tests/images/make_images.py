#!/usr/bin/env python3
"""Writes the disc images of liblaser's identification test, test_identify,
and of its filesystem test, test_fs.

    make_images.py <output directory>

The images are committed beside this script, which is here to say what they
hold and to make them again: it is not run by the build. They are the least
a reader needs to find its way to the files an identification looks for -
no volume recognition sequence beyond its three descriptors, no integrity
descriptors, no space tables, no timestamps - laid out as the standards say
(ECMA-167 and UDF for the DVDs and the Blu-ray, ECMA-119 for the Video CDs),
by hand and with nothing but the standard library.

test_identify's:

    dvd-video.img      UDF 1.02; /VIDEO_TS/VIDEO_TS.IFO, and an empty
                       /AUDIO_TS as many pressed DVD-Videos carry
    dvd-audio.img      UDF 1.02; /AUDIO_TS/AUDIO_TS.IFO
    dvd-universal.img  UDF 1.02; both
    udf-data.img       UDF 1.02; a /VIDEO_TS/VIDEO_TS.IFO that is not one
    bd-video.img       UDF 2.50, its directories in a metadata partition as
                       on a Blu-ray; /BDMV/index.bdmv and three languages of
                       disc library metadata in /BDMV/META/DL
    vcd.iso            ISO 9660; /VCD/INFO.VCD
    svcd-track2.iso    ISO 9660 in a track starting at sector 75;
                       /SVCD/INFO.SVD

test_fs's, which reads the first ones too:

    udf-files.img      UDF 2.01, as packet writing records it on a DVD+RW,
                       a DVD-RAM or a BD-RE - random access, one plain
                       partition: folders with accented names, a file in one
                       extent, a file in two extents a packet apart, a file
                       recorded in its own entry, an empty file
    joliet.iso         ISO 9660 with a Joliet tree, as a burning program
                       writes a data CD: names in UCS-2 with ";1", a name
                       outside the Basic Multilingual Plane and one with a
                       lone surrogate, a hidden file, an associated file, a
                       file in two extents (multi-extent)
    iso9660.iso        ISO 9660 alone: "README.;1", a name with a byte
                       outside ASCII, a file with an extended attribute
                       record, a file in two extents
    multisession.iso   ISO 9660 and Joliet in two sessions, the second from
                       sector 100: its tree keeps a file of the first, adds
                       one, and leaves one out, as a burning program appends
                       to a disc
"""

import os
import struct
import sys

SECTOR = 2048


# ---- ECMA-167 / UDF ----------------------------------------------------------

def crc_itu_t(data):
    """The descriptor CRC: x^16 + x^12 + x^5 + 1, from 0 (ECMA-167 3/7.2.6)."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def tagged(ident, location, body, version):
    """A descriptor: its 16-byte tag (3/7.2), then @body."""
    tag = bytearray(16)
    struct.pack_into("<HH", tag, 0, ident, version)
    struct.pack_into("<HHI", tag, 8, crc_itu_t(body), len(body), location)
    tag[4] = sum(tag) & 0xFF
    return bytes(tag) + bytes(body)


def dstring(text, size):
    """A dstring: 8-bit characters, its length in the last byte (1/7.2.12)."""
    field = bytearray(size)
    field[0] = 8
    field[1:1 + len(text)] = text.encode("latin-1")
    field[size - 1] = len(text) + 1
    return bytes(field)


def regid(identifier, suffix=b""):
    """An entity identifier (1/7.4)."""
    field = bytearray(32)
    field[1:1 + len(identifier)] = identifier
    field[24:24 + len(suffix)] = suffix
    return bytes(field)


def long_ad(length, block, partition):
    return struct.pack("<IIH6x", length, block, partition)


def short_ad(length, block):
    return struct.pack("<II", length, block)


def latin1_or_utf16(name):
    """A file identifier's d-characters (UDF 2.1.1): compression ID 8 and
    one byte a character when the name fits, else 16 and UTF-16BE."""
    try:
        return b"\x08" + name.encode("latin-1")
    except UnicodeEncodeError:
        return b"\x10" + name.encode("utf-16-be")


class Udf:
    """A UDF volume of one partition, starting at sector 272.

    With @metadata, the file set descriptor, the file entries and the
    directories are in a metadata partition (UDF 2.50, 2.2.10): a file of
    the partition, in one extent, that the logical volume maps as a second
    partition. The files' own data stay in the first.
    """

    PARTITION_START = 272
    METADATA_BLOCKS = 32

    def __init__(self, volume_id, revision, metadata=False):
        self.volume_id = volume_id
        self.revision = revision
        self.version = 3 if revision >= 0x0200 else 2
        self.metadata = metadata
        self.blocks = {}                # sector -> its bytes
        # Where the next block of each partition goes. The metadata file's
        # two entries come first in the partition, then its extent.
        self.next_data = 2 + self.METADATA_BLOCKS if metadata else 0
        self.next_meta = 0
        self.meta_start = 2
        # The partition the directories and entries are in, as a reference.
        self.icb_partition = 1 if metadata else 0
        self.fsd_block = self.alloc_icb()
        self.root = self.Directory(self, None)

    # -- blocks --

    def alloc_data(self, count=1):
        block = self.next_data
        self.next_data += count
        return block

    def alloc_icb(self, count=1):
        if not self.metadata:
            return self.alloc_data(count)
        block = self.next_meta
        self.next_meta += count
        assert self.next_meta <= self.METADATA_BLOCKS
        return block

    def put_data(self, block, data):
        self.put_sector(self.PARTITION_START + block, data)

    def put_icb(self, block, data):
        if self.metadata:
            block += self.meta_start
        self.put_sector(self.PARTITION_START + block, data)

    def put_sector(self, sector, data):
        for i in range(0, max(len(data), 1), SECTOR):
            self.blocks[sector + i // SECTOR] = bytes(data[i:i + SECTOR])

    # -- files --

    def file_entry(self, block, file_type, length, allocation, descriptors):
        """A file entry (4/14.9), its allocation descriptors after it."""
        body = bytearray(176 - 16)
        struct.pack_into("<H", body, 20 - 16, 4)        # strategy
        struct.pack_into("<H", body, 24 - 16, 1)        # entries
        body[27 - 16] = file_type
        struct.pack_into("<H", body, 34 - 16, allocation)
        struct.pack_into("<H", body, 48 - 16, 1)        # links
        struct.pack_into("<Q", body, 56 - 16, length)
        struct.pack_into("<Q", body, 64 - 16, (length + SECTOR - 1) // SECTOR)
        struct.pack_into("<II", body, 168 - 16, 0, len(descriptors))
        return tagged(261, block, bytes(body) + descriptors, self.version)

    def extended_file_entry(self, block, file_type, length, descriptors):
        """An extended file entry (4/14.17), which the metadata file's has
        to be (UDF 2.50, 2.2.13.1): the same, with more before the
        allocation descriptors. Short ones, here."""
        body = bytearray(216 - 16)
        struct.pack_into("<H", body, 20 - 16, 4)        # strategy
        struct.pack_into("<H", body, 24 - 16, 1)        # entries
        body[27 - 16] = file_type
        struct.pack_into("<H", body, 48 - 16, 1)        # links
        struct.pack_into("<QQQ", body, 56 - 16, length, length,
                         (length + SECTOR - 1) // SECTOR)
        struct.pack_into("<II", body, 208 - 16, 0, len(descriptors))
        return tagged(266, block, bytes(body) + descriptors, self.version)

    class Directory:
        def __init__(self, udf, parent):
            self.udf = udf
            self.block = udf.alloc_icb()
            self.parent = parent if parent is not None else self
            self.entries = []           # (name, is a directory, entry block)
            self.children = []
            # Recorded in its own entry rather than in a block of its own,
            # as a directory small enough may be.
            self.inline = False

        def directory(self, name):
            child = Udf.Directory(self.udf, self)
            self.entries.append((name, True, child.block))
            self.children.append(child)
            return child

        def file(self, name, data, inline=False, split=None, gap=0):
            """A file: its data in the entry itself, or in the partition -
            with @split, its first @split blocks there, then @gap blocks
            further on the rest, two extents."""
            udf = self.udf
            block = udf.alloc_icb()
            if inline:
                entry = udf.file_entry(block, 5, len(data), 3, data)
            elif split is not None:
                assert not udf.metadata
                first = udf.alloc_data(split)
                udf.put_data(first, data[:split * SECTOR])
                udf.alloc_data(gap)
                rest = data[split * SECTOR:]
                second = udf.alloc_data((len(rest) + SECTOR - 1) // SECTOR)
                udf.put_data(second, rest)
                entry = udf.file_entry(block, 5, len(data), 0,
                                       short_ad(split * SECTOR, first) +
                                       short_ad(len(rest), second))
            else:
                count = max(1, (len(data) + SECTOR - 1) // SECTOR)
                at = udf.alloc_data(count)
                udf.put_data(at, data)
                # On a Blu-ray the entry is in the metadata partition and
                # says, with a long descriptor, that the data is not.
                if udf.metadata:
                    entry = udf.file_entry(block, 5, len(data), 1,
                                           long_ad(len(data), at, 0))
                else:
                    entry = udf.file_entry(block, 5, len(data), 0,
                                           short_ad(len(data), at))
            udf.put_icb(block, entry)
            self.entries.append((name, False, block))

        def identifier(self, at, name, is_directory, block, is_parent=False):
            """A file identifier descriptor (4/14.4)."""
            encoded = b"" if is_parent else latin1_or_utf16(name)
            body = bytearray(38 - 16) + encoded
            struct.pack_into("<H", body, 16 - 16, 1)    # version
            body[18 - 16] = (0x02 if is_directory else 0) | \
                            (0x08 if is_parent else 0)
            body[19 - 16] = len(encoded)
            body[20 - 16:36 - 16] = long_ad(SECTOR, block,
                                            self.udf.icb_partition)
            while (16 + len(body)) % 4:
                body.append(0)
            return tagged(257, at, body, self.udf.version)

        def finish(self):
            """The directory itself, once all it holds has been added."""
            udf = self.udf
            inline = self.inline
            for child in self.children:
                child.finish()
            at = self.block if inline else udf.alloc_icb()
            data = self.identifier(at, "", True, self.parent.block, True)
            for name, is_directory, block in self.entries:
                data += self.identifier(at, name, is_directory, block)
            assert len(data) <= SECTOR - 176
            if inline:
                entry = udf.file_entry(self.block, 4, len(data), 3, data)
            else:
                udf.put_icb(at, data)
                if udf.metadata:
                    descriptor, kind = long_ad(len(data), at, 1), 1
                else:
                    descriptor, kind = short_ad(len(data), at), 0
                entry = udf.file_entry(self.block, 4, len(data), kind,
                                       descriptor)
            udf.put_icb(self.block, entry)

    # -- the volume --

    def image(self):
        self.root.finish()
        version = self.version

        # File set descriptor (4/14.1): where the root directory is.
        body = bytearray(512 - 16)
        struct.pack_into("<HH", body, 28 - 16, 3, 3)    # interchange levels
        struct.pack_into("<II", body, 32 - 16, 1, 1)    # character sets
        body[112 - 16:240 - 16] = dstring(self.volume_id, 128)
        body[304 - 16:336 - 16] = dstring(self.volume_id, 32)
        body[400 - 16:416 - 16] = long_ad(SECTOR, self.root.block,
                                          self.icb_partition)
        body[416 - 16:448 - 16] = regid(b"*OSTA UDF Compliant",
                                        struct.pack("<H", self.revision))
        self.put_icb(self.fsd_block, tagged(256, self.fsd_block, body,
                                            version))

        if self.metadata:
            # The metadata file and its mirror (file types 250 and 251):
            # one extent of the partition, which is the metadata partition.
            extent = short_ad(self.METADATA_BLOCKS * SECTOR, self.meta_start)
            for block, file_type in ((0, 250), (1, 251)):
                self.put_data(block, self.extended_file_entry(
                    block, file_type, self.METADATA_BLOCKS * SECTOR, extent))

        partition_blocks = self.next_data

        # Volume recognition sequence (3/9), from sector 16.
        nsr = b"NSR03" if version == 3 else b"NSR02"
        for i, ident in enumerate((b"BEA01", nsr, b"TEA01")):
            self.put_sector(16 + i, b"\x00" + ident + b"\x01")

        # Volume descriptor sequence (3/8.4), from sector 32, and again from
        # sector 48 as the reserve one.
        primary = bytearray(512 - 16)
        struct.pack_into("<II", primary, 16 - 16, 0, 0)
        primary[24 - 16:56 - 16] = dstring(self.volume_id, 32)
        struct.pack_into("<HHHHII", primary, 56 - 16, 1, 1, 2, 2, 1, 1)
        primary[72 - 16:200 - 16] = dstring(self.volume_id, 128)

        partition = bytearray(512 - 16)
        struct.pack_into("<IHH", partition, 16 - 16, 1, 1, 0)
        partition[24 - 16:56 - 16] = regid(b"+" + nsr)
        struct.pack_into("<III", partition, 184 - 16, 1,    # read only
                         self.PARTITION_START, partition_blocks)

        maps = struct.pack("<BBHH", 1, 6, 1, 0)         # the partition
        if self.metadata:
            # The metadata partition (UDF 2.50, 2.2.10): the entries of its
            # file and of the mirror, and no bitmap.
            extra = bytearray(64)
            extra[0], extra[1] = 2, 64
            extra[4:36] = regid(b"*UDF Metadata Partition",
                                struct.pack("<H", self.revision))
            struct.pack_into("<HHIIIIH", extra, 36, 1, 0, 0, 1, 0xFFFFFFFF,
                             32, 32)
            maps += bytes(extra)

        logical = bytearray(440 - 16) + maps
        struct.pack_into("<I", logical, 16 - 16, 2)
        logical[20 - 16:84 - 16] = b"\x00OSTA Compressed Unicode".ljust(64,
                                                                        b"\0")
        logical[84 - 16:212 - 16] = dstring(self.volume_id, 128)
        struct.pack_into("<I", logical, 212 - 16, SECTOR)
        logical[216 - 16:248 - 16] = regid(b"*OSTA UDF Compliant",
                                           struct.pack("<H", self.revision))
        logical[248 - 16:264 - 16] = long_ad(SECTOR, self.fsd_block,
                                             self.icb_partition)
        struct.pack_into("<II", logical, 264 - 16, len(maps),
                         2 if self.metadata else 1)

        for first in (32, 48):
            sequence = ((1, primary), (5, partition), (6, logical),
                        (8, bytearray(512 - 16)))
            for i, (ident, body) in enumerate(sequence):
                self.put_sector(first + i,
                                tagged(ident, first + i, body, version))

        # Anchor volume descriptor pointer (3/10.2), at sector 256.
        anchor = struct.pack("<IIII", 16 * SECTOR, 32, 16 * SECTOR, 48)
        self.put_sector(256, tagged(2, 256, anchor.ljust(512 - 16, b"\0"),
                                    version))

        sectors = self.PARTITION_START + partition_blocks
        out = bytearray(sectors * SECTOR)
        for sector, data in self.blocks.items():
            out[sector * SECTOR:sector * SECTOR + len(data)] = data
        return bytes(out)


def dvd(volume_id, video, audio, empty_audio=False):
    udf = Udf(volume_id, 0x0102)
    if video is not None:
        udf.root.directory("VIDEO_TS").file("VIDEO_TS.IFO",
                                            video.ljust(2 * SECTOR, b"\0"))
    if audio is not None:
        udf.root.directory("AUDIO_TS").file("AUDIO_TS.IFO",
                                            audio.ljust(2 * SECTOR, b"\0"))
    elif empty_audio:
        udf.root.directory("AUDIO_TS")
    return udf.image()


def disc_library(title):
    return ('<?xml version="1.0" encoding="utf-8"?>\n'
            '<disclib xmlns="urn:BDA:bdmv;disclib">\n'
            '  <di:discinfo xmlns:di="urn:BDA:bdmv;discinfo">\n'
            '    <di:title><di:name>%s</di:name></di:title>\n'
            '  </di:discinfo>\n'
            '</disclib>\n' % title).encode("utf-8")


def bluray():
    udf = Udf("LASER_BD", 0x0250, metadata=True)
    bdmv = udf.root.directory("BDMV")
    bdmv.file("index.bdmv", b"INDX0200".ljust(SECTOR + 100, b"\0"))
    library = bdmv.directory("META").directory("DL")
    library.inline = True
    library.file("bdmt_deu.xml", disc_library("Blu-ray"))
    library.file("bdmt_eng.xml", disc_library("Laser test disc"))
    library.file("bdmt_fra.xml",
                 disc_library("Disque d&apos;essai &#233;t&#233;"),
                 inline=True)
    return udf.image()


# ---- ECMA-119 ----------------------------------------------------------------

def both(fmt, value):
    """A number recorded in both byte orders (ECMA-119 7.2.3, 7.3.3)."""
    return struct.pack("<" + fmt, value) + struct.pack(">" + fmt, value)


def directory_record(name, sector, length, is_directory):
    """A directory record (ECMA-119 9.1)."""
    record = bytearray(33) + name
    record[2:10] = both("I", sector)
    record[10:18] = both("I", length)
    record[25] = 0x02 if is_directory else 0
    record[28:32] = both("H", 1)
    record[32] = len(name)
    if len(record) % 2:
        record.append(0)
    record[0] = len(record)
    return bytes(record)


def video_cd(volume_id, directory, info_name, signature, track_start=0):
    """An ISO 9660 volume in a track starting at sector @track_start: its
    descriptors from the track's sector 16, its extents counted from the
    start of the disc, as a multi-session mastering writes them."""
    path_l, path_m, root, sub, info = (track_start + n
                                       for n in (18, 19, 20, 21, 22))
    out = bytearray((track_start + 23) * SECTOR)

    def put(sector, data):
        out[sector * SECTOR:sector * SECTOR + len(data)] = data

    put(root, directory_record(b"\x00", root, SECTOR, True) +
        directory_record(b"\x01", root, SECTOR, True) +
        directory_record(directory, sub, SECTOR, True))
    put(sub, directory_record(b"\x00", sub, SECTOR, True) +
        directory_record(b"\x01", root, SECTOR, True) +
        directory_record(info_name + b";1", info, SECTOR, False))
    put(info, signature.ljust(SECTOR, b"\0"))

    # The path tables (ECMA-119 9.4), in each byte order: the root, then
    # the directory in it. The identification does not read them; a reader
    # that does finds the volume whole.
    def path_table(order):
        table = b""
        for name, sector in ((b"\x00", root), (directory, sub)):
            table += struct.pack(order + "BBIH", len(name), 0, sector, 1)
            table += name + b"\0" * (len(name) % 2)
        return table

    put(path_l, path_table("<"))
    put(path_m, path_table(">"))

    primary = bytearray(SECTOR)
    primary[0:7] = b"\x01CD001\x01"
    primary[8:40] = b" " * 32
    primary[40:72] = volume_id.ljust(32)
    primary[80:88] = both("I", track_start + 23)
    primary[120:124] = both("H", 1)
    primary[124:128] = both("H", 1)
    primary[128:132] = both("H", SECTOR)
    primary[132:140] = both("I", len(path_table("<")))
    primary[140:144] = struct.pack("<I", path_l)
    primary[148:152] = struct.pack(">I", path_m)
    primary[156:190] = directory_record(b"\x00", root, SECTOR, True)
    primary[881] = 1
    put(track_start + 16, primary)
    put(track_start + 17, b"\xffCD001\x01")
    return bytes(out)


class Iso:
    """An ISO 9660 volume of folders and files, with a Joliet tree beside
    the primary one when @joliet - each its own directories, the files'
    extents shared - as data CDs are mastered.

    A name is given twice: as the primary tree records it, bytes, and as
    the Joliet tree does, a str - or bytes, UCS-2 as they are, to record
    one no str can be.

    With @start, a later session of a multisession disc, from that sector:
    its descriptors from its own sector 16, its extents counted from the
    start of the disc, written after @previous - the disc's earlier
    sessions - whose files its tree may keep (Directory.kept()).
    """

    def __init__(self, volume_id, joliet=False, start=0, previous=b""):
        self.volume_id = volume_id
        self.joliet = joliet
        self.start = start
        self.previous = previous
        assert len(previous) <= start * SECTOR
        self.sectors = {}
        # The descriptors, from 16: primary, Joliet's, the terminator; then
        # the path tables, a sector each.
        self.next = start + 16 + (3 if joliet else 2) + (4 if joliet else 2)
        self.root = self.Directory(self, b"\x00", "")

    def alloc(self, count):
        sector = self.next
        self.next += count
        return sector

    def put(self, sector, data):
        for i in range(0, max(len(data), 1), SECTOR):
            self.sectors[sector + i // SECTOR] = bytes(data[i:i + SECTOR])

    class Directory:
        def __init__(self, iso, name, joliet_name):
            self.iso = iso
            self.name = name
            self.joliet_name = joliet_name
            self.entries = []
            self.extent = {}            # tree -> sector

        def directory(self, name, joliet_name):
            child = Iso.Directory(self.iso, name, joliet_name)
            self.entries.append(child)
            return child

        def file(self, name, joliet_name, data, flags=0, xar=False,
                 split=None, gap=0):
            """A file: one extent, after an extended attribute record with
            @xar; two with @split, its first @split blocks then, @gap
            blocks further on, the rest - one record each, the first
            flagged as not the last."""
            iso = self.iso
            pieces = []
            if split is None:
                at = iso.alloc((1 if xar else 0) +
                               max(1, (len(data) + SECTOR - 1) // SECTOR))
                iso.put(at + (1 if xar else 0), data)
                pieces.append((at, len(data)))
            else:
                first = data[:split * SECTOR]
                rest = data[split * SECTOR:]
                at = iso.alloc(split)
                iso.put(at, first)
                iso.alloc(gap)
                second = iso.alloc((len(rest) + SECTOR - 1) // SECTOR)
                iso.put(second, rest)
                pieces += [(at, len(first)), (second, len(rest))]
            self.entries.append((name, joliet_name, pieces, flags, xar))

        def kept(self, name, joliet_name, sector, length):
            """A file of an earlier session, kept: its extent where that
            session recorded it."""
            self.entries.append((name, joliet_name, [(sector, length)], 0,
                                 False))

        def records(self, tree, parent):
            """This directory's records in @tree, "primary" or "joliet"."""
            out = [iso_record(b"\x00", self.extent[tree], SECTOR, 0x02),
                   iso_record(b"\x01", parent.extent[tree], SECTOR, 0x02)]
            for entry in self.entries:
                if isinstance(entry, Iso.Directory):
                    out.append(iso_record(entry.encoded(tree),
                                          entry.extent[tree], SECTOR, 0x02))
                    continue
                name, joliet_name, pieces, flags, xar = entry
                encoded = name if tree == "primary" else \
                    joliet_encode(joliet_name) + ";1".encode("utf-16-be")
                for i, (sector, length) in enumerate(pieces):
                    more = 0x80 if i + 1 < len(pieces) else 0
                    out.append(iso_record(encoded, sector, length,
                                          flags | more, 1 if xar else 0))
            data = b"".join(out)
            assert len(data) <= SECTOR
            return data

        def encoded(self, tree):
            return self.name if tree == "primary" else \
                joliet_encode(self.joliet_name)

        def walk(self):
            yield self
            for entry in self.entries:
                if isinstance(entry, Iso.Directory):
                    yield from entry.walk()

    def image(self):
        trees = ["primary"] + (["joliet"] if self.joliet else [])
        directories = list(self.root.walk())
        parents = {id(self.root): self.root}
        for d in directories:
            for entry in d.entries:
                if isinstance(entry, Iso.Directory):
                    parents[id(entry)] = d
        for tree in trees:
            for d in directories:
                d.extent[tree] = self.alloc(1)
        for tree in trees:
            for d in directories:
                self.put(d.extent[tree], d.records(tree, parents[id(d)]))

        # The path tables (ECMA-119 9.4), little- and big-endian, of each
        # tree: the directories in the order walked, each with its
        # parent's number. Not read here; a reader that does finds them.
        def path_table(tree, order):
            numbers = {id(d): i + 1 for i, d in enumerate(directories)}
            table = b""
            for d in directories:
                name = d.encoded(tree) if d is not self.root else b"\x00"
                table += struct.pack(order + "BBIH", len(name), 0,
                                     d.extent[tree],
                                     numbers[id(parents[id(d)])])
                table += name + b"\0" * (len(name) % 2)
            return table

        total = self.next
        sector = self.start + 16
        tables = sector + len(trees) + 1
        for i, tree in enumerate(trees):
            vd = bytearray(SECTOR)
            vd[0:7] = (b"\x01" if tree == "primary" else b"\x02") + \
                b"CD001\x01"
            if tree == "primary":
                vd[8:40] = b" " * 32
                vd[40:72] = self.volume_id.ljust(32)
            else:
                vd[8:40] = " ".ljust(16).encode("utf-16-be")
                vd[40:72] = self.volume_id.decode().ljust(16) \
                    .encode("utf-16-be")
                vd[88:91] = b"%/E"          # UCS-2 level 3
            vd[80:88] = both("I", total)
            vd[120:124] = both("H", 1)
            vd[124:128] = both("H", 1)
            vd[128:132] = both("H", SECTOR)
            vd[132:140] = both("I", len(path_table(tree, "<")))
            l_table, m_table = tables + 2 * i, tables + 2 * i + 1
            self.put(l_table, path_table(tree, "<"))
            self.put(m_table, path_table(tree, ">"))
            vd[140:144] = struct.pack("<I", l_table)
            vd[148:152] = struct.pack(">I", m_table)
            vd[156:190] = iso_record(b"\x00", self.root.extent[tree],
                                     SECTOR, 0x02)
            vd[881] = 1
            self.put(sector, vd)
            sector += 1
        self.put(sector, b"\xffCD001\x01")

        out = bytearray(total * SECTOR)
        out[:len(self.previous)] = self.previous
        for at, data in self.sectors.items():
            out[at * SECTOR:at * SECTOR + len(data)] = data
        return bytes(out)


def iso_record(name, sector, length, flags, xar=0):
    """A directory record (ECMA-119 9.1), with its flags and the length of
    the extended attribute record its extent starts with."""
    record = bytearray(33) + name
    record[1] = xar
    record[2:10] = both("I", sector)
    record[10:18] = both("I", length)
    record[25] = flags
    record[28:32] = both("H", 1)
    record[32] = len(name)
    if len(record) % 2:
        record.append(0)
    record[0] = len(record)
    return bytes(record)


def joliet_encode(name):
    return name if isinstance(name, bytes) else name.encode("utf-16-be")


def filler(size, seed):
    """@size bytes of data no two files share, for a reader to be checked
    against."""
    return bytes((seed + i * 7) & 0xFF for i in range(size))


def udf_files():
    udf = Udf("LASER_PACKET", 0x0201)
    root = udf.root
    summer = root.directory("Vidéos").directory("Été 2024")
    summer.file("plage.mp4", filler(6 * SECTOR - 100, 1))
    music = root.directory("Musique")
    # A packet is 32 blocks: the file's two parts in two of them.
    music.file("vagues.mp3", filler(5 * SECTOR - 10, 2), split=3, gap=29)
    root.file("lisez-moi.txt", b"Laser test disc\n", inline=True)
    root.file("vide.txt", b"")
    return udf.image()


def joliet():
    iso = Iso(b"LASER_JOLIET", joliet=True)
    root = iso.root
    summer = root.directory(b"VIDEOS", "Vidéos").directory(b"ETE_2024",
                                                           "Été 2024")
    summer.file(b"PLAGE.MP4;1", "plage.mp4", filler(3 * SECTOR - 50, 3))
    root.file(b"VAGUES.MP3;1", "\U0001F3B5 vagues.mp3", filler(1000, 4))
    root.file(b"LISEZMOI.TXT;1", "lisez-moi.txt", b"Laser test disc\n")
    # A lone high surrogate, then "x".
    root.file(b"BROKEN.TXT;1", b"\xd8\x00\x00x", b"broken\n")
    root.file(b"CACHE.TXT;1", "caché.txt", b"hidden\n", flags=0x01)
    root.file(b"ASSOC.TXT;1", "associé.txt", b"associated\n", flags=0x04)
    root.file(b"GRAND.MKV;1", "grand.mkv", filler(4 * SECTOR + 300, 5),
              split=3, gap=2)
    return iso.image()


def iso9660():
    iso = Iso(b"LASER_ISO")
    root = iso.root
    root.file(b"README.;1", None, b"Laser test disc\n")
    root.file(b"CAF\xc9.TXT;1", None, b"cafe\n")
    root.directory(b"DOSSIER", None).file(b"CLIP.MPG;1", None,
                                         filler(2 * SECTOR, 6), xar=True)
    root.file(b"GRAND.MPG;1", None, filler(3 * SECTOR + 1, 7), split=2,
              gap=1)
    return iso.image()


def multisession():
    """Two sessions. The first: a.txt, old.txt. The second, from sector
    100: a.txt kept, new.txt added, old.txt left out - its tree is the
    disc's, the first's what the disc was."""
    first = Iso(b"LASER_MULTI", joliet=True)
    first.root.file(b"A.TXT;1", "a.txt", b"first session\n")
    first.root.file(b"OLD.TXT;1", "old.txt", b"left out later\n")
    session1 = first.image()
    # Where the first session put a.txt: the extent of its record.
    a_sector = first.root.entries[0][2][0][0]
    second = Iso(b"LASER_MULTI", joliet=True, start=100, previous=session1)
    second.root.kept(b"A.TXT;1", "a.txt", a_sector, len(b"first session\n"))
    second.root.file(b"NEW.TXT;1", "new.txt", b"second session\n")
    return second.image()


# ------------------------------------------------------------------------------

IMAGES = {
    "dvd-video.img": lambda: dvd("LASER_DVD", b"DVDVIDEO-VMG", None,
                                 empty_audio=True),
    "dvd-audio.img": lambda: dvd("LASER_DVDA", None, b"DVDAUDIO-AMG"),
    "dvd-universal.img": lambda: dvd("LASER_BOTH", b"DVDVIDEO-VMG",
                                     b"DVDAUDIO-AMG"),
    "udf-data.img": lambda: dvd("LASER_DATA", b"not a manager", None),
    "bd-video.img": bluray,
    "vcd.iso": lambda: video_cd(b"LASER_VCD", b"VCD", b"INFO.VCD",
                                b"VIDEO_CD"),
    "svcd-track2.iso": lambda: video_cd(b"LASER_SVCD", b"SVCD", b"INFO.SVD",
                                        b"SUPERVCD", track_start=75),
    "udf-files.img": udf_files,
    "joliet.iso": joliet,
    "iso9660.iso": iso9660,
    "multisession.iso": multisession,
}

if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    os.makedirs(sys.argv[1], exist_ok=True)
    for name, make in IMAGES.items():
        data = make()
        with open(os.path.join(sys.argv[1], name), "wb") as image:
            image.write(data)
        print("%-18s %4d sectors" % (name, len(data) // SECTOR))
