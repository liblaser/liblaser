/*****************************************************************************
 * laser.h: public API of liblaser - Library for Accessing SCSI External
 *          Readers
 *****************************************************************************
 * Copyright (C) 2026 Authors
 *
 * Authors: Pierre Bogdanovscky
 * Co-authored-by: claude-code:claude-opus-5-5
 *
 * This library is free software; you can redistribute it and/or modify it
 * under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation; either version 2.1 of the License, or (at
 * your option) any later version.
 *
 * This library is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License
 * for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this library; if not, write to the Free Software Foundation,
 * Inc., 51 Franklin Street, Fifth Floor, Boston MA 02110-1301, USA.
 *****************************************************************************
 * SCSI-MMC to an optical drive over USB Bulk-Only Transport, from userspace.
 * Used by:
 *
 *   - VLC's laser access module: disc identification (laser_disc.h) and the
 *     sector reads everything layered on it is fed from;
 *   - libdvdcss: CSS authentication - REPORT KEY, SEND KEY, READ DVD
 *     STRUCTURE;
 *   - VLC's cdrom.c, for the cdda and vcd modules: READ TOC, READ CD.
 *
 * None of them knows about libusb, BOT, CBWs or CSWs: they see a registry
 * token, and either the raw CDB primitive or the LBA-aware block helpers.
 *
 * THREADING: every function here may be called from any thread, concurrently
 * for different tokens. Calls on one token are serialized internally - the
 * BOT protocol carries one command at a time per device - so callers need no
 * locking of their own.
 *****************************************************************************/

#ifndef LASER_H
#define LASER_H

#include <stdint.h>
#include <stddef.h>

/* LASER_VERSION_MAJOR, _MINOR, _MICRO, _STRING, LASER_VERSION and
 * LASER_VERSION_CODE(), generated from the build's version. */
#include "laser_version.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Logging
 *
 * By default, the system log under the "Laser" tag on Android, stderr
 * elsewhere. Applications route it where they want with a callback, as with
 * libbluray's bd_set_debug_handler() or libdvdnav's logger.
 * ============================================================================ */

typedef enum {
    LASER_LOG_ERROR = 0,
    LASER_LOG_WARN,
    LASER_LOG_INFO,
} laser_log_level_t;

/**
 * @param opaque the pointer given to laser_set_log_cb()
 * @param level  severity
 * @param msg    the formatted message, NUL-terminated, WITHOUT a trailing
 *               newline and without the tag - the callback decides both
 */
typedef void (*laser_log_cb_t)(void *opaque, laser_log_level_t level,
                               const char *msg);

/**
 * Route this library's diagnostics to @p cb. Passing NULL restores the
 * platform default described above.
 *
 * Process-wide, not per token: the messages that matter most are about
 * tokens that do not exist yet or no longer do - a failed registration, an
 * unbalanced release.
 *
 * Set it BEFORE the first call to anything else. The pointer is not locked:
 * changing it while another thread logs is a data race, and a lock on every
 * log line, transaction path included, is not worth it for a value set once
 * at startup.
 */
void laser_set_log_cb(laser_log_cb_t cb, void *opaque);

/** Outcome of any call in this header that reports one. */
typedef enum {
    /** Command completed, data (if any) is valid. */
    LASER_OK = 0,
    /**
     * The token is not usable: no claim is held on it, or its one-time
     * device setup failed - the fd is not a USB device connection, or the
     * device has no Bulk-Only mass storage interface, or is not an optical
     * drive.
     *
     * Also returned when the registry's table of LASER_MAX_DEVICES (8)
     * entries is full, which only fds never released can cause: a lifecycle
     * leak upstream, which retrying with another device will not fix.
     */
    LASER_ERR_NO_SUCH_TOKEN = -1,
    /**
     * Transport failure (USB I/O error, a stall that could not be cleared),
     * a transient SCSI condition retried until the attempt budget ran out,
     * or blocks the disc could not be read in.
     *
     * For a block read, laser_unreadable_blocks() tells the last from the
     * others: blocks it reports are the disc's, and fail at once from then
     * on; when it reports none, the drive or the transport failed, nothing
     * is held against the blocks, and the same read may succeed later.
     */
    LASER_ERR_IO = -2,
    /**
     * The disc is gone or has been swapped: sense MEDIUM NOT PRESENT or
     * MEDIUM MAY HAVE CHANGED. Never retried internally. Callers should
     * surface it as a fatal, immediate playback error.
     */
    LASER_ERR_MEDIA_GONE = -3,
    /**
     * The drive understood the command and refuses it as issued: sense key
     * ILLEGAL REQUEST, DATA PROTECT or BLANK CHECK - a malformed CDB, an LBA
     * past the medium or past what was written on a recordable one, content
     * the drive will not serve in its current state.
     *
     * Kept apart from LASER_ERR_IO because the responses are opposite: an
     * I/O error may be a scratch, and the next sector may read; a refusal
     * belongs to the command, and reissuing it gets the same answer forever.
     */
    LASER_ERR_REFUSED = -4,

    /** 05/6F/03 - the sector is scrambled and no session is in force. A
     * property of the SECTOR: it will refuse identically every time, and
     * recording that against its LBA is correct. */
    LASER_ERR_SCRAMBLED = -5,

    /** 05/6F/00, /01, /02 - authentication failed, key absent, or session
     * not established. A property of the DRIVE at this instant, not of any
     * sector: re-authenticating may make the very same read succeed.
     * Callers must NOT record it against an LBA. */
    LASER_ERR_NO_KEY = -6,

    /** 05/6F/04, /05 - the disc's region does not match the drive's. Not an
     * authentication problem; no key exchange will fix it, and the drive's
     * region must never be changed on the user's behalf. */
    LASER_ERR_REGION = -7,

    /** A caller violated this header's contract: a NULL or oversized CDB, a
     * negative data length, a data phase announced with no buffer, a sector
     * type outside laser_cd_sector_t, a CSS command with no session open, a
     * NULL or re-entrant session cookie. Nothing about the device is touched.
     *
     * Kept apart from LASER_ERR_IO, so that a bug in the caller is not taken
     * for a hardware failure and answered with retries. */
    LASER_ERR_INVALID = -8,

    /** The last claim on this token was dropped while the operation was
     * running (see laser_release()), or the calling thread's abort check
     * asked to stop (see laser_set_abort_cb()). Kept apart from LASER_ERR_IO,
     * so that a consumer unwinding on purpose does not log its own teardown
     * as I/O errors. */
    LASER_ERR_CANCELLED = -9,

    /**
     * The device has left the USB bus. Not a statement about the medium, a
     * sector or the command: there is nothing on the other end.
     *
     * TERMINAL FOR THIS TOKEN. A device back on the bus comes with a new fd
     * and a new token, so every further call on this one fails the same way.
     *
     * Unlike LASER_ERR_MEDIA_GONE, where the drive answered that its medium
     * is gone, here the drive did not answer at all: a consumer may offer
     * "insert a disc" for the one and "reconnect the drive" for the other.
     * Unlike LASER_ERR_IO, it must not be retried.
     */
    LASER_ERR_NO_DEVICE = -10,

    /**
     * laser_acquire() only: the device is no optical drive - INQUIRY says
     * so on every logical unit, a card reader or a USB key, or it has no
     * Bulk-Only mass storage interface at all. Nothing was registered, and
     * the kernel driver the claim detached is back.
     *
     * Unlike LASER_ERR_NO_SUCH_TOKEN for a device that could not be set up -
     * one answering no INQUIRY, as a drive still busy or underpowered does -
     * this is the device's answer, and the next claim gets the same one: a
     * consumer may stop offering it as a drive until it is unplugged.
     */
    LASER_ERR_NOT_OPTICAL = -11,

    /**
     * laser_media_poll() only: the poll was not made. Another consumer's
     * command holds the drive, or one failed moments ago and the drive is
     * left alone to recover.
     *
     * Nothing was asked and nothing is known - not that nothing happened:
     * the status is not filled, and what the last poll said still stands.
     * Nothing is lost either, the drive keeping its events until they are
     * read: poll again at the usual pace.
     *
     * Kept apart from LASER_ERR_IO, which it used to be: a poller counting
     * the drive's failures would count a film being read as one.
     */
    LASER_ERR_BUSY = -12,
} laser_status_t;

/* ============================================================================
 * Registry: token (== fd) <-> USB device
 *
 * The token is the fd itself: an open file descriptor on the USB device, with
 * whatever permission the platform requires already granted. On Android, the
 * one UsbDeviceConnection.getFileDescriptor() returns. This library neither
 * obtains it nor checks how it was obtained, and never closes it.
 *
 * Consumers pass it around as decimal text - in an MRL, a device name, a
 * libdvdcss target - and read it back with laser_parse_token().
 *
 * A device is registered by laser_acquire() and by nothing else. Every other
 * function needs a claim already held, and answers LASER_ERR_NO_SUCH_TOKEN
 * otherwise.
 * ============================================================================ */

/**
 * Parse the decimal text form of a token, as it travels inside an MRL or a
 * device name: one or more ASCII digits and nothing else, no sign, no
 * whitespace, no trailing characters, and a value that fits in an int.
 *
 * @param str   the text to parse; NULL is rejected.
 * @param token receives the value on success, untouched otherwise.
 * @return 1 if @p str is a token, 0 otherwise.
 */
int laser_parse_token(const char *str, int *token);

/**
 * Declare that this consumer holds @p token, registering the device if this
 * is the first claim on it. Paired with laser_release().
 *
 * A token commonly has several consumers at once - playing a DVD, the access
 * module and libdvdcss both hold it - and the device is torn down only when
 * the last claim is released.
 *
 * THE FIRST CLAIM DOES THE DEVICE SETUP, and pays for it here rather than in
 * whichever thread issues the first command: a dedicated libusb context, the
 * kernel driver detached, the Bulk-Only interface found (not assumed to be 0)
 * and claimed, a Mass Storage Reset, the optical logical unit found, and a
 * wait for the drive to spin up. Well under a second on a working drive;
 * seconds on a cold one; up to 30 s on one still loading a disc just
 * inserted; at most 15 s on a drive that stops answering; a few seconds on
 * one answering nothing from the start, not waited for (laser_unit_ready()).
 * Registrations are serialized, so a second device's first claim waits
 * behind it. Do not call this from a thread that must stay responsive.
 *
 * THE SETUP CAN BE GIVEN UP: with an abort check set on the calling thread
 * (laser_set_abort_cb()), it stops between two attempts to reach the drive
 * and on any round of the wait for it to spin up, within half a second or
 * one command. Nothing is then registered and no claim is held - rather
 * than a device registered as one that never became ready.
 *
 * A RECYCLED DESCRIPTOR IS REFUSED. If @p token is already registered but no
 * longer names the device it was registered on, a claim was never released
 * and the system has reused the fd number. This is refused and logged as an
 * error: re-registering would take the drive from a consumer that never let
 * go.
 *
 * @return LASER_OK - and only then must laser_release() be called -
 *         LASER_ERR_NOT_OPTICAL if the device is no optical drive,
 *         LASER_ERR_CANCELLED if the calling thread's abort check stopped
 *         the setup, or LASER_ERR_NO_SUCH_TOKEN if the device could not be
 *         set up, or if the descriptor no longer names the device registered
 *         under it.
 */
laser_status_t laser_acquire(int token);

/**
 * Drop this consumer's claim on @p token. When the last one goes, the device
 * is torn down: its interface released, its libusb handle and context closed.
 * The fd is not closed; its owner does that once nothing refers to it.
 *
 * Safe on a token never acquired (logged, ignored). Serialized against a
 * registration in progress, which it never tears down.
 *
 * DROPPING THE LAST CLAIM CANCELS THE TOKEN. An operation still running on
 * another thread gives up at its next checkpoint - between retry attempts,
 * between the chunks of a block read - with LASER_ERR_CANCELLED, and this
 * call returns only once every such operation has: the teardown waits for
 * them, a transaction already on the wire included, which completes within
 * about one phase timeout. The cancellation is not exposed on its own: it
 * is token-wide and sticky, and one consumer of several would disable the
 * drive for all the others.
 *
 * So a consumer may use a token under a claim that is not its own, released
 * from another thread - a poller under its application's claim: a call
 * caught by the release ends as above, a call made after it answers
 * LASER_ERR_NO_SUCH_TOKEN. Each consumer holding its own claim remains the
 * rule: without one, the device may be gone between any two calls.
 *
 * NEVER FROM THE ABORT CHECK, nor from the log callback: they run inside
 * the operations this waits for.
 *
 * A CSS session still open when the last claim goes is logged as an error -
 * a consumer outlived the device it was authenticating against.
 */
void laser_release(int token);

/**
 * Asked by an operation in progress whether to give up.
 *
 * @param opaque the pointer given to laser_set_abort_cb()
 * @return non-zero to give up
 */
typedef int (*laser_abort_cb_t)(void *opaque);

/**
 * Let the calling thread's consumer stop its own operations: from now on, on
 * THIS THREAD ONLY, every operation checks @p cb at the checkpoints where it
 * checks the token's cancellation - before queueing for the drive, between
 * retry attempts, on every round of the wait for a drive becoming ready,
 * between the chunks of a block read - and gives up with LASER_ERR_CANCELLED
 * when it returns non-zero. Passing NULL removes it.
 *
 * So do the two waits for a drive to spin up and load its medium, thirty
 * seconds at most each: the one of laser_acquire() setting a device up,
 * which then registers nothing, and the one of laser_disc_identify_lang() on a
 * drive found not ready, which then answers LASER_DISC_UNKNOWN. Set the
 * check BEFORE laser_acquire() for it to cover the first.
 *
 * Unlike the cancellation laser_release() causes, it concerns no one else: the
 * token, and the operations other consumers run on it, carry on.
 *
 * A transaction already on the wire is not cut short: it completes, or times
 * out, first - which leaves the transport in a known state. So an abort takes
 * effect within one retry delay (500 ms) or one transaction. Except for a
 * read the drive has not started answering, which may take it 30 seconds: it
 * is given up within a second, and ends with LASER_ERR_CANCELLED.
 *
 * @p cb is called from the operation's thread, possibly often: it must be
 * cheap, and must not call into this library.
 */
void laser_set_abort_cb(laser_abort_cb_t cb, void *opaque);

/* ============================================================================
 * Low-level: one raw SCSI CDB, one BOT transaction
 * ============================================================================ */

/**
 * Send one SCSI CDB over USB Bulk-Only Transport and wait for its status,
 * with the data phase (if any) in the requested direction.
 *
 * Handled internally:
 *   - CBW/CSW framing, stall recovery and Reset Recovery;
 *   - retries of transient conditions, up to six attempts: UNIT ATTENTION at
 *     once, NOT READY and anything unexplained after a short delay. A drive
 *     becoming ready is waited for, up to thirty seconds; one that says it
 *     is stopped is started first; one asking for manual intervention fails
 *     the command at once, with LASER_ERR_IO;
 *   - no retry at all on MEDIUM NOT PRESENT and MEDIUM MAY HAVE CHANGED
 *     (LASER_ERR_MEDIA_GONE), nor on a refusal (LASER_ERR_REFUSED and the
 *     copy-protection statuses) - waiting resolves none of them;
 *   - no retry of a command that changes CSS authentication state once its
 *     CBW has reached the drive: an AGID request, a handshake step, a key
 *     read, an AGID invalidation. Each accepted one advances the drive's
 *     state machine or takes one of its four AGIDs, so a replay would
 *     desynchronise host and drive. Such a failure is returned at once,
 *     classified by its sense data like any other - LASER_ERR_REGION,
 *     LASER_ERR_NO_KEY, LASER_ERR_MEDIA_GONE... - or as LASER_ERR_IO;
 *     restarting the handshake is libdvdcss's job. Read-only key queries -
 *     copyright, RPC state, ASF - are retried like any read;
 *   - serialization with every other command on the same token.
 *
 * A command that changes CSS authentication state is refused with
 * LASER_ERR_INVALID unless a CSS session is open on the token (see below).
 *
 * ARGUMENT VALIDATION: a NULL or out-of-range cdb (cdb_len must be 1..16,
 * the CBW's command field being 16 bytes), a negative data_len, or a NULL
 * data with a non-zero data_len are rejected with LASER_ERR_INVALID and an
 * error-level log, before the token is looked up. Their natural symptoms
 * appear far from the cause: an overrun stack buffer, a drive waiting for a
 * data phase that never comes.
 *
 * @param token      The registry token; a claim must already be held.
 * @param cdb        The Command Descriptor Block, cdb_len bytes.
 * @param cdb_len    Length of cdb, in bytes: 6, 10 and 12 are the usual.
 * @param data       Buffer for the data phase. May be NULL if data_len is 0.
 *                   For a DATA-IN command (data_in=1), this is filled by
 *                   the device. For a DATA-OUT command (data_in=0), this
 *                   is sent to the device and left untouched by this call.
 * @param data_len   Length of the data phase, in bytes. Reads that may span
 *                   more than one transfer belong in laser_read_blocks() or
 *                   laser_read_cd_blocks(), which chunk them.
 * @param data_in    1 for a DATA-IN command (e.g. REPORT KEY, READ TOC),
 *                   0 for DATA-OUT (e.g. SEND KEY), ignored if data_len is 0.
 * @param actual_len Optional (may be NULL): filled with the number of
 *                   bytes actually transferred in the data phase.
 * @return A laser_status_t. On LASER_OK, *data (for data_in)
 *         and *actual_len are valid.
 */
laser_status_t laser_scsi_cdb(int token,
                              const uint8_t *cdb, int cdb_len,
                              uint8_t *data, int data_len,
                              int data_in, int *actual_len);

/**
 * laser_scsi_cdb(), for a query a drive may take too long to answer to be
 * worth waiting for: one attempt, its data phase given @p timeout_ms, and
 * no retry - nor a wait for a drive spinning up, or one to be started.
 *
 * As Linux sends a packet command through CDROM_SEND_PACKET, with a time of
 * its own: READ TOC's CD-Text, which a drive looks for in the lead-in of a
 * disc that has none for over ten seconds before it says so.
 *
 * A data phase that times out still ends in a Reset Recovery, without which
 * the transport cannot be used again, and in LASER_ERR_IO. Everything else -
 * argument validation, CSS sessions, serialization, sense - is as
 * laser_scsi_cdb().
 *
 * @param timeout_ms The data phase's time, in milliseconds - a read's
 *                   included; 0 for the usual.
 * @return As laser_scsi_cdb().
 */
laser_status_t laser_scsi_cdb_once(int token,
                                   const uint8_t *cdb, int cdb_len,
                                   uint8_t *data, int data_len,
                                   int data_in, int *actual_len,
                                   unsigned timeout_ms);

/**
 * ioctl() on a DVD drive, as on Linux, with a token for the descriptor: for
 * a program written for /dev/sr0, that is libdvdcss, which redirects its
 * ioctl() here. The structures are those of <linux/cdrom.h> and <scsi/sg.h>.
 *
 *   DVD_AUTH         dvd_authinfo: every type but DVD_HOST_SEND_RPC_STATE,
 *                    which sets the drive's region and fails with EPERM.
 *                    DVD_INVALIDATE_AGID may also be given as 3Fh, the key
 *                    format it stands for
 *   DVD_READ_STRUCT  dvd_struct: DVD_STRUCT_COPYRIGHT, DVD_STRUCT_DISCKEY
 *   SG_IO            struct sg_io_hdr, without iovec. Its timeout and flags
 *                    are ignored
 *
 * Each is one laser_scsi_cdb(), whose rules hold: a claim is needed, and a
 * CSS session for what changes the authentication state. A failure leaves
 * the structure untouched - SG_IO's data buffer aside - and SG_IO returns -1
 * for a command the drive failed, where Linux returns 0 and a status.
 *
 * @return 0, or -1 with errno set: ENOTTY for another request, EINVAL for
 *         another type or LASER_ERR_INVALID, EBADF for
 *         LASER_ERR_NO_SUCH_TOKEN, ENOMEDIUM for LASER_ERR_MEDIA_GONE,
 *         ENODEV for LASER_ERR_NO_DEVICE, ECANCELED for
 *         LASER_ERR_CANCELLED, and EIO for anything else.
 */
int laser_ioctl(int token, unsigned long request, void *arg);

/* ============================================================================
 * CSS authentication sessions
 *
 * A transaction is self-contained, but an authentication is a sequence -
 * AGID, challenges, keys - whose state lives in the drive between commands.
 * Another consumer's AGID request in a gap takes one of the drive's four
 * AGIDs and may invalidate ours, and the transport cannot tell "the request
 * starting my handshake" from "someone else's": the bytes are the same. Only
 * the consumer knows a sequence is starting, so it declares a session.
 *
 * SCOPE: one session per consumer, for its whole lifetime - for libdvdcss,
 * from the stream open to dvdcss_close(). libdvdcss authenticates more than
 * once per disc, the title keys from the playback thread, and closing the
 * session in between would reopen the very gap it closes.
 *
 * OWNERSHIP IS A COOKIE, NOT A THREAD: any stable pointer identifying the
 * consumer - libdvdcss passes its dvdcss_t - since its key commands come from
 * several threads.
 *
 * CONTRACT
 *   - Commands that change authentication state (an AGID request, the
 *     handshake steps, a title/disc key read, an AGID invalidation) are
 *     refused with LASER_ERR_INVALID unless SOME session is open on the
 *     token.
 *     Read-only queries - copyright, RPC state, ASF - never need one.
 *   - end() must be called with the same cookie, on every path out. A leaked
 *     session blocks the next consumer for LASER_CSS_SESSION_MAX_WAIT_MS and
 *     then fails it.
 *   - Reads need no session: playback and authentication proceed together,
 *     serialized per transaction.
 * ============================================================================ */

/** Ceiling on how long laser_css_session_begin() waits for a session held
 * by another consumer.
 *
 * A handshake takes milliseconds; this bounds the failure of a consumer that
 * died with its session open. Past it, the next consumer gives up and CSS
 * degrades to a disc that will not play, rather than an application that
 * hangs. Public because callers need the number to judge whether being
 * blocked that long is survivable. */
#define LASER_CSS_SESSION_MAX_WAIT_MS 10000

/**
 * Open a CSS authentication session on @p token for @p owner. Blocks until any
 * session held by another consumer closes, up to
 * LASER_CSS_SESSION_MAX_WAIT_MS.
 *
 * The caller must already hold a claim on @p token (laser_acquire()); this
 * does not register anything. libdvdcss acquires immediately before calling
 * this, and releases the claim again if no session follows.
 *
 * @param owner stable, non-NULL pointer identifying the consumer.
 * @return LASER_OK - and only then must laser_css_session_end() be
 *         called - LASER_ERR_NO_SUCH_TOKEN if no claim is held on the token,
 *         LASER_ERR_INVALID on a NULL @p owner or on a re-entrant begin() by
 *         the same owner, LASER_ERR_IO if another consumer's session is
 *         still open after LASER_CSS_SESSION_MAX_WAIT_MS, or
 *         LASER_ERR_CANCELLED if the last claim on the token was dropped
 *         while this waited.
 */
laser_status_t laser_css_session_begin(int token, const void *owner);

/**
 * Close the session @p owner opened on @p token. A mismatched cookie, or no
 * open session, is logged and ignored: this runs on unwind paths where the
 * caller is already handling a failure.
 */
void laser_css_session_end(int token, const void *owner);

/* ============================================================================
 * High-level: LBA-aware block reads, chunked automatically
 *
 * These issue as many laser_scsi_cdb() transactions as a read needs, so that
 * no caller reimplements chunking. Use them for any read that may exceed one
 * transfer - 64 KiB at most: dvdread/dvdnav VOBU reads, the Aligned Units
 * libbluray asks the access module for, the UDF walk of disc identification.
 *
 * THE CHUNK SIZE IS NEGOTIATED WITH THE DEVICE. Some USB-ATAPI bridges fail
 * a 64 KiB data phase outright, where the same blocks read in smaller
 * commands go through. So a chunk that fails with LASER_ERR_IO is read again
 * at half the size, halving down to an 8 KiB floor; once smaller transfers
 * have read the whole range the larger one failed on, and this has happened
 * twice, the smaller size is kept for the device, for every consumer of the
 * token. A scratch fails the smaller reads too, and leaves the size alone.
 *
 * So the first two reads on a weak bridge are slower than the next ones, and
 * an unreadable sector costs a few extra commands before it is reported.
 *
 * A MEDIUM ERROR IS NARROWED DOWN THE SAME WAY. When the drive answers that
 * it could not read a sector - its own retries spent, as on a scratch - the
 * chunk is read again at half the size, down to four blocks and for five
 * seconds at most, so that the blocks before the bad ones come back as a
 * short read and only a few are recorded as unreadable, not the whole
 * chunk. Not when the drive did not answer at all, as on the unreadable
 * sectors some protections put on purpose, where each attempt costs a
 * timeout.
 * ============================================================================ */

/**
 * Read num_blocks 2048-byte sectors starting at lba, via READ(10), chunked
 * as needed. Used for DVD and BD sector reads: disc identification,
 * libdvdcss, libdvdread and libdvdnav, and the access module, through which
 * libbluray reads.
 *
 * @param buffer Must be at least num_blocks * 2048 bytes.
 * @return Number of blocks read (>= 0), or a negative laser_status_t value
 *         on error (cast to int) - the "negative on error, block count on
 *         success" convention of libdvdcss's block-read callbacks.
 *
 *         A read spanning several chunks can fail partway through:
 *           - LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE and
 *             LASER_ERR_CANCELLED are returned as such even if earlier
 *             chunks succeeded: there is nothing left to read around;
 *           - any other error after at least one successful chunk is a
 *             SHORT READ, the count of blocks read so far, as a real block
 *             device returns on a scratched sector, so that the caller can
 *             use what was read and read around the bad area.
 *         A return of 0 means only that 0 blocks were requested: a read that
 *         obtains no block is an error, so that the common "advance by what
 *         was read, ask for the rest" loop always terminates.
 *
 *         On a negative return, whatever was already written into
 *         `buffer` is undefined and must not be used.
 *
 * BLOCKS KNOWN NOT TO READ ARE NOT ASKED FOR AGAIN, by any consumer of the
 * token, until the disc changes:
 *   - a range the disc could not be read in - the drive answered with a
 *     medium error or a timeout on logical unit (04h/3Eh/02h), or did not
 *     answer the read at all while answering that it was ready: a read
 *     starting in it fails with LASER_ERR_IO at once,
 *     and one reaching it is a short read stopping before it.
 *     laser_unreadable_blocks() says how far the range goes. A LASER_ERR_IO
 *     that is not the disc's - a drive not ready in time, a transport
 *     failure - records nothing;
 *   - a block the drive refused, with a positional status: a refused command
 *     is read again in smaller ones down to that block, so that the blocks
 *     before it come back as a short read. A read reaching it stops before
 *     it; one starting on it goes to the drive until the block has been
 *     refused three times, and then gets the status without the drive -
 *     see laser_refused_for_good(). These are also
 *     forgotten when the drive reports no CSS session (LASER_ERR_NO_KEY).
 */
int laser_read_blocks(int token, uint32_t lba, int num_blocks,
                      uint8_t *buffer);

/**
 * laser_read_blocks(), for a read made AHEAD of any request: a window a
 * player fetches because the one before it was read, which nobody waits for
 * and nobody may ever want.
 *
 * Some DVDs carry sectors unreadable on purpose, where no title plays: a
 * player following the disc's navigation never asks for them, but a read
 * ahead walks into them past the end of a cell. laser_read_blocks() there
 * spends its retries, then narrows the failure down to the blocks at fault,
 * for seconds during which the drive serves nobody else.
 *
 * So a chunk that fails here is tried ONCE and given up: no second attempt,
 * no narrowing, no smaller transfers. And NOTHING IS RECORDED: one attempt
 * proves little, a disc read poorly failing one in several. The blocks before
 * the failure are returned as a short read; a failure on the first block is
 * its status, which says only that these blocks are worth asking again, with
 * laser_read_blocks(), once somebody wants them.
 *
 * Everything else is laser_read_blocks(): the return convention, the blocks
 * already known not to read answered without the drive, the terminal
 * statuses, and the abort check of the calling thread - which is how a read
 * ahead is called off when the player jumps elsewhere.
 */
int laser_read_blocks_ahead(int token, uint32_t lba, int num_blocks,
                            uint8_t *buffer);

/**
 * laser_read_blocks(), for a PROBE: a read made to learn what a disc holds -
 * its tables, while it is classified - rather than to play it, which wants
 * an answer soon more than every readable block.
 *
 * A copy-protected DVD carries sectors unreadable on purpose, some in the
 * tables of title sets nobody plays: laser_read_blocks() there sends the
 * drive away and back, tries again and narrows the failure down to the
 * blocks at fault - a quarter of a minute a place on a drive slow to give
 * up, which a classification cannot afford. libdvdread wants the table
 * whole or not at all, and turns to its backup copy.
 *
 * So a chunk the disc fails here - a medium error, or no answer - is tried
 * ONCE, and the blocks it failed on from where the drive stopped are
 * RECORDED as they are, for every consumer of the token: not narrowed down,
 * not sent again, not landed again. A drive's own retries are behind a
 * medium error; a read that may have failed by chance is not worth its cost
 * here. Refusals - a CSS-scrambled sector - are dealt with as by
 * laser_read_blocks(), down to the refused block, which costs no seconds.
 *
 * Everything else is laser_read_blocks(): the return convention, the blocks
 * already known not to read answered without the drive, the terminal
 * statuses, and the abort check of the calling thread.
 */
int laser_read_blocks_probe(int token, uint32_t lba, int num_blocks,
                            uint8_t *buffer);

/**
 * How many blocks from @p lba, at most @p num_blocks, the disc is known not
 * to read: laser_read_blocks() or laser_read_cd_blocks() failed on them with
 * LASER_ERR_IO, and fails at once on them now. 0 if @p lba is not among them,
 * or the token is not registered.
 *
 * For a caller that reads such blocks as zeros rather than fail: after a
 * LASER_ERR_IO, the blocks to fill. 0 after a LASER_ERR_IO means the failure
 * was not the disc's: nothing to fill, the read is to be made again.
 */
int laser_unreadable_blocks(int token, uint32_t lba, int num_blocks);

/**
 * How many blocks of the disc in the drive have been found not to read,
 * since it was put in: every block laser_unreadable_blocks() has come to
 * answer for, counted once, whichever consumer of the token met it. Back to
 * 0 when the disc changes; 0 if the token is not registered.
 *
 * For telling a user how damaged a disc is proving: read before and after a
 * playback, the difference is what that playback found. It is not what it
 * crossed: a block found by an earlier playback, or by a classification, is
 * answered without the drive from then on and is not counted again.
 *
 * It counts what was given up on, which can be more than what is damaged. A
 * medium error is narrowed down to the blocks that do not read; a read the
 * drive did not answer at all is not, each attempt costing its timeout, and
 * counts from the first block that did not arrive to the end of its
 * transfer - up to 32 blocks for one bad sector, as on the sectors a copy
 * protection makes unreadable.
 *
 * The blocks a drive refuses - scrambled, and read without authentication -
 * are not among them: see laser_refused_for_good().
 */
unsigned laser_unreadable_total(int token);

/**
 * Whether the drive has refused the block @p lba often enough that
 * laser_read_blocks() now answers a read starting on it with the refusal,
 * without the drive: 1 if so, 0 otherwise, or if the token is not
 * registered.
 *
 * For a caller that must stop asking: VLC's cache_read filter retries a
 * failed read for as long as the input runs.
 */
int laser_refused_for_good(int token, uint32_t lba);

/**
 * What kind of CD sector laser_read_cd_blocks() should ask the drive for.
 *
 * A SECTOR KIND, NOT A CDB ENCODING. READ CD carries the answer in two
 * unrelated bytes - an Expected Sector Type and a field-selection bitmap -
 * whose legal pairings are a property of the CD format. This library keeps
 * the pairing in one place rather than leaving every caller to get it right.
 *
 * EVERY KIND RETURNS 2352 BYTES PER SECTOR, so buffers and chunking are the
 * same for all, and callers may rely on it: an audio sector is 2352 bytes of
 * user data, a Mode 2 sector reaches 2352 with its headers and EDC/ECC.
 */
typedef enum {
    /** Red Book audio. */
    LASER_CD_SECTOR_AUDIO = 0,

    /** The XA Mode 2 Form 2 sectors that carry a Video CD's MPEG payload.
     * Returns the RAW sector, headers included - the caller is expected to
     * take the 2324 user-data bytes from offset 24 itself, which is what
     * VLC's cdrom.c does for every platform rather than per backend. */
    LASER_CD_SECTOR_MODE2_FORM2,

    /** Whatever the sector turns out to be: MMC's Expected Sector Type 000b,
     * "all types". The drive reads what is there instead of checking it
     * against a declaration first.
     *
     * For a track holding more than one form, which is the ordinary shape of
     * a Video CD: its ISO 9660 filesystem is Mode 2 Form 1 and its MPEG
     * payload Form 2, and a strict bridge refuses a Form 2 read of the
     * entry-points sector (151) with ILLEGAL MODE FOR THIS TRACK.
     *
     * Still 2352 bytes per sector, EDC/ECC included: a raw Form 1 sector is
     * 12 + 4 + 8 + 2048 + 280, a Form 2 one 12 + 4 + 8 + 2324 + 4. The caller
     * strides its buffer and takes the payload from offset 24 as for the
     * declared kinds. */
    LASER_CD_SECTOR_ANY,
} laser_cd_sector_t;

/**
 * Read num_blocks raw 2352-byte CD sectors starting at lba, via READ CD
 * (opcode 0xBE), chunked as needed. Used by VLC's cdda and vcd modules,
 * through cdrom.c.
 *
 * THE SECTOR KIND IS DECLARED, NOT DISCOVERED. The drive checks the Expected
 * Sector Type against the medium and refuses a mismatch rather than
 * converting: audio asked of a data track fails, and the reverse. The caller,
 * which knows from the TOC what it is addressing, makes the declaration; a
 * wrong one is an error, not a degradation. LASER_CD_SECTOR_ANY opts out, for
 * a track holding more than one form.
 *
 * A value outside laser_cd_sector_t is a caller bug, rejected with
 * LASER_ERR_INVALID and an error-level log before the token is looked up.
 *
 * @param sector_type Which kind of sector the addressed track holds.
 * @param buffer      Must be at least num_blocks * 2352 bytes, for any kind.
 * @return Number of blocks actually read (>= 0), or a negative
 *         laser_status_t value on error (cast to int). Short reads and
 *         terminal statuses behave exactly as in laser_read_blocks().
 */
int laser_read_cd_blocks(int token, uint32_t lba, int num_blocks,
                         laser_cd_sector_t sector_type, uint8_t *buffer);

/* ============================================================================
 * DVD region
 * ========================================================================= */

/**
 * Does this drive's region setting forbid the disc currently loaded?
 *
 * ADVISORY, NEVER AN OBSTACLE. A region mismatch stops CSS authentication
 * and nothing else - an unscrambled disc in a mismatched drive still plays -
 * so use this to explain a failure, not to refuse a disc. Everything
 * uncertain answers 0: a drive that will not report its RPC state, a non-DVD
 * medium, a drive that enforces nothing (RPC-1) or has no region set yet, a
 * region-free disc. A wrong check must not condemn a disc that would play.
 *
 * Two commands, the second only if needed: REPORT KEY format 08h for the
 * drive's RPC state, READ DVD STRUCTURE format 01h for the disc's copyright
 * information.
 *
 * The masks are "one bit per region, SET means PROHIBITED", as both
 * structures carry them: a region-1 disc reads 0xFE, a drive set to region 2
 * reads 0xFD. Drive and disc agree when their permitted sets - the
 * complements - intersect. They are handed back raw, for the caller to
 * render.
 *
 * @param token       the registry token; a claim must be held.
 * @param drive_mask  optional, may be NULL. Filled ONLY when this returns
 *                    non-zero.
 * @param disc_mask   likewise.
 * @return non-zero if the drive's region forbids this disc, 0 otherwise -
 *         including every case where the question could not be answered.
 */
int laser_region_mismatch(int token, uint8_t *drive_mask, uint8_t *disc_mask);

/* ============================================================================
 * The medium: what happened to it, and the tray
 *
 * USB Bulk-Only Transport has no way for the drive to speak first, so a
 * change of disc is learnt by asking: laser_media_poll(), every second or
 * two, from whoever wants to follow the drive. One command per call, which
 * does not spin the disc up.
 * ========================================================================= */

/** What the drive reports having happened since the previous poll. */
typedef enum {
    LASER_MEDIA_NO_EVENT = 0,
    /** The eject button was pressed and the drive did not act on it: the
     * tray is locked (laser_media_lock()). */
    LASER_MEDIA_EJECT_REQUEST,
    /** A medium was loaded, or replaced by another: identify it again. */
    LASER_MEDIA_NEW,
    /** The medium was taken out. */
    LASER_MEDIA_REMOVED,
} laser_media_event_t;

/** Whether a medium is in the drive. */
typedef enum {
    /** Not said. Always so from a drive answering GET EVENT STATUS
     * NOTIFICATION, whose "medium present" bit has been seen wrong while a
     * disc spins up: the events are what to act on. */
    LASER_MEDIUM_UNKNOWN = 0,
    LASER_MEDIUM_ABSENT,
    LASER_MEDIUM_PRESENT,
} laser_medium_t;

typedef struct {
    laser_media_event_t event;
    /** 1 if the tray is open, 0 if closed or not known. */
    int tray_open;
    laser_medium_t medium;
} laser_media_status_t;

/**
 * Ask the drive what happened to its medium since the last call.
 *
 * GET EVENT STATUS NOTIFICATION (4Ah), polled, media class: the event, which
 * is reported once and then forgotten, and the tray. A drive that does not
 * implement it is asked TEST UNIT READY instead, from then on: its sense
 * gives the medium and the tray, and a MEDIUM MAY HAVE CHANGED becomes
 * LASER_MEDIA_NEW. That one is a UNIT ATTENTION, consumed by being read:
 * whoever polls is then the one told of a swap.
 *
 * Events are consumed too: several consumers polling one token share them,
 * each seeing only the ones the others have not read. What none of them can
 * miss is laser_media_generation().
 *
 * @param token the registry token; a claim must be held. A poller keeps one
 *              between calls, or each call would register the device anew.
 * @param out   filled on LASER_OK; must not be NULL.
 * @return LASER_OK, LASER_ERR_NO_DEVICE, LASER_ERR_CANCELLED,
 *         LASER_ERR_NO_SUCH_TOKEN, LASER_ERR_INVALID (NULL @p out),
 *         LASER_ERR_BUSY when the drive was busy and the poll not made, or
 *         LASER_ERR_IO when the drive answered neither command.
 */
laser_status_t laser_media_poll(int token, laser_media_status_t *out);

/**
 * Whether the drive answers ready now: one TEST UNIT READY, no wait.
 *
 * For a drive whose readiness wait ended without it, which
 * laser_disc_identify_lang() reports as LASER_DISC_STATE_NOT_READY - one
 * spinning up behind a bridge that answers nothing meanwhile, which the wait
 * gives up on at its first silence. Its media poll answers again before it is ready,
 * and a drive with media events may report no new medium once it is: its
 * event was lost while it said nothing. This says when to identify the disc
 * again; ready, the drive is no longer "not ready" either, and the tray
 * unlock registration left out of the silent drive is sent then.
 *
 * Skipped like a poll when another consumer's command holds the drive, or
 * one failed moments ago: LASER_ERR_BUSY. A UNIT ATTENTION is consumed, and
 * a medium gone or changed raises laser_media_generation().
 *
 * @param token the registry token; a claim must be held.
 * @return 1 if ready, 0 if the drive answered not ready - no medium, tray
 *         open, still loading - or a negative laser_status_t:
 *         LASER_ERR_BUSY, LASER_ERR_NO_DEVICE, LASER_ERR_CANCELLED,
 *         LASER_ERR_NO_SUCH_TOKEN, or LASER_ERR_IO when it answered nothing.
 */
int laser_unit_ready(int token);

/**
 * Start the disc, if the drive has read nothing for 20 seconds: what the
 * next read would do first (see laser_read_blocks()), done before it. For a
 * player resuming after a pause - the drive may have gone to sleep - whose
 * clock would run while its first read waits seconds for the disc to spin:
 * it waits for this first, and plays then.
 *
 * START STOP UNIT, answered once the disc spins: seconds on a drive that
 * went to sleep, at once on one whose disc spins. The next read does not
 * start the disc again. Nothing is sent to a drive whose last readiness
 * wait did not see it ready.
 *
 * @param token the registry token; a claim must be held.
 * @return 1 if the disc was started, 0 if there was no need, or
 *         LASER_ERR_NO_SUCH_TOKEN, LASER_ERR_NO_DEVICE, LASER_ERR_MEDIA_GONE
 *         or LASER_ERR_CANCELLED.
 */
int laser_wake(int token);

/**
 * A count that changes whenever the drive is seen without the medium it had,
 * or with another.
 *
 * A change of medium is reported by the drive ONCE, to whichever command
 * meets it: a read answered LASER_ERR_MEDIA_GONE, a media poll, the readiness
 * wait of laser_disc_identify_lang(). The other consumers of the token see
 * nothing: their next read succeeds, on another disc. This count is how they
 * learn it - take it once the medium is known, when a stream is opened, and
 * compare it before trusting what was learnt of that medium: its size, its
 * blocks, a position in it.
 *
 * Only a change means something, not the value: one swap may raise it more
 * than once, and it starts anywhere. A lookup, no command.
 *
 * NOT RAISED when the drive, becoming ready again after a standby, answers
 * MEDIUM MAY HAVE CHANGED to the very command that woke it: that command is
 * retried, as before. Nor, while the tray is locked (laser_media_lock()), by
 * a drive reporting a new medium at all - a NewMedia event, a MEDIUM MAY HAVE
 * CHANGED - as some do on coming out of standby, for the disc they had: no
 * disc goes in or out of a locked tray.
 *
 * @param token the registry token; a claim must be held.
 * @return the count; 0 for a token that is not registered.
 */
unsigned laser_media_generation(int token);

/**
 * Lock the tray, or unlock it: PREVENT ALLOW MEDIUM REMOVAL. Locked, the
 * eject button only produces LASER_MEDIA_EJECT_REQUEST.
 *
 * The lock is the drive's, not the token's: it outlives the registration,
 * and must be lifted by whoever set it, on every path.
 *
 * While it holds, a new medium the drive reports is taken for the disc
 * already in - see laser_media_generation() - and laser_media_poll() reports
 * no event for it. Until the lock is lifted, or the tray is seen open: a
 * drive reset drops the lock, and a tray found open has none.
 */
laser_status_t laser_media_lock(int token, int locked);

/**
 * Open the tray: START STOP UNIT with LoEj, without waiting for it to open.
 * Refused while the tray is locked.
 */
laser_status_t laser_media_eject(int token);

/**
 * Ask the drive to read no faster than @p times the nominal speed of the
 * medium it holds - a CD's, a DVD's or a Blu-ray's own "1x" - or, with
 * @p times 0, to go back to its own choice.
 *
 * FOR THE NOISE. A drive left to itself spins a disc as fast as it reads
 * it, many times what playing it takes. A film needs a little more than
 * 1x; a Blu-ray up to 1.5x: ask for 2 at least, or the first seek starves
 * the player.
 *
 * A REQUEST, AND NOTHING THE READS DEPEND ON. SET STREAMING is tried, then
 * SET CD SPEED, which many drives take on a DVD as well. A drive rounds to a
 * speed it has; some take the command and ignore it; some forget it when the
 * disc changes or after standing idle. Nothing here reads the speed back.
 *
 * The setting is the drive's, not the token's: every consumer reads at it,
 * and it outlives the registration - give it back, with 0, when done.
 *
 * @param token the registry token; a claim must be held.
 * @param times the multiple of the medium's nominal speed; 0 or less for the
 *              drive's own.
 * @return LASER_OK if the drive took either command; LASER_ERR_REFUSED if it
 *         took neither, or if the medium is not one whose speed is known;
 *         any other laser_status_t.
 */
laser_status_t laser_set_speed(int token, int times);

/**
 * The medium's size in 2048-byte blocks: READ CAPACITY(10).
 *
 * @param num_blocks Set on success: the last block's address plus one.
 * @return LASER_OK, or a laser_status_t. LASER_ERR_IO also for an answer
 *         that cannot be right for an optical disc: too short, the 32-bit
 *         overflow sentinel, or blocks other than 2048 bytes. Every failure
 *         is logged.
 */
laser_status_t laser_capacity(int token, uint32_t *num_blocks);

/* ============================================================================
 * Classifying a result
 * ========================================================================= */

/**
 * Is @p status a statement about the BLOCKS that were asked for, rather than
 * about the drive, the medium or the session?
 *
 * Three statuses are positional - LASER_ERR_SCRAMBLED, LASER_ERR_REGION and
 * LASER_ERR_REFUSED: the drive reached those sectors and declined to hand
 * them over. Another range may well read; the same one will not.
 *
 * The others are not. LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE and
 * LASER_ERR_CANCELLED concern the session or the hardware. LASER_ERR_NO_KEY
 * concerns the authentication state: the same blocks read once a handshake
 * succeeds. LASER_ERR_NO_SUCH_TOKEN and LASER_ERR_INVALID concern the caller.
 *
 * LASER_ERR_IO IS NOT POSITIONAL, though it could go either way: a scratch
 * produces it, and so does a bridge having a bad day. By the time it reaches
 * a caller, the block helpers have already tried smaller transfers, and a
 * caller treating it as positional would start recording sectors as bad on a
 * drive whose whole conversation is failing.
 *
 * Here rather than in each caller, so that a status added later is
 * classified where it is defined.
 *
 * @param status Takes an int, not a laser_status_t, because the callers that
 *        need this hold a value that is either a block count or a status -
 *        the return of laser_read_blocks(). Any value that is not one of the
 *        statuses above, including any non-negative count, answers 0.
 * @return non-zero if positional, 0 otherwise.
 */
int laser_status_is_positional(int status);

#ifdef __cplusplus
}
#endif

#endif /* LASER_H */
