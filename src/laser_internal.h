/*****************************************************************************
 * laser_internal.h: private to liblaser's own sources, never included by
 * callers of laser.h.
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
 *****************************************************************************/

#ifndef LASER_INTERNAL_H
#define LASER_INTERNAL_H

#include <limits.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/types.h>
#include <pthread.h>
#include <libusb.h>

/* For laser_status_t and laser_log_level_t, both of which appear below. */
#include "laser.h"

/* ---------------------------------------------------------------------------
 * Logging, routed through laser_log() to the sink laser_set_log_cb() set.
 *
 * LOGE is for a caller violating the contract of laser.h, or for a bug
 * upstream such as an unbalanced release. LOGW is the hardware misbehaving.
 * ------------------------------------------------------------------------- */
void laser_log(laser_log_level_t level, const char *fmt, ...)
#ifdef __GNUC__
    __attribute__((format(printf, 2, 3)))
#endif
    ;

#define LOGI(...) laser_log(LASER_LOG_INFO,  __VA_ARGS__)
#define LOGW(...) laser_log(LASER_LOG_WARN,  __VA_ARGS__)
#define LOGE(...) laser_log(LASER_LOG_ERROR, __VA_ARGS__)

/* For a device not following the Bulk-Only specification: logged with its USB
 * identity, the key a per-device workaround would match on, and under a
 * "QUIRK?" marker that can be grepped out of a bug report. No device is
 * treated differently because of it; it only collects the evidence. */
#define LOG_QUIRK(entry, fmt, ...) \
    LOGW("QUIRK? usb %04x:%04x bcd %04x: " fmt, \
         (entry)->vid, (entry)->pid, (entry)->bcd_device, \
         ##__VA_ARGS__)

/** Fixed bound on concurrently registered devices, keeping the registry
 * allocation-free. One or two optical drives is the realistic case. */
#define LASER_MAX_DEVICES 8

/* Upper bound on the data phase of one BOT transaction, and the starting
 * value of laser_entry_t::max_transfer_bytes. Set by what USB bulk transfers
 * carry reliably across Android host controllers, far below READ(10)'s own
 * limit. */
#define LASER_MAX_BYTES_PER_TRANSFER  (64 * 1024)

/* Floor of the per-device negotiation: below it, per-command overhead
 * dominates, and a bridge that cannot carry 8 KiB in one command has a
 * problem no tuning will fix. Chunks never go below one block whatever the
 * cap, which matters for READ CD, where this is only three sectors. */
#define LASER_MIN_BYTES_PER_TRANSFER  (8 * 1024)

/* Runs of blocks a disc could not be read in, kept per device: see
 * laser_entry_t::unreadable. The oldest run makes way for a new one. */
#define LASER_UNREADABLE_SLOTS 16

/* Blocks a drive refused to read, kept per device, and how many refusals of
 * one block it takes for a read there to be answered without the drive: see
 * laser_entry_t::refused. */
#define LASER_REFUSAL_SLOTS 16
#define LASER_REFUSAL_MAX_HITS 3

/** Per-device state for USB Mass Storage Bulk-Only Transport (BOT); the
 * protocol itself is in bot.c.
 *
 * THE FIELDS READ WITHOUT A LOCK ARE ATOMIC - each says below why a reader
 * may see it a moment late. That is all they say: a plain int read while
 * another thread writes it is a data race, which the compiler may assume
 * does not happen, whatever the value read. An atomic costs nothing more
 * here: one aligned load or store on every ABI this builds for. Zeroing the
 * slot with the others, in reserve_slot() and release_slot(), sets them to
 * 0: no thread reads an entry then. */
typedef struct {
    /* Is this slot a live, fully set-up registration? Written last by
     * laser_register(), so a slot under construction - which lasts seconds -
     * is never found by laser_pin().
     *
     * Written under g_registry_lock, read under g_table_lock. */
    int in_use;
    int token;

    /* Claims held through laser_acquire() and not yet released. A device is
     * registered only with a claim, so this is 1 when the entry becomes
     * visible, and teardown happens when it falls back to 0.
     *
     * Written and read under g_registry_lock. */
    int refs;

    /* Largest transfer, in BYTES, this device carries: 2048-byte READ(10)
     * blocks and 2352-byte READ CD sectors alike, and bytes are what a bridge
     * reacts to.
     *
     * Starts at LASER_MAX_BYTES_PER_TRANSFER and only ever shrinks, never
     * below LASER_MIN_BYTES_PER_TRANSFER: lowered when smaller transfers read
     * the whole range a larger one failed on, twice, which shows the limit to
     * be the bridge's rather than the disc's or a passing failure's (see
     * read_chunked() and lower_transfer_cap() in read.c). Kept
     * here rather than in a consumer, so that every consumer of the token
     * benefits.
     *
     * Written under learnt_lock, read without it when sizing a chunk: a stale
     * read asks for too much once and fails over to the same negotiation. */
    atomic_int max_transfer_bytes;

    /* Set once the drive has refused a READ CD of audio sectors declared as
     * CD-DA, as malformed: such reads then declare "any type", which it
     * takes. See laser_read_cd_blocks() in read.c. Only goes from 0 to 1,
     * read and written without a lock: a stale read costs one more
     * refusal. */
    atomic_int cdda_any_type;

    /* Largest read, in bytes, this device has completed in one command: a
     * failed transfer no larger than that cannot be the bridge's limit, and
     * read_chunked() does not negotiate over it - the halved read would fail
     * on the same sector, at the cost of a second round of timeouts.
     *
     * Starts at 0 (the slot is zeroed) and only ever grows. Written under
     * learnt_lock, read without it: a stale read negotiates once for
     * nothing. */
    atomic_int largest_ok_bytes;

    /* The size of a transfer that failed once where smaller ones read the
     * same blocks, 0 if none has: the cap is lowered the second time, see
     * lower_transfer_cap() in read.c. Under learnt_lock. */
    int cap_strike_bytes;

    /* Runs of blocks the disc could not be read in - a read failing with
     * LASER_ERR_IO on the disc, the drive answering with a medium error or
     * stuck on them, not for a failure of the drive's or the transport's:
     * their first block and count, 0 blocks for an empty slot, and the slot
     * the next run takes. Each attempt costs
     * a drive stuck on them seconds, over ten behind a stalling bridge, and
     * some protections put such blocks on purpose where no title plays. So a
     * read starting in a run fails at once, and one reaching a run stops
     * short of it - for every consumer of the device, the disc's
     * identification, libdvdcss and each playback alike, until the disc
     * changes. See read_chunked() in read.c.
     *
     * Written and read under learnt_lock. */
    struct {
        uint32_t lba;
        uint32_t count;
    } unreadable[LASER_UNREADABLE_SLOTS];
    unsigned unreadable_next;

    /* The blocks recorded there since the disc was put in, each once: see
     * laser_unreadable_total() in laser.h. Unlike the table, which forgets
     * its oldest range for a new one, it only grows. Under learnt_lock. */
    unsigned unreadable_total;

    /* A drive that lost its way: the disc restarted before the next read
     * sent to it (restart_pending), and the restarts made in the area of
     * the disc around restart_area_lba, at most LASER_RESTARTS_PER_AREA.
     * Forgotten when the disc changes. See land_again() in read.c. Under
     * learnt_lock. */
    int      restart_pending;
    uint32_t restart_area_lba;
    int      restarts_in_area;

    /* The band of the disc being skipped: from band_start to band_end, the
     * last skip band_skip blocks long, 0 when none. A failure in it, or at
     * most LASER_WEAK_ZONE_BLOCKS past it, skips twice as far. Forgotten
     * when the disc changes. See band_skip() in read.c. Under learnt_lock. */
    uint32_t band_start;
    uint32_t band_end;
    uint32_t band_skip;

    /* Where the stream of reads has got to: the block after the last chunk
     * read, or after the last skip; 0 when nothing has been read since the
     * disc changed. A chunk at most LASER_STREAM_GAP_BLOCKS from it carries
     * the stream on; farther, it lands - the start of a playback, a seek.
     * See in_stream() in read.c. Under learnt_lock. */
    uint32_t stream_end;
    /* When stream_end last moved, on CLOCK_MONOTONIC in milliseconds: a
     * stream left alone for LASER_STREAM_IDLE_MS - a pause, a player
     * stopped - no longer carries on, its next read lands. Under
     * learnt_lock. */
    int64_t  stream_at_ms;
    /* When a read was last sent to the drive, on CLOCK_MONOTONIC in
     * milliseconds, whatever came of it; 0 before the first. The first read
     * after LASER_STREAM_IDLE_MS without one starts the disc first - a drive
     * woken by a read alone failed its seeks for minutes. See wake_disc() in
     * read.c. Under learnt_lock. */
    int64_t  last_read_ms;

    /* Single blocks a READ(10) was refused on - a positional status, see
     * laser_status_is_positional() - with the status, and how many times:
     * 0 hits for an empty slot. A read reaching one stops short of it; one
     * starting on it goes to the drive until LASER_REFUSAL_MAX_HITS
     * refusals, and is then answered with the status, without the drive.
     * Forgotten when the disc changes, and when the drive says no CSS
     * session is in force: once authenticated again, the scrambled blocks
     * read. See read_chunked().
     *
     * Written and read under learnt_lock. */
    struct {
        uint32_t lba;
        int      status;
        unsigned hits;
    } refused[LASER_REFUSAL_SLOTS];

    /* Counts the times the drive was seen without the medium it had, or with
     * another: see laser_media_generation() in laser.h. Whoever sees it - a
     * command answered MEDIUM NOT PRESENT or MEDIUM MAY HAVE CHANGED, a
     * readiness wait, a media poll - raises it and empties the two tables
     * above, in laser_disc_changed_locked().
     *
     * Written under io_lock, read without it: a reader that misses a change
     * sees it at its next look. */
    atomic_uint media_generation;

    /* Whether laser_media_lock() locked the tray, and it has not been seen
     * open since: no disc can go in or out meanwhile. A drive coming out of
     * standby reports a new medium - a NewMedia event, a MEDIUM MAY HAVE
     * CHANGED - for the disc it already had; while this is set, that is
     * not taken for a change of disc. Cleared by an unlock, and by a tray
     * seen open, should the drive have dropped the lock - a reset does.
     *
     * Written and read without a lock. */
    atomic_int tray_locked;

    /* Operations in progress on this entry: laser_pin() and laser_unpin().
     * The teardown waits for it to fall to 0 before it frees the slot.
     *
     * Written and read under g_table_lock. */
    int pins;

    /* Raised by the laser_release() that drops the last claim, just before
     * teardown, and never cleared; the slot is memset afterwards. An
     * operation still running on another thread sees it between retry
     * attempts and between chunks, and gives up.
     *
     * Read without any lock, on the transaction path: it only goes from 0 to
     * 1, so a reader that misses it sees it one attempt later. */
    atomic_int cancelled;

    /* Latched once the device is shown to have left the bus, so that every
     * later command on the token fails at once instead of spending a retry
     * budget - about two and a half seconds - to learn the same thing.
     * Terminal: a device back on the bus comes with a new fd, hence a new
     * registration.
     *
     * Read without any lock, on the same terms as `cancelled`. */
    atomic_int device_gone;

    /* Identity of the descriptor at registration, from fstat(), so that
     * laser_acquire() can refuse an fd number the system has recycled while
     * an entry still refers to it - which only a claim never released allows.
     * Zero when fstat() failed. A heuristic: usbfs may reuse inode numbers. */
    dev_t reg_dev;
    ino_t reg_ino;

    /* Dedicated libusb context, never the shared default one: a playback
     * session lasting hours must not share libusb state with a detection
     * scan on another device. */
    libusb_context *ctx;
    libusb_device_handle *handle;

    /* The interface carrying the Bulk-Only function, as chosen by
     * laser_find_bulk_endpoints() - not assumed to be 0. Claim, release, Mass
     * Storage Reset and GET MAX LUN all address this one. */
    uint8_t iface_num;

    unsigned char ep_in;
    unsigned char ep_out;

    /* Set for an interface whose subclass is SFF-8020i (02h) or SFF-8070i
     * (05h): its command blocks are 12 bytes whatever the command, so the
     * 6- and 10-byte CDBs are sent padded with zeros. See
     * laser_find_bulk_endpoints() and laser_bot_send_locked(). Written
     * before the entry is published. */
    int pad_cdb12;

    /* wMaxPacketSize of the bulk pair: 64 at full speed, 512 at high speed,
     * 1024 at SuperSpeed. Read off the descriptor, since
     * libusb_get_device_speed() reports UNKNOWN on some kernels. Used by the
     * throughput check in scsi.c. */
    uint16_t ep_max_packet;

    /* Set when laser_register() detached the kernel driver itself, so that a
     * path giving the device up knows whether there is one to give back. */
    int kernel_driver_detached;

    /* Sustained read throughput, sampled for the one failure that raises no
     * error: an underpowered drive that answers every command correctly,
     * slowly. Written under io_lock; slow_warned latches the single report. */
    uint64_t xfer_bytes;
    uint64_t xfer_us;
    uint64_t xfer_count;
    int      slow_warned;
    /* The block after the last successful read: only a read starting there
     * is sampled, a seek costing what a slow link does. Under io_lock. */
    uint32_t xfer_next_lba;

    uint32_t tag;

    /* USB identity, read at registration from the cached device descriptor,
     * so that log lines name the hardware rather than an fd. */
    uint16_t vid;
    uint16_t pid;
    uint16_t bcd_device;

    /* Set once a residue contradicting a full transfer, or a stalled status
     * phase, has been logged, so that a bridge that always does it is
     * reported once, not on every command. */
    int residue_quirk_logged;
    int csw_stall_quirk_logged;
    /* Likewise for a status sent where the data was expected, and for an
     * empty packet before the status: see laser_bot_send_locked(). */
    int csw_in_data_quirk_logged;
    int csw_empty_quirk_logged;

    /** Nonzero while a probe - a command needing no medium, INQUIRY today -
     * is in flight: shortens the BOT phase timeouts. Set and cleared around
     * the command, under io_lock. */
    int probe_timeouts;

    /** Set by laser_bot_send_locked() when the data phase of a read, given
     * BOT_DATA_TIMEOUT_READ, ran out of that time: the drive had all a read is
     * given, and the read is not sent again. Cleared at the start of every transaction, under
     * io_lock. */
    int read_timed_out;

    /* Logical Unit to address in every CBW. Almost always 0, but a combo
     * enclosure may put its card reader there and the optical drive on
     * another unit. Chosen at registration by laser_probe_lun(). */
    uint8_t lun;

    /* There is deliberately no "last CSW status" field: the status is passed
     * back through laser_bot_send_locked()'s out-parameter, since the
     * REQUEST SENSE that follows a failure would overwrite a shared copy. */

    /* Guards what the reads learnt of the device and of its disc: the two
     * tables above, and the writes to max_transfer_bytes and
     * largest_ok_bytes. A lock of its own, held for a table's length and
     * never across a command: under io_lock, which a command holds through
     * its retries, a reader asking whether a block is known not to read
     * waited for another consumer's read to end - seconds, on the very
     * blocks the tables are there to keep away from.
     *
     * Taken alone, or under io_lock (laser_disc_changed_locked()); nothing
     * is taken under it. */
    pthread_mutex_t learnt_lock;

    /* Serializes BOT transactions on this device - one CBW, its data phase,
     * its CSW, never interleaved - for the whole of laser_scsi_cdb(),
     * retries included. */
    pthread_mutex_t io_lock;

    /* CSS authentication session: exclusion between CONSUMERS, one level
     * above io_lock.
     *
     * Authentication is a sequence whose state lives in the drive between
     * transactions - AGID, challenges, keys. io_lock serializes each step and
     * protects nothing between them: another consumer's AGID request in a gap
     * takes one of the drive's four AGIDs and may invalidate ours. Observed
     * with the media library's preparser opening the same disc on its own
     * thread.
     *
     * Owned by an opaque cookie (the dvdcss_t), not by a thread: a libdvdcss
     * instance issues key commands from several threads over its life, and a
     * pthread mutex must be unlocked by the thread that locked it. */
    pthread_mutex_t css_mtx;
    pthread_cond_t  css_cv;
    int             css_open;
    const void     *css_owner;

    /* How the last readiness wait ended, a LASER_WAIT_* value, and
     * LASER_WAIT_NOT_READY while one runs: anything but LASER_WAIT_READY
     * only on a drive whose last wait ran out, and then why - an empty drive
     * and one that never answered call for different answers in the user
     * interface. Brought up to date by laser_token_settle() for such a
     * drive, and set back to LASER_WAIT_READY by laser_media_poll() on a new
     * medium, which that wait did not see.
     * Registration succeeds either way; laser_disc_identify_lang() reads it to
     * skip probes that would each spend a retry budget for nothing. Written
     * under io_lock, read without it. */
    atomic_int      wait_state;

    /* Set when the last readiness wait ended on a drive answering nothing
     * at all - not even "not ready": one spinning up behind a bridge that
     * does not answer meanwhile, a 152d:0583's taking thirty to forty-five
     * seconds. laser_token_settle() does not wait for such a drive again,
     * see settle_entry() in ready.c. Cleared once the drive answers ready,
     * with the tray unlocked then (laser_allow_medium_removal()). Written
     * and read under io_lock. */
    int             wait_silent;

    /* Set once the drive has failed to answer GET EVENT STATUS NOTIFICATION
     * for the media class: laser_media_poll() then asks TEST UNIT READY. Not
     * locked: a poll that reads it stale asks the 4Ah once more. */
    atomic_int      media_events_unsupported;

    /* When a command last failed an attempt, on CLOCK_MONOTONIC in
     * milliseconds; 0 if none has. A media poll leaves the drive alone for
     * a while after it (see poll_lock() in medium.c). Written and read under
     * io_lock. */
    int64_t         last_failure_ms;

    /* Whether the last media poll found the tray open, for the log to say
     * when it moves: see media_poll_entry(). Read and written by the
     * polls only. */
    atomic_int      tray_open_seen;

    /* Set once the unit's state has come as deferred sense, for the log to
     * say so once: see request_sense_locked(). Under io_lock. */
    int             deferred_state_noted;

    /* Set once a failed read's own medium error has come as deferred sense,
     * likewise: see laser_scsi_cdb(). Under io_lock. */
    int             deferred_medium_noted;

    /* The last read given up unanswered with nothing asked of the drive
     * since - a read made ahead: the sectors a deferred MEDIUM ERROR
     * answered to the next read of them is about, see laser_scsi_cdb_read().
     * A count of 0: none. Under io_lock. */
    uint32_t        unanswered_lba;
    uint32_t        unanswered_count;

    /* The read commands sent since a consumer last came or went, for the
     * log of the next one to go: see laser_log_reads(). Counted without a
     * lock, by commands the drive takes one at a time. */
    atomic_uint     reads_sent;
    atomic_uint     reads_failed;
    atomic_uint     reads_blocks;
    atomic_uint     reads_ms;
    atomic_uint     reads_longest_ms;

    /* The file system laser_fs_close() left mounted for the next
     * laser_fs_open(), NULL for none: see laser_fs_swap_idle(). Under
     * g_table_lock. */
    struct laser_fs *idle_fs;
} laser_entry_t;

/**
 * The entry for a token, pinned, or NULL if it is not registered - or if the
 * laser_release() dropping its last claim has begun.
 *
 * The pointer stays valid until laser_unpin(): the teardown waits for every
 * pin before it frees the slot. So a consumer whose claim is released under
 * it, from another thread, ends its operation in a live entry - with
 * LASER_ERR_CANCELLED at its next checkpoint - rather than in a slot zeroed
 * or given to another device. Pins nest: laser_read_blocks() holds one over
 * those of its commands.
 *
 * NEVER HELD ACROSS A CALL THAT MAY TAKE g_registry_lock - laser_acquire(),
 * laser_release() - which the teardown holds while it waits.
 *
 * The only way in, apart from laser_acquire(): a command on an unclaimed token
 * is a caller bug, reported as such rather than registering a device nobody
 * will release.
 */
laser_entry_t *laser_pin(int token);

/** Lets go of an entry laser_pin() returned. NULL is accepted, and ignored. */
void laser_unpin(laser_entry_t *entry);

/**
 * Leaves @p fs mounted under @p token, for the next laser_fs_open() to take,
 * and returns what was there - the caller's from then on, NULL for nothing.
 * With @p fs NULL, only takes it. Whoever takes it has it alone.
 *
 * Kept with the registration, and freed at its teardown: a token used again
 * for another device never finds it. Returns @p fs itself on a token not
 * registered, or being released.
 */
struct laser_fs *laser_fs_swap_idle(int token, struct laser_fs *fs);

/** Frees a file system without leaving it mounted - fs.c. Sends nothing to
 * the drive. NULL is accepted, and ignored. */
void laser_fs_free(struct laser_fs *fs);

/**
 * Mark this entry cancelled, and test that mark.
 *
 * Set only by the laser_release() that drops the last claim, just before
 * it waits for the operations in flight and tears down. Tested without a
 * lock, by the retry loop, the chunk loops and the readiness wait
 * (see laser_entry_t::cancelled) - though not at registration, where that
 * wait runs on an entry not yet published, that only its own thread's abort
 * check can stop.
 */
void laser_set_cancelled(laser_entry_t *entry);
int  laser_is_cancelled(const laser_entry_t *entry);

/**
 * Is a CSS session open on this entry, by any consumer?
 *
 * Deliberately not "is it mine": the rule enforced is that no key command
 * touches authentication state without SOME declared session. Ownership is
 * checked by cookie at end().
 */
int laser_css_session_is_open(laser_entry_t *entry);

/**
 * Does this CDB change the drive's CSS authentication state?
 *
 * Keyed on the key FORMAT, not the opcode: REPORT KEY and READ DVD STRUCTURE
 * each carry both state-changing steps and read-only queries that libdvdcss
 * issues outside any session. The answer decides two things: whether a
 * session is required, and whether a retry is safe.
 */
int laser_cdb_changes_css_state(const uint8_t *cdb, int cdb_len);

/**
 * Select this device's Bulk-Only mass storage interface (class 0x08,
 * protocol 0x50) and its bulk IN/OUT pair, filling entry->iface_num,
 * entry->ep_in, entry->ep_out and entry->ep_max_packet.
 *
 * Runs before the interface is claimed, since it says which one to claim;
 * reading the configuration descriptor needs no claim.
 *
 * @return 0 on success, -1 if the device exposes no such interface.
 */
int laser_find_bulk_endpoints(laser_entry_t *entry);

/**
 * Bulk-Only Mass Storage Reset (class request to entry->iface_num), then
 * clear_halt on both endpoints, putting the device's BOT state machine in a
 * known state. Best-effort: some drives do not implement the reset, and the
 * clear_halt calls help regardless.
 */
void laser_mass_storage_reset(laser_entry_t *entry);

/**
 * GET MAX LUN (class request to entry->iface_num): the number of the
 * device's last logical unit, 0 for a single unit; -1 if the device stalled
 * the request or did not answer it, which the class specification reads as
 * a single unit.
 */
int laser_get_max_lun(laser_entry_t *entry);

/**
 * Unlock the tray: PREVENT ALLOW MEDIUM REMOVAL with Prevent = 00b.
 *
 * Linux's sr driver locks the tray while the disc is mounted, and unlocks it
 * on unmount. Once registration has detached that driver, its unlock can no
 * longer reach the drive, and the lock - held by the drive's firmware - would
 * outlive VLC until the drive is unplugged. So would a lock a consumer set
 * (laser_media_lock()) in a process killed before it lifted it: the next
 * process finds the kernel driver already detached, and the tray locked.
 * Called at every registration, after the readiness wait - but not on a drive
 * that answered nothing to it: then once it answers ready, to
 * laser_token_settle() or laser_unit_ready().
 * Best-effort; takes entry->io_lock.
 */
void laser_allow_medium_removal(laser_entry_t *entry);

/**
 * Wake the drive and wait for its medium to become ready, before any read.
 * Called at registration, after laser_probe_lun() has found a unit that
 * answers, and again by laser_token_settle(). Best-effort: a drive that never
 * reports ready is still registered, laser_entry_t::wait_state saying why.
 *
 * Bounded in real time by LASER_SPINUP_MAX_WALL_MS (15 s), raised to
 * LASER_BECOMING_READY_MAX_WALL_MS (30 s) for a drive that says it is becoming
 * ready. A working drive returns within a few seconds, or within the time it
 * takes to load a disc just inserted. See ready.c.
 *
 * Given up, on any of its rounds, when the token is cancelled or the calling
 * thread's abort check says to stop: nothing is then known of the drive, and
 * laser_entry_t::wait_state is left saying so - LASER_WAIT_READY, the value
 * before any wait - for the next laser_token_settle() to wait again rather
 * than take the drive for one that never became ready.
 *
 * @return 0 when the wait ran to its end, whatever it found; non-zero when
 *         it was given up.
 */
int laser_wait_until_ready(laser_entry_t *entry);

/* Reads and drops the media events the drive holds, if its disc is ready.
 *
 * For the end of a registration. A drive connected with a disc inside holds
 * the "new media" of its own power-up, and gives it to the first
 * laser_media_poll(), seconds later: the event of a disc already found and
 * being read, taken there for another disc - its consumers told that it
 * changed, and a stream on it stopped.
 *
 * Not for a drive whose disc is not ready: the event to come is then the
 * news that it is. */
void laser_drop_media_events(laser_entry_t *entry);

/**
 * On a token already registered, one TEST UNIT READY, then
 * laser_wait_until_ready() if the unit is not ready - for a drive whose
 * last wait ran out, only if that wait and this command both went
 * unanswered: a drive still spinning up in silence.
 *
 * The wait at registration does not cover a disc swapped while the device
 * stays registered - a paused playback holding it: the new disc may still be
 * loading, and its UNIT ATTENTION is still pending, which the command layer
 * reports as LASER_ERR_MEDIA_GONE without retrying. laser_disc_identify_lang()
 * calls this first, at the cost of one command on a ready drive.
 *
 * Does nothing for a token not registered, cancelled, or whose device is
 * gone.
 */
void laser_token_settle(int token);

/** How a readiness wait ended: laser_entry_t::wait_state. */
enum {
    /** The unit answered ready. Also the value before any wait. */
    LASER_WAIT_READY = 0,
    /** MEDIUM NOT PRESENT, tray closed: an empty drive, or one that could
     * not read the disc it holds. */
    LASER_WAIT_NO_MEDIUM,
    /** MEDIUM NOT PRESENT, tray open. */
    LASER_WAIT_TRAY_OPEN,
    /** Anything else: the drive never said ready, nor why not, before the
     * ceiling - or it left the bus. */
    LASER_WAIT_NOT_READY,
};

/**
 * How the last readiness wait of the drive behind @p token ended, a
 * LASER_WAIT_* value: laser_entry_t::wait_state, for a caller that has no
 * business with the entry. LASER_WAIT_NOT_READY for a token that is not
 * registered.
 */
int laser_wait_state(int token);

/** What kind of medium the drive holds, by its current profile. */
typedef enum {
    /** The drive did not answer, reported no current profile, or reported
     * one this library does not classify. */
    LASER_FAMILY_UNKNOWN = 0,
    LASER_FAMILY_CD,
    LASER_FAMILY_DVD,
    LASER_FAMILY_BD,
} laser_family_t;

/**
 * Ask the drive for its current profile (MMC GET CONFIGURATION, feature
 * header bytes 6-7), and log it. This is what tells a CD from a DVD or a BD:
 * READ TOC cannot, since drives answer it on every medium, making a
 * single-track TOC up for a DVD or a BD. Pre-MMC-3 drives may not implement
 * the command, hence LASER_FAMILY_UNKNOWN as a fallback rather than a
 * verdict. In medium.c.
 */
laser_family_t laser_medium_family(int token);

/**
 * Where the ISO 9660 volume of the disc in the drive is looked for: the
 * start of the first data track of a CD, from READ TOC, 0 on a DVD or a BD -
 * and on a CD with no data track, or a drive that would not say. One GET
 * CONFIGURATION, and READ TOC on a CD. In disc.c, for fs.c.
 */
uint32_t laser_first_data_lba(int token);

/**
 * Where the last session of a multisession disc starts - a CD, a DVD or a
 * BD burnt in several goes - from READ TOC's session information: the
 * start of that session's first track, when it is a data track. 0 for a
 * disc of one session, a last session of audio, or a drive that would not
 * say. One READ TOC. In disc.c, for fs.c: a multisession disc's last
 * session holds its ISO 9660 volume as it now is, the earlier ones what it
 * was.
 */
uint32_t laser_last_session_lba(int token);

/** Answers of laser_probe_lun(). */
enum {
    /** INQUIRY says direct-access block device. Not an optical drive. */
    LASER_OPTICAL_NO = 0,
    /** INQUIRY answered, with a type that does not rule an optical drive
     * out. */
    LASER_OPTICAL_YES = 1,
    /** INQUIRY went unanswered on every unit. */
    LASER_OPTICAL_NO_ANSWER = -1,
    /** The device left the bus during the probe. */
    LASER_OPTICAL_GONE = -2,
    /** The calling thread's abort check said to stop, between two INQUIRY
     * attempts: nothing is known of the device. */
    LASER_OPTICAL_CANCELLED = -3,
};

/**
 * Work out which Logical Unit is the optical drive, store it in entry->lun,
 * and say whether there is one.
 *
 * Issues GET MAX LUN, then an INQUIRY per unit, under the short probe
 * timeouts, keeping the first unit whose peripheral device type is CD/DVD.
 * Falls back to LUN 0 whenever anything is unsupported or inconclusive - as
 * the class specification prescribes for a device that stalls GET MAX LUN,
 * and as is right for the many drives with a single unit.
 *
 * Only a direct-access block device is rejected: a card reader, identical to
 * a drive in its USB descriptors, answers that, as does a USB key. Any other
 * type is accepted, INQUIRY data not always being truthful.
 *
 * INQUIRY needs no medium, so this runs before laser_wait_until_ready(), and
 * a device that answers it on no unit is not warming up but not talking at
 * all. The caller declines both that and LASER_OPTICAL_GONE, handing the
 * device back to the kernel - the only agent able to reset it.
 *
 * @return LASER_OPTICAL_YES, LASER_OPTICAL_NO, LASER_OPTICAL_NO_ANSWER,
 *         LASER_OPTICAL_GONE or LASER_OPTICAL_CANCELLED.
 */
int laser_probe_lun(laser_entry_t *entry);

/* ============================================================================
 * One Bulk-Only transaction (bot.c)
 * ========================================================================= */

/** Raw bCSWStatus values, as reported through laser_bot_send_locked()'s
 * csw_status out-parameter. */
#define USB_BOT_STATUS_PASS        0x00
#define USB_BOT_STATUS_FAIL        0x01
/* Host and device disagree about the transfer badly enough that the device's
 * state machine is out of sync. BBB 6.7 requires a Reset Recovery before any
 * further command; clearing a stalled endpoint is not enough. */
#define USB_BOT_STATUS_PHASE_ERROR 0x02

/** The command was never executed: its CBW did not go out, or went out
 * incomplete or was stalled - in which case the Reset Recovery BBB requires
 * has been performed. Replaying it is always safe. */
#define BOT_FAIL_NOT_SENT    (-2)

/** The transaction ended in a state requiring a Reset Recovery, which
 * laser_bot_send_locked() has already performed. A retry is allowed but
 * counted: a device landing here repeatedly is broken, not busy. */
#define BOT_FAIL_PHASE_ERROR (-3)

/** The device is no longer on the bus. No wait or retry can help, and every
 * further command would cost a full set of USB timeouts. */
#define BOT_FAIL_NO_DEVICE   (-4)

/** A read's data phase given up on while the drive had sent nothing, because
 * laser_must_stop() said so - the token cancelled, or the calling thread's
 * abort check: the Reset Recovery BBB requires has been performed. Says
 * nothing of the sectors. */
#define BOT_FAIL_CANCELLED   (-5)

/** laser_bot_send_locked()'s data_timeout_ms for a read of the disc: its data
 * phase gets READ_DATA_PHASE_TIMEOUT_MS, waited for in slices between which
 * laser_must_stop() is asked - see bot.c. */
#define BOT_DATA_TIMEOUT_READ  UINT_MAX

/**
 * Perform exactly one Bulk-Only transaction: CBW, data phase in either
 * direction, CSW - and, where BBB requires it, the Reset Recovery that must
 * follow before any other command is sent.
 *
 * Knows nothing about what the CDB means, but for the one command whose
 * status takes long (see bot.c); retries, sense data and idempotency are scsi.c's, decided on this return value:
 *
 *   0                     the command completed and the CSW says PASS
 *   BOT_FAIL_NOT_SENT     the drive never executed it; replay is free
 *   BOT_FAIL_PHASE_ERROR  host and device disagreed; recovery already done
 *   BOT_FAIL_NO_DEVICE    the device is gone; no budget can help
 *   BOT_FAIL_CANCELLED    a read given up on, asked to stop; recovery done
 *   -1                    anything else: the CBW went out, so the drive HAS
 *                         received the command and may have executed it, in
 *                         full or in part, even though we failed to read the
 *                         data phase or the CSW. Replaying is only safe for
 *                         commands that are idempotent.
 *
 * @param data_timeout_ms how long the data phase may take: 0 for the usual
 *        time, BOT_DATA_TIMEOUT_READ for a read of the disc, or a time in
 *        milliseconds. A probe's, shorter, takes over any of them: see
 *        laser_entry_t::probe_timeouts.
 * @param csw_status optional, may be NULL. Receives the raw bCSWStatus of
 *        THIS call, or -1 when no valid CSW was received, in which case
 *        REQUEST SENSE has no completed command to explain. An out-parameter
 *        rather than a field on `entry`, since the REQUEST SENSE following a
 *        FAIL goes through this same function.
 *
 * Caller MUST already hold entry->io_lock.
 */
int laser_bot_send_locked(laser_entry_t *entry,
                          const uint8_t *cdb, int cdb_len,
                          uint8_t *data, int data_len, int data_in,
                          unsigned data_timeout_ms,
                          int *actual_len, int *csw_status);

#endif /* LASER_INTERNAL_H */
