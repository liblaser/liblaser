/*****************************************************************************
 * read.c: block reads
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
 * laser_read_blocks() and laser_read_cd_blocks(): a read of any length cut
 * into transfers the bridge accepts, through laser_scsi_cdb(), and what the
 * reads learn of the device on the way - the largest transfer it takes, and
 * the blocks known not to read (laser_unreadable_blocks(),
 * laser_refused_for_good()), kept until the disc changes.
 *****************************************************************************/

#include <stdlib.h>
#include <string.h>

#include "laser.h"
#include "laser_internal.h"
#include "scsi_internal.h"

/* ============================================================================
 * Public: LBA-aware chunked block reads
 * ============================================================================ */

/* A chunk the drive answered with a medium error is narrowed down to the
 * blocks that do not read - see read_chunked() - down to this many blocks,
 * and for this long at most from the first failure: a bridge stalling
 * seconds on each medium error would otherwise turn a scratch into half a
 * minute of halving. */
#define LASER_MEDIUM_NARROW_MIN_BLOCKS 4
#define LASER_MEDIUM_NARROW_MAX_MS     5000

/* A medium error is read again once after the drive has been this many
 * blocks away and come back - see read_chunked(): 128 MiB, a long seek on
 * any disc, and across a dual-layer BD's layers from its end. */
#define LASER_LAND_AGAIN_DISTANCE 65536

/* A medium error at most this many blocks past a range recorded unreadable
 * is the same damaged stretch - a scratch along the track, a protection's
 * region - and is skipped rather than narrowed down: see read_chunked(). The
 * first skip as long as the range before it, this many at most: 2 MiB, a
 * second of a BD's film; the next ones doubling, see LASER_SKIP_BLOCKS. */
#define LASER_STRETCH_GAP_BLOCKS  64
#define LASER_STRETCH_MAX_BLOCKS  1024

/* A READ(10) failing in the middle of a stream of reads, or landing at most
 * LASER_NEAR_BAD_BLOCKS blocks past a range recorded unreadable, is skipped
 * at once rather than tried again: LASER_SKIP_BLOCKS blocks from where it
 * failed, 512 KiB, a fraction of a second of a BD's film. See
 * read_chunked().
 *
 * Each skip - a damaged stretch's, a lost drive's, these - starts a band of
 * the disc: a failure in it, or at most LASER_NEAR_BAD_BLOCKS blocks past
 * its end, skips twice as far as the skip before, without limit
 * (band_skip()). A dual-layer BD had three damaged areas, up to tens of
 * thousands of blocks long, which a drive failed on a box, a phone and a PC
 * alike, with failures of up to eleven seconds and readable blocks here and
 * there in them: skips of at most 1024 blocks took minutes there, doubling
 * skips cross an area in a few failures. A band that does not end is
 * skipped to the disc's end, where the read is refused, which ends the
 * title. The cost: up to as many readable blocks as the band held skipped
 * past its end. */
#define LASER_NEAR_BAD_BLOCKS 4096
#define LASER_SKIP_BLOCKS     256

/* A drive lost its way and still fails the blocks after the disc restarted:
 * this many from them are recorded unreadable at once - 4 MiB, a second or
 * two of a BD's film - and the disc restarted again before the next read,
 * for the drive to reach what follows with its bearings. A BD drive on a
 * box failed so in a damaged area at the start of a disc's second layer,
 * which a PC read through with its retries. At most LASER_RESTARTS_PER_AREA restarts within
 * LASER_LAND_AGAIN_DISTANCE blocks: a drive that restarting does not help
 * gives up there, rather than spend a quarter of a minute on each. */
#define LASER_LOST_SKIP_BLOCKS    2048
#define LASER_RESTARTS_PER_AREA   2

/* A chunk at most this many blocks from where the stream of reads has got
 * to carries it on - the reader's reads, the reads made ahead of it, by a
 * few MiB; farther, the drive lands somewhere new. 8 MiB. See in_stream(). */
#define LASER_STREAM_GAP_BLOCKS 4096

/* A stream left alone this long no longer carries on: its next read lands,
 * and is waited for, sent again, landed again, rather than skipped. A pause,
 * or a playback started after a classification: the drive may have spun
 * down meanwhile, and a read going unanswered while it spins up again is not
 * a damaged part of the disc. 20 s: far longer than a stream's reads ever
 * leave between them. See in_stream(). The drive left this long without any
 * read has its disc started before the next: see wake_disc(). */
#define LASER_STREAM_IDLE_MS 20000

/* Build the CDB for one chunk - the only thing the two public helpers below
 * do differently. */
typedef void (*build_read_cdb_fn)(uint8_t *cdb, uint32_t lba, int blocks,
                                  const void *ctx);

/* Record that this device completed a @p bytes read in one command; see
 * laser_entry_t::largest_ok_bytes. */
static void raise_largest_ok(laser_entry_t *entry, int bytes)
{
    if (bytes <= entry->largest_ok_bytes) {
        return;
    }

    pthread_mutex_lock(&entry->learnt_lock);
    if (bytes > entry->largest_ok_bytes) {
        entry->largest_ok_bytes = bytes;
    }
    /* The size that failed once has now read: it was not the bridge. */
    if (bytes >= entry->cap_strike_bytes) {
        entry->cap_strike_bytes = 0;
    }
    pthread_mutex_unlock(&entry->learnt_lock);
}

/* Lower this device's transfer cap to @p bytes, if it is above that. Called
 * once smaller transfers have read the whole range a @p failed_bytes one
 * failed on.
 *
 * THE SECOND TIME ONLY. The cap never goes back up, and one such failure
 * proves little: the first large read after a drive is set up is the likeliest
 * to fail for a reason that has passed by the time the smaller ones are sent,
 * a drive still settling, and it used to halve every command of the
 * registration. The first time is only noted. A bridge that has the limit
 * fails the next large read too, which lowers the cap, at the cost of that
 * one transfer; a large read that succeeds meanwhile clears the note
 * (raise_largest_ok()). */
static void lower_transfer_cap(laser_entry_t *entry, int bytes,
                               int failed_bytes)
{
    pthread_mutex_lock(&entry->learnt_lock);

    const int first = entry->cap_strike_bytes == 0 &&
                      bytes < entry->max_transfer_bytes;
    int lowered = 0;
    if (first) {
        entry->cap_strike_bytes = failed_bytes;
    } else if (bytes < entry->max_transfer_bytes) {
        entry->max_transfer_bytes = bytes;
        entry->cap_strike_bytes = 0;
        lowered = 1;
    }

    pthread_mutex_unlock(&entry->learnt_lock);

    if (first) {
        LOG_QUIRK(entry, "a %d-byte transfer failed where %d-byte ones read "
                         "the same blocks - the device is limited to that if "
                         "it happens again",
                  failed_bytes, bytes);
    }
    if (lowered) {
        LOG_QUIRK(entry, "a %d-byte transfer failed where %d-byte ones read "
                         "the same blocks, limiting this device to %d bytes "
                         "per command from now on",
                  failed_bytes, bytes, bytes);
    }
}

/* Before a chunk of @p *chunk blocks at @p lba, against the blocks the disc
 * is known not to read: laser_entry_t::unreadable, and with @p refusals
 * laser_entry_t::refused.
 *
 * Returns 0 if the chunk may go to the drive, shortened to stop before the
 * first known block after @p lba - or to that one block, for a refusal not
 * yet answered LASER_REFUSAL_MAX_HITS times, so that it is asked again and
 * counted. Otherwise the status to answer without the drive: LASER_ERR_IO in
 * an unreadable run, the refusal's status on a block refused that often. */
static int known_bad_block(laser_entry_t *entry, uint32_t lba, int *chunk,
                           int refusals)
{
    int status = 0;

    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_UNREADABLE_SLOTS && status == 0; i++) {
        const uint32_t bad = entry->unreadable[i].lba;
        const uint32_t count = entry->unreadable[i].count;
        if (count == 0) {
            continue;
        }
        if (lba >= bad && lba - bad < count) {
            status = (int)LASER_ERR_IO;
        } else if (bad > lba && bad - lba < (uint32_t)*chunk) {
            *chunk = (int)(bad - lba);
        }
    }
    for (unsigned i = 0; refusals && i < LASER_REFUSAL_SLOTS && status == 0;
         i++) {
        const uint32_t bad = entry->refused[i].lba;
        if (entry->refused[i].hits == 0) {
            continue;
        }
        if (bad == lba) {
            if (entry->refused[i].hits >= LASER_REFUSAL_MAX_HITS) {
                status = entry->refused[i].status;
            } else {
                *chunk = 1;
            }
        } else if (bad > lba && bad - lba < (uint32_t)*chunk) {
            *chunk = (int)(bad - lba);
        }
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    return status;
}

/* A run touching one already known extends it rather than take a slot: the
 * unreadable sectors a protection puts on a disc come in regions of hundreds,
 * met a few blocks at a time, and sixteen slots of their own would hold the
 * last sixteen reads' worth of one region, the rest asked of the drive
 * again. */
static void remember_unreadable(laser_entry_t *entry, int token, uint32_t lba,
                                int count)
{
    const uint64_t start = lba;
    const uint64_t end = start + (uint64_t)count;
    int merged = 0;

    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_UNREADABLE_SLOTS; i++) {
        const uint64_t run_start = entry->unreadable[i].lba;
        const uint64_t run_end = run_start + entry->unreadable[i].count;
        if (entry->unreadable[i].count == 0 || start > run_end ||
            end < run_start) {
            continue;
        }
        const uint64_t new_start = start < run_start ? start : run_start;
        const uint64_t new_end = end > run_end ? end : run_end;
        /* Counted: the blocks the range gains, not those it already had. */
        entry->unreadable_total += (unsigned)((new_end - new_start) -
                                              (run_end - run_start));
        entry->unreadable[i].lba = (uint32_t)new_start;
        entry->unreadable[i].count = (uint32_t)(new_end - new_start);
        merged = 1;
        break;
    }
    if (!merged) {
        entry->unreadable_total += (unsigned)count;
        entry->unreadable[entry->unreadable_next].lba = lba;
        entry->unreadable[entry->unreadable_next].count = (uint32_t)count;
        entry->unreadable_next = (entry->unreadable_next + 1) %
                                 LASER_UNREADABLE_SLOTS;
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    LOGW("token=%d: LBA %u x %d unreadable, not asked for again until the "
         "disc changes", token, lba, count);
}

/* Whether @p st ends a read whatever else is going on. */
static int read_must_end(laser_status_t st)
{
    return st == LASER_ERR_MEDIA_GONE || st == LASER_ERR_NO_DEVICE ||
           st == LASER_ERR_CANCELLED;
}

/* Stops the disc and starts it again: START STOP UNIT, without IMMED, the
 * stop then the start - each answered once the spindle has stopped or the
 * drive is ready again, and given the time for it (SLOW_CSW_PHASE_TIMEOUT_MS
 * in bot.c). A drive starting a disc focuses and calibrates again, as it
 * does for a disc put in: what brings back one that has lost its way on it.
 * The tray stays as it is.
 *
 * Returns 0, or LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE or
 * LASER_ERR_CANCELLED, which end the read. */
static int restart_disc(laser_entry_t *entry, int token)
{
    static const uint8_t stop[6]  = { 0x1b, 0x00, 0x00, 0x00, 0x00 /* STOP */, 0x00 };
    static const uint8_t start[6] = { 0x1b, 0x00, 0x00, 0x00, 0x01 /* START */, 0x00 };

    if (laser_must_stop(entry)) {
        return (int)LASER_ERR_CANCELLED;
    }
    const int64_t started = laser_monotonic_ms_now();
    laser_status_t st = laser_scsi_cdb(token, stop, sizeof(stop), NULL, 0, 0, NULL);
    if (read_must_end(st)) {
        return (int)st;
    }
    st = laser_scsi_cdb(token, start, sizeof(start), NULL, 0, 0, NULL);
    if (read_must_end(st)) {
        return (int)st;
    }
    LOGI("token=%d: disc stopped and started again (%d ms)%s", token,
         (int)(laser_monotonic_ms_now() - started),
         st == LASER_OK ? "" : ", the start not confirmed");
    return 0;
}

/* Whether the disc may be restarted for a read at @p lba - and counted if
 * so: at most LASER_RESTARTS_PER_AREA times within LASER_LAND_AGAIN_DISTANCE
 * blocks of the first restart of the area. */
static int may_restart(laser_entry_t *entry, uint32_t lba)
{
    int ok = 1;

    pthread_mutex_lock(&entry->learnt_lock);
    const uint32_t area = entry->restart_area_lba;
    const uint32_t distance = lba > area ? lba - area : area - lba;
    if (entry->restarts_in_area == 0 || distance >= LASER_LAND_AGAIN_DISTANCE) {
        entry->restart_area_lba = lba;
        entry->restarts_in_area = 0;
    }
    if (entry->restarts_in_area >= LASER_RESTARTS_PER_AREA) {
        ok = 0;
    } else {
        entry->restarts_in_area++;
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    return ok;
}

/* Whether may_restart() would allow a restart for a read at @p lba, nothing
 * counted. */
static int restarts_left(laser_entry_t *entry, uint32_t lba)
{
    pthread_mutex_lock(&entry->learnt_lock);
    const uint32_t area = entry->restart_area_lba;
    const uint32_t distance = lba > area ? lba - area : area - lba;
    const int left = entry->restarts_in_area == 0 ||
                     distance >= LASER_LAND_AGAIN_DISTANCE ||
                     entry->restarts_in_area < LASER_RESTARTS_PER_AREA;
    pthread_mutex_unlock(&entry->learnt_lock);
    return left;
}

/* A drive found lost after a restart: the disc is restarted again before
 * the next read sent to it - see LASER_LOST_SKIP_BLOCKS. */
static void restart_before_next_read(laser_entry_t *entry)
{
    pthread_mutex_lock(&entry->learnt_lock);
    entry->restart_pending = 1;
    pthread_mutex_unlock(&entry->learnt_lock);
}

/* Restarts the disc if restart_before_next_read() asked for it and the area
 * of @p lba allows it. Returns as restart_disc(). */
static int restart_if_pending(laser_entry_t *entry, int token, uint32_t lba)
{
    pthread_mutex_lock(&entry->learnt_lock);
    const int pending = entry->restart_pending;
    entry->restart_pending = 0;
    pthread_mutex_unlock(&entry->learnt_lock);

    if (!pending) {
        return 0;
    }
    if (!may_restart(entry, lba)) {
        LOGW("token=%d: LBA %u: the drive lost its way again here, not "
             "restarting the disc another time", token, lba);
        return 0;
    }
    LOGI("token=%d: LBA %u: restarting the disc before reading on", token, lba);
    return restart_disc(entry, token);
}

/* One block read at @p away, into a buffer of its own and for nothing else,
 * through the command layer's own retries: a seek. Its outcome does not
 * matter, but whether the drive failed to read it - a medium error, or no
 * answer - which says @p *lost: block 0 of a disc reads. Past the end of a
 * small disc, it is refused at once, which is a seek all the same.
 *
 * Returns 0, or LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE or
 * LASER_ERR_CANCELLED, which end the read. */
static int seek_to(int token, uint32_t away, int block_size, int cdb_len,
                   build_read_cdb_fn build_cdb, const void *ctx, int *lost)
{
    *lost = 0;
    uint8_t *scratch = malloc((size_t)block_size);
    if (scratch == NULL) {
        return 0;
    }
    uint8_t cdb[16];
    memset(cdb, 0, sizeof(cdb));
    build_cdb(cdb, away, 1, ctx);
    int actual_len = 0;
    laser_failure_t why;
    const laser_status_t st =
        laser_scsi_cdb_read(token, cdb, cdb_len, scratch, block_size,
                            /* data_in = */ 1, &actual_len, 1, 1, &why);
    free(scratch);
    if (read_must_end(st)) {
        return (int)st;
    }
    *lost = st == LASER_ERR_IO && (why.cause == LASER_FAILURE_MEDIUM ||
                                   why.cause == LASER_FAILURE_NO_ANSWER);
    return 0;
}

/* Sends the drive away from @p lba and lets it come back: one block read
 * LASER_LAND_AGAIN_DISTANCE blocks off - block 0, or past @p lba near the
 * start of the disc. Nothing recorded.
 *
 * A DRIVE FAILING THAT BLOCK TOO HAS LOST ITS WAY: block 0 reads on any disc.
 * A BD drive reading across into a disc's second layer failed there - at
 * the same place on a PC as on a box - and from then on read nothing, block
 * 0 included, every skip past the failure costing seconds for nothing. The
 * same place reached directly, from elsewhere, read. So the disc is stopped
 * and started again (restart_disc()), the drive sent away once more, and the
 * caller reads the blocks again: reached directly, after the restart -
 * LASER_RESTARTS_PER_AREA times at most in one area of the disc.
 *
 * Returns 0, 1 if the drive was found lost - the disc restarted, or not
 * allowed to be again - or LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE or
 * LASER_ERR_CANCELLED, which end the read. */
static int land_again(laser_entry_t *entry, int token, uint32_t lba,
                      int block_size, int cdb_len, build_read_cdb_fn build_cdb,
                      const void *ctx)
{
    if (laser_must_stop(entry)) {
        return (int)LASER_ERR_CANCELLED;
    }
    const uint32_t away = lba >= LASER_LAND_AGAIN_DISTANCE
                        ? 0 : lba + LASER_LAND_AGAIN_DISTANCE;

    const int64_t started = laser_monotonic_ms_now();
    int lost = 0;
    int restarted = 0;
    int r = seek_to(token, away, block_size, cdb_len, build_cdb, ctx, &lost);
    if (r < 0) {
        return r;
    }
    if (lost && !may_restart(entry, lba)) {
        LOGW("token=%d: LBA %u: the drive failed LBA %u too - lost its way "
             "again here, not restarting the disc another time", token, lba,
             away);
        return 1;
    }
    if (lost) {
        LOGW("token=%d: LBA %u: the drive failed LBA %u too - lost its way, "
             "stopping and starting the disc", token, lba, away);
        r = restart_disc(entry, token);
        if (r < 0) {
            return r;
        }
        restarted = 1;
        r = seek_to(token, away, block_size, cdb_len, build_cdb, ctx, &lost);
        if (r < 0) {
            return r;
        }
    }

    LOGI("token=%d: LBA %u: away to LBA %u and back (%d ms)%s, reading it "
         "again", token, lba, away,
         (int)(laser_monotonic_ms_now() - started),
         lost ? ", failing it still" : "");
    return restarted;
}

/* The length of the range recorded unreadable that holds @p lba, or ends at
 * most LASER_STRETCH_GAP_BLOCKS blocks before it - the longest, if several
 * do; 0 if none: @p lba is then not in a damaged stretch already met. */
static uint32_t stretch_before(laser_entry_t *entry, uint32_t lba)
{
    uint32_t longest = 0;

    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_UNREADABLE_SLOTS; i++) {
        const uint64_t start = entry->unreadable[i].lba;
        const uint32_t count = entry->unreadable[i].count;
        if (count == 0 || lba < start ||
            lba > start + count + LASER_STRETCH_GAP_BLOCKS) {
            continue;
        }
        if (count > longest) {
            longest = count;
        }
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    return longest;
}

/* Whether a chunk at @p lba carries on the stream of reads - see
 * laser_entry_t::stream_end - rather than land somewhere new: near where it
 * has got to, and not left alone for LASER_STREAM_IDLE_MS. */
static int in_stream(laser_entry_t *entry, uint32_t lba)
{
    pthread_mutex_lock(&entry->learnt_lock);
    const uint32_t end = entry->stream_end;
    const int64_t at = entry->stream_at_ms;
    pthread_mutex_unlock(&entry->learnt_lock);

    if (end == 0) {
        return 0;
    }
    if (laser_monotonic_ms_now() - at > LASER_STREAM_IDLE_MS) {
        return 0;
    }
    const uint32_t distance = lba > end ? lba - end : end - lba;
    return distance <= LASER_STREAM_GAP_BLOCKS;
}

/* The stream of reads has got to @p end. */
static void stream_reached(laser_entry_t *entry, uint32_t end)
{
    const int64_t now = laser_monotonic_ms_now();

    pthread_mutex_lock(&entry->learnt_lock);
    entry->stream_end = end;
    entry->stream_at_ms = now;
    pthread_mutex_unlock(&entry->learnt_lock);
}

/* Starts the disc before a read, when the drive has had none for
 * LASER_STREAM_IDLE_MS: START STOP UNIT, START, without IMMED - answered once
 * the disc spins, through the command layer's wait for a drive becoming
 * ready, and its retries for one answering nothing meanwhile.
 *
 * A drive that went to sleep and is woken by a read alone may come back only
 * halfway: a BD drive read block 0 after one failure, then failed every seek
 * into the disc's second layer with NO SEEK COMPLETE, for minutes, a damaged
 * disc to all appearances - until a classification, starting the disc, woke
 * it properly. Asked of a drive whose disc already spins, it is answered at
 * once.
 *
 * Once per idle period, whatever the number of consumers: the first read
 * after it claims the wake-up. Not while the last readiness wait has not seen
 * the drive ready - one spinning up in silence is left to it, see
 * laser_token_settle().
 *
 * Also asked for on its own, by laser_wake().
 *
 * Returns 1 if the disc was started, 0 if there was no need, or
 * LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE or LASER_ERR_CANCELLED, which
 * end the read. */
static int wake_disc(laser_entry_t *entry, int token)
{
    static const uint8_t start[6] = { 0x1b, 0x00, 0x00, 0x00, 0x01 /* START */, 0x00 };

    const int64_t now = laser_monotonic_ms_now();
    pthread_mutex_lock(&entry->learnt_lock);
    const int first = entry->last_read_ms == 0;
    const int64_t idle_ms = now - entry->last_read_ms;
    const int idle = idle_ms > LASER_STREAM_IDLE_MS;
    if (idle) {
        entry->last_read_ms = now;
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    if (!idle || atomic_load(&entry->wait_state) != LASER_WAIT_READY) {
        return 0;
    }
    if (laser_must_stop(entry)) {
        return (int)LASER_ERR_CANCELLED;
    }
    const laser_status_t st = laser_scsi_cdb(token, start, sizeof(start), NULL,
                                             0, 0, NULL);
    if (read_must_end(st)) {
        return (int)st;
    }
    const int64_t took = laser_monotonic_ms_now() - now;
    if (first) {
        LOGI("token=%d: first read: disc started first (%lld ms)%s", token,
             (long long)took, st == LASER_OK ? "" : ", the start not confirmed");
    } else {
        LOGI("token=%d: no read for %llds: disc started first (%lld ms)%s",
             token, (long long)(idle_ms / 1000), (long long)took,
             st == LASER_OK ? "" : ", the start not confirmed");
    }
    return 1;
}

int laser_wake(int token)
{
    laser_entry_t *entry = laser_pin(token);
    if (entry == NULL) {
        return (int)LASER_ERR_NO_SUCH_TOKEN;
    }
    int r = wake_disc(entry, token);
    laser_unpin(entry);
    return r;
}

/* How many blocks from @p lba a skip records: @p first, or twice the skip
 * before if @p lba is in the band being skipped or at most
 * LASER_NEAR_BAD_BLOCKS past it - see LASER_SKIP_BLOCKS. Never past the
 * last block an LBA can name. */
static int band_skip(laser_entry_t *entry, uint32_t lba, int first)
{
    uint64_t skip = (uint64_t)first;
    const int64_t now = laser_monotonic_ms_now();

    pthread_mutex_lock(&entry->learnt_lock);
    if (entry->band_skip != 0 && lba >= entry->band_start &&
        lba <= (uint64_t)entry->band_end + LASER_NEAR_BAD_BLOCKS) {
        if ((uint64_t)entry->band_skip * 2 > skip) {
            skip = (uint64_t)entry->band_skip * 2;
        }
    } else {
        entry->band_start = lba;
    }
    if (skip > (uint64_t)UINT32_MAX - lba) {
        skip = (uint64_t)UINT32_MAX - lba;
    }
    if (skip > INT32_MAX) {
        skip = INT32_MAX;
    }
    entry->band_end = lba + (uint32_t)skip;
    entry->band_skip = (uint32_t)skip;
    /* Reading on after the skip carries the stream on. */
    entry->stream_end = entry->band_end;
    entry->stream_at_ms = now;
    pthread_mutex_unlock(&entry->learnt_lock);

    return (int)skip;
}

/* A medium error at @p lba, in a damaged stretch whose recorded range before
 * it holds @p stretch blocks: the blocks from @p lba are recorded unreadable
 * without asking the drive for them - as many as @p stretch, at least the
 * @p chunk that failed, LASER_STRETCH_MAX_BLOCKS at most; or more in a band
 * already being skipped, see band_skip(). For any read, a CD's included. */
static void skip_stretch(laser_entry_t *entry, int token, uint32_t lba,
                         int chunk, uint32_t stretch)
{
    uint32_t skip = stretch;
    if (skip < (uint32_t)chunk) {
        skip = (uint32_t)chunk;
    }
    if (skip > LASER_STRETCH_MAX_BLOCKS) {
        skip = LASER_STRETCH_MAX_BLOCKS;
    }
    skip = (uint32_t)band_skip(entry, lba, (int)skip);
    LOGI("token=%d: LBA %u: a medium error %u block(s) into a damaged "
         "stretch, skipping %u blocks", token, lba, stretch, skip);
    remember_unreadable(entry, token, lba, (int)skip);
}

/* Whether a range recorded unreadable holds @p lba or ends at most
 * LASER_NEAR_BAD_BLOCKS blocks before it. */
static int near_unreadable(laser_entry_t *entry, uint32_t lba)
{
    int found = 0;

    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_UNREADABLE_SLOTS && !found; i++) {
        const uint64_t start = entry->unreadable[i].lba;
        const uint32_t count = entry->unreadable[i].count;
        found = count != 0 && lba >= start &&
                lba <= start + count + LASER_NEAR_BAD_BLOCKS;
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    return found;
}

/* Whether a READ(10) failing at @p lba is skipped at once rather than tried
 * again - see "a read failing in a stream is skipped" in read_chunked() -
 * and where it failed, for the log: in the middle of a stream of reads, or
 * landing near blocks recorded unreadable. NULL if it is tried again.
 * @p no_seek: a medium error answered NO SEEK COMPLETE, after which a drive
 * that may have lost its way lands again while the area allows a restart,
 * which finds out. */
static const char *skip_at_once(laser_entry_t *entry, uint32_t lba,
                                int no_seek)
{
    if (no_seek && restarts_left(entry, lba)) {
        return NULL;
    }
    if (in_stream(entry, lba)) {
        return "in the middle of a stream";
    }
    if (near_unreadable(entry, lba)) {
        return "near blocks found unreadable";
    }
    return NULL;
}

/* A READ(10) failing from @p lba - not answered in a read's whole time, or a
 * medium error, as @p what says - @p where skip_at_once() says: a band
 * skipped - LASER_SKIP_BLOCKS blocks, at least the @p chunk that failed,
 * more in a band already being skipped, see band_skip(). */
static void skip_band(laser_entry_t *entry, int token, uint32_t lba,
                      int chunk, const char *what, const char *where)
{
    const int skip = band_skip(entry, lba,
                               chunk > LASER_SKIP_BLOCKS
                               ? chunk : LASER_SKIP_BLOCKS);
    LOGI("token=%d: LBA %u: %s %s, skipping %d blocks", token, lba, what,
         where, skip);
    remember_unreadable(entry, token, lba, skip);
}

/* A READ(10) of the single block @p lba was refused with @p status. Logged
 * once per block. */
static void remember_refusal(laser_entry_t *entry, int token, uint32_t lba,
                             int status)
{
    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_REFUSAL_SLOTS; i++) {
        if (entry->refused[i].hits > 0 && entry->refused[i].lba == lba) {
            /* Saturating: a wrap would unlatch. */
            if (entry->refused[i].hits < LASER_REFUSAL_MAX_HITS) {
                entry->refused[i].hits++;
            }
            pthread_mutex_unlock(&entry->learnt_lock);
            return;
        }
    }

    /* The least-refused block makes way. */
    unsigned slot = 0;
    for (unsigned i = 1; i < LASER_REFUSAL_SLOTS; i++) {
        if (entry->refused[slot].hits == 0) {
            break;      /* an empty slot is as good as it gets */
        }
        if (entry->refused[i].hits < entry->refused[slot].hits) {
            slot = i;
        }
    }
    entry->refused[slot].lba = lba;
    entry->refused[slot].status = status;
    entry->refused[slot].hits = 1;
    pthread_mutex_unlock(&entry->learnt_lock);

    switch (status) {
    case LASER_ERR_REGION:
        LOGE("token=%d: this disc's region does not match the drive's. This "
             "is NOT an authentication problem and no key exchange will fix "
             "it.", token);
        break;
    case LASER_ERR_SCRAMBLED:
        LOGW("token=%d: the drive refuses to read LBA %u - CSS-scrambled "
             "content on a drive that has not been authenticated. Reads "
             "elsewhere on the disc are unaffected.", token, lba);
        break;
    default:
        LOGW("token=%d: the drive refuses to read LBA %u and will not explain "
             "why (status %d). Reads elsewhere on the disc are unaffected.",
             token, lba, status);
        break;
    }
}

static void forget_refusals(laser_entry_t *entry, int token, const char *why)
{
    int count = 0;

    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_REFUSAL_SLOTS; i++) {
        count += entry->refused[i].hits > 0;
    }
    memset(entry->refused, 0, sizeof(entry->refused));
    pthread_mutex_unlock(&entry->learnt_lock);

    if (count > 0) {
        LOGI("token=%d: %s - forgetting %d refused block(s)", token, why,
             count);
    }
}

/* See scsi_internal.h. */
void laser_disc_changed_locked(laser_entry_t *entry)
{
    int count = 0;

    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_UNREADABLE_SLOTS; i++) {
        count += entry->unreadable[i].count > 0;
    }
    for (unsigned i = 0; i < LASER_REFUSAL_SLOTS; i++) {
        count += entry->refused[i].hits > 0;
    }

    memset(entry->unreadable, 0, sizeof(entry->unreadable));
    entry->unreadable_next = 0;
    entry->unreadable_total = 0;
    memset(entry->refused, 0, sizeof(entry->refused));
    entry->restart_pending = 0;
    entry->restarts_in_area = 0;
    entry->band_start = 0;
    entry->band_end = 0;
    entry->band_skip = 0;
    entry->stream_end = 0;
    pthread_mutex_unlock(&entry->learnt_lock);
    entry->unanswered_count = 0;
    entry->media_generation++;

    if (count > 0) {
        LOGI("token=%d: the disc changed or left - forgetting %d unreadable "
             "or refused range(s)", entry->token, count);
    }
}

/* See scsi_internal.h. */
void laser_forget_disc(laser_entry_t *entry, int token)
{
    (void) token;

    pthread_mutex_lock(&entry->io_lock);
    laser_disc_changed_locked(entry);
    pthread_mutex_unlock(&entry->io_lock);
}

int laser_unreadable_blocks(int token, uint32_t lba, int num_blocks)
{
    if (num_blocks <= 0) {
        return 0;
    }

    laser_entry_t *entry = laser_pin(token);
    if (entry == NULL) {
        return 0;
    }

    int count = 0;
    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_UNREADABLE_SLOTS; i++) {
        const uint32_t bad = entry->unreadable[i].lba;
        const uint32_t run = entry->unreadable[i].count;
        if (run != 0 && lba >= bad && lba - bad < run) {
            const uint32_t left = run - (lba - bad);
            count = left < (uint32_t)num_blocks ? (int)left : num_blocks;
            break;
        }
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    laser_unpin(entry);
    return count;
}

unsigned laser_unreadable_total(int token)
{
    laser_entry_t *entry = laser_pin(token);
    if (entry == NULL) {
        return 0;
    }

    pthread_mutex_lock(&entry->learnt_lock);
    const unsigned total = entry->unreadable_total;
    pthread_mutex_unlock(&entry->learnt_lock);

    laser_unpin(entry);
    return total;
}

int laser_refused_for_good(int token, uint32_t lba)
{
    laser_entry_t *entry = laser_pin(token);
    if (entry == NULL) {
        return 0;
    }

    int latched = 0;
    pthread_mutex_lock(&entry->learnt_lock);
    for (unsigned i = 0; i < LASER_REFUSAL_SLOTS; i++) {
        if (entry->refused[i].hits >= LASER_REFUSAL_MAX_HITS &&
            entry->refused[i].lba == lba) {
            latched = 1;
            break;
        }
    }
    pthread_mutex_unlock(&entry->learnt_lock);

    laser_unpin(entry);
    return latched;
}

/* The body shared by laser_read_blocks() and laser_read_cd_blocks(): reads
 * @p num_blocks blocks from @p lba into @p buffer, one command per chunk that
 * fits the device's transfer cap.
 *
 * Returns:
 *
 *   > 0  blocks read, contiguous from @p lba. May be fewer than asked: a
 *        short read is the ordinary answer for a scratched sector, and
 *        callers advance by what came back and ask for the rest.
 *   = 0  only when @p num_blocks was <= 0. A read that brought back nothing
 *        is LASER_ERR_IO, since 0 would make those callers ask again
 *        forever.
 *   < 0  a laser_status_t. Whatever is already in @p buffer must be
 *        ignored, including the chunks that succeeded.
 *
 * MEDIA_GONE, NO_DEVICE and CANCELLED are returned even after successful
 * chunks: there is nothing left to read around, or nobody left asking, and a
 * caller given a short read would keep walking a drive that cannot answer -
 * dvdread and dvdnav treat a short read as an ordinary disc imperfection.
 * Any other failure becomes a short read once something has been read.
 *
 * TRANSFER-SIZE NEGOTIATION. Some USB-ATAPI bridges fail a large data phase
 * outright, where the same blocks read in smaller commands go through. So a
 * plain I/O failure on more than LASER_MIN_BYTES_PER_TRANSFER is not final:
 * the same blocks are read again at half the size, halving again on each
 * failure. Only once the whole failed range has been read that way, and for
 * the second time, is the smaller size kept for the device: the large
 * command failed on blocks that are readable, so the limit was the bridge's
 * - once, it may have been a failure that passed. A scratch inside the range
 * fails the smaller reads too, and leaves the cap alone.
 *
 * This terminates: every retry is strictly smaller than the transfer that
 * failed, and none goes below LASER_MIN_BYTES_PER_TRANSFER.
 *
 * BLOCKS KNOWN NOT TO READ are not asked for again. A chunk failing with
 * LASER_ERR_IO on the disc - the drive answering with a medium error, or
 * not answering the read at all while it answers that it is ready - is
 * recorded unreadable for the device (laser_entry_t::unreadable): a read
 * starting in it fails at once, and one reaching it stops short of it, as a
 * short read. A LASER_ERR_IO that is the drive's or the transport's is
 * returned and nothing recorded: the next read asks the drive again.
 *
 * With @p refusals - READ(10) - a chunk refused with a positional status is
 * read again at half the size down to the block refused, so that the blocks
 * before it are returned, and that block is recorded
 * (laser_entry_t::refused); a read reaching it stops short of it, and after
 * LASER_REFUSAL_MAX_HITS refusals one starting on it gets the status without
 * the drive. Both are forgotten when the disc changes - whichever command
 * or poll learns it, see laser_disc_changed_locked() - the refusals also
 * when the drive reports no CSS session.
 *
 * ONE WAY OF READING AGAIN. The three cases above - the bridge, a refusal,
 * a medium error - differ in when the blocks are read again smaller and in
 * what is recorded when they are not, and in nothing else: a failed chunk
 * either sets the size of the next ones, lower each time, or ends the read.
 *
 * A MEDIUM ERROR IS NARROWED DOWN. A chunk the drive answered with a medium
 * error - it reached the sector and could not read it - is read again at
 * half the size, each smaller read tried once, so that only the blocks that
 * do not read are recorded and lost, not a whole chunk: a fraction of a
 * second of silence on a scratched CD rather than a third of a second, a
 * glitch in a film rather than a whole read-ahead window. Down to
 * LASER_MEDIUM_NARROW_MIN_BLOCKS blocks, for LASER_MEDIUM_NARROW_MAX_MS at
 * most, and never after a drive that did not answer at all: a protection's
 * unreadable sectors are those, each costing the drive a timeout.
 *
 * A MEDIUM ERROR IS READ AGAIN ONCE, AFTER LANDING AGAIN. Before it is
 * narrowed down, the chunk that failed is read again, once a read, after
 * the drive has been sent LASER_LAND_AGAIN_DISTANCE blocks away and back
 * (land_again()). A drive may fail its first landing in a part of a disc
 * and land there the next time: a clip at the end of a dual-layer BD's
 * second layer failed one landing in two after a jump from the disc's start,
 * desktop or not, and read at once after the drive had gone back to block 0
 * and returned - while reads near it, as many as were tried, kept failing.
 * A sector that does not read fails the second time too, and is narrowed
 * down and recorded as before, for the cost of one more read and a seek.
 * Only for READ(10), a DVD's or a BD's blocks: a CD's tracks are read in
 * order.
 *
 * A drive failing the block it is sent away to as well has lost its way:
 * the disc is stopped and started again before the chunk is read again -
 * see land_again(). Failing after that too, LASER_LOST_SKIP_BLOCKS blocks
 * from it are recorded at once, not narrowed down - each smaller read would
 * cost the drive's seconds of trying for nothing - and the disc restarted
 * again before the next read sent to the drive.
 *
 * THE BLOCKS A MEDIUM ERROR LEAVES READ. A drive failing a read on a bad
 * block has most often sent the blocks before it: they are returned, and
 * the bad ones start after them - LASER_MEDIUM_NARROW_MIN_BLOCKS of them are
 * recorded at once, what narrowing down would find with three more failed
 * commands. Narrowing down is for a read failing before its first block.
 *
 * A DAMAGED STRETCH IS SKIPPED, NOT NARROWED DOWN. A medium error at most
 * LASER_STRETCH_GAP_BLOCKS blocks past a range recorded unreadable is the
 * same stretch: a scratch along the track, which narrowing down crosses a
 * few blocks at a time, four failed commands each - hours for a few MiB. The
 * blocks from it are recorded unreadable at once, without the drive
 * (skip_stretch()): as many as the range before holds at first,
 * LASER_STRETCH_MAX_BLOCKS at most, then twice the skip before each time -
 * see "a band of the disc is crossed" below. Neither landing again nor
 * narrowing down in it. For a CD's sectors as for a DVD's or a BD's blocks.
 *
 * A READ FAILING IN A STREAM IS SKIPPED; LANDING, IT IS TRIED AGAIN. A
 * READ(10) chunk carrying on the stream of reads (in_stream()) that the
 * drive did not answer, or answered with a medium error, is the middle of a
 * film running into a part of the disc the drive cannot read: blocks from
 * it are skipped at once (skip_at_once(), skip_band()), neither landing
 * again nor narrowing down - by the read made ahead too, which would
 * otherwise leave the next chunk to the drive for as long again, up to half
 * a minute each. So is a chunk landing at most LASER_NEAR_BAD_BLOCKS
 * blocks past a range recorded unreadable: a seek into a part of the disc
 * already known to fail. The cost: a lone bad sector in a film skips
 * LASER_SKIP_BLOCKS blocks, a fraction of a second, and up to a chunk's
 * readable blocks before it when the drive sent none of them. Not after a
 * NO SEEK COMPLETE while the area allows a restart: a drive that may have
 * lost its way lands again, which finds out. A chunk landing anywhere else
 * - the start of a playback, a seek - is tried again: sent again once when
 * not answered, landed again and narrowed down after a medium error, as
 * described above. A read made ahead failing there records nothing: the
 * reader's read of the same blocks tries them again. A CD's sectors are
 * narrowed down wherever they are, a second of silence being worth the
 * commands.
 *
 * A STREAM LEFT ALONE LANDS AGAIN. A chunk carrying on a stream
 * that had no read for LASER_STREAM_IDLE_MS - a playback paused, or started
 * well after a classification - lands: the drive may have spun down
 * meanwhile, and a read it leaves unanswered while it spins up again is
 * tried again, not skipped as a damaged part of the disc.
 *
 * A DRIVE LEFT ALONE HAS ITS DISC STARTED. Before the first read after
 * LASER_STREAM_IDLE_MS without any, made ahead or not - not a probe's: see
 * wake_disc().
 *
 * A BAND OF THE DISC IS CROSSED. Each of those skips doubles the one before
 * in the same band - see LASER_SKIP_BLOCKS - so that a band that does not
 * read at all is crossed in a dozen failures, or the title ended at the
 * disc's end, not frozen for hours.
 *
 *
 * @param entry      the token's entry, pinned by the caller, for the
 *                   transfer cap and the blocks known not to read; NULL for
 *                   a token not registered, which costs only those:
 *                   laser_scsi_cdb() looks the token up again and reports it
 * @param token      registry token; the caller must hold a claim on it
 * @param lba        first block to read
 * @param num_blocks how many to read; <= 0 reads nothing and succeeds
 * @param block_size bytes per block, which also sets how many fit in one
 *                   transaction
 * @param cdb_len    10 for READ(10), 12 for READ CD
 * @param build_cdb  fills a zeroed 16-byte CDB for one chunk
 * @param ctx        handed to @p build_cdb untouched
 * @param buffer     at least @p num_blocks * @p block_size bytes
 * @param what       what to call these in a log line ("blocks", "sectors")
 * @param refusals   whether refusals are narrowed down and recorded: for
 *                   READ(10), the 2048-byte blocks of DVDs and BDs
 * @param invalid_field optional, may be NULL: set to 1 when a chunk was
 *                   refused as malformed - ILLEGAL REQUEST, INVALID FIELD IN
 *                   CDB - and left alone otherwise
 * @param ahead      whether the read is made ahead of any request, see
 *                   laser_read_blocks_ahead() in laser.h: a chunk that fails
 *                   is tried once, then given up - not narrowed down, not
 *                   read again smaller, recorded only where it is skipped
 *                   at once, see "a read failing in a stream is skipped"
 *                   above. The blocks before it are returned, and the
 *                   blocks already known not to read are answered without
 *                   the drive, as for any read.
 * @param probe      whether the read is a probe, see laser_read_blocks_probe()
 *                   in laser.h: a chunk the disc fails - a medium error, no
 *                   answer - is tried once and recorded as it is, neither
 *                   landed again, narrowed down, sent again nor skipped
 *                   past. Refusals and the bridge are dealt with as for any
 *                   read. Not with @p ahead.
 */
static int read_chunked_entry(laser_entry_t *entry, int token, uint32_t lba,
                              int num_blocks, int block_size, int cdb_len,
                              build_read_cdb_fn build_cdb, const void *ctx,
                              uint8_t *buffer, const char *what, int refusals,
                              int *invalid_field, int ahead, int probe)
{
    int blocks_done = 0;

    /* The size the blocks that failed are read again in, 0 when no chunk
     * has failed: the one way a failure is dealt with, whatever it was. It
     * only goes down, for this read only. */
    int split_cap = 0;

    /* When a split was for the bridge's sake, a negotiation is in progress:
     * trial_cap is the size being tried, 0 when there is none; trial_end is
     * the block index where the failed range ends, and trial_failed the
     * size that failed on it. */
    int trial_cap = 0;
    int trial_end = 0;
    int trial_failed = 0;

    /* When a medium error was first answered, 0 when none has been, and
     * whether one has been split since: the smaller reads are tried once. */
    int64_t medium_since = 0;
    int medium_split = 0;

    /* Whether the drive has landed again, once a read; and whether the chunk
     * read now is the one read again after it. */
    int land_again_done = 0;
    int land_again_retry = 0;
    /* Whether the drive was found lost, landing again for it. */
    int restarted = 0;
    /* Whether a chunk not answered, landing, has been sent again. */
    int unanswered_again = 0;

    /* A drive left alone: its disc started first. */
    if (entry != NULL && !probe) {
        const int r = wake_disc(entry, token);
        if (r < 0) {
            return r;
        }
    }

    while (blocks_done < num_blocks) {
        /* Re-read every time round: another thread on the same drive may
         * have lowered it. */
        int cap = entry != NULL ? entry->max_transfer_bytes
                                : LASER_MAX_BYTES_PER_TRANSFER;
        if (split_cap > 0 && split_cap < cap) {
            cap = split_cap;
        }

        int max_blocks_per_chunk = cap / block_size;
        if (max_blocks_per_chunk < 1) {
            /* One block is the smallest read that makes progress. */
            max_blocks_per_chunk = 1;
        }

        int chunk = num_blocks - blocks_done;
        if (chunk > max_blocks_per_chunk) {
            chunk = max_blocks_per_chunk;
        }

        /* Blocks known not to read: answered without the drive. */
        const uint32_t at = lba + (uint32_t)blocks_done;
        if (entry != NULL) {
            const int known = known_bad_block(entry, at, &chunk, refusals);
            if (known != 0) {
                return blocks_done > 0 ? blocks_done : known;
            }
        }

        /* A drive found lost in an earlier read: restarted first. */
        if (entry != NULL) {
            const int r = restart_if_pending(entry, token, at);
            if (r < 0) {
                return blocks_done > 0 ? blocks_done : r;
            }
        }

        uint8_t cdb[16];
        memset(cdb, 0, sizeof(cdb));
        build_cdb(cdb, at, chunk, ctx);

        int actual_len = 0;
        laser_failure_t why;
        const int64_t sent_at = entry != NULL ? laser_monotonic_ms_now() : 0;
        laser_status_t st = laser_scsi_cdb_read(
                token, cdb, cdb_len,
                buffer + (size_t)blocks_done * block_size,
                chunk * block_size, /* data_in = */ 1, &actual_len,
                medium_split || ahead || probe
                ? 1 : LASER_READ_MAX_MEDIUM_ERRORS,
                ahead || probe ? 1 : LASER_READ_MAX_RESETS,
                &why);

        if (entry != NULL) {
            const unsigned ms = (unsigned)(laser_monotonic_ms_now() - sent_at);
            atomic_fetch_add(&entry->reads_sent, 1);
            atomic_fetch_add(&entry->reads_blocks, (unsigned)chunk);
            atomic_fetch_add(&entry->reads_ms, ms);
            if (st != LASER_OK)
                atomic_fetch_add(&entry->reads_failed, 1);
            if (ms > atomic_load(&entry->reads_longest_ms))
                atomic_store(&entry->reads_longest_ms, ms);
            pthread_mutex_lock(&entry->learnt_lock);
            entry->last_read_ms = laser_monotonic_ms_now();
            pthread_mutex_unlock(&entry->learnt_lock);
        }

        if (st != LASER_OK) {
            if (st == LASER_ERR_REFUSED && invalid_field != NULL &&
                why.sense_key == SCSI_SENSE_KEY_ILLEGAL_REQUEST &&
                why.asc == SCSI_ASC_INVALID_CDB_FIELD) {
                *invalid_field = 1;
            }

            /* On LASER_ERR_MEDIA_GONE, the command layer has already
             * forgotten what was known of the disc's blocks. */
            if (st == LASER_ERR_MEDIA_GONE || st == LASER_ERR_NO_DEVICE ||
                st == LASER_ERR_CANCELLED) {
                return (int)st;
            }

            /* No CSS session in force: no block is to blame, and those
             * refused may read once libdvdcss authenticates again. */
            if (st == LASER_ERR_NO_KEY && entry != NULL) {
                forget_refusals(entry, token,
                                "the drive reports no CSS session in force");
            }

            /* What the failure calls for, by what it is: the same blocks
             * again in commands of @c smaller bytes, or what it teaches of
             * the blocks recorded, or nothing. Then one way out. */
            const int tried = chunk * block_size;
            int smaller = 0;

            /* The blocks of this chunk the drive sent before it stopped
             * answering: read, as far as they go. */
            const int sent = st == LASER_ERR_IO ? why.received / block_size
                                                : 0;

            if (entry == NULL || ahead) {
                /* Read ahead: one attempt was the whole of it. Whoever
                 * wants these blocks reads them with the patience they are
                 * worth - unless they are skipped at once, see "a read
                 * failing in a stream is skipped" above. And nowhere to
                 * record without an entry. */
                const char *where = NULL;
                if (entry != NULL && refusals && st == LASER_ERR_IO &&
                    (why.cause == LASER_FAILURE_MEDIUM ||
                     why.cause == LASER_FAILURE_NO_ANSWER)) {
                    where = skip_at_once(entry, at + (uint32_t)sent,
                                         why.cause == LASER_FAILURE_MEDIUM &&
                                         why.asc == SCSI_ASC_NO_SEEK_COMPLETE);
                }
                if (where != NULL) {
                    skip_band(entry, token, at + (uint32_t)sent, chunk - sent,
                              why.cause == LASER_FAILURE_MEDIUM
                              ? "a medium error" : "not answered", where);
                }
                blocks_done += sent;
            } else if (refusals && laser_status_is_positional(st)) {
                /* A refusal fails the whole command: narrowed down to the
                 * refused block, so that the blocks before it are
                 * returned. */
                if (chunk > 1) {
                    smaller = (chunk / 2) * block_size;
                } else {
                    remember_refusal(entry, token, at, (int)st);
                }
            } else if (st == LASER_ERR_IO &&
                       why.cause == LASER_FAILURE_MEDIUM) {
                /* The drive reached the blocks and could not read them.
                 * Those it sent before stopping are read: the bad ones
                 * start after them. */
                const uint32_t bad = at + (uint32_t)sent;
                const int left = chunk - sent;
                const uint32_t stretch = stretch_before(entry, bad);
                const char *where = NULL;
                if (probe) {
                    /* A probe: the blocks that failed, as they are - see
                     * laser_read_blocks_probe(). */
                    blocks_done += sent;
                    remember_unreadable(entry, token, bad, left);
                } else if (stretch != 0) {
                    /* A damaged stretch met already: skipped - see "a
                     * damaged stretch is skipped" above. */
                    blocks_done += sent;
                    skip_stretch(entry, token, bad, left, stretch);
                } else if (refusals && !land_again_done &&
                           (where = skip_at_once(entry, bad,
                                    why.asc == SCSI_ASC_NO_SEEK_COMPLETE))
                           != NULL) {
                    /* Skipped at once - see "a read failing in a stream is
                     * skipped" above. */
                    blocks_done += sent;
                    skip_band(entry, token, bad, left, "a medium error",
                              where);
                } else if (sent == 0 && refusals && !land_again_done) {
                    /* Maybe a landing the drive failed: away and back, then
                     * the chunk again - see "a medium error is read again
                     * once, after landing again" above. Not when the drive
                     * sent blocks of it: then it landed, and read on into
                     * the bad ones. */
                    land_again_done = 1;
                    const int r = land_again(entry, token, at, block_size,
                                             cdb_len, build_cdb, ctx);
                    if (r < 0) {
                        return r;
                    }
                    restarted = r;
                    land_again_retry = 1;
                    medium_since = 0;
                    continue;
                } else {
                    if (land_again_retry) {
                        LOGI("token=%d: LBA %u x %d unreadable after "
                             "landing again too", token, at, chunk);
                        land_again_retry = 0;
                    }
                    if (restarted) {
                        /* Lost, and failing after a restart: past the
                         * blocks, the disc restarted for what follows -
                         * see LASER_LOST_SKIP_BLOCKS. */
                        const int skip = band_skip(entry, bad,
                                left > LASER_LOST_SKIP_BLOCKS
                                ? left : LASER_LOST_SKIP_BLOCKS);
                        blocks_done += sent;
                        LOGW("token=%d: LBA %u: the drive still fails here, "
                             "skipping %d blocks", token, bad, skip);
                        remember_unreadable(entry, token, bad, skip);
                        restart_before_next_read(entry);
                    } else if (sent > 0) {
                        /* Where the bad blocks start is known: what
                         * narrowing down would find, without its failed
                         * commands - see "the blocks a medium error leaves
                         * read" above. */
                        blocks_done += sent;
                        remember_unreadable(entry, token, bad,
                                            left < LASER_MEDIUM_NARROW_MIN_BLOCKS
                                            ? left : LASER_MEDIUM_NARROW_MIN_BLOCKS);
                    } else {
                        /* Narrowed down so that those before the bad ones
                         * are returned - see "a medium error is narrowed
                         * down" above. The bridge is not to blame: it
                         * carried the answer. */
                        const int64_t now = laser_monotonic_ms_now();
                        if (medium_since == 0) {
                            medium_since = now;
                        }
                        if (chunk > LASER_MEDIUM_NARROW_MIN_BLOCKS &&
                            now - medium_since < LASER_MEDIUM_NARROW_MAX_MS) {
                            smaller = (chunk / 2) * block_size;
                            medium_split = 1;
                        } else {
                            remember_unreadable(entry, token, at, chunk);
                        }
                    }
                }
            } else if (st == LASER_ERR_IO && chunk > 1 &&
                       tried > LASER_MIN_BYTES_PER_TRANSFER &&
                       tried > entry->largest_ok_bytes) {
                /* Maybe the bridge rather than the disc. The first failure
                 * of a negotiation sets the range it must cover. Not when
                 * the device has already read this much in one command:
                 * then it is the disc, or the drive. */
                if (trial_cap == 0) {
                    trial_end = blocks_done + chunk;
                    trial_failed = tried;
                }
                trial_cap = tried / 2;
                if (trial_cap < LASER_MIN_BYTES_PER_TRANSFER) {
                    trial_cap = LASER_MIN_BYTES_PER_TRANSFER;
                }
                smaller = trial_cap;
            } else if (st == LASER_ERR_IO &&
                       why.cause == LASER_FAILURE_NO_ANSWER) {
                /* Recorded only when the disc is to blame: here, the drive
                 * stuck on these blocks, not answering the read. Any other
                 * LASER_ERR_IO - a drive not ready within its budget, a
                 * transport failing - says nothing of the blocks, and
                 * recording them would have every consumer take them for
                 * unreadable until the disc changes.
                 *
                 * From the first block the drive did not send: those it
                 * sent before stopping are returned, not lost with the
                 * rest of the chunk. */
                const char *where = refusals && !probe
                                  ? skip_at_once(entry, at + (uint32_t)sent, 0)
                                  : NULL;
                if (probe) {
                    /* A probe: the blocks not answered, as they are - see
                     * laser_read_blocks_probe(). */
                    remember_unreadable(entry, token, at + (uint32_t)sent,
                                        chunk - sent);
                } else if (where != NULL) {
                    /* Skipped at once - see "a read failing in a stream is
                     * skipped" above. */
                    skip_band(entry, token, at + (uint32_t)sent, chunk - sent,
                              "not answered", where);
                } else if (refusals && !unanswered_again) {
                    /* Landing: sent again, once. */
                    LOGI("token=%d: LBA %u x %d not answered, landing: "
                         "sending it again", token, at, chunk);
                    unanswered_again = 1;
                    continue;
                } else {
                    remember_unreadable(entry, token, at + (uint32_t)sent,
                                        chunk - sent);
                }
                blocks_done += sent;
            }

            if (smaller > 0) {
                split_cap = smaller;
                continue;
            }
            return blocks_done > 0 ? blocks_done : (int)st;
        }

        if (actual_len != chunk * block_size) {
            /* Short read: what was read so far, as a real block device
             * returns on an imperfect disc - unless that is nothing, see the
             * contract above. */
            int short_total = blocks_done + actual_len / block_size;
            if (short_total == 0) {
                /* Both lengths are logged: a few hundred bytes short would be
                 * a drive returning a smaller sector than asked - 2072 rather
                 * than 2352, a raw Mode 2 Form 1 sector without its EDC/ECC -
                 * not a scratch. */
                LOGW("token=%d: read of %d %s at LBA %u returned no usable "
                     "data (%d of %d bytes)",
                     token, num_blocks, what, lba, actual_len,
                     chunk * block_size);
                return (int)LASER_ERR_IO;
            }
            return short_total;
        }

        if (entry != NULL) {
            raise_largest_ok(entry, chunk * block_size);
            stream_reached(entry, at + (uint32_t)chunk);
        }
        if (land_again_retry) {
            LOGI("token=%d: LBA %u x %d read after landing again", token, at,
                 chunk);
            land_again_retry = 0;
        }
        blocks_done += chunk;

        if (trial_cap > 0 && blocks_done >= trial_end) {
            lower_transfer_cap(entry, trial_cap, trial_failed);
            trial_cap = 0;
        }
    }

    return blocks_done;
}

/* read_chunked_entry(), on the entry of @p token, pinned for the whole read:
 * between two chunks the entry is otherwise nobody's, and a release from
 * another thread would free it under the tables this reads and writes. */
static int read_chunked(int token, uint32_t lba, int num_blocks,
                        int block_size, int cdb_len,
                        build_read_cdb_fn build_cdb, const void *ctx,
                        uint8_t *buffer, const char *what, int refusals,
                        int *invalid_field, int ahead, int probe)
{
    if (num_blocks <= 0) {
        return 0;
    }

    laser_entry_t *entry = laser_pin(token);
    int r = read_chunked_entry(entry, token, lba, num_blocks, block_size,
                               cdb_len, build_cdb, ctx, buffer, what,
                               refusals, invalid_field, ahead, probe);
    laser_unpin(entry);
    return r;
}

static void build_read10_cdb(uint8_t *cdb, uint32_t lba, int blocks,
                             const void *ctx)
{
    (void) ctx;

    cdb[0] = 0x28; /* READ(10) */
    cdb[2] = (uint8_t)(lba >> 24);
    cdb[3] = (uint8_t)(lba >> 16);
    cdb[4] = (uint8_t)(lba >> 8);
    cdb[5] = (uint8_t)(lba);
    cdb[7] = (uint8_t)(blocks >> 8);
    cdb[8] = (uint8_t)(blocks);
}

int laser_read_blocks(int token, uint32_t lba, int num_blocks,
                      uint8_t *buffer)
{
    return read_chunked(token, lba, num_blocks, 2048, 10,
                        build_read10_cdb, NULL, buffer, "blocks", 1, NULL, 0,
                        0);
}

int laser_read_blocks_ahead(int token, uint32_t lba, int num_blocks,
                            uint8_t *buffer)
{
    return read_chunked(token, lba, num_blocks, 2048, 10,
                        build_read10_cdb, NULL, buffer, "blocks", 1, NULL, 1,
                        0);
}

int laser_read_blocks_probe(int token, uint32_t lba, int num_blocks,
                            uint8_t *buffer)
{
    return read_chunked(token, lba, num_blocks, 2048, 10,
                        build_read10_cdb, NULL, buffer, "blocks", 1, NULL, 0,
                        1);
}

/* Bytes 1 and 9 of READ CD, resolved from the sector kind before the loop
 * starts - see laser_read_cd_blocks() below for what each pairing means. */
typedef struct {
    uint8_t expected_type;
    uint8_t field_flags;
} read_cd_ctx_t;

static void build_read_cd_cdb(uint8_t *cdb, uint32_t lba, int blocks,
                              const void *ctx)
{
    const read_cd_ctx_t *rc = ctx;

    cdb[0] = 0xBE; /* READ CD */
    cdb[1] = rc->expected_type;
    cdb[2] = (uint8_t)(lba >> 24);
    cdb[3] = (uint8_t)(lba >> 16);
    cdb[4] = (uint8_t)(lba >> 8);
    cdb[5] = (uint8_t)(lba);
    cdb[6] = (uint8_t)(blocks >> 16);
    cdb[7] = (uint8_t)(blocks >> 8);
    cdb[8] = (uint8_t)(blocks);
    cdb[9] = rc->field_flags;
}

int laser_read_cd_blocks(int token, uint32_t lba, int num_blocks,
                         laser_cd_sector_t sector_type, uint8_t *buffer)
{
    /* The same for every sector kind - see laser_cd_sector_t in laser.h. */
    const int block_size = 2352;

    /* Byte 1 of the CDB says what the drive should expect to find, byte 9
     * which fields to send back.
     *
     *   AUDIO: Expected Sector Type CD-DA (001b), User Data only. A CD-DA
     *     sector has no sync, header or EDC/ECC - its 2352 bytes are the
     *     user data - and a drive may refuse a request for them with INVALID
     *     FIELD IN CDB, as some do. This is the form CD-DA extractors use.
     *     A drive refusing it as malformed - INVALID FIELD IN CDB - is asked
     *     again with type "any" (000b), still User Data only, which reads
     *     the same 2352 bytes from an audio sector; and so from then on
     *     (laser_entry_t::cdda_any_type). Not on any other refusal: ILLEGAL
     *     MODE FOR THIS TRACK says the sectors are not audio, and "any"
     *     would read them as if they were.
     *
     *   MODE2_FORM2 and ANY: sync, headers, user data and EDC/ECC (0xF8),
     *     which a Mode 2 sector does have; they differ only in the expected
     *     type, Form 2 (101b) or "all types" (000b).
     *
     *     0xF8 rather than 0xF0, for the LENGTH of the EDC, which no caller
     *     reads:
     *
     *         0xF0, Mode 2 Form 1:  12 + 4 + 8 + 2048        = 2072
     *         0xF0, Mode 2 Form 2:  12 + 4 + 8 + 2324        = 2348
     *         0xF8, Mode 2 Form 1:  12 + 4 + 8 + 2048 + 280  = 2352
     *         0xF8, Mode 2 Form 2:  12 + 4 + 8 + 2324 + 4    = 2352
     *
     *     Only 0xF8 makes both forms 2352 bytes, the stride cdrom.c reads
     *     with. Under 0xF0, a bridge reporting lengths honestly packs Form 2
     *     sectors at 2348, misplacing sector n by 4n bytes and desynchronising
     *     the MPEG stream. */
    uint8_t expected_type;
    uint8_t field_flags;

    switch (sector_type) {
        case LASER_CD_SECTOR_AUDIO:
            expected_type = 0x04;
            field_flags   = 0x10;
            break;

        case LASER_CD_SECTOR_MODE2_FORM2:
            expected_type = 0x14;
            field_flags   = 0xF8;
            break;

        case LASER_CD_SECTOR_ANY:
            expected_type = 0x00;
            field_flags   = 0xF8;
            break;

        default:
            /* A caller bug, rejected before the device is touched, as in
             * laser_scsi_cdb(). */
            LOGE("token=%d: laser_read_cd_blocks: unknown sector type %d",
                 token, (int)sector_type);
            return (int)LASER_ERR_INVALID;
    }

    laser_entry_t *entry = laser_pin(token);
    const int audio = sector_type == LASER_CD_SECTOR_AUDIO;
    if (audio && entry != NULL && entry->cdda_any_type) {
        expected_type = 0x00;
    }

    read_cd_ctx_t ctx = {
        .expected_type = expected_type,
        .field_flags   = field_flags,
    };

    int invalid_field = 0;
    int r = read_chunked(token, lba, num_blocks, block_size, 12,
                         build_read_cd_cdb, &ctx, buffer, "sectors", 0,
                         &invalid_field, 0, 0);

    if (r == (int)LASER_ERR_REFUSED && invalid_field && audio &&
        ctx.expected_type != 0x00 && entry != NULL) {
        LOG_QUIRK(entry, "READ CD of CD-DA sectors refused as malformed, "
                         "declaring them of any type from now on");
        entry->cdda_any_type = 1;
        ctx.expected_type = 0x00;
        r = read_chunked(token, lba, num_blocks, block_size, 12,
                         build_read_cd_cdb, &ctx, buffer, "sectors", 0, NULL,
                         0, 0);
    }

    laser_unpin(entry);
    return r;
}
