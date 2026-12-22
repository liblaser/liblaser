/*****************************************************************************
 * bot.c: one USB Mass Storage Bulk-Only transaction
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
 * CBW framing, the data phase in either direction, the CSW and its
 * validation, stall recovery and Reset Recovery - USB Mass Storage Class
 * Bulk-Only Transport rev 1.0 ("BBB" below), and nothing above it.
 *
 * No retry policy, no sense codes, no idea what a CDB means: this performs
 * one transaction and reports, through its return value, enough for scsi.c
 * to decide whether it may be replayed.
 *****************************************************************************/

#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "laser.h"
#include "laser_internal.h"
#include "scsi_internal.h"

/* ============================================================================
 * BOT protocol constants (USB Mass Storage Class Bulk-Only Transport, rev 1.0)
 * ============================================================================ */

#define USB_BOT_CBW_SIGNATURE   0x43425355u  /* "USBC" */
#define USB_BOT_CSW_SIGNATURE   0x53425355u  /* "USBS" */
#define USB_BOT_CBW_SIZE        31
#define USB_BOT_CSW_SIZE        13

/* The CBW and CSW are serialized by struct layout, their multi-byte fields
 * assigned directly. BBB defines those fields as little-endian, which every
 * Android ABI is - so the shortcut stays, and a host where it would be wrong
 * fails to build instead of sending garbage. A toolchain that cannot say
 * fails too: add byte swapping, or define the macros for a target known to
 * be little-endian. */
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
# if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#  error "laser: CBW/CSW are serialized by struct layout, which assumes a little-endian host"
# endif
#else
# error "laser: cannot determine host byte order; see the comment above"
#endif

#pragma pack(push, 1)
typedef struct {
    uint32_t dCBWSignature;
    uint32_t dCBWTag;
    uint32_t dCBWDataTransferLength;
    uint8_t  bmCBWFlags;
    uint8_t  bCBWLUN;
    uint8_t  bCBWCBLength;
    uint8_t  CBWCB[16];
} bot_cbw_t;

typedef struct {
    uint32_t dCSWSignature;
    uint32_t dCSWTag;
    uint32_t dCSWDataResidue;
    uint8_t  bCSWStatus;
} bot_csw_t;
#pragma pack(pop)

/* A packing directive that failed to apply would not fail to build: it would
 * send CBWs the drive rejects, a long way from the cause. */
_Static_assert(sizeof(bot_cbw_t) == USB_BOT_CBW_SIZE,
               "bot_cbw_t is not 31 bytes: #pragma pack did not apply");
_Static_assert(sizeof(bot_csw_t) == USB_BOT_CSW_SIZE,
               "bot_csw_t is not 13 bytes: #pragma pack did not apply");

/* Per-phase USB timeouts, in milliseconds. The data phase gets the longest:
 * it alone depends on the disc - a damaged sector is retried inside the drive
 * before it answers - while the CBW and CSW are a few bytes of protocol that
 * waiting longer will not bring. */
#define CBW_PHASE_TIMEOUT_MS    3000
#define DATA_PHASE_TIMEOUT_MS   5000
#define CSW_PHASE_TIMEOUT_MS    3000

/* Except for a command that has no data phase and does its work before its
 * status: the status phase is then where the drive is waited for. START STOP
 * UNIT without IMMED answers once the disc spins, and at three seconds it
 * was cut by a Reset Recovery in the middle of every spin-up longer than
 * that. The spin-up wait's own ceiling (LASER_SPINUP_MAX_WALL_MS in
 * ready.c).
 *
 * Used for the commands status_is_slow() names. */
#define SLOW_CSW_PHASE_TIMEOUT_MS  15000

/* A READ's data phase. A drive retries a sector it reads with difficulty
 * itself - seeking again, slowing down - for seconds before it answers, with
 * the data or a medium error. Cut short by a Reset Recovery, those retries
 * were started over by the next read, and never came to an end: a Blu-ray
 * Linux plays through, which gives a command 30 seconds, read here as a run
 * of unreadable blocks, 64 KiB every ten seconds. So a read gets Linux's
 * time, and is not sent again once it has run out of it.
 *
 * Waited for in slices of READ_DATA_SLICE_MS while nothing has arrived,
 * between which laser_must_stop() is asked: a player stopping, or a read
 * ahead the reader has jumped away from, does not wait for the rest. A
 * transfer waited for again is harmless while nothing came of it: the drive
 * has not started sending. Once data flows, the rest is waited for at once.
 *
 * Used for a command sent with BOT_DATA_TIMEOUT_READ.
 *
 * Overridable, for the tests: a drive that does not answer would otherwise
 * cost them 30 real seconds each time. */
#ifndef READ_DATA_PHASE_TIMEOUT_MS
#define READ_DATA_PHASE_TIMEOUT_MS  30000
#endif
#ifndef READ_DATA_SLICE_MS
#define READ_DATA_SLICE_MS          1000
#endif

/* Timeouts for PROBES - commands a working device answers at once, with or
 * without a medium (INQUIRY). Under the read timeouts, a device answering
 * nothing cost seconds per attempt to establish so, on every browse.
 *
 * Used while entry->probe_timeouts is set, under io_lock. */
#define PROBE_CBW_PHASE_TIMEOUT_MS    500
#define PROBE_DATA_PHASE_TIMEOUT_MS   700
#define PROBE_CSW_PHASE_TIMEOUT_MS    500

static void bot_clear_stall(laser_entry_t *entry, unsigned char endpoint);

/* A read's DATA-IN phase, as libusb_bulk_transfer() would do it with
 * READ_DATA_PHASE_TIMEOUT_MS, but asking laser_must_stop() between slices
 * while nothing has arrived: *stopped is then set, and
 * LIBUSB_ERROR_TIMEOUT returned with nothing transferred. */
static int bot_read_data(laser_entry_t *entry, unsigned char ep,
                         unsigned char *data, int data_len, int *transferred,
                         int *stopped)
{
    const int64_t started = laser_monotonic_ms_now();
    int total = 0;
    int ret;

    for (;;) {
        const int64_t left = READ_DATA_PHASE_TIMEOUT_MS -
                             (laser_monotonic_ms_now() - started);
        if (left <= 0) {
            ret = LIBUSB_ERROR_TIMEOUT;
            break;
        }
        const unsigned int wait = total > 0 || left < READ_DATA_SLICE_MS
                                ? (unsigned int)left : READ_DATA_SLICE_MS;
        int got = 0;
        ret = libusb_bulk_transfer(entry->handle, ep, data + total,
                                   data_len - total, &got, wait);
        total += got;
        if (ret != LIBUSB_ERROR_TIMEOUT || total == data_len) {
            break;
        }
        if (total == 0 && laser_must_stop(entry)) {
            *stopped = 1;
            break;
        }
    }
    *transferred = total;
    return ret;
}

/* Draining the Bulk-In pipe after an overflow: reads of this size - a
 * multiple of every wMaxPacketSize (64, 512, 1024), so no packet can overflow
 * them - each with this timeout, until one brings nothing, and no more than
 * this many in all: a device streaming without end must not hold the caller
 * forever. */
#define DRAIN_CHUNK         (64 * 1024)
#define DRAIN_TIMEOUT_MS    100
#define DRAIN_MAX_READS     256

/* Reads and discards what the device has queued on the Bulk-In pipe; returns
 * the number of bytes thrown away. */
static long bot_drain_in(laser_entry_t *entry)
{
    unsigned char *buf = malloc(DRAIN_CHUNK);
    if (buf == NULL) {
        return 0;
    }

    long total = 0;
    for (int i = 0; i < DRAIN_MAX_READS; i++) {
        int transferred = 0;
        int ret = libusb_bulk_transfer(entry->handle, entry->ep_in, buf,
                                       DRAIN_CHUNK, &transferred,
                                       DRAIN_TIMEOUT_MS);
        total += transferred;
        if (ret == LIBUSB_ERROR_PIPE) {
            bot_clear_stall(entry, entry->ep_in);
        }
        if (transferred == 0 || ret == LIBUSB_ERROR_NO_DEVICE) {
            break;
        }
    }
    free(buf);
    return total;
}

/* Reset Recovery after the device sent more than asked. Some drives keep
 * what they had queued - the rest of a read interrupted when the previous
 * owner of the device went away - through the Mass Storage Reset, and serve
 * it to every command after: an INQUIRY overflowed on each of its attempts,
 * until the drive was unplugged. The queued data is read off first, and
 * whatever the reset still lets out after it. */
static void bot_overflow_recovery(laser_entry_t *entry)
{
    long before = bot_drain_in(entry);
    laser_mass_storage_reset(entry);
    long after = bot_drain_in(entry);
    if (before > 0 || after > 0) {
        LOG_QUIRK(entry, "drained %ld bytes queued on Bulk-In before the "
                         "Reset Recovery, %ld after", before, after);
    }
}

static void bot_clear_stall(laser_entry_t *entry, unsigned char endpoint)
{
    int ret = libusb_clear_halt(entry->handle, endpoint);
    if (ret != LIBUSB_SUCCESS) {
        LOGW("token=%d: clear_halt(0x%02x) failed: %s",
             entry->token, endpoint, libusb_error_name(ret));
    }
}

/* Whether this command does its work before its status, with no data phase
 * to wait in: see SLOW_CSW_PHASE_TIMEOUT_MS. START STOP UNIT (1Bh) without
 * IMMED - with it, the drive answers at once and works afterwards. */
static int status_is_slow(const uint8_t *cdb, int cdb_len)
{
    return cdb_len >= 6 && cdb[0] == 0x1b && (cdb[1] & 0x01) == 0;
}

/* ============================================================================
 * One BOT transaction: CBW, data phase (either direction), CSW.
 *
 * The contract - what each return code means - is with the declaration in
 * laser_internal.h. What follows is why each wire condition maps to the code
 * it does.
 * ============================================================================ */

int laser_bot_send_locked(laser_entry_t *entry,
                          const uint8_t *cdb, int cdb_len,
                          uint8_t *data, int data_len, int data_in,
                          unsigned data_timeout_ms,
                          int *actual_len, int *csw_status)
{
    bot_cbw_t cbw;
    bot_csw_t csw;
    unsigned char csw_buf[USB_BOT_CSW_SIZE];
    int transferred = 0;
    /* Bytes the data phase moved, kept apart from `transferred`, which the
     * CSW read reuses, to bound the residue afterwards. */
    int data_transferred = 0;
    /* The device sent its CSW where the data was expected: see below. */
    int csw_in_data = 0;
    int ret;

    if (csw_status) {
        *csw_status = -1;
    }

    /* The phase timeouts: a probe's, or a command's. */
    const unsigned int cbw_timeout = entry->probe_timeouts
                                   ? PROBE_CBW_PHASE_TIMEOUT_MS
                                   : CBW_PHASE_TIMEOUT_MS;
    const unsigned int data_timeout = entry->probe_timeouts
                                    ? PROBE_DATA_PHASE_TIMEOUT_MS
                                    : data_timeout_ms != 0 &&
                                      data_timeout_ms != BOT_DATA_TIMEOUT_READ
                                    ? data_timeout_ms
                                    : DATA_PHASE_TIMEOUT_MS;
    const unsigned int csw_timeout = entry->probe_timeouts
                                   ? PROBE_CSW_PHASE_TIMEOUT_MS
                                   : status_is_slow(cdb, cdb_len)
                                   ? SLOW_CSW_PHASE_TIMEOUT_MS
                                   : CSW_PHASE_TIMEOUT_MS;

    /* laser_scsi_cdb() already rejects this, but the memcpy below is the
     * overflow site, of a stack struct, and one comparison makes it
     * impossible whatever a caller does. */
    if (cdb_len < 0 || cdb_len > (int)sizeof(cbw.CBWCB)) {
        LOGE("token=%d: refusing a %d-byte CDB (max %zu)",
             entry->token, cdb_len, sizeof(cbw.CBWCB));
        return BOT_FAIL_NOT_SENT;
    }

    memset(&cbw, 0, sizeof(cbw));
    cbw.dCBWSignature = USB_BOT_CBW_SIGNATURE;
    cbw.dCBWTag = ++entry->tag;
    cbw.dCBWDataTransferLength = (uint32_t)data_len;
    cbw.bmCBWFlags = data_in ? 0x80 : 0x00;
    cbw.bCBWLUN = entry->lun;
    cbw.bCBWCBLength = (uint8_t)cdb_len;
    memcpy(cbw.CBWCB, cdb, (size_t)cdb_len);

    /* An ATAPI command packet is 12 bytes: a shorter CDB goes out padded
     * with the zeros the memset left. See laser_entry_t::pad_cdb12. */
    if (entry->pad_cdb12 && cdb_len < 12) {
        cbw.bCBWCBLength = 12;
    }

    ret = libusb_bulk_transfer(entry->handle, entry->ep_out,
                               (unsigned char *)&cbw, USB_BOT_CBW_SIZE,
                               &transferred, cbw_timeout);
    if (ret == LIBUSB_ERROR_NO_DEVICE) {
        LOGW("token=%d: device gone while sending the CBW", entry->token);
        return BOT_FAIL_NO_DEVICE;
    }
    if (transferred == USB_BOT_CBW_SIZE &&
        (ret == LIBUSB_SUCCESS || ret == LIBUSB_ERROR_TIMEOUT)) {
        /* The whole CBW went out, even if the clock ran out on the way: the
         * drive has the command, and treating it as unsent would let scsi.c
         * replay a command that may have been executed. */
        if (ret != LIBUSB_SUCCESS) {
            LOGW("token=%d: CBW phase timed out after the whole CBW went out, "
                 "carrying on", entry->token);
        }
    } else if (transferred == 0 && ret != LIBUSB_ERROR_PIPE) {
        /* Nothing went out: the drive never saw the command, and its state
         * is untouched. The only failure after which replaying a command
         * that changes CSS state is provably harmless. */
        LOGW("token=%d: CBW send failed: %s", entry->token,
             libusb_error_name(ret));
        return BOT_FAIL_NOT_SENT;
    } else {
        /* Part of a CBW, or a stalled Bulk-Out: the device holds an invalid
         * CBW, which it will not execute, and BBB 6.6.1 requires a Reset
         * Recovery before it accepts the next one. Returning without it left
         * the device waiting for the rest of the 31 bytes, to take the start
         * of the next command for them. */
        LOG_QUIRK(entry, "CBW not accepted (%s, %d/%d bytes): performing "
                         "Reset Recovery",
                  libusb_error_name(ret), transferred, USB_BOT_CBW_SIZE);
        laser_mass_storage_reset(entry);
        return BOT_FAIL_NOT_SENT;
    }

    entry->read_timed_out = 0;

    if (data_len > 0 && data) {
        unsigned char ep = data_in ? entry->ep_in : entry->ep_out;
        const int long_read = data_timeout_ms == BOT_DATA_TIMEOUT_READ &&
                              data_in && !entry->probe_timeouts;
        int stopped = 0;

        if (long_read) {
            ret = bot_read_data(entry, ep, data, data_len, &transferred,
                                &stopped);
        } else {
            ret = libusb_bulk_transfer(entry->handle, ep, data, data_len,
                                       &transferred, data_timeout);
        }
        if (stopped) {
            /* The drive has the command and may still answer it: only a
             * Reset Recovery puts the pipes back in a known state. Logged
             * by the command layer, which knows whether anyone waited for
             * the read. */
            laser_mass_storage_reset(entry);
            return BOT_FAIL_CANCELLED;
        }
        if (ret == LIBUSB_ERROR_PIPE) {
            /* A stalled data endpoint is how a device ends a data phase early
             * (BBB 6.7.2/6.7.3), with its CSW already queued on the Bulk-In
             * pipe. Clear the halt and read that CSW: left in the pipe, it
             * would be read as the next command's data, offsetting every
             * command after it. Its FAIL status is also what lets scsi.c ask
             * REQUEST SENSE why. */
            LOGW("token=%d: data phase stalled after %d/%d bytes, clearing "
                 "halt and collecting the CSW",
                 entry->token, transferred, data_len);
            bot_clear_stall(entry, ep);
            /* Falls through to the CSW read, with `transferred` holding
             * whatever libusb moved before the halt. */
        } else if (ret == LIBUSB_ERROR_TIMEOUT) {
            /* libusb splits large transfers, so a timeout may come after some
             * or all of the data arrived, and `transferred` says which. */
            if (transferred == data_len) {
                /* The device finished; its CSW is waiting. */
                LOGW("token=%d: data phase timed out but completed (%d bytes), "
                     "continuing to CSW", entry->token, transferred);
            } else {
                /* The device is still mid-data-phase: a CSW read now would
                 * take data for a CSW and offset the pipe by one for every
                 * command after it. Host and device disagree about the data
                 * phase, which only a Reset Recovery resolves. */
                LOG_QUIRK(entry, "data phase timed out after %d/%d bytes: "
                                 "device still mid-transfer, performing Reset Recovery",
                          transferred, data_len);
                if (long_read) {
                    entry->read_timed_out = 1;
                }
                laser_mass_storage_reset(entry);
                /* What arrived is what the device sent, and is in the
                 * buffer: for a read, the sectors before the one the
                 * drive stopped on. */
                if (actual_len && data_in) {
                    *actual_len = transferred;
                }
                return BOT_FAIL_PHASE_ERROR;
            }
        } else if (ret == LIBUSB_ERROR_NO_DEVICE) {
            LOGW("token=%d: device gone during the data phase", entry->token);
            return BOT_FAIL_NO_DEVICE;
        } else if (ret != LIBUSB_SUCCESS) {
            /* Any other failure - an I/O error, an overflow from a device
             * sending more than asked - leaves the pipes in an unknown state,
             * with the CSW possibly still queued. Without a Reset Recovery
             * here, the next command would read that stale CSW, fail its tag
             * check and reset then, one command too late. */
            LOG_QUIRK(entry, "data phase failed after %d/%d bytes (%s): "
                             "performing Reset Recovery",
                      transferred, data_len, libusb_error_name(ret));
            if (ret == LIBUSB_ERROR_OVERFLOW && data_in) {
                bot_overflow_recovery(entry);
            } else {
                laser_mass_storage_reset(entry);
            }
            return BOT_FAIL_PHASE_ERROR;
        }
        if (actual_len) {
            *actual_len = transferred;
        }
        data_transferred = transferred;

        /* A device failing a command it has no data for must stall the
         * Bulk-In pipe, or pad (BBB 6.7.2, cases 4 and 5). Some send the CSW
         * at once instead, where the data was expected: thirteen bytes
         * carrying its signature and this command's tag, which no data does
         * by chance. Read as data, they left the CSW read below waiting for
         * one already taken - a timeout, then a Reset Recovery that also
         * threw away the sense saying why the command failed. Linux takes
         * them for the CSW too (usb-storage, "Device skipped data phase"). */
        if (data_in && ret == LIBUSB_SUCCESS &&
            transferred == USB_BOT_CSW_SIZE && data_len > USB_BOT_CSW_SIZE) {
            bot_csw_t early;
            memcpy(&early, data, USB_BOT_CSW_SIZE);
            if (early.dCSWSignature == USB_BOT_CSW_SIGNATURE &&
                early.dCSWTag == cbw.dCBWTag) {
                if (!entry->csw_in_data_quirk_logged) {
                    entry->csw_in_data_quirk_logged = 1;
                    LOG_QUIRK(entry, "CSW sent in place of the data phase, "
                                     "taking it as the status (further "
                                     "occurrences not logged)");
                }
                memcpy(csw_buf, data, USB_BOT_CSW_SIZE);
                csw_in_data = 1;
                data_transferred = 0;
                if (actual_len) {
                    *actual_len = 0;
                }
            }
        }
    } else if (actual_len) {
        *actual_len = 0;
    }

    if (csw_in_data) {
        /* Already read: the checks below see a whole CSW. */
        ret = LIBUSB_SUCCESS;
        transferred = USB_BOT_CSW_SIZE;
    } else {
        ret = libusb_bulk_transfer(entry->handle, entry->ep_in,
                                   csw_buf, USB_BOT_CSW_SIZE, &transferred,
                                   csw_timeout);
        /* An empty packet where the CSW should be: some devices end their
         * data with one more than they should, and the CSW is behind it.
         * Read once more, as Linux does, rather than reset a device that
         * is about to answer. */
        if (ret == LIBUSB_SUCCESS && transferred == 0) {
            if (!entry->csw_empty_quirk_logged) {
                entry->csw_empty_quirk_logged = 1;
                LOG_QUIRK(entry, "empty packet before the CSW, reading it "
                                 "again (further occurrences not logged)");
            }
            ret = libusb_bulk_transfer(entry->handle, entry->ep_in,
                                       csw_buf, USB_BOT_CSW_SIZE,
                                       &transferred, csw_timeout);
        }
    }
    if (ret == LIBUSB_ERROR_PIPE) {
        /* BBB 6.7.3 gives a stalled status phase one more chance: clear the
         * halt and read the CSW again. Only a second failure calls for a
         * Reset Recovery.
         *
         * Logged once per device: a 152d:0583 bridge stalls before the CSW
         * of every failed command, which would fill a spin-up wait with one
         * line per poll. */
        if (!entry->csw_stall_quirk_logged) {
            entry->csw_stall_quirk_logged = 1;
            LOG_QUIRK(entry, "CSW phase stalled, clearing halt and retrying "
                             "once (further occurrences not logged)");
        }
        bot_clear_stall(entry, entry->ep_in);
        ret = libusb_bulk_transfer(entry->handle, entry->ep_in,
                                   csw_buf, USB_BOT_CSW_SIZE, &transferred,
                                   csw_timeout);
    }
    if (ret == LIBUSB_ERROR_NO_DEVICE) {
        /* Before the Reset Recovery below, which would address a device that
         * is no longer on the bus. */
        LOGW("token=%d: device gone while reading the CSW", entry->token);
        return BOT_FAIL_NO_DEVICE;
    }
    if (transferred != USB_BOT_CSW_SIZE ||
        (ret != LIBUSB_SUCCESS && ret != LIBUSB_ERROR_TIMEOUT)) {
        /* No valid status for a command the drive has certainly seen: host
         * and device disagree about where the transaction ended, which is
         * what Reset Recovery is for (BBB 6.6.1). A timeout after all 13
         * bytes arrived is not that, and the CSW is used. */
        LOG_QUIRK(entry, "no valid CSW after retry (%s, %d/%d bytes): "
                         "performing Reset Recovery",
                  libusb_error_name(ret), transferred, USB_BOT_CSW_SIZE);
        /* More than 13 bytes where the CSW should be: queued data, as in the
         * data phase above. */
        if (ret == LIBUSB_ERROR_OVERFLOW) {
            bot_overflow_recovery(entry);
        } else {
            laser_mass_storage_reset(entry);
        }
        return BOT_FAIL_PHASE_ERROR;
    }

    memcpy(&csw, csw_buf, USB_BOT_CSW_SIZE);

    if (csw.dCSWSignature != USB_BOT_CSW_SIGNATURE || csw.dCSWTag != cbw.dCBWTag) {
        /* BBB 6.6.1: an invalid CSW calls for a Reset Recovery. A tag
         * mismatch most likely means a previous command's CSW, with more
         * queued behind it; only the reset flushes the pipes. */
        LOG_QUIRK(entry, "CSW signature/tag mismatch (sig %08x tag %u, "
                         "expected %08x/%u): performing Reset Recovery",
                  csw.dCSWSignature, csw.dCSWTag,
                  USB_BOT_CSW_SIGNATURE, cbw.dCBWTag);
        laser_mass_storage_reset(entry);
        return BOT_FAIL_PHASE_ERROR;
    }

    if (csw_status) {
        *csw_status = csw.bCSWStatus;
    }

    if (csw.bCSWStatus == USB_BOT_STATUS_PHASE_ERROR) {
        /* BBB 6.6.3/6.7: the host shall perform a Reset Recovery, before any
         * other command - REQUEST SENSE included, which the device would be
         * entitled to reject like the rest. Done here, the only place that
         * knows a Phase Error happened. */
        LOG_QUIRK(entry, "Phase Error (CSW 02h): performing Reset Recovery");
        laser_mass_storage_reset(entry);
        return BOT_FAIL_PHASE_ERROR;
    }

    /* BBB 6.3: for status 00h/01h, a CSW is meaningful only if its residue
     * does not exceed the requested length. One that does contradicts itself
     * and cannot be trusted. A plain error is the lighter response the
     * specification allows, the device not necessarily being out of sync. */
    if (csw.dCSWDataResidue > (uint32_t)data_len) {
        LOG_QUIRK(entry, "CSW not meaningful: residue %u > requested %d",
                  csw.dCSWDataResidue, data_len);
        return -1;
    }

    /* How many bytes of the data phase count? The wire count and the residue
     * do not always agree, and which one is wrong depends on the hardware: a
     * conforming device may pad a short transfer to full length (BBB cases
     * 4/5), making the residue right; several USB-SATA bridges in optical
     * enclosures report a residue that is simply wrong - Linux carries
     * US_FL_IGNORE_RESIDUE for them, the INIC-3619 among others - making the
     * wire count right. So the residue is used only where it cannot make
     * things worse:
     *
     *   residue == 0            both agree: the common case.
     *   transferred < data_len  the device sent short, so there is no padding
     *                           to see through: the smaller of the two, never
     *                           more than actually arrived.
     *   transferred == data_len ambiguous. Believing the residue would
     *     and residue > 0       truncate every read on such a bridge, so the
     *                           wire count is kept, and the contradiction
     *                           logged once per device. */
    if (data_len > 0 && data && actual_len) {
        int by_residue = data_len - (int)csw.dCSWDataResidue;

        if (csw.dCSWDataResidue == 0) {
            *actual_len = data_transferred;
        } else if (data_transferred < data_len) {
            *actual_len = by_residue < data_transferred ? by_residue
                                                        : data_transferred;
        } else {
            if (!entry->residue_quirk_logged) {
                entry->residue_quirk_logged = 1;
                LOG_QUIRK(entry, "residue %u contradicts a full %d-byte "
                                 "transfer; trusting the wire count "
                                 "(further occurrences not logged)",
                          csw.dCSWDataResidue, data_transferred);
            }
            *actual_len = data_transferred;
        }
    }

    if (csw.bCSWStatus != USB_BOT_STATUS_PASS) {
        return -1;
    }

    return 0;
}
