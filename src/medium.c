/*****************************************************************************
 * medium.c: the medium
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
 * What the drive says of the disc in its tray: the media poll (GET EVENT
 * STATUS NOTIFICATION, or TEST UNIT READY on a drive without it), whether
 * the unit is ready, the tray lock, eject, the capacity, and whether the disc's DVD region matches the
 * drive's.
 *****************************************************************************/

#include <string.h>

#include "laser.h"
#include "laser_internal.h"
#include "scsi_internal.h"

/* How long after a failed attempt a media poll leaves the drive alone (see
 * poll_lock()): past the retry delay, so that a poll never lands between
 * two attempts, and past one poll interval of the application's, so that
 * the next poll finds a drive that has had time to recover. */
#define LASER_POLL_QUIET_MS     3000

/* See scsi_internal.h. */
int laser_gesn_media_locked(laser_entry_t *entry, gesn_media_t *out,
                            uint8_t *sense_key, uint8_t *asc, uint8_t *ascq)
{
    uint8_t cdb[10] = { 0 };
    cdb[0] = 0x4a;                  /* GET EVENT STATUS NOTIFICATION */
    cdb[1] = 0x01;                  /* Polled */
    cdb[4] = 1 << GESN_CLASS_MEDIA; /* notification class request */
    cdb[8] = 0x08;                  /* header + media event descriptor */

    uint8_t buf[8] = { 0 };
    memset(out, 0, sizeof(*out));
    int rc = laser_command_locked(entry, cdb, sizeof(cdb), buf, sizeof(buf),
                                  &out->length, NULL, sense_key, asc, ascq);
    if (rc != 0)
        return rc;
    if (out->length < 8)
        return -1;

    /* Header: [0..1] descriptor length, [2] bit 7 NEA and the class in bits
     * 0-2, [3] supported classes. Media descriptor: [4] event code, [5]
     * status bits, [6..7] slot range. */
    out->nea       = (buf[2] & 0x80) != 0;
    out->cls       = buf[2] & 0x07;
    out->event     = buf[4] & 0x0f;
    out->tray_open = (buf[5] & GESN_MEDIA_STATUS_TRAY_OPEN) != 0;
    out->present   = (buf[5] & GESN_MEDIA_STATUS_PRESENT) != 0;
    memcpy(out->raw, buf + 2, sizeof(out->raw));
    return 0;
}

/* See laser_internal.h. */
void laser_drop_media_events(laser_entry_t *entry)
{
    pthread_mutex_lock(&entry->io_lock);

    /* A drive holds few events, and a firmware that never answers "no
     * change" is not asked for ever. */
    for (int i = 0; i < 4 && entry->wait_state == LASER_WAIT_READY; i++) {
        gesn_media_t g;
        if (laser_gesn_media_locked(entry, &g, NULL, NULL, NULL) != 0 ||
            g.nea || g.cls != GESN_CLASS_MEDIA || g.event == 0)
            break;
        LOGI("token=%d: media event %d (raw %02x %02x) from before the "
             "registration, dropped", entry->token, g.event, g.raw[2],
             g.raw[3]);
    }

    pthread_mutex_unlock(&entry->io_lock);
}

/* ============================================================================
 * What the medium is, and how fast it is read
 * ========================================================================= */

/* See laser_internal.h. */
laser_family_t laser_medium_family(int token)
{
    uint8_t cdb[10] = { 0 };
    cdb[0] = 0x46; /* GET CONFIGURATION */
    cdb[1] = 0x00; /* RT 00b: every feature, of which only the header is read */
    cdb[8] = 32;   /* allocation length */

    uint8_t buf[32] = { 0 };
    int actual_len = 0;
    laser_status_t st = laser_scsi_cdb(token, cdb, sizeof(cdb),
                                       buf, sizeof(buf), 1, &actual_len);
    if (st != LASER_OK || actual_len < 8) {
        LOGI("token=%d: GET CONFIGURATION unanswered (status %d, %d bytes) - "
             "medium unknown", token, (int)st, actual_len);
        return LASER_FAMILY_UNKNOWN;
    }

    unsigned profile = ((unsigned)buf[6] << 8) | buf[7];
    laser_family_t family;

    if (profile >= 0x0008 && profile <= 0x000A)      /* CD-ROM, CD-R, CD-RW */
        family = LASER_FAMILY_CD;
    else if (profile >= 0x0010 && profile <= 0x002F) /* DVD-ROM ... DVD+R DL */
        family = LASER_FAMILY_DVD;
    else if (profile >= 0x0040 && profile <= 0x004F) /* BD-ROM, BD-R, BD-RE */
        family = LASER_FAMILY_BD;
    else
        family = LASER_FAMILY_UNKNOWN;

    LOGI("token=%d: current profile 0x%04x (%s)", token, profile,
         family == LASER_FAMILY_CD  ? "CD"
         : family == LASER_FAMILY_DVD ? "DVD"
         : family == LASER_FAMILY_BD  ? "BD" : "unknown");
    return family;
}

/* The nominal read rate of each family, its "1x", in kB/s of 1000 bytes as
 * the two commands below count: 75 sectors of 2352 bytes a second for a CD,
 * 11.08 Mbit/s for a DVD, 35.97 Mbit/s for a BD. */
#define LASER_1X_CD_KB   177
#define LASER_1X_DVD_KB  1385
#define LASER_1X_BD_KB   4496

/* SET STREAMING (B6h), one performance descriptor for the whole medium:
 * @p kb kB a second, or with @p kb 0 the drive's own defaults back (RDD). */
static laser_status_t set_streaming(int token, uint32_t kb)
{
    uint8_t cdb[12] = { 0 };
    uint8_t desc[28] = { 0 };

    cdb[0]  = 0xb6;             /* SET STREAMING */
    cdb[8]  = 0x00;             /* type: performance descriptor */
    cdb[9]  = 0;                /* parameter list length, big-endian */
    cdb[10] = sizeof(desc);

    if (kb == 0) {
        desc[0] = 0x04;         /* RDD: restore drive defaults */
    }
    /* Start LBA 0, bytes 4-7; end LBA, bytes 8-11: the whole medium. */
    desc[8] = desc[9] = desc[10] = desc[11] = 0xff;
    /* Read size, kB, bytes 12-15, per read time, ms, bytes 16-19: a second.
     * The same for writing, bytes 20-27, as the programs known to send this
     * command fill them. */
    desc[12] = desc[20] = (uint8_t)(kb >> 24);
    desc[13] = desc[21] = (uint8_t)(kb >> 16);
    desc[14] = desc[22] = (uint8_t)(kb >> 8);
    desc[15] = desc[23] = (uint8_t)kb;
    desc[18] = desc[26] = 1000 >> 8;
    desc[19] = desc[27] = 1000 & 0xff;

    return laser_scsi_cdb(token, cdb, sizeof(cdb), desc, sizeof(desc),
                          /* data_in = */ 0, NULL);
}

/* SET CD SPEED (BBh): @p kb kB a second, FFFFh at most, which is also "as
 * fast as you can". The older command, which many drives take for a DVD
 * too. */
static laser_status_t set_cd_speed(int token, uint32_t kb)
{
    uint8_t cdb[12] = { 0 };
    const uint16_t read = kb == 0 || kb > 0xffff ? 0xffff : (uint16_t)kb;

    cdb[0] = 0xbb;              /* SET CD SPEED */
    cdb[2] = (uint8_t)(read >> 8);
    cdb[3] = (uint8_t)read;
    cdb[4] = 0xff;              /* write speed: as fast as it can */
    cdb[5] = 0xff;

    return laser_scsi_cdb(token, cdb, sizeof(cdb), NULL, 0, 0, NULL);
}

laser_status_t laser_set_speed(int token, int times)
{
    uint32_t kb = 0;

    if (times > 0) {
        switch (laser_medium_family(token)) {
        case LASER_FAMILY_CD:  kb = LASER_1X_CD_KB;  break;
        case LASER_FAMILY_DVD: kb = LASER_1X_DVD_KB; break;
        case LASER_FAMILY_BD:  kb = LASER_1X_BD_KB;  break;
        case LASER_FAMILY_UNKNOWN:
            LOGI("token=%d: read speed not set: the medium is not known",
                 token);
            return LASER_ERR_REFUSED;
        }
        kb *= (uint32_t)times;
    }

    laser_status_t st = set_streaming(token, kb);
    const char *how = "SET STREAMING";

    /* Refused, or failed for a reason of the drive's: the older command.
     * Not when there is nobody left to ask. */
    if (st != LASER_OK && st != LASER_ERR_MEDIA_GONE &&
        st != LASER_ERR_NO_DEVICE && st != LASER_ERR_CANCELLED &&
        st != LASER_ERR_NO_SUCH_TOKEN) {
        st = set_cd_speed(token, kb);
        how = "SET CD SPEED";
    }

    if (st != LASER_OK) {
        LOGI("token=%d: read speed not set (status %d): the drive keeps its "
             "own", token, (int)st);
    } else if (kb == 0) {
        LOGI("token=%d: read speed given back to the drive (%s)", token, how);
    } else {
        LOGI("token=%d: read speed asked: %dx, %u kB/s (%s)", token, times,
             (unsigned)kb, how);
    }
    return st;
}

/* ============================================================================
 * DVD region (laser_region_mismatch)
 * ========================================================================= */

/* Region masks, in both structures, are "one bit per region, SET means
 * PROHIBITED": a region-1 disc reads 0xFE, a drive set to region 2 reads
 * 0xFD. So the regions something permits are the complement, and disc and
 * drive agree exactly when their permitted sets intersect. */
#define LASER_REGION_ALL        0xFF

/* Byte 4 >> 6 of the RPC state. 0: no region set yet, which is no mismatch -
 * the drive adopts the first disc's region by itself. */
#define LASER_RPC_TYPE_NONE     0x00

/* Byte 6 of the RPC state. 0 is RPC-1: the drive enforces nothing. */
#define LASER_RPC_SCHEME_NONE   0x00

/* REPORT KEY, key format 08h: the drive's RPC state.
 *
 * @return 1 and the three fields set, 0 if the drive would not answer -
 *         which includes every non-DVD drive and is not an error here. */
static int report_rpc_state(int token, uint8_t *type, uint8_t *mask,
                            uint8_t *scheme)
{
    uint8_t cdb[12] = { 0 };
    uint8_t data[8] = { 0 };
    int actual = 0;

    cdb[0]  = 0xA4;                  /* REPORT KEY */
    cdb[8]  = sizeof(data) >> 8;     /* allocation length, big-endian */
    cdb[9]  = sizeof(data) & 0xFF;
    cdb[10] = 0x08;                  /* key format: RPC state. No AGID for
                                      * this format: the drive allocates
                                      * nothing. */

    if (laser_scsi_cdb(token, cdb, sizeof(cdb), data, sizeof(data), 1,
                       &actual) != LASER_OK
     || actual < (int)sizeof(data)) {
        return 0;
    }

    *type   = data[4] >> 6;
    *mask   = data[5];
    *scheme = data[6];
    return 1;
}

/* READ DVD STRUCTURE, format 01h: the disc's copyright information, whose
 * second byte is the Region Management Information.
 *
 * @return 1 and the mask set, 0 if the medium is not a DVD or carries no
 *         copyright structure. */
static int read_disc_region_mask(int token, uint8_t *rmi)
{
    uint8_t cdb[12] = { 0 };
    uint8_t data[8] = { 0 };
    int actual = 0;

    cdb[0] = 0xAD;                   /* READ DVD STRUCTURE */
    cdb[6] = 0x00;                   /* layer 0 */
    cdb[7] = 0x01;                   /* format: copyright information */
    cdb[8] = sizeof(data) >> 8;
    cdb[9] = sizeof(data) & 0xFF;

    if (laser_scsi_cdb(token, cdb, sizeof(cdb), data, sizeof(data), 1,
                       &actual) != LASER_OK
     || actual < (int)sizeof(data)) {
        return 0;
    }

    *rmi = data[5];
    return 1;
}

int laser_region_mismatch(int token, uint8_t *drive_mask, uint8_t *disc_mask)
{
    uint8_t type, dr_mask, scheme, di_mask;

    if (!report_rpc_state(token, &type, &dr_mask, &scheme)) {
        return 0;                    /* not a DVD drive, or would not say */
    }

    if (scheme == LASER_RPC_SCHEME_NONE || type == LASER_RPC_TYPE_NONE) {
        return 0;                    /* enforces nothing, or nothing set yet */
    }

    if (!read_disc_region_mask(token, &di_mask)) {
        return 0;                    /* not a DVD, or no copyright structure */
    }

    if (di_mask == 0x00) {
        return 0;                    /* region-free disc: plays anywhere */
    }

    /* Permitted sets are the complements; they agree if they intersect. */
    if ((uint8_t)(~dr_mask & ~di_mask & LASER_REGION_ALL) != 0) {
        return 0;
    }

    /* Written only on the answer that makes them meaningful - see laser.h. */
    if (drive_mask != NULL) {
        *drive_mask = dr_mask;
    }
    if (disc_mask != NULL) {
        *disc_mask = di_mask;
    }

    LOGI("token=%d: region mismatch, drive mask 0x%02x, disc mask 0x%02x",
         token, dr_mask, di_mask);
    return 1;
}

/* ============================================================================
 * The medium: events, tray lock, eject - see laser.h
 * ========================================================================= */

/* Takes io_lock for a poll, or fails at once - the poll skipped, and
 * answered LASER_ERR_BUSY - if another command holds it, or if a command failed an attempt less than
 * LASER_POLL_QUIET_MS ago. A poll only matters when the drive is idle, and
 * the next one comes a second or two later. Queued behind a read the drive
 * is failing, or slipping in while that read waits between two attempts -
 * io_lock is free then (laser_retry_delay()) - it sent its own command to a
 * drive still stuck, timed out, and added a Reset Recovery between the read's
 * attempts. Nothing is lost by skipping: the drive keeps a media event, and
 * a UNIT ATTENTION, until it is reported. */
static int poll_lock(laser_entry_t *entry)
{
    if (pthread_mutex_trylock(&entry->io_lock) != 0)
        return 0;

    if (entry->last_failure_ms != 0 &&
        laser_monotonic_ms_now() - entry->last_failure_ms
            < LASER_POLL_QUIET_MS) {
        pthread_mutex_unlock(&entry->io_lock);
        return 0;
    }
    return 1;
}

/* One GET EVENT STATUS NOTIFICATION, polled, media class.
 *
 * A single attempt, taken directly rather than through laser_scsi_cdb(): a
 * poll comes back every second or two, and the read retry policy - six
 * attempts, each possibly ending in a Reset Recovery - held the drive for
 * fifteen seconds and more on a failing one, the player's reads waiting
 * behind it. A UNIT ATTENTION alone is asked again at once: reported, it is
 * cleared, and costs nothing.
 *
 * Returns LASER_OK and fills @p out; LASER_ERR_BUSY for a poll skipped;
 * LASER_ERR_REFUSED only when the drive
 * says it has no media events - the command refused as ILLEGAL REQUEST, or
 * answered with "no event class supported" - which turns them off for the
 * token; LASER_ERR_NO_DEVICE; LASER_ERR_IO for anything else, a short or
 * odd answer included: one of those from a bridge having a bad moment must
 * not cost the token its media events, and with them the eject button of a
 * locked tray, for good. */
static laser_status_t media_events(laser_entry_t *entry,
                                   laser_media_status_t *out)
{
    gesn_media_t g;
    int rc = -1;
    uint8_t sense_key = 0xff, asc = 0, ascq = 0;

    /* A drive busy with another consumer's command is not polled: see
     * poll_lock(). */
    if (!poll_lock(entry))
        return LASER_ERR_BUSY;
    for (int attempt = 1; attempt <= 2; attempt++) {
        rc = laser_gesn_media_locked(entry, &g, &sense_key, &asc, &ascq);
        if (rc == 0 || rc == BOT_FAIL_NO_DEVICE ||
            sense_key != SCSI_SENSE_KEY_UNIT_ATTENTION)
            break;
        /* The UNIT ATTENTION of a changed medium, consumed here: said to
         * the other consumers, whatever event follows. */
        if (asc == SCSI_ASC_MEDIUM_MAY_HAVE_CHANGED &&
            ascq == SCSI_ASCQ_MEDIUM_MAY_HAVE_CHANGED) {
            if (entry->tray_locked)
                LOGI("token=%d: medium may have changed, tray locked - the "
                     "drive waking, the same disc", entry->token);
            else
                laser_disc_changed_locked(entry);
        }
    }
    pthread_mutex_unlock(&entry->io_lock);

    if (rc == BOT_FAIL_NO_DEVICE) {
        entry->device_gone = 1;
        return LASER_ERR_NO_DEVICE;
    }
    if (rc != 0) {
        if (sense_key == SCSI_SENSE_KEY_ILLEGAL_REQUEST)
            return LASER_ERR_REFUSED;
        return LASER_ERR_IO;
    }

    if (g.nea)
        return LASER_ERR_REFUSED;
    if (g.cls != GESN_CLASS_MEDIA)
        return LASER_ERR_IO;

    switch (g.event) {
    case GESN_MEDIA_EJECT_REQUEST:
        out->event = LASER_MEDIA_EJECT_REQUEST;
        break;
    case GESN_MEDIA_NEW:
    case GESN_MEDIA_CHANGED:
        out->event = LASER_MEDIA_NEW;
        break;
    case GESN_MEDIA_REMOVAL:
        out->event = LASER_MEDIA_REMOVED;
        break;
    default:
        out->event = LASER_MEDIA_NO_EVENT;
        break;
    }
    out->tray_open = g.tray_open;
    /* The "present" bit is not trusted: see laser_medium_t. */
    out->medium = LASER_MEDIUM_UNKNOWN;

    if (out->event != LASER_MEDIA_NO_EVENT)
        LOGI("token=%d: media event %d (raw %02x %02x), tray %s", entry->token,
             (int)out->event, g.raw[2], g.raw[3],
             out->tray_open ? "open" : "closed");
    return LASER_OK;
}

/* The same, from TEST UNIT READY, for a drive without media events. Taken
 * directly rather than through laser_scsi_cdb(), whose retries would wait
 * out the very states reported here. */
static laser_status_t media_from_unit_ready(laser_entry_t *entry,
                                            laser_media_status_t *out)
{
    if (!poll_lock(entry))
        return LASER_ERR_BUSY;

    uint8_t sense_key, asc, ascq;
    int rc = laser_test_unit_ready_locked(entry, &sense_key, &asc, &ascq);

    pthread_mutex_unlock(&entry->io_lock);

    if (rc == BOT_FAIL_NO_DEVICE) {
        entry->device_gone = 1;
        return LASER_ERR_NO_DEVICE;
    }
    if (rc == 0) {
        out->medium = LASER_MEDIUM_PRESENT;
        return LASER_OK;
    }

    switch (laser_medium_sense(sense_key, asc, ascq)) {
    case MEDIUM_SENSE_TRAY_OPEN:
        out->tray_open = 1;
        /* fall through */
    case MEDIUM_SENSE_ABSENT:
        out->medium = LASER_MEDIUM_ABSENT;
        return LASER_OK;
    case MEDIUM_SENSE_LOADING:
        out->medium = LASER_MEDIUM_PRESENT;
        return LASER_OK;
    case MEDIUM_SENSE_START_NEEDED:
    case MEDIUM_SENSE_INTERVENTION:
    case MEDIUM_SENSE_OTHER:
        break;
    }
    if (sense_key == SCSI_SENSE_KEY_UNIT_ATTENTION &&
        asc == SCSI_ASC_MEDIUM_MAY_HAVE_CHANGED &&
        ascq == SCSI_ASCQ_MEDIUM_MAY_HAVE_CHANGED) {
        out->event = LASER_MEDIA_NEW;
        return LASER_OK;
    }
    return sense_key == 0xff ? LASER_ERR_IO : LASER_OK;
}

static laser_status_t media_poll_entry(laser_entry_t *entry, int token,
                                       laser_media_status_t *out)
{
    if (laser_is_cancelled(entry))
        return LASER_ERR_CANCELLED;
    if (entry->device_gone)
        return LASER_ERR_NO_DEVICE;

    laser_status_t st = LASER_ERR_REFUSED;
    if (!entry->media_events_unsupported) {
        st = media_events(entry, out);
        if (st == LASER_ERR_REFUSED) {
            LOGI("token=%d, usb %04x:%04x: no media events, following the "
                 "medium with TEST UNIT READY", token, entry->vid, entry->pid);
            entry->media_events_unsupported = 1;
            memset(out, 0, sizeof(*out));
        }
    }
    if (st == LASER_ERR_REFUSED)
        st = media_from_unit_ready(entry, out);

    /* A tray opened or closed with no event to say so - as a drive does
     * with no disc in it - is otherwise nowhere in the log, and a disc put
     * in and never found reads as a tray never touched. With an event, the
     * event's own line says where the tray is. */
    /* Open, it holds no lock, whatever was asked: see tray_locked. */
    if (st == LASER_OK && out->tray_open)
        entry->tray_locked = 0;

    if (st == LASER_OK && out->tray_open != entry->tray_open_seen) {
        entry->tray_open_seen = out->tray_open;
        if (out->event == LASER_MEDIA_NO_EVENT)
            LOGI("token=%d: tray %s", token,
                 out->tray_open ? "opened" : "closed");
    }

    /* A new medium with the tray locked is the one already in, reported
     * again by a drive coming out of standby: see tray_locked. Not passed
     * on - a poller would identify the disc again. */
    if (st == LASER_OK && out->event == LASER_MEDIA_NEW && entry->tray_locked) {
        LOGI("token=%d: new-medium event, tray locked - the drive waking, "
             "the same disc", token);
        out->event = LASER_MEDIA_NO_EVENT;
    }

    /* Another disc, or none: the blocks known not to read were the last
     * one's, and its consumers are told (laser_media_generation()). */
    if (st == LASER_OK && (out->event == LASER_MEDIA_NEW ||
                           out->event == LASER_MEDIA_REMOVED))
        laser_forget_disc(entry, token);

    /* A new medium: the registration's wait answered for the one before, or
     * for an empty drive. Its "never became ready" would otherwise outlive
     * it for as long as a consumer keeps the device registered, and turn the
     * new disc away unprobed; lowered, the next laser_token_settle() waits
     * for this one instead. */
    if (st == LASER_OK && entry->wait_state != LASER_WAIT_READY &&
        (out->event == LASER_MEDIA_NEW ||
         out->medium == LASER_MEDIUM_PRESENT)) {
        pthread_mutex_lock(&entry->io_lock);
        entry->wait_state = LASER_WAIT_READY;
        pthread_mutex_unlock(&entry->io_lock);
        LOGI("token=%d: new medium, readiness to be checked again", token);
    }
    return st;
}

laser_status_t laser_media_poll(int token, laser_media_status_t *out)
{
    if (out == NULL) {
        LOGE("token=%d: laser_media_poll: NULL status", token);
        return LASER_ERR_INVALID;
    }
    memset(out, 0, sizeof(*out));

    /* Pinned: a poller often runs under a claim that is its application's,
     * released from another thread - on an unplug above all, which is when
     * a poll is most likely to be waiting on the drive. */
    laser_entry_t *entry = laser_pin(token);
    if (entry == NULL)
        return LASER_ERR_NO_SUCH_TOKEN;

    laser_status_t st = media_poll_entry(entry, token, out);
    laser_unpin(entry);
    return st;
}

/* One TEST UNIT READY, with the poll's manners: skipped when another command
 * holds the drive or one failed moments ago (poll_lock()). A UNIT ATTENTION
 * alone is asked again at once, as the poll does: reported, it is cleared,
 * and most often says the drive has just loaded its medium. A medium gone or
 * changed is said to every consumer of the token, as the readiness wait
 * does. */
static int unit_ready_entry(laser_entry_t *entry, int token)
{
    if (laser_is_cancelled(entry))
        return LASER_ERR_CANCELLED;
    if (entry->device_gone)
        return LASER_ERR_NO_DEVICE;
    if (!poll_lock(entry))
        return LASER_ERR_BUSY;

    const int was_not_ready = entry->wait_state != LASER_WAIT_READY;
    uint8_t sense_key = 0xff, asc = 0, ascq = 0;
    int rc = -1;
    for (int attempt = 1; attempt <= 2; attempt++) {
        sense_key = 0xff;
        rc = laser_test_unit_ready_locked(entry, &sense_key, &asc, &ascq);
        if (rc == 0 || rc == BOT_FAIL_NO_DEVICE ||
            sense_key != SCSI_SENSE_KEY_UNIT_ATTENTION)
            break;
        /* With the tray locked, the same disc: see tray_locked. */
        if (asc == SCSI_ASC_MEDIUM_MAY_HAVE_CHANGED &&
            ascq == SCSI_ASCQ_MEDIUM_MAY_HAVE_CHANGED && !entry->tray_locked)
            laser_disc_changed_locked(entry);
    }

    if (rc != 0 && rc != BOT_FAIL_NO_DEVICE) {
        const medium_sense_t medium = laser_medium_sense(sense_key, asc, ascq);
        if (medium == MEDIUM_SENSE_ABSENT || medium == MEDIUM_SENSE_TRAY_OPEN)
            laser_disc_changed_locked(entry);
    }
    /* Ready now: the "never became ready" of a wait that ran out no longer
     * holds - the next laser_token_settle() need not wait. And the tray
     * unlock registration left out of a silent drive is due. */
    const int unlock = rc == 0 && entry->wait_silent && !entry->tray_locked;
    if (rc == 0) {
        entry->wait_state = LASER_WAIT_READY;
        entry->wait_silent = 0;
    }
    pthread_mutex_unlock(&entry->io_lock);
    if (unlock)
        laser_allow_medium_removal(entry);

    if (rc == BOT_FAIL_NO_DEVICE) {
        entry->device_gone = 1;
        return LASER_ERR_NO_DEVICE;
    }
    if (rc == 0) {
        if (was_not_ready)
            LOGI("token=%d: unit ready now, after its wait ran out", token);
        return 1;
    }
    /* Not answered at all: no sense, the drive saying nothing. */
    return sense_key == 0xff ? LASER_ERR_IO : 0;
}

int laser_unit_ready(int token)
{
    /* Pinned, as laser_media_poll(): the claim may be released from another
     * thread meanwhile. */
    laser_entry_t *entry = laser_pin(token);
    if (entry == NULL)
        return LASER_ERR_NO_SUCH_TOKEN;

    const int ready = unit_ready_entry(entry, token);
    laser_unpin(entry);
    return ready;
}

laser_status_t laser_media_lock(int token, int locked)
{
    uint8_t cdb[6] = { 0 };
    cdb[0] = 0x1e;              /* PREVENT ALLOW MEDIUM REMOVAL */
    cdb[4] = locked ? 0x01 : 0x00;

    laser_status_t st = laser_scsi_cdb(token, cdb, sizeof(cdb), NULL, 0, 0,
                                       NULL);
    LOGI("token=%d: tray %s -> %d", token, locked ? "lock" : "unlock",
         (int)st);

    /* Recorded once the drive took it; an unlock refused leaves it unknown,
     * which is taken for unlocked. */
    laser_entry_t *entry = laser_pin(token);
    if (entry != NULL) {
        entry->tray_locked = locked && st == LASER_OK;
        laser_unpin(entry);
    }
    return st;
}

laser_status_t laser_capacity(int token, uint32_t *num_blocks)
{
    if (num_blocks == NULL) {
        LOGE("token=%d: laser_capacity() with no place for the answer",
             token);
        return LASER_ERR_INVALID;
    }

    uint8_t cdb[10] = { 0 };
    cdb[0] = 0x25;  /* READ CAPACITY(10) */

    uint8_t data[8] = { 0 };
    int actual = 0;
    laser_status_t st = laser_scsi_cdb(token, cdb, sizeof(cdb), data,
                                       sizeof(data), 1, &actual);
    if (st != LASER_OK) {
        LOGW("token=%d: READ CAPACITY failed (status %d)", token, (int)st);
        return st;
    }
    if (actual < (int)sizeof(data)) {
        LOGW("token=%d: READ CAPACITY answered %d of %d bytes", token, actual,
             (int)sizeof(data));
        return LASER_ERR_IO;
    }

    const uint32_t last_lba = ((uint32_t)data[0] << 24) |
                              ((uint32_t)data[1] << 16) |
                              ((uint32_t)data[2] << 8) | (uint32_t)data[3];
    const uint32_t block_size = ((uint32_t)data[4] << 24) |
                                ((uint32_t)data[5] << 16) |
                                ((uint32_t)data[6] << 8) | (uint32_t)data[7];

    /* READ CAPACITY(10)'s overflow sentinel: implausible on optical media. */
    if (last_lba == 0xFFFFFFFFu) {
        LOGW("token=%d: READ CAPACITY reports the 32-bit overflow sentinel",
             token);
        return LASER_ERR_IO;
    }
    if (block_size != 2048) {
        LOGW("token=%d: READ CAPACITY reports %u-byte blocks, expected 2048",
             token, block_size);
        return LASER_ERR_IO;
    }

    *num_blocks = last_lba + 1;
    return LASER_OK;
}

laser_status_t laser_media_eject(int token)
{
    uint8_t cdb[6] = { 0 };
    cdb[0] = 0x1b;  /* START STOP UNIT */
    cdb[1] = 0x01;  /* IMMED: the tray takes seconds */
    cdb[4] = 0x02;  /* LOEJ, START clear: eject */

    laser_status_t st = laser_scsi_cdb(token, cdb, sizeof(cdb), NULL, 0, 0,
                                       NULL);
    LOGI("token=%d: eject -> %d", token, (int)st);
    return st;
}
