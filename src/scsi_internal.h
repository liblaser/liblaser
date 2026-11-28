/*****************************************************************************
 * scsi_internal.h: what the files of the SCSI layer share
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
 * The vocabulary and the helpers that scsi.c, ready.c, read.c and medium.c
 * share, and nothing outside them includes: sense codes, what a sense says of
 * the medium, GET EVENT STATUS NOTIFICATION's media class, and the commands
 * below the retries of laser_scsi_cdb().
 *****************************************************************************/

#ifndef LASER_SCSI_INTERNAL_H
#define LASER_SCSI_INTERNAL_H

#include <stdint.h>

#include "laser_internal.h"

/* Fixed-format sense data (SPC): sense key in the low nibble of byte 2,
 * Additional Sense Code (ASC) in byte 12, its qualifier (ASCQ) in byte 13.
 * Values checked against T10's assignment list (t10.org/lists/asc-num.txt).
 *
 * Whether the ASCQ must be matched depends on the ASC: every 3Ah qualifier
 * means "no medium" to an ordinary command, while under 28h only 00h means a
 * changed medium - 02h is a dual-layer DVD crossing layers mid-playback. */
#define SCSI_SENSE_KEY_NOT_READY        0x02
#define SCSI_SENSE_KEY_UNIT_ATTENTION   0x06

/* Sense keys that no retry can turn into a success: the drive understood
 * the command and refuses it as issued - a malformed CDB, an LBA past the
 * end, a scrambled sector before authentication. */
#define SCSI_SENSE_KEY_ILLEGAL_REQUEST  0x05
#define SCSI_SENSE_KEY_DATA_PROTECT     0x07

/* A sector the drive could not read, its own retries and error correction
 * spent: see LASER_READ_MAX_MEDIUM_ERRORS. */
#define SCSI_SENSE_KEY_MEDIUM_ERROR     0x03

/* The drive itself failing - a servo that cannot follow the track, a laser
 * that cannot focus. On a read it gets the short budget of a medium error:
 * the drive has tried. But it is said of scratched sectors and by an
 * underpowered drive alike, so nothing is held against the blocks. */
#define SCSI_SENSE_KEY_HARDWARE_ERROR   0x04

/* Nothing is recorded there: the area of a recordable disc past what was
 * written. As final as a refusal, and reported as one. */
#define SCSI_SENSE_KEY_BLANK_CHECK      0x08

/* A read the drive answered with a medium error is not tried again: the
 * drive has already retried the sector itself, for seconds - fourteen a
 * read on a drive seen, three on a JMicron bridge - and the same command
 * again mostly repeats that work. read_chunked() narrows the failure down
 * with smaller reads instead, tried once each: the first of them reads the
 * start of the same sectors again, which is the second attempt a disc
 * read poorly - failing one attempt in several - may need, and finds where
 * the sectors that do not read start. */
#define LASER_READ_MAX_MEDIUM_ERRORS 1

/* A read the drive did not answer at all, twice in a row - each time ending
 * in a Reset Recovery - is not retried further: a drive stuck on a sector,
 * as some are on a scrambled one read without CSS authentication, does no
 * better the next four times, and the full budget turned one sector into
 * half a minute.
 *
 * Most often the second attempt is not made either: the drive is asked
 * whether it is ready after the first, see unit_ready_after_reset_locked()
 * in scsi.c. Nor ever after a data phase that had all of a read's time, 30
 * seconds (READ_DATA_PHASE_TIMEOUT_MS in bot.c), but for a drive spinning
 * up. A read made ahead gives up at the first, unasked. */
#define LASER_READ_MAX_RESETS   2

/* Under ILLEGAL REQUEST, read after a refused START STOP UNIT: "no such
 * opcode" and "not in this shape" call for opposite next steps. */
#define SCSI_ASC_INVALID_OPCODE         0x20
#define SCSI_ASC_INVALID_CDB_FIELD      0x24

/* 6Fh COPY PROTECTION KEY EXCHANGE FAILURE and neighbours, all under ILLEGAL
 * REQUEST, with three different remedies:
 *
 *   6Fh/00h AUTHENTICATION FAILURE
 *   6Fh/01h KEY NOT PRESENT
 *   6Fh/02h KEY NOT ESTABLISHED   -> re-authenticate; the sector is not
 *                                    permanently unreadable.
 *   6Fh/03h READ OF SCRAMBLED SECTOR WITHOUT AUTHENTICATION
 *                                 -> unreadable as things stand.
 *   6Fh/04h MEDIA REGION CODE IS MISMATCHED TO LOGICAL UNIT REGION
 *   6Fh/05h DRIVE REGION MUST BE PERMANENT/REGION RESET COUNT ERROR
 *                                 -> not an authentication problem; the user
 *                                    must be told, and the drive's region
 *                                    never changed on their behalf. */
#define SCSI_ASC_COPY_PROTECTION        0x6f
#define SCSI_ASCQ_CP_AUTH_FAILURE       0x00
#define SCSI_ASCQ_CP_KEY_NOT_PRESENT    0x01
#define SCSI_ASCQ_CP_KEY_NOT_ESTABLISHED 0x02
#define SCSI_ASCQ_CP_SCRAMBLED          0x03
#define SCSI_ASCQ_CP_REGION_MISMATCH    0x04
#define SCSI_ASCQ_CP_REGION_PERMANENT   0x05

/* 04h: not ready, 04h/01h being "becoming ready". In the spin-up wait it
 * raises the ceiling and is recorded: a drive that leaves the bus right after
 * saying it was drawing spindle current. In laser_scsi_cdb() it is waited
 * out rather than retried.
 *
 * Two qualifiers under it are not a drive working on it, and no wait brings
 * them to ready:
 *
 *   04h/02h INITIALIZING COMMAND REQUIRED  the unit is stopped, and stays so
 *                                          until told to start
 *   04h/03h MANUAL INTERVENTION REQUIRED   somebody has to go to the drive
 *
 * The others - cause not reportable, an operation in progress - are waited
 * for like 04h/01h. */
#define SCSI_ASC_BECOMING_READY         0x04
#define SCSI_ASCQ_NR_START_NEEDED       0x02
#define SCSI_ASCQ_NR_INTERVENTION       0x03

/* Under MEDIUM ERROR, 02h/00h NO SEEK COMPLETE: the drive could not settle
 * on the track asked for. */
#define SCSI_ASC_NO_SEEK_COMPLETE       0x02

/* Under HARDWARE ERROR, 3Eh/02h TIMEOUT ON LOGICAL UNIT: a drive giving up,
 * after seconds of trying, on a sector a protection made unreadable - what
 * other drives answer with a MEDIUM ERROR. */
#define SCSI_ASC_LU_FAILURE             0x3e
#define SCSI_ASCQ_LU_TIMEOUT            0x02

#define SCSI_ASC_MEDIUM_NOT_PRESENT     0x3a
/* The qualifiers under 3Ah, which the spin-up wait tells apart. 3Ah/02h, tray
 * OPEN, is a physical fact no command or wait changes. 3Ah/00h and 3Ah/01h
 * only say the drive has no medium state, which is also what a parked drive
 * answers about a disc in its own closed tray. */
#define SCSI_ASCQ_MEDIUM_NOT_PRESENT      0x00
#define SCSI_ASCQ_TRAY_CLOSED             0x01
#define SCSI_ASCQ_TRAY_OPEN               0x02

#define SCSI_ASC_MEDIUM_MAY_HAVE_CHANGED 0x28
/* 28h/00h NOT READY TO READY CHANGE, MEDIUM MAY HAVE CHANGED - the only
 * qualifier under ASC 28h that actually means the disc was swapped. */
#define SCSI_ASCQ_MEDIUM_MAY_HAVE_CHANGED 0x00
/* 28h/02h FORMAT-LAYER MAY HAVE CHANGED - dual-layer boundary crossing,
 * transient and retryable; explicitly NOT an ejection. */
#define SCSI_ASCQ_FORMAT_LAYER_CHANGED    0x02

/* The ceiling once the drive has answered 04h/01h BECOMING READY: unlike the
 * other "not ready" answers, that one says the drive is working on it. A
 * Blu-ray drive behind a 152d:0583 bridge was seen answering it for more than
 * 15 s while loading a disc just inserted. Also the ceiling of a command
 * answered it, counted from that answer. */
#define LASER_BECOMING_READY_MAX_WALL_MS 30000

/* What a sense says of the medium. */
typedef enum {
    MEDIUM_SENSE_OTHER = 0,
    /** 02h/3Ah, tray closed or no qualifier: an empty tray, and a parked
     * drive holding a disc alike. */
    MEDIUM_SENSE_ABSENT,
    /** 02h/3Ah/02h. */
    MEDIUM_SENSE_TRAY_OPEN,
    /** 02h/04h, becoming ready: the drive is loading or spinning up. */
    MEDIUM_SENSE_LOADING,
    /** 02h/04h/02h: stopped, until a START STOP UNIT starts it. */
    MEDIUM_SENSE_START_NEEDED,
    /** 02h/04h/03h: not ready until somebody goes to the drive. */
    MEDIUM_SENSE_INTERVENTION,
} medium_sense_t;

medium_sense_t laser_medium_sense(uint8_t sense_key, uint8_t asc,
                                  uint8_t ascq);

/* GET EVENT STATUS NOTIFICATION (opcode 4Ah), media class: the event codes
 * in the low nibble of the descriptor's first byte, the status bits in its
 * second. */
#define GESN_CLASS_MEDIA            4
#define GESN_MEDIA_EJECT_REQUEST    1
#define GESN_MEDIA_NEW              2
#define GESN_MEDIA_REMOVAL          3
#define GESN_MEDIA_CHANGED          4
#define GESN_MEDIA_STATUS_TRAY_OPEN 0x01
#define GESN_MEDIA_STATUS_PRESENT   0x02

/* An answer of GET EVENT STATUS NOTIFICATION, media class. */
typedef struct {
    int     nea;        /* no event of the class asked for is supported */
    int     cls;        /* the class answered */
    int     event;      /* GESN_MEDIA_* */
    int     tray_open;
    int     present;    /* not trusted: see laser_medium_t */
    uint8_t raw[4];     /* bytes 2 to 5, for the log */
    int     length;     /* bytes received */
} gesn_media_t;

/* scsi.c */

/* What a LASER_ERR_IO of a read is, as far as the drive said. */
typedef enum {
    /* The drive's or the transport's: a drive not ready within its budget,
     * a hardware error, a bridge failing a transfer. Nothing is said of the
     * blocks. Also the value for any status but LASER_ERR_IO. */
    LASER_FAILURE_OTHER = 0,
    /* The drive answered MEDIUM ERROR: it reached the sector and could not
     * read it. */
    LASER_FAILURE_MEDIUM,
    /* The drive did not answer the read at all - each attempt ending in a
     * Reset Recovery - while answering a TEST UNIT READY that it is ready,
     * or answering nothing since, or saying afterwards, in deferred sense,
     * that it could not read - or, for a read made ahead, not answering in
     * a read's whole time: stuck on those sectors, as on the unreadable
     * ones some protections put on purpose. With LASER_FAILURE_MEDIUM, the
     * two failures that are the disc's. */
    LASER_FAILURE_NO_ANSWER,
} laser_failure_cause_t;

/* Why a command failed, as far as the drive said: for a caller that reacts
 * to one answer differently from the others. */
typedef struct {
    laser_failure_cause_t cause;
    /* The last sense REQUEST SENSE read, 0xff/00/00 if none was. */
    uint8_t sense_key;
    uint8_t asc;
    uint8_t ascq;
    /* Of a read the drive stopped answering in the middle of, or failed in
     * its data phase: the bytes it had sent by then, which are in the
     * caller's buffer - the sectors before the one it stopped on. 0
     * otherwise. */
    int received;
} laser_failure_t;

/* laser_scsi_cdb(), giving up on a read after @p max_medium_errors attempts
 * the drive answered with a medium error - LASER_READ_MAX_MEDIUM_ERRORS -
 * and after @p max_resets attempts it did not answer at all rather than
 * LASER_READ_MAX_RESETS - 1 for a read made ahead - and saying why it
 * failed through @p why, if not NULL. */
laser_status_t laser_scsi_cdb_read(int token,
                                   const uint8_t *cdb, int cdb_len,
                                   uint8_t *data, int data_len,
                                   int data_in, int *actual_len,
                                   int max_medium_errors, int max_resets,
                                   laser_failure_t *why);

/* One command, without the retries of laser_scsi_cdb(), and why it failed:
 * when its CSW says FAIL, the sense REQUEST SENSE reads, into @p sense_key,
 * @p asc and @p ascq - left 0xff/00/00 otherwise, and not asked for when
 * @p sense_key is NULL. A data phase, if any, is DATA-IN.
 *
 * Returns laser_bot_send_locked()'s code; @p actual_len and @p csw_status
 * may be NULL.
 *
 * Caller MUST already hold entry->io_lock. */
int laser_command_locked(laser_entry_t *entry, const uint8_t *cdb,
                         int cdb_len, uint8_t *data, int data_len,
                         int *actual_len, int *csw_status,
                         uint8_t *sense_key, uint8_t *asc, uint8_t *ascq);

/* SCSI TEST UNIT READY (opcode 0x00): no data phase, the CSW status alone
 * says whether the unit is ready, the sense why not - as
 * laser_command_locked().
 *
 * Returns laser_bot_send_locked()'s code as is: 0 means ready,
 * BOT_FAIL_NO_DEVICE means gone, anything else not ready yet.
 *
 * Caller MUST already hold entry->io_lock. */
int laser_test_unit_ready_locked(laser_entry_t *entry, uint8_t *sense_key,
                                 uint8_t *asc, uint8_t *ascq);

/* Whether the operation in progress on this thread must give up: the token
 * was cancelled (laser_release()), or this thread's consumer asked to stop
 * (laser_set_abort_cb()). Asked at every checkpoint: before a command queues
 * for the drive, between its attempts, between the chunks of a block read,
 * and on every round of a readiness wait. */
int laser_must_stop(const laser_entry_t *entry);

/* Sleeps @p ms with io_lock released, then takes it again: for the delays
 * between the attempts of a command, and the rounds of a wait, so that the
 * other consumers of the drive - a poll, the player, libdvdcss - are not held
 * up for the whole of a retry budget, or of a thirty-second wait for a drive
 * becoming ready. Whatever the caller knew of the drive's state may have
 * changed by the time it returns.
 *
 * Caller MUST hold entry->io_lock; holds it again on return. */
void laser_sleep_unlocked(laser_entry_t *entry, int ms);

/* Now on CLOCK_MONOTONIC, in milliseconds: for the budgets, which the
 * system clock being stepped - as Android does routinely after a boot or a
 * network change - must not stretch or cut, and for a time kept in an
 * entry. */
int64_t laser_monotonic_ms_now(void);

/* The delay before another attempt. An idempotent command lets the other
 * consumers in meanwhile (laser_sleep_unlocked()); a command changing CSS
 * state keeps the drive, its sequence being the one thing io_lock must not
 * let another command into. */
void laser_retry_delay(laser_entry_t *entry, int idempotent);

/* medium.c */

/* One GET EVENT STATUS NOTIFICATION, polled, media class, decoded into
 * @p out. Returns laser_bot_send_locked()'s code, -1 for an answer too short
 * to decode; the sense as laser_command_locked(), @p sense_key may be NULL.
 *
 * Caller MUST already hold entry->io_lock. */
int laser_gesn_media_locked(laser_entry_t *entry, gesn_media_t *out,
                            uint8_t *sense_key, uint8_t *asc, uint8_t *ascq);

/* read.c */

/* The disc changed, or left: what was known of its blocks goes with it, and
 * laser_entry_t::media_generation says so to every consumer.
 *
 * Called wherever the drive says so, by whichever command it says it to: a
 * UNIT ATTENTION is reported once, to one consumer, and the others would
 * otherwise go on with the blocks and the size of the disc before.
 *
 * Caller MUST already hold entry->io_lock. */
void laser_disc_changed_locked(laser_entry_t *entry);

/* The same, taking entry->io_lock: the caller MUST NOT hold it. */
void laser_forget_disc(laser_entry_t *entry, int token);

#endif /* LASER_SCSI_INTERNAL_H */
