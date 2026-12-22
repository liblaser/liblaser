/*****************************************************************************
 * fs_internal.h: what disc.c and fs.c share to read a disc's file systems
 *****************************************************************************
 * Copyright (C) 2026 Authors
 *
 * Authors: Pierre Bogdanovscky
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
 * udf_input.c's input for libudfread, and the layout of an ISO 9660
 * directory record. Commands go through laser.h only.
 *****************************************************************************/

#ifndef LASER_FS_INTERNAL_H
#define LASER_FS_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include <udfread.h>
#include <blockinput.h>

#include "laser.h"

/* The size of a block of either file system, and of the disc's. */
#define LASER_FS_BLOCK_BYTES 2048

/* ============================================================================
 * UDF: udf_input.c
 * ============================================================================ */

/* Blocks read at once for a smaller request of libudfread, and kept for the
 * next ones: one command. libudfread reads the filesystem's structures a
 * block at a time - the anchor, the volume descriptors, each directory and
 * each file entry - and they sit together at the start of the volume, or in
 * a Blu-ray's metadata partition; a folder's file entries, which listing it
 * opens one by one for their sizes, mostly sit together too. */
#define LASER_UDF_WINDOW_BLOCKS 32

typedef struct {
    struct udfread_block_input base; /* must be first member */
    int token;

    /* The window: LASER_UDF_WINDOW_BLOCKS blocks, NULL if there is none;
     * where it starts and how many blocks of it are valid, 0 when empty. */
    uint8_t *window;
    uint32_t window_lba;
    int window_blocks;

    /* Set while a file's own data is read rather than the filesystem's
     * structures: no window then. What follows a DVD's IFO is its VOB, whose
     * sectors a drive refuses until authenticated, and a window reaching
     * them is a command spent on a refusal. */
    bool file_data;

    /* The first failure since the last laser_udf_reset(), LASER_OK if none:
     * libudfread answers NULL for a path missing and for a read failed alike,
     * and this tells them apart. A terminal status - the disc or the drive
     * gone, the operation called off - is kept for good: the rest of the
     * walk fails at once instead of asking the drive again. */
    laser_status_t status;
    bool terminal;

    /* For the log: the reads libudfread asked for, those sent to the drive,
     * and the time spent in them, in milliseconds. */
    unsigned requests;
    unsigned commands;
    int64_t ms;
} laser_udf_input_t;

/* Mounts the UDF volume of the disc behind @p token, read through @p in,
 * which must stay where it is until laser_udf_close(). LASER_OK, with
 * @p udf set; LASER_ERR_REFUSED when there is none; the terminal status met,
 * or LASER_ERR_IO on no memory. Nothing to close on a failure; @p in's
 * counts can be read either way. */
laser_status_t laser_udf_open(laser_udf_input_t *in, int token, udfread **udf);

void laser_udf_close(laser_udf_input_t *in, udfread *udf);

/* Before a call into libudfread whose failure is to be told from an earlier
 * one's. A terminal status stays. */
void laser_udf_reset(laser_udf_input_t *in);

/* Whether @p status ends whatever is read: the disc or the drive gone, the
 * operation called off, no claim held. */
bool laser_status_is_terminal(int status);

/* ============================================================================
 * ISO 9660
 * ============================================================================ */

/* The first volume descriptor, from the start of its track. */
#define ISO_VD_FIRST        16

/* Offsets within a directory record (ECMA-119 section 9.1). */
#define ISO_DR_LENGTH        0
#define ISO_DR_XAR_LENGTH    1
#define ISO_DR_EXTENT_LE     2
#define ISO_DR_DATA_LEN_LE  10
#define ISO_DR_FILE_FLAGS   25
#define ISO_DR_NAME_LEN     32
#define ISO_DR_NAME         33

#define ISO_FLAG_DIRECTORY  0x02

static inline uint32_t iso_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ============================================================================
 * Text
 * ============================================================================ */

/* Appends the code point @p cp, at most 10FFFFh, to @p o as UTF-8 - one to
 * four bytes - and returns the byte after it. */
static inline char *utf8_put(char *o, uint32_t cp)
{
    if (cp < 0x80)
        *o++ = (char)cp;
    else if (cp < 0x800) {
        *o++ = (char)(0xC0 | (cp >> 6));
        *o++ = (char)(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
        *o++ = (char)(0xE0 | (cp >> 12));
        *o++ = (char)(0x80 | ((cp >> 6) & 0x3F));
        *o++ = (char)(0x80 | (cp & 0x3F));
    } else {
        *o++ = (char)(0xF0 | (cp >> 18));
        *o++ = (char)(0x80 | ((cp >> 12) & 0x3F));
        *o++ = (char)(0x80 | ((cp >> 6) & 0x3F));
        *o++ = (char)(0x80 | (cp & 0x3F));
    }
    return o;
}

#endif /* LASER_FS_INTERNAL_H */
