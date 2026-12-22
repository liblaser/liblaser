/*****************************************************************************
 * udf_input.c: libudfread's reads, sent to the drive - see fs_internal.h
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
 *****************************************************************************/

#include <stdlib.h>
#include <string.h>

#include "fs_internal.h"
#include "scsi_internal.h"      /* laser_monotonic_ms_now() */

bool laser_status_is_terminal(int status)
{
    return status == LASER_ERR_MEDIA_GONE || status == LASER_ERR_NO_DEVICE ||
           status == LASER_ERR_CANCELLED || status == LASER_ERR_NO_SUCH_TOKEN;
}

/* The read itself, through the window when it applies. */
static int udf_read_blocks(laser_udf_input_t *in, uint32_t lba, void *buf,
                           uint32_t nblocks)
{
    if (in->window != NULL && !in->file_data &&
        nblocks < LASER_UDF_WINDOW_BLOCKS) {
        bool cached = in->window_blocks > 0 && lba >= in->window_lba &&
            (uint64_t)lba + nblocks <=
                (uint64_t)in->window_lba + (uint32_t)in->window_blocks;

        if (!cached) {
            /* Read as a read-ahead is: the blocks past the request are
             * nobody's yet. One attempt, nothing held against them, and a
             * window that fails or comes back short takes nothing from the
             * request, read below as it always was. */
            in->commands++;
            int got = laser_read_blocks_ahead(in->token, lba,
                                              LASER_UDF_WINDOW_BLOCKS,
                                              in->window);
            if (laser_status_is_terminal(got))
                return got;
            in->window_lba = lba;
            in->window_blocks = got > 0 ? got : 0;
            cached = (uint32_t)in->window_blocks >= nblocks;
        }

        if (cached) {
            memcpy(buf, in->window +
                        (size_t)(lba - in->window_lba) * LASER_FS_BLOCK_BYTES,
                   (size_t)nblocks * LASER_FS_BLOCK_BYTES);
            return (int)nblocks;
        }
    }

    in->commands++;
    return laser_read_blocks(in->token, lba, (int)nblocks, buf);
}

static int udf_read_cb(struct udfread_block_input *bi, uint32_t lba,
                       void *buf, uint32_t nblocks, int flags)
{
    (void) flags;
    laser_udf_input_t *in = (laser_udf_input_t *)bi;

    if (in->terminal)
        return -1;

    in->requests++;
    const int64_t started = laser_monotonic_ms_now();
    int ret = udf_read_blocks(in, lba, buf, nblocks);
    in->ms += laser_monotonic_ms_now() - started;

    if (ret == (int)nblocks)
        return ret;

    /* A short read is a failure: half a structure is no answer. */
    if (in->status == LASER_OK)
        in->status = ret < 0 ? (laser_status_t)ret : LASER_ERR_IO;
    if (laser_status_is_terminal(ret)) {
        in->status = (laser_status_t)ret;
        in->terminal = true;
    }
    return -1;
}

static uint32_t udf_size_cb(struct udfread_block_input *bi)
{
    /* Unknown; optional per blockinput.h. */
    (void) bi;
    return 0;
}

laser_status_t laser_udf_open(laser_udf_input_t *in, int token, udfread **udf)
{
    memset(in, 0, sizeof(*in));
    in->base.read = udf_read_cb;
    in->base.size = udf_size_cb;
    in->token = token;
    in->status = LASER_OK;

    *udf = udfread_init();
    if (*udf == NULL)
        return LASER_ERR_IO;

    /* Without it, every read goes to the drive as asked. */
    in->window = malloc((size_t)LASER_UDF_WINDOW_BLOCKS *
                        LASER_FS_BLOCK_BYTES);

    if (udfread_open_input(*udf, &in->base) != 0) {
        laser_udf_close(in, *udf);
        *udf = NULL;
        return in->terminal ? in->status : LASER_ERR_REFUSED;
    }
    return LASER_OK;
}

void laser_udf_close(laser_udf_input_t *in, udfread *udf)
{
    if (udf != NULL)
        udfread_close(udf);
    free(in->window);
    in->window = NULL;
}

void laser_udf_reset(laser_udf_input_t *in)
{
    if (!in->terminal)
        in->status = LASER_OK;
}
