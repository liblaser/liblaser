/*****************************************************************************
 * ioctl.c: Linux's DVD ioctls, on a registry token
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
 * laser_ioctl(): the requests a program sends to /dev/sr0 to authenticate a
 * CSS drive, turned into the commands Linux's cdrom.c makes of them, and sent
 * through laser_scsi_cdb(). Retries, the CSS session and serialization are
 * its business; the structures are Linux's, and all there is here.
 *****************************************************************************/

#include <errno.h>
#include <limits.h>
#include <string.h>

#include <linux/cdrom.h>
#include <scsi/sg.h>

#include "laser.h"
#include "laser_internal.h"

/* REPORT KEY and SEND KEY: the key formats, byte 10, bits 5:0. */
#define KEY_AGID            0x00
#define KEY_CHALLENGE       0x01
#define KEY_KEY1            0x02
#define KEY_KEY2            0x03
#define KEY_TITLE_KEY       0x04
#define KEY_ASF             0x05
#define KEY_RPC_STATE       0x08
#define KEY_INVALIDATE      0x3f

/* What comes before the data in every answer: its length, and two reserved
 * bytes. */
#define ANSWER_HEADER_SIZE  4

/* As ioctl(): 0, or -1 with errno set. */
static int ioctl_error(int error)
{
    errno = error;
    return -1;
}

static int ioctl_result(laser_status_t status)
{
    switch (status) {
    case LASER_OK:
        return 0;
    case LASER_ERR_NO_SUCH_TOKEN:
        return ioctl_error(EBADF);
    case LASER_ERR_INVALID:
        return ioctl_error(EINVAL);
    case LASER_ERR_MEDIA_GONE:
        return ioctl_error(ENOMEDIUM);
    case LASER_ERR_NO_DEVICE:
        return ioctl_error(ENODEV);
    case LASER_ERR_CANCELLED:
        return ioctl_error(ECANCELED);
    case LASER_ERR_IO:
    case LASER_ERR_REFUSED:
    case LASER_ERR_SCRAMBLED:
    case LASER_ERR_NO_KEY:
    case LASER_ERR_REGION:
    case LASER_ERR_NOT_OPTICAL:
    case LASER_ERR_BUSY:
        break;
    }
    return ioctl_error(EIO);
}

static int unsupported(int token, const char *request, int type)
{
    LOGW("token=%d: %s of type %d not supported", token, request, type);
    return ioctl_error(EINVAL);
}

/* REPORT KEY, or SEND KEY for @p data_in 0. @p lba is the title key's, 0 for
 * the other formats. */
static int key_command(int token, int data_in, int format, int agid,
                       uint32_t lba, uint8_t *data, int data_len)
{
    const uint8_t cdb[12] = {
        [0]  = data_in ? GPCMD_REPORT_KEY : GPCMD_SEND_KEY,
        [2]  = (uint8_t)(lba >> 24),
        [3]  = (uint8_t)(lba >> 16),
        [4]  = (uint8_t)(lba >> 8),
        [5]  = (uint8_t)lba,
        [8]  = (uint8_t)(data_len >> 8),
        [9]  = (uint8_t)data_len,
        [10] = (uint8_t)(agid << 6 | format),
    };
    return ioctl_result(laser_scsi_cdb(token, cdb, sizeof(cdb), data,
                                       data_len, data_in, NULL));
}

static int report_key(int token, int format, int agid, uint32_t lba,
                      uint8_t *data, int data_len)
{
    return key_command(token, 1, format, agid, lba, data, data_len);
}

static int send_key(int token, int format, int agid, uint8_t *data,
                    int data_len)
{
    /* The length of what follows the length field. */
    data[1] = (uint8_t)(data_len - 2);
    return key_command(token, 0, format, agid, 0, data, data_len);
}

/* DVD_AUTH. As in Linux, a step the host sends sets the type of what follows
 * it once it succeeds, one the drive sends does not, and a failure leaves the
 * structure as it was. */
static int dvd_auth(int token, dvd_authinfo *ai)
{
    uint8_t buf[16] = { 0 };

    switch (ai->type) {
    case DVD_LU_SEND_AGID:
        if (report_key(token, KEY_AGID, ai->lsa.agid, 0, buf, 8) < 0)
            return -1;
        ai->lsa.agid = buf[7] >> 6;
        return 0;

    case DVD_HOST_SEND_CHALLENGE:
        memcpy(buf + ANSWER_HEADER_SIZE, ai->hsc.chal, sizeof(ai->hsc.chal));
        if (send_key(token, KEY_CHALLENGE, ai->hsc.agid, buf, 16) < 0)
            return -1;
        ai->type = DVD_LU_SEND_KEY1;
        return 0;

    case DVD_LU_SEND_KEY1:
        if (report_key(token, KEY_KEY1, ai->lsk.agid, 0, buf, 12) < 0)
            return -1;
        memcpy(ai->lsk.key, buf + ANSWER_HEADER_SIZE, sizeof(ai->lsk.key));
        return 0;

    case DVD_LU_SEND_CHALLENGE:
        if (report_key(token, KEY_CHALLENGE, ai->lsc.agid, 0, buf, 16) < 0)
            return -1;
        memcpy(ai->lsc.chal, buf + ANSWER_HEADER_SIZE, sizeof(ai->lsc.chal));
        return 0;

    case DVD_HOST_SEND_KEY2:
        memcpy(buf + ANSWER_HEADER_SIZE, ai->hsk.key, sizeof(ai->hsk.key));
        if (send_key(token, KEY_KEY2, ai->hsk.agid, buf, 12) < 0)
            return -1;
        ai->type = DVD_AUTH_ESTABLISHED;
        return 0;

    case DVD_LU_SEND_TITLE_KEY:
        if (report_key(token, KEY_TITLE_KEY, ai->lstk.agid,
                       (uint32_t)ai->lstk.lba, buf, 12) < 0)
            return -1;
        ai->lstk.cpm    = buf[4] >> 7 & 1;
        ai->lstk.cp_sec = buf[4] >> 6 & 1;
        ai->lstk.cgms   = buf[4] >> 4 & 3;
        memcpy(ai->lstk.title_key, buf + 5, sizeof(ai->lstk.title_key));
        return 0;

    case DVD_LU_SEND_ASF:
        if (report_key(token, KEY_ASF, ai->lsasf.agid, 0, buf, 8) < 0)
            return -1;
        ai->lsasf.asf = buf[7] & 1;
        return 0;

    case DVD_LU_SEND_RPC_STATE:
        if (report_key(token, KEY_RPC_STATE, 0, 0, buf, 8) < 0)
            return -1;
        ai->lrpcs.type        = buf[4] >> 6;
        ai->lrpcs.vra         = buf[4] >> 3 & 7;
        ai->lrpcs.ucca        = buf[4] & 7;
        ai->lrpcs.region_mask = buf[5];
        ai->lrpcs.rpc_scheme  = buf[6];
        return 0;

    case DVD_INVALIDATE_AGID:
    case KEY_INVALIDATE:    /* the key format rather than Linux's type */
        return report_key(token, KEY_INVALIDATE, ai->lsa.agid, 0, NULL, 0);

    case DVD_HOST_SEND_RPC_STATE:
        /* Sets the drive's region, which it lets be done five times in its
         * life: see LASER_ERR_REGION. */
        LOGW("token=%d: DVD_AUTH: refusing to set the drive's region", token);
        return ioctl_error(EPERM);

    default:
        return unsupported(token, "DVD_AUTH", ai->type);
    }
}

/* DVD_READ_STRUCT, for the two structures CSS needs. */
static int dvd_read_struct(int token, dvd_struct *s)
{
    uint8_t buf[ANSWER_HEADER_SIZE + sizeof(s->disckey.value)] = { 0 };
    uint8_t cdb[12] = { [0] = GPCMD_READ_DVD_STRUCTURE, [7] = s->type };
    int len;

    switch (s->type) {
    case DVD_STRUCT_COPYRIGHT:
        len = ANSWER_HEADER_SIZE + 4;
        cdb[6] = s->copyright.layer_num;
        break;
    case DVD_STRUCT_DISCKEY:
        len = sizeof(buf);
        cdb[10] = (uint8_t)(s->disckey.agid << 6);
        break;
    default:
        return unsupported(token, "DVD_READ_STRUCT", s->type);
    }
    cdb[8] = (uint8_t)(len >> 8);
    cdb[9] = (uint8_t)len;

    if (ioctl_result(laser_scsi_cdb(token, cdb, sizeof(cdb), buf, len, 1,
                                    NULL)) < 0)
        return -1;

    if (s->type == DVD_STRUCT_COPYRIGHT) {
        s->copyright.cpst = buf[4];
        s->copyright.rmi  = buf[5];
    } else {
        memcpy(s->disckey.value, buf + ANSWER_HEADER_SIZE,
               sizeof(s->disckey.value));
    }
    return 0;
}

/* SG_IO. A command the drive fails is an error of the call, where Linux
 * returns 0 with a status and the sense: laser_scsi_cdb() has read the sense
 * and acted on it. */
static int sg_io(int token, struct sg_io_hdr *hdr)
{
    int data_in;

    if (hdr->interface_id != 'S' || hdr->iovec_count != 0 ||
        hdr->dxfer_len > INT_MAX)
        return ioctl_error(EINVAL);

    switch (hdr->dxfer_direction) {
    case SG_DXFER_NONE:
        if (hdr->dxfer_len != 0)
            return ioctl_error(EINVAL);
        data_in = 0;
        break;
    case SG_DXFER_TO_DEV:
        data_in = 0;
        break;
    case SG_DXFER_FROM_DEV:
        data_in = 1;
        break;
    default:
        return ioctl_error(EINVAL);
    }

    int received = 0;
    if (ioctl_result(laser_scsi_cdb(token, hdr->cmdp, hdr->cmd_len,
                                    hdr->dxferp, (int)hdr->dxfer_len, data_in,
                                    &received)) < 0)
        return -1;

    hdr->status        = 0;
    hdr->masked_status = 0;
    hdr->msg_status    = 0;
    hdr->sb_len_wr     = 0;
    hdr->host_status   = 0;
    hdr->driver_status = 0;
    hdr->resid         = data_in ? (int)hdr->dxfer_len - received : 0;
    hdr->duration      = 0;
    hdr->info          = 0;
    return 0;
}

int laser_ioctl(int token, unsigned long request, void *arg)
{
    if (arg == NULL)
        return ioctl_error(EFAULT);

    switch (request) {
    case DVD_AUTH:
        return dvd_auth(token, arg);
    case DVD_READ_STRUCT:
        return dvd_read_struct(token, arg);
    case SG_IO:
        return sg_io(token, arg);
    default:
        LOGW("token=%d: ioctl 0x%lx not supported", token, request);
        return ioctl_error(ENOTTY);
    }
}
