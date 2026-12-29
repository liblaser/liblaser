/*****************************************************************************
 * laser_fs.h: the files of a data disc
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
 * The file system of the disc in a registered laser device - what
 * laser_disc_identify_lang() calls LASER_DISC_DATA: its folders, one at a time,
 * and where each file lies on the disc.
 *
 * Nothing is read but what is asked for: mounting reads the volume
 * descriptors, listing a folder reads that folder - and its ancestors, to
 * find it - and locating a file reads its folder and, on UDF, its entry. A
 * file's data is never read here: the caller reads its extents itself, with
 * laser_read_blocks(), and keeps whatever read policy it has.
 *
 * File systems, in order of preference on a disc carrying several over the
 * same files:
 *
 *   1. UDF, through the vendored libudfread: what a DVD-R or a BD-R burned
 *      by most tools carries, with long names and files over 4 GB. Not the
 *      packet-written discs ("Live File System"), whose virtual allocation
 *      table libudfread does not read: those carry no ISO 9660 either, and
 *      do not mount;
 *   2. Joliet: ISO 9660 with names in UCS-2, which every Windows burner and
 *      most others write beside the plain names;
 *   3. plain ISO 9660, its names as recorded, without their ";1" version.
 *      Rock Ridge names are not read; a disc carrying them almost always
 *      carries Joliet too.
 *
 * The ISO 9660 volume is looked for in the last session of a multisession
 * disc, whose tree is the whole disc's, then at the first data track.
 *
 * PATHS are absolute, UTF-8, "/" separated: "/" for the root, then the names
 * laser_fs_list() gives, as given - "/Vidéos/Été 2024/plage.mp4". Matched
 * exactly, case included.
 *
 * THREADING: a laser_fs_t is used by one thread at a time. Several may be
 * open on one token, each reading through the token's serialized commands.
 *****************************************************************************/

#ifndef LASER_FS_H
#define LASER_FS_H

#include <stdint.h>

#include "laser.h"

#ifdef __cplusplus
extern "C" {
#endif

/** One mounted file system, opaque. */
typedef struct laser_fs laser_fs_t;

/**
 * Mount the file system of the disc in the device registered under @p token.
 *
 * The caller must hold a claim on @p token for as long as the laser_fs_t is
 * open. Reads go through laser_read_blocks(), with its waits and the calling
 * thread's abort check (laser_set_abort_cb()).
 *
 * The laser_fs_t knows the medium it was opened on: once
 * laser_media_generation() has changed, what it answers is about a disc no
 * longer there - close it.
 *
 * @param token the registry token (the fd, see laser.h)
 * @param fs    receives the file system on LASER_OK, NULL otherwise
 * @return LASER_OK; LASER_ERR_REFUSED when the disc carries no file system
 *         read here; LASER_ERR_INVALID for a NULL @p fs; or the status of the
 *         read that failed - LASER_ERR_MEDIA_GONE, LASER_ERR_NO_DEVICE,
 *         LASER_ERR_CANCELLED, LASER_ERR_NO_SUCH_TOKEN, LASER_ERR_IO.
 */
laser_status_t laser_fs_open(int token, laser_fs_t **fs);

/**
 * Done with @p fs. NULL is accepted, and ignored.
 *
 * The file system stays mounted, one per token, until the next
 * laser_fs_open() takes it, which then only asks the drive whether the disc
 * is still there. Not once the disc has changed, nor after a read that
 * failed. The last laser_release() unmounts it.
 *
 * The claim laser_fs_open() needs must still be held.
 */
void laser_fs_close(laser_fs_t *fs);

/** One entry of a folder. */
typedef struct {
    /** NUL-terminated UTF-8, never empty. */
    char    *name;
    /** Non-zero for a folder. */
    int      is_dir;
    /** The file's size in bytes; 0 for a folder. */
    uint64_t size;
} laser_fs_entry_t;

/**
 * The entries of one folder, in the order the disc records them - ISO 9660
 * and Joliet sort them, UDF does not. Neither "." nor "..", nor the entries
 * ISO 9660 flags hidden or associated.
 *
 * @param path    the folder, see PATHS above
 * @param entries receives an array of @p count entries on LASER_OK, NULL
 *                for an empty folder; free it with laser_fs_list_free()
 * @param count   receives the number of entries
 * @return LASER_OK; LASER_ERR_REFUSED for a path that names no folder;
 *         LASER_ERR_INVALID for a NULL argument; or the status of the read
 *         that failed.
 */
laser_status_t laser_fs_list(laser_fs_t *fs, const char *path,
                             laser_fs_entry_t **entries, int *count);

/** Frees what laser_fs_list() returned. NULL is accepted. */
void laser_fs_list_free(laser_fs_entry_t *entries, int count);

/** A run of consecutive 2048-byte blocks on the disc. */
typedef struct {
    uint32_t lba;
    uint32_t blocks;
} laser_fs_extent_t;

/**
 * Where a file lies on the disc: its size, and the runs of blocks holding
 * its data, in the file's order. The bytes of the file are the blocks of
 * the runs, one after the other, cut at @p size: the last block is read
 * whole and its end thrown away.
 *
 * Most files are one run; a file over 4 GB on ISO 9660, and a file UDF
 * recorded in pieces, are several.
 *
 * @param path    the file, see PATHS above
 * @param size    receives the size in bytes
 * @param extents receives an array of @p count runs on LASER_OK, NULL for an
 *                empty file; free it with free()
 * @param count   receives the number of runs
 * @return LASER_OK; LASER_ERR_REFUSED for a path that names no file, or a
 *         file whose data is not in blocks of its own - a UDF file of a few
 *         bytes, kept in its entry, or one with unrecorded parts;
 *         LASER_ERR_INVALID for a NULL argument; or the status of the read
 *         that failed.
 */
laser_status_t laser_fs_file(laser_fs_t *fs, const char *path,
                             uint64_t *size, laser_fs_extent_t **extents,
                             int *count);

#ifdef __cplusplus
}
#endif

#endif /* LASER_FS_H */
