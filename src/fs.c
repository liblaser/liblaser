/*****************************************************************************
 * fs.c: the files of a data disc - see laser_fs.h for the contract.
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
 * Two readers behind one interface: libudfread for UDF, and an ISO 9660
 * directory walk of our own for Joliet and plain ISO 9660 - the one disc.c
 * does for a Video CD goes two levels down and no further.
 *
 * Commands go through laser.h only, as in disc.c.
 *****************************************************************************/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "laser.h"
#include "laser_fs.h"
#include "laser_internal.h"   /* logging, laser_first_data_lba(),
                                laser_last_session_lba() */
#include "fs_internal.h"

/* What a call into libudfread that found nothing means: the status of the
 * read that failed, or LASER_ERR_REFUSED when none did - the path is not
 * there. */
static laser_status_t fs_udf_miss(const laser_udf_input_t *in)
{
    return in->status != LASER_OK ? in->status : LASER_ERR_REFUSED;
}

/* ============================================================================
 * The handle
 * ============================================================================ */

typedef enum {
    LASER_FS_UDF = 1,
    LASER_FS_JOLIET,
    LASER_FS_ISO9660,
} fs_type_t;

struct laser_fs
{
    int token;
    fs_type_t type;

    /* laser_media_generation() before the mount: the medium it is of. */
    unsigned generation;
    /* A read failed: what libudfread kept of the disc may be partial. Not
     * left mounted. */
    bool failed;

    /* LASER_FS_UDF. */
    udfread *udf;
    laser_udf_input_t udf_in;

    /* LASER_FS_JOLIET and LASER_FS_ISO9660: the root directory's extent. */
    uint32_t root_lba;
    uint32_t root_len;
};

/* ============================================================================
 * The entry list
 * ============================================================================ */

typedef struct {
    laser_fs_entry_t *v;
    int count;
    int capacity;
} fs_list_t;

static bool fs_list_add(fs_list_t *l, char *name, int is_dir, uint64_t size)
{
    if (l->count == l->capacity) {
        int cap = l->capacity ? l->capacity * 2 : 32;
        laser_fs_entry_t *v = realloc(l->v, (size_t)cap * sizeof(*v));
        if (v == NULL)
            return false;
        l->v = v;
        l->capacity = cap;
    }
    l->v[l->count].name = name;
    l->v[l->count].is_dir = is_dir;
    l->v[l->count].size = is_dir ? 0 : size;
    l->count++;
    return true;
}

void laser_fs_list_free(laser_fs_entry_t *entries, int count)
{
    if (entries == NULL)
        return;
    for (int i = 0; i < count; i++)
        free(entries[i].name);
    free(entries);
}

/* ============================================================================
 * UDF listing and extents
 * ============================================================================ */

static bool fs_name_is_dot(const char *name)
{
    return strcmp(name, ".") == 0 || strcmp(name, "..") == 0;
}

static laser_status_t udf_list(laser_fs_t *fs, const char *path, fs_list_t *l)
{
    laser_udf_input_t *in = &fs->udf_in;
    laser_udf_reset(in);

    UDFDIR *dir = udfread_opendir(fs->udf, path);
    if (dir == NULL)
        return fs_udf_miss(in);

    laser_status_t st = LASER_OK;
    struct udfread_dirent ent;

    while (udfread_readdir(dir, &ent) != NULL) {
        if (ent.d_name == NULL || ent.d_name[0] == '\0' ||
            fs_name_is_dot(ent.d_name))
            continue;

        const int is_dir = ent.d_type == UDF_DT_DIR;
        uint64_t size = 0;

        /* The size is in the file's entry, one block of its own: read
         * through the window, a folder's entries mostly sitting together. */
        if (!is_dir) {
            UDFFILE *f = udfread_file_openat(dir, ent.d_name);
            if (f != NULL) {
                int64_t s = udfread_file_size(f);
                size = s > 0 ? (uint64_t)s : 0;
                udfread_file_close(f);
            }
            if (in->terminal) {
                st = in->status;
                break;
            }
        }

        char *name = strdup(ent.d_name);
        if (name == NULL || !fs_list_add(l, name, is_dir, size)) {
            free(name);
            st = LASER_ERR_IO;
            break;
        }
    }

    udfread_closedir(dir);

    /* A read failing in the middle cuts the listing short without a word
     * from libudfread: the folder is not reported half read. */
    if (st == LASER_OK && in->status != LASER_OK)
        st = in->status;
    return st;
}

/* Blocks from @p block on, at most @p left, whose addresses follow
 * udfread_file_lba(@p block) without a gap: the length of the run starting
 * there. Doubling, then halving: a few lookups for a run of any length. A
 * run is taken to be contiguous when its two ends are, which is what an
 * allocation descriptor records. */
static uint32_t udf_run_length(UDFFILE *f, uint32_t block, uint32_t lba,
                               uint32_t left)
{
    uint32_t good = 1;          /* a run of this many is known */
    uint32_t bad = left + 1;    /* and one of this many is not */
    uint32_t step = 1;

    while (good < left) {
        uint32_t next = left - good > step ? good + step : left;
        if (udfread_file_lba(f, block + next - 1) != lba + next - 1) {
            bad = next;
            break;
        }
        good = next;
        step *= 2;
    }

    /* The run ends between the two: halve down to it. */
    while (bad - good > 1) {
        uint32_t mid = good + (bad - good) / 2;
        if (udfread_file_lba(f, block + mid - 1) == lba + mid - 1)
            good = mid;
        else
            bad = mid;
    }
    return good;
}

static laser_status_t udf_file(laser_fs_t *fs, const char *path,
                               uint64_t *size, laser_fs_extent_t **extents,
                               int *count)
{
    laser_udf_input_t *in = &fs->udf_in;
    laser_udf_reset(in);

    UDFFILE *f = udfread_file_open(fs->udf, path);
    if (f == NULL)
        return fs_udf_miss(in);

    int64_t s = udfread_file_size(f);
    if (s < 0) {
        udfread_file_close(f);
        return LASER_ERR_REFUSED;
    }

    *size = (uint64_t)s;
    const uint64_t blocks64 = ((uint64_t)s + LASER_FS_BLOCK_BYTES - 1) /
                              LASER_FS_BLOCK_BYTES;
    if (blocks64 > UINT32_MAX) {
        udfread_file_close(f);
        return LASER_ERR_REFUSED;
    }
    const uint32_t blocks = (uint32_t)blocks64;

    laser_fs_extent_t *v = NULL;
    int n = 0, cap = 0;
    laser_status_t st = LASER_OK;

    for (uint32_t b = 0; b < blocks; ) {
        uint32_t lba = udfread_file_lba(f, b);

        /* 0: a file kept in its entry, or a part never recorded. Neither
         * is read here as blocks. */
        if (lba == 0) {
            LOGI("token=%d: %s: block %u of %u has no address on the disc",
                 fs->token, path, b, blocks);
            st = LASER_ERR_REFUSED;
            break;
        }

        uint32_t run = udf_run_length(f, b, lba, blocks - b);

        if (n == cap) {
            int c = cap ? cap * 2 : 4;
            laser_fs_extent_t *nv = realloc(v, (size_t)c * sizeof(*nv));
            if (nv == NULL) {
                st = LASER_ERR_IO;
                break;
            }
            v = nv;
            cap = c;
        }
        v[n].lba = lba;
        v[n].blocks = run;
        n++;
        b += run;
    }

    udfread_file_close(f);

    if (st == LASER_OK && in->status != LASER_OK)
        st = in->status;
    if (st != LASER_OK) {
        free(v);
        return st;
    }

    *extents = v;
    *count = n;
    return LASER_OK;
}

static laser_status_t udf_mount(laser_fs_t *fs)
{
    fs->type = LASER_FS_UDF;
    return laser_udf_open(&fs->udf_in, fs->token, &fs->udf);
}

/* ============================================================================
 * ISO 9660 and Joliet
 * ============================================================================ */

/* Volume descriptors read before giving up on a terminator: a primary, a
 * Joliet one, a boot record and a few others is all a disc carries. */
#define ISO_VD_MAX         16
#define ISO_VD_PRIMARY     1
#define ISO_VD_SUPPLEMENTARY 2
#define ISO_VD_TERMINATOR  255

#define ISO_FLAG_HIDDEN      0x01
#define ISO_FLAG_ASSOCIATED  0x04
/* Not the file's last record: the next one carries on its data. */
#define ISO_FLAG_MULTI       0x80

/* Ceiling on the sectors of one directory read: 16 MiB of records, tens of
 * thousands of entries. A corrupt length must not become an endless run of
 * commands. */
#define ISO_MAX_DIR_SECTORS 8192

/* Directory sectors read at once. */
#define ISO_DIR_CHUNK 32

/* Read @p count blocks from @p lba, whole: the status of the failure
 * otherwise, a short read being one. */
static laser_status_t iso_read(int token, uint32_t lba, uint32_t count,
                               uint8_t *buf)
{
    while (count > 0) {
        int want = count > ISO_DIR_CHUNK ? ISO_DIR_CHUNK : (int)count;
        int got = laser_read_blocks(token, lba, want, buf);
        if (got < 0)
            return (laser_status_t)got;
        if (got == 0)
            return LASER_ERR_IO;
        lba += (uint32_t)got;
        count -= (uint32_t)got;
        buf += (size_t)got * LASER_FS_BLOCK_BYTES;
    }
    return LASER_OK;
}

/* A directory record's name as UTF-8, allocated; NULL on no memory.
 *
 * Joliet's is UCS-2 big-endian - in practice UTF-16, surrogate pairs and
 * all, which Windows writes. A lone surrogate, and a control character,
 * become U+FFFD: the name reaches a Java String, which must be handed valid
 * UTF-8.
 *
 * A plain ISO 9660 name records no encoding: ASCII is kept, any other byte
 * becomes "_". Its ";1" version goes, and so does the "." a file without an
 * extension is recorded with. So does Joliet's ";1", which Windows writes
 * too. */
static char *iso_name(const uint8_t *p, unsigned len, bool joliet)
{
    char *out = malloc((size_t)len * 3 + 1);   /* UTF-16 unit -> <= 3 bytes */
    if (out == NULL)
        return NULL;
    char *o = out;

    if (joliet) {
        for (unsigned i = 0; i + 1 < len; i += 2) {
            uint32_t u = ((uint32_t)p[i] << 8) | p[i + 1];

            if (u >= 0xD800 && u <= 0xDBFF && i + 3 < len) {
                uint32_t lo = ((uint32_t)p[i + 2] << 8) | p[i + 3];
                if (lo >= 0xDC00 && lo <= 0xDFFF) {
                    o = utf8_put(o, 0x10000 + ((u - 0xD800) << 10) +
                                       (lo - 0xDC00));
                    i += 2;
                    continue;
                }
            }
            if ((u >= 0xD800 && u <= 0xDFFF) || u < 0x20)
                u = 0xFFFD;
            o = utf8_put(o, u);
        }
    } else {
        for (unsigned i = 0; i < len; i++)
            *o++ = p[i] >= 0x20 && p[i] < 0x7F ? (char)p[i] : '_';
    }
    *o = '\0';

    /* ";<version>" at the end, then the bare "." it may leave. */
    char *semi = strrchr(out, ';');
    if (semi != NULL && semi[1] != '\0' &&
        strspn(semi + 1, "0123456789") == strlen(semi + 1))
        *semi = '\0';
    size_t n = strlen(out);
    if (n > 1 && out[n - 1] == '.')
        out[n - 1] = '\0';

    return out;
}

/* One entry of a directory as walked: a file's data may take several
 * records in a row (ISO_FLAG_MULTI), each one extent. */
typedef struct {
    char *name;
    bool is_dir;
    uint64_t size;
    laser_fs_extent_t *extents;
    int count;
    int capacity;
} iso_entry_t;

static void iso_entry_clear(iso_entry_t *e)
{
    free(e->name);
    free(e->extents);
    memset(e, 0, sizeof(*e));
}

static bool iso_entry_add_extent(iso_entry_t *e, uint32_t lba, uint32_t len)
{
    if (e->count == e->capacity) {
        int cap = e->capacity ? e->capacity * 2 : 2;
        laser_fs_extent_t *v = realloc(e->extents, (size_t)cap * sizeof(*v));
        if (v == NULL)
            return false;
        e->extents = v;
        e->capacity = cap;
    }
    e->extents[e->count].lba = lba;
    e->extents[e->count].blocks = (len + LASER_FS_BLOCK_BYTES - 1) /
                                  LASER_FS_BLOCK_BYTES;
    e->count++;
    e->size += len;
    return true;
}

/* Called for each complete entry of a directory: false to stop the walk,
 * the entry being the callback's from then on if it says so in *taken. */
typedef bool (*iso_visit_t)(void *opaque, iso_entry_t *e, bool *taken);

/* Walk the directory at (@p lba, @p len), calling @p visit for each entry
 * but ".", "..", and those flagged hidden or associated. */
static laser_status_t iso_walk(const laser_fs_t *fs, uint32_t lba,
                               uint32_t len, iso_visit_t visit, void *opaque)
{
    const bool joliet = fs->type == LASER_FS_JOLIET;

    uint32_t sectors = (len + LASER_FS_BLOCK_BYTES - 1) / LASER_FS_BLOCK_BYTES;
    if (sectors > ISO_MAX_DIR_SECTORS) {
        LOGW("token=%d: a directory of %u sectors at LBA %u, read as %u",
             fs->token, sectors, lba, ISO_MAX_DIR_SECTORS);
        sectors = ISO_MAX_DIR_SECTORS;
    }

    uint8_t *buf = malloc((size_t)ISO_DIR_CHUNK * LASER_FS_BLOCK_BYTES);
    if (buf == NULL)
        return LASER_ERR_IO;

    laser_status_t st = LASER_OK;
    iso_entry_t cur = { 0 };    /* an entry whose records are being read */
    bool stop = false;

    for (uint32_t s = 0; s < sectors && !stop; ) {
        uint32_t chunk = sectors - s > ISO_DIR_CHUNK ? ISO_DIR_CHUNK
                                                     : sectors - s;
        st = iso_read(fs->token, lba + s, chunk, buf);
        if (st != LASER_OK)
            break;

        for (uint32_t c = 0; c < chunk && !stop; c++) {
            const uint8_t *sector = buf + (size_t)c * LASER_FS_BLOCK_BYTES;
            unsigned off = 0;

            while (off < LASER_FS_BLOCK_BYTES) {
                unsigned rec_len = sector[off + ISO_DR_LENGTH];

                /* Records never straddle sectors: zero is the padding after
                 * a sector's last one. */
                if (rec_len == 0)
                    break;
                if (rec_len < ISO_DR_NAME ||
                    off + rec_len > LASER_FS_BLOCK_BYTES)
                    break;

                const uint8_t *r = sector + off;
                off += rec_len;

                unsigned name_len = r[ISO_DR_NAME_LEN];
                if (name_len == 0 || ISO_DR_NAME + name_len > rec_len)
                    continue;

                /* "." and "..": a single byte, 0 or 1. */
                if (name_len == 1 && r[ISO_DR_NAME] <= 1)
                    continue;

                const uint8_t flags = r[ISO_DR_FILE_FLAGS];
                if (flags & (ISO_FLAG_HIDDEN | ISO_FLAG_ASSOCIATED))
                    continue;

                /* The data starts after the extended attribute record, which
                 * the extent begins with when there is one. */
                const uint32_t ext = iso_le32(r + ISO_DR_EXTENT_LE) +
                                     r[ISO_DR_XAR_LENGTH];
                const uint32_t data_len = iso_le32(r + ISO_DR_DATA_LEN_LE);

                if (cur.name == NULL) {
                    cur.name = iso_name(r + ISO_DR_NAME, name_len, joliet);
                    cur.is_dir = (flags & ISO_FLAG_DIRECTORY) != 0;
                    if (cur.name == NULL || cur.name[0] == '\0') {
                        iso_entry_clear(&cur);
                        continue;
                    }
                }

                if (data_len > 0 && !iso_entry_add_extent(&cur, ext, data_len)) {
                    st = LASER_ERR_IO;
                    stop = true;
                    break;
                }

                if (flags & ISO_FLAG_MULTI)
                    continue;           /* more of this file follows */

                bool taken = false;
                if (!visit(opaque, &cur, &taken))
                    stop = true;
                if (taken)
                    memset(&cur, 0, sizeof(cur));
                else
                    iso_entry_clear(&cur);
                if (stop)
                    break;
            }
        }
        s += chunk;
    }

    iso_entry_clear(&cur);
    free(buf);
    return st;
}

/* --- Listing --------------------------------------------------------------- */

typedef struct {
    fs_list_t *list;
    bool failed;
} iso_list_ctx_t;

static bool iso_list_visit(void *opaque, iso_entry_t *e, bool *taken)
{
    iso_list_ctx_t *ctx = opaque;

    if (!fs_list_add(ctx->list, e->name, e->is_dir, e->size)) {
        ctx->failed = true;
        return false;
    }
    e->name = NULL;     /* the list's now; the extents are freed */
    *taken = false;
    return true;
}

/* --- Path lookup ----------------------------------------------------------- */

typedef struct {
    const char *name;
    size_t name_len;
    iso_entry_t found;
    bool hit;
} iso_find_ctx_t;

static bool iso_find_visit(void *opaque, iso_entry_t *e, bool *taken)
{
    iso_find_ctx_t *ctx = opaque;

    if (strlen(e->name) != ctx->name_len ||
        memcmp(e->name, ctx->name, ctx->name_len) != 0)
        return true;

    ctx->found = *e;
    ctx->hit = true;
    *taken = true;
    return false;
}

/* Walk @p path down from the root. On LASER_OK, @p out is the entry the
 * path names - the root itself for "/", as a directory - to be cleared by
 * the caller. LASER_ERR_REFUSED when a component is missing, or is a file
 * where a folder is needed. */
static laser_status_t iso_lookup(const laser_fs_t *fs, const char *path,
                                 iso_entry_t *out)
{
    memset(out, 0, sizeof(*out));

    uint32_t lba = fs->root_lba;
    uint32_t len = fs->root_len;
    bool is_dir = true;
    iso_entry_t cur = { 0 };

    const char *p = path;
    for (;;) {
        while (*p == '/')
            p++;
        if (*p == '\0')
            break;

        const char *end = strchr(p, '/');
        size_t n = end != NULL ? (size_t)(end - p) : strlen(p);

        if (!is_dir) {
            iso_entry_clear(&cur);
            return LASER_ERR_REFUSED;
        }

        iso_find_ctx_t ctx = { .name = p, .name_len = n };
        laser_status_t st = iso_walk(fs, lba, len, iso_find_visit, &ctx);
        iso_entry_clear(&cur);
        if (st != LASER_OK) {
            iso_entry_clear(&ctx.found);
            return st;
        }
        if (!ctx.hit)
            return LASER_ERR_REFUSED;

        cur = ctx.found;
        is_dir = cur.is_dir;
        if (is_dir) {
            /* A directory is one extent. */
            if (cur.count != 1) {
                iso_entry_clear(&cur);
                return LASER_ERR_REFUSED;
            }
            lba = cur.extents[0].lba;
            len = (uint32_t)cur.size;
        }
        p += n;
    }

    if (cur.name == NULL) {
        /* The root. */
        cur.is_dir = true;
        if (!iso_entry_add_extent(&cur, fs->root_lba, fs->root_len))
            return LASER_ERR_IO;
    }
    *out = cur;
    return LASER_OK;
}

static laser_status_t iso_list(laser_fs_t *fs, const char *path, fs_list_t *l)
{
    iso_entry_t dir;
    laser_status_t st = iso_lookup(fs, path, &dir);
    if (st != LASER_OK)
        return st;
    if (!dir.is_dir || dir.count != 1) {
        iso_entry_clear(&dir);
        return LASER_ERR_REFUSED;
    }

    iso_list_ctx_t ctx = { .list = l };
    st = iso_walk(fs, dir.extents[0].lba, (uint32_t)dir.size,
                  iso_list_visit, &ctx);
    iso_entry_clear(&dir);
    if (st == LASER_OK && ctx.failed)
        st = LASER_ERR_IO;
    return st;
}

static laser_status_t iso_file(laser_fs_t *fs, const char *path,
                               uint64_t *size, laser_fs_extent_t **extents,
                               int *count)
{
    iso_entry_t e;
    laser_status_t st = iso_lookup(fs, path, &e);
    if (st != LASER_OK)
        return st;
    if (e.is_dir) {
        iso_entry_clear(&e);
        return LASER_ERR_REFUSED;
    }

    *size = e.size;
    *extents = e.extents;   /* the caller's now */
    *count = e.count;
    e.extents = NULL;
    iso_entry_clear(&e);
    return LASER_OK;
}

/* Is this supplementary volume descriptor Joliet's? Its escape sequences,
 * at offset 88, name UCS-2 level 1, 2 or 3. */
static bool iso_vd_is_joliet(const uint8_t *vd)
{
    return vd[88] == '%' && vd[89] == '/' &&
           (vd[90] == '@' || vd[90] == 'C' || vd[90] == 'E');
}

/* The volume whose descriptors start at @p base + 16: LASER_ERR_REFUSED if
 * there is none, a terminal status if the disc went. */
static laser_status_t iso_mount_at(laser_fs_t *fs, uint32_t base)
{
    uint8_t vd[LASER_FS_BLOCK_BYTES];
    bool have_primary = false, have_joliet = false;
    uint32_t p_lba = 0, p_len = 0, j_lba = 0, j_len = 0;

    for (uint32_t i = 0; i < ISO_VD_MAX; i++) {
        laser_status_t st = iso_read(fs->token, base + ISO_VD_FIRST + i, 1, vd);
        if (st != LASER_OK) {
            if (laser_status_is_terminal(st))
                return st;
            break;      /* a disc ending after its descriptors */
        }

        if (memcmp(vd + 1, "CD001", 5) != 0)
            break;
        if (vd[0] == ISO_VD_TERMINATOR)
            break;

        /* The root directory record, at offset 156 of either kind. */
        const uint8_t *root = vd + 156;
        if (vd[0] == ISO_VD_PRIMARY && !have_primary) {
            p_lba = iso_le32(root + ISO_DR_EXTENT_LE) + root[ISO_DR_XAR_LENGTH];
            p_len = iso_le32(root + ISO_DR_DATA_LEN_LE);
            have_primary = p_len != 0;
        } else if (vd[0] == ISO_VD_SUPPLEMENTARY && !have_joliet &&
                   iso_vd_is_joliet(vd)) {
            j_lba = iso_le32(root + ISO_DR_EXTENT_LE) + root[ISO_DR_XAR_LENGTH];
            j_len = iso_le32(root + ISO_DR_DATA_LEN_LE);
            have_joliet = j_len != 0;
        }
    }

    if (have_joliet) {
        fs->type = LASER_FS_JOLIET;
        fs->root_lba = j_lba;
        fs->root_len = j_len;
    } else if (have_primary) {
        fs->type = LASER_FS_ISO9660;
        fs->root_lba = p_lba;
        fs->root_len = p_len;
    } else
        return LASER_ERR_REFUSED;

    return LASER_OK;
}

/* A multisession disc's volume as its last session records it - each
 * session's tree is the whole disc's, extents counted from its start, and
 * the earlier ones are what the disc was. Failing that, the first data
 * track's: a disc of one session, a drive that does not say, a last session
 * holding no ISO 9660. */
static laser_status_t iso_mount(laser_fs_t *fs)
{
    const uint32_t last = laser_last_session_lba(fs->token);
    if (last != 0) {
        laser_status_t st = iso_mount_at(fs, last);
        if (st != LASER_ERR_REFUSED)
            return st;
        LOGI("token=%d: no ISO 9660 volume in the last session, from LBA %u",
             fs->token, last);
    }

    const uint32_t first = laser_first_data_lba(fs->token);
    if (last != 0 && first == last)
        return LASER_ERR_REFUSED;
    return iso_mount_at(fs, first);
}

/* ============================================================================
 * Public entry points
 * ============================================================================ */

static const char *fs_type_name(fs_type_t type)
{
    switch (type) {
        case LASER_FS_UDF:     return "UDF";
        case LASER_FS_JOLIET:  return "Joliet";
        case LASER_FS_ISO9660: return "ISO 9660";
    }
    return "?";
}

void laser_fs_free(laser_fs_t *fs)
{
    if (fs == NULL)
        return;
    laser_udf_close(&fs->udf_in, fs->udf);
    free(fs);
}

/* The file system the last laser_fs_close() left mounted under @p token, if
 * the disc is still the one it was mounted on; NULL otherwise.
 *
 * The drive is asked first. It tells a change of disc once, to the next
 * command, and mounting sends some; a listing may not, its blocks still in
 * the window, and would be the previous disc's. Waited for as any command:
 * another consumer's read is most often in progress, a film's as its
 * subtitle files are opened.
 *
 * @p st receives the answer when it ends the matter - the disc or the drive
 * gone, the caller stopping: nothing to mount then. LASER_OK otherwise. */
static laser_fs_t *fs_take_idle(int token, laser_status_t *st)
{
    static const uint8_t test_unit_ready[6] = { 0x00 };

    *st = LASER_OK;
    laser_fs_t *fs = laser_fs_swap_idle(token, NULL);
    if (fs == NULL)
        return NULL;

    laser_status_t ready = LASER_ERR_IO;
    if (laser_media_generation(token) == fs->generation) {
        ready = laser_scsi_cdb(token, test_unit_ready, sizeof(test_unit_ready),
                               NULL, 0, 0, NULL);
        if (laser_status_is_terminal(ready))
            *st = ready;
    }
    if (ready == LASER_OK && laser_media_generation(token) == fs->generation)
        return fs;

    laser_fs_free(fs);
    return NULL;
}

laser_status_t laser_fs_open(int token, laser_fs_t **out)
{
    if (out == NULL) {
        LOGE("fs_open(token=%d): NULL out", token);
        return LASER_ERR_INVALID;
    }
    *out = NULL;

    laser_status_t st;
    laser_fs_t *fs = fs_take_idle(token, &st);
    if (st != LASER_OK)
        return st;
    if (fs != NULL) {
        LOGI("token=%d: %s file system still mounted", token,
             fs_type_name(fs->type));
        *out = fs;
        return LASER_OK;
    }

    fs = calloc(1, sizeof(*fs));
    if (fs == NULL)
        return LASER_ERR_IO;
    fs->token = token;
    fs->generation = laser_media_generation(token);

    st = udf_mount(fs);
    if (st == LASER_ERR_REFUSED)
        st = iso_mount(fs);

    if (st != LASER_OK) {
        LOGI("token=%d: no file system mounted (status %d)", token, (int)st);
        free(fs);
        return st;
    }

    LOGI("token=%d: %s file system mounted", token, fs_type_name(fs->type));
    *out = fs;
    return LASER_OK;
}

void laser_fs_close(laser_fs_t *fs)
{
    if (fs == NULL)
        return;

    /* Left mounted for the next one, in the place of the one there: closed
     * last, this one is the most recent look at the disc. */
    if (!fs->failed && laser_media_generation(fs->token) == fs->generation)
        fs = laser_fs_swap_idle(fs->token, fs);
    laser_fs_free(fs);
}

/* A read that failed: see laser_fs::failed. A path that names nothing is
 * an answer. */
static void fs_note(laser_fs_t *fs, laser_status_t st)
{
    if (st != LASER_OK && st != LASER_ERR_REFUSED)
        fs->failed = true;
}

laser_status_t laser_fs_list(laser_fs_t *fs, const char *path,
                             laser_fs_entry_t **entries, int *count)
{
    if (fs == NULL || path == NULL || entries == NULL || count == NULL) {
        LOGE("fs_list: NULL argument");
        return LASER_ERR_INVALID;
    }
    *entries = NULL;
    *count = 0;

    fs_list_t l = { 0 };
    laser_status_t st = fs->type == LASER_FS_UDF ? udf_list(fs, path, &l)
                                                 : iso_list(fs, path, &l);
    fs_note(fs, st);
    if (st != LASER_OK) {
        laser_fs_list_free(l.v, l.count);
        LOGI("token=%d: cannot list \"%s\" (status %d)", fs->token, path,
             (int)st);
        return st;
    }

    *entries = l.v;
    *count = l.count;
    return LASER_OK;
}

laser_status_t laser_fs_file(laser_fs_t *fs, const char *path,
                             uint64_t *size, laser_fs_extent_t **extents,
                             int *count)
{
    if (fs == NULL || path == NULL || size == NULL || extents == NULL ||
        count == NULL) {
        LOGE("fs_file: NULL argument");
        return LASER_ERR_INVALID;
    }
    *size = 0;
    *extents = NULL;
    *count = 0;

    laser_status_t st = fs->type == LASER_FS_UDF
                      ? udf_file(fs, path, size, extents, count)
                      : iso_file(fs, path, size, extents, count);
    fs_note(fs, st);
    if (st != LASER_OK)
        LOGI("token=%d: cannot locate \"%s\" (status %d)", fs->token, path,
             (int)st);
    else
        LOGI("token=%d: \"%s\": %llu bytes in %d run(s)", fs->token, path,
             (unsigned long long)*size, *count);
    return st;
}
