/*****************************************************************************
 * disc.c: disc identification - see laser_disc.h for the contract.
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

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/types.h>
#include <time.h>

#include "laser.h"
#include "laser_disc.h"
#include "laser_internal.h"   /* logging, laser_token_settle() and
                                * laser_wait_state(); commands go through
                                * laser.h only, and the registry's entry is
                                * never touched here */

#include <udfread.h>
#include <blockinput.h>

/* ============================================================================
 * DVD and BD-Video detection, via libudfread
 * ============================================================================ */

/* Blocks read at once for a smaller request of the UDF walk, and kept for
 * the next ones: one command. libudfread reads the filesystem's structures
 * a block at a time - the anchor, the volume descriptors, each directory and
 * each file entry - and they sit together at the start of the volume, or in
 * a Blu-ray's metadata partition. */
#define UDF_WINDOW_BLOCKS 32
#define UDF_BLOCK_BYTES   2048

struct scsi_block_input
{
    struct udfread_block_input base; /* must be first member */
    int token;

    /* Latched once the medium or the drive has gone, so that the rest of the
     * walk fails at once instead of asking the drive again. A drive that left
     * the bus fails every command instantly, so without this the walk would
     * fire a burst of dead commands. */
    bool gone;

    /* The window: UDF_WINDOW_BLOCKS blocks, NULL if there is none; where it
     * starts and how many blocks of it are valid, 0 when empty. */
    uint8_t *window;
    uint32_t window_lba;
    int window_blocks;

    /* Set while a file's own data is read rather than the filesystem's
     * structures: no window then. What follows a DVD's IFO is its VOB, whose
     * sectors a drive refuses until authenticated, and a window reaching
     * them is a command spent on a refusal. */
    bool file_data;

    /* For the log: the reads libudfread asked for, those sent to the drive,
     * and the time spent in them, in milliseconds. */
    unsigned requests;
    unsigned commands;
    int64_t ms;
};

static int64_t udf_now_ms(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (int64_t)now.tv_sec * 1000 + now.tv_nsec / 1000000;
}

/* The read itself, through the window when it applies. */
static int udf_read_blocks(struct scsi_block_input *sbi, uint32_t lba,
                           void *buf, uint32_t nblocks)
{
    if (sbi->window != NULL && !sbi->file_data &&
        nblocks < UDF_WINDOW_BLOCKS) {
        bool cached = sbi->window_blocks > 0 && lba >= sbi->window_lba &&
            (uint64_t)lba + nblocks <=
                (uint64_t)sbi->window_lba + (uint32_t)sbi->window_blocks;

        if (!cached) {
            /* Read as a read-ahead is: the blocks past the request are
             * nobody's yet. One attempt, nothing held against them, and a
             * window that fails or comes back short takes nothing from the
             * request, read below as it always was. */
            sbi->commands++;
            int got = laser_read_blocks_ahead(sbi->token, lba,
                                              UDF_WINDOW_BLOCKS, sbi->window);
            if (got == LASER_ERR_MEDIA_GONE || got == LASER_ERR_NO_DEVICE ||
                got == LASER_ERR_CANCELLED)
                return got;
            sbi->window_lba = lba;
            sbi->window_blocks = got > 0 ? got : 0;
            cached = (uint32_t)sbi->window_blocks >= nblocks;
        }

        if (cached) {
            memcpy(buf, sbi->window +
                        (size_t)(lba - sbi->window_lba) * UDF_BLOCK_BYTES,
                   (size_t)nblocks * UDF_BLOCK_BYTES);
            return (int)nblocks;
        }
    }

    sbi->commands++;
    return laser_read_blocks(sbi->token, lba, (int)nblocks, buf);
}

static int udf_read_cb(struct udfread_block_input *bi, uint32_t lba,
                       void *buf, uint32_t nblocks, int flags)
{
    (void) flags;
    struct scsi_block_input *sbi = (struct scsi_block_input *)bi;

    if (sbi->gone)
        return -1;

    sbi->requests++;
    const int64_t started = udf_now_ms();
    int ret = udf_read_blocks(sbi, lba, buf, nblocks);
    sbi->ms += udf_now_ms() - started;

    /* The callback has room for two outcomes only. The terminal statuses are
     * acted on here; a short read is a failure, since half a metadata
     * structure is no answer. */
    if (ret == LASER_ERR_MEDIA_GONE || ret == LASER_ERR_NO_DEVICE)
        sbi->gone = true;

    if (ret != (int)nblocks)
        return -1;

    return ret;
}

/** Copy a NUL-terminated UTF-8 string into a laser_disc_t field of
 * @p dst_size bytes, truncating on a sequence boundary rather than on a byte,
 * so that the result is still UTF-8 - the consumer hands it to a Java String.
 * While the first byte cut off is a continuation byte (10xxxxxx), the cut
 * moves left. */
static void copy_utf8(char *dst, size_t dst_size, const char *src)
{
    size_t len = strlen(src);

    if (len > dst_size - 1) {
        len = dst_size - 1;

        while (len > 0 && ((unsigned char)src[len] & 0xC0) == 0x80)
            len--;
    }

    memcpy(dst, src, len);
    dst[len] = '\0';
}

static uint32_t udf_size_cb(struct udfread_block_input *bi)
{
    /* Unknown; optional per blockinput.h. */
    (void) bi;
    return 0;
}

#define UDF_ZONE_MAGIC_LEN 12

/** Is this DVD zone really there? The directory is not enough: many pressed
 * DVD-Videos carry an empty /AUDIO_TS. The zone's manager file must open
 * with its identifier, which is what libdvdread checks at open time.
 *
 * @param sbi   the volume's input, told that the read is of a file's data
 * @param path  the zone's manager file, absolute on the UDF volume
 * @param magic its identifier, exactly UDF_ZONE_MAGIC_LEN bytes */
static bool udf_zone_present(udfread *udf, struct scsi_block_input *sbi,
                             const char *path, const char *magic)
{
    UDFFILE *f = udfread_file_open(udf, path);
    if (f == NULL)
        return false;

    char buf[UDF_ZONE_MAGIC_LEN];
    sbi->file_data = true;
    ssize_t got = udfread_file_read(f, buf, sizeof(buf));
    sbi->file_data = false;
    udfread_file_close(f);

    return got == (ssize_t)sizeof(buf)
        && memcmp(buf, magic, sizeof(buf)) == 0;
}

#define UDF_VIDEO_ZONE_IFO   "/VIDEO_TS/VIDEO_TS.IFO"
#define UDF_VIDEO_ZONE_MAGIC "DVDVIDEO-VMG"
#define UDF_AUDIO_ZONE_IFO   "/AUDIO_TS/AUDIO_TS.IFO"
#define UDF_AUDIO_ZONE_MAGIC "DVDAUDIO-AMG"

/* ============================================================================
 * BD-Video title, from the disc library metadata
 * ============================================================================
 * /BDMV/META/DL holds one bdmt_<lang>.xml per language, <lang> being an
 * ISO 639-2 code, and the title is the text of <di:name> inside
 * <di:discinfo>. That directory is not encrypted - AACS covers the streams -
 * so no key is involved. A scanner rather than an XML library: one element is
 * wanted, from a file of a few KB.
 * ============================================================================ */

#define BDMT_DIR      "/BDMV/META/DL"
#define BDMT_NAME_LEN 12            /* "bdmt_" + 3-letter code + ".xml" */
#define BDMT_MAX_SIZE (64 * 1024)   /* bound on the bytes read from one file */
#define BDMT_MAX_FILES 32           /* bound on the languages tried */

/** Rank of a directory entry as a title source, lower is better: the index
 * of its code in @p langs, then "eng", then any other language. -1 for a
 * name that is not a bdmt file. */
static int bdmt_rank(const char *name, const char *const *langs)
{
    if (strlen(name) != BDMT_NAME_LEN || strncasecmp(name, "bdmt_", 5) != 0 ||
        strcasecmp(name + 8, ".xml") != 0)
        return -1;

    const char *code = name + 5;
    int i = 0;

    if (langs != NULL)
        for (; langs[i] != NULL; i++)
            if (strlen(langs[i]) == 3 && strncasecmp(code, langs[i], 3) == 0)
                return i;

    return strncasecmp(code, "eng", 3) == 0 ? i : i + 1;
}

typedef struct
{
    char name[BDMT_NAME_LEN + 1];
    int rank;
} bdmt_file_t;

/** The bdmt files into @p files, best-ranked first; their number, 0 if there
 * is none. */
static int bdmt_list(udfread *udf, const char *const *langs,
                     bdmt_file_t files[BDMT_MAX_FILES])
{
    UDFDIR *dir = udfread_opendir(udf, BDMT_DIR);
    if (dir == NULL)
        return 0;

    int count = 0;
    struct udfread_dirent ent;

    while (count < BDMT_MAX_FILES && udfread_readdir(dir, &ent) != NULL)
    {
        if (ent.d_type == UDF_DT_DIR)
            continue;

        int rank = bdmt_rank(ent.d_name, langs);
        if (rank < 0)
            continue;

        /* Inserted in rank order, after the files of the same rank. */
        int i = count++;
        while (i > 0 && files[i - 1].rank > rank)
        {
            files[i] = files[i - 1];
            i--;
        }
        memcpy(files[i].name, ent.d_name, BDMT_NAME_LEN + 1);
        files[i].rank = rank;
    }

    udfread_closedir(dir);
    return count;
}

/** Is @p name a placeholder rather than a title: what some discs put in the
 * metadata of a language they were not authored for ("Blu-ray")? */
static bool bdmt_title_is_placeholder(const char *name)
{
    static const char *const placeholders[] = {
        "blu-ray", "blu-ray disc", "bluray", "blu ray", "bd", "bd-rom",
        "bdmv", "disc", "title", "untitled",
    };

    for (size_t i = 0; i < sizeof(placeholders) / sizeof(placeholders[0]); i++)
        if (strcasecmp(name, placeholders[i]) == 0)
            return true;
    return false;
}

/** Is [p, p + len) the tag name @p local, whatever its namespace prefix? */
static bool xml_tag_is(const char *p, size_t len, const char *local)
{
    const char *colon = memchr(p, ':', len);
    if (colon != NULL)
    {
        len -= (size_t)(colon + 1 - p);
        p = colon + 1;
    }
    return len == strlen(local) && memcmp(p, local, len) == 0;
}

/** Is @p cp a valid, printable character? */
static bool cp_printable(unsigned long cp)
{
    return cp >= 0x20 && (cp < 0xD800 || cp > 0xDFFF) && cp <= 0x10FFFF;
}

/** Append the printable code point @p cp to @p o as UTF-8, and return the
 * byte after it. */
static char *utf8_put(char *o, unsigned long cp)
{
    if (cp < 0x80)
        *o++ = (char)cp;
    else if (cp < 0x800)
    {
        *o++ = (char)(0xC0 | (cp >> 6));
        *o++ = (char)(0x80 | (cp & 0x3F));
    }
    else if (cp < 0x10000)
    {
        *o++ = (char)(0xE0 | (cp >> 12));
        *o++ = (char)(0x80 | ((cp >> 6) & 0x3F));
        *o++ = (char)(0x80 | (cp & 0x3F));
    }
    else
    {
        *o++ = (char)(0xF0 | (cp >> 18));
        *o++ = (char)(0x80 | ((cp >> 12) & 0x3F));
        *o++ = (char)(0x80 | ((cp >> 6) & 0x3F));
        *o++ = (char)(0x80 | (cp & 0x3F));
    }
    return o;
}

/** Is @p s well-formed UTF-8? A file that is not would reach a Java String
 * through the consumer, which must not be handed one. */
static bool utf8_valid(const unsigned char *s)
{
    while (*s != '\0')
    {
        unsigned char c = *s++;
        int more;
        unsigned long cp;

        if (c < 0x80)
            continue;
        else if ((c & 0xE0) == 0xC0) { more = 1; cp = c & 0x1F; }
        else if ((c & 0xF0) == 0xE0) { more = 2; cp = c & 0x0F; }
        else if ((c & 0xF8) == 0xF0) { more = 3; cp = c & 0x07; }
        else
            return false;

        for (int i = 0; i < more; i++)
        {
            if ((*s & 0xC0) != 0x80)
                return false;
            cp = (cp << 6) | (*s++ & 0x3F);
        }

        static const unsigned long min[] = { 0, 0x80, 0x800, 0x10000 };
        if (cp < min[more] || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF))
            return false;
    }
    return true;
}

/** Decode the character data [p, p + len) into @p dst, which may be @p p
 * itself since decoding never lengthens it: the five predefined entities and
 * numeric references are resolved, and runs of whitespace become one space,
 * trimmed at both ends. A reference to no printable character counts as
 * whitespace; an unknown entity is kept as written. */
static void xml_decode_text(const char *p, size_t len, char *dst)
{
    static const struct { const char *name; char c; } entities[] = {
        { "amp", '&' }, { "lt", '<' }, { "gt", '>' },
        { "quot", '"' }, { "apos", '\'' },
    };
    const char *end = p + len;
    char *o = dst;
    bool space = false;

    while (p < end)
    {
        if (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
        {
            space = o != dst;
            p++;
            continue;
        }

        /* What to write: one byte as it is, or a decoded code point. */
        char c = *p;
        unsigned long cp = 0;
        bool is_cp = false;
        const char *next = p + 1;

        const char *semi = c == '&' ? memchr(p, ';', (size_t)(end - p)) : NULL;
        if (semi != NULL && p[1] == '#')
        {
            bool hex = p[2] == 'x' || p[2] == 'X';
            char *num_end;
            cp = strtoul(p + (hex ? 3 : 2), &num_end, hex ? 16 : 10);
            if (num_end == semi)
            {
                is_cp = true;
                next = semi + 1;
            }
        }
        else if (semi != NULL)
        {
            size_t n = (size_t)(semi - (p + 1));
            for (size_t i = 0; i < sizeof(entities) / sizeof(entities[0]); i++)
                if (strlen(entities[i].name) == n &&
                    memcmp(p + 1, entities[i].name, n) == 0)
                {
                    c = entities[i].c;
                    next = semi + 1;
                    break;
                }
        }

        p = next;
        if (is_cp && !cp_printable(cp))
        {
            space = o != dst;
            continue;
        }

        if (space)
        {
            *o++ = ' ';
            space = false;
        }
        if (is_cp)
            o = utf8_put(o, cp);
        else
            *o++ = c;
    }
    *o = '\0';
}

/** Find the text of the first <name> inside <discinfo>, namespace prefixes
 * ignored, in the NUL-terminated document @p xml. Decoded in place into
 * @p xml itself, which the caller owns; NULL when there is none. */
static char *bdmt_find_name(char *xml)
{
    char *p = xml;
    bool in_discinfo = false;

    while ((p = strchr(p, '<')) != NULL)
    {
        p++;

        if (strncmp(p, "!--", 3) == 0)
        {
            p = strstr(p + 3, "-->");
            if (p == NULL)
                return NULL;
            continue;
        }

        bool closing = *p == '/';
        if (closing)
            p++;

        const char *tag = p;
        while (*p != '\0' && *p != '>' && *p != '/' && *p != ' ' &&
               *p != '\t' && *p != '\r' && *p != '\n')
            p++;
        size_t tag_len = (size_t)(p - tag);

        char *gt = strchr(p, '>');
        if (gt == NULL)
            return NULL;
        bool empty = gt[-1] == '/';

        if (xml_tag_is(tag, tag_len, "discinfo"))
            in_discinfo = !closing && !empty;
        else if (in_discinfo && !closing && !empty &&
                 xml_tag_is(tag, tag_len, "name"))
        {
            char *text = gt + 1;
            char *text_end = strchr(text, '<');
            if (text_end == NULL)
                return NULL;
            xml_decode_text(text, (size_t)(text_end - text), text);
            return text;
        }

        p = gt + 1;
    }
    return NULL;
}

/** The title in the bdmt file at @p path into @p title (LASER_DISC_TITLE_MAX
 * bytes); false, @p title untouched, when it has none worth showing. */
static bool bdmt_read_file(udfread *udf, int token, const char *path,
                           char *title)
{
    UDFFILE *f = udfread_file_open(udf, path);
    if (f == NULL)
    {
        LOGI("token=%d: %s: cannot open", token, path);
        return false;
    }

    int64_t size = udfread_file_size(f);
    if (size <= 0 || size > BDMT_MAX_SIZE)
        size = BDMT_MAX_SIZE;

    char *xml = malloc((size_t)size + 1);
    ssize_t got = -1;
    if (xml != NULL)
        got = udfread_file_read(f, xml, (size_t)size);
    udfread_file_close(f);

    if (got <= 0)
    {
        LOGI("token=%d: %s: cannot read", token, path);
        free(xml);
        return false;
    }
    xml[got] = '\0';

    bool found = false;
    const char *name = bdmt_find_name(xml);
    if (name == NULL || name[0] == '\0' ||
        !utf8_valid((const unsigned char *)name))
        LOGI("token=%d: %s: no usable title", token, path);
    else if (bdmt_title_is_placeholder(name))
        LOGI("token=%d: %s: placeholder title \"%s\", skipped", token, path,
             name);
    else
    {
        copy_utf8(title, LASER_DISC_TITLE_MAX, name);
        LOGI("token=%d: %s: title \"%s\"", token, path, title);
        found = true;
    }

    free(xml);
    return found;
}

/** Read the BD-Video title into @p title (LASER_DISC_TITLE_MAX bytes): from
 * the best-ranked language whose file has a real title, left empty when none
 * has - the caller falls back to the volume label. */
static void bdmt_read_title(udfread *udf, int token, const char *const *langs,
                            char *title)
{
    bdmt_file_t files[BDMT_MAX_FILES];
    int count = bdmt_list(udf, langs, files);

    if (count == 0)
    {
        LOGI("token=%d: no disc library metadata in %s", token, BDMT_DIR);
        return;
    }

    for (int i = 0; i < count; i++)
    {
        char path[sizeof(BDMT_DIR) + BDMT_NAME_LEN + 1];
        snprintf(path, sizeof(path), BDMT_DIR "/%s", files[i].name);
        if (bdmt_read_file(udf, token, path, title))
            return;
    }
}

/** Mounts the medium's UDF filesystem once and answers every UDF question
 * from it: a DVD kind, BD-Video, or LASER_DISC_UNKNOWN for no UDF or none of
 * those layouts on it. Fills volume_id (LASER_DISC_VOLUME_ID_MAX bytes)
 * whenever the volume mounted, and title (LASER_DISC_TITLE_MAX bytes) for a
 * BD-Video. Mounting is the expensive part; each probe after it is a path
 * lookup, plus a 12-byte read where the lookup hits.
 *
 * *mounted says whether there was a UDF volume at all: one holding none of
 * those layouts makes a data disc.
 *
 * Order: the Video zone first, as the commonest. If present, the Audio zone
 * too, since a universal disc has both. If absent, BD-Video before the Audio
 * zone, so that a Blu-ray pays no lookup for a zone it cannot have. */
static laser_disc_kind_t detect_udf_disc(int token, const char *const *langs,
                                         char *volume_id, char *title,
                                         bool *mounted)
{
    laser_disc_kind_t kind = LASER_DISC_UNKNOWN;
    *mounted = false;

    struct scsi_block_input sbi = {
            .base = { .close = NULL, .read = udf_read_cb, .size = udf_size_cb },
            .token = token,
            .gone = false,
    };

    udfread *udf = udfread_init();
    if (udf == NULL)
    {
        LOGW("token=%d: udfread_init() failed", token);
        return LASER_DISC_UNKNOWN;
    }

    /* Without it, every read goes to the drive as asked. */
    sbi.window = malloc((size_t)UDF_WINDOW_BLOCKS * UDF_BLOCK_BYTES);

    int udf_ret = udfread_open_input(udf, &sbi.base);
    if (udf_ret != 0)
    {
        LOGI("token=%d: no UDF volume (udfread_open_input returned %d, "
             "medium %s)", token, udf_ret, sbi.gone ? "gone" : "present");
    }
    else
    {
        *mounted = true;

        bool has_video = udf_zone_present(udf, &sbi, UDF_VIDEO_ZONE_IFO,
                                          UDF_VIDEO_ZONE_MAGIC);
        LOGI("token=%d: UDF volume opened, %s: %s", token,
             UDF_VIDEO_ZONE_IFO, has_video ? "present" : "absent");

        if (has_video)
        {
            bool has_audio = udf_zone_present(udf, &sbi, UDF_AUDIO_ZONE_IFO,
                                              UDF_AUDIO_ZONE_MAGIC);
            LOGI("token=%d: %s: %s", token, UDF_AUDIO_ZONE_IFO,
                 has_audio ? "present" : "absent");
            kind = has_audio ? LASER_DISC_DVD_UNIVERSAL : LASER_DISC_DVD_VIDEO;
        }
        else
        {
            UDFFILE *f = udfread_file_open(udf, "/BDMV/index.bdmv");
            LOGI("token=%d: /BDMV/index.bdmv: %s", token,
                 f != NULL ? "present" : "absent");
            if (f != NULL)
            {
                kind = LASER_DISC_BD_VIDEO;
                udfread_file_close(f);
                bdmt_read_title(udf, token, langs, title);
            }
            else
            {
                bool has_audio = udf_zone_present(udf, &sbi, UDF_AUDIO_ZONE_IFO,
                                                  UDF_AUDIO_ZONE_MAGIC);
                LOGI("token=%d: %s: %s", token, UDF_AUDIO_ZONE_IFO,
                     has_audio ? "present" : "absent");
                if (has_audio)
                    kind = LASER_DISC_DVD_AUDIO;
            }
        }

        /* For a data disc too: its label is the name it is shown by. */
        const char *vol_id = udfread_get_volume_id(udf);
        if (vol_id != NULL)
            copy_utf8(volume_id, LASER_DISC_VOLUME_ID_MAX, vol_id);
        else
            volume_id[0] = '\0';
    }

    udfread_close(udf);
    free(sbi.window);

    /* What the window is worth, on this disc and this drive. */
    LOGI("token=%d: UDF walk: %u reads asked, %u sent to the drive, %lld ms",
         token, sbi.requests, sbi.commands, (long long)sbi.ms);
    return kind;
}

/* ============================================================================
 * Video CD and Super Video CD detection, via a minimal ISO9660 walk
 * ============================================================================
 * A Video CD carries ISO9660 and no UDF, and VLC's vcd module reads it
 * through ISO9660. Only two directory levels are needed - the root, then /VCD
 * or /SVCD - so this walks exactly that: no Joliet, no Rock Ridge, no path
 * table, no recursion.
 *
 * The volume descriptors start at sector 16 of the track carrying the
 * filesystem; the extents they lead to are absolute LBAs on the disc. That
 * is how multi-session mastering tools write them and how Linux's isofs
 * reads them, so the track's start offsets the PVD alone.
 * ============================================================================ */

#define ISO_SECTOR_SIZE 2048
#define ISO_PVD_LBA     16

/* Ceiling on the sectors of one directory walked, an order of magnitude above
 * what a VCD needs: a corrupt length field must not turn the probe into an
 * unbounded run of commands. */
#define ISO_MAX_DIR_SECTORS 4

/* Offsets within a directory record (ECMA-119 section 9.1). */
#define ISO_DR_LENGTH        0
#define ISO_DR_EXTENT_LE     2
#define ISO_DR_DATA_LEN_LE  10
#define ISO_DR_FILE_FLAGS   25
#define ISO_DR_NAME_LEN     32
#define ISO_DR_NAME         33

#define ISO_FLAG_DIRECTORY  0x02

/** The token to read through, and the start LBA of the track carrying the
 * filesystem, where its PVD is found - from the TOC read_cd_toc() already
 * fetched, at no extra command. Extents are absolute and not offset by it. */
typedef struct {
    int      token;
    uint32_t base;
} iso_ctx_t;

static uint32_t iso_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

/** One 2048-byte sector, or false. Every failure is the same here: the probe
 * stops and reports nothing. */
static bool iso_read_sector(const iso_ctx_t *ctx, uint32_t lba, uint8_t *buf)
{
    return laser_read_blocks(ctx->token, lba, 1, buf) == 1;
}

/** Compare a directory record's name against a plain ASCII one, ignoring
 * case and the ";1" version suffix of file identifiers - many discs ignore
 * the uppercase rule. */
static bool iso_name_matches(const uint8_t *name, unsigned name_len,
                             const char *want)
{
    const uint8_t *semi = memchr(name, ';', name_len);
    if (semi != NULL)
        name_len = (unsigned)(semi - name);

    return name_len == strlen(want) &&
           strncasecmp((const char *)name, want, name_len) == 0;
}

/** Find one named child of the directory at (dir_lba, dir_len), filling
 * *out_lba and *out_len with its extent.
 *
 * @param want_dir  whether the wanted entry is a directory, checked so that
 *                  a FILE named VCD is never walked as directory records.
 */
static bool iso_find_child(const iso_ctx_t *ctx, uint32_t dir_lba, uint32_t dir_len,
                           const char *want, bool want_dir,
                           uint32_t *out_lba, uint32_t *out_len)
{
    uint32_t sectors = (dir_len + ISO_SECTOR_SIZE - 1) / ISO_SECTOR_SIZE;
    if (sectors > ISO_MAX_DIR_SECTORS)
        sectors = ISO_MAX_DIR_SECTORS;

    for (uint32_t s = 0; s < sectors; s++)
    {
        uint8_t sector[ISO_SECTOR_SIZE];
        if (!iso_read_sector(ctx, dir_lba + s, sector))
            return false;

        unsigned off = 0;
        while (off < ISO_SECTOR_SIZE)
        {
            unsigned rec_len = sector[off + ISO_DR_LENGTH];

            /* Records never straddle sectors: zero is the padding after the
             * last one, ending this sector but not the directory. */
            if (rec_len == 0)
                break;

            /* Malformed: too short for the fixed part, or running past the
             * sector. */
            if (rec_len < ISO_DR_NAME || off + rec_len > ISO_SECTOR_SIZE)
                break;

            unsigned name_len = sector[off + ISO_DR_NAME_LEN];
            if (name_len == 0 || ISO_DR_NAME + name_len > rec_len)
            {
                off += rec_len;
                continue;
            }

            bool is_dir =
                (sector[off + ISO_DR_FILE_FLAGS] & ISO_FLAG_DIRECTORY) != 0;

            if (is_dir == want_dir &&
                iso_name_matches(sector + off + ISO_DR_NAME, name_len, want))
            {
                *out_lba = iso_le32(sector + off + ISO_DR_EXTENT_LE);
                *out_len = iso_le32(sector + off + ISO_DR_DATA_LEN_LE);
                return true;
            }

            off += rec_len;
        }
    }

    return false;
}

/** Does the info file at this extent open with the expected signature? As
 * for a DVD zone, the directory alone is not the answer; these eight bytes
 * are what VLC's vcd module checks. */
static bool iso_info_magic_is(const iso_ctx_t *ctx, uint32_t lba, const char *magic)
{
    uint8_t sector[ISO_SECTOR_SIZE];
    if (!iso_read_sector(ctx, lba, sector))
        return false;

    return memcmp(sector, magic, 8) == 0;
}

/** Is this Volume Identifier printable ASCII? ECMA-119 allows only
 * d-characters, but many discs carry bytes in an unrecorded encoding, which
 * would reach the consumer as invalid UTF-8. Such a label is refused whole
 * rather than guessed at; control bytes too, an embedded NUL included. */
static bool iso_volume_id_is_printable_ascii(const uint8_t *p, unsigned len)
{
    for (unsigned i = 0; i < len; i++)
    {
        if (p[i] < 0x20 || p[i] > 0x7E)
            return false;
    }

    return true;
}

/** Walks the ISO9660 filesystem once for both Video CD kinds: LASER_DISC_VCD,
 * LASER_DISC_SVCD, or LASER_DISC_UNKNOWN. Fills volume_id
 * (LASER_DISC_VOLUME_ID_MAX bytes) when something was recognised - and for
 * a volume that is no Video CD, only if volume_id is still empty: a UDF
 * label found before is the better name of a data disc. VCD is tried first
 * only because it is the commoner; a disc cannot be both.
 *
 * *present says whether there was an ISO9660 volume at all: one that is no
 * Video CD makes a data disc. */
static laser_disc_kind_t detect_iso_video(int token, uint32_t track_lba,
                                          char *volume_id, bool *present)
{
    const iso_ctx_t iso = { .token = token, .base = track_lba };
    const iso_ctx_t *ctx = &iso;

    *present = false;

    uint8_t pvd[ISO_SECTOR_SIZE];
    if (!iso_read_sector(ctx, ctx->base + ISO_PVD_LBA, pvd))
        return LASER_DISC_UNKNOWN;

    /* Type 1, the Primary Volume Descriptor, and the "CD001" identifier:
     * either alone matches too much. */
    if (pvd[0] != 0x01 || memcmp(pvd + 1, "CD001", 5) != 0)
        return LASER_DISC_UNKNOWN;

    /* The root directory record, at offset 156 of the PVD. */
    const uint8_t *root = pvd + 156;
    uint32_t root_lba = iso_le32(root + ISO_DR_EXTENT_LE);
    uint32_t root_len = iso_le32(root + ISO_DR_DATA_LEN_LE);

    if (root_len == 0)
        return LASER_DISC_UNKNOWN;

    *present = true;

    static const struct {
        const char *dir;
        const char *info;
        const char *magic;
        laser_disc_kind_t kind;
    } probes[] = {
        { "VCD",  "INFO.VCD", "VIDEO_CD", LASER_DISC_VCD  },
        { "SVCD", "INFO.SVD", "SUPERVCD", LASER_DISC_SVCD },
    };

    laser_disc_kind_t kind = LASER_DISC_UNKNOWN;

    for (size_t i = 0; i < sizeof(probes) / sizeof(probes[0]); i++)
    {
        uint32_t dir_lba, dir_len, info_lba, info_len;

        if (!iso_find_child(ctx, root_lba, root_len, probes[i].dir, true,
                            &dir_lba, &dir_len))
            continue;

        if (!iso_find_child(ctx, dir_lba, dir_len, probes[i].info, false,
                            &info_lba, &info_len))
            continue;

        if (info_len < 8)
            continue;

        if (iso_info_magic_is(ctx, info_lba, probes[i].magic))
        {
            kind = probes[i].kind;
            break;
        }
    }

    /* A data disc's label does not replace one found before. */
    if (kind == LASER_DISC_UNKNOWN && volume_id[0] != '\0')
        return LASER_DISC_UNKNOWN;

    /* Volume Identifier: 32 bytes at offset 40, padded with spaces rather
     * than terminated. 32 bytes fit LASER_DISC_VOLUME_ID_MAX with its
     * terminator. */
    unsigned len = 32;
    while (len > 0 && (pvd[40 + len - 1] == ' ' || pvd[40 + len - 1] == '\0'))
        len--;

    if (!iso_volume_id_is_printable_ascii(pvd + 40, len))
    {
        /* The disc is still identified; only the label is lost. */
        volume_id[0] = '\0';
        return kind;
    }

    memcpy(volume_id, pvd + 40, len);
    volume_id[len] = '\0';

    return kind;
}

/* ============================================================================
 * What the medium is: GET CONFIGURATION, then READ TOC on a CD
 * ============================================================================ */

/** The medium's family, from the drive's current profile. */
typedef enum {
    /** The drive did not answer, reported no current profile, or reported
     * one this file does not classify. */
    MEDIUM_UNKNOWN = 0,
    MEDIUM_CD,
    MEDIUM_DVD,
    MEDIUM_BD,
} medium_t;

/* The medium's family, as the drive's current profile gives it: see
 * laser_medium_family(), which asks. */
static medium_t read_medium(int token)
{
    switch (laser_medium_family(token))
    {
        case LASER_FAMILY_CD:      return MEDIUM_CD;
        case LASER_FAMILY_DVD:     return MEDIUM_DVD;
        case LASER_FAMILY_BD:      return MEDIUM_BD;
        case LASER_FAMILY_UNKNOWN: break;
    }
    return MEDIUM_UNKNOWN;
}

/** What READ TOC says about the first track. */
typedef enum {
    /** READ TOC failed, or returned no usable track entry. */
    CD_TOC_NONE = 0,
    /** The first track is a data track. */
    CD_TOC_DATA,
    /** The first track is an audio track. */
    CD_TOC_AUDIO,
} cd_toc_t;

/* Read the medium's table of contents. Meaningful on a CD only: see
 * read_medium() for what a drive answers on anything else.
 *
 * @param first_data_lba receives the start LBA of the first DATA track, or 0
 *        if there is none - where the ISO9660 walk looks for the PVD.
 */
static cd_toc_t read_cd_toc(int token, uint32_t *first_data_lba)
{
    *first_data_lba = 0;

    uint8_t cdb[10] = { 0 };
    cdb[0] = 0x43; /* READ TOC/PMA/ATIP */
    cdb[1] = 0x00; /* MSF = 0 (LBA addressing) */
    cdb[2] = 0x00; /* format 0: normal TOC */
    cdb[6] = 0x00; /* starting track number */
    cdb[7] = 0x00;
    cdb[8] = 0x80; /* allocation length: 128 bytes - header + a few tracks */

    /* Zeroed, so that bytes a padding bridge counts but never filled read as
     * 0 (see the residue discussion in bot.c). */
    uint8_t toc[128] = { 0 };
    int actual_len = 0;
    laser_status_t st = laser_scsi_cdb(token, cdb, sizeof(cdb),
                                       toc, sizeof(toc), 1, &actual_len);
    if (st != LASER_OK || actual_len < 4 + 8)
    {
        LOGI("token=%d: READ TOC unanswered (status %d, %d bytes)",
             token, (int)st, actual_len);
        return CD_TOC_NONE;
    }

    /* The TOC's own 16-bit length field, which counts the bytes after it, is
     * checked as well as the transfer length: a padded transfer and a bridge
     * with a broken residue look alike to the transport. One full descriptor
     * needs 2 + 2 + 8 bytes. */
    unsigned toc_data_len = ((unsigned)toc[0] << 8) | toc[1];
    if (toc_data_len + 2u < 4u + 8u)
        return CD_TOC_NONE;

    /* Whole descriptors, bounded by the announced length, the transfer and
     * the buffer alike. */
    unsigned avail = toc_data_len + 2u;
    if (avail > (unsigned)actual_len)
        avail = (unsigned)actual_len;
    if (avail > sizeof(toc))
        avail = sizeof(toc);
    unsigned descriptors = (avail - 4u) / 8u;

    /* Descriptor layout: [reserved][ADR/CONTROL][track#][reserved]
     * [start address, 4 bytes, big-endian LBA since MSF=0]. CONTROL is the
     * low nibble of byte 1; bit 0x04 set means a data track, clear audio. */
    for (unsigned i = 0; i < descriptors; i++) {
        const uint8_t *d = toc + 4 + i * 8;

        if ((d[1] & 0x04) == 0)
            continue;                       /* audio track */
        if (d[2] == 0xAA)
            continue;                       /* lead-out, not a real track */

        *first_data_lba = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) |
                          ((uint32_t)d[6] << 8)  |  (uint32_t)d[7];
        break;
    }

    /* Only the first track decides audio versus data. An Enhanced CD - audio
     * first, data session last - is an audio CD, which is the useful answer.
     * A mixed-mode disc - data first, audio after - is a data disc: rare,
     * and with no obvious right answer. */
    uint8_t control = toc[5] & 0x0F;
    return (control & 0x04) == 0 ? CD_TOC_AUDIO : CD_TOC_DATA;
}


/* ============================================================================
 * Public entry point
 * ============================================================================ */

/* For the final log line: a name rather than a number to look up. */
static const char *laser_disc_kind_name(laser_disc_kind_t kind)
{
    switch (kind)
    {
        case LASER_DISC_CD_AUDIO:      return "audio CD";
        case LASER_DISC_DVD_VIDEO:     return "DVD-Video";
        case LASER_DISC_DVD_AUDIO:     return "DVD-Audio";
        case LASER_DISC_DVD_UNIVERSAL: return "universal DVD";
        case LASER_DISC_BD_VIDEO:      return "BD-Video";
        case LASER_DISC_VCD:           return "Video CD";
        case LASER_DISC_SVCD:          return "Super Video CD";
        case LASER_DISC_DATA:          return "data disc";
        case LASER_DISC_UNKNOWN:       break;
    }
    return "unknown";
}

static const char *laser_disc_state_name(laser_disc_state_t state)
{
    switch (state)
    {
        case LASER_DISC_STATE_PRESENT:   return "medium present";
        case LASER_DISC_STATE_NO_MEDIUM: return "no medium";
        case LASER_DISC_STATE_TRAY_OPEN: return "tray open";
        case LASER_DISC_STATE_NOT_READY: break;
    }
    return "no answer";
}

void laser_disc_identify_lang(int token, const char *const *langs,
                              laser_disc_t *out)
{
    /* Zeroed first, so that every path that recognises nothing leaves
     * LASER_DISC_UNKNOWN and an empty label. */
    memset(out, 0, sizeof(*out));

    /* The disc may have been swapped since the device was registered. A
     * drive whose readiness wait already ran out is only checked once more,
     * not waited for again: ready now, it is probed. */
    laser_token_settle(token);

    /* A drive still not ready would answer every probe below the same way,
     * each after a full retry budget. Why it is not ready - no medium, the
     * tray open, or no answer - is what its wait last found. */
    const int wait_state = laser_wait_state(token);
    if (wait_state != LASER_WAIT_READY) {
        switch (wait_state) {
            case LASER_WAIT_NO_MEDIUM:
                out->state = LASER_DISC_STATE_NO_MEDIUM;
                break;
            case LASER_WAIT_TRAY_OPEN:
                out->state = LASER_DISC_STATE_TRAY_OPEN;
                break;
            default:
                out->state = LASER_DISC_STATE_NOT_READY;
                break;
        }
        LOGI("token=%d: drive did not become ready (%s), not probing the disc",
             token, laser_disc_state_name(out->state));
        return;
    }

    const medium_t medium = read_medium(token);

    /* READ TOC only where its answer means something: on a CD, or on a
     * medium the drive would not name. */
    uint32_t track_lba = 0;
    cd_toc_t toc = CD_TOC_NONE;

    if (medium == MEDIUM_CD || medium == MEDIUM_UNKNOWN)
    {
        toc = read_cd_toc(token, &track_lba);
        LOGI("token=%d: READ TOC says %s (first data track at LBA %u)", token,
             toc == CD_TOC_AUDIO ? "audio first track"
             : toc == CD_TOC_DATA ? "data first track" : "nothing usable",
             track_lba);

        if (toc == CD_TOC_AUDIO)
        {
            out->kind = LASER_DISC_CD_AUDIO;
            /* volume_id stays empty: a Red Book disc has no filesystem. */
            goto done;
        }
    }

    /* On a known CD, the ISO9660 walk first: a Video CD is the likeliest
     * video disc there, and the walk is cheaper than a UDF mount. UDF still
     * follows, for a DVD-Video burned on a CD. On an unknown medium the
     * order is reversed, DVDs being likelier. A detector that recognises
     * its layout writes out->volume_id; one that finds only a file system
     * writes it too - UDF's label over ISO9660's, never the reverse - for a
     * data disc, should nothing else be recognised. */
    bool has_iso = false, has_udf = false;

    if (medium == MEDIUM_CD && toc == CD_TOC_DATA)
    {
        out->kind = detect_iso_video(token, track_lba, out->volume_id,
                                     &has_iso);
        if (out->kind != LASER_DISC_UNKNOWN)
            goto done;
    }

    out->kind = detect_udf_disc(token, langs, out->volume_id, out->title,
                                &has_udf);
    if (out->kind != LASER_DISC_UNKNOWN)
        goto done;

    /* ISO9660 after UDF: for a Video CD on a medium the drive would not
     * name, and for a data DVD or BD carrying no UDF - a few old burners
     * wrote ISO9660 alone - at the start of the disc. */
    if ((medium == MEDIUM_UNKNOWN && toc == CD_TOC_DATA) ||
        (!has_udf && (medium == MEDIUM_DVD || medium == MEDIUM_BD)))
    {
        out->kind = detect_iso_video(token, track_lba, out->volume_id,
                                     &has_iso);
        if (out->kind != LASER_DISC_UNKNOWN)
            goto done;
    }

    /* Last: a file system holding none of the layouts above. Its files are
     * read through laser_fs.h. */
    if (has_udf || has_iso)
        out->kind = LASER_DISC_DATA;
    else
        out->volume_id[0] = '\0';

done:
    LOGI("token=%d: identified as %s, volume id \"%s\", title \"%s\"", token,
         laser_disc_kind_name(out->kind), out->volume_id, out->title);
}

/* READ TOC format 1, session information: a header - its length, the
 * first and the last session's numbers - and one descriptor, laid out as a
 * TOC's, for the first track of the last complete session. */
uint32_t laser_last_session_lba(int token)
{
    uint8_t cdb[10] = { 0 };
    cdb[0] = 0x43; /* READ TOC/PMA/ATIP */
    cdb[2] = 0x01; /* format 1: session information */
    cdb[8] = 12;   /* allocation length: the header and the descriptor */

    uint8_t info[12] = { 0 };
    int actual_len = 0;
    laser_status_t st = laser_scsi_cdb(token, cdb, sizeof(cdb), info,
                                       sizeof(info), 1, &actual_len);
    if (st != LASER_OK || actual_len < (int)sizeof(info) ||
        (((unsigned)info[0] << 8) | info[1]) + 2u < sizeof(info))
        return 0;

    /* One session: nothing later than what laser_first_data_lba() finds,
     * which knows better - an audio CD's first track is no filesystem's. */
    if (info[3] <= 1)
        return 0;
    /* A last session of audio holds no filesystem. */
    if ((info[5] & 0x04) == 0)
        return 0;

    uint32_t lba = ((uint32_t)info[8] << 24) | ((uint32_t)info[9] << 16) |
                   ((uint32_t)info[10] << 8) | (uint32_t)info[11];
    LOGI("token=%d: %u sessions, the last from LBA %u", token, info[3], lba);
    return lba;
}

uint32_t laser_first_data_lba(int token)
{
    uint32_t lba = 0;
    const medium_t medium = read_medium(token);

    if (medium == MEDIUM_CD || medium == MEDIUM_UNKNOWN)
        read_cd_toc(token, &lba);
    return lba;
}

void laser_disc_identify(int token, laser_disc_t *out)
{
    laser_disc_identify_lang(token, NULL, out);
}
