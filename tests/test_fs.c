/* fs.c, with udf_input.c, against discs that are image files: laser_read_blocks() and
 * laser_read_blocks_ahead() read the image, and laser_first_data_lba() and
 * laser_last_session_lba() - disc.c's, which test_identify covers - say
 * where a CD's first data track and a multisession disc's last session
 * start. libudfread is the real one, linked in: what is tested is that a
 * listing and a file's extents come out of a UDF volume, plain or with a
 * metadata partition, and out of the ISO 9660 and Joliet trees of a data
 * CD, as their writers record them.
 *
 * The images are in tests/images, with the script that made them, which
 * says what each holds. The directory is the program's argument. */

#include <stdarg.h>
#include <stdio.h>

#include "../src/fs.c"
#include "../src/udf_input.c"

#include "check.h"

#define BLOCK 2048

/* ---- the drive ---- */

/* The disc: an image, NULL for none. */
static uint8_t *image;
static uint32_t image_blocks;

/* Where a CD's first data track starts, and a multisession disc's last
 * session - 0 for none. */
static uint32_t first_data_lba;
static uint32_t last_session_lba;

/* A block the drive fails to read, and how: any read reaching it gets
 * fail_status. UINT32_MAX for none. */
static uint32_t fail_lba = UINT32_MAX;
static int      fail_status;

static int commands;

static int read_image(uint32_t lba, int count, uint8_t *buffer)
{
    commands++;
    if (fail_lba != UINT32_MAX && lba <= fail_lba &&
        fail_lba < lba + (uint32_t)count)
        return fail_status;
    if (image == NULL || lba >= image_blocks)
        return LASER_ERR_IO;
    if ((uint32_t)count > image_blocks - lba)
        count = (int)(image_blocks - lba);
    memcpy(buffer, image + (size_t)lba * BLOCK, (size_t)count * BLOCK);
    return count;
}

int laser_read_blocks(int token, uint32_t lba, int count, uint8_t *buffer)
{
    (void) token;
    return read_image(lba, count, buffer);
}

int laser_read_blocks_ahead(int token, uint32_t lba, int count,
                            uint8_t *buffer)
{
    (void) token;
    return read_image(lba, count, buffer);
}

uint32_t laser_first_data_lba(int token)
{
    (void) token;
    return first_data_lba;
}

uint32_t laser_last_session_lba(int token)
{
    (void) token;
    return last_session_lba;
}

/* The registry's, and the command asking whether the disc is still there:
 * its answer, and what it does to the count of the medium's changes. */
static unsigned generation;
static struct laser_fs *idle;
static laser_status_t unit_status;
static int unit_asked;
static int unit_sees_change;

struct laser_fs *laser_fs_swap_idle(int token, struct laser_fs *fs)
{
    (void) token;
    struct laser_fs *was = idle;
    idle = fs;
    return was;
}

unsigned laser_media_generation(int token)
{
    (void) token;
    return generation;
}

laser_status_t laser_scsi_cdb(int token, const uint8_t *cdb, int cdb_len,
                              uint8_t *data, int data_len, int data_in,
                              int *actual_len)
{
    (void) token;
    (void) data;
    (void) data_in;
    (void) actual_len;
    CHECK(cdb_len == 6 && cdb[0] == 0x00 && data_len == 0);
    unit_asked++;
    if (unit_sees_change) {
        unit_sees_change = 0;
        generation++;
    }
    return unit_status;
}

void laser_log(laser_log_level_t level, const char *fmt, ...)
{
    (void) level;
    (void) fmt;
}

/* What libudfread's udfread_open() opens a device with, by its path: in
 * default_blockinput.c, which the vendored build leaves out, fs.c giving
 * libudfread its own input. Nothing here calls udfread_open(), but it is in
 * the object file that has everything else, and has to link. */
struct udfread_block_input *block_input_new(void);
struct udfread_block_input *block_input_new(void)
{
    return NULL;
}

int64_t laser_monotonic_ms_now(void)
{
    return 0;
}

/* ---- the cases ---- */

static const char *image_dir;

/* Puts the image @p name in the drive, NULL for none, its first data track
 * at 0, of one session, every block readable. */
static void load(const char *name)
{
    free(image);
    image = NULL;
    image_blocks = 0;
    first_data_lba = 0;
    last_session_lba = 0;
    fail_lba = UINT32_MAX;
    fail_status = LASER_OK;
    commands = 0;
    generation++;       /* another disc: nothing kept of the one before */
    unit_status = LASER_OK;
    unit_asked = 0;
    unit_sees_change = 0;

    if (name == NULL)
        return;

    char path[1024];
    snprintf(path, sizeof(path), "%s/%s", image_dir, name);
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        printf("    cannot open %s\n", path);
        check_failures++;
        return;
    }
    fseek(f, 0, SEEK_END);
    const long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    image = malloc((size_t)size);
    if (image == NULL || fread(image, 1, (size_t)size, f) != (size_t)size) {
        printf("    cannot read %s\n", path);
        check_failures++;
        free(image);
        image = NULL;
    } else {
        image_blocks = (uint32_t)(size / BLOCK);
    }
    fclose(f);
}

/* The disc's filesystem, mounted; NULL, and a failure, if it is not. */
static laser_fs_t *mount(fs_type_t type)
{
    laser_fs_t *fs = NULL;
    laser_status_t st = laser_fs_open(1, &fs);
    CHECK(st == LASER_OK);
    if (st != LASER_OK)
        return NULL;
    CHECK(fs->type == type);
    return fs;
}

/* A folder's listing, as laser_fs_list() gives it. */
typedef struct {
    laser_status_t status;
    laser_fs_entry_t *entries;
    int count;
} listing_t;

static listing_t list(laser_fs_t *fs, const char *path)
{
    listing_t l = { 0 };
    l.status = laser_fs_list(fs, path, &l.entries, &l.count);
    return l;
}

static void list_free(listing_t *l)
{
    laser_fs_list_free(l->entries, l->count);
    l->entries = NULL;
    l->count = 0;
}

/* The entry of @p l named @p name, NULL if there is none. */
static const laser_fs_entry_t *entry(const listing_t *l, const char *name)
{
    for (int i = 0; i < l->count; i++)
        if (strcmp(l->entries[i].name, name) == 0)
            return &l->entries[i];
    return NULL;
}

/* @p l has an entry @p name, a folder if @p is_dir, else a file of
 * @p size bytes. */
static int has(const listing_t *l, const char *name, int is_dir,
               uint64_t size)
{
    const laser_fs_entry_t *e = entry(l, name);
    if (e == NULL) {
        printf("    no \"%s\" in the listing\n", name);
        return 0;
    }
    return e->is_dir == is_dir && e->size == (is_dir ? 0 : size);
}

/* A file's extents, as laser_fs_file() gives them. */
typedef struct {
    laser_status_t status;
    uint64_t size;
    laser_fs_extent_t *extents;
    int count;
} located_t;

static located_t locate(laser_fs_t *fs, const char *path)
{
    located_t f = { 0 };
    f.status = laser_fs_file(fs, path, &f.size, &f.extents, &f.count);
    return f;
}

/* The data of @p f, read through its extents, as one buffer; NULL if an
 * extent is off the image. */
static uint8_t *read_file(const located_t *f)
{
    uint8_t *out = malloc((size_t)f->size + 1);
    if (out == NULL)
        return NULL;
    uint64_t done = 0;
    for (int i = 0; i < f->count && done < f->size; i++) {
        uint64_t n = (uint64_t)f->extents[i].blocks * BLOCK;
        if (n > f->size - done)
            n = f->size - done;
        if (f->extents[i].lba >= image_blocks ||
            (uint64_t)f->extents[i].lba * BLOCK + n >
                (uint64_t)image_blocks * BLOCK) {
            free(out);
            return NULL;
        }
        memcpy(out + done, image + (size_t)f->extents[i].lba * BLOCK,
               (size_t)n);
        done += n;
    }
    if (done != f->size) {
        free(out);
        return NULL;
    }
    return out;
}

/* make_images.py's filler(): @p size bytes, from @p seed. */
static int is_filler(const located_t *f, uint8_t seed)
{
    uint8_t *data = read_file(f);
    if (data == NULL)
        return 0;
    int ok = 1;
    for (uint64_t i = 0; i < f->size && ok; i++)
        ok = data[i] == (uint8_t)(seed + i * 7);
    free(data);
    return ok;
}

int main(int argc, char **argv)
{
    if (argc != 2) {
        fprintf(stderr, "usage: %s <directory of the images>\n", argv[0]);
        return 2;
    }
    image_dir = argv[1];

    laser_fs_t *fs;
    listing_t l;
    located_t f;

    /* ---- UDF ---- */

    check_case("UDF 2.01, as packet writing records it: the root, its "
               "folders and its files, \".\" and \"..\" left out");
    load("udf-files.img");
    fs = mount(LASER_FS_UDF);
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 4);
    CHECK(has(&l, "Vid\xc3\xa9os", 1, 0));
    CHECK(has(&l, "Musique", 1, 0));
    CHECK(has(&l, "lisez-moi.txt", 0, 16));
    CHECK(has(&l, "vide.txt", 0, 0));
    list_free(&l);

    check_case("a folder two levels down, by its accented names");
    l = list(fs, "/Vid\xc3\xa9os/\xc3\x89t\xc3\xa9 2024");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 1);
    CHECK(has(&l, "plage.mp4", 0, 6 * BLOCK - 100));
    list_free(&l);

    check_case("a file in one extent: one run, the file's data");
    f = locate(fs, "/Vid\xc3\xa9os/\xc3\x89t\xc3\xa9 2024/plage.mp4");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == 6 * BLOCK - 100);
    CHECK(f.count == 1);
    CHECK(f.count == 1 && f.extents[0].blocks == 6);
    CHECK(is_filler(&f, 1));
    free(f.extents);

    check_case("a file in two extents a packet apart: two runs, in order");
    f = locate(fs, "/Musique/vagues.mp3");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == 5 * BLOCK - 10);
    CHECK(f.count == 2);
    if (f.count == 2) {
        CHECK(f.extents[0].blocks == 3);
        CHECK(f.extents[1].blocks == 2);
        CHECK(f.extents[1].lba == f.extents[0].lba + 3 + 29);
    }
    CHECK(is_filler(&f, 2));
    free(f.extents);

    check_case("a file recorded in its own entry: listed, not located");
    f = locate(fs, "/lisez-moi.txt");
    CHECK(f.status == LASER_ERR_REFUSED);
    CHECK(f.extents == NULL && f.count == 0);

    check_case("an empty file: located, no run");
    f = locate(fs, "/vide.txt");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == 0);
    CHECK(f.count == 0);
    free(f.extents);

    check_case("what is not there, and what is not of the kind asked for: "
               "refused");
    l = list(fs, "/Films");
    CHECK(l.status == LASER_ERR_REFUSED);
    CHECK(l.entries == NULL && l.count == 0);
    f = locate(fs, "/Musique/pluie.mp3");
    CHECK(f.status == LASER_ERR_REFUSED);
    l = list(fs, "/vide.txt");
    CHECK(l.status == LASER_ERR_REFUSED);
    list_free(&l);
    f = locate(fs, "/Musique");
    CHECK(f.status == LASER_ERR_REFUSED);
    free(f.extents);
    laser_fs_close(fs);

    check_case("a file entry the drive cannot read: the read's failure, "
               "not a refusal");
    load("udf-files.img");
    fs = mount(LASER_FS_UDF);
    /* vagues.mp3's entry: the 13th block of the partition, which starts at
     * 272, as make_images.py allocates them - read for the file's size. */
    fail_lba = 272 + 12;
    fail_status = LASER_ERR_IO;
    l = list(fs, "/Musique");
    CHECK(l.status == LASER_ERR_IO);
    CHECK(l.entries == NULL && l.count == 0);

    check_case("the same block readable again: the folder listed");
    fail_lba = UINT32_MAX;
    l = list(fs, "/Musique");
    CHECK(l.status == LASER_OK);
    CHECK(has(&l, "vagues.mp3", 0, 5 * BLOCK - 10));
    list_free(&l);
    laser_fs_close(fs);

    check_case("a disc gone in the middle: every call fails at once after");
    load("udf-files.img");
    fs = mount(LASER_FS_UDF);
    fail_lba = 272 + 12;
    fail_status = LASER_ERR_MEDIA_GONE;
    l = list(fs, "/Musique");
    CHECK(l.status == LASER_ERR_MEDIA_GONE);
    fail_lba = UINT32_MAX;
    commands = 0;
    f = locate(fs, "/Vid\xc3\xa9os/\xc3\x89t\xc3\xa9 2024/plage.mp4");
    CHECK(f.status == LASER_ERR_MEDIA_GONE);
    CHECK(commands == 0);
    laser_fs_close(fs);

    check_case("UDF 1.02, as a DVD's: a file of two blocks");
    load("udf-data.img");
    fs = mount(LASER_FS_UDF);
    l = list(fs, "/VIDEO_TS");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 1);
    CHECK(has(&l, "VIDEO_TS.IFO", 0, 2 * BLOCK));
    list_free(&l);
    f = locate(fs, "/VIDEO_TS/VIDEO_TS.IFO");
    CHECK(f.status == LASER_OK);
    CHECK(f.count == 1 && f.extents[0].blocks == 2);
    free(f.extents);
    laser_fs_close(fs);

    check_case("UDF 2.50, its folders in a metadata partition: a file's "
               "data in the other partition");
    load("bd-video.img");
    fs = mount(LASER_FS_UDF);
    l = list(fs, "/BDMV/META/DL");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 3);
    CHECK(entry(&l, "bdmt_eng.xml") != NULL);
    list_free(&l);
    f = locate(fs, "/BDMV/index.bdmv");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == BLOCK + 100);
    CHECK(f.count == 1 && f.extents[0].blocks == 2);
    if (f.count == 1) {
        uint8_t *data = read_file(&f);
        CHECK(data != NULL && memcmp(data, "INDX0200", 8) == 0);
        free(data);
    }
    free(f.extents);
    f = locate(fs, "/BDMV/META/DL/bdmt_fra.xml");
    CHECK(f.status == LASER_ERR_REFUSED);
    laser_fs_close(fs);

    /* ---- Joliet ---- */

    check_case("Joliet, preferred to the primary tree: the names as "
               "written, \";1\" taken off, hidden and associated files left "
               "out");
    load("joliet.iso");
    fs = mount(LASER_FS_JOLIET);
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 5);
    CHECK(has(&l, "Vid\xc3\xa9os", 1, 0));
    CHECK(has(&l, "lisez-moi.txt", 0, 16));
    CHECK(entry(&l, "VIDEOS") == NULL);
    CHECK(entry(&l, "cach\xc3\xa9.txt") == NULL);
    CHECK(entry(&l, "associ\xc3\xa9.txt") == NULL);

    check_case("a name outside the Basic Multilingual Plane, from its "
               "surrogate pair; a lone surrogate, as U+FFFD");
    CHECK(has(&l, "\xf0\x9f\x8e\xb5 vagues.mp3", 0, 1000));
    CHECK(has(&l, "\xef\xbf\xbdx", 0, 7));

    check_case("a file in two extents, its records in a row: one entry, "
               "of both sizes");
    CHECK(has(&l, "grand.mkv", 0, 4 * BLOCK + 300));
    list_free(&l);
    f = locate(fs, "/grand.mkv");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == 4 * BLOCK + 300);
    CHECK(f.count == 2);
    if (f.count == 2) {
        CHECK(f.extents[0].blocks == 3);
        CHECK(f.extents[1].blocks == 2);
        CHECK(f.extents[1].lba == f.extents[0].lba + 3 + 2);
    }
    CHECK(is_filler(&f, 5));
    free(f.extents);

    check_case("a file two folders down");
    f = locate(fs, "/Vid\xc3\xa9os/\xc3\x89t\xc3\xa9 2024/plage.mp4");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == 3 * BLOCK - 50);
    CHECK(f.count == 1 && f.extents[0].blocks == 3);
    CHECK(is_filler(&f, 3));
    free(f.extents);

    check_case("what is not there, and what is not of the kind asked for: "
               "refused");
    l = list(fs, "/Films");
    CHECK(l.status == LASER_ERR_REFUSED);
    l = list(fs, "/lisez-moi.txt");
    CHECK(l.status == LASER_ERR_REFUSED);
    f = locate(fs, "/Vid\xc3\xa9os");
    CHECK(f.status == LASER_ERR_REFUSED);
    f = locate(fs, "/lisez-moi.txt/plage.mp4");
    CHECK(f.status == LASER_ERR_REFUSED);
    f = locate(fs, "/cach\xc3\xa9.txt");
    CHECK(f.status == LASER_ERR_REFUSED);

    check_case("a folder of one sector: one command");
    commands = 0;
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(commands == 1);
    list_free(&l);
    laser_fs_close(fs);

    check_case("a folder the drive cannot read: the read's failure");
    load("joliet.iso");
    fs = mount(LASER_FS_JOLIET);
    /* The Joliet tree's root: the volume descriptor at 17 says where. */
    fail_lba = iso_le32(image + 17 * BLOCK + 156 + 2);
    fail_status = LASER_ERR_IO;
    l = list(fs, "/");
    CHECK(l.status == LASER_ERR_IO);
    CHECK(l.entries == NULL && l.count == 0);
    laser_fs_close(fs);

    /* ---- ISO 9660 ---- */

    check_case("ISO 9660 alone: \";1\" and a bare \".\" taken off, a byte "
               "outside ASCII as \"_\"");
    load("iso9660.iso");
    fs = mount(LASER_FS_ISO9660);
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 4);
    CHECK(has(&l, "README", 0, 16));
    CHECK(has(&l, "CAF_.TXT", 0, 5));
    CHECK(has(&l, "DOSSIER", 1, 0));
    CHECK(has(&l, "GRAND.MPG", 0, 3 * BLOCK + 1));
    list_free(&l);

    check_case("a file after its extended attribute record: its data from "
               "the block after");
    f = locate(fs, "/DOSSIER/CLIP.MPG");
    CHECK(f.status == LASER_OK);
    CHECK(f.size == 2 * BLOCK);
    CHECK(f.count == 1 && f.extents[0].blocks == 2);
    CHECK(is_filler(&f, 6));
    free(f.extents);

    check_case("a file in two extents");
    f = locate(fs, "/GRAND.MPG");
    CHECK(f.status == LASER_OK);
    CHECK(f.count == 2);
    CHECK(is_filler(&f, 7));
    free(f.extents);
    laser_fs_close(fs);

    check_case("a Video CD's ISO 9660, for its files");
    load("vcd.iso");
    fs = mount(LASER_FS_ISO9660);
    l = list(fs, "/VCD");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 1);
    CHECK(has(&l, "INFO.VCD", 0, BLOCK));
    list_free(&l);
    laser_fs_close(fs);

    check_case("an ISO 9660 in a track starting at sector 75: found there");
    load("svcd-track2.iso");
    first_data_lba = 75;
    fs = mount(LASER_FS_ISO9660);
    f = locate(fs, "/SVCD/INFO.SVD");
    CHECK(f.status == LASER_OK);
    CHECK(f.count == 1 && f.extents[0].lba == 75 + 22);
    free(f.extents);
    laser_fs_close(fs);

    /* ---- multisession ---- */

    check_case("a disc of two sessions: the last one's tree, a file of the "
               "first kept, one added, one left out");
    load("multisession.iso");
    last_session_lba = 100;
    fs = mount(LASER_FS_JOLIET);
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 2);
    CHECK(has(&l, "a.txt", 0, 14));
    CHECK(has(&l, "new.txt", 0, 15));
    CHECK(entry(&l, "old.txt") == NULL);
    list_free(&l);

    check_case("the kept file read where the first session wrote it, the "
               "added one in the second");
    f = locate(fs, "/a.txt");
    CHECK(f.status == LASER_OK);
    CHECK(f.count == 1 && f.extents[0].lba < 100);
    if (f.status == LASER_OK) {
        uint8_t *data = read_file(&f);
        CHECK(data != NULL && memcmp(data, "first session\n", 14) == 0);
        free(data);
    }
    free(f.extents);
    f = locate(fs, "/new.txt");
    CHECK(f.status == LASER_OK);
    CHECK(f.count == 1 && f.extents[0].lba > 100);
    if (f.status == LASER_OK) {
        uint8_t *data = read_file(&f);
        CHECK(data != NULL && memcmp(data, "second session\n", 15) == 0);
        free(data);
    }
    free(f.extents);
    laser_fs_close(fs);

    check_case("the same disc, the drive not saying where its last session "
               "starts: the first session's tree");
    load("multisession.iso");
    fs = mount(LASER_FS_JOLIET);
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(l.count == 2);
    CHECK(has(&l, "a.txt", 0, 14));
    CHECK(has(&l, "old.txt", 0, 15));
    list_free(&l);
    laser_fs_close(fs);

    check_case("a last session with no ISO 9660 volume: the first data "
               "track's");
    load("multisession.iso");
    last_session_lba = 50;
    fs = mount(LASER_FS_JOLIET);
    l = list(fs, "/");
    CHECK(l.status == LASER_OK);
    CHECK(entry(&l, "old.txt") != NULL);
    list_free(&l);
    laser_fs_close(fs);

    check_case("a disc gone while its last session is read: said so, the "
               "first not tried");
    load("multisession.iso");
    last_session_lba = 100;
    fail_lba = 100 + 16;
    fail_status = LASER_ERR_MEDIA_GONE;
    fs = (laser_fs_t *)1;
    CHECK(laser_fs_open(1, &fs) == LASER_ERR_MEDIA_GONE);
    CHECK(fs == NULL);

    /* ---- no filesystem ---- */

    check_case("the same, looked for at sector 0: nothing mounted");
    load("svcd-track2.iso");
    fs = (laser_fs_t *)1;
    CHECK(laser_fs_open(1, &fs) == LASER_ERR_REFUSED);
    CHECK(fs == NULL);

    check_case("no disc to read: refused");
    load(NULL);
    CHECK(laser_fs_open(1, &fs) == LASER_ERR_REFUSED);
    CHECK(fs == NULL);

    check_case("a disc gone while mounting: said so, not refused");
    load("udf-files.img");
    fail_lba = 16;
    fail_status = LASER_ERR_MEDIA_GONE;
    CHECK(laser_fs_open(1, &fs) == LASER_ERR_MEDIA_GONE);
    CHECK(fs == NULL);

    check_case("arguments missing: invalid");
    CHECK(laser_fs_open(1, NULL) == LASER_ERR_INVALID);
    load("joliet.iso");
    fs = mount(LASER_FS_JOLIET);
    int count;
    laser_fs_entry_t *entries;
    CHECK(laser_fs_list(fs, NULL, &entries, &count) == LASER_ERR_INVALID);
    CHECK(laser_fs_list(NULL, "/", &entries, &count) == LASER_ERR_INVALID);
    laser_fs_close(fs);
    laser_fs_close(NULL);

    /* ---- left mounted ---- */

    static const struct { const char *name; fs_type_t type; } kinds[] = {
        { "udf-files.img", LASER_FS_UDF },
        { "joliet.iso", LASER_FS_JOLIET },
    };
    for (int i = 0; i < 2; i++) {
        check_case(i == 0 ? "UDF, opened again: the same mount, the drive "
                            "asked, no block read"
                          : "Joliet, opened again: likewise");
        load(kinds[i].name);
        fs = mount(kinds[i].type);
        CHECK(unit_asked == 0);
        l = list(fs, "/");
        const int listed = l.count;
        list_free(&l);
        laser_fs_t *const first = fs;
        laser_fs_close(fs);
        commands = 0;
        fs = mount(kinds[i].type);
        CHECK(fs == first && unit_asked == 1 && commands == 0);
        l = list(fs, "/");
        CHECK(l.status == LASER_OK && l.count == listed);
        list_free(&l);

        check_case("two open at once: a mount each, one kept");
        laser_fs_t *second = mount(kinds[i].type);
        CHECK(second != fs && commands > 0);
        laser_fs_close(fs);
        laser_fs_close(second);
        CHECK(idle == second);

        check_case("the disc changed, seen by the drive's answer alone, or "
                   "by another consumer: mounted again");
        commands = 0;
        unit_sees_change = 1;
        fs = mount(kinds[i].type);
        CHECK(commands > 0);
        laser_fs_close(fs);
        commands = 0;
        generation++;
        fs = mount(kinds[i].type);
        CHECK(commands > 0);

        check_case("changed while it was open: not kept");
        generation++;
        laser_fs_close(fs);
        CHECK(idle == NULL);

        check_case("the disc gone, says the drive: said so, nothing read");
        fs = mount(kinds[i].type);
        laser_fs_close(fs);
        commands = 0;
        unit_status = LASER_ERR_MEDIA_GONE;
        CHECK(laser_fs_open(1, &fs) == LASER_ERR_MEDIA_GONE);
        CHECK(fs == NULL && idle == NULL && commands == 0);
        unit_status = LASER_OK;

        check_case("the drive not answering: mounted again");
        fs = mount(kinds[i].type);
        laser_fs_close(fs);
        commands = 0;
        unit_status = LASER_ERR_IO;
        fs = mount(kinds[i].type);
        CHECK(commands > 0);
        unit_status = LASER_OK;

        check_case("a path that names nothing: still kept");
        l = list(fs, "/no such folder");
        CHECK(l.status == LASER_ERR_REFUSED);
        list_free(&l);
        laser_fs_close(fs);
        CHECK(idle != NULL);
    }

    check_case("a read that failed: not kept");
    load("joliet.iso");
    fs = mount(LASER_FS_JOLIET);
    fail_lba = fs->root_lba;
    fail_status = LASER_ERR_CANCELLED;
    l = list(fs, "/");
    CHECK(l.status == LASER_ERR_CANCELLED);
    list_free(&l);
    laser_fs_close(fs);
    CHECK(idle == NULL);

    laser_fs_free(laser_fs_swap_idle(1, NULL));
    free(image);
    return check_result();
}
