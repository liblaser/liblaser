/* The read callback udf_input.c gives libudfread, against a simulated drive:
 * laser_read_blocks() and laser_read_blocks_ahead() are replaced by reads
 * that fill each block with its own address, refuse the blocks from a given
 * one on, and count the commands. libudfread itself is not run: its
 * functions are stubs, there for udf_input.c to link.
 *
 * What is tested is the window: which requests it serves without the
 * drive, and that it never costs a request the blocks it asked for. */

#include <assert.h>
#include <stdarg.h>

#include "../src/udf_input.c"

#include "check.h"

/* ---- the drive ---- */

static int      commands;        /* reads sent, of either kind */
static int      ahead_commands;  /* of which, as a read-ahead */

/* Blocks from this one on are refused, and with what. */
static uint32_t refused_from = UINT32_MAX;
static int      refused_with = LASER_ERR_SCRAMBLED;

/* Each block starts with its own address, and is otherwise filled with its
 * low byte. */
static void fill(uint32_t lba, int count, uint8_t *buffer)
{
    for (int i = 0; i < count; i++) {
        uint8_t *block = buffer + (size_t)i * LASER_FS_BLOCK_BYTES;
        memset(block, (int)((lba + i) & 0xff), LASER_FS_BLOCK_BYTES);
        block[0] = (uint8_t)((lba + i) >> 8);
    }
}

static int filled(const uint8_t *buffer, uint32_t lba, int count)
{
    for (int i = 0; i < count; i++) {
        const uint8_t *block = buffer + (size_t)i * LASER_FS_BLOCK_BYTES;
        if (block[0] != (uint8_t)((lba + i) >> 8) ||
            block[1] != (uint8_t)((lba + i) & 0xff))
            return 0;
    }
    return 1;
}

/* As laser_read_blocks(): the blocks before a refused one are returned. */
int laser_read_blocks(int token, uint32_t lba, int count, uint8_t *buffer)
{
    (void) token;
    commands++;
    if (lba >= refused_from)
        return refused_with;
    if (lba + (uint32_t)count > refused_from)
        count = (int)(refused_from - lba);
    fill(lba, count, buffer);
    return count;
}

/* Simpler than laser_read_blocks_ahead(), which returns the chunks before
 * the one that fails: this one fails whole, the harder case for a window. */
int laser_read_blocks_ahead(int token, uint32_t lba, int count,
                            uint8_t *buffer)
{
    (void) token;
    commands++;
    ahead_commands++;
    if (lba + (uint32_t)count > refused_from)
        return refused_with;
    fill(lba, count, buffer);
    return count;
}

/* ---- the rest of what udf_input.c calls ---- */

int64_t laser_monotonic_ms_now(void)
{
    return 0;
}

udfread *udfread_init(void)
{
    return NULL;
}

int udfread_open_input(udfread *udf, struct udfread_block_input *input)
{
    (void) udf;
    (void) input;
    return -1;
}

void udfread_close(udfread *udf)
{
    (void) udf;
}

/* ---- the cases ---- */

int main(void)
{
    static uint8_t window[LASER_UDF_WINDOW_BLOCKS * LASER_FS_BLOCK_BYTES];
    static uint8_t buffer[64 * LASER_FS_BLOCK_BYTES];

    laser_udf_input_t input = {
        .base   = { .read = udf_read_cb },
        .token  = 1,
        .window = window,
    };
    struct udfread_block_input *bi = &input.base;

    check_case("eight single blocks close together: one command");
    static const uint32_t walk[] = { 256, 257, 258, 272, 273, 260, 280, 287 };
    for (size_t i = 0; i < sizeof(walk) / sizeof(walk[0]); i++) {
        CHECK(udf_read_cb(bi, walk[i], buffer, 1, 0) == 1);
        CHECK(filled(buffer, walk[i], 1));
    }
    CHECK(commands == 1);

    check_case("requests past the window, and across its end: a window "
               "each");
    commands = 0;
    CHECK(udf_read_cb(bi, 300, buffer, 2, 0) == 2);
    CHECK(filled(buffer, 300, 2));
    CHECK(udf_read_cb(bi, 330, buffer, 4, 0) == 4);
    CHECK(filled(buffer, 330, 4));
    CHECK(commands == 2);

    check_case("a request of a window's size or more: read as asked");
    commands = 0;
    ahead_commands = 0;
    CHECK(udf_read_cb(bi, 1000, buffer, 40, 0) == 40);
    CHECK(filled(buffer, 1000, 40));
    CHECK(commands == 1);
    CHECK(ahead_commands == 0);

    check_case("a window that would reach refused blocks: the request is "
               "still read");
    refused_from = 2010;
    commands = 0;
    CHECK(udf_read_cb(bi, 2000, buffer, 1, 0) == 1);
    CHECK(filled(buffer, 2000, 1));
    CHECK(commands == 2);
    /* And a refused block is a refused block. */
    CHECK(udf_read_cb(bi, 2010, buffer, 1, 0) == -1);
    CHECK(input.status == LASER_ERR_SCRAMBLED);
    CHECK(!input.terminal);
    refused_from = UINT32_MAX;

    check_case("a file's own data: no window");
    commands = 0;
    ahead_commands = 0;
    input.file_data = true;
    CHECK(udf_read_cb(bi, 5000, buffer, 1, 0) == 1);
    CHECK(commands == 1);
    CHECK(ahead_commands == 0);
    input.file_data = false;

    check_case("no window at all: every request read as asked");
    input.window = NULL;
    commands = 0;
    ahead_commands = 0;
    CHECK(udf_read_cb(bi, 256, buffer, 1, 0) == 1);
    CHECK(commands == 1);
    CHECK(ahead_commands == 0);

    check_case("the walk's own count of its reads");
    CHECK(input.requests == 15);
    CHECK(input.commands == 10);

    check_case("the disc gone: said over an earlier failure, and nothing sent "
               "any more");
    refused_from = 0;
    refused_with = LASER_ERR_MEDIA_GONE;
    commands = 0;
    CHECK(udf_read_cb(bi, 256, buffer, 1, 0) == -1);
    CHECK(udf_read_cb(bi, 257, buffer, 1, 0) == -1);
    CHECK(commands == 1);
    CHECK(input.terminal);
    laser_udf_reset(&input);
    CHECK(input.status == LASER_ERR_MEDIA_GONE);

    return check_result();
}
