/* bot.c, scsi.c, medium.c and ioctl.c against a scripted Bulk-Only device, in
 * place of libusb: each command block sent is handed to the case's scenario,
 * which queues what the device sends back - data, a stall, a status - or
 * nothing, for a device that does not answer.
 *
 * What is tested is what the transport and the command layer make of a
 * device's answers: the framing they accept, the sense they read, when they
 * send a command again and when they give up, and why. */

#include <assert.h>
#include <string.h>
#include <unistd.h>

/* The waits between two attempts are not what is tested. */
#define usleep(us) ((void)(us))

/* Nor is how long a read waits for a drive that does not answer: a tenth of
 * a second, not the 30 a drive is given. */
#define READ_DATA_PHASE_TIMEOUT_MS  100
#define READ_DATA_SLICE_MS          10

#include "../src/bot.c"
#include "../src/scsi.c"
#include "../src/medium.c"
#include "../src/ioctl.c"

#include "check.h"

static laser_entry_t entry;

/* ---- the device ---- */

/* What the device has queued for the host to read, in order. */
enum { PACKET_DATA, PACKET_STALL };
static struct {
    int     kind;
    int     len;
    uint8_t bytes[4096];
} queue[16];
static int queue_head, queue_tail;

/* The last command block received, and how many of each opcode since the
 * case began. */
static uint8_t  last_cdb[16];
static int      last_cdb_len;
static uint32_t last_tag;
static int      sent[256];

/* The data of a data-out command, when the scenario expects one. */
static int     expects_data_out;
static uint8_t data_out[64];
static int     data_out_len;

static int resets;

/* The time the host gave the first transfer from the device after the last
 * command block - the data phase's, for a command that has one. */
static unsigned first_in_timeout;
static int      first_in_seen;

/* Called for each command block, with how many of its opcode that makes. */
static void (*scenario)(const uint8_t *cdb, int nth);

static void queue_bytes(const void *bytes, int len)
{
    queue[queue_tail].kind = PACKET_DATA;
    queue[queue_tail].len = len;
    if (len > 0)
        memcpy(queue[queue_tail].bytes, bytes, (size_t)len);
    queue_tail++;
}

static void queue_data(int len)
{
    static const uint8_t zeros[4096];
    queue_bytes(zeros, len);
}

static void queue_stall(void)
{
    queue[queue_tail++].kind = PACKET_STALL;
}

/* The status of the command: 0 passed, 1 failed. */
static void queue_status(int status)
{
    const bot_csw_t csw = { USB_BOT_CSW_SIGNATURE, last_tag, 0,
                            (uint8_t)status };
    queue_bytes(&csw, USB_BOT_CSW_SIZE);
}

/* The answer to REQUEST SENSE: fixed-format sense data under @p code -
 * 70h current, 71h deferred, with bit 7 for a valid @p lba. */
static void queue_sense_at(int code, int key, int asc, int ascq, uint32_t lba)
{
    uint8_t sense[18] = { 0 };
    sense[0]  = (uint8_t)code;
    sense[2]  = (uint8_t)key;
    sense[3]  = (uint8_t)(lba >> 24);
    sense[4]  = (uint8_t)(lba >> 16);
    sense[5]  = (uint8_t)(lba >> 8);
    sense[6]  = (uint8_t)lba;
    sense[7]  = 10;
    sense[12] = (uint8_t)asc;
    sense[13] = (uint8_t)ascq;
    queue_bytes(sense, sizeof(sense));
    queue_status(0);
}

static void queue_sense(int code, int key, int asc, int ascq)
{
    queue_sense_at(code, key, asc, ascq, 0);
}

/* A command failed the way a device fails a read: the data endpoint
 * stalled, then a failed status. */
static void queue_failed_read(void)
{
    queue_stall();
    queue_status(1);
}

/* ---- libusb, and what the three files call outside themselves ---- */

int libusb_bulk_transfer(libusb_device_handle *handle, unsigned char endpoint,
                         unsigned char *data, int length, int *transferred,
                         unsigned int timeout)
{
    (void) handle;

    const int out = !(endpoint & 0x80);

    if (!out && !first_in_seen) {
        first_in_seen = 1;
        first_in_timeout = timeout;
    }

    if (out && expects_data_out) {
        data_out_len = length;
        memcpy(data_out, data, (size_t)length < sizeof(data_out)
                               ? (size_t)length : sizeof(data_out));
        expects_data_out = 0;
        *transferred = length;
        return 0;
    }

    if (out) {
        /* A command block wrapper: whatever the device had queued for the
         * command before is gone. */
        bot_cbw_t cbw;
        assert(length == USB_BOT_CBW_SIZE);
        memcpy(&cbw, data, sizeof(cbw));
        last_tag = cbw.dCBWTag;
        last_cdb_len = cbw.bCBWCBLength;
        memcpy(last_cdb, cbw.CBWCB, sizeof(last_cdb));
        queue_head = queue_tail = 0;
        first_in_seen = 0;
        *transferred = length;
        scenario(cbw.CBWCB, ++sent[cbw.CBWCB[0]]);
        return 0;
    }

    if (queue_head == queue_tail) {
        *transferred = 0;
        return LIBUSB_ERROR_TIMEOUT;
    }
    if (queue[queue_head].kind == PACKET_STALL) {
        queue_head++;
        *transferred = 0;
        return LIBUSB_ERROR_PIPE;
    }

    const int len = queue[queue_head].len < length ? queue[queue_head].len
                                                   : length;
    memcpy(data, queue[queue_head].bytes, (size_t)len);
    queue_head++;
    *transferred = len;
    return 0;
}

int libusb_clear_halt(libusb_device_handle *handle, unsigned char endpoint)
{
    (void) handle;
    (void) endpoint;
    return 0;
}

const char *libusb_error_name(int code)
{
    (void) code;
    return "error";
}

void laser_mass_storage_reset(laser_entry_t *e)
{
    (void) e;
    resets++;
    queue_head = queue_tail = 0;
}

laser_entry_t *laser_pin(int token)
{
    (void) token;
    return &entry;
}

void laser_unpin(laser_entry_t *e)
{
    (void) e;
}

int laser_is_cancelled(const laser_entry_t *e)
{
    (void) e;
    return 0;
}

int laser_css_session_is_open(laser_entry_t *e)
{
    (void) e;
    return 1;
}

int laser_cdb_changes_css_state(const uint8_t *cdb, int cdb_len)
{
    (void) cdb;
    (void) cdb_len;
    return 0;
}

void laser_disc_changed_locked(laser_entry_t *e)
{
    e->media_generation++;
}

void laser_forget_disc(laser_entry_t *e)
{
    (void) e;
}

/* ready.c's: the unlock is counted, not sent. */
static int unlocks;

void laser_allow_medium_removal(laser_entry_t *e)
{
    (void) e;
    unlocks++;
}

void laser_log(laser_log_level_t level, const char *fmt, ...)
{
    (void) level;
    (void) fmt;
}

/* ---- helpers ---- */

#define OP_TEST_UNIT_READY   0x00
#define OP_REQUEST_SENSE     0x03
#define OP_START_STOP_UNIT   0x1b
#define OP_READ_10           0x28
#define OP_READ_TOC          0x43
#define OP_GET_CONFIGURATION 0x46
#define OP_SET_STREAMING     0xb6
#define OP_SET_CD_SPEED      0xbb

static void begin(const char *name, void (*s)(const uint8_t *, int))
{
    check_case(name);
    scenario = s;
    memset(sent, 0, sizeof(sent));
    resets = 0;
    entry.device_gone = 0;
    entry.wait_state = 0;
    entry.unanswered_count = 0;
}

/* One block at LBA 100, read as a reader does: given up after two medium
 * errors, or one attempt not answered. */
static uint8_t block[2048];

/* One block at @p lba, read the same way. */
static laser_status_t read_block_at(laser_failure_t *why, int max_resets, uint32_t lba)
{
    const uint8_t cdb[10] = { OP_READ_10, 0, (uint8_t)(lba >> 24), (uint8_t)(lba >> 16),
                              (uint8_t)(lba >> 8), (uint8_t)lba, 0, 0, 1, 0 };
    int actual = 0;
    return laser_scsi_cdb_read(1, cdb, sizeof(cdb), block, sizeof(block), 1,
                               &actual, max_resets, why);
}

static laser_status_t read_block(laser_failure_t *why, int max_resets)
{
    return read_block_at(why, max_resets, 100);
}

/* READ TOC's CD-Text header, sent once in @p timeout_ms. */
static laser_status_t cd_text_once(int *actual, unsigned timeout_ms)
{
    static const uint8_t cdb[10] = { OP_READ_TOC, 0x02, 5, 0, 0, 0, 0, 0, 4, 0 };
    *actual = 0;
    return laser_scsi_cdb_once(1, cdb, sizeof(cdb), block, 4, 1, actual,
                               timeout_ms);
}

/* ---- scenarios ---- */

/* A drive looking for CD-Text in the lead-in of a disc that has none: no
 * answer to READ TOC, ready otherwise. */
static void cd_text_searched(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] != OP_READ_TOC)
        queue_status(0);
}

/* A drive answering READ TOC's CD-Text header: 2 bytes after the length,
 * no text. */
static void cd_text_none(const uint8_t *cdb, int nth)
{
    static const uint8_t header[4] = { 0, 2, 0, 0 };
    (void) nth;
    if (cdb[0] == OP_READ_TOC)
        queue_bytes(header, sizeof(header));
    queue_status(0);
}

/* A drive becoming ready: READ TOC fails, sense 02/04/01. */
static void becoming_ready(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] == OP_REQUEST_SENSE)
        queue_sense(0x70, 2, 4, 1);
    else
        queue_status(1);
}

static void device_answers(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] == OP_READ_10)
        queue_data(2048);
    queue_status(0);
}

/* A device sending its failed status where the data was expected. */
static void status_in_place_of_data(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] == OP_GET_CONFIGURATION)
        queue_status(1);
    else if (cdb[0] == OP_REQUEST_SENSE)
        queue_sense(0x70, 5, 0x20, 0);
}

/* A device ending its data with an empty packet. */
static void empty_packet_before_status(const uint8_t *cdb, int nth)
{
    (void) cdb;
    (void) nth;
    queue_data(2048);
    queue_data(0);
    queue_status(0);
}

/* The sense the next two scenarios answer REQUEST SENSE with. */
static int sense_code = 0x70, sense_key, sense_asc, sense_ascq;

/* Every read fails. */
static void reads_fail(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] == OP_READ_10)
        queue_failed_read();
    else if (cdb[0] == OP_REQUEST_SENSE)
        queue_sense(sense_code, sense_key, sense_asc, sense_ascq);
    else
        queue_status(0);
}

/* The first read fails, the next ones do not. */
static void first_read_fails(const uint8_t *cdb, int nth)
{
    if (cdb[0] == OP_READ_10 && nth > 1) {
        queue_data(2048);
        queue_status(0);
    } else {
        reads_fail(cdb, nth);
    }
}

/* Every command but REQUEST SENSE fails. */
static void commands_fail(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] == OP_REQUEST_SENSE)
        queue_sense(sense_code, sense_key, sense_asc, sense_ascq);
    else
        queue_status(1);
}

/* A drive stuck on the sector: no answer to a read, ready otherwise. */
static void reads_unanswered(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] != OP_READ_10)
        queue_status(0);
}

/* A drive spinning up: no answer to the first read, "becoming ready" to the
 * TEST UNIT READY that follows, then itself again. */
static void spinning_up(const uint8_t *cdb, int nth)
{
    if (cdb[0] == OP_READ_10) {
        if (nth >= 2) {
            queue_data(2048);
            queue_status(0);
        }
    } else if (cdb[0] == OP_TEST_UNIT_READY) {
        queue_status(nth == 1 ? 1 : 0);
    } else if (cdb[0] == OP_REQUEST_SENSE) {
        queue_sense(0x70, 2, 4, 1);
    }
}

/* A drive that goes on trying a sector it was given up on: silent to the
 * first read and to every TEST UNIT READY, then failing the second read
 * with deferred sense - @c deferred_key, naming @c deferred_lba if
 * @c deferred_lba_valid - and reading from the third on. */
static int      deferred_key, deferred_lba_valid;
static uint32_t deferred_lba;

static void retries_then_deferred_sense(const uint8_t *cdb, int nth)
{
    if (cdb[0] == OP_READ_10 && nth == 2) {
        queue_failed_read();
    } else if (cdb[0] == OP_READ_10 && nth > 2) {
        queue_data(2048);
        queue_status(0);
    } else if (cdb[0] == OP_REQUEST_SENSE) {
        queue_sense_at(0x71 | (deferred_lba_valid ? 0x80 : 0), deferred_key,
                       0x11, 0, deferred_lba);
    }
}

/* The same drive, having sent half of the block before going silent. */
static void half_a_block_then_silence(const uint8_t *cdb, int nth)
{
    if (cdb[0] == OP_READ_10 && nth == 1)
        queue_data(1024);
    else
        retries_then_deferred_sense(cdb, nth);
}

/* A drive saying nothing at all, to any command. */
static void silent(const uint8_t *cdb, int nth)
{
    (void) cdb;
    (void) nth;
}

/* A drive holding a DVD, taking SET STREAMING or refusing it. */
static int takes_set_streaming;

static void drive_with_a_dvd(const uint8_t *cdb, int nth)
{
    (void) nth;
    if (cdb[0] == OP_GET_CONFIGURATION) {
        uint8_t header[32] = { 0 };
        header[7] = 0x10;                   /* current profile: DVD-ROM */
        queue_bytes(header, sizeof(header));
        queue_status(0);
    } else if (cdb[0] == OP_SET_STREAMING) {
        expects_data_out = 1;
        queue_status(takes_set_streaming ? 0 : 1);
    } else if (cdb[0] == OP_REQUEST_SENSE) {
        queue_sense(0x70, 5, 0x20, 0);
    } else {
        queue_status(0);
    }
}

/* ---- the cases ---- */

static void framing(void)
{
    laser_failure_t why;
    int actual = 0;

    begin("a read, its command block as long as the command", device_answers);
    CHECK(read_block(&why, 2) == LASER_OK);
    CHECK(last_cdb_len == 10);

    begin("the same on an ATAPI-subclass interface, padded to 12 bytes",
          device_answers);
    entry.pad_cdb12 = 1;
    CHECK(read_block(&why, 2) == LASER_OK);
    CHECK(last_cdb_len == 12);
    entry.pad_cdb12 = 0;

    begin("a status sent in place of the data", status_in_place_of_data);
    static const uint8_t get_configuration[10] =
        { OP_GET_CONFIGURATION, 0, 0, 0, 0, 0, 0, 0, 32, 0 };
    CHECK(laser_scsi_cdb(1, get_configuration, sizeof(get_configuration),
                         block, 32, 1, &actual) == LASER_ERR_REFUSED);
    CHECK(resets == 0);
    CHECK(sent[OP_GET_CONFIGURATION] == 1);

    begin("an empty packet between the data and the status",
          empty_packet_before_status);
    CHECK(read_block(&why, 2) == LASER_OK);
    CHECK(resets == 0);
}

static void sense(void)
{
    laser_failure_t why;
    sense_code = 0x70;

    begin("BLANK CHECK: refused, not read again", reads_fail);
    sense_key = 8, sense_asc = 0, sense_ascq = 0;
    CHECK(read_block(&why, 2) == LASER_ERR_REFUSED);
    CHECK(sent[OP_READ_10] == 1);

    begin("NOT READY, start needed: the drive is started, the read sent again",
          first_read_fails);
    sense_key = 2, sense_asc = 4, sense_ascq = 2;
    CHECK(read_block(&why, 2) == LASER_OK);
    CHECK(sent[OP_START_STOP_UNIT] == 1);
    CHECK(sent[OP_READ_10] == 2);

    begin("NOT READY, manual intervention: given up at once", reads_fail);
    sense_key = 2, sense_asc = 4, sense_ascq = 3;
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause == LASER_FAILURE_OTHER);

    begin("HARDWARE ERROR: given up at once, and not the disc's fault",
          reads_fail);
    sense_key = 4, sense_asc = 9, sense_ascq = 0;
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause != LASER_FAILURE_MEDIUM);

    begin("HARDWARE ERROR, timeout on logical unit: given up at once, and "
          "the disc's fault", reads_fail);
    sense_key = 4, sense_asc = 0x3e, sense_ascq = 2;
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause == LASER_FAILURE_MEDIUM);

    begin("MEDIUM ERROR: given up at once, and the disc's fault", reads_fail);
    sense_key = 3, sense_asc = 0x11, sense_ascq = 5;
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause == LASER_FAILURE_MEDIUM);
}

static void deferred_sense(void)
{
    laser_failure_t why;
    uint8_t key, asc, ascq;

    begin("deferred sense of an earlier command: this one is sent again",
          first_read_fails);
    sense_code = 0x71;
    sense_key = 5, sense_asc = 0x21, sense_ascq = 0;
    CHECK(read_block(&why, 2) == LASER_OK);
    CHECK(sent[OP_READ_10] == 2);

    begin("no medium, as deferred sense: the state of the unit, read as "
          "this command's", reads_fail);
    sense_key = 2, sense_asc = 0x3a, sense_ascq = 1;
    CHECK(read_block(&why, 2) == LASER_ERR_MEDIA_GONE);
    CHECK(sent[OP_READ_10] == 1);

    begin("tray open, as deferred sense, to TEST UNIT READY", commands_fail);
    sense_ascq = 2;
    CHECK(laser_test_unit_ready_locked(&entry, &key, &asc, &ascq) != 0);
    CHECK(key == 2 && asc == 0x3a && ascq == 2);

    sense_code = 0x70;
}

static void unanswered_reads(void)
{
    laser_failure_t why;

    begin("a read not answered by a drive that says it is ready",
          reads_unanswered);
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause == LASER_FAILURE_NO_ANSWER);

    begin("a read not answered by a drive spinning up: waited for",
          spinning_up);
    CHECK(read_block(&why, 2) == LASER_OK);
    CHECK(sent[OP_READ_10] == 2);

    begin("a read not answered by a drive still trying the sector: not "
          "sent again", retries_then_deferred_sense);
    deferred_key = 3, deferred_lba_valid = 0;
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause == LASER_FAILURE_NO_ANSWER);
    CHECK(why.received == 0);

    begin("a read-ahead not answered in a read's whole time: one attempt, "
          "the sectors to blame", retries_then_deferred_sense);
    CHECK(read_block(&why, 1) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 1);
    CHECK(why.cause == LASER_FAILURE_NO_ANSWER);

    /* No begin(): the device goes on from the read-ahead above. */
    check_case("then the same block read: sent, the drive's deferred medium "
               "error taken as the answer for these sectors");
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(sent[OP_READ_10] == 2);
    CHECK(why.cause == LASER_FAILURE_NO_ANSWER);

    begin("a read the drive stops answering after 1024 bytes",
          half_a_block_then_silence);
    CHECK(read_block(&why, 2) == LASER_ERR_IO);
    CHECK(why.received == 1024);
}

static void once(void)
{
    int actual;

    begin("a query answered at once", cd_text_none);
    CHECK(cd_text_once(&actual, 1000) == LASER_OK);
    CHECK(actual == 4 && block[1] == 2);
    CHECK(first_in_timeout == 1000);

    begin("a query not answered in its time: one attempt, one Reset Recovery",
          cd_text_searched);
    CHECK(cd_text_once(&actual, 1000) == LASER_ERR_IO);
    CHECK(sent[OP_READ_TOC] == 1);
    CHECK(resets == 1);
    CHECK(first_in_timeout == 1000);
    CHECK(!entry.device_gone);

    begin("a query to a drive becoming ready: not waited for", becoming_ready);
    CHECK(cd_text_once(&actual, 1000) == LASER_ERR_IO);
    CHECK(sent[OP_READ_TOC] == 1);

    begin("the time given back to the next command", cd_text_none);
    CHECK(cd_text_once(&actual, 1000) == LASER_OK);
    CHECK(laser_scsi_cdb(1, (const uint8_t[10]){ OP_READ_TOC, 0x02, 5, 0, 0,
                                                 0, 0, 0, 4, 0 }, 10,
                         block, 4, 1, &actual) == LASER_OK);
    CHECK(first_in_timeout == DATA_PHASE_TIMEOUT_MS);
}

/* Every command passes, with no data. */
static void passes(const uint8_t *cdb, int nth)
{
    (void) cdb;
    (void) nth;
    queue_status(0);
}

/* START STOP UNIT, @p immed or not, with the time its status was given. */
static unsigned start_status_time(int immed)
{
    const uint8_t cdb[6] = { 0x1b, (uint8_t)immed, 0, 0, 0x01, 0 };

    begin(immed ? "START STOP UNIT, IMMED: the usual time for its status"
                : "START STOP UNIT, not IMMED: the time of a spin-up", passes);
    CHECK(laser_scsi_cdb(1, cdb, sizeof(cdb), NULL, 0, 0, NULL) == LASER_OK);
    const unsigned timeout = first_in_timeout;

    /* And as the library sends it itself. */
    begin("the same, from the library", passes);
    pthread_mutex_lock(&entry.io_lock);
    CHECK(laser_command_locked(&entry, cdb, sizeof(cdb), NULL, 0, NULL, NULL,
                               NULL, NULL, NULL) == 0);
    pthread_mutex_unlock(&entry.io_lock);
    CHECK(first_in_timeout == timeout);
    return timeout;
}

static void timeouts(void)
{
    CHECK(start_status_time(0) == SLOW_CSW_PHASE_TIMEOUT_MS);
    CHECK(start_status_time(1) == CSW_PHASE_TIMEOUT_MS);
}

static void speed(void)
{
    begin("2x asked of a drive holding a DVD", drive_with_a_dvd);
    takes_set_streaming = 1;
    CHECK(laser_set_speed(1, 2) == LASER_OK);
    /* One performance descriptor: 2770 kB each 1000 ms, not the drive's
     * defaults. */
    const unsigned kb = (unsigned)data_out[12] << 24 | data_out[13] << 16 |
                        data_out[14] << 8 | data_out[15];
    const unsigned ms = data_out[18] << 8 | data_out[19];
    CHECK(data_out_len == 28 && last_cdb[10] == 28);
    CHECK(kb == 2770 && ms == 1000);
    CHECK(!(data_out[0] & 0x04));
    CHECK(sent[OP_SET_CD_SPEED] == 0);

    begin("the speed given back", drive_with_a_dvd);
    CHECK(laser_set_speed(1, 0) == LASER_OK);
    CHECK(data_out[0] & 0x04);
    CHECK(sent[OP_GET_CONFIGURATION] == 0);

    begin("SET STREAMING refused: SET CD SPEED instead", drive_with_a_dvd);
    takes_set_streaming = 0;
    CHECK(laser_set_speed(1, 2) == LASER_OK);
    CHECK(sent[OP_SET_CD_SPEED] == 1);
    CHECK((last_cdb[2] << 8 | last_cdb[3]) == 2770);
}

/* laser_unit_ready() on a drive whose readiness wait it answered nothing
 * to: the state that wait left, set again before each case. */
static void begin_silent(const char *name, void (*s)(const uint8_t *, int))
{
    begin(name, s);
    entry.wait_state = LASER_WAIT_NOT_READY;
    entry.wait_silent = 1;
    entry.tray_locked = 0;
    entry.last_failure_ms = 0;
    unlocks = 0;
}

static void unit_ready(void)
{
    begin_silent("a silent drive answering ready: ready, its tray unlocked",
                 device_answers);
    CHECK(laser_unit_ready(1) == 1);
    CHECK(sent[OP_TEST_UNIT_READY] == 1);
    CHECK(unlocks == 1);
    CHECK(entry.wait_state == LASER_WAIT_READY && !entry.wait_silent);

    begin_silent("the same with its tray locked meanwhile: not unlocked",
                 device_answers);
    entry.tray_locked = 1;
    CHECK(laser_unit_ready(1) == 1);
    CHECK(unlocks == 0);
    entry.tray_locked = 0;

    begin_silent("a silent drive answering becoming ready: not ready, still "
                 "silent", becoming_ready);
    CHECK(laser_unit_ready(1) == 0);
    CHECK(unlocks == 0);
    CHECK(entry.wait_state != LASER_WAIT_READY && entry.wait_silent);

    begin_silent("a drive still silent: not ready, nothing unlocked", silent);
    CHECK(laser_unit_ready(1) != 1);
    CHECK(sent[OP_TEST_UNIT_READY] == 1);
    CHECK(unlocks == 0);
    CHECK(entry.wait_silent);

    begin("a drive that never was silent: ready, no unlock", device_answers);
    entry.wait_silent = 0;
    entry.last_failure_ms = 0;
    unlocks = 0;
    CHECK(laser_unit_ready(1) == 1);
    CHECK(unlocks == 0);
}

/* A drive holding a CSS disc: each answer's data are the bytes 1, 2, 3...
 * after its header, so that a field read from the wrong place shows. */
static void css_drive(const uint8_t *cdb, int nth)
{
    (void) nth;
    const int len = cdb[8] << 8 | cdb[9];
    if (cdb[0] == GPCMD_SEND_KEY) {
        expects_data_out = 1;
    } else if (len > 0) {
        uint8_t answer[4096] = { 0 };
        for (int i = 4; i < len; i++)
            answer[i] = (uint8_t)(i - 3);
        if (cdb[0] == GPCMD_REPORT_KEY && cdb[10] == 0)
            answer[7] = 0x80;               /* AGID 2 */
        if (cdb[0] == GPCMD_REPORT_KEY && cdb[10] == 8) {
            answer[4] = 0x65;               /* type 1, 4 changes, 5 resets */
            answer[5] = 0xfd;
            answer[6] = 1;
        }
        queue_bytes(answer, len);
    }
    queue_status(0);
}

/* The same drive, failing every command. */
static void css_drive_fails(const uint8_t *cdb, int nth)
{
    expects_data_out = cdb[0] == GPCMD_SEND_KEY;
    if (cdb[0] == GPCMD_REPORT_KEY || cdb[0] == GPCMD_READ_DVD_STRUCTURE)
        queue_failed_read();
    else
        commands_fail(cdb, nth);
}

/* The last command: its opcode, format, AGID and length. */
static int sent_key(int opcode, int format, int agid, int len)
{
    return last_cdb_len == 12 && last_cdb[0] == opcode && last_cdb[7] == 0 &&
           last_cdb[10] == (agid << 6 | format) &&
           (last_cdb[8] << 8 | last_cdb[9]) == len;
}

static void ioctls(void)
{
    static const uint8_t bytes[10] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
    dvd_authinfo ai;

    begin("DVD_AUTH: an AGID", css_drive);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_LU_SEND_AGID;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa4, 0, 0, 8) && ai.lsa.agid == 2);

    begin("DVD_AUTH: the handshake", css_drive);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_HOST_SEND_CHALLENGE;
    ai.hsc.agid = 2;
    memcpy(ai.hsc.chal, bytes, 10);
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa3, 1, 2, 16) && data_out_len == 16);
    CHECK(data_out[1] == 14 && memcmp(data_out + 4, bytes, 10) == 0);
    CHECK(ai.type == DVD_LU_SEND_KEY1);
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa4, 2, 2, 12) && memcmp(ai.lsk.key, bytes, 5) == 0);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_LU_SEND_CHALLENGE;
    ai.lsc.agid = 2;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa4, 1, 2, 16) && memcmp(ai.lsc.chal, bytes, 10) == 0);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_HOST_SEND_KEY2;
    ai.hsk.agid = 2;
    memcpy(ai.hsk.key, bytes, 5);
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa3, 3, 2, 12) && data_out_len == 12);
    CHECK(data_out[1] == 10 && memcmp(data_out + 4, bytes, 5) == 0);
    CHECK(ai.type == DVD_AUTH_ESTABLISHED);

    begin("DVD_AUTH: a title key", css_drive);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_LU_SEND_TITLE_KEY;
    ai.lstk.agid = 3;
    ai.lstk.lba = 0x123456;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa4, 4, 3, 12));
    CHECK(memcmp(last_cdb + 2, "\x00\x12\x34\x56", 4) == 0);
    CHECK(memcmp(ai.lstk.title_key, bytes + 1, 5) == 0);

    begin("DVD_AUTH: the authentication flag, the region, an AGID given back",
          css_drive);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_LU_SEND_ASF;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa4, 5, 0, 8) && ai.lsasf.asf == 0);
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_LU_SEND_RPC_STATE;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
    CHECK(sent_key(0xa4, 8, 0, 8));
    CHECK(ai.lrpcs.type == 1 && ai.lrpcs.vra == 4 && ai.lrpcs.ucca == 5);
    CHECK(ai.lrpcs.region_mask == 0xfd && ai.lrpcs.rpc_scheme == 1);
    static const uint8_t invalidate[] = { DVD_INVALIDATE_AGID, 0x3f };
    for (int i = 0; i < 2; i++) {
        memset(&ai, 0, sizeof(ai));
        ai.type = invalidate[i];
        ai.lsa.agid = 1;
        CHECK(laser_ioctl(1, DVD_AUTH, &ai) == 0);
        CHECK(sent_key(0xa4, 0x3f, 1, 0));
    }

    begin("DVD_READ_STRUCT: the copyright, the disc key", css_drive);
    dvd_struct s;
    memset(&s, 0, sizeof(s));
    s.type = DVD_STRUCT_COPYRIGHT;
    s.copyright.layer_num = 1;
    CHECK(laser_ioctl(1, DVD_READ_STRUCT, &s) == 0);
    CHECK(last_cdb[0] == 0xad && last_cdb[6] == 1 && last_cdb[7] == 1);
    CHECK(last_cdb[9] == 8 && s.copyright.cpst == 1 && s.copyright.rmi == 2);
    memset(&s, 0, sizeof(s));
    s.type = DVD_STRUCT_DISCKEY;
    s.disckey.agid = 2;
    CHECK(laser_ioctl(1, DVD_READ_STRUCT, &s) == 0);
    CHECK(last_cdb[7] == 2 && last_cdb[10] == 0x80);
    CHECK((last_cdb[8] << 8 | last_cdb[9]) == 2052);
    CHECK(s.disckey.value[0] == 1 && s.disckey.value[2047] == 0);

    begin("SG_IO: a command from the caller, answered short", css_drive);
    uint8_t cdb[12] = { 0xad, [7] = 6, [9] = 20 }, data[32];
    struct sg_io_hdr hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.interface_id = 'S';
    hdr.dxfer_direction = SG_DXFER_FROM_DEV;
    hdr.cmd_len = sizeof(cdb);
    hdr.cmdp = cdb;
    hdr.dxfer_len = sizeof(data);
    hdr.dxferp = data;
    hdr.status = 0xff;
    CHECK(laser_ioctl(1, SG_IO, &hdr) == 0);
    CHECK(memcmp(last_cdb, cdb, 12) == 0 && data[4] == 1);
    CHECK(hdr.status == 0 && hdr.resid == 12);

    begin("a refused key: an error, the structure untouched",
          css_drive_fails);
    sense_key = 5, sense_asc = 0x6f, sense_ascq = 0;
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_HOST_SEND_KEY2;
    errno = 0;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == -1 && errno == EIO);
    CHECK(ai.type == DVD_HOST_SEND_KEY2);
    hdr.status = 0xff;
    CHECK(laser_ioctl(1, SG_IO, &hdr) == -1 && errno == EIO);

    begin("no disc", css_drive_fails);
    sense_key = 2, sense_asc = 0x3a, sense_ascq = 0;
    memset(&ai, 0, sizeof(ai));
    ai.type = DVD_LU_SEND_AGID;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == -1 && errno == ENOMEDIUM);

    begin("what is not supported: nothing sent", css_drive);
    ai.type = DVD_HOST_SEND_RPC_STATE;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == -1 && errno == EPERM);
    ai.type = DVD_AUTH_FAILURE;
    CHECK(laser_ioctl(1, DVD_AUTH, &ai) == -1 && errno == EINVAL);
    s.type = DVD_STRUCT_PHYSICAL;
    CHECK(laser_ioctl(1, DVD_READ_STRUCT, &s) == -1 && errno == EINVAL);
    hdr.iovec_count = 1;
    CHECK(laser_ioctl(1, SG_IO, &hdr) == -1 && errno == EINVAL);
    CHECK(laser_ioctl(1, CDROMEJECT, &ai) == -1 && errno == ENOTTY);
    CHECK(sent[0xa3] == 0 && sent[0xa4] == 0 && sent[0xad] == 0);
}

int main(void)
{
    pthread_mutex_init(&entry.io_lock, NULL);
    entry.ep_in = 0x81;
    entry.ep_out = 0x02;
    entry.handle = (void *)&entry;

    framing();
    sense();
    deferred_sense();
    unanswered_reads();
    once();
    timeouts();
    speed();
    unit_ready();
    ioctls();

    return check_result();
}
