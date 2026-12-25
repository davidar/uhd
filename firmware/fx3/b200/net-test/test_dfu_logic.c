/* Host-side test of b200_dfu.c (the real source, compiled for x86 against the FX3 SDK headers): the DFU 1.1 state
 * machine as a host (dfu-util, or any DFU 1.1 client) drives it, with the SDK's EP0 calls and the firmware hooks
 * replaced by a model. The FPGA model moves through the configuration thread's phases (WAIT -> ACCEPT -> DONE ->
 * RUNNING, or FAILED) when the test says so. It cannot show what the FX3 or the FPGA does (../NET_NOTES.md "DFU").
 *
 * build + run: make -C net-test check FX3FWROOT=<FX3 SDK firmware dir>
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>

#include "cyu3system.h"
#include "cyu3error.h"
#include "cyu3usb.h"
#include "cyu3utils.h"
#include "b200_dfu.h"
#include "b200_sha256.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- EP0 model ------------------------------------------------------------------------------------------------ */
static uint8_t ep0_in[64]; static int ep0_in_len, ep0_stall, ep0_ack;
static uint8_t ep0_out[DFU_XFER_SIZE + 64]; static int ep0_out_len;
CyU3PReturnStatus_t CyU3PUsbStall(uint8_t ep, CyBool_t stall, CyBool_t toggle) { (void)toggle; if (ep == 0 && stall) ep0_stall++; return CY_U3P_SUCCESS; }
void CyU3PUsbAckSetup(void) { ep0_ack++; }
CyU3PReturnStatus_t CyU3PUsbSendEP0Data(uint16_t n, uint8_t *b) { memcpy(ep0_in, b, n); ep0_in_len = n; return CY_U3P_SUCCESS; }
CyU3PReturnStatus_t CyU3PUsbGetEP0Data(uint16_t n, uint8_t *b, uint16_t *rd)
{
    int k = n < ep0_out_len ? n : ep0_out_len;
    memcpy(b, ep0_out, k); if (rd) *rd = (uint16_t)k;
    return CY_U3P_SUCCESS;
}
void msg(const char *s, ...) { (void)s; }

/* ---- FPGA model (the configuration thread as dfu_hook_fpga_* see it) ------------------------------------------- */
static int fpga_phase = DFU_FPGA_WAIT, fpga_begins, fpga_write_fail;
static uint8_t fpga_why = DFU_ERR_UNKNOWN;
static uint8_t fpga_mem[1 << 16]; static long fpga_bytes;
void dfu_hook_fpga_begin(void) { fpga_begins++; fpga_phase = DFU_FPGA_WAIT; fpga_bytes = 0; }
int dfu_hook_fpga_poll(void) { return fpga_phase; }
uint8_t dfu_hook_fpga_fail(void) { return fpga_why; }
int dfu_hook_fpga_write(const uint8_t *b, uint16_t n)
{
    if (fpga_write_fail || fpga_phase != DFU_FPGA_ACCEPT) return -1;
    if (fpga_bytes + n <= (long)sizeof fpga_mem) memcpy(fpga_mem + fpga_bytes, b, n);
    fpga_bytes += n;
    return 0;
}

/* ---- staging model (alternate 1) ---------------------------------------------------------------------------- */
static uint8_t pool[64][1024]; static int pool_used, pool_max = 64, releases, manifests;
static const dfu_seg_t *man_segs; static int man_n; static uint32_t man_entry; static int man_after_status;
uint8_t *dfu_hook_stage_alloc(uint32_t *size)
{
    if (pool_used >= pool_max) return NULL;
    *size = pool_used == 0 ? 1000 : 1024;        /* first chunk not a multiple of the record sizes */
    return pool[pool_used++];
}
void dfu_hook_stage_release(void) { releases++; pool_used = 0; }
/* alternate 0's name (dfu_hook_fpga_loaded) */
static int loaded_calls, loaded_running = -1; static uint32_t loaded_hash, loaded_bytes;
void dfu_hook_fpga_loaded(int running, uint32_t hash, uint32_t bytes)
{
    loaded_calls++; loaded_running = running; loaded_hash = hash; loaded_bytes = bytes;
}
/* SHA-256 known answers (FIPS 180-2 appendix B vectors; digests as `sha256sum` prints them), fed in pieces of
 * `step` bytes to cover the partial-block paths */
static int sha_kat(const uint8_t *m, long n, long repeat, int step, const char *want)
{
    sha256_t s; uint8_t d[32]; char hex[65]; long r; int i;
    sha256_init(&s);
    for (r = 0; r < repeat; r++) {
        long o;
        for (o = 0; o < n; o += step) sha256_update(&s, m + o, (uint32_t)(n - o < step ? n - o : step));
    }
    sha256_final(&s, d);
    for (i = 0; i < 32; i++) sprintf(hex + 2 * i, "%02x", d[i]);
    return strcmp(hex, want) == 0;
}
static int rom_resets, rom_after_ack;
void dfu_hook_reset_to_rom(void) { rom_resets++; rom_after_ack = ep0_ack; }
void dfu_hook_fw_manifest(const dfu_seg_t *segs, int n, uint32_t entry)
{
    manifests++; man_segs = segs; man_n = n; man_entry = entry; man_after_status = ep0_in_len == 6 && ep0_in[4] == DFU_ST_MANIFEST;
}

/* a Cypress boot image: records (addr, words) filled with a pattern */
static uint8_t img[32768]; static int img_len;
static uint32_t pat(uint32_t a) { return a * 2654435761u ^ 0x5a5a1234u; }
static void put32(uint32_t v) { img[img_len++] = (uint8_t)v; img[img_len++] = (uint8_t)(v >> 8); img[img_len++] = (uint8_t)(v >> 16); img[img_len++] = (uint8_t)(v >> 24); }
static void make_img(const uint32_t *addr, const uint32_t *words, int nrec, uint32_t entry, int bad_sum)
{
    uint32_t sum = 0; int r; uint32_t i;
    img_len = 0;
    img[img_len++] = 'C'; img[img_len++] = 'Y'; img[img_len++] = 0x1C; img[img_len++] = 0xB0;
    for (r = 0; r < nrec; r++) {
        put32(words[r]); put32(addr[r]);
        for (i = 0; i < words[r]; i++) { uint32_t w = pat(addr[r] + 4 * i); put32(w); sum += w; }
    }
    put32(0); put32(entry); put32(sum + (bad_sum ? 1 : 0));
}
/* the staged segments reproduce every record word at its address */
static int segs_match(const uint32_t *addr, const uint32_t *words, int nrec)
{
    const dfu_seg_t *sg; int n = dfu_fw_segments(&sg), k, r; uint32_t i, total = 0, want = 0;
    for (k = 0; k < n; k++) {
        for (i = 0; i < sg[k].words; i++) {
            const uint8_t *p = sg[k].src + 4 * i;
            uint32_t w = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
            if (w != pat(sg[k].dst + 4 * i)) return 0;
        }
        total += sg[k].words;
    }
    for (r = 0; r < nrec; r++) want += words[r];
    return total == want;
}

/* ---- host side ------------------------------------------------------------------------------------------------ */
#define OUT_IF 0x21
#define IN_IF  0xA1
static void clr(void) { ep0_in_len = 0; ep0_stall = 0; ep0_ack = 0; }
static int req(uint8_t type, uint8_t r, uint16_t val, uint16_t len) { clr(); return dfu_class_request(type, r, val, DFU_IF, len); }
static int dnload(uint16_t block, const uint8_t *d, uint16_t n) { memcpy(ep0_out, d, n); ep0_out_len = n; return req(OUT_IF, DFU_DNLOAD, block, n); }
/* DFU_GETSTATUS: returns bState; *st_out bStatus, *poll bwPollTimeout */
static int getstatus(int *status, unsigned *poll)
{
    req(IN_IF, DFU_GETSTATUS, 0, 6);
    if (ep0_in_len != 6) return -1;
    if (status) *status = ep0_in[0];
    if (poll) *poll = ep0_in[1] | ep0_in[2] << 8 | ep0_in[3] << 16;
    return ep0_in[4];
}
static int getstate(void) { req(IN_IF, DFU_GETSTATE, 0, 1); return ep0_in_len == 1 ? ep0_in[0] : -1; }

int main(void)
{
    static uint8_t blk[DFU_XFER_SIZE];
    int s, status, i;
    unsigned poll;

    dfu_init();
    for (i = 0; i < DFU_XFER_SIZE; i++) blk[i] = (uint8_t)(i * 7 + 1);

    CHECK(getstate() == DFU_ST_IDLE, "starts in dfuIDLE");
    CHECK(!dfu_class_request(IN_IF, DFU_GETSTATUS, 0, DFU_IF + 1, 6), "other interface: not ours");
    CHECK(!dfu_class_request(0xC1, DFU_GETSTATUS, 0, DFU_IF, 6), "vendor type: not ours");
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_IDLE && status == DFU_OK && poll == 0, "GETSTATUS idle: OK, poll 0");

    {
        static const char two[] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        static uint8_t a1000[1000];
        sha256_t s;
        memset(a1000, 'a', sizeof a1000);
        CHECK(sha_kat((const uint8_t *)"", 0, 1, 1, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"), "SHA-256 of nothing");
        CHECK(sha_kat((const uint8_t *)"abc", 3, 1, 1, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"), "SHA-256 abc");
        CHECK(sha_kat((const uint8_t *)two, 56, 1, 7, "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"), "SHA-256 two blocks");
        CHECK(sha_kat(a1000, 1000, 1000, 333, "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"), "SHA-256 a million a");
        sha256_init(&s); sha256_update(&s, (const uint8_t *)"abc", 3);
        CHECK(sha256_final32(&s) == 0xba7816bfu, "first 4 digest bytes as a big-endian word");
    }

    /* --- a bitstream download --- */
    loaded_running = 1;
    CHECK(dnload(0, blk, DFU_XFER_SIZE) && fpga_begins == 1 && !ep0_stall, "block 0 starts an FPGA session");
    CHECK(loaded_calls == 1 && loaded_running == 0, "a download beginning clears alternate 0's image");
    CHECK(getstate() == DFU_ST_DNLOAD_SYNC, "dfuDNLOAD-SYNC after a block");
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_DNBUSY && poll == DFU_POLL_FPGA_WAIT && fpga_bytes == 0, "INIT_B pending: dfuDNBUSY, poll %u", poll);
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_DNBUSY, "still busy while the session waits");
    fpga_phase = DFU_FPGA_ACCEPT;
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_DNLOAD_IDLE && poll == 0 && fpga_bytes == DFU_XFER_SIZE, "session accepts: block written, dfuDNLOAD-IDLE");
    for (i = 1; i < 4; i++) {
        dnload((uint16_t)i, blk, DFU_XFER_SIZE);
        s = getstatus(&status, NULL);
    }
    CHECK(s == DFU_ST_DNLOAD_IDLE && fpga_bytes == 4L * DFU_XFER_SIZE && memcmp(fpga_mem + DFU_XFER_SIZE, blk, DFU_XFER_SIZE) == 0,
          "4 blocks in order (%ld bytes)", fpga_bytes);
    dnload(4, blk, 100);
    getstatus(NULL, NULL);
    CHECK(fpga_bytes == 4L * DFU_XFER_SIZE + 100, "a short last block");
    fpga_phase = DFU_FPGA_DONE;
    dnload(5, blk, 64);
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_DNLOAD_IDLE && status == DFU_OK && fpga_bytes == 4L * DFU_XFER_SIZE + 100, "padding after DONE: discarded, no error");
    CHECK(req(OUT_IF, DFU_DNLOAD, 6, 0) && ep0_ack == 1, "zero-length DNLOAD acked");
    CHECK(getstate() == DFU_ST_MANIFEST_SYNC, "dfuMANIFEST-SYNC");
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_MANIFEST && poll == DFU_POLL_FPGA_MANIFEST, "GPIF not up yet: dfuMANIFEST, poll %u", poll);
    CHECK(loaded_calls == 1 && loaded_running == 0, "no image named before GPIF runs");
    fpga_phase = DFU_FPGA_RUNNING;
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_IDLE && status == DFU_OK, "FPGA running: back to dfuIDLE (manifestation tolerant)");
    if (DFU_XFER_SIZE == 4096) {     /* sha256sum of the 16548 bytes sent (4 x blk, blk[:100], blk[:64]) starts 915a6d4f */
        CHECK(loaded_calls == 2 && loaded_running == 1 && loaded_hash == 0x915a6d4fu && loaded_bytes == 4L * DFU_XFER_SIZE + 164,
              "running: alternate 0 names the SHA-256 of every byte sent, padding included (%08x, %u bytes)",
              loaded_hash, loaded_bytes);
    }
    CHECK(getstate() == DFU_ST_IDLE, "GETSTATE idle");

    /* --- DONE never rises --- */
    fpga_phase = DFU_FPGA_WAIT;
    dnload(0, blk, 512); fpga_phase = DFU_FPGA_ACCEPT; getstatus(NULL, NULL);
    req(OUT_IF, DFU_DNLOAD, 1, 0);
    fpga_phase = DFU_FPGA_FAILED; fpga_why = DFU_ERR_NOTDONE;
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_ERROR && status == DFU_ERR_NOTDONE, "no DONE: dfuERROR errNOTDONE");
    CHECK(loaded_calls == 3 && loaded_running == 0, "a failed load leaves alternate 0 naming no image");
    CHECK(dnload(0, blk, 64) && ep0_stall == 1 && getstate() == DFU_ST_ERROR, "DNLOAD in dfuERROR stalled");
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_ERROR && status == DFU_ERR_NOTDONE, "the first error is kept");
    CHECK(req(OUT_IF, DFU_CLRSTATUS, 0, 0) && ep0_ack == 1 && getstate() == DFU_ST_IDLE, "CLRSTATUS -> dfuIDLE");
    CHECK(getstatus(&status, NULL) == DFU_ST_IDLE && status == DFU_OK, "status OK again");

    /* --- INIT_B never rises: the session fails before accepting --- */
    fpga_phase = DFU_FPGA_WAIT;
    dnload(0, blk, 512);
    fpga_phase = DFU_FPGA_FAILED; fpga_why = DFU_ERR_ERASE;
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_ERROR && status == DFU_ERR_ERASE && fpga_bytes == 0, "INIT_B low: dfuERROR errERASE, nothing written");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);

    /* --- SPI write failure --- */
    dnload(0, blk, 512);
    fpga_phase = DFU_FPGA_ACCEPT; fpga_write_fail = 1;
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_ERROR && status == DFU_ERR_WRITE, "SPI failure: errWRITE");
    fpga_write_fail = 0;
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);

    /* --- zero-length DNLOAD with nothing sent, a session that never accepted --- */
    CHECK(req(OUT_IF, DFU_DNLOAD, 0, 0) && ep0_stall == 1 && getstate() == DFU_ST_ERROR, "zero-length DNLOAD in dfuIDLE stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    fpga_phase = DFU_FPGA_WAIT;
    dnload(0, blk, 64); fpga_phase = DFU_FPGA_ACCEPT; getstatus(NULL, NULL);
    req(OUT_IF, DFU_DNLOAD, 1, 0);
    fpga_phase = DFU_FPGA_WAIT;                 /* a new session took over (another download began meanwhile) */
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_ERROR && status == DFU_ERR_NOTDONE, "manifest with the session gone: errNOTDONE");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);

    /* --- ABORT --- */
    dnload(0, blk, 64); fpga_phase = DFU_FPGA_ACCEPT; getstatus(NULL, NULL);
    CHECK(req(OUT_IF, DFU_ABORT, 0, 0) && ep0_ack == 1 && getstate() == DFU_ST_IDLE, "ABORT in dfuDNLOAD-IDLE -> dfuIDLE");
    i = fpga_begins;
    CHECK(dnload(0, blk, 64) && fpga_begins == i + 1, "the next download begins a new session");
    req(OUT_IF, DFU_ABORT, 0, 0);

    /* --- not supported --- */
    CHECK(req(IN_IF, DFU_UPLOAD, 0, 64) && ep0_stall == 1 && getstate() == DFU_ST_ERROR, "UPLOAD stalled (bitCanUpload 0)");
    s = getstatus(&status, NULL);
    CHECK(status == DFU_ERR_STALLEDPKT, "errSTALLEDPKT");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    CHECK(req(OUT_IF, DFU_DETACH, 1000, 0) && ep0_stall == 0 && ep0_ack == 1 && rom_resets == 1 && rom_after_ack == 1,
          "DETACH: acked, then the reset into the boot ROM (after the status stage)");
    CHECK(getstate() == DFU_ST_IDLE, "DETACH leaves dfuIDLE behind");
    CHECK(req(IN_IF, DFU_DETACH, 0, 0) && ep0_stall == 1 && rom_resets == 1, "DETACH as an IN request stalled, no reset");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    CHECK(req(OUT_IF, DFU_CLRSTATUS, 0, 0) && ep0_stall == 1, "CLRSTATUS outside dfuERROR stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    memset(ep0_out, 0, sizeof ep0_out); ep0_out_len = DFU_XFER_SIZE + 64;
    CHECK(req(OUT_IF, DFU_DNLOAD, 0, DFU_XFER_SIZE + 64) && ep0_stall == 1, "DNLOAD above wTransferSize stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    CHECK(req(IN_IF, DFU_GETSTATUS, 0, 4) && ep0_stall == 1, "GETSTATUS with wLength 4 stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);

    /* --- DETACH works from any state: mid-download, and from dfuERROR --- */
    fpga_phase = DFU_FPGA_ACCEPT;
    dnload(0, blk, 64); getstatus(NULL, NULL);
    i = releases;
    CHECK(req(OUT_IF, DFU_DETACH, 1000, 0) && !ep0_stall && rom_resets == 2 && getstate() == DFU_ST_IDLE,
          "DETACH mid-download: download abandoned, reset into the ROM");
    req(IN_IF, DFU_UPLOAD, 0, 64);                       /* -> dfuERROR */
    CHECK(getstate() == DFU_ST_ERROR && req(OUT_IF, DFU_DETACH, 1000, 0) && !ep0_stall && rom_resets == 3,
          "DETACH from dfuERROR");
    (void)i;

    /* --- bus reset / SET_INTERFACE abandon a download --- */
    fpga_phase = DFU_FPGA_ACCEPT;
    dnload(0, blk, 64); getstatus(NULL, NULL);
    dfu_usb_reset();
    CHECK(getstate() == DFU_ST_IDLE, "bus reset mid-download: dfuIDLE");
    dnload(0, blk, 64); getstatus(NULL, NULL);
    dfu_setintf(DFU_IF, 0);
    CHECK(getstate() == DFU_ST_IDLE, "SET_INTERFACE mid-download: dfuIDLE");
    dfu_setintf(DFU_IF + 1, 0);
    CHECK(getstate() == DFU_ST_IDLE, "SET_INTERFACE on another interface ignored");

    /* --- alternate 1: firmware image --- */
    {
        static const uint32_t A[] = { 0x200, 0x40003000, 0x40038000 }, W[] = { 700, 3000, 300 };
        int sent, n, blk_no, lc = loaded_calls;
        dfu_setintf(DFU_IF, DFU_ALT_FW);
        i = fpga_begins;
        make_img(A, W, 3, 0x40003100, 0);
        for (sent = 0, blk_no = 0; sent < img_len; sent += n, blk_no++) {
            n = img_len - sent < 777 ? img_len - sent : 777;        /* odd block size: words split across blocks */
            dnload((uint16_t)blk_no, img + sent, (uint16_t)n);
            s = getstatus(&status, NULL);
            if (s != DFU_ST_DNLOAD_IDLE) break;
        }
        CHECK(s == DFU_ST_DNLOAD_IDLE && status == DFU_OK && fpga_begins == i, "image downloaded (%d bytes), no FPGA session", img_len);
        CHECK(loaded_calls == lc, "a firmware download leaves alternate 0's name alone");
        CHECK(segs_match(A, W, 3) && pool_used > 1, "staged segments hold every record word (%d chunks)", pool_used);
        CHECK(manifests == 0, "nothing copied before manifestation");
        req(OUT_IF, DFU_DNLOAD, (uint16_t)blk_no, 0);
        s = getstatus(&status, &poll);
        CHECK(s == DFU_ST_MANIFEST && poll == DFU_POLL_FW_MANIFEST && manifests == 1 && man_after_status
              && man_entry == 0x40003100, "manifest: dfuMANIFEST sent, then the copy + jump hook (entry 0x%x)", man_entry);
        CHECK(releases == 0 || pool_used > 0, "the chunks are not released under the copy");
        dfu_usb_reset();                        /* (the device would be gone; the model carries on) */
        manifests = 0; pool_used = 0;

#define SEND_ALL() do { dfu_setintf(DFU_IF, DFU_ALT_FW); for (sent = 0, blk_no = 0; sent < img_len; sent += n, blk_no++) { \
            n = img_len - sent < 1024 ? img_len - sent : 1024; dnload((uint16_t)blk_no, img + sent, (uint16_t)n); \
            s = getstatus(&status, NULL); if (s != DFU_ST_DNLOAD_IDLE) break; } } while (0)
        make_img(A, W, 3, 0x40003100, 1);
        SEND_ALL();
        CHECK(s == DFU_ST_ERROR && status == DFU_ERR_VERIFY && manifests == 0, "bad checksum: errVERIFY");
        req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        CHECK(pool_used == 0 && releases > 0, "staging released after the error");
        {
            static const uint32_t A2[] = { 0x40040000 }, W2[] = { 4 };
            make_img(A2, W2, 1, 0x40003100, 0);
            SEND_ALL();
            CHECK(s == DFU_ST_ERROR && status == DFU_ERR_ADDRESS, "record above DFU_FW_DEST_TOP: errADDRESS");
            req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        }
        {
            static const uint32_t A3[] = { 0x3FF0 }, W3[] = { 8 };       /* runs past the I-TCM */
            make_img(A3, W3, 1, 0x40003100, 0);
            SEND_ALL();
            CHECK(s == DFU_ST_ERROR && status == DFU_ERR_ADDRESS, "record crossing the I-TCM top: errADDRESS");
            req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        }
        make_img(A, W, 3, 0x40078000, 0);
        SEND_ALL();
        CHECK(s == DFU_ST_ERROR && status == DFU_ERR_ADDRESS, "entry in the staging area: errADDRESS");
        req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        make_img(A, W, 3, 0x40003100, 0); img[3] = 0xB1;
        SEND_ALL();
        CHECK(s == DFU_ST_ERROR && status == DFU_ERR_FILE, "image type 0xB1: errFILE");
        req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        make_img(A, W, 3, 0x40003100, 0); img[img_len++] = 0;
        SEND_ALL();
        CHECK(s == DFU_ST_ERROR && status == DFU_ERR_FILE, "bytes after the checksum: errFILE");
        req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        pool_max = 3;
        make_img(A, W, 3, 0x40003100, 0);
        SEND_ALL();
        CHECK(s == DFU_ST_ERROR && status == DFU_ERR_ADDRESS, "image larger than the staging area: errADDRESS");
        req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        pool_max = 64;
        make_img(A, W, 3, 0x40003100, 0); img_len -= 10;
        SEND_ALL();
        req(OUT_IF, DFU_DNLOAD, (uint16_t)blk_no, 0);
        s = getstatus(&status, NULL);
        CHECK(s == DFU_ST_ERROR && status == DFU_ERR_NOTDONE && manifests == 0, "truncated image: errNOTDONE at the end");
        req(OUT_IF, DFU_CLRSTATUS, 0, 0);
        make_img(A, W, 3, 0x40003100, 0);
        dnload(0, img, 1024); getstatus(NULL, NULL);
        n = releases;
        CHECK(req(OUT_IF, DFU_ABORT, 0, 0) && getstate() == DFU_ST_IDLE && releases == n + 1 && pool_used == 0,
              "ABORT mid-image: staging released, running firmware untouched");
        dfu_setintf(DFU_IF, DFU_ALT_FPGA);
    }

    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
