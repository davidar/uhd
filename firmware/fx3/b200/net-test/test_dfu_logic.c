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

    /* --- a bitstream download --- */
    CHECK(dnload(0, blk, DFU_XFER_SIZE) && fpga_begins == 1 && !ep0_stall, "block 0 starts an FPGA session");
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
    fpga_phase = DFU_FPGA_RUNNING;
    s = getstatus(&status, &poll);
    CHECK(s == DFU_ST_IDLE && status == DFU_OK, "FPGA running: back to dfuIDLE (manifestation tolerant)");
    CHECK(getstate() == DFU_ST_IDLE, "GETSTATE idle");

    /* --- DONE never rises --- */
    fpga_phase = DFU_FPGA_WAIT;
    dnload(0, blk, 512); fpga_phase = DFU_FPGA_ACCEPT; getstatus(NULL, NULL);
    req(OUT_IF, DFU_DNLOAD, 1, 0);
    fpga_phase = DFU_FPGA_FAILED; fpga_why = DFU_ERR_NOTDONE;
    s = getstatus(&status, NULL);
    CHECK(s == DFU_ST_ERROR && status == DFU_ERR_NOTDONE, "no DONE: dfuERROR errNOTDONE");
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
    CHECK(req(OUT_IF, DFU_DETACH, 1000, 0) && ep0_stall == 1, "DETACH stalled (DFU mode)");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    CHECK(req(OUT_IF, DFU_CLRSTATUS, 0, 0) && ep0_stall == 1, "CLRSTATUS outside dfuERROR stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    memset(ep0_out, 0, sizeof ep0_out); ep0_out_len = DFU_XFER_SIZE + 64;
    CHECK(req(OUT_IF, DFU_DNLOAD, 0, DFU_XFER_SIZE + 64) && ep0_stall == 1, "DNLOAD above wTransferSize stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);
    CHECK(req(IN_IF, DFU_GETSTATUS, 0, 4) && ep0_stall == 1, "GETSTATUS with wLength 4 stalled");
    req(OUT_IF, DFU_CLRSTATUS, 0, 0);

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

    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
