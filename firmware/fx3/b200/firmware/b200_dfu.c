//
// B200 net3 firmware: USB DFU 1.1 interface (see b200_dfu.h and ../NET_NOTES.md "DFU").
//
// All entry points run on the USB driver thread (setup and event callbacks), so the state needs no lock.
//
// Alternate setting 0 (the only one), FPGA bitstream. The first DNLOAD block starts a configuration session (dfu_hook_fpga_begin:
// carrier off, PROGRAM_B pulse, wait for INIT_B); each block is held until the session accepts data and is written to
// the SPI port while the host's DFU_GETSTATUS is answered (dfuDNBUSY with a short bwPollTimeout until then, then
// dfuDNLOAD-IDLE). Blocks that arrive after DONE went high are discarded, as the vendor request path did. The
// zero-length DNLOAD ends the download: DFU_GETSTATUS answers dfuMANIFEST until the configuration thread has seen
// DONE and started GPIF, then dfuIDLE (manifestation tolerant), and alternate 0's name gains the image's SHA-256 prefix
// (dfu_hook_fpga_loaded; cleared when the next download begins). A session that ends without DONE, or an INIT_B that
// never rises, becomes dfuERROR with the reason in bStatus (errNOTDONE / errERASE); DFU_CLRSTATUS returns to dfuIDLE.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#include "cyu3system.h"
#include "cyu3error.h"
#include "cyu3usb.h"
#include "cyu3usbconst.h"
#include "cyu3utils.h"

#include "b200_dfu.h"
#include "b200_sha256.h"

extern void msg(const char* str, ...);

static uint8_t st = DFU_ST_IDLE;            /* DFU state as the host sees it */
static uint8_t status = DFU_OK;
static uint8_t session;                     /* an FPGA session was begun by this download */
static uint16_t pend_len;                   /* a DNLOAD block waits for the next DFU_GETSTATUS */
static uint16_t next_block;
static uint32_t n_blocks, n_bytes, n_discarded;
static sha256_t fpga_sha;                   /* SHA-256 over every byte downloaded so far */
static uint8_t buf[DFU_XFER_SIZE] __attribute__ ((aligned (32)));
static uint8_t rsp[8] __attribute__ ((aligned (32)));

static void stall(void) { CyU3PUsbStall(0, CyTrue, CyFalse); }

static void fail(uint8_t why)
{
    status = why; st = DFU_ST_ERROR; pend_len = 0;
    msg("! dfu: error %d (%d blocks, %d bytes)", why, n_blocks, n_bytes);
}

/* A request the state does not allow: stall and go to dfuERROR (DFU 1.1 section 6.1.2, errSTALLEDPKT). */
static CyBool_t refuse(void)
{
    stall();
    if (st != DFU_ST_ERROR) fail(DFU_ERR_STALLEDPKT);
    return CyTrue;
}

static void reset_download(void)
{
    pend_len = 0; session = 0; next_block = 0; n_blocks = n_bytes = n_discarded = 0; sha256_init(&fpga_sha);
}

void dfu_init(void) { st = DFU_ST_IDLE; status = DFU_OK; reset_download(); }

void dfu_usb_reset(void)
{
    /* A bus reset outside dfuIDLE abandons the download (an FPGA session simply times out in the configuration
     * thread; nothing else holds state). An error is kept until DFU_CLRSTATUS, as the spec's state table has it. */
    if (st != DFU_ST_ERROR) { st = DFU_ST_IDLE; status = DFU_OK; }
    reset_download();
}

void dfu_setintf(uint8_t intf, uint8_t a)
{
    (void)a;                                /* the interface has one alternate setting */
    if (intf != DFU_IF) return;
    if (st != DFU_ST_IDLE && st != DFU_ST_ERROR) msg("! dfu: SET_INTERFACE in state %d", st);
    if (st != DFU_ST_ERROR) { st = DFU_ST_IDLE; status = DFU_OK; }
    reset_download();
}

uint8_t dfu_state(void) { return st; }
uint8_t dfu_status(void) { return status; }

/* ---- alternate 0: FPGA bitstream ------------------------------------------------------------------------------ */

/* Alternate 0 names the running image by the first 4 bytes of the SHA-256 of every byte downloaded, padding after
 * DONE included, so it equals the first 8 hex digits of `sha256sum` of the file the host sent: the number the host's
 * image ledger calls fpga_hash. Hashed block by block as DNLOAD delivers it (b200_sha256.c; cost in ../NET_NOTES.md
 * "DFU"). */

/* Called from DFU_GETSTATUS in dfuDNLOAD-SYNC: write the held block if the session accepts data. Returns the state
 * to report and sets *poll. */
static uint8_t fpga_sync(uint32_t *poll)
{
    int p = dfu_hook_fpga_poll();
    *poll = 0;
    switch (p) {
    case DFU_FPGA_WAIT:
        *poll = DFU_POLL_FPGA_WAIT;
        return DFU_ST_DNBUSY;                   /* stays dfuDNLOAD-SYNC inside: the next GETSTATUS tries again */
    case DFU_FPGA_ACCEPT:
        if (dfu_hook_fpga_write(buf, pend_len) != 0) { fail(DFU_ERR_WRITE); return st; }
        break;
    case DFU_FPGA_DONE:
    case DFU_FPGA_RUNNING:
        n_discarded += pend_len;                /* trailing words after DONE (padding): not an error */
        break;
    default:
        fail(dfu_hook_fpga_fail());
        return st;
    }
    n_bytes += pend_len; pend_len = 0;
    st = DFU_ST_DNLOAD_IDLE;
    return st;
}

static uint8_t fpga_manifest(uint32_t *poll)
{
    int p = dfu_hook_fpga_poll();
    *poll = 0;
    if (p == DFU_FPGA_RUNNING) {
        uint32_t h = sha256_final32(&fpga_sha);
        msg("dfu: FPGA running (%d blocks, %d bytes, %d after DONE, sha256 %x)", n_blocks, n_bytes, n_discarded, h);
        dfu_hook_fpga_loaded(1, h, n_bytes);            /* alternate 0's name says which image runs */
        st = DFU_ST_IDLE; status = DFU_OK; reset_download();
        return st;
    }
    if (p == DFU_FPGA_FAILED) { fail(dfu_hook_fpga_fail()); return st; }
    if (p == DFU_FPGA_WAIT) { fail(DFU_ERR_NOTDONE); return st; }   /* never accepted a word: nothing to manifest */
    *poll = DFU_POLL_FPGA_MANIFEST;
    return DFU_ST_MANIFEST;                     /* stays dfuMANIFEST-SYNC inside until DONE + GPIF */
}

/* ---- requests ------------------------------------------------------------------------------------------------- */

static void send_status(uint8_t state, uint32_t poll)
{
    rsp[0] = status;
    rsp[1] = (uint8_t)poll; rsp[2] = (uint8_t)(poll >> 8); rsp[3] = (uint8_t)(poll >> 16);
    rsp[4] = state;
    rsp[5] = 0;                                 /* iString */
    CyU3PUsbSendEP0Data(6, rsp);
}

static CyBool_t dnload(uint16_t wValue, uint16_t wLength)
{
    uint16_t rd = 0;
    if (st != DFU_ST_IDLE && st != DFU_ST_DNLOAD_IDLE) return refuse();
    if (wLength == 0) {
        if (st != DFU_ST_DNLOAD_IDLE) return refuse();  /* nothing downloaded: the spec says stall */
        CyU3PUsbAckSetup();
        st = DFU_ST_MANIFEST_SYNC;
        return CyTrue;
    }
    if (wLength > DFU_XFER_SIZE) return refuse();
    if (CyU3PUsbGetEP0Data(wLength, buf, &rd) != CY_U3P_SUCCESS || rd != wLength) {
        fail(DFU_ERR_STALLEDPKT);
        return CyTrue;
    }
    if (st == DFU_ST_IDLE) {
        reset_download();
        if (wValue != 0) msg("! dfu: download starts at block %d", wValue);
        dfu_hook_fpga_loaded(0, 0, 0);
        dfu_hook_fpga_begin();
        session = 1;
    } else if (wValue != next_block) {
        msg("! dfu: block %d, expected %d", wValue, next_block);
    }
    sha256_update(&fpga_sha, buf, rd);
    next_block = wValue + 1;
    n_blocks++;
    pend_len = rd;
    st = DFU_ST_DNLOAD_SYNC;
    return CyTrue;
}

static CyBool_t getstatus(uint16_t wLength)
{
    uint32_t poll = 0;
    uint8_t report = st;
    if (wLength < 6) return refuse();
    if (st == DFU_ST_DNLOAD_SYNC) report = fpga_sync(&poll);
    else if (st == DFU_ST_MANIFEST_SYNC) report = fpga_manifest(&poll);
    send_status(report, poll);
    return CyTrue;
}

CyBool_t dfu_class_request(uint8_t bRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex,
                           uint16_t wLength)
{
    CyBool_t in = (bRequestType & 0x80) != 0;
    if ((bRequestType & CY_U3P_USB_TYPE_MASK) != CY_U3P_USB_CLASS_RQT
            || (bRequestType & CY_U3P_USB_TARGET_MASK) != CY_U3P_USB_TARGET_INTF
            || (wIndex & 0xFF) != DFU_IF)
        return CyFalse;

    switch (bRequest) {
    case DFU_DNLOAD:
        if (in) return refuse();
        return dnload(wValue, wLength);
    case DFU_GETSTATUS:
        if (!in) return refuse();
        return getstatus(wLength);
    case DFU_CLRSTATUS:
        if (in || st != DFU_ST_ERROR) return refuse();
        st = DFU_ST_IDLE; status = DFU_OK; reset_download();
        CyU3PUsbAckSetup();
        return CyTrue;
    case DFU_GETSTATE:
        if (!in || wLength < 1) return refuse();
        rsp[0] = st;
        CyU3PUsbSendEP0Data(1, rsp);
        return CyTrue;
    case DFU_ABORT:
        if (in || (st != DFU_ST_IDLE && st != DFU_ST_DNLOAD_SYNC && st != DFU_ST_DNLOAD_IDLE
                   && st != DFU_ST_MANIFEST_SYNC && st != DFU_ST_UPLOAD_IDLE))
            return refuse();
        /* An FPGA session already begun is left to time out in the configuration thread (no DONE: unconfigured). */
        st = DFU_ST_IDLE; status = DFU_OK; reset_download();
        CyU3PUsbAckSetup();
        return CyTrue;
    case DFU_DETACH:
        /* Reset into the boot ROM (a bend of DFU 1.1: this interface is always in DFU mode, where the spec has no
         * DETACH; here DETACH means "leave this firmware for the Cypress USB boot loader"). Accepted in every state,
         * so a host can always get back to the ROM loader, which takes a .hex. The reset follows the status stage
         * (dfu_hook_reset_to_rom); any download in progress is abandoned first. */
        if (in) return refuse();
        reset_download(); st = DFU_ST_IDLE; status = DFU_OK;
        CyU3PUsbAckSetup();
        dfu_hook_reset_to_rom();
        return CyTrue;
    case DFU_UPLOAD:                            /* bitCanUpload is 0 */
    default:
        return refuse();
    }
}
