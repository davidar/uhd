//
// B200 net3 firmware: USB DFU 1.1 interface (see b200_dfu.h and ../NET_NOTES.md "DFU").
//
// All entry points run on the USB driver thread (setup and event callbacks), so the state needs no lock.
//
// Alternate setting 0, FPGA bitstream. The first DNLOAD block starts a configuration session (dfu_hook_fpga_begin:
// carrier off, PROGRAM_B pulse, wait for INIT_B); each block is held until the session accepts data and is written to
// the SPI port while the host's DFU_GETSTATUS is answered (dfuDNBUSY with a short bwPollTimeout until then, then
// dfuDNLOAD-IDLE). Blocks that arrive after DONE went high are discarded, as the vendor request path did. The
// zero-length DNLOAD ends the download: DFU_GETSTATUS answers dfuMANIFEST until the configuration thread has seen
// DONE and started GPIF, then dfuIDLE (manifestation tolerant), and alternate 0's name gains the image's hash
// (dfu_hook_fpga_loaded; cleared when the next download begins). A session that ends without DONE, or an INIT_B that
// never rises, becomes dfuERROR with the reason in bStatus (errNOTDONE / errERASE); DFU_CLRSTATUS returns to dfuIDLE.
//
// Alternate setting 1, FX3 firmware. The image (b200_dfu.h) is parsed as it arrives; each record's words are copied
// into staging chunks the firmware hands out (dfu_hook_stage_alloc) and listed as segments {destination, staged copy,
// words}. Nothing outside the staging chunks is written while the download runs, so an abort or an error leaves the
// running firmware as it was (dfu_hook_stage_release). A record outside the allowed destinations is errADDRESS, a
// malformed image errFILE, a checksum mismatch errVERIFY, more data than the staging area holds errADDRESS, a
// zero-length DNLOAD before the trailer errNOTDONE. After a complete image, DFU_GETSTATUS in dfuMANIFEST-SYNC answers
// dfuMANIFEST and hands the segments and the entry to dfu_hook_fw_manifest, which copies them into place and
// warm-resets into the new firmware once the status stage is out: the device leaves the bus and comes back as
// whatever the new image is. Not manifestation tolerant for this alternate (the functional descriptor's bit is the
// FPGA alternate's).
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#include "cyu3system.h"
#include "cyu3error.h"
#include "cyu3usb.h"
#include "cyu3usbconst.h"
#include "cyu3utils.h"

#include "b200_dfu.h"

extern void msg(const char* str, ...);

static uint8_t st = DFU_ST_IDLE;            /* DFU state as the host sees it */
static uint8_t status = DFU_OK;
static uint8_t alt;                         /* alternate setting the host selected */
static uint8_t session;                     /* an FPGA session was begun by this download */
static uint16_t pend_len;                   /* a DNLOAD block waits for the next DFU_GETSTATUS */
static uint16_t next_block;
static uint32_t n_blocks, n_bytes, n_discarded;
static uint32_t fpga_hash;                  /* alternate 0: UHD's image hash over every byte downloaded so far */
static uint8_t buf[DFU_XFER_SIZE] __attribute__ ((aligned (32)));

/* alternate 1: image parser state */
enum { IMG_HDR, IMG_RLEN, IMG_RADDR, IMG_DATA, IMG_SUM, IMG_DONE };
static uint8_t img_state;
static uint8_t img_word[4], img_wn;         /* partial little-endian word */
static uint32_t img_rlen, img_raddr, img_left, img_sum, img_entry, img_words;
static dfu_seg_t segs[DFU_MAX_SEGS];
static int nsegs;
static uint8_t *chunk; static uint32_t chunk_left;     /* current staging chunk */
static uint8_t staged;                      /* chunks were taken */
static uint8_t rsp[8] __attribute__ ((aligned (32)));

static void stall(void) { CyU3PUsbStall(0, CyTrue, CyFalse); }

static void fail(uint8_t why)
{
    status = why; st = DFU_ST_ERROR; pend_len = 0;
    msg("! dfu: error %d (alt %d, %d blocks, %d bytes)", why, alt, n_blocks, n_bytes);
}

/* A request the state does not allow: stall and go to dfuERROR (DFU 1.1 section 6.1.2, errSTALLEDPKT). */
static CyBool_t refuse(void)
{
    stall();
    if (st != DFU_ST_ERROR) fail(DFU_ERR_STALLEDPKT);
    return CyTrue;
}

static void img_reset(void)
{
    img_state = IMG_HDR; img_wn = 0; img_sum = 0; img_words = 0; img_entry = 0;
    nsegs = 0; chunk = 0; chunk_left = 0;
    if (staged) dfu_hook_stage_release();
    staged = 0;
}

static void reset_download(void)
{
    pend_len = 0; session = 0; next_block = 0; n_blocks = n_bytes = n_discarded = 0; fpga_hash = 0;
    img_reset();
}

/* ---- alternate 1: firmware image ------------------------------------------------------------------------------ */

static int dest_ok(uint32_t a, uint32_t words)
{
    uint32_t bytes = words * 4u;
    if (a & 3u) return 0;
    if (words > (DFU_FW_DEST_TOP - DFU_SYSMEM_BASE) / 4u) return 0;
    if (a + bytes <= DFU_ITCM_TOP) return 1;
    return a >= DFU_SYSMEM_BASE && a + bytes <= DFU_FW_DEST_TOP && a + bytes >= a;
}

static int entry_ok(uint32_t a) { return !(a & 3u) && (a < DFU_ITCM_TOP || (a >= DFU_SYSMEM_BASE && a < DFU_FW_DEST_TOP)); }

/* one data word of the current record: into the staging chunk, extending the last segment or starting one */
static int img_store(uint32_t w)
{
    uint32_t dst = img_raddr + 4u * (img_rlen - img_left);
    if (chunk_left < 4) {
        uint32_t sz = 0;
        chunk = dfu_hook_stage_alloc(&sz);
        if (!chunk || sz < 4) { chunk_left = 0; return DFU_ERR_ADDRESS; }   /* image larger than the staging area */
        chunk_left = sz & ~3u; staged = 1;
    }
    if (nsegs == 0 || segs[nsegs - 1].dst + 4u * segs[nsegs - 1].words != dst
            || segs[nsegs - 1].src + 4u * segs[nsegs - 1].words != chunk) {
        if (nsegs == DFU_MAX_SEGS) return DFU_ERR_ADDRESS;
        segs[nsegs].dst = dst; segs[nsegs].src = chunk; segs[nsegs].words = 0;
        nsegs++;
    }
    chunk[0] = (uint8_t)w; chunk[1] = (uint8_t)(w >> 8); chunk[2] = (uint8_t)(w >> 16); chunk[3] = (uint8_t)(w >> 24);
    chunk += 4; chunk_left -= 4;
    segs[nsegs - 1].words++;
    return DFU_OK;
}

static uint8_t img_feed(const uint8_t *p, uint32_t n)
{
    while (n--) {
        uint32_t w;
        if (img_state == IMG_DONE) return DFU_ERR_FILE;     /* bytes after the checksum */
        img_word[img_wn++] = *p++;
        if (img_wn < 4) continue;
        img_wn = 0;
        w = img_word[0] | (img_word[1] << 8) | ((uint32_t)img_word[2] << 16) | ((uint32_t)img_word[3] << 24);
        switch (img_state) {
        case IMG_HDR:
            if (img_word[0] != 'C' || img_word[1] != 'Y' || (img_word[2] & 1) || img_word[3] != DFU_IMG_TYPE)
                return DFU_ERR_FILE;
            img_state = IMG_RLEN;
            break;
        case IMG_RLEN:
            img_rlen = w; img_state = IMG_RADDR;
            break;
        case IMG_RADDR:
            img_raddr = w;
            if (img_rlen == 0) {
                if (!entry_ok(w)) return DFU_ERR_ADDRESS;
                img_entry = w; img_state = IMG_SUM;
            } else {
                if (!dest_ok(w, img_rlen)) return DFU_ERR_ADDRESS;
                img_left = img_rlen; img_state = IMG_DATA;
            }
            break;
        case IMG_DATA: {
            uint8_t e = (uint8_t)img_store(w);
            if (e != DFU_OK) return e;
            img_sum += w; img_words++;
            if (--img_left == 0) img_state = IMG_RLEN;
            break;
        }
        case IMG_SUM:
            if (w != img_sum) return DFU_ERR_VERIFY;
            img_state = IMG_DONE;
            break;
        }
    }
    return DFU_OK;
}

void dfu_init(void) { st = DFU_ST_IDLE; status = DFU_OK; alt = 0; reset_download(); }

void dfu_usb_reset(void)
{
    /* A bus reset outside dfuIDLE abandons the download (an FPGA session simply times out in the configuration
     * thread; nothing else holds state). An error is kept until DFU_CLRSTATUS, as the spec's state table has it. */
    alt = 0;
    if (st != DFU_ST_ERROR) { st = DFU_ST_IDLE; status = DFU_OK; }
    reset_download();
}

void dfu_setintf(uint8_t intf, uint8_t a)
{
    if (intf != DFU_IF) return;
    if (st != DFU_ST_IDLE && st != DFU_ST_ERROR) msg("! dfu: alternate setting changed in state %d", st);
    alt = a < DFU_NUM_ALTS ? a : 0;
    if (st != DFU_ST_ERROR) { st = DFU_ST_IDLE; status = DFU_OK; }
    reset_download();
}

uint8_t dfu_state(void) { return st; }
int dfu_fw_segments(const dfu_seg_t **out) { if (out) *out = segs; return nsegs; }
uint8_t dfu_status(void) { return status; }

/* ---- alternate 0: FPGA bitstream ------------------------------------------------------------------------------ */

/* The B200 host's FPGA image hash (UHD b200_iface.cpp generate_hash: boost hash_combine over the file's bytes as signed
 * chars), which the vendor builds kept for the host (SET_FPGA_HASH / GET_FPGA_HASH). net3 computes it itself over the
 * download, padding included, so it equals the hash of the file the host sent. */
static uint32_t hash_bytes(uint32_t h, const uint8_t *p, uint32_t n)
{
    while (n--) h ^= (uint32_t)(int32_t)(int8_t)*p++ + 0x9e3779b9u + (h << 6) + (h >> 2);
    return h;
}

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
        msg("dfu: FPGA running (%d blocks, %d bytes, %d after DONE, hash %x)", n_blocks, n_bytes, n_discarded, fpga_hash);
        dfu_hook_fpga_loaded(1, fpga_hash, n_bytes);    /* alternate 0's name says which image runs */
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
        if (alt == DFU_ALT_FPGA) { dfu_hook_fpga_loaded(0, 0, 0); dfu_hook_fpga_begin(); session = 1; }
    } else if (wValue != next_block) {
        msg("! dfu: block %d, expected %d", wValue, next_block);
    }
    if (alt == DFU_ALT_FPGA) fpga_hash = hash_bytes(fpga_hash, buf, rd);
    next_block = wValue + 1;
    n_blocks++;
    pend_len = rd;
    st = DFU_ST_DNLOAD_SYNC;
    return CyTrue;
}

static uint8_t fw_sync(void)
{
    uint8_t e = img_feed(buf, pend_len);
    n_bytes += pend_len; pend_len = 0;
    if (e != DFU_OK) { fail(e); return st; }
    st = DFU_ST_DNLOAD_IDLE;
    return st;
}

/* Returns CyTrue when the manifestation (the jump) is to follow this status reply. */
static uint8_t fw_manifest(uint32_t *poll, CyBool_t *jump)
{
    *poll = 0;
    if (img_state != IMG_DONE) { fail(img_state == IMG_HDR && img_wn == 0 ? DFU_ERR_FILE : DFU_ERR_NOTDONE); return st; }
    msg("dfu: firmware image complete: %d words in %d pieces, entry 0x%x", img_words, nsegs, img_entry);
    *poll = DFU_POLL_FW_MANIFEST;
    *jump = CyTrue;
    st = DFU_ST_MANIFEST;
    return st;
}

static CyBool_t getstatus(uint16_t wLength)
{
    uint32_t poll = 0;
    uint8_t report = st;
    CyBool_t jump = CyFalse;
    if (wLength < 6) return refuse();
    if (st == DFU_ST_DNLOAD_SYNC) report = alt == DFU_ALT_FW ? fw_sync() : fpga_sync(&poll);
    else if (st == DFU_ST_MANIFEST_SYNC) report = alt == DFU_ALT_FW ? fw_manifest(&poll, &jump) : fpga_manifest(&poll);
    send_status(report, poll);
    if (jump) { staged = 0; dfu_hook_fw_manifest(segs, nsegs, img_entry); }   /* the chunks now belong to the copy */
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
         * so a host can always fall back to the ROM loader and a .hex. The reset follows the status stage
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
