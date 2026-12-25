//
// B200 net3 firmware: a USB DFU 1.1 interface (Device Firmware Upgrade class, bInterfaceProtocol 2 = DFU mode)
// beside the CDC-NCM function, in place of the B200 vendor requests. Alternate setting 0 loads an FPGA bitstream
// through the FPGA's slave serial configuration port; alternate setting 1 replaces the FX3 firmware itself (a Cypress
// boot image received into RAM, manifestation = copy into place and a warm reset into it). Design notes:
// ../NET_NOTES.md "DFU".
//
// b200_dfu.c holds the DFU state machine and touches the hardware only through the dfu_hook_* functions below,
// which b200_main.c implements (net-test/test_dfu_logic.c replaces them with a model).
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#ifndef _B200_DFU_H
#define _B200_DFU_H

#include "cyu3externcstart.h"
#include "cyu3types.h"

#define DFU_IF                      2           /* after the NCM function's if0 / if1 */
#define DFU_ALT_FPGA                0
#define DFU_ALT_FW                  1
#define DFU_NUM_ALTS                2
/* iInterface of each alternate (string descriptors set up by b200_net.c): what `dfu-util -l` prints as name="..." */
#define DFU_STR_FPGA                5
#define DFU_STR_FW                  6

/* wTransferSize: the largest DNLOAD data stage. One EP0 read of this size (CyU3PUsbGetEP0Data takes multi-packet
 * data stages); the bitstream goes to the SPI port in pieces of this size. */
#ifndef DFU_XFER_SIZE
#define DFU_XFER_SIZE               4096
#endif
#if DFU_XFER_SIZE < 64 || DFU_XFER_SIZE > 4096 || (DFU_XFER_SIZE % 64)
#error "DFU_XFER_SIZE: 64..4096, a multiple of 64"
#endif

/* DFU 1.1 class requests (section 3) */
#define DFU_DETACH                  0
#define DFU_DNLOAD                  1
#define DFU_UPLOAD                  2
#define DFU_GETSTATUS               3
#define DFU_CLRSTATUS               4
#define DFU_GETSTATE                5
#define DFU_ABORT                   6

/* states (section 6.1.2) */
enum {
    DFU_ST_APP_IDLE = 0, DFU_ST_APP_DETACH = 1, DFU_ST_IDLE = 2, DFU_ST_DNLOAD_SYNC = 3, DFU_ST_DNBUSY = 4,
    DFU_ST_DNLOAD_IDLE = 5, DFU_ST_MANIFEST_SYNC = 6, DFU_ST_MANIFEST = 7, DFU_ST_MANIFEST_WAIT_RESET = 8,
    DFU_ST_UPLOAD_IDLE = 9, DFU_ST_ERROR = 10
};

/* bStatus (section 6.1.2) */
enum {
    DFU_OK = 0x00, DFU_ERR_TARGET = 0x01, DFU_ERR_FILE = 0x02, DFU_ERR_WRITE = 0x03, DFU_ERR_ERASE = 0x04,
    DFU_ERR_CHECK_ERASED = 0x05, DFU_ERR_PROG = 0x06, DFU_ERR_VERIFY = 0x07, DFU_ERR_ADDRESS = 0x08,
    DFU_ERR_NOTDONE = 0x09, DFU_ERR_FIRMWARE = 0x0A, DFU_ERR_VENDOR = 0x0B, DFU_ERR_USBR = 0x0C, DFU_ERR_POR = 0x0D,
    DFU_ERR_UNKNOWN = 0x0E, DFU_ERR_STALLEDPKT = 0x0F
};

/* bwPollTimeout values (ms) the device asks for */
#define DFU_POLL_FPGA_WAIT          20          /* PROGRAM_B pulse and INIT_B not yet done */
#define DFU_POLL_FPGA_MANIFEST      100         /* waiting for DONE, then the GPIF start */
#define DFU_POLL_FW_MANIFEST        500         /* firmware: the device leaves the bus within this time */

/* DFU functional descriptor bmAttributes: bitCanDnload, bitManifestationTolerant (the FPGA alternate returns to
 * dfuIDLE after manifestation). No upload, no detach (the interface is always in DFU mode). */
#define DFU_ATTRIBUTES              0x0D        /* bitCanDnload | bitManifestationTolerant | bitWillDetach */
#define DFU_DETACH_TIMEOUT          1000        /* ms; DFU_DETACH resets into the boot ROM well within this */

/* What the FPGA configuration thread reports (dfu_hook_fpga_poll) */
enum {
    DFU_FPGA_WAIT = 0,      /* the session asked for has not reached "accepting data" yet */
    DFU_FPGA_ACCEPT = 1,    /* PROGRAM_B pulsed, INIT_B high: bitstream words go to the SPI port */
    DFU_FPGA_DONE = 2,      /* DONE went high; bringing GPIF up (later words are discarded) */
    DFU_FPGA_RUNNING = 3,   /* GPIF running: manifestation complete */
    DFU_FPGA_FAILED = 4     /* the session ended without DONE: dfu_hook_fpga_fail() says why (a DFU_ERR_*) */
};

/* Alternate 1: the FX3 firmware image, in the Cypress boot image format the FX3 boot ROM reads from I2C / SPI
 * (elf2img output, or the same records made from the Intel HEX): "CY", bImageCTL (bit 0 clear: code), bImageType
 * 0xB0, then records { u32 length in words, u32 address, data } and a last record { 0, entry address } followed by
 * the u32 sum of all data words. Records may only land in the I-TCM or in system RAM below DFU_FW_DEST_TOP (the
 * staging area, the stub and the buffer heap live above it). */
#define DFU_IMG_TYPE                0xB0
#define DFU_ITCM_TOP                0x00004000u
#define DFU_SYSMEM_BASE             0x40000000u
#define DFU_FW_DEST_TOP             0x40040000u
#ifndef DFU_MAX_SEGS
#define DFU_MAX_SEGS                256         /* staged pieces: records split at staging chunk boundaries */
#endif
typedef struct { uint32_t dst; const uint8_t *src; uint32_t words; } dfu_seg_t;   /* 12 bytes on the FX3 */

void dfu_init(void);
void dfu_usb_reset(void);                       /* bus reset / SET_CONFIGURATION: alt 0, an open download is abandoned */
void dfu_setintf(uint8_t intf, uint8_t alt);
CyBool_t dfu_class_request(uint8_t bRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex,
                           uint16_t wLength);   /* CyTrue if wIndex is the DFU interface (answered or stalled) */
uint8_t dfu_state(void);
uint8_t dfu_status(void);
int dfu_fw_segments(const dfu_seg_t **out);    /* the staged firmware image (tests) */

/* implemented by the firmware (b200_main.c) */
void dfu_hook_fpga_begin(void);                 /* start a new configuration session (carrier off, PROGRAM_B ...) */
int dfu_hook_fpga_poll(void);                   /* DFU_FPGA_* for the session last begun */
uint8_t dfu_hook_fpga_fail(void);               /* DFU_ERR_* why that session failed */
int dfu_hook_fpga_write(const uint8_t *buf, uint16_t len);     /* 0 ok, else the SPI write failed */
uint8_t *dfu_hook_stage_alloc(uint32_t *size);  /* next staging chunk (word aligned, *size a multiple of 4), or NULL */
void dfu_hook_stage_release(void);              /* the download ended without a jump: give the chunks back */
void dfu_hook_fpga_loaded(int running, uint32_t hash, uint32_t bytes);   /* running 1: the image whose SHA-256 starts `hash`
                                                 * (bytes long) runs; 0: a download began, nothing is known */
void dfu_hook_reset_to_rom(void);              /* reset the chip into the boot ROM, after this request's status
                                                 * stage; returns at once */
void dfu_hook_fw_manifest(const dfu_seg_t *segs, int n, uint32_t entry);   /* copy + warm reset, after this
                                                                             * request's status stage; no return */

#include "cyu3externcend.h"

#endif /* _B200_DFU_H */
