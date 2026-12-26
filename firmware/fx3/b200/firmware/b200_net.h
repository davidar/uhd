//
// B200 "net" firmware: a CDC-NCM function on the ctrl pair (EP 0x04 / 0x88, PIB sockets 2 / 3) beside the
// unchanged B200 data pair. Design notes: ../NET_NOTES.md.
// Everything here is built only with B200_NET=1 (the makefile default); B200_NET=0 builds the vendor-only firmware
// (dma4) unchanged.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#ifndef _B200_NET_H
#define _B200_NET_H

#include "cyu3externcstart.h"
#include "cyu3types.h"
#include "cyu3usb.h"

/* Interface layout (NET_NOTES.md "USB layout"). A: if0 vendor = data pair 0x02 + 0x86, IAD + if1 CDC comm + if2 CDC data
 * (3 interfaces). B: if0..if2 byte-for-byte dma4's (if0 empty, if1 = 0x02, if2 = 0x86), IAD + if3 CDC comm + if4
 * CDC data (5 interfaces). */
#ifndef NET_LAYOUT_B
#define NET_LAYOUT_B                1
#endif
/* net3 (B200_NET3, needs B200_NET2): no vendor data pair at all. The configuration is the NCM function alone (IAD +
 * if0 CDC comm + if1 CDC data); the 0x02 / 0x86 endpoints and PIB sockets 0 / 1 are not set up. FPGA images that
 * still use the data pair (HostLink) cannot run on it. */
#ifndef B200_NET3
#define B200_NET3                   0
#endif
#if B200_NET3 && !B200_NET2
#error "B200_NET3 needs B200_NET2"
#endif
#if B200_NET3
#define NET_COMM_IF                 0
#define NET_DATA_IF                 1
#elif NET_LAYOUT_B
#define NET_COMM_IF                 3
#define NET_DATA_IF                 4
#else
#define NET_COMM_IF                 1
#define NET_DATA_IF                 2
#endif

#define NET_NOTIFY_ENDPOINT         0x83                        /* interrupt IN, CPU-fed */
#define NET_NOTIFY_SOCKET           CY_U3P_UIB_SOCKET_CONS_3
#define NET_MAC_STRING_INDEX        4                           /* iMACAddress */
#define NET_FW_STRING_INDEX         6                           /* net3: iConfiguration, the firmware's identity (5: DFU) */
/* iMACAddress value: 12 hex digits, one character each (make NET_MAC_ADDR=...). The default is a locally
 * administered unicast address; give each board its own when several share a host. */
#ifndef NET_MAC_CHARS
#define NET_MAC_CHARS               '0', '2', 'B', '2', '1', '0', '0', '0', '0', '0', '0', '1'
#endif

/* NTB parameters (GET_NTB_PARAMETERS) */
#define NET_NTB_IN_MAX              16384
#define NET_NDP_DIVISOR             4
#define NET_NDP_REMAINDER           2
#define NET_NDP_ALIGN               4
#define NET_NTB_OUT_MAX_DGRAMS      1

/* net2 (NET_NOTES.md "DMA heap"): for FPGA images that carry everything on the NCM pair, so the DMA heap goes to
 * NCM and the data pair keeps the minimum. B200_NET2=0 builds the first net firmware unchanged. */
#ifndef B200_NET2
#define B200_NET2                   0
#endif

/* wMaxSegmentSize (Ethernet functional descriptor; also the GET_MAX_DATAGRAM_SIZE answer and the SET clamp). Linux
 * cdc_ncm clamps it to [1514, 8192] and keeps the netdev MTU at min(1500, wMaxSegmentSize - 14): a larger value only
 * raises max_mtu (the host can then set an MTU up to wMaxSegmentSize - 14). make NET_MAX_SEGMENT=8192 builds that. */
#ifndef NET_MAX_SEGMENT
#define NET_MAX_SEGMENT             1514
#endif
#if NET_MAX_SEGMENT < 1514 || NET_MAX_SEGMENT > 8192
#error "NET_MAX_SEGMENT: cdc_ncm uses 1514..8192"
#endif

/* dwNtbOutMaxSize: one datagram per OUT NTB (wNtbOutMaxDatagrams 1, so the FPGA parses one buffer as one frame),
 * so the NTB only has to hold the largest datagram: NTH16 12 + NDP16 with one entry and the terminator 16 + alignment
 * pads (payload remainder, NDP alignment, at most 3 each). 2048 (USB_CDC_NCM_NTB_MIN_OUT_SIZE) holds a 1514-byte
 * frame; a larger segment rounds up to a 1 KiB multiple (SuperSpeed packets), e.g. 8192 -> 9216. The FPGA's NTB
 * parser must accept NTBs and frames of the size chosen here. */
#define NET_NTB_OUT_NEED            (NET_MAX_SEGMENT + 12 + 16 + 3 + 3)
#ifndef NET_NTB_OUT_MAX                                         /* literal values: the build id string carries them */
#if NET_NTB_OUT_NEED <= 2048
#define NET_NTB_OUT_MAX             2048
#elif NET_NTB_OUT_NEED <= 3072
#define NET_NTB_OUT_MAX             3072
#elif NET_NTB_OUT_NEED <= 4096
#define NET_NTB_OUT_MAX             4096
#elif NET_NTB_OUT_NEED <= 5120
#define NET_NTB_OUT_MAX             5120
#elif NET_NTB_OUT_NEED <= 6144
#define NET_NTB_OUT_MAX             6144
#elif NET_NTB_OUT_NEED <= 7168
#define NET_NTB_OUT_MAX             7168
#elif NET_NTB_OUT_NEED <= 8192
#define NET_NTB_OUT_MAX             8192
#else
#define NET_NTB_OUT_MAX             9216
#endif
#endif
#if NET_NTB_OUT_MAX < 2048 || NET_NTB_OUT_MAX > 32768 || (NET_NTB_OUT_MAX % 1024) || NET_NTB_OUT_MAX < NET_NTB_OUT_NEED
#error "NET_NTB_OUT_MAX: 2048..32768, a 1 KiB multiple, >= the largest one-datagram NTB"
#endif

/* DMA (NET_NOTES.md "DMA heap": 176 KiB heap). The NCM OUT buffer is one NTB (dwNtbOutMaxSize); the NCM IN buffer
 * is one IN NTB (16 KiB, the FPGA's GPIF block). The data pair keeps 16 KiB buffers (an FPGA image may still write
 * 16 KiB blocks on the data thread); net2 only lowers their count. */
#define NET_IN_BUF_SIZE             16384
#define NET_OUT_BUF_SIZE            NET_NTB_OUT_MAX
#define NET_DATA_BUF_SIZE           16384
#if B200_NET2
#ifndef NET_IN_BUF_COUNT
#define NET_IN_BUF_COUNT            4
#endif
#ifndef NET_OUT_BUF_COUNT
#define NET_OUT_BUF_COUNT           4
#endif
#ifndef NET2_DATA_BUFS
#define NET2_DATA_BUFS              1                           /* per direction: the AUTO minimum */
#endif
#if B200_NET3
#define NET_DATA_BUFS               0                           /* no data pair */
#else
#define NET_DATA_BUFS               NET2_DATA_BUFS
#endif
#else
#define NET_IN_BUF_COUNT            2
#define NET_OUT_BUF_COUNT           2
#define NET_DATA_BUFS               4                           /* g_config.dma_buffer_count (b200_main.c) */
#endif

/* Heap budget, checked at compile time (cyfxtx.c: 0x2C000 bytes, line 0 never handed out; every size here is a
 * multiple of the 32-byte line): SDK EP0 2 x 512, data pair, notification 2 x 64, NCM IN, NCM OUT. */
#define NET_HEAP_USABLE             (0x2C000L - 32)
#define NET_HEAP_EP0                1024L
#define NET_HEAP_DATA_PAIR          (2L * NET_DATA_BUFS * NET_DATA_BUF_SIZE)
#define NET_HEAP_NOTIFY             128L
#define NET_HEAP_NCM                (NET_IN_BUF_COUNT * NET_IN_BUF_SIZE * 1L + NET_OUT_BUF_COUNT * NET_OUT_BUF_SIZE * 1L)
#define NET_HEAP_TOTAL              (NET_HEAP_EP0 + NET_HEAP_DATA_PAIR + NET_HEAP_NOTIFY + NET_HEAP_NCM)
#if NET_HEAP_TOTAL > NET_HEAP_USABLE
#error "DMA heap budget exceeded (NET_NOTES.md \"DMA heap\")"
#endif

/* B200_VREQ_GET_NET_INFO reply (little-endian, NET_INFO_LEN bytes; NET_NOTES.md "GET_NET_INFO"). Version 2 appended
 * bytes 48..63, version 3 appends 64..79 (build identity); earlier bytes keep their meanings, so a host asking 48 or
 * 64 bytes parses what it always did. */
#define NET_INFO_MAGIC              0x544E474Du                 /* "MGNT" in memory order */
#if B200_NET2
#define NET_INFO_VERSION            3
#define NET_INFO_LEN                80
#else
#define NET_INFO_VERSION            1
#define NET_INFO_LEN                48
#endif
#define NET_FEATURE_NCM             (1u << 0)                   /* CDC-NCM function on the ctrl pair */
#define NET_FEATURE_LAYOUT_B        (1u << 1)                   /* interfaces 3+4 (else 1+2) */
#define NET_FEATURE_NET2            (1u << 2)                   /* net2: NCM-first DMA heap, bytes 48..63 present */
#define NET_FEATURE_BUILD_INFO      (1u << 3)                   /* bytes 64..79: build id, release, flags */
#define NET_FEATURE_NO_DATA_PAIR    (1u << 5)                   /* net3: no vendor data pair (bit 4: OUT NTB bundling) */
#define NET_FEATURE_DFU_FPGA_NAME   (1u << 6)                   /* net3: DFU alternate 0 names the running bitstream */
#define NET_FEATURE_DFU_FPGA_SHA256 (1u << 7)                   /* net3: ... by its SHA-256 prefix ("sha256=") */
#define NET_GENERATION              (B200_NET2 ? 2 : 1)         /* NET_INFO [48] on net2 (the DMA heap generation) */

/* Build identity (NET_INFO [64..79], version 3). The build passes NET_BUILD_ID (the firmware tree's git commit, first
 * 8 hex digits), NET_BUILD_DATE (YYYYMMDD) and NET_BUILD_DIRTY (tracked changes at build time); a plain `make` leaves
 * them 0 and the host then treats the build as unidentified. NET_FW_RELEASE: [15:8] major, [7:0] minor of the
 * firmware release (net2 0x0200, 2.1 0x0201, 2.2 0x0202: none of those report it; this release 0x0203). */
#ifndef NET_BUILD_ID
#define NET_BUILD_ID                0u
#endif
#ifndef NET_BUILD_DATE
#define NET_BUILD_DATE              0u
#endif
#ifndef NET_BUILD_DIRTY
#define NET_BUILD_DIRTY             0
#endif
#if B200_NET3
#define NET_FW_RELEASE              0x0300u
#define NET_FW_RELEASE_STR          "3.0"
#else
#define NET_FW_RELEASE              0x0203u
#define NET_FW_RELEASE_STR          "2.3"
#endif
#define NET_FWF_NO_SB               (1u << 0)                   /* settings-bus thread compiled out (2.1 on) */
#define NET_FWF_WDT_TIMER           (1u << 1)                   /* watchdog also cleared from an RTOS timer (2.2 on) */
#define NET_FWF_ID_SET              (1u << 2)                   /* NET_BUILD_ID was injected (else [64] is 0) */
#define NET_FWF_DIRTY               (1u << 3)                   /* the tree had uncommitted tracked changes */
#define NET_FW_FLAGS                (NET_FWF_NO_SB | NET_FWF_WDT_TIMER | (NET_BUILD_ID ? NET_FWF_ID_SET : 0) \
                                     | (NET_BUILD_DIRTY ? NET_FWF_DIRTY : 0))

/* carrier drop reasons (NET_INFO last_drop) */
enum {
    NET_DROP_NONE = 0, NET_DROP_HOST = 1, NET_DROP_FPGA_LOAD = 2, NET_DROP_GPIF_RESET = 3, NET_DROP_USB = 4,
    NET_DROP_REINIT = 5
};

void net_init(void);
extern uint8_t net_usb2_dev_desc[], net_usb3_dev_desc[];   /* dma4's with class EF/02/01; VID/PID patched like dma4's */
const uint8_t *net_dev_qual_desc(void);
void net_set_descriptors(void);
void net_usb_reset(void);                       /* SETCONF / bus reset / disconnect: the host forgets alt settings */
void net_fw_start(CyU3PUSBSpeed_t speed);       /* end of b200_fw_start: the notification endpoint and channel */
void net_fw_stop(void);                         /* b200_fw_stop: tear everything NCM down */
void net_gpif_reset(void);                      /* reset_gpif: carrier off, NCM channels reset (OUT held) */
void net_carrier_drop(uint8_t reason);
void net_setintf(uint8_t intf, uint8_t alt);
CyBool_t net_clear_halt(uint16_t ep);           /* CyTrue if ep is an NCM endpoint (handled, setup acked) */
CyBool_t net_class_request(uint8_t bRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex,
                           uint16_t wLength);   /* CyTrue if handled (answered or stalled) */
#if B200_NET3
void net_fpga_state(int running);              /* net3: the carrier follows the FPGA (on once it runs, off at a load) */
void net_dfu_fpga_loaded(int running, uint32_t hash, uint32_t bytes);   /* net3: DFU alternate 0's name (dfu_hook_fpga_loaded) */
void net_hook_function_reset(void);             /* net3, implemented by b200_main.c: the data interface went to alternate
                                                 * 0 (NCM function reset): restart GPIF if an FPGA runs */
#else
CyBool_t net_vreq(uint8_t bRequest, uint16_t wValue, uint16_t wIndex, uint16_t wLength, uint8_t fx3_state);
#endif
void net_tick(void);                            /* thread_main_app, every CHECK_POWER_STATE_SLEEP_TIME */
#if B200_NET2
void net_note_data_pair(uint16_t count, uint16_t size);  /* b200_fw_start: what the data pair got (NET_INFO [49], [60]) */
/* The image string "<tag> seg=... ntbout=... ncmin=... ncmout=... data=... sb=0 wdt=timer rel=M.m id=xxxxxxxx" is in the
 * image for hex tools; the tag is a build option (make NET_IMAGE_TAG=...) so a host project can name its builds. */
#ifndef NET_IMAGE_TAG
#define NET_IMAGE_TAG               "b200-net2"
#endif
extern const char net_build_id[];
#endif

#include "cyu3externcend.h"

#endif /* _B200_NET_H */
