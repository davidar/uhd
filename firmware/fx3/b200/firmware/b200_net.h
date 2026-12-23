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
#if NET_LAYOUT_B
#define NET_COMM_IF                 3
#define NET_DATA_IF                 4
#else
#define NET_COMM_IF                 1
#define NET_DATA_IF                 2
#endif

#define NET_NOTIFY_ENDPOINT         0x83                        /* interrupt IN, CPU-fed */
#define NET_NOTIFY_SOCKET           CY_U3P_UIB_SOCKET_CONS_3
#define NET_MAC_STRING_INDEX        4                           /* iMACAddress */
/* iMACAddress value: 12 hex digits, one character each (make NET_MAC_ADDR=...). The default is a locally
 * administered unicast address; give each board its own when several share a host. */
#ifndef NET_MAC_CHARS
#define NET_MAC_CHARS               '0', '2', 'B', '2', '1', '0', '0', '0', '0', '0', '0', '1'
#endif

/* NTB parameters (GET_NTB_PARAMETERS) */
#define NET_NTB_IN_MAX              16384
#define NET_NTB_OUT_MAX             2048
#define NET_NDP_DIVISOR             4
#define NET_NDP_REMAINDER           2
#define NET_NDP_ALIGN               4
#define NET_NTB_OUT_MAX_DGRAMS      1
#define NET_MAX_SEGMENT             1514

/* DMA (NET_NOTES.md "DMA heap": 176 KiB heap, of which the data pair takes 128 KiB) */
#define NET_IN_BUF_SIZE             16384
#define NET_IN_BUF_COUNT            2
#define NET_OUT_BUF_SIZE            2048
#define NET_OUT_BUF_COUNT           2

/* B200_VREQ_GET_NET_INFO reply (little-endian, NET_INFO_LEN bytes; NET_NOTES.md "GET_NET_INFO") */
#define NET_INFO_MAGIC              0x544E474Du                 /* "MGNT" in memory order */
#define NET_INFO_VERSION            1
#define NET_INFO_LEN                48
#define NET_FEATURE_NCM             (1u << 0)                   /* CDC-NCM function on the ctrl pair */
#define NET_FEATURE_LAYOUT_B        (1u << 1)                   /* interfaces 3+4 (else 1+2) */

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
CyBool_t net_vreq(uint8_t bRequest, uint16_t wValue, uint16_t wIndex, uint16_t wLength, uint8_t fx3_state);
void net_tick(void);                            /* thread_main_app, every CHECK_POWER_STATE_SLEEP_TIME */

#include "cyu3externcend.h"

#endif /* _B200_NET_H */
