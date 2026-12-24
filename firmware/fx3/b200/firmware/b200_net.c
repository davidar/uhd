//
// B200 "net" firmware: CDC-NCM on the ctrl pair (EP 0x04 OUT -> PIB socket 2, PIB socket 3 -> EP 0x88 IN), AUTO
// DMA both ways: NTBs are made and parsed by the FPGA, the FX3 CPU only serves descriptors, class requests and the
// interrupt notification endpoint. The data pair (0x02 / 0x86, PIB 0 / 1) and every dma4 vendor request are not
// touched by this file. Design notes: ../NET_NOTES.md.
//
// Threads: every function that touches NCM DMA channels or NCM state takes net_lock. Callers are the USB driver
// thread (setup and event callbacks: SETCONF, SET_INTERFACE, CLEAR_FEATURE, vendor and class requests, reset_gpif),
// the re-enum thread (b200_fw_stop / b200_fw_start on a DMA re-init) and the main thread (net_tick).
//
// Carrier (NET_NOTES.md "Carrier gating"): NETWORK_CONNECTION is "disconnected" until the host sends
// B200_VREQ_SET_NET_CARRIER(1) with the FPGA running; any FPGA load, GPIF reset, USB reset / SET_CONFIGURATION or
// DMA re-init drops it again. While the carrier is off the NCM OUT channel is held (never SetXfer'd, so EP 0x04
// NAKs and nothing reaches PIB socket 2), and every drop discards what the OUT and IN channels hold.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#include "cyu3system.h"
#include "cyu3os.h"
#include "cyu3dma.h"
#include "cyu3error.h"
#include "cyu3usb.h"
#include "cyu3usbconst.h"
#include "cyu3utils.h"

#include "b200_const.h"
#include "b200_net.h"

extern void msg(const char* str, ...);

#define LO(x) ((uint8_t)((x) & 0xFF))
#define HI(x) ((uint8_t)(((x) >> 8) & 0xFF))

/* ---- descriptors ---------------------------------------------------------------------------------------------- */

/* Device descriptors: dma4's (common_descriptors.c) except bDeviceClass/SubClass/Protocol = EF/02/01 (IAD
 * composite). dma4's 0xFF (vendor) would stop Linux binding cdc_ncm at all: usb_match_one_id_intf() ignores the
 * interface class of a vendor-class device unless the ID entry names the VID (drivers/usb/core/driver.c), and
 * cdc_ncm's generic entry does not. VID/PID are filled in at run time from the EEPROM exactly as dma4 does. */
uint8_t net_usb2_dev_desc[] __attribute__ ((aligned (32))) =
{
    0x12, CY_U3P_USB_DEVICE_DESCR, 0x10, 0x02,
    0xEF, 0x02, 0x01,                   /* Miscellaneous / Common / Interface Association */
    0x40,
    0xB4, 0x04, 0xF0, 0x00,             /* VID / PID: replaced from the EEPROM in b200_usb_init */
    0x00, 0x00,
    0x01, 0x02, 0x03,
    0x01
};

uint8_t net_usb3_dev_desc[] __attribute__ ((aligned (32))) =
{
    0x12, CY_U3P_USB_DEVICE_DESCR, 0x00, 0x03,
    0xEF, 0x02, 0x01,
    0x09,
    0xB4, 0x04, 0xF0, 0x00,
    0x00, 0x00,
    0x01, 0x02, 0x03,
    0x01
};

const uint8_t net_dev_qual_desc_[] __attribute__ ((aligned (32))) =
{
    0x0A, CY_U3P_USB_DEVQUAL_DESCR, 0x00, 0x02, 0xEF, 0x02, 0x01, 0x40, 0x01, 0x00
};

/* The vendor interfaces carrying the data pair. Endpoint and companion bytes are dma4's (b200_usb_descriptors.c):
 * SS 1024 bytes, burst USB3_PACKETS_PER_BURST; HS 512; FS 64. */
#define EP_SS(ep)   0x07, CY_U3P_USB_ENDPNT_DESCR, (ep), CY_U3P_USB_EP_BULK, 0x00, 0x04, 0x00, \
                    0x06, CY_U3P_SS_EP_COMPN_DESCR, (USB3_PACKETS_PER_BURST - 1), 0x00, 0x00, 0x00
#define EP_HS(ep)   0x07, CY_U3P_USB_ENDPNT_DESCR, (ep), CY_U3P_USB_EP_BULK, 0x00, 0x02, 0x00
#define EP_FS(ep)   0x07, CY_U3P_USB_ENDPNT_DESCR, (ep), CY_U3P_USB_EP_BULK, 0x40, 0x00, 0x00
#define VENDOR_IF(num, neps)  0x09, CY_U3P_USB_INTRFC_DESCR, (num), 0x00, (neps), 0xFF, 0x00, 0x00, 0x02

#if NET_LAYOUT_B
/* if0 (no endpoints), if1 (0x02), if2 (0x86): dma4's first three interfaces byte for byte */
#define VENDOR_PART(EP)  VENDOR_IF(0, 0), VENDOR_IF(1, 1), EP(DATA_ENDPOINT_PRODUCER), \
                         VENDOR_IF(2, 1), EP(DATA_ENDPOINT_CONSUMER)
#define VENDOR_LEN_SS    (9 + 9 + 13 + 9 + 13)
#define VENDOR_LEN_HS    (9 + 9 + 7 + 9 + 7)
#define NUM_IFS          5
#else
/* if0: the data pair */
#define VENDOR_PART(EP)  VENDOR_IF(0, 2), EP(DATA_ENDPOINT_PRODUCER), EP(DATA_ENDPOINT_CONSUMER)
#define VENDOR_LEN_SS    (9 + 13 + 13)
#define VENDOR_LEN_HS    (9 + 7 + 7)
#define NUM_IFS          3
#endif

/* CDC-NCM function (CDC 1.2 / NCM 1.0), in the shape Linux cdc_ncm binds to */
#define NCM_IAD          0x08, 0x0B /* INTERFACE ASSOCIATION */, NET_COMM_IF, 0x02, 0x02, 0x0D, 0x00, 0x00
#define NCM_COMM_IFD     0x09, CY_U3P_USB_INTRFC_DESCR, NET_COMM_IF, 0x00, 0x01, 0x02, 0x0D, 0x00, 0x00
#define NCM_FUNCTIONAL                                                                                    \
    0x05, 0x24, 0x00, 0x10, 0x01,                       /* CDC Header, bcdCDC 1.10 */                     \
    0x05, 0x24, 0x06, NET_COMM_IF, NET_DATA_IF,         /* Union: control, subordinate */                 \
    0x0D, 0x24, 0x0F, NET_MAC_STRING_INDEX,             /* Ethernet Networking, iMACAddress */            \
    0x00, 0x00, 0x00, 0x00,                             /* bmEthernetStatistics: none */                  \
    LO(NET_MAX_SEGMENT), HI(NET_MAX_SEGMENT),           /* wMaxSegmentSize */                             \
    0x00, 0x00,                                         /* wNumberMCFilters */                            \
    0x00,                                               /* bNumberPowerFilters */                         \
    0x06, 0x24, 0x1A, 0x00, 0x01,                       /* NCM, bcdNcmVersion 1.00 */                     \
    0x09                                                /* bmNetworkCapabilities: SetEthernetPacketFilter, \
                                                           Get/SetMaxDatagramSize */
#define NCM_FUNCTIONAL_LEN  (5 + 5 + 13 + 6)
#define NCM_NOTIFY_EP(interval)  0x07, CY_U3P_USB_ENDPNT_DESCR, NET_NOTIFY_ENDPOINT, CY_U3P_USB_EP_INTR, 0x10, 0x00, (interval)
#define NCM_NOTIFY_COMP          0x06, CY_U3P_SS_EP_COMPN_DESCR, 0x00, 0x00, 0x10, 0x00     /* 16 bytes / interval */
#define NCM_DATA_IFDS                                                                                     \
    0x09, CY_U3P_USB_INTRFC_DESCR, NET_DATA_IF, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00,   /* alt 0: none */  \
    0x09, CY_U3P_USB_INTRFC_DESCR, NET_DATA_IF, 0x01, 0x02, 0x0A, 0x00, 0x01, 0x00    /* alt 1: bulk */

#define CFG_LEN_SS  (9 + VENDOR_LEN_SS + 8 + 9 + NCM_FUNCTIONAL_LEN + 7 + 6 + 9 + 9 + 13 + 13)
#define CFG_LEN_HS  (9 + VENDOR_LEN_HS + 8 + 9 + NCM_FUNCTIONAL_LEN + 7 + 9 + 9 + 7 + 7)
/* dma4's configuration header: 0x80 (bus powered), bMaxPower 1 */
#define CFG_HDR(len)  0x09, CY_U3P_USB_CONFIG_DESCR, LO(len), HI(len), NUM_IFS, 0x01, 0x00, 0x80, 0x01

const uint8_t net_usb_ss_config_desc[] __attribute__ ((aligned (32))) =
{
    CFG_HDR(CFG_LEN_SS),
    VENDOR_PART(EP_SS),
    NCM_IAD, NCM_COMM_IFD, NCM_FUNCTIONAL,
    NCM_NOTIFY_EP(0x08), NCM_NOTIFY_COMP,               /* 2^(8-1) x 125 us = 16 ms */
    NCM_DATA_IFDS,
    EP_SS(CTRL_ENDPOINT_PRODUCER),                      /* 0x04 OUT: burst as dma4's ctrl pair */
    EP_SS(CTRL_ENDPOINT_CONSUMER)                       /* 0x88 IN */
};

const uint8_t net_usb_hs_config_desc[] __attribute__ ((aligned (32))) =
{
    CFG_HDR(CFG_LEN_HS),
    VENDOR_PART(EP_HS),
    NCM_IAD, NCM_COMM_IFD, NCM_FUNCTIONAL,
    NCM_NOTIFY_EP(0x08),                                /* 16 ms */
    NCM_DATA_IFDS,
    EP_HS(CTRL_ENDPOINT_PRODUCER),
    EP_HS(CTRL_ENDPOINT_CONSUMER)
};

const uint8_t net_usb_fs_config_desc[] __attribute__ ((aligned (32))) =
{
    CFG_HDR(CFG_LEN_HS),
    VENDOR_PART(EP_FS),
    NCM_IAD, NCM_COMM_IFD, NCM_FUNCTIONAL,
    NCM_NOTIFY_EP(0x10),                                /* 16 ms (frames) */
    NCM_DATA_IFDS,
    EP_FS(CTRL_ENDPOINT_PRODUCER),
    EP_FS(CTRL_ENDPOINT_CONSUMER)
};

/* iMACAddress: the MAC Linux gives the host's network interface (usbnet_get_ethernet_addr), NET_MAC_CHARS in UTF-16LE */
#define S(c) (c), 0x00
#define MAC_UTF16_(a, b, c, d, e, f, g, h, i, j, k, l) \
    S(a), S(b), S(c), S(d), S(e), S(f), S(g), S(h), S(i), S(j), S(k), S(l)
#define MAC_UTF16(chars) MAC_UTF16_(chars)
const uint8_t net_mac_string_desc[] __attribute__ ((aligned (32))) =
{
    2 + 2 * 12, CY_U3P_USB_STRING_DESCR, MAC_UTF16(NET_MAC_CHARS)
};

/* keeps the arrays above cache-line separated from whatever follows (as the SDK examples do) */
const uint8_t net_dscr_align_buffer[32] __attribute__ ((aligned (32))) = {0};

typedef char net_check_ss_len[(sizeof(net_usb_ss_config_desc) == CFG_LEN_SS) ? 1 : -1];
typedef char net_check_hs_len[(sizeof(net_usb_hs_config_desc) == CFG_LEN_HS) ? 1 : -1];
typedef char net_check_fs_len[(sizeof(net_usb_fs_config_desc) == CFG_LEN_HS) ? 1 : -1];

/* ---- state ---------------------------------------------------------------------------------------------------- */

static CyU3PMutex net_lock;
static CyU3PDmaChannel ncm_out_ch, ncm_in_ch, ncm_notif_ch;
static uint8_t notif_up;            /* notification endpoint + channel exist (configured) */
static uint8_t data_up;             /* 0x04 / 0x88 enabled, channels created (alt 1) */
static uint8_t out_armed;           /* OUT channel running (carrier on) */
static uint8_t ncm_alt;             /* data interface alternate setting as the host last set it */
static uint8_t carrier_en;          /* host enabled the carrier and nothing dropped it since */
static uint8_t last_drop;
static uint8_t insize_bad;          /* host set an NTB input size other than NET_NTB_IN_MAX: carrier refused */
static uint8_t in_bufs, out_bufs;
static uint16_t ep_pkt, ep_burst;
static uint32_t host_in_size = NET_NTB_IN_MAX;
static uint16_t host_max_dgram = NET_MAX_SEGMENT;
static uint16_t pkt_filter;
static uint32_t n_enables, n_drops, n_setintf, n_clear_halt, n_alloc_fail, n_notify, n_dma_err;
static uint8_t tick_div;
static uint8_t net_ep0[64] __attribute__ ((aligned (32)));

#define LOCK_NET()      CyU3PMutexGet(&net_lock, CYU3P_WAIT_FOREVER)
#define UNLOCK_NET()    CyU3PMutexPut(&net_lock)

static void put16(uint8_t *p, uint16_t v) { p[0] = LO(v); p[1] = HI(v); }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static uint32_t get32(const uint8_t *p) { return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static void chk(CyU3PReturnStatus_t s) { if (s != CY_U3P_SUCCESS) n_dma_err++; }
static CyBool_t net_stats_vreq(uint16_t wValue, uint16_t wLength);

#if B200_NET2
/* In the image's read-only data: host tools tell a net2 hex from a net hex without loading it (the running firmware
 * answers the same question with NET_INFO [8] bit 2 / [48]). */
#define NET_STR_(x) #x
#define NET_STR(x)  NET_STR_(x)
const char net_build_id[] __attribute__ ((used, aligned (4))) =
    "b200-net2 seg=" NET_STR(NET_MAX_SEGMENT) " ntbout=" NET_STR(NET_NTB_OUT_MAX) " ncmin=" NET_STR(NET_IN_BUF_COUNT)
    " ncmout=" NET_STR(NET_OUT_BUF_COUNT) " data=" NET_STR(NET2_DATA_BUFS) " sb=0 wdt=timer";
static uint16_t data_pair_count, data_pair_size;

void net_note_data_pair(uint16_t count, uint16_t size)
{
    data_pair_count = count; data_pair_size = size;
}
#endif

void net_init(void)
{
    CyU3PMutexCreate(&net_lock, CYU3P_INHERIT);
#if B200_NET2
    msg("%s", net_build_id);
#endif
}

const uint8_t *net_dev_qual_desc(void) { return net_dev_qual_desc_; }

void net_set_descriptors(void)
{
    CyU3PUsbSetDesc(CY_U3P_USB_SET_HS_CONFIG_DESCR, 0, (uint8_t *)net_usb_hs_config_desc);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_FS_CONFIG_DESCR, 0, (uint8_t *)net_usb_fs_config_desc);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_SS_CONFIG_DESCR, 0, (uint8_t *)net_usb_ss_config_desc);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_STRING_DESCR, NET_MAC_STRING_INDEX, (uint8_t *)net_mac_string_desc);
}

/* ---- notification endpoint (lock held) ------------------------------------------------------------------------ */

/* CONNECTION_SPEED_CHANGE then NETWORK_CONNECTION(carrier_en) (CDC-NCM 7.1: speed first). Returns the
 * number committed. Linux cdc_ncm acts on NETWORK_CONNECTION transitions only, so repeats are harmless. */
static int notif_commit_pair(void)
{
    int i, n = 0;
    if (!notif_up) return 0;
    for (i = 0; i < 2; i++) {
        CyU3PDmaBuffer_t b;
        uint8_t *p;
        if (CyU3PDmaChannelGetBuffer(&ncm_notif_ch, &b, CYU3P_NO_WAIT) != CY_U3P_SUCCESS) break;
        p = b.buffer;
        p[0] = 0xA1;
        put16(p + 4, NET_COMM_IF);                          /* wIndex: the communication interface */
        if (i == 0) {
            uint32_t bps = ep_pkt == 1024 ? 4000000000u : ep_pkt == 512 ? 480000000u : 12000000u;
            p[1] = 0x2A; put16(p + 2, 0); put16(p + 6, 8);
            put32(p + 8, bps); put32(p + 12, bps);
            if (CyU3PDmaChannelCommitBuffer(&ncm_notif_ch, 16, 0) != CY_U3P_SUCCESS) { n_dma_err++; break; }
        } else {
            p[1] = 0x00; put16(p + 2, carrier_en ? 1 : 0); put16(p + 6, 0);
            if (CyU3PDmaChannelCommitBuffer(&ncm_notif_ch, 8, 0) != CY_U3P_SUCCESS) { n_dma_err++; break; }
        }
        n_notify++; n++;
    }
    return n;
}

/* Discard whatever is queued (a "connected" queued before a drop must never reach the host), then queue the
 * current state. */
static void notif_restate(void)
{
    if (!notif_up) return;
    chk(CyU3PDmaChannelReset(&ncm_notif_ch));
    CyU3PUsbFlushEp(NET_NOTIFY_ENDPOINT);
    chk(CyU3PDmaChannelSetXfer(&ncm_notif_ch, 0));
    notif_commit_pair();
}

static void ep_set(uint8_t ep, CyU3PUsbEpType_t type, uint16_t size, uint16_t burst, CyBool_t on)
{
    CyU3PEpConfig_t c;
    CyU3PMemSet((uint8_t *)&c, 0, sizeof c);
    c.enable = on; c.epType = type; c.burstLen = burst; c.streams = 0; c.pcktSize = size;
    chk(CyU3PSetEpConfig(ep, &c));
}

static void notif_start(void)
{
    CyU3PDmaChannelConfig_t d;
    if (notif_up) return;
    ep_set(NET_NOTIFY_ENDPOINT, CY_U3P_USB_EP_INTR, 16, 1, CyTrue);
    CyU3PUsbFlushEp(NET_NOTIFY_ENDPOINT);
    CyU3PMemSet((uint8_t *)&d, 0, sizeof d);
    d.size = 64; d.count = 2;
    d.prodSckId = CY_U3P_CPU_SOCKET_PROD; d.consSckId = NET_NOTIFY_SOCKET;
    d.dmaMode = CY_U3P_DMA_MODE_BYTE; d.notification = 0; d.cb = NULL;
    if (CyU3PDmaChannelCreate(&ncm_notif_ch, CY_U3P_DMA_TYPE_MANUAL_OUT, &d) != CY_U3P_SUCCESS) {
        n_alloc_fail++; msg("! net: notification channel"); return;
    }
    chk(CyU3PDmaChannelSetXfer(&ncm_notif_ch, 0));
    notif_up = 1;
}

static void notif_stop(void)
{
    if (!notif_up) return;
    CyU3PDmaChannelReset(&ncm_notif_ch);
    CyU3PDmaChannelDestroy(&ncm_notif_ch);
    CyU3PUsbFlushEp(NET_NOTIFY_ENDPOINT);
    ep_set(NET_NOTIFY_ENDPOINT, CY_U3P_USB_EP_INTR, 0, 0, CyFalse);
    notif_up = 0;
}

/* ---- data channels (lock held) -------------------------------------------------------------------------------- */

static void out_hold(void)
{
    if (!data_up) return;
    chk(CyU3PDmaChannelReset(&ncm_out_ch));     /* discards what the OUT buffers hold */
    CyU3PUsbFlushEp(CTRL_ENDPOINT_PRODUCER);
    out_armed = 0;
}

static void out_arm(void)
{
    if (!data_up || out_armed || !carrier_en) return;
    chk(CyU3PDmaChannelSetXfer(&ncm_out_ch, DMA_SIZE_INFINITE));
    out_armed = 1;
}

static void in_restart(void)
{
    if (!data_up) return;
    chk(CyU3PDmaChannelReset(&ncm_in_ch));      /* discards NTBs the host has not taken */
    CyU3PUsbFlushEp(CTRL_ENDPOINT_CONSUMER);
    chk(CyU3PDmaChannelSetXfer(&ncm_in_ch, DMA_SIZE_INFINITE));
}

static void data_start(void)
{
    CyU3PDmaChannelConfig_t d;
    uint16_t n;

    if (data_up || !notif_up) return;
    ep_set(CTRL_ENDPOINT_PRODUCER, CY_U3P_USB_EP_BULK, ep_pkt, ep_burst, CyTrue);
    ep_set(CTRL_ENDPOINT_CONSUMER, CY_U3P_USB_EP_BULK, ep_pkt, ep_burst, CyTrue);
    CyU3PUsbFlushEp(CTRL_ENDPOINT_PRODUCER);
    CyU3PUsbFlushEp(CTRL_ENDPOINT_CONSUMER);

    /* IN: PIB socket 3 (GPIF thread 3) -> EP 0x88, AUTO, 16 KiB buffers (one NTB each) */
    CyU3PMemSet((uint8_t *)&d, 0, sizeof d);
    d.size = NET_IN_BUF_SIZE;
    d.prodSckId = CTRL_RESP_PPORT_SOCKET;
    d.consSckId = CONSUMER_CTRL_SOCKET;
    d.dmaMode = CY_U3P_DMA_MODE_BYTE;
    d.notification = 0; d.cb = NULL;
    for (n = NET_IN_BUF_COUNT; n >= 1; n--) {
        d.count = n;
        if (CyU3PDmaChannelCreate(&ncm_in_ch, CY_U3P_DMA_TYPE_AUTO, &d) == CY_U3P_SUCCESS) break;
        n_alloc_fail++;
    }
    if (n == 0) { msg("! net: IN channel"); return; }
    in_bufs = (uint8_t)n;

    /* OUT: EP 0x04 -> PIB socket 2 (GPIF thread 2), AUTO, 2 KiB buffers (dwNtbOutMaxSize) */
    d.size = NET_OUT_BUF_SIZE;
    d.prodSckId = PRODUCER_CTRL_SOCKET;
    d.consSckId = CTRL_COMM_PPORT_SOCKET;
    for (n = NET_OUT_BUF_COUNT; n >= 1; n--) {
        d.count = n;
        if (CyU3PDmaChannelCreate(&ncm_out_ch, CY_U3P_DMA_TYPE_AUTO, &d) == CY_U3P_SUCCESS) break;
        n_alloc_fail++;
    }
    if (n == 0) { CyU3PDmaChannelDestroy(&ncm_in_ch); in_bufs = 0; msg("! net: OUT channel"); return; }
    out_bufs = (uint8_t)n;

    chk(CyU3PDmaChannelSetXfer(&ncm_in_ch, DMA_SIZE_INFINITE));
    data_up = 1; out_armed = 0;
    out_arm();                                  /* only with the carrier on */
    msg("net: data up (IN %dx%d, OUT %dx%d, carrier %d)", in_bufs, NET_IN_BUF_SIZE, out_bufs, NET_OUT_BUF_SIZE,
        carrier_en);
}

static void data_stop(void)
{
    if (data_up) {
        CyU3PDmaChannelReset(&ncm_out_ch);
        CyU3PDmaChannelReset(&ncm_in_ch);
        CyU3PDmaChannelDestroy(&ncm_out_ch);
        CyU3PDmaChannelDestroy(&ncm_in_ch);
        data_up = 0; out_armed = 0; in_bufs = out_bufs = 0;
    }
    CyU3PUsbFlushEp(CTRL_ENDPOINT_PRODUCER);
    CyU3PUsbFlushEp(CTRL_ENDPOINT_CONSUMER);
    ep_set(CTRL_ENDPOINT_PRODUCER, CY_U3P_USB_EP_BULK, 0, 0, CyFalse);
    ep_set(CTRL_ENDPOINT_CONSUMER, CY_U3P_USB_EP_BULK, 0, 0, CyFalse);
}

static void drop_locked(uint8_t reason)
{
    if (carrier_en) n_drops++;
    carrier_en = 0;
    last_drop = reason;
    out_hold();
    in_restart();
    notif_restate();
}

/* ---- entry points --------------------------------------------------------------------------------------------- */

void net_usb_reset(void)
{
    LOCK_NET();
    ncm_alt = 0;                        /* SET_CONFIGURATION / bus reset: every interface is back at alt 0 */
    host_in_size = NET_NTB_IN_MAX; host_max_dgram = NET_MAX_SEGMENT; insize_bad = 0;
    if (carrier_en) { n_drops++; last_drop = NET_DROP_USB; }
    carrier_en = 0;
    UNLOCK_NET();
}

void net_fw_start(CyU3PUSBSpeed_t speed)
{
    LOCK_NET();
    switch (speed) {
    case CY_U3P_SUPER_SPEED: ep_pkt = 1024; ep_burst = USB3_PACKETS_PER_BURST; break;
    case CY_U3P_HIGH_SPEED:  ep_pkt = 512;  ep_burst = 1; break;
    default:                 ep_pkt = 64;   ep_burst = 1; break;
    }
    notif_start();
    if (ncm_alt == 1) data_start();     /* a DMA re-init (B200_VREQ_SET_CONFIG) while cdc_ncm is bound */
    notif_restate();                    /* "disconnected" queued for the host's first poll */
    UNLOCK_NET();
}

void net_fw_stop(void)
{
    LOCK_NET();
    if (carrier_en) { n_drops++; last_drop = NET_DROP_REINIT; }
    carrier_en = 0;
    data_stop();
    notif_stop();
    UNLOCK_NET();
}

void net_gpif_reset(void)
{
    LOCK_NET();
    drop_locked(NET_DROP_GPIF_RESET);
    UNLOCK_NET();
}

void net_carrier_drop(uint8_t reason)
{
    LOCK_NET();
    drop_locked(reason);
    UNLOCK_NET();
}

void net_setintf(uint8_t intf, uint8_t alt)
{
    if (intf != NET_DATA_IF) return;    /* never touches the vendor interfaces' channels */
    LOCK_NET();
    n_setintf++;
    data_stop();
    ncm_alt = alt ? 1 : 0;
    if (ncm_alt == 1) data_start();
    UNLOCK_NET();
}

CyBool_t net_clear_halt(uint16_t ep)
{
    if (ep != CTRL_ENDPOINT_PRODUCER && ep != CTRL_ENDPOINT_CONSUMER && ep != NET_NOTIFY_ENDPOINT) return CyFalse;
    LOCK_NET();
    n_clear_halt++;
    if (ep == CTRL_ENDPOINT_PRODUCER) {
        if (data_up) chk(CyU3PDmaChannelReset(&ncm_out_ch));
        CyU3PUsbFlushEp(ep);
        CyU3PUsbResetEp(ep);
        out_armed = 0;
        out_arm();                      /* re-armed only with the carrier on */
    } else if (ep == CTRL_ENDPOINT_CONSUMER) {
        if (data_up) chk(CyU3PDmaChannelReset(&ncm_in_ch));
        CyU3PUsbFlushEp(ep);
        CyU3PUsbResetEp(ep);
        if (data_up) chk(CyU3PDmaChannelSetXfer(&ncm_in_ch, DMA_SIZE_INFINITE));
    } else {
        if (notif_up) chk(CyU3PDmaChannelReset(&ncm_notif_ch));
        CyU3PUsbFlushEp(ep);
        CyU3PUsbResetEp(ep);
        if (notif_up) { chk(CyU3PDmaChannelSetXfer(&ncm_notif_ch, 0)); notif_commit_pair(); }
    }
    CyU3PUsbStall(ep, CyFalse, CyTrue);
    CyU3PUsbAckSetup();
    UNLOCK_NET();
    return CyTrue;
}

static void ep0_send(const uint8_t *src, uint16_t len, uint16_t wLength)
{
    if (len > wLength) len = wLength;
    if (len > sizeof net_ep0) len = sizeof net_ep0;
    CyU3PMemCopy(net_ep0, (uint8_t *)src, len);
    CyU3PUsbSendEP0Data(len, net_ep0);
}

CyBool_t net_class_request(uint8_t bRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex,
                           uint16_t wLength)
{
    uint8_t b[28];
    uint16_t rd = 0;

    if ((bRequestType & CY_U3P_USB_TYPE_MASK) != CY_U3P_USB_CLASS_RQT
            || (bRequestType & CY_U3P_USB_TARGET_MASK) != CY_U3P_USB_TARGET_INTF
            || (wIndex & 0xFF) != NET_COMM_IF)
        return CyFalse;

    switch (bRequest) {
    case 0x80:  /* GET_NTB_PARAMETERS (NCM 1.0 6.2.1) */
        put16(b + 0, 28);
        put16(b + 2, 0x0001);                           /* bmNtbFormatsSupported: 16-bit only */
        put32(b + 4, NET_NTB_IN_MAX);                   /* dwNtbInMaxSize */
        put16(b + 8, NET_NDP_DIVISOR);                  /* wNdpInDivisor */
        put16(b + 10, NET_NDP_REMAINDER);               /* wNdpInPayloadRemainder */
        put16(b + 12, NET_NDP_ALIGN);                   /* wNdpInAlignment */
        put16(b + 14, 0);
        put32(b + 16, NET_NTB_OUT_MAX);                 /* dwNtbOutMaxSize */
        put16(b + 20, NET_NDP_DIVISOR);                 /* wNdpOutDivisor */
        put16(b + 22, NET_NDP_REMAINDER);               /* wNdpOutPayloadRemainder */
        put16(b + 24, NET_NDP_ALIGN);                   /* wNdpOutAlignment */
        put16(b + 26, NET_NTB_OUT_MAX_DGRAMS);          /* wNtbOutMaxDatagrams */
        ep0_send(b, 28, wLength);
        return CyTrue;
    case 0x83:  /* GET_NTB_FORMAT */
    case 0x89:  /* GET_CRC_MODE */
        put16(b, 0);
        ep0_send(b, 2, wLength);
        return CyTrue;
    case 0x84:  /* SET_NTB_FORMAT: NTB-16 only */
    case 0x8A:  /* SET_CRC_MODE: off only */
        if (wValue == 0 && wLength == 0) CyU3PUsbAckSetup(); else CyU3PUsbStall(0, CyTrue, CyFalse);
        return CyTrue;
    case 0x85:  /* GET_NTB_INPUT_SIZE */
        put32(b, host_in_size); put32(b + 4, 0);
        ep0_send(b, wLength >= 8 ? 8 : 4, wLength);
        return CyTrue;
    case 0x86:  /* SET_NTB_INPUT_SIZE: 4 bytes, or 8 with wNtbInMaxDatagrams */
        /* The SDK completes the status stage with the data, so a value-dependent stall is impossible. A size other
         * than 16384 (the FPGA's NTB size) is recorded and takes the carrier down, and the carrier cannot come back
         * until 16384 is set again or the device re-enumerates: with no carrier the host submits no RX URBs, so a
         * 16 KiB NTB can never land in a smaller URB. (Linux never sends this at bind: its rx_max starts at
         * dwNtbInMaxSize; only a root write to sysfs rx_max does.) */
        if (wLength != 4 && wLength != 8) { CyU3PUsbStall(0, CyTrue, CyFalse); return CyTrue; }
        if (CyU3PUsbGetEP0Data(wLength, net_ep0, &rd) == CY_U3P_SUCCESS && rd >= 4) {
            uint32_t v = get32(net_ep0);
            uint32_t maxd = rd >= 8 ? get32(net_ep0 + 4) & 0xFFFF : 0;
            LOCK_NET();
            host_in_size = v;
            insize_bad = (v != NET_NTB_IN_MAX || maxd != 0);
            if (insize_bad) drop_locked(NET_DROP_HOST);
            UNLOCK_NET();
        }
        return CyTrue;
    case 0x87:  /* GET_MAX_DATAGRAM_SIZE */
        put16(b, host_max_dgram);
        ep0_send(b, 2, wLength);
        return CyTrue;
    case 0x88:  /* SET_MAX_DATAGRAM_SIZE: recorded (never above wMaxSegmentSize) */
        if (wLength != 2) { CyU3PUsbStall(0, CyTrue, CyFalse); return CyTrue; }
        if (CyU3PUsbGetEP0Data(wLength, net_ep0, &rd) == CY_U3P_SUCCESS && rd >= 2) {
            uint16_t v = net_ep0[0] | (net_ep0[1] << 8);
            host_max_dgram = v > NET_MAX_SEGMENT ? NET_MAX_SEGMENT : v;
        }
        return CyTrue;
    case 0x43:  /* SET_ETHERNET_PACKET_FILTER: acked; the FPGA filters by its own rules */
        pkt_filter = wValue;
        if (wLength == 0) CyU3PUsbAckSetup(); else CyU3PUsbStall(0, CyTrue, CyFalse);
        return CyTrue;
    default:
        CyU3PUsbStall(0, CyTrue, CyFalse);
        return CyTrue;
    }
}

CyBool_t net_vreq(uint8_t bRequest, uint16_t wValue, uint16_t wIndex, uint16_t wLength, uint8_t fx3_state)
{
    (void)wIndex;
    if (bRequest == B200_VREQ_GET_NET_STATS) return net_stats_vreq(wValue, wLength);
    if (bRequest == B200_VREQ_GET_NET_INFO) {
        static uint8_t info[NET_INFO_LEN] __attribute__ ((aligned (32)));
        uint16_t len = NET_INFO_LEN;
        CyU3PMemSet(info, 0, sizeof info);
        LOCK_NET();
        put32(info + 0, NET_INFO_MAGIC);
        put16(info + 4, NET_INFO_VERSION);
        put16(info + 6, NET_INFO_LEN);
        put32(info + 8, NET_FEATURE_NCM | (NET_LAYOUT_B ? NET_FEATURE_LAYOUT_B : 0) | (B200_NET2 ? NET_FEATURE_NET2 : 0));
        info[12] = carrier_en; info[13] = ncm_alt; info[14] = data_up; info[15] = out_armed;
        info[16] = in_bufs; info[17] = out_bufs; info[18] = last_drop; info[19] = insize_bad;
        put32(info + 20, n_enables); put32(info + 24, n_drops); put32(info + 28, n_setintf);
        put32(info + 32, n_clear_halt); put32(info + 36, n_alloc_fail); put32(info + 40, n_notify);
        put32(info + 44, host_in_size);
#if B200_NET2
        /* [48] generation 2, [49] data-pair buffers per direction (as created), [50] u16 wMaxSegmentSize, [52] u32
         * dwNtbOutMaxSize, [56] u16 NCM OUT buffer size, [58] NCM IN / [59] NCM OUT buffers configured (got: [16] /
         * [17]), [60] u16 data-pair buffer size (as created), [62] u16 host max datagram (SET_MAX_DATAGRAM_SIZE) */
        info[48] = NET_GENERATION; info[49] = (uint8_t)data_pair_count;
        put16(info + 50, NET_MAX_SEGMENT); put32(info + 52, NET_NTB_OUT_MAX); put16(info + 56, NET_OUT_BUF_SIZE);
        info[58] = NET_IN_BUF_COUNT; info[59] = NET_OUT_BUF_COUNT;
        put16(info + 60, data_pair_size); put16(info + 62, host_max_dgram);
#endif
        UNLOCK_NET();
        if (len > wLength) len = wLength;
        CyU3PUsbSendEP0Data(len, info);
        return CyTrue;
    }
    if (bRequest == B200_VREQ_SET_NET_CARRIER) {
        /* wValue 1: carrier on (refused unless the FPGA is running and the NTB input size is 16384); 0: off. No data
         * stage. The host sends 1 only once it knows the loaded FPGA image serves the NCM pair. */
        if (wLength != 0 || wValue > 1) { CyU3PUsbStall(0, CyTrue, CyFalse); return CyTrue; }
        if (wValue == 0) { net_carrier_drop(NET_DROP_HOST); CyU3PUsbAckSetup(); return CyTrue; }
        LOCK_NET();
        if (fx3_state != STATE_RUNNING || insize_bad || !notif_up) {
            UNLOCK_NET();
            CyU3PUsbStall(0, CyTrue, CyFalse);
            return CyTrue;
        }
        if (!carrier_en) {
            carrier_en = 1; n_enables++;
            if (data_up) {                      /* nothing stale either way */
                chk(CyU3PDmaChannelReset(&ncm_out_ch));
                CyU3PUsbFlushEp(CTRL_ENDPOINT_PRODUCER);
                out_armed = 0;
                in_restart();
                out_arm();
            }
            notif_restate();
        }
        UNLOCK_NET();
        CyU3PUsbAckSetup();
        return CyTrue;
    }
    return CyFalse;
}

/* ---- where the CPU goes (B200_VREQ_GET_NET_STATS, b200_net.h) -------------------------------------------------
 * Plain word increments from any context (callbacks, timer, threads); a torn read of a maximum is harmless. */
static volatile uint32_t st_main, st_main_gap, st_main_t, st_wdt, st_wdt_gap, st_wdt_t, st_lpm, st_pib, st_pib_arg;
static volatile uint32_t st_msg, st_meter, st_meter_gap, st_ev;
static volatile uint16_t st_ev_type[NET_STATS_NEV];

static void gap(volatile uint32_t *last, volatile uint32_t *mx)
{
    uint32_t now = CyU3PGetTime(), d = now - *last;
    if (*last && d > *mx) *mx = d;
    *last = now;
}

void net_stat_main_loop(void) { st_main++; gap(&st_main_t, &st_main_gap); }
void net_stat_wdt(void) { st_wdt++; gap(&st_wdt_t, &st_wdt_gap); }
void net_stat_lpm(void) { st_lpm++; }
void net_stat_pib(uint16_t arg) { st_pib++; st_pib_arg = arg; }
void net_stat_msg(void) { st_msg++; }
void net_stat_usb_event(uint32_t type)
{
    st_ev++;
    if (type < NET_STATS_NEV && st_ev_type[type] != 0xFFFF) st_ev_type[type]++;
}
CyBool_t net_stat_quiet(uint32_t count) { return count > 8 ? CyTrue : CyFalse; }

#if NET_CPU_METER
/* The lowest-priority thread spins and counts: its loops per second against an idle chip give the CPU share every
 * other thread, callback and interrupt took; its longest gap says how long the busiest stretch held it off. */
static CyU3PThread meter_thread;
static void meter_entry(uint32_t arg)
{
    uint32_t last = CyU3PGetTime();
    (void)arg;
    for (;;) {
        uint32_t now = CyU3PGetTime(), d = now - last;
        if (d > st_meter_gap) st_meter_gap = d;
        last = now;
        st_meter++;
    }
}
void net_cpu_meter_start(void)
{
    void *stack = CyU3PMemAlloc(0x400);
    if (stack != NULL)
        CyU3PThreadCreate(&meter_thread, "700:NET meter", meter_entry, 0, stack, 0x400, 15, 15, CYU3P_NO_TIME_SLICE,
                          CYU3P_AUTO_START);
}
#else
void net_cpu_meter_start(void) {}
#endif

static CyBool_t net_stats_vreq(uint16_t wValue, uint16_t wLength)
{
    static uint8_t b[NET_STATS_LEN] __attribute__ ((aligned (32)));
    uint16_t len = NET_STATS_LEN, i;
    CyU3PMemSet(b, 0, sizeof b);
    put32(b + 0, NET_STATS_MAGIC); put16(b + 4, NET_STATS_VERSION); put16(b + 6, NET_STATS_LEN);
    put32(b + 8, CyU3PGetTime());
    put32(b + 12, st_main); put32(b + 16, st_main_gap); put32(b + 20, st_wdt); put32(b + 24, st_wdt_gap);
    put32(b + 28, st_lpm); put32(b + 32, st_pib); put32(b + 36, st_pib_arg); put32(b + 40, st_msg);
    put32(b + 44, st_meter); put32(b + 48, st_meter_gap); put32(b + 52, st_ev);
    for (i = 0; i < NET_STATS_NEV; i++) put16(b + 56 + 2 * i, st_ev_type[i]);
    if (wValue == 1) { st_main_gap = 0; st_wdt_gap = 0; st_meter_gap = 0; }
    if (len > wLength) len = wLength;
    CyU3PUsbSendEP0Data(len, b);
    return CyTrue;
}

void net_tick(void)
{
    /* every other call (~1 s): re-queue the current state if the host has taken the last pair. Covers a lost or
     * missed notification; with the netdev closed nothing is polled and the queue simply stays full. */
    if (++tick_div < 2) return;
    tick_div = 0;
    LOCK_NET();
    notif_commit_pair();
    UNLOCK_NET();
}
