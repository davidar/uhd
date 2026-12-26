/* Host-side test of b200_net.c (the real source, compiled for x86 against the FX3 SDK headers) with the SDK calls it
 * makes replaced by a model: DMA channels (created / running / reset count / committed notification buffers, a
 * buffer heap of the size NET_NOTES.md "DMA heap" computes), endpoint configs, EP0 (sent data, stall, ack). Checks the
 * class request bytes, carrier gating (OUT channel never running without the carrier), which
 * channels SET_INTERFACE / CLEAR_FEATURE / FPGA load / GPIF reset touch, the notification sequence, and the DMA
 * re-init path. It cannot show what the FX3 hardware does with these calls (NET_NOTES.md "Hardware status").
 *
 * build + run: make -C net-test check FX3FWROOT=<FX3 SDK firmware dir>
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>

#include "cyu3system.h"
#include "cyu3os.h"
#include "cyu3dma.h"
#include "cyu3error.h"
#include "cyu3usb.h"
#include "cyu3utils.h"
#include "b200_const.h"
#include "b200_net.h"
#include "cyfxversion.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- model ---------------------------------------------------------------------------------------------------- */
typedef struct {
    CyU3PDmaChannel *h;
    int created, running, resets, type, prod, cons;
    unsigned size, count;
    uint8_t q[8][64]; uint16_t qlen[8]; int nq;         /* committed, not yet consumed (CPU-produced channels) */
    uint8_t scratch[64];
} chan_t;
static chan_t ch[8];
static long heap_free;                                  /* bytes left in the DMA buffer heap */
static const long HEAP_AFTER_DATA_PAIR = 176 * 1024L - 1024 - NET_HEAP_DATA_PAIR;    /* net: 128 KiB; net2: 32 KiB */
#define NCM_BYTES   ((long)NET_IN_BUF_COUNT * NET_IN_BUF_SIZE + (long)NET_OUT_BUF_COUNT * NET_OUT_BUF_SIZE)

static chan_t *find(CyU3PDmaChannel *h)
{
    int i;
    for (i = 0; i < 8; i++) if (ch[i].h == h) return &ch[i];
    for (i = 0; i < 8; i++) if (!ch[i].h) { ch[i].h = h; return &ch[i]; }
    abort();
}
static int bad_ops;                                     /* DMA calls on a channel that does not exist */
static long lines(unsigned size) { return size <= 32 ? 64 : (long)((size + 31) / 32) * 32; }

CyU3PReturnStatus_t CyU3PDmaChannelCreate(CyU3PDmaChannel *h, CyU3PDmaType_t type, CyU3PDmaChannelConfig_t *c)
{
    chan_t *m = find(h);
    long need = lines(c->size) * c->count;
    if (m->created) { printf("model: channel created twice\n"); fails++; }
    if (need > heap_free) return CY_U3P_ERROR_MEMORY_ERROR;
    heap_free -= need;
    memset(m, 0, sizeof *m); m->h = h;
    m->created = 1; m->type = type; m->prod = c->prodSckId; m->cons = c->consSckId; m->size = c->size; m->count = c->count;
    return CY_U3P_SUCCESS;
}
CyU3PReturnStatus_t CyU3PDmaChannelDestroy(CyU3PDmaChannel *h)
{
    chan_t *m = find(h);
    if (!m->created) { bad_ops++; return CY_U3P_ERROR_NOT_CONFIGURED; }
    heap_free += lines(m->size) * m->count;
    m->created = 0; m->running = 0; m->nq = 0;
    return CY_U3P_SUCCESS;
}
CyU3PReturnStatus_t CyU3PDmaChannelReset(CyU3PDmaChannel *h)
{
    chan_t *m = find(h);
    if (!m->created) { bad_ops++; return CY_U3P_ERROR_NOT_CONFIGURED; }
    m->running = 0; m->resets++; m->nq = 0;
    return CY_U3P_SUCCESS;
}
CyU3PReturnStatus_t CyU3PDmaChannelSetXfer(CyU3PDmaChannel *h, uint32_t count)
{
    chan_t *m = find(h);
    (void)count;
    if (!m->created) { bad_ops++; return CY_U3P_ERROR_NOT_CONFIGURED; }
    m->running = 1;
    return CY_U3P_SUCCESS;
}
CyU3PReturnStatus_t CyU3PDmaChannelGetBuffer(CyU3PDmaChannel *h, CyU3PDmaBuffer_t *b, uint32_t wait)
{
    chan_t *m = find(h);
    (void)wait;
    if (!m->created || !m->running || m->nq >= (int)m->count) return CY_U3P_ERROR_TIMEOUT;
    memset(m->scratch, 0xEE, sizeof m->scratch);
    b->buffer = m->scratch; b->size = (uint16_t)m->size; b->count = 0; b->status = 0;
    return CY_U3P_SUCCESS;
}
CyU3PReturnStatus_t CyU3PDmaChannelCommitBuffer(CyU3PDmaChannel *h, uint16_t count, uint16_t st)
{
    chan_t *m = find(h);
    (void)st;
    if (!m->created || !m->running || m->nq >= 8) return CY_U3P_ERROR_INVALID_SEQUENCE;
    memcpy(m->q[m->nq], m->scratch, count); m->qlen[m->nq] = count; m->nq++;
    return CY_U3P_SUCCESS;
}

typedef struct { int enabled, type, size, burst, flushes, resets; } ep_t;
static ep_t eps[256];
CyU3PReturnStatus_t CyU3PSetEpConfig(uint8_t ep, CyU3PEpConfig_t *c)
{
    eps[ep].enabled = c->enable; eps[ep].type = c->epType; eps[ep].size = c->pcktSize; eps[ep].burst = c->burstLen;
    return CY_U3P_SUCCESS;
}
CyU3PReturnStatus_t CyU3PUsbFlushEp(uint8_t ep) { eps[ep].flushes++; return CY_U3P_SUCCESS; }
CyU3PReturnStatus_t CyU3PUsbResetEp(uint8_t ep) { eps[ep].resets++; return CY_U3P_SUCCESS; }

static uint8_t ep0_in[256]; static int ep0_in_len, ep0_stall, ep0_ack, ep0_cleared[256];
static uint8_t ep0_out[64]; static int ep0_out_len;
CyU3PReturnStatus_t CyU3PUsbStall(uint8_t ep, CyBool_t stall, CyBool_t toggle)
{
    (void)toggle;
    if (ep == 0 || ep == 0x80) { if (stall) ep0_stall++; }
    else if (!stall) ep0_cleared[ep]++;
    return CY_U3P_SUCCESS;
}
void CyU3PUsbAckSetup(void) { ep0_ack++; }
CyU3PReturnStatus_t CyU3PUsbSendEP0Data(uint16_t n, uint8_t *b) { memcpy(ep0_in, b, n); ep0_in_len = n; return CY_U3P_SUCCESS; }
CyU3PReturnStatus_t CyU3PUsbGetEP0Data(uint16_t n, uint8_t *b, uint16_t *rd)
{
    int k = n < ep0_out_len ? n : ep0_out_len;
    memcpy(b, ep0_out, k); if (rd) *rd = (uint16_t)k;
    return CY_U3P_SUCCESS;
}
static uint8_t *str_desc[16];
CyU3PReturnStatus_t CyU3PUsbSetDesc(CyU3PUSBSetDescType_t t, uint8_t i, uint8_t *d)
{
    if (t == CY_U3P_USB_SET_STRING_DESCR && i < 16) str_desc[i] = d;
    return CY_U3P_SUCCESS;
}
#if B200_NET3
CyU3PPartNumber_t CyU3PDeviceGetPartNumber(void) { return CYPART_USB3014; }
CyU3PReturnStatus_t CyU3PDeviceGetSysClkFreq(uint32_t *f) { *f = 403200000u; return CY_U3P_SUCCESS; }
static void ascii(const uint8_t *d, char *out, int cap)
{
    int i, n = d ? (d[0] - 2) / 2 : 0;
    for (i = 0; i < n && i < cap - 1; i++) out[i] = (char)d[2 + 2 * i];
    out[i] = 0;
}
#endif
void CyU3PMemSet(uint8_t *p, uint8_t v, uint32_t n) { memset(p, v, n); }
void CyU3PMemCopy(uint8_t *d, uint8_t *s, uint32_t n) { memmove(d, s, n); }
static int lock_depth;
/* CyU3PMutex* are macros onto ThreadX's error-checking entry points */
UINT _txe_mutex_create(TX_MUTEX *m, CHAR *n, UINT i, UINT size) { (void)m; (void)n; (void)i; (void)size; return 0; }
UINT _txe_mutex_get(TX_MUTEX *m, ULONG w) { (void)m; (void)w; if (lock_depth++) { printf("model: recursive lock\n"); fails++; } return 0; }
UINT _txe_mutex_put(TX_MUTEX *m) { (void)m; if (--lock_depth) { printf("model: unbalanced unlock\n"); fails++; } return 0; }
void msg(const char *s, ...) { (void)s; }

/* ---- helpers -------------------------------------------------------------------------------------------------- */
static chan_t *chan_by_cons(int cons) { int i; for (i = 0; i < 8; i++) if (ch[i].h && ch[i].created && ch[i].cons == cons) return &ch[i]; return NULL; }
static chan_t *chan_by_prod(int prod) { int i; for (i = 0; i < 8; i++) if (ch[i].h && ch[i].created && ch[i].prod == prod) return &ch[i]; return NULL; }
#define NCM_IN()    chan_by_prod(CTRL_RESP_PPORT_SOCKET)
#define NCM_OUT()   chan_by_cons(CTRL_COMM_PPORT_SOCKET)
#define NOTIF()     chan_by_cons(NET_NOTIFY_SOCKET)
static int out_running(void) { chan_t *c = NCM_OUT(); return c && c->running; }
static void ep0_clear(void) { ep0_in_len = 0; ep0_stall = 0; ep0_ack = 0; }
static uint16_t le16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int classreq(uint8_t type, uint8_t req, uint16_t val, uint16_t idx, uint16_t len)
{
    ep0_clear();
    return net_class_request(type, req, val, idx, len);
}
#if !B200_NET3
static int vreq(uint8_t req, uint16_t val, uint16_t len, uint8_t state)
{
    ep0_clear();
    return net_vreq(req, val, 0, len, state);
}
#endif
/* notifications queued on the interrupt endpoint: returns the NETWORK_CONNECTION value of the last pair (-1 none) */
static int notif_state(int *pairs_ok)
{
    chan_t *n = NOTIF();
    int i, last = -1, ok = 1;
    if (!n) { if (pairs_ok) *pairs_ok = 0; return -1; }
    for (i = 0; i < n->nq; i++) {
        uint8_t *p = n->q[i];
        if (p[0] != 0xA1 || le16(p + 4) != NET_COMM_IF) ok = 0;
        if (p[1] == 0x2A) { if (n->qlen[i] != 16 || le16(p + 6) != 8) ok = 0; }
        else if (p[1] == 0x00) { if (n->qlen[i] != 8 || le16(p + 6) != 0) ok = 0; last = le16(p + 2); }
        else ok = 0;
    }
    if (n->nq && n->q[0][1] != 0x2A) ok = 0;             /* speed first */
    if (pairs_ok) *pairs_ok = ok;
    return last;
}
static void host_polls(void) { chan_t *n = NOTIF(); if (n) n->nq = 0; }
#if !B200_NET3
static void info(uint8_t *out) { vreq(B200_VREQ_GET_NET_INFO, 0, 80, STATE_RUNNING); memcpy(out, ep0_in, NET_INFO_LEN); }
#else
/* net3: no vendor requests; the carrier follows the FPGA state the configuration thread reports (net_fpga_state). */
extern const uint8_t net_usb_ss_config_desc[], net_usb_hs_config_desc[], net_usb_fs_config_desc[];
static int function_resets;
void net_hook_function_reset(void) { function_resets++; CHECK(lock_depth == 0, "function reset hook called with the lock held"); }
static void net3_carrier_checks(void)
{
    int ok;
    char a[130], want[130];
    net_set_descriptors();
    ascii(str_desc[5], a, sizeof a);
    CHECK(strcmp(a, "FPGA bitstream") == 0, "net3: DFU alt 0 name \"%s\"", a);
    net_dfu_fpga_loaded(1, 0x0badf00du, 11443612u);
    ascii(str_desc[5], a, sizeof a);
    CHECK(strcmp(a, "FPGA bitstream running sha256=0badf00d bytes=11443612") == 0
          && str_desc[5][0] == 2 + 2 * strlen(a), "net3: DFU alt 0 name once an image runs \"%s\"", a);
    net_dfu_fpga_loaded(0, 0, 0);
    ascii(str_desc[5], a, sizeof a);
    CHECK(strcmp(a, "FPGA bitstream") == 0, "net3: DFU alt 0 name while a download runs \"%s\"", a);
    ascii(str_desc[6], a, sizeof a);
    snprintf(want, sizeof want, "FX3 firmware %s rel=3.0 id=%08x date=%u%s part=CYUSB3014 sdk=%d.%d.%d sysclk=403200000"
             " feat=0xef", NET_IMAGE_TAG, (unsigned)NET_BUILD_ID, (unsigned)NET_BUILD_DATE, NET_BUILD_DIRTY ? " dirty" : "",
             CYFX_VERSION_MAJOR, CYFX_VERSION_MINOR, CYFX_VERSION_PATCH);
    CHECK(strcmp(a, want) == 0 && str_desc[6][0] == 2 + 2 * strlen(want) && strlen(want) <= 126,
          "net3: configuration string \"%s\"", a);
    {
        /* every speed: iConfiguration names string 6, and the DFU interface has the one alternate setting */
        const uint8_t *const cfg[] = { net_usb_ss_config_desc, net_usb_hs_config_desc, net_usb_fs_config_desc };
        int k;
        for (k = 0; k < 3; k++) {
            const uint8_t *c = cfg[k];
            int len = c[2] | c[3] << 8, o, dfu = 0;
            for (o = 0; o < len; o += c[o])
                if (c[o + 1] == 4 && c[o + 5] == 0xFE) dfu += c[o + 3] == 0 && c[o + 8] == 5 ? 1 : 100;
            CHECK(c[6] == 6 && o == len && dfu == 1, "net3: config %d: iConfiguration %d, length %d/%d, DFU alternates %d",
                  k, c[6], o, len, dfu);
        }
    }
    host_polls();
    CHECK(!out_running() && notif_state(NULL) == -1, "net3: no carrier before an FPGA runs");
    net_fpga_state(1);
    CHECK(out_running() && notif_state(&ok) == 1 && ok, "net3: FPGA running -> carrier on, OUT armed, connected queued");
    net_fpga_state(0);
    CHECK(!out_running() && NCM_IN()->running && notif_state(NULL) == 0, "net3: FPGA load -> carrier off, OUT held");
    net_fpga_state(1);
    memcpy(ep0_out, "\x00\x20\x00\x00", 4); ep0_out_len = 4;
    CHECK(classreq(0x21, 0x86, 0, NET_COMM_IF, 4) && !out_running() && notif_state(NULL) == 0,
          "net3: NTB input size 8192 drops the carrier");
    net_fpga_state(1);
    CHECK(!out_running(), "net3: and an FPGA start cannot bring it back at 8192");
    memcpy(ep0_out, "\x00\x40\x00\x00", 4); ep0_out_len = 4;
    CHECK(classreq(0x21, 0x86, 0, NET_COMM_IF, 4) && out_running(), "net3: back at 16384 with the FPGA running");
    /* USB reset / SET_CONFIGURATION: carrier off, and on again at net_fw_start because the FPGA still runs */
    net_usb_reset(); net_fw_stop();
    CHECK(!out_running() && !NOTIF(), "net3: SET_CONFIGURATION tears everything down");
    net_fw_start(CY_U3P_SUPER_SPEED);
    net_setintf(NET_DATA_IF, 1);
    CHECK(out_running() && notif_state(&ok) == 1 && ok, "net3: after re-configuration the carrier follows the FPGA again");
    /* NCM function reset (CDC-NCM 7.2): the data interface's alternate 0 asks b200_main for the GPIF restart */
    function_resets = 0;
    net_setintf(NET_DATA_IF, 1);
    net_setintf(NET_COMM_IF, 0);
    CHECK(function_resets == 0, "net3: alt 1 / the comm interface: no function reset");
    net_setintf(NET_DATA_IF, 0);
    CHECK(function_resets == 1 && !NCM_IN() && !NCM_OUT(), "net3: data interface alt 0: function reset, channels gone");
    net_fpga_state(1);                                              /* what the hook does after reset_gpif */
    net_setintf(NET_DATA_IF, 1);
    CHECK(function_resets == 1 && out_running() && notif_state(&ok) == 1 && ok,
          "net3: alt 1 after the function reset: carrier on, OUT armed (cdc_ncm's bind order)");
    CHECK(!net_clear_halt(0x02) && !net_clear_halt(0x86), "net3: 0x02 / 0x86 not NCM's");
    CHECK(bad_ops == 0, "net3: no DMA call on a missing channel");
}
#endif

int main(void)
{
    uint8_t b[80];
    int ok, short_out;
    heap_free = HEAP_AFTER_DATA_PAIR;
    printf("layout %s: comm if %d, data if %d\n", NET_LAYOUT_B ? "B" : "A", NET_COMM_IF, NET_DATA_IF);

    /* --- configuration (SET_CONFIGURATION at SuperSpeed) --- */
    net_init();
#if B200_NET2
    net_note_data_pair(NET2_DATA_BUFS, 16384);                      /* b200_fw_start, before net_fw_start */
#endif
    net_usb_reset();
    net_fw_start(CY_U3P_SUPER_SPEED);
    CHECK(NOTIF() && NOTIF()->running && NOTIF()->type == CY_U3P_DMA_TYPE_MANUAL_OUT && NOTIF()->prod == CY_U3P_CPU_SOCKET_PROD,
          "notification channel CPU -> CONS_3 running");
    CHECK(eps[NET_NOTIFY_ENDPOINT].enabled && eps[NET_NOTIFY_ENDPOINT].type == CY_U3P_USB_EP_INTR && eps[NET_NOTIFY_ENDPOINT].size == 16,
          "interrupt endpoint 0x83 16 bytes");
    CHECK(!eps[CTRL_ENDPOINT_PRODUCER].enabled && !eps[CTRL_ENDPOINT_CONSUMER].enabled && !NCM_IN() && !NCM_OUT(),
          "0x04 / 0x88 disabled and no channels until alt 1");
    CHECK(notif_state(&ok) == 0 && ok && NOTIF()->nq == 2, "speed + disconnected queued (%d)", NOTIF()->nq);
    CHECK(le32(NOTIF()->q[0] + 8) == 4000000000u && le32(NOTIF()->q[0] + 12) == 4000000000u, "SS speed 4 Gb/s");

    /* --- class requests --- */
    CHECK(classreq(0xA1, 0x80, 0, NET_COMM_IF, 28) && ep0_in_len == 28, "GET_NTB_PARAMETERS answered");
    {
        static const uint8_t want[28] = { 28, 0, 1, 0, 0x00, 0x40, 0, 0, 4, 0, 2, 0, 4, 0, 0, 0,
                                          NET_NTB_OUT_MAX & 0xFF, NET_NTB_OUT_MAX >> 8, 0, 0, 4, 0, 2, 0, 4, 0, 1, 0 };
        CHECK(memcmp(ep0_in, want, 28) == 0, "NTB parameters (IN 16384, OUT %d, 4/2/4 both, 1 dgram)",
              NET_NTB_OUT_MAX);
        CHECK(NET_NTB_OUT_MAX >= NET_MAX_SEGMENT + 12 + 16 + 6, "OUT NTB holds one %d-byte datagram", NET_MAX_SEGMENT);
    }
    CHECK(classreq(0xA1, 0x80, 0, NET_COMM_IF, 8) && ep0_in_len == 8, "GET_NTB_PARAMETERS short read");
    CHECK(!classreq(0xA1, 0x80, 0, NET_DATA_IF, 28), "class request to the data interface not ours");
    CHECK(!classreq(0xA1, 0x80, 0, 0, 28) || NET_COMM_IF == 0, "class request to interface 0 not ours");
    CHECK(!classreq(0xC1, 0x80, 0, NET_COMM_IF, 28), "vendor type not a class request");
    CHECK(classreq(0x21, 0x84, 0, NET_COMM_IF, 0) && ep0_ack == 1 && !ep0_stall, "SET_NTB_FORMAT 16");
    CHECK(classreq(0x21, 0x84, 1, NET_COMM_IF, 0) && ep0_stall == 1 && !ep0_ack, "SET_NTB_FORMAT 32 stalled");
    CHECK(classreq(0xA1, 0x83, 0, NET_COMM_IF, 2) && ep0_in_len == 2 && le16(ep0_in) == 0, "GET_NTB_FORMAT");
    CHECK(classreq(0xA1, 0x85, 0, NET_COMM_IF, 4) && ep0_in_len == 4 && le32(ep0_in) == 16384, "GET_NTB_INPUT_SIZE");
    CHECK(classreq(0xA1, 0x87, 0, NET_COMM_IF, 2) && le16(ep0_in) == NET_MAX_SEGMENT, "GET_MAX_DATAGRAM_SIZE");
    CHECK(classreq(0x21, 0x43, 0x0C, NET_COMM_IF, 0) && ep0_ack == 1, "SET_ETHERNET_PACKET_FILTER acked");
    CHECK(classreq(0x21, 0x40, 0, NET_COMM_IF, 6) && ep0_stall == 1, "unsupported class request stalled");

    /* --- SET_INTERFACE --- */
    net_setintf(0, 0); net_setintf(1, 0);
    if (NET_LAYOUT_B) net_setintf(2, 0);
    CHECK(!NCM_IN() && !NCM_OUT(), "SET_INTERFACE on other interfaces ignored");
    net_setintf(NET_DATA_IF, 1);
    CHECK(eps[CTRL_ENDPOINT_PRODUCER].enabled && eps[CTRL_ENDPOINT_CONSUMER].enabled
          && eps[CTRL_ENDPOINT_PRODUCER].size == 1024 && eps[CTRL_ENDPOINT_PRODUCER].burst == USB3_PACKETS_PER_BURST
          && eps[CTRL_ENDPOINT_CONSUMER].type == CY_U3P_USB_EP_BULK, "alt 1: 0x04 / 0x88 bulk 1024 burst 8");
    CHECK(NCM_IN() && NCM_IN()->type == CY_U3P_DMA_TYPE_AUTO && NCM_IN()->cons == CONSUMER_CTRL_SOCKET
          && NCM_IN()->size == 16384 && NCM_IN()->count == NET_IN_BUF_COUNT && NCM_IN()->running,
          "IN: PIB3 -> CONS_8 AUTO %d x 16 KiB running", NET_IN_BUF_COUNT);
    CHECK(NCM_OUT() && NCM_OUT()->type == CY_U3P_DMA_TYPE_AUTO && NCM_OUT()->prod == PRODUCER_CTRL_SOCKET
          && NCM_OUT()->size == NET_NTB_OUT_MAX && NCM_OUT()->count == NET_OUT_BUF_COUNT,
          "OUT: PROD_4 -> PIB2 AUTO %d x %d", NET_OUT_BUF_COUNT, NET_NTB_OUT_MAX);
    CHECK(!out_running(), "OUT held: carrier off");
    CHECK(heap_free >= 0 && heap_free == HEAP_AFTER_DATA_PAIR - 128 - NCM_BYTES, "heap: %ld bytes left", heap_free);
    CHECK(heap_free == NET_HEAP_USABLE + 32 - NET_HEAP_TOTAL, "heap left == the header's budget (%ld)", heap_free);
    printf("  DMA heap left with NCM up: %ld bytes\n", heap_free);

#if B200_NET3
    net3_carrier_checks();
    (void)b; (void)short_out;
    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
#else
    /* --- carrier --- */
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_FPGA_READY) && ep0_stall == 1 && !out_running(),
          "carrier refused while the FPGA is not running");
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 2, 0, STATE_RUNNING) && ep0_stall == 1 && !out_running(), "wValue 2 stalled");
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 1, STATE_RUNNING) && ep0_stall == 1 && !out_running(), "data stage stalled");
    host_polls();
    {
        int in_resets = NCM_IN()->resets;
        CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING) && ep0_ack == 1 && !ep0_stall, "carrier on acked");
        CHECK(out_running() && NCM_IN()->running && NCM_IN()->resets == in_resets + 1, "OUT armed, IN emptied and running");
    }
    CHECK(notif_state(&ok) == 1 && ok && NOTIF()->nq == 2, "speed + connected queued");
    info(b);
    CHECK(le32(b) == NET_INFO_MAGIC && le16(b + 4) == NET_INFO_VERSION && le16(b + 6) == NET_INFO_LEN
          && (le32(b + 8) & NET_FEATURE_NCM), "NET_INFO header");
    CHECK(b[12] == 1 && b[13] == 1 && b[14] == 1 && b[15] == 1 && b[16] == NET_IN_BUF_COUNT
          && b[17] == NET_OUT_BUF_COUNT && le32(b + 20) == 1,
          "NET_INFO: carrier, alt, data up, OUT armed, %d/%d buffers, 1 enable", NET_IN_BUF_COUNT, NET_OUT_BUF_COUNT);
    CHECK(ep0_in_len == NET_INFO_LEN, "NET_INFO length %d", ep0_in_len);
#if B200_NET2
    CHECK(le16(b + 4) == 3 && le16(b + 6) == 80 && (le32(b + 8) & NET_FEATURE_NET2) && (le32(b + 8) & NET_FEATURE_BUILD_INFO),
          "v3: version 3, 80 bytes, feature bits 2 and 3");
    CHECK(b[48] == 2 && b[49] == NET2_DATA_BUFS && le16(b + 50) == NET_MAX_SEGMENT && le32(b + 52) == NET_NTB_OUT_MAX
          && le16(b + 56) == NET_OUT_BUF_SIZE && b[58] == NET_IN_BUF_COUNT && b[59] == NET_OUT_BUF_COUNT
          && le16(b + 60) == 16384 && le16(b + 62) == NET_MAX_SEGMENT, "net2: NET_INFO bytes 48..63");
    CHECK(le32(b + 64) == NET_BUILD_ID && le16(b + 68) == NET_FW_RELEASE && le16(b + 72) == NET_IN_BUF_SIZE && b[74] == NET_DATA_BUFS
          && b[75] == 0 && le32(b + 76) == NET_BUILD_DATE, "v3: NET_INFO bytes 64..79 (id %08x, date %u)",
          (unsigned)le32(b + 64), (unsigned)le32(b + 76));
    CHECK((le16(b + 70) & 3) == 3 && !!(le16(b + 70) & 4) == !!NET_BUILD_ID && !!(le16(b + 70) & 8) == !!NET_BUILD_DIRTY,
          "v3: build flags 0x%04x (sb=0, wdt=timer, id set, dirty)", le16(b + 70));
    vreq(B200_VREQ_GET_NET_INFO, 0, 48, STATE_RUNNING);
    CHECK(ep0_in_len == 48 && le32(ep0_in) == NET_INFO_MAGIC, "net2: a 48-byte request still gets the version 1 bytes");
    vreq(B200_VREQ_GET_NET_INFO, 0, 64, STATE_RUNNING);
    CHECK(ep0_in_len == 64 && ep0_in[48] == 2 && le16(ep0_in + 50) == NET_MAX_SEGMENT,
          "v3: a 64-byte request (a version 2 host) gets bytes 0..63 unchanged");
    CHECK(strncmp(net_build_id, NET_IMAGE_TAG " seg=", sizeof(NET_IMAGE_TAG) + 4) == 0 && strstr(net_build_id, " rel=" NET_FW_RELEASE_STR " id=") != NULL,
          "v3: build string \"%s\"", net_build_id);
    {
        char want[16]; snprintf(want, sizeof want, "id=%08x", (unsigned)NET_BUILD_ID);
        CHECK(strstr(net_build_id, want) != NULL, "v3: the string's id matches NET_INFO [64] (%s)", want);
    }
#else
    CHECK(le16(b + 4) == 1 && le16(b + 6) == 48 && !(le32(b + 8) & 4), "net: version 1, 48 bytes, no net2 bit");
#endif

    /* FPGA load drops it (0x02 / 0x55 handlers) */
    net_carrier_drop(NET_DROP_FPGA_LOAD);
    CHECK(!out_running() && NCM_IN()->running, "FPGA load: OUT held, IN restarted");
    CHECK(notif_state(&ok) == 0 && ok && NOTIF()->nq == 2, "connected discarded, disconnected queued (%d)", NOTIF()->nq);
    info(b);
    CHECK(b[12] == 0 && b[15] == 0 && b[18] == NET_DROP_FPGA_LOAD && le32(b + 24) == 1, "NET_INFO after drop");

    /* CLEAR_FEATURE */
    CHECK(!net_clear_halt(DATA_ENDPOINT_PRODUCER) && !net_clear_halt(DATA_ENDPOINT_CONSUMER), "0x02 / 0x86 not NCM's");
    ep0_clear();
    CHECK(net_clear_halt(CTRL_ENDPOINT_PRODUCER) && ep0_ack == 1 && ep0_cleared[CTRL_ENDPOINT_PRODUCER] == 1,
          "CLEAR_FEATURE 0x04 handled");
    CHECK(!out_running(), "CLEAR_FEATURE 0x04 does not arm OUT without the carrier");
    {
        int r = NCM_IN()->resets;
        CHECK(net_clear_halt(CTRL_ENDPOINT_CONSUMER) && NCM_IN()->resets == r + 1 && NCM_IN()->running, "CLEAR_FEATURE 0x88");
    }
    vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING);
    CHECK(out_running(), "carrier on again");
    CHECK(net_clear_halt(CTRL_ENDPOINT_PRODUCER) && out_running(), "CLEAR_FEATURE 0x04 re-arms with the carrier on");

    /* GPIF reset */
    net_gpif_reset();
    CHECK(!out_running() && NCM_IN()->running && notif_state(NULL) == 0, "GPIF reset: carrier off, OUT held");

    /* host drops it */
    vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING);
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 0, 0, STATE_RUNNING) && ep0_ack == 1 && !out_running(), "host carrier off");

    /* SET_NTB_INPUT_SIZE */
    vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING);
    memcpy(ep0_out, "\x00\x40\x00\x00", 4); ep0_out_len = 4;
    CHECK(classreq(0x21, 0x86, 0, NET_COMM_IF, 4) && !ep0_stall && out_running(), "SET_NTB_INPUT_SIZE 16384 accepted");
    memcpy(ep0_out, "\x00\x20\x00\x00", 4);
    CHECK(classreq(0x21, 0x86, 0, NET_COMM_IF, 4) && !out_running() && notif_state(NULL) == 0, "8192: carrier dropped");
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING) && ep0_stall == 1 && !out_running(), "carrier refused at 8192");
    CHECK(classreq(0xA1, 0x85, 0, NET_COMM_IF, 4) && le32(ep0_in) == 8192, "GET_NTB_INPUT_SIZE reports the host's value");
    CHECK(classreq(0x21, 0x86, 0, NET_COMM_IF, 2) && ep0_stall == 1, "SET_NTB_INPUT_SIZE length 2 stalled");
    memcpy(ep0_out, "\x00\x40\x00\x00\x00\x00\x00\x00", 8); ep0_out_len = 8;
    CHECK(classreq(0x21, 0x86, 0, NET_COMM_IF, 8) && !ep0_stall, "SET_NTB_INPUT_SIZE 16384 / 0 (8 bytes)");
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING) && ep0_ack == 1 && out_running(), "carrier back at 16384");

    /* net_tick: re-queues only into free buffers */
    host_polls();
    net_tick(); net_tick();
    CHECK(NOTIF()->nq == 2 && notif_state(&ok) == 1 && ok, "tick re-queued the pair");
    net_tick(); net_tick();
    CHECK(NOTIF()->nq == 2, "tick with a full queue adds nothing");

    /* SET_INTERFACE alt 0 */
    net_setintf(NET_DATA_IF, 0);
    CHECK(!NCM_IN() && !NCM_OUT() && !eps[CTRL_ENDPOINT_PRODUCER].enabled && !eps[CTRL_ENDPOINT_CONSUMER].enabled,
          "alt 0: channels destroyed, endpoints off");
    CHECK(heap_free == HEAP_AFTER_DATA_PAIR - 128, "heap back (%ld)", heap_free);
    net_setintf(NET_DATA_IF, 1);
    CHECK(out_running(), "alt 1 again with the carrier still on: OUT armed");

    /* DMA re-init (B200_VREQ_SET_CONFIG: b200_fw_stop + b200_fw_start, no SET_CONFIGURATION) */
    net_fw_stop();
    CHECK(!NOTIF() && !NCM_IN() && !NCM_OUT() && heap_free == HEAP_AFTER_DATA_PAIR, "fw_stop frees everything");
    net_fw_start(CY_U3P_SUPER_SPEED);
    CHECK(NCM_IN() && NCM_OUT() && !out_running() && notif_state(NULL) == 0, "re-init: alt 1 kept, carrier off");
    info(b);
    CHECK(b[18] == NET_DROP_REINIT, "drop reason re-init");

    /* SET_CONFIGURATION sequence */
    vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING);
    net_usb_reset(); net_fw_stop(); net_fw_start(CY_U3P_SUPER_SPEED);
    CHECK(!NCM_IN() && !NCM_OUT() && notif_state(NULL) == 0, "SETCONF: back to alt 0, carrier off");

    /* heap short: IN (allocated first) falls back to one buffer; OUT gets what is left (all of its buffers when they
     * are small, fewer with the 8192-byte segment's 9 KiB buffers) */
    net_fw_stop();
    {
        int k = NET_OUT_BUF_COUNT;
        while (k > 1 && 16384L + k * (long)NET_OUT_BUF_SIZE + 512 >= 32768) k--;
        short_out = k;
    }
    heap_free = 128 + 16384 + (long)short_out * NET_OUT_BUF_SIZE + 512;
    net_fw_start(CY_U3P_HIGH_SPEED);
    net_setintf(NET_DATA_IF, 1);
    CHECK(NCM_IN() && NCM_IN()->count == 1 && NCM_OUT() && NCM_OUT()->count == (unsigned)short_out, "short heap: IN 1 x 16 KiB, OUT %d", short_out);
    CHECK(eps[CTRL_ENDPOINT_PRODUCER].size == 512 && eps[CTRL_ENDPOINT_PRODUCER].burst == 1, "HS: 512, burst 1");
    CHECK(le32(NOTIF()->q[0] + 8) == 480000000u, "HS speed notification");
    info(b);
    CHECK(le32(b + 36) == (uint32_t)(NET_IN_BUF_COUNT - 1 + NET_OUT_BUF_COUNT - short_out) && b[16] == 1 && b[17] == short_out,
          "alloc_fail counted (%u), in_bufs 1, out_bufs %d", le32(b + 36), short_out);
    net_fw_stop();
    heap_free = 1000;
    net_fw_start(CY_U3P_SUPER_SPEED);
    net_setintf(NET_DATA_IF, 1);
    CHECK(!NCM_IN() && !NCM_OUT() && !out_running(), "no heap: no channels (endpoints NAK)");
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING) && !out_running(), "and carrier on cannot arm anything");

    CHECK(bad_ops == 0, "no DMA call on a missing channel in the main sequence (%d)", bad_ops);

    /* --- a vendor-interface host on net firmware ---
     * cdc_ncm binds (alt 1); a host that claims interfaces 1..4 with libusb auto-detach unbinds it (SET_INTERFACE
     * alt 0) and never selects alt 1, then loads the FPGA: 0x55, 0x02 (each drops the carrier), the bitstream, 0x72
     * TOGGLE_GPIF_RESET. The firmware must survive all of it with the NCM channels absent. Such a host cannot reach
     * 0x04 / 0x88 at all: they are not in the data interface's active altsetting, so usbfs refuses a transfer to them
     * (ENOENT) before anything reaches the bus. */
    net_fw_stop(); heap_free = HEAP_AFTER_DATA_PAIR; bad_ops = 0;
    net_usb_reset();
    net_fw_start(CY_U3P_SUPER_SPEED);
    net_setintf(NET_DATA_IF, 1);                                    /* cdc_ncm bind */
    CHECK(NCM_IN() && NCM_OUT() && !out_running(), "vendor host: cdc_ncm bound, alt 1, OUT held");
    net_setintf(NET_DATA_IF, 0);                                    /* auto-detach: unbind */
    CHECK(!NCM_IN() && !NCM_OUT() && heap_free == HEAP_AFTER_DATA_PAIR - 128, "vendor host: unbind frees the NCM channels");
    net_setintf(NET_DATA_IF, 0);                                    /* a second alt 0 (release of a claimed if) */
    net_carrier_drop(NET_DROP_FPGA_LOAD);                           /* 0x55 */
    net_carrier_drop(NET_DROP_FPGA_LOAD);                           /* 0x02 */
    net_gpif_reset();                                               /* 0x72 after the bitstream */
    CHECK(bad_ops == 0, "vendor host: no DMA call on a missing channel (%d)", bad_ops);
    CHECK(lock_depth == 0, "vendor host: lock released");
    CHECK(!NCM_IN() && !NCM_OUT() && !eps[CTRL_ENDPOINT_PRODUCER].enabled && !eps[CTRL_ENDPOINT_CONSUMER].enabled,
          "vendor host: 0x04 / 0x88 stay disabled at alt 0 (the host cannot reach them)");
    CHECK(NOTIF() && NOTIF()->running && notif_state(&ok) == 0 && ok, "vendor host: notification channel alive, disconnected");
    CHECK(vreq(B200_VREQ_SET_NET_CARRIER, 1, 0, STATE_RUNNING) && ep0_ack == 1 && !out_running(),
          "vendor host: carrier on at alt 0 acked, nothing to arm");
    net_setintf(NET_DATA_IF, 1);                                    /* a net-aware host selecting alt 1 later */
    CHECK(NCM_IN() && NCM_IN()->running && out_running(), "vendor host: alt 1 afterwards arms OUT with the carrier on");
    CHECK(bad_ops == 0 && heap_free == HEAP_AFTER_DATA_PAIR - 128 - NCM_BYTES, "vendor host: heap %ld", heap_free);

    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
#endif
}
