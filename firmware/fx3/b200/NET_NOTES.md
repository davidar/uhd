# B200 net firmware: design notes

The net firmware is the B200 FX3 firmware with a USB CDC-NCM network function added on the control endpoint pair
(EP 0x04 OUT / EP 0x88 IN, GPIF sockets 2 and 3), beside the unchanged sample data pair (EP 0x02 / EP 0x86). An FPGA
image that frames Ethernet into NCM transfer blocks (NTBs) on GPIF thread 3 then appears to the host as a USB
network interface, with no host driver beyond Linux's own `cdc_ncm`. It was written for an XC7K325T SDR built on the
B210 design, whose FPGA image carries its control plane and sample streams as IPv6/UDP over
that interface.

Everything here is under `#if B200_NET`; the makefile sets `B200_NET=1` by default and `make B200_NET=0` builds the
vendor-only firmware. In these notes "dma4" means that vendor-only firmware with 4 data DMA buffers per direction (the
`dma_buffer_count` default in `b200_main.c`), which is what the net firmware extends.

Files: `firmware/b200_net.c` and `firmware/b200_net.h` (the NCM function), hooks in `firmware/b200_main.c`, two
vendor request numbers in `firmware/b200_const.h`, offline tests in `net-test/`.

## USB layout

The device and qualifier descriptors are dma4's except bDeviceClass/SubClass/Protocol, which become **EF/02/01**
(interface association). With dma4's 0xFF, Linux would never bind `cdc_ncm`: `usb_match_one_id_intf()` does not match
an interface class on a vendor-class device unless the ID entry names a VID, and `cdc_ncm`'s generic entry is
`USB_INTERFACE_INFO(COMM, NCM, NONE)`. VID/PID still come from the EEPROM at run time; bcdDevice, strings 1-3, BOS and
the EP0 sizes are unchanged.

Two interface layouts build (`NET_LAYOUT_B`):

| | layout A (`NET_LAYOUT_B=0`) | layout B (default) |
|---|---|---|
| vendor interfaces | if0: bulk OUT 0x02 + bulk IN 0x86 | if0 (empty), if1 (0x02), if2 (0x86): dma4's, byte for byte |
| IAD | first 1, count 2, 02/0D/00 | first 3, count 2, 02/0D/00 |
| CDC communication | if1 | if3 |
| CDC data | if2 | if4 |
| interfaces / endpoints over all alt settings | 3 / 5 | 5 / 5 |

The communication interface (02/0D/00) carries Header 1.10, Union (comm -> data), Ethernet Networking (iMACAddress =
string 4, wMaxSegmentSize, no statistics, no multicast filters) and NCM 1.00 (bmNetworkCapabilities 0x09: packet
filter and max datagram size requests), and interrupt IN 0x83, 16 bytes every 16 ms. The data interface (0A/00/01)
has alt 0 with no endpoints and alt 1 with bulk OUT 0x04 and bulk IN 0x88 (SuperSpeed 1024 bytes burst 8, dma4's
control pair settings; high speed 512; full speed 64).

Layout B keeps dma4's vendor interfaces where a vendor host expects them; such a host only has to claim interfaces 1
and 2 (claiming 3 and 4 with libusb auto-detach unbinds `cdc_ncm`). Layout A is the minimal composite and fails such a
host at interface 3. A host tells the net firmware from dma4 without opening the device by bDeviceClass (0xEF against
0xFF) or by the endpoint count over all alt settings (5 against 4), and with the device open by GET_NET_INFO.

The iMACAddress string is a build option, `NET_MAC_ADDR` (12 hex digits; default `02B210000001`, a locally
administered unicast address). Linux takes it as the host interface's MAC address. Give each board its own when
several share a host.

## NTB parameters

GET_NTB_PARAMETERS answers: 16-bit NTBs only; dwNtbInMaxSize 16384; divisor 4, remainder 2, alignment 4 in both
directions; wNtbOutMaxDatagrams 1. One datagram per OUT NTB lets the FPGA treat one OUT buffer as one frame, so
dwNtbOutMaxSize only has to hold the largest datagram.

wMaxSegmentSize is the build option `NET_MAX_SEGMENT` (1514 to 8192, default 1514). dwNtbOutMaxSize follows it as the
smallest 1 KiB multiple that holds one datagram plus the NTH16, the one-entry NDP16 and their alignment pads: 2048 for
1514, 9216 for 8192 (`NET_NTB_OUT_MAX` overrides). GET/SET_MAX_DATAGRAM_SIZE use the same constant. The FPGA's NTB
parser must accept NTBs and frames of the size chosen.

What Linux `cdc_ncm` does with these values (from the kernel source):

- rx_max = min(16384, dwNtbInMaxSize) = 16384, so SET_NTB_INPUT_SIZE is never sent at bind; only a root write to
  `/sys/class/net/<if>/cdc_ncm/rx_max` sends it. tx_max is capped at dwNtbOutMaxSize.
- It clamps wMaxSegmentSize to [1514, 8192] and, with bmNetworkCapabilities bit 3 set, reads GET_MAX_DATAGRAM_SIZE
  and writes SET if they differ.
- The MTU starts at 1500 and becomes min(mtu, max datagram - 14). A larger wMaxSegmentSize does not raise the default
  MTU; it raises max_mtu, so the host can set an MTU up to wMaxSegmentSize - 14. With a raised MTU, dwNtbOutMaxSize
  must grow with it or OUT datagrams over about 2000 bytes would not fit an NTB, which is why it follows
  `NET_MAX_SEGMENT`.
- At SuperSpeed an OUT NTB of the default build is at most 2048 bytes and never padded; at high speed `cdc_ncm` pads
  NTBs over 512 bytes to dwNtbOutMaxSize. A full NTB fills its buffer and commits without a short packet
  (`cdc_ncm` sends no ZLP).

## DMA heap

With `fx3_mem_map.patch` applied to SDK 1.3.5 (512 KiB part), the memory map is:

| region | base | size |
|---|---|---|
| code | 0x40003000 | 212 KiB |
| data | 0x40038000 | 32 KiB |
| newlib heap | 0x40040000 | 16 KiB |
| driver heap (thread stacks, SDK structures) | 0x40044000 | 32 KiB |
| **DMA buffer heap** (`CyU3PDmaBufferAlloc`) | 0x4004C000 | **0x2C000 = 176 KiB** |
| 2-stage boot area (unused by the image) | 0x40078000 | 32 KiB |

The allocator in `cyfxtx.c` keeps a bitmap of 32-byte cache lines and allocates next-fit, at least 2 lines per block.
Consecutive blocks pack without a gap and line 0 is never handed out, so a block costs ceil(size / 32) lines and
5631 of the 5632 lines (180192 bytes) are usable. The error-detection header is only added after
`CyU3PBufMgrEnableChecks()`, which this firmware never calls. Within the SDK library only the USB driver's EP0 channel
allocates from this heap here (one channel without buffers, one with 2 x 512 bytes): the debug module is never
initialised and the device is not a USB host.

`B200_NET2=1` (the default) is for FPGA images that carry everything on the NCM pair: the heap goes to NCM and the
data pair keeps the minimum. `B200_NET2=0` builds the first net firmware, which keeps dma4's data pair. All sizes
are multiples of 32 bytes, so each block costs exactly its size. `b200_net.h` checks the total at compile time and
the logic test models the same heap.

| user | net (`B200_NET2=0`) | **net2 (default)** | `NET2_DATA_BUFS=2` | `NET_MAX_SEGMENT=8192` |
|---|---|---|---|---|
| SDK EP0 | 2 x 512 B | 2 x 512 B | 2 x 512 B | 2 x 512 B |
| data OUT 0x02 -> PIB 0 | 4 x 16 KiB | **1 x 16 KiB** | 2 x 16 KiB | 1 x 16 KiB |
| data IN PIB 1 -> 0x86 | 4 x 16 KiB | **1 x 16 KiB** | 2 x 16 KiB | 1 x 16 KiB |
| NCM notification | 2 x 64 B | 2 x 64 B | 2 x 64 B | 2 x 64 B |
| NCM IN PIB 3 -> 0x88 | 2 x 16 KiB | **4 x 16 KiB** | 4 x 16 KiB | 4 x 16 KiB |
| NCM OUT 0x04 -> PIB 2 | 2 x 2 KiB | **4 x 2 KiB** | 4 x 2 KiB | 4 x 9 KiB |
| total | 169088 B | **107648 B** | 140416 B | 136320 B |
| free of 180192 | 11104 B | **72544 B** | 39776 B | 43872 B |

- Data pair: one buffer per direction is the minimum for an AUTO channel. The buffers stay 16 KiB because an FPGA
  image may still write 16 KiB blocks on the data thread, and a smaller IN buffer would overrun. Such an image keeps
  working on net2 at lower stream throughput: GPIF fill and USB drain alternate on one buffer. The count is the
  `dma_buffer_count` default, so B200_VREQ_SET_CONFIG can still change it.
- NCM IN: 4 x 16 KiB, one IN NTB per buffer (16 KiB is the FPGA's GPIF block). NCM OUT: 4 buffers of one OUT NTB each.

The NCM data channels are created on SET_INTERFACE alt 1 and destroyed on alt 0 and on CLEAR_FEATURE; they are always
the last allocations, so a destroy and create cycle reuses the same hole. If allocation still fails (for example
after B200_VREQ_SET_CONFIG enlarged the data pair), the IN channel falls back to one buffer; a failure is counted in
GET_NET_INFO and leaves the data interface without channels (the endpoints NAK).

## Vendor requests

Two vendor request numbers, unused by the vendor firmware and the UHD host (class requests with the same bRequest
values carry type bits 0x20, never 0x40, so they cannot collide). The vendor-only firmware stalls both.

- **0x85 GET_NET_INFO** (device to host): state and counters, below. The firmware answers min(wLength, its length).
- **0x86 SET_NET_CARRIER** (host to device, no data stage): wValue 1 turns the carrier on, 0 off. On is stalled
  unless the FPGA is configured (state RUNNING), the NTB input size is 16384 and the device is configured. The host
  sends 1 once it knows the loaded FPGA image serves the NCM pair.

### GET_NET_INFO

Little-endian. No byte changes meaning between versions, so a host asking for fewer bytes reads exactly what it read
from an older firmware. The magic 0x544E474D ("MGNT" in memory order) identifies the reply.

Version 1, bytes 0..47 (the whole reply with `B200_NET2=0`):

| bytes | content |
|---|---|
| 0 | u32 magic 0x544E474D |
| 4 | u16 version |
| 6 | u16 length |
| 8 | u32 features: bit 0 NCM function, bit 1 layout B, bit 2 net2 heap (bytes 48..63 present), bit 3 build identity (bytes 64..79 present) |
| 12 | carrier enabled |
| 13 | data interface alt setting |
| 14 | NCM data channels up |
| 15 | OUT channel armed |
| 16 / 17 | NCM IN / OUT buffers allocated |
| 18 | last carrier drop: 0 none, 1 host, 2 FPGA load, 3 GPIF reset, 4 USB reset or SET_CONFIGURATION, 5 DMA re-init |
| 19 | a refused NTB input size is in force |
| 20 | u32 carrier enables |
| 24 | u32 carrier drops |
| 28 | u32 SET_INTERFACE requests on the data interface |
| 32 | u32 CLEAR_FEATURE requests on NCM endpoints |
| 36 | u32 DMA allocation failures |
| 40 | u32 notifications committed |
| 44 | u32 host NTB input size |

Version 2 (64 bytes, net2) appends:

| bytes | content |
|---|---|
| 48 | heap generation: 2 |
| 49 | data-pair buffers per direction, as created |
| 50 | u16 wMaxSegmentSize |
| 52 | u32 dwNtbOutMaxSize |
| 56 | u16 NCM OUT buffer size |
| 58 / 59 | NCM IN / OUT buffers configured (16 / 17 say how many were allocated) |
| 60 | u16 data-pair buffer size, as created |
| 62 | u16 host max datagram size (SET_MAX_DATAGRAM_SIZE) |

Version 3 (80 bytes) appends the build identity:

| bytes | content |
|---|---|
| 64 | u32 build id: the firmware tree's git commit, first 8 hex digits as a number (`git show` finds it); 0 if not given |
| 68 | u16 release, major << 8 \| minor: 0x0203 |
| 70 | u16 build flags: bit 0 settings-bus thread compiled out, bit 1 watchdog also cleared from a timer, bit 2 build id given, bit 3 tree had uncommitted changes |
| 72 | u16 NCM IN buffer size |
| 74 | data-pair buffers per direction asked for (`NET2_DATA_BUFS`; byte 49 is what was created) |
| 75 | 0 |
| 76 | u32 build date, YYYYMMDD as a decimal number; 0 if not given |

Earlier net2 releases (0x0200 to 0x0202) answer version 2 and carry no release word.

## Carrier gating

NETWORK_CONNECTION reports "disconnected" from SET_CONFIGURATION until SET_NET_CARRIER(1), so the host sends nothing
until the FPGA image that will parse it is loaded. The carrier drops again on the FPGA load requests 0x02
(BITSTREAM_START) and 0x55 (FPGA_CONFIG), handled in the USB thread before the FPGA thread tears GPIF down; on GPIF
reset (0x72); on USB reset, disconnect or SET_CONFIGURATION; on a DMA re-init (B200_VREQ_SET_CONFIG); on
SET_NET_CARRIER(0); and on a SET_NTB_INPUT_SIZE other than 16384.

Linux mostly honours the carrier (from the kernel source): `usbnet_probe` turns it off for `cdc_ncm`
(FLAG_LINK_INTR), and only a NETWORK_CONNECTION(1) notification turns it on; while it is off the qdisc stays
`noop_qdisc` and drops every packet, qdisc-bypass transmits are dropped, and usbnet submits no RX URBs. Two gaps
remain: a few microseconds between `register_netdev()` and the first carrier-off (the interface is not up then), and
URBs already submitted when the carrier drops. So the firmware also holds the NCM OUT channel: it is created at alt 1
but given a transfer only while the carrier is on (EP 0x04 NAKs until then), and every drop resets it, discarding
what it holds, and resets and restarts the IN channel, discarding NTBs from the previous FPGA image.
SET_NET_CARRIER(1) empties both before arming.

Notifications: CONNECTION_SPEED_CHANGE (16 bytes) then NETWORK_CONNECTION (8 bytes), speed first as CDC-NCM 7.1 asks.
On every carrier change the notification channel is reset first, so a queued "connected" can never be read after a
drop. `net_tick` (main thread, every second) re-queues the pair into free buffers only.

## Requests on the NCM interfaces

- SET_INTERFACE acts only on the NCM data interface. Alt 1 enables 0x04 and 0x88, creates the IN channel (PIB 3 to
  UIB consumer 8) and the OUT channel (UIB producer 4 to PIB 2), starts IN and arms OUT only with the carrier. Alt 0
  destroys both and disables the endpoints. The data pair's channels are never touched.
- CLEAR_FEATURE(ENDPOINT_HALT) on 0x04, 0x88 or 0x83 resets only that NCM channel (0x04 is re-armed only with the
  carrier); 0x02 and 0x86 keep the vendor handling.
- Class requests to the communication interface: GET_NTB_PARAMETERS, GET/SET_NTB_FORMAT (16-bit only),
  GET/SET_NTB_INPUT_SIZE, GET/SET_MAX_DATAGRAM_SIZE, GET/SET_CRC_MODE (off only), SET_ETHERNET_PACKET_FILTER (acked).
  Everything else stalls.
- SET_NTB_INPUT_SIZE cannot be refused by value: the SDK completes the status stage together with the data stage
  (`CyU3PUsbGetEP0Data`). A wrong length is stalled; a value other than 16384, or a nonzero wNtbInMaxDatagrams, is
  recorded, drops the carrier and blocks SET_NET_CARRIER(1) until 16384 is set again or the device re-enumerates.
  Without carrier the host has no RX URBs outstanding, so no 16 KiB NTB can land in a smaller URB.

Threads: all NCM channel and state work takes `net_lock`: the USB driver thread (callbacks, vendor and class
requests), the re-enumeration thread (DMA re-init) and the main thread (`net_tick`). The FPGA thread never touches
NCM handles.

A vendor host that claims interfaces 1..4 with libusb auto-detach unbinds `cdc_ncm`, leaves the data interface at alt
0 and cannot reach 0x04 or 0x88 at all: usbfs only knows the endpoints of the active alt setting and refuses a
transfer to them (ENOENT, which libusb reports as LIBUSB_ERROR_IO) before anything reaches the bus. Such a host must
leave the control pair alone on net firmware. The firmware itself survives the sequence (bind, auto-detach, FPGA
load, GPIF reset) with the NCM channels absent; the logic test replays it.

## The settings bus

Net builds leave out the settings-bus thread (`ENABLE_FPGA_SB`). That thread copies the USB event log to the FPGA over
the bit-banged settings bus, at the main thread's priority and without a time slice. Under sustained host-to-board
NCM traffic the event log keeps moving, the copy never ends, and the main thread, which clears the watchdog, stops
running: from about 1000 datagrams/s the 1.5 s hardware watchdog reset the chip into the bootloader. Only the stock
FPGA image reads the settings bus, and the stock image cannot drive the NCM function.

## Watchdog

The main thread (priority 8) clears the 1.5 s hardware watchdog every 500 ms. Even without the settings-bus thread it
can miss the CPU for longer than that under sustained host-to-board NCM traffic: at about 2000 datagrams/s the chip
reset after tens of seconds. Each OUT datagram costs one USB transfer and one DMA buffer, and the SDK's threads below
priority 8 do that work; which part of it starves the main thread is not attributed.

Net builds therefore also clear the watchdog from a 375 ms ThreadX timer. The timer thread sits above every
application thread, so thread-level starvation cannot stop the clear, while an interrupt storm or a dead kernel still
resets the chip, which is what the watchdog is for. With the timer, sustained floods from 1 k to 40 k datagrams/s
(3 s each) ran without a reset.

## Building

Build as the vendor firmware (`../README.md`): `make` in `firmware/` with the FX3 SDK set up. The switches are make
variables:

| variable | default | effect |
|---|---|---|
| `B200_NET` | 1 | 0 builds the vendor-only firmware (dma4) |
| `NET_LAYOUT_B` | 1 | 0 builds layout A |
| `NET_MAC_ADDR` | 02B210000001 | iMACAddress, 12 hex digits |
| `B200_NET2` | 1 | 0 builds the first net firmware (dma4's data pair) |
| `NET2_DATA_BUFS` | 1 | data-pair buffers per direction on net2 |
| `NET_MAX_SEGMENT` | 1514 | wMaxSegmentSize (1514 to 8192) |
| `NET_NTB_OUT_MAX` | from `NET_MAX_SEGMENT` | dwNtbOutMaxSize |
| `NET_BUILD_ID` | unset (0) | build id, 8 hex digits |
| `NET_BUILD_DATE` | unset (0) | YYYYMMDD |
| `NET_BUILD_DIRTY` | 0 | 1 if the tree had uncommitted changes |
| `NET_IMAGE_TAG` | b200-net2 | first word of the image string |

With `B200_NET2=1` the image contains the string "<tag> seg=... ntbout=... ncmin=... ncmout=... data=... sb=0
wdt=timer rel=2.3 id=<8 hex digits>" for tools that classify a hex file; `<tag>` is `NET_IMAGE_TAG`. To identify a
build from git:

    make NET_BUILD_ID=$(git rev-parse --short=8 HEAD) NET_BUILD_DATE=$(date +%Y%m%d) \
         NET_BUILD_DIRTY=$(git diff --quiet HEAD && echo 0 || echo 1)

## Testing

`net-test/` checks the firmware without a board:

    make -C net-test check FX3FWROOT=<FX3 SDK firmware directory> [BUILDS=<dir>]

- `test_net_logic.c` compiles the real `b200_net.c` for the host against the SDK headers, with the SDK calls replaced
  by a model: DMA channels, the heap above, endpoints and EP0. A call on a channel that does not exist counts as a
  failure. It checks the class request bytes, carrier gating (the OUT channel never runs without the carrier, across
  enable, FPGA load, GPIF reset, CLEAR_FEATURE, SET_NTB_INPUT_SIZE, DMA re-init and SET_CONFIGURATION), the
  notification order, heap use, the one-buffer fallback, high-speed sizes and the vendor-host sequence above. It
  builds once per configuration.
- `test_net_desc.py` reads the descriptors out of a linked ELF and parses them as the Linux USB core and `cdc_ncm`
  bind: the class match including the vendor-class rule, IAD, union and functional descriptors, endpoints per speed,
  iMACAddress format (`--mac` checks the value), and the data alt settings; the data pair's bytes against the dma4
  ELF, layout B's interfaces 0..2 byte for byte, and the device descriptor differing from dma4's only in the class
  bytes. `check` runs it on whichever firmware builds exist under `BUILDS` (default `OUT`): `b-dma4`, `b-netA`,
  `b-netB`, `b-net2`, `b-net2d2` (`NET2_DATA_BUFS=2`) and `b-net2s8k` (`NET_MAX_SEGMENT=8192`); the net2
  builds are also compared with layout B's descriptors (only wMaxSegmentSize may differ).

## Hardware status

Run on a B210-class board (OpenSourceSDRLab B210 Kintex-7, CYUSB3014) with an XC7K325T FPGA image that implements the
NCM framing, on Linux with the stock `cdc_ncm`:

- Layout B enumerates, `cdc_ncm` binds and holds the carrier off until SET_NET_CARRIER(1), and the data pair keeps
  working beside it. Board-to-host NTBs on GPIF thread 3 reach the host interface, and host-to-board datagrams
  reach the FPGA.
- net2: the four 16 KiB NCM IN and four 2 KiB OUT buffers allocate on the real heap. A full control plane and
  sample streams ran over IPv6/UDP, the host configured by router advertisements from the board alone, and floods up
  to 40 k datagrams/s ran without a reset.

Not run on hardware:

- Layout A, full-speed and high-speed operation.
- `NET_MAX_SEGMENT=8192` with a host MTU above 1500 (the FPGA side must accept the larger NTBs first), and
  `NET2_DATA_BUFS=2`.
- The `NET_MAC_ADDR` option and the build identity (version 3 reply): checked offline only.

## net3: no vendor data pair (B200_NET3)

`make B200_NET3=1` (the default on this branch; needs B200_NET2) drops the vendor data pair: no interfaces holding
EP 0x02 / 0x86, no DMA channels from or to PIB sockets 0 / 1, and none of the paths that reset, flush or clear them.
The configuration is the NCM function alone: IAD, if0 CDC communications, if1 CDC data (alt 0 empty, alt 1 the bulk
pair 0x04 / 0x88). An FPGA image that still writes or reads GPIF threads 0 / 1 gets no socket behind them, so images
that use the data pair cannot run on this firmware. The 32 KiB the data pair held stay free (NET_IN_BUF_COUNT=6 would
use them for NCM IN). GET_NET_INFO reports release 0x0300, feature bit 5 (no data pair), and 0 data-pair buffers in
[49] / [60] / [74]. `B200_NET3=0` rebuilds net2.3.

## DFU (net3): no vendor requests

net3 builds answer no B200 vendor request at all (every one is stalled): no bitstream requests, FPGA status, hashes
(alternate 0's name instead), GPIF reset (the NCM function reset instead) or FX3 reset, EEPROM access, SET_CONFIG, log
or counter reads, GET_NET_INFO, SET_NET_CARRIER, GET_PART_INFO. In their place is a USB DFU 1.1 interface, if2 after
the NCM function: class FE / subclass 01 / protocol 02 (DFU mode, always: there is no run-time mode), no endpoints, functional descriptor bmAttributes 0x0D (download, manifestation
tolerant, will detach; no upload), wDetachTimeOut 1000 ms, wTransferSize `DFU_XFER_SIZE` (default 4096, a make variable), bcdDFUVersion 1.10.
Linux binds no driver to it; `dfu-util` (or any DFU 1.1 host) talks to it through usbfs.

**Alternate setting 0: FPGA bitstream.** The first DFU_DNLOAD block starts a configuration session in the FPGA thread
(the same PROGRAM_B / INIT_B / slave serial / DONE sequence as the vendor path, carrier dropped first). DFU_GETSTATUS
answers dfuDNBUSY (bwPollTimeout 20 ms) until INIT_B is high, then writes the held block to the SPI port and answers
dfuDNLOAD-IDLE. Blocks after DONE are discarded (bitstream padding). After the zero-length DNLOAD, DFU_GETSTATUS
answers dfuMANIFEST (100 ms) until GPIF runs, then dfuIDLE. Failures: INIT_B never high -> errERASE, DONE never high ->
errNOTDONE, SPI write -> errWRITE; dfuERROR until DFU_CLRSTATUS. DFU_ABORT or a bus reset leaves a begun session to
time out in the FPGA thread (the FPGA stays unconfigured). Load: `dfu-util -d 2500:0020 -a 0 -D image.bin` (the raw
bitstream, as the vendor path took it; a DFU suffix, if present, is stripped by dfu-util).

**Carrier.** The NCM carrier follows the FPGA: on when the FPGA thread has started GPIF after DONE (and the host's NTB
input size is 16384), off when a load begins; a SET_CONFIGURATION brings it back by itself if the FPGA still runs. The
firmware cannot tell an image that serves the NCM pair from one that does not: loading a non-NCM image gives a carrier
over a function nothing answers.

The DFU state machine is b200_dfu.c; it reaches the hardware only through `dfu_hook_*` (b200_main.c), so
net-test/test_dfu_logic.c runs it against a model.

### Firmware alternate (DFU alternate setting 1)

Alternate setting 1 replaces the running FX3 firmware without the boot ROM's USB loader. The download is a Cypress
boot image (the format the ROM reads from I2C / SPI: "CY", bImageCTL with bit 0 clear, type 0xB0, records
{words, address, data}, a { 0, entry } record and the sum of the data words), parsed as it arrives. Every record must
land in the I-TCM (below 0x4000) or in system RAM below 0x40040000 (code and data of this memory map); the staged copy
lives above: the 2-stage boot area 0x40078000..0x4007F000 first (28 KiB, unused because the ROM loads this firmware
directly), then 4 KiB DMA heap buffers. Taking the first chunk stops the NCM function (carrier off, its channels and
their 72 KiB of buffers freed); an abort, an error or a bus reset gives the chunks back and starts NCM again. Capacity
is about 28 KiB + the free buffer heap (~175 KiB with NCM stopped); the net3 image is ~182 KiB, so an image much
larger than today's is refused with errADDRESS before anything is overwritten.

Manifestation: after the zero-length DNLOAD the next DFU_GETSTATUS answers dfuMANIFEST (bwPollTimeout 500 ms) and arms
a 50 ms one-shot timer. The timer callback masks interrupts, copies an 80-byte position-independent stub and the
segment table into the top 4 KiB of RAM, and runs the stub: it copies every staged segment into place, writes the entry
to 0x40000000 and sets GCTL WARM_BOOT with HARD_RESET_N cleared, exactly the write CyU3PDeviceReset(CyTrue) makes
(SDK source cyu3device.c). The chip resets every block but keeps RAM; the boot ROM's warm boot jumps to the word at
0x40000000; the new firmware's startup clears its BSS and runs from scratch, so its .data comes from the image just
copied (unlike a warm reset of the same image). The device drops off the bus and re-enumerates as the new firmware.
The alternate is not manifestation tolerant: dfu-util 0.11 prints "unable to read DFU status" for the status read
that finds the device gone and still exits 0, so a host should check the re-enumerated firmware's identity.

What this rests on (read, not measured): the ROM's warm-boot path jumping to 0x40000000 for any image, not only the one
that set it; nothing else in the ROM checking the image on a warm boot.

### Identity in the DFU alternate names

With the vendor requests gone, the firmware's identity is in the iInterface strings of the DFU alternates (string
indexes 5 and 6), which any USB lister prints without opening the device (`dfu-util -l`, `lsusb -v`):

    alt 0  "FPGA bitstream"                                            (no image known to run)
           "FPGA bitstream running sha256=<8 hex> bytes=<n>"          (after a DFU load reached DONE + GPIF)
    alt 1  "FX3 firmware <NET_IMAGE_TAG> rel=3.0 id=<build id> date=<YYYYMMDD>[ dirty] part=CYUSB3014 sdk=1.3.5 sysclk=403200000 feat=0xef"

The tag, release, build id and date are the image string's (GET_NET_INFO before); part, SDK and SYS_CLK are what
GET_PART_INFO returned; `feat` is GET_NET_INFO's feature word, low byte, in hex (0xef on net3: NCM, layout B, net2
heap, build info, bit 5 no vendor data pair, bit 6 alternate 0 names the running bitstream, bit 7 by its SHA-256;
builds 751f20c..bef9491 said 0x6f and named a different hash as `hash=`). The string is built at start-up (at most 126 characters). Hosts identify a running net3
firmware by it: the build id equals the one in the image string of the .hex it was built with.

**Which bitstream runs** (alternate 0's name). The vendor builds kept a host-supplied hash (SET_FPGA_HASH /
GET_FPGA_HASH) so a host could skip loading an image that already runs. net3 computes the image's name itself: the
SHA-256 (FIPS 180-4, b200_sha256.c) of every byte of the alternate 0 download, padding after DONE included, so it
equals the SHA-256 of the file sent; the name carries the first 4 digest bytes as 8 hex digits, the first 8 digits
`sha256sum` prints, which is also what the host's image ledger records as an image's `fpga_hash`. When manifestation
completes (DONE, GPIF running) alternate 0's name becomes `FPGA bitstream running sha256=<8 hex> bytes=<n>` (feature
bit 6 in alternate 1's `feat` tells a host that the plain `FPGA bitstream` means "nothing known to run", not an older
net3 build that never names; bit 7 says the name is the SHA-256 form); it goes back to `FPGA bitstream` when the
next download begins (whatever its outcome) and at every firmware start (an FX3 reset or an alternate 1 jump forgets
it, though the FPGA may still be configured: the host then loads again, which is safe). The driver keeps the string's
pointer, so the next GET_DESCRIPTOR returns the new name; it is changed only on the USB thread, which also serves
GET_DESCRIPTOR. What it cannot see: the FPGA losing its configuration by other means (JTAG, a supply dip on the FPGA
alone); a host should still check that the image answers before trusting it.

*Cost of the hash.* It runs on the USB thread inside each DNLOAD (4096 bytes, 64 SHA-256 blocks). `compress` is built
at -O2 whatever the build level (the firmware builds -O0 with DEBUG). In the fx3-build.sh build (CodeSourcery gcc 4.8,
arm926ej-s) it is ~3,500 instructions per 64-byte block (16 unscheduled rounds ~29 each, 48 scheduled rounds ~58, the
byte loads ~190), of which ~1,250 are loads/stores: the eight working variables and the schedule do not fit the free
registers. Estimated, not measured on the chip: the D-cache is off (CyU3PDeviceCacheControl(CyTrue, CyFalse, CyFalse)),
so every load/store goes to SYSMEM; at 1 cycle per ALU instruction and 3-5 per memory access that is ~6,000-8,500
cycles per block, 1.9-2.7 ms per 4 KiB DFU block at the 201.6 MHz CPU clock, 4.5-6.4 s over a 9.6 MB bitstream
(2,343 blocks). The load itself takes at least ~6.2 s (per block 1.64 ms of 20 MHz SPI plus the 1 ms sleep after it),
so the hash makes a full load roughly 1.7-2x as long; a load the name lets the host skip costs nothing. The first board
load gives the real figure (the "dfu: FPGA running" log line and the host's load time). If it matters:
hash in the 1 ms sleep after each SPI write (the sleep only lets the SPI FIFO drain), or an assembly `compress`.

### GPIF restart: the NCM function reset

TOGGLE_GPIF_RESET went with the vendor requests. Its job, restarting the FPGA's GPIF side without reloading the FPGA
(reset line pulse, GPIF state machine restart, DMA channels reset, endpoints flushed: `reset_gpif`), now hangs on a
standard event instead of a request: CDC-NCM 1.0 section 7.2 has the host reset the function by selecting
alternate setting 0 of the data interface, and on net3 that reset includes the FPGA-facing half of the function. When
the data interface goes to alternate 0 while an FPGA runs (`g_fx3_state` RUNNING), the firmware runs `reset_gpif` and
then lets the carrier follow the still-running FPGA again (it is up once the host selects alternate 1). Nothing happens
while no FPGA runs or a load is in progress.

Who triggers it: Linux cdc_ncm selects alternate 0 at every bind, before alternate 1 (cdc_ncm_bind_common toggles
the setting "to force a reset"), and the USB core selects alternate 0 when it unbinds a driver from a non-zero
alternate. So each enumeration with a running FPGA (a host reboot or replug with the board powered) restarts GPIF, and
a host program that wants a restart without root does a USB port reset (libusb_reset_device / USBDEVFS_RESET): the
kernel unbinds cdc_ncm (it has no pre/post-reset hooks), resets the port and binds it again. The netdev is re-created
(same MAC, so the same predictable name); the FPGA's configuration and everything outside its gpif domain stay as they
were. Like the vendor request, `reset_gpif` runs on the USB thread and sleeps its 10 ms settling time there.

Not verified on hardware: that the SDK delivers the SET_INTERFACE event for alternate 0 in every case listed, and the
time from the port reset to the carrier.

### DFU_DETACH: back to the boot ROM

DFU_DETACH resets the chip into the Cypress USB boot loader: the same `CyU3PDeviceReset(CyFalse)` the RESET_DEVICE
vendor request made, run from a timer 50 ms after the request so its status stage goes out first. It is accepted in
every DFU state (a download in progress is abandoned), so a host can always fall back to the ROM loader and a .hex,
whatever this firmware's DFU state. This bends DFU 1.1: the interface is always in DFU mode, where the spec has no
DETACH (it belongs to run-time mode and means "re-enumerate in DFU mode"); here it means "leave this firmware".
bitWillDetach is set because the device leaves the bus by itself: the host must not wait for or send a bus reset.
`dfu-util -e` sends DFU_DETACH (how it treats a device that already reports DFU mode is not checked here).

### EEPROM and MAC

No EEPROM request and no EEPROM alternate: nothing writes the board EEPROM. It is read only, by the boot ROM and by
this firmware's start-up (VID/PID and the serial number for the descriptors), exactly as before.

The iMACAddress stays the `NET_MAC_ADDR` build option (the EEPROM is not consulted); a build script that keeps a
record of each image should store the MAC it built with.

