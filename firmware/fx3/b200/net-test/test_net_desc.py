#!/usr/bin/env python3
"""Offline check of the net firmware's descriptors, read out of the LINKED ELF (the bytes the FX3 serves), parsed the
way the Linux USB core and cdc_ncm bind (written from the specs and the kernel source, sharing no code with the
firmware):

  - device descriptor: class EF/02/01 (never 0xFF: drivers/usb/core/driver.c usb_match_one_id_intf ignores the
    interface class of a vendor-class device, so cdc_ncm's generic USB_INTERFACE_INFO entry would never match),
    VID/PID placeholder as the vendor firmware (dma4; patched from the EEPROM at run time), bcdDevice, strings,
    1 configuration;
  - each configuration (SS/HS/FS): wTotalLength, bNumInterfaces, interface/alt numbering, the IAD covering the CDC
    pair, the comm interface 02/0D/00 with header -> union -> Ethernet -> NCM functional descriptors
    (cdc_parse_cdc_header), union control/subordinate numbers, the interrupt IN (cdc_ncm_find_endpoints on the
    control interface), the data interface alt 0 empty / alt 1 bulk IN 0x88 + OUT 0x04 (CDC data, protocol NTB),
    the iMACAddress string (12 hex digits, usbnet_get_ethernet_addr);
  - the data pair (0x02 / 0x86): endpoint and SS companion bytes identical to dma4's, the vendor interface(s) that
    carry it, and what a host that claims the vendor interfaces 1..4 with auto-detach will meet.

usage: test_net_desc.py NET_ELF DMA4_ELF [--layout A|B] [--max-segment N] [--mac HEX12] [--vs-net OTHER_NET_ELF]
  --max-segment: the wMaxSegmentSize the build was made with (net2's NET_MAX_SEGMENT; default 1514)
  --mac: the iMACAddress the build was made with (NET_MAC_ADDR); without it only the format is checked
  --vs-net: also compare every descriptor symbol (name containing "desc") byte for byte with another net ELF and list
            the differences (net2 vs net: none expected unless --max-segment differs)
"""
import struct, sys

fails = 0
MAX_SEGMENT = 1514
def check(cond, msg):
    global fails
    if not cond:
        fails += 1
        print("FAIL:", msg)


class Elf:
    """Just enough ELF32-LE: symbol -> bytes of its initialised data."""
    def __init__(self, path):
        self.b = b = open(path, "rb").read()
        assert b[:4] == b"\x7fELF" and b[4] == 1 and b[5] == 1, path
        shoff, = struct.unpack_from("<I", b, 0x20)
        shentsize, shnum, shstrndx = struct.unpack_from("<HHH", b, 0x2E)
        self.sh = [struct.unpack_from("<IIIIIIIIII", b, shoff + i * shentsize) for i in range(shnum)]
        self.syms = {}
        self.objects = set()                                # STT_OBJECT symbols (data, not code)
        for s in self.sh:
            if s[1] == 2:                                   # SHT_SYMTAB
                strtab = self.sh[s[6]]
                for k in range(s[5] // 16):
                    name, value, size, info, other, shndx = struct.unpack_from("<IIIBBH", b, s[4] + 16 * k)
                    end = b.index(b"\0", strtab[4] + name)
                    self.syms[b[strtab[4] + name:end].decode()] = (value, size)
                    if info & 0xF == 1: self.objects.add(b[strtab[4] + name:end].decode())

    def data(self, name):
        value, size = self.syms[name]
        for s in self.sh:
            if s[1] == 1 and s[3] <= value < s[3] + s[5] and s[2] & 2:    # PROGBITS, SHF_ALLOC
                off = s[4] + value - s[3]
                return self.b[off:off + size]
        raise KeyError(name)


def split(raw):
    out, i = [], 0
    while i < len(raw):
        ln = raw[i]
        check(ln >= 2 and i + ln <= len(raw), "descriptor at %d overruns" % i)
        if ln < 2: break
        out.append(raw[i:i + ln]); i += ln
    return out


def parse_config(raw, speed):
    """-> (descs, ifs, iads): ifs[(num, alt)] = {"if", "extra", "eps": [[ep, comp]]} as usb_parse_interface sees it
    (class descriptors between an interface descriptor and its first endpoint are the interface's extra)."""
    total = struct.unpack_from("<H", raw, 2)[0]
    check(len(raw) == total, "%s: wTotalLength %d != %d bytes" % (speed, total, len(raw)))
    descs = split(raw)
    check(descs[0][1] == 2 and len(descs[0]) == 9, "%s: config header" % speed)
    ifs, iads, cur = {}, [], None
    for d in descs[1:]:
        ty = d[1]
        if ty == 4:
            check(len(d) == 9, "interface descriptor length")
            cur = (d[2], d[3]); check(cur not in ifs, "%s: duplicate interface %s" % (speed, cur))
            ifs[cur] = {"if": d, "extra": [], "eps": []}
        elif ty == 5:
            check(len(d) == 7, "endpoint descriptor length")
            ifs[cur]["eps"].append([d, None])
        elif ty == 0x30:
            check(speed == "ss", "companion outside SuperSpeed")
            check(ifs[cur]["eps"] and ifs[cur]["eps"][-1][1] is None, "companion not right after an endpoint")
            ifs[cur]["eps"][-1][1] = d
        elif ty == 0x0B:
            check(len(d) == 8, "IAD length"); iads.append(d)
        else:
            check(cur is not None and not ifs[cur]["eps"], "%s: class descriptor %02x after endpoints" % (speed, ty))
            ifs[cur]["extra"].append(d)
    for (n, a), v in ifs.items():
        check(v["if"][4] == len(v["eps"]), "%s: if%d alt%d bNumEndpoints %d != %d" % (speed, n, a, v["if"][4], len(v["eps"])))
        if speed == "ss":
            check(all(c is not None for e, c in v["eps"]), "%s: if%d alt%d endpoint without companion" % (speed, n, a))
    nums = {n for n, a in ifs}
    check(descs[0][4] == len(nums), "%s: bNumInterfaces %d != %d" % (speed, descs[0][4], len(nums)))
    check(nums == set(range(len(nums))), "%s: interface numbers %s not 0..n-1" % (speed, sorted(nums)))
    return descs, ifs, iads


def usb_match_cdc_ncm(dev, intf):
    """drivers/usb/core/driver.c usb_match_one_id_intf for cdc_ncm's generic entry
    USB_INTERFACE_INFO(USB_CLASS_COMM, USB_CDC_SUBCLASS_NCM, USB_CDC_PROTO_NONE) (no VID in the entry)."""
    if dev[4] == 0xFF: return False                         # vendor-class device: interface class never checked
    return tuple(intf[5:8]) == (0x02, 0x0D, 0x00)


def check_ncm(dev, ifs, iads, speed, comm, data, mac_index):
    matches = [n for (n, a), v in ifs.items() if a == 0 and usb_match_cdc_ncm(dev, v["if"])]
    check(matches == [comm], "%s: cdc_ncm would probe interfaces %s (want [%d])" % (speed, matches, comm))
    check(len(iads) == 1, "%s: %d IADs" % (speed, len(iads)))
    if iads:
        a = iads[0]
        check(tuple(a[2:7]) == (comm, 2, 0x02, 0x0D, 0x00), "%s: IAD first %d count %d class %02x/%02x/%02x" %
              ((speed,) + tuple(a[2:7])))
    c = ifs.get((comm, 0))
    check(c is not None and (comm, 1) not in ifs, "%s: comm interface %d alt 0 only" % (speed, comm))
    if c is None: return
    check(tuple(c["if"][4:8]) == (1, 0x02, 0x0D, 0x00), "%s: comm interface class 02/0d/00 with 1 endpoint" % speed)
    subs = [d[2] for d in c["extra"] if d[1] == 0x24]
    check(subs == [0x00, 0x06, 0x0F, 0x1A], "%s: functional descriptors %s" % (speed, subs))
    if len(c["extra"]) != 4: return
    hdr, uni, eth, ncm = c["extra"]
    check(len(hdr) == 5 and struct.unpack_from("<H", hdr, 3)[0] == 0x0110, "CDC header 1.10")
    check(len(uni) == 5 and uni[3] == comm and uni[4] == data, "%s: union %d -> %d (want %d -> %d)" %
          (speed, uni[3], uni[4], comm, data))
    check(len(eth) == 13, "ethernet FD length")
    imac, stats, maxseg, nmc, npf = struct.unpack_from("<BIHHB", eth, 3)
    check(imac == mac_index and maxseg == MAX_SEGMENT and nmc == 0 and stats == 0,
          "ethernet FD fields (wMaxSegmentSize %d, want %d)" % (maxseg, MAX_SEGMENT))
    check(len(ncm) == 6 and struct.unpack_from("<H", ncm, 3)[0] == 0x0100, "NCM FD version 1.00")
    check(ncm[5] == 0x09, "NCM caps 0x09 (packet filter + max datagram size; no CRC, no NetAddress, no 8-byte NTB input size)")
    (ep, comp), = c["eps"]
    check(ep[2] == 0x83 and ep[3] & 3 == 3 and struct.unpack_from("<H", ep, 4)[0] == 16,
          "%s: interrupt IN 0x83 / 16 bytes" % speed)
    check(ep[6] == (0x10 if speed == "fs" else 0x08), "%s: bInterval %d" % (speed, ep[6]))
    if speed == "ss":
        check(comp[2] == 0 and comp[3] == 0 and struct.unpack_from("<H", comp, 4)[0] == 16, "interrupt companion")
    d0, d1 = ifs.get((data, 0)), ifs.get((data, 1))
    check(d0 is not None and d1 is not None and (data, 2) not in ifs, "%s: data interface %d alts 0/1" % (speed, data))
    if d0 is None or d1 is None: return
    check(tuple(d0["if"][4:8]) == (0, 0x0A, 0, 1) and not d0["eps"], "%s: data alt 0 no endpoints" % speed)
    check(tuple(d1["if"][4:8]) == (2, 0x0A, 0, 1), "%s: data alt 1 CDC data / NTB protocol / 2 endpoints" % speed)
    mps = {"ss": 1024, "hs": 512, "fs": 64}[speed]
    addrs = sorted(e[0][2] for e in d1["eps"])
    check(addrs == [0x04, 0x88], "%s: NCM bulk endpoints %s (want 0x04, 0x88)" % (speed, [hex(x) for x in addrs]))
    for e, comp in d1["eps"]:
        check(e[3] & 3 == 2 and struct.unpack_from("<H", e, 4)[0] == mps and e[6] == 0, "%s: bulk %02x" % (speed, e[2]))
        if speed == "ss":
            check(comp[2] == 7 and comp[3] == 0, "%s: %02x companion burst 8 (dma4's ctrl pair), no streams" % (speed, e[2]))


def dma4_endpoints(raw):
    """{ep address: (endpoint bytes, companion bytes or None)} of a dma4 configuration"""
    out, last = {}, None
    for d in split(raw):
        if d[1] == 5: last = d[2]; out[last] = (d, None)
        elif d[1] == 0x30: out[last] = (out[last][0], d)
    return out


def main(argv):
    global MAX_SEGMENT
    layout = "A"; vs = None; mac_want = None
    if "--mac" in argv:
        i = argv.index("--mac"); mac_want = argv[i + 1]; del argv[i:i + 2]
    if "--layout" in argv:
        i = argv.index("--layout"); layout = argv[i + 1].upper(); del argv[i:i + 2]
    if "--max-segment" in argv:
        i = argv.index("--max-segment"); MAX_SEGMENT = int(argv[i + 1]); del argv[i:i + 2]
    if "--vs-net" in argv:
        i = argv.index("--vs-net"); vs = argv[i + 1]; del argv[i:i + 2]
    net, dma4 = Elf(argv[1]), Elf(argv[2])
    comm, data = (1, 2) if layout == "A" else (3, 4)

    # device / qualifier
    for name, base in (("net_usb3_dev_desc", "common_usb3_dev_desc"), ("net_usb2_dev_desc", "common_usb2_dev_desc")):
        d, b = net.data(name), dma4.data(base)
        check(len(d) == 18 and d[0] == 18 and d[1] == 1, name)
        check(tuple(d[4:7]) == (0xEF, 0x02, 0x01), "%s: class %02x/%02x/%02x (want EF/02/01)" % ((name,) + tuple(d[4:7])))
        check(d[:4] + d[7:] == b[:4] + b[7:], "%s: everything but the class bytes equals dma4's %s" % (name, base))
    q, qb = net.data("net_dev_qual_desc_"), dma4.data("common_dev_qual_desc")
    check(tuple(q[4:7]) == (0xEF, 0x02, 0x01) and q[:4] + q[7:] == qb[:4] + qb[7:], "device qualifier")
    check(net.data("common_usb_bos_desc") == dma4.data("common_usb_bos_desc"), "BOS unchanged")
    for sp in ("ss", "hs", "fs"):
        if "b200_usb_%s_config_desc" % sp in net.syms:      # unused in net; if linked, it must be dma4's untouched
            old = net.data("b200_usb_%s_config_desc" % sp)
            check(old == dma4.data("b200_usb_%s_config_desc" % sp), "dma4 %s config array untouched" % sp)

    dev = net.data("net_usb3_dev_desc")
    for sp in ("ss", "hs", "fs"):
        raw = net.data("net_usb_%s_config_desc" % sp)
        descs, ifs, iads = parse_config(raw, sp)
        check(tuple(descs[0][5:9]) == tuple(dma4.data("b200_usb_%s_config_desc" % sp)[5:9]),
              "%s: config value / attributes / power as dma4" % sp)
        check_ncm(dev, ifs, iads, sp, comm, data, 4)
        # the data pair
        ref = dma4_endpoints(dma4.data("b200_usb_%s_config_desc" % sp))
        got = {}
        for (n, a), v in ifs.items():
            for e, c in v["eps"]:
                if e[2] in (0x02, 0x86): got[e[2]] = (n, a, e, c)
        for ep in (0x02, 0x86):
            check(ep in got, "%s: endpoint %02x missing" % (sp, ep))
            if ep not in got: continue
            n, a, e, c = got[ep]
            check((e, c) == ref[ep], "%s: endpoint %02x bytes differ from dma4's" % (sp, ep))
            check(a == 0 and tuple(ifs[(n, 0)]["if"][5:8]) == (0xFF, 0, 0), "%s: %02x on a vendor interface" % (sp, ep))
        if layout == "A":
            check(got.get(0x02, (None,))[0] == 0 and got.get(0x86, (None,))[0] == 0, "%s: data pair on interface 0" % sp)
        else:
            d4 = split(dma4.data("b200_usb_%s_config_desc" % sp))
            mine = split(raw)
            # dma4's descriptors up to (not including) interface 3 == ours up to the IAD
            k = next(i for i, d in enumerate(d4) if d[1] == 4 and d[2] == 3)
            check(mine[1:k] == d4[1:k], "%s: interfaces 0..2 byte for byte dma4's" % sp)

    mac = net.data("net_mac_string_desc")
    check(mac[0] == len(mac) and mac[1] == 3, "iMACAddress string descriptor")
    s = mac[2:].decode("utf-16-le")
    check(len(s) == 12 and all(c in "0123456789ABCDEF" for c in s), "iMACAddress %r: 12 upper-case hex digits" % s)
    if mac_want: check(s == mac_want.upper(), "iMACAddress %r (want %s)" % (s, mac_want.upper()))
    check(int(s[:2], 16) & 2 and not int(s[:2], 16) & 1, "host MAC locally administered unicast")

    # what a host that claims the vendor interfaces 1..4 (libusb auto-detach) meets
    _, ifs, _ = parse_config(net.data("net_usb_ss_config_desc"), "ss")
    nums = sorted({n for n, a in ifs})
    n_eps = sum(len(v["eps"]) for v in ifs.values())
    d4eps = sum(1 for d in split(dma4.data("b200_usb_ss_config_desc")) if d[1] == 5)
    print("  layout %s: %d interfaces %s, %d endpoints over all alts (dma4: 5 interfaces, %d endpoints)" %
          (layout, len(nums), nums, n_eps, d4eps))
    check(n_eps != d4eps, "endpoint count over all alt settings tells net from dma4")
    missing = [i for i in range(1, 5) if i not in nums]
    ncm_ifs = [i for i in range(1, 5) if i in (comm, data)]
    print("  claim(1..4) with auto-detach: %s" % (
        "fails at interface %d (LIBUSB_ERROR_NOT_FOUND)" % missing[0] if missing else
        "succeeds and auto-detaches cdc_ncm from interfaces %s" % ncm_ifs))
    if vs:
        other = Elf(vs)
        names = sorted(n for n in net.objects | other.objects if "desc" in n)
        diffs = []
        def get(elf, n):
            try: return elf.data(n)
            except KeyError: return None                    # absent, or a symbol without initialised data
        names = [n for n in names if get(net, n) is not None or get(other, n) is not None]
        for n in names:
            a, b = get(net, n), get(other, n)
            if a != b:
                where = "only in one" if a is None or b is None else \
                    "bytes %s" % [i for i in range(max(len(a), len(b))) if i >= len(a) or i >= len(b) or a[i] != b[i]]
                diffs.append("%s: %s" % (n, where))
        print("  descriptor symbols vs %s: %d compared, %d differ%s" % (vs, len(names), len(diffs),
              "".join("\n    " + d for d in diffs)))
        if MAX_SEGMENT == 1514: check(not diffs, "descriptors identical to the other net ELF")
    print("all descriptor checks passed (layout %s)" % layout if not fails else "%d FAILED" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
