#!/usr/bin/env python3
"""Binary patch for QNX 7.1 devu-hcd-xhci.so on BCM2711/VL805.

VL805 applies 64-bit xHCI runtime/operational registers (ERSTBA, ERDP, CRCR,
DCBAAP) only when written as a pair of 32-bit MMIO stores (low, then high),
and BCM2711 drops the high dword of 64-bit stores. The stock 7.1 driver uses
`str x`. Replace those stores with stubs doing two 32-bit stores (lo, hi).

Stubs are placed in the unused xhci_dump_regs() code (reached only from the
debug PPS listener, which is not enabled).

Usage:
    patch-xhci71.py <stock devu-hcd-xhci.so> [output]
"""
import struct
import sys

CAVE = 0x6938

sites = []  # (addr, expected_word, n_orig_instr, stub_label, return_addr)

def enc_add_x_x_x(rd, rn, rm):
    return 0x8B000000 | (rm << 16) | (rn << 5) | rd

def enc_add_x_x_w_uxtw(rd, rn, rm):
    return 0x8B200000 | (rm << 16) | (2 << 13) | (rn << 5) | rd

def enc_add_imm(rd, rn, imm):
    return 0x91000000 | ((imm & 0xFFF) << 10) | (rn << 5) | rd

def enc_ldr_x_imm(rt, rn, imm):
    assert imm % 8 == 0
    return 0xF9400000 | (((imm // 8) & 0xFFF) << 10) | (rn << 5) | rt

def enc_str_w_imm(rt, rn, imm):
    assert imm % 4 == 0
    return 0xB9000000 | (((imm // 4) & 0xFFF) << 10) | (rn << 5) | rt

def enc_lsr_x_imm(rd, rn, shift):
    return 0xD3400000 | ((shift & 0x3F) << 16) | (63 << 10) | (rn << 5) | rd

def enc_dsb_sy():
    return 0xD5033F9F

def enc_b(pc, target):
    delta = target - pc
    assert delta % 4 == 0
    assert -(1 << 27) <= delta < (1 << 27), delta
    return 0x14000000 | ((delta >> 2) & 0x03FFFFFF)

def build_stubs(base):
    """Return dict label -> (address, list_of_words)."""
    cur = base
    stubs = {}

    def add(label, fn):
        nonlocal cur
        start = cur
        words = []
        def emit(w):
            words.append(w)
        def pc():
            return start + 4 * len(words)
        fn(pc, emit)
        cur = start + 4 * len(words)
        stubs[label] = (start, words)

    # do_cmd CRCR abort: replace ldr/orr/str RMW (0x59e0..0x59e8) -> return 0x59ec
    def s_docmd(pc, emit):
        emit(enc_ldr_x_imm(16, 20, 1328))      # x16 = hc->cmdring mem handle
        emit(enc_ldr_x_imm(16, 16, 40))        # x16 = mem_get_paddr64 (paddr)
        emit(enc_ldr_x_imm(17, 20, 5552))      # x17 = bias
        emit(enc_add_x_x_x(16, 16, 17))        # CRCR value
        emit(enc_add_imm(16, 16, 4))           # | CA (ptr is 64B-aligned)
        emit(enc_str_w_imm(16, 4, 24))         # CRCR low
        emit(enc_lsr_x_imm(17, 16, 32))
        emit(enc_str_w_imm(17, 4, 28))         # CRCR high
        emit(enc_dsb_sy())
        emit(enc_b(pc(), 0x59EC))
    add('docmd_crcr', s_docmd)

    # evtring_create ERDP: 0x82e0 str x5,[x28,x1] -> return 0x82e4
    def s_evt_erdp(pc, emit):
        emit(enc_add_x_x_x(16, 28, 1))
        emit(enc_str_w_imm(5, 16, 0))
        emit(enc_lsr_x_imm(17, 5, 32))
        emit(enc_str_w_imm(17, 16, 4))
        emit(enc_b(pc(), 0x82E4))
    add('evtring_erdp', s_evt_erdp)

    # evtring_create ERSTBA: 0x8380 str x0,[x20,x2] -> return 0x8384
    def s_evt_erstba(pc, emit):
        emit(enc_add_x_x_x(16, 20, 2))
        emit(enc_str_w_imm(0, 16, 0))
        emit(enc_lsr_x_imm(17, 0, 32))
        emit(enc_str_w_imm(17, 16, 4))
        emit(enc_b(pc(), 0x8384))
    add('evtring_erstba', s_evt_erstba)

    # evt_handler ERDP: 0x8ad0 str x0,[x3,w2,uxtw] -> return 0x8ad4
    def s_evth_erdp(pc, emit):
        emit(enc_add_x_x_w_uxtw(16, 3, 2))
        emit(enc_str_w_imm(0, 16, 0))
        emit(enc_lsr_x_imm(17, 0, 32))
        emit(enc_str_w_imm(17, 16, 4))
        emit(enc_b(pc(), 0x8AD4))
    add('evthandler_erdp', s_evth_erdp)

    # cmdring_create CRCR: 0x5c04 str x0,[x23,#24] -> return 0x5c08
    def s_cmd_crcr(pc, emit):
        emit(enc_str_w_imm(0, 23, 24))
        emit(enc_lsr_x_imm(16, 0, 32))
        emit(enc_str_w_imm(16, 23, 28))
        emit(enc_b(pc(), 0x5C08))
    add('cmdring_crcr', s_cmd_crcr)

    # xhci_controller_start DCBAAP: 0xee90 str x0,[x20,#48] -> return 0xee94
    def s_start_dcbaap(pc, emit):
        emit(enc_str_w_imm(0, 20, 48))
        emit(enc_lsr_x_imm(16, 0, 32))
        emit(enc_str_w_imm(16, 20, 52))
        emit(enc_dsb_sy())
        emit(enc_b(pc(), 0xEE94))
    add('start_dcbaap', s_start_dcbaap)

    return stubs, cur

def main():
    if len(sys.argv) < 2:
        raise SystemExit('usage: patch-xhci71.py <stock devu-hcd-xhci.so> [output]')
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else src + '.patched'
    with open(src, 'rb') as f:
        data = bytearray(f.read())

    def rd32(addr):
        return struct.unpack_from('<I', data, addr)[0]

    def wr32(addr, val):
        struct.pack_into('<I', data, addr, val & 0xFFFFFFFF)

    # expected original words at patch sites (sanity)
    expect = {
        0x59E0: 0xF9400C83,
        0x5C04: 0xF9000EE0,
        0x82E0: 0xF8216B85,
        0x8380: 0xF8226A80,
        0x8AD0: 0xF8224860,
        0xEE90: 0xF9001A80,
    }
    for a, w in expect.items():
        if rd32(a) != w:
            raise SystemExit(f'unexpected word at 0x{a:x}: 0x{rd32(a):08x} != 0x{w:08x}')

    stubs, cave_end = build_stubs(CAVE)
    if cave_end > 0x69FC:
        raise SystemExit(f'stubs overflow cave: 0x{cave_end:x} > 0x69fc')

    for label, (addr, words) in stubs.items():
        for i, w in enumerate(words):
            wr32(addr + 4 * i, w)
        print(f'stub {label}: 0x{addr:x}..0x{addr + 4*len(words):x}')

    patch = [
        (0x59E0, 'docmd_crcr'),
        (0x5C04, 'cmdring_crcr'),
        (0x82E0, 'evtring_erdp'),
        (0x8380, 'evtring_erstba'),
        (0x8AD0, 'evthandler_erdp'),
        (0xEE90, 'start_dcbaap'),
    ]
    for site, label in patch:
        target = stubs[label][0]
        wr32(site, enc_b(site, target))
        print(f'site 0x{site:x} -> b 0x{target:x} (0x{rd32(site):08x})')

    with open(dst, 'wb') as f:
        f.write(data)
    print(f'wrote {dst} ({len(data)} bytes)')

if __name__ == '__main__':
    main()
