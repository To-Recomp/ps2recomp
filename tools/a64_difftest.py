#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Differential test of the A64 semantics (a64rt/exec.hpp) against Unicorn, on the instruction words of a real module.

  cmake -S . -B build -DA64RT_DIFF_TEST=ON && cmake --build build --target a64_diff
  tools/a64_difftest.py --lib build/liba64_diff.so --nro GameNative.nro [--per-op 400] [--states 3] [--seed 1] [--word 0x91000400]

Every distinct instruction word of the module's text that the decoder knows and that is not a branch is run on random register and memory
states through the recompiler's semantics and through Unicorn (a reference AArch64 emulator); the registers, vector registers, flags and the
memory window must agree exactly. Needs `pip install unicorn`. Guest memory is host memory here (pointer identity), so Unicorn maps its
window at the host address of the buffer the semantics read and write.
"""
import argparse
import ctypes
import mmap
import random
import struct
import sys
from collections import defaultdict

from unicorn import (UC_ARCH_ARM64, UC_MODE_ARM, UC_PROT_ALL, Uc, UcError)
from unicorn import arm64_const as K
from unicorn.arm64_const import UC_ARM64_REG_CPACR_EL1, UC_ARM64_REG_NZCV, UC_ARM64_REG_SP

WIN = 0x40000          # memory window mapped in both worlds
CODE_AT = 0x20000      # the instruction goes here
DATA_AT = 0x28000      # base pointers point here (+- 0x8000)
BIG = 0x300000         # window of the literal-load tests (pc in the middle, +- 1 MiB)

INTERESTING = [0, 1, 2, 3, 0x7f, 0x80, 0xff, 0x7fff, 0x8000, 0xffff, 0x7fffffff, 0x80000000, 0xffffffff, 0x7fffffffffffffff, 0x8000000000000000,
               0xffffffffffffffff, 0xfffffffffffffffe]
FLOATS32 = [0x00000000, 0x80000000, 0x3f800000, 0xbf800000, 0x7f800000, 0xff800000, 0x7fc00000, 0x00000001, 0x007fffff, 0x7f7fffff, 0x40490fdb, 0xc2c80000,
            0x3f000000, 0x3fc00000, 0x4b000000, 0x4f000000, 0xcf000000]
FLOATS64 = [0x0, 0x8000000000000000, 0x3ff0000000000000, 0xbff0000000000000, 0x7ff0000000000000, 0xfff0000000000000, 0x7ff8000000000000, 0x1,
            0x000fffffffffffff, 0x7fefffffffffffff, 0x400921fb54442d18, 0x3fe0000000000000, 0x43e0000000000000, 0xc3e0000000000000, 0x4330000000000000]


def rand64(r):
    k = r.random()
    if k < 0.25:
        return r.getrandbits(64)
    if k < 0.45:
        return r.getrandbits(r.choice([4, 8, 12, 16, 32]))
    if k < 0.65:
        return r.choice(INTERESTING)
    if k < 0.8:
        return (-r.getrandbits(r.choice([4, 8, 16, 32]))) & 0xffffffffffffffff
    return r.getrandbits(32) | (r.getrandbits(32) << 32)


def randvec(r):
    k = r.random()
    if k < 0.3:
        return r.getrandbits(128)
    if k < 0.65:
        return (r.choice(FLOATS32) | (r.choice(FLOATS32) << 32) | (r.choice(FLOATS32) << 64) | (r.choice(FLOATS32) << 96)) & ((1 << 128) - 1)
    if k < 0.9:
        return r.choice(FLOATS64) | (r.choice(FLOATS64) << 64)
    return rand64(r) | (rand64(r) << 64)


class Harness:
    def __init__(self, lib_path):
        self.lib = ctypes.CDLL(lib_path)
        lay = (ctypes.c_uint64 * 11)()
        self.lib.a64t_layout(lay)
        (self.o_x, self.o_sp, self.o_v, self.o_n, self.o_z, self.o_c, self.o_vf, self.o_ea, self.o_ev, self.o_es, self.size) = list(lay)
        self.lib.a64t_step.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint64]
        self.lib.a64t_op.argtypes = [ctypes.c_uint32]
        self.lib.a64t_op.restype = ctypes.c_int
        self.cpu = ctypes.create_string_buffer(self.size)
        self.mm = mmap.mmap(-1, BIG)
        self.host_base = ctypes.addressof(ctypes.c_char.from_buffer(self.mm))
        assert self.host_base % 4096 == 0
        self.uc = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
        self.uc.mem_map(self.host_base, BIG, UC_PROT_ALL)
        self.uc.reg_write(UC_ARM64_REG_CPACR_EL1, 0x300000)
        self.regs = [getattr(K, 'UC_ARM64_REG_X%d' % i) for i in range(31)]
        self.vregs = [getattr(K, 'UC_ARM64_REG_Q%d' % i) for i in range(32)]

    def op_of(self, raw):
        return self.lib.a64t_op(raw)

    def run(self, raw, state, mem, pc_off, size):
        """Runs one word on `state` (x[31], sp, v[32], nzcv) and `mem` (bytes, `size` of the window); returns (mine, unicorn) result tuples."""
        h = self.host_base
        # unicorn
        self.mm.seek(0)
        self.mm.write(mem)
        self.uc.mem_write(h, mem)
        self.uc.mem_write(h + pc_off, struct.pack("<I", raw))
        self.mm.seek(pc_off)
        self.mm.write(struct.pack("<I", raw))
        x, sp, v, nzcv = state
        for i in range(31):
            self.uc.reg_write(self.regs[i], x[i])
        self.uc.reg_write(UC_ARM64_REG_SP, sp)
        for i in range(32):
            self.uc.reg_write(self.vregs[i], v[i])
        self.uc.reg_write(UC_ARM64_REG_NZCV, nzcv << 28)
        try:
            self.uc.emu_start(h + pc_off, h + pc_off + 4, count=1)
        except UcError:
            return None
        u = ([self.uc.reg_read(self.regs[i]) for i in range(31)], self.uc.reg_read(UC_ARM64_REG_SP), [self.uc.reg_read(self.vregs[i]) for i in range(32)],
             self.uc.reg_read(UC_ARM64_REG_NZCV) >> 28, bytes(self.uc.mem_read(h, size)))
        # mine
        c = self.cpu
        ctypes.memset(c, 0, self.size)
        for i in range(31):
            struct.pack_into("<Q", c, self.o_x + 8 * i, x[i])
        struct.pack_into("<Q", c, self.o_sp, sp)
        for i in range(32):
            struct.pack_into("<QQ", c, self.o_v + 16 * i, v[i] & 0xffffffffffffffff, v[i] >> 64)
        for k, off in enumerate((self.o_n, self.o_z, self.o_c, self.o_vf)):
            struct.pack_into("<B", c, off, (nzcv >> (3 - k)) & 1)
        self.lib.a64t_step(ctypes.addressof(c), raw, h + pc_off)
        m = ([struct.unpack_from("<Q", c, self.o_x + 8 * i)[0] for i in range(31)], struct.unpack_from("<Q", c, self.o_sp)[0],
             [struct.unpack_from("<QQ", c, self.o_v + 16 * i)[0] | (struct.unpack_from("<QQ", c, self.o_v + 16 * i)[1] << 64) for i in range(32)],
             sum(struct.unpack_from("<B", c, off)[0] << (3 - k) for k, off in enumerate((self.o_n, self.o_z, self.o_c, self.o_vf))),
             bytes(self.mm[:size]))
        return m, u


def canon_nan(v):
    """FP results that are NaNs on both sides are equal: the payload and sign of a propagated NaN are not part of what the game can use."""
    if v >> 64 == 0:
        lo = v & 0xffffffffffffffff
        if lo >> 32 == 0:
            if (lo & 0x7fffffff) > 0x7f800000:
                return 0x7fc00000
        elif (lo & 0x7fffffffffffffff) > 0x7ff0000000000000:
            return 0x7ff8000000000000
    return v


def diff(m, u):
    out = []
    if m[0] != u[0]:
        out += ["x%d: mine %x unicorn %x" % (i, a, b) for i, (a, b) in enumerate(zip(m[0], u[0])) if a != b]
    if m[1] != u[1]:
        out.append("sp: mine %x unicorn %x" % (m[1], u[1]))
    for i, (a, b) in enumerate(zip(m[2], u[2])):
        if a != b and canon_nan(a) != canon_nan(b):
            out.append("v%d: mine %032x unicorn %032x" % (i, a, b))
    if m[3] != u[3]:
        out.append("nzcv: mine %x unicorn %x" % (m[3], u[3]))
    if m[4] != u[4]:
        n = next(i for i in range(len(m[4])) if m[4][i] != u[4][i])
        out.append("memory differs at +%x: mine %02x unicorn %02x" % (n, m[4][n], u[4][n]))
    return out


def read_words(nro_path):
    d = open(nro_path, "rb").read()
    if d[0x10:0x14] != b"NRO0":
        raise SystemExit("not an NRO")
    text_size = struct.unpack_from("<I", d, 0x24)[0]
    words = struct.unpack_from("<%dI" % (text_size // 4), d, 0)
    return sorted(set(words[0x100 // 4:]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lib", required=True)
    ap.add_argument("--nro")
    ap.add_argument("--word", action="append", help="test this word (hex), repeatable")
    ap.add_argument("--per-op", type=int, default=400, help="at most this many distinct words per decoder class (0: all)")
    ap.add_argument("--states", type=int, default=3)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--show", type=int, default=3, help="failures to print per class")
    a = ap.parse_args()
    h = Harness(a.lib)
    r = random.Random(a.seed)
    if a.word:
        words = [int(w, 0) for w in a.word]
    elif a.nro:
        words = read_words(a.nro)
    else:
        raise SystemExit("--nro or --word")
    # classes: the decoder's Op number; skip invalid (0), nop (1), udf (2), svc/brk (3, 4), branches (5..13)
    by_op = defaultdict(list)
    for w in words:
        op = h.op_of(w)
        if op in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12):
            continue
        by_op[op].append(w)
    tested = fails = skipped = 0
    failing = defaultdict(int)
    skip_by_op = defaultdict(int)
    skip_ex = {}
    shown = defaultdict(int)
    mem0 = bytes(r.getrandbits(8) for _ in range(WIN))
    big0 = bytes(r.getrandbits(8) for _ in range(BIG))
    for op, ws in sorted(by_op.items()):
        if a.per_op and len(ws) > a.per_op and not a.word:
            r.shuffle(ws)
            ws = ws[:a.per_op]
        for w in ws:
            for _ in range(a.states):
                x = [rand64(r) for _ in range(31)]
                v = [randvec(r) for _ in range(32)]
                sp = h.host_base + DATA_AT + r.randrange(0, 0x100, 16)
                nzcv = r.getrandbits(4)
                # base and index registers of memory instructions point into the window: set every register used as a base to a pointer
                rn, rm, ra = (w >> 5) & 31, (w >> 16) & 31, (w >> 10) & 31
                for k in (rn,):
                    if k < 31:
                        x[k] = h.host_base + DATA_AT + r.randrange(0, 0x400, 16)
                if rm < 31 and (w & 0x3b200c00) == 0x38200800:  # only a register-offset load/store reads Rm as an index
                    x[rm] = r.choice([r.randrange(0, 64), (-r.randrange(1, 64)) & 0xffffffffffffffff, r.getrandbits(32) & 0x3f])
                if (w & 0x3b000000) == 0x18000000:  # LoadLit: pc in the middle of the big window
                    st = (x, sp, v, nzcv)
                    res = h.run(w, st, big0, BIG // 2, BIG)
                else:
                    st = (x, sp, v, nzcv)
                    res = h.run(w, st, mem0, CODE_AT, WIN)
                if res is None:
                    skipped += 1
                    skip_by_op[op] += 1
                    skip_ex.setdefault(op, w)
                    continue
                tested += 1
                d = diff(*res)
                if d:
                    fails += 1
                    failing[op] += 1
                    if shown[op] < a.show:
                        shown[op] += 1
                        print("FAIL op %d word %08x:" % (op, w))
                        for line in d[:6]:
                            print("   ", line)
    print("%d runs, %d failures, %d skipped (a memory fault in Unicorn); classes with failures: %s" % (tested, fails, skipped, dict(failing)))
    if skipped:
        print("skips by class (example word):", {k: (v, "%08x" % skip_ex[k]) for k, v in sorted(skip_by_op.items())})
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
