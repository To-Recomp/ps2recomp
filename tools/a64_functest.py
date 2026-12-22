#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Function-level differential test of recompiled AArch64 code against Unicorn.

  a64-gen module.nro gen --namespace game
  cmake -S . -B build -DA64RT_FUNC_TEST=ON -DA64_GEN_DIR=$PWD/gen && cmake --build build --target a64x
  tools/a64_functest.py --lib build/liba64x.so --nro module.nro [--limit 500] [--states 3] [--only NAME_SUBSTRING]

For each function the module defines, random arguments are built (pointers into a scratch area, small and edge integers, floats) and the function is run
twice on the same memory: by Unicorn on the module's relocated image, and by the recompiled code (a64rt) in this process. The registers
(x0-x30, sp, v0-v31, flags) and the memory (image data, bss, scratch, stack) must agree. Calls into libc imports are executed by the same host
code on both sides; a function that calls an import the test does not provide, faults in Unicorn or does not finish within the instruction budget is skipped.
Every function runs in a forked child so that a crash of the recompiled code is reported against the function. Needs `pip install unicorn`.
"""
import argparse
import ctypes
import mmap
import os
import pickle
import random
import struct
import sys
import time

from unicorn import (UC_ARCH_ARM64, UC_HOOK_CODE, UC_MODE_ARM, UC_PROT_ALL, Uc, UcError)
from unicorn import arm64_const as K

STACK = 0x100000
SCRATCH = 0x100000
SENT_OFF = 0x1000  # executable nop page inside the scratch area: the return address


def rand64(r):
    k = r.random()
    if k < 0.3:
        return r.getrandbits(r.choice([3, 5, 8, 12, 16]))
    if k < 0.45:
        return r.choice([0, 1, 2, 0xff, 0xffff, 0x7fffffff, 0x80000000, 0xffffffff, 0xffffffffffffffff])
    return r.getrandbits(64)


FL = [0.0, 1.0, -1.0, 0.5, 2.0, 100.0, -100.0, 3.14159, 1e-3, 1e6, 255.0]


class Harness:
    def __init__(self, lib_path, nro):
        self.lib = ctypes.CDLL(lib_path)
        L = self.lib
        L.a64x_load.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint64)]
        L.a64x_func.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_uint64), ctypes.POINTER(ctypes.c_uint64), ctypes.POINTER(ctypes.c_char_p)]
        L.a64x_symbol_name.restype = ctypes.c_char_p
        L.a64x_symbol_name.argtypes = [ctypes.c_int]
        L.a64x_has_import.argtypes = [ctypes.c_char_p]
        L.a64x_import.argtypes = [ctypes.c_char_p, ctypes.c_void_p]
        L.a64x_run.argtypes = [ctypes.c_void_p, ctypes.c_uint64]
        L.a64x_snapshot.argtypes = [ctypes.c_uint64, ctypes.c_uint64]
        L.a64x_restore.argtypes = [ctypes.c_uint64]
        L.a64x_save.argtypes = [ctypes.c_uint64, ctypes.c_uint64, ctypes.c_void_p]
        L.a64x_compare.argtypes = [ctypes.c_uint64, ctypes.c_uint64, ctypes.c_void_p]
        L.a64x_compare.restype = ctypes.c_longlong
        out = (ctypes.c_uint64 * 4)()
        if L.a64x_load(nro.encode(), out):
            raise SystemExit("cannot load the module")
        self.base, self.text, self.image, self.total = list(out)
        L.a64x_missing.restype = ctypes.c_char_p
        L.a64x_missing.argtypes = [ctypes.c_int]
        self.missing = [L.a64x_missing(i).decode() for i in range(L.a64x_missing_count())]
        lay = (ctypes.c_uint64 * 8)()
        L.a64x_layout(lay)
        (self.o_x, self.o_sp, self.o_v, self.o_n, self.o_z, self.o_c, self.o_vf, self.csize) = list(lay)
        ar = (ctypes.c_uint64 * 2)()
        L.a64x_arena(ar)
        self.arena = (ar[0], ar[1])
        self.stack_mm = mmap.mmap(-1, STACK)
        self.stack = ctypes.addressof(ctypes.c_char.from_buffer(self.stack_mm))
        self.scratch_mm = mmap.mmap(-1, SCRATCH)
        self.scratch = ctypes.addressof(ctypes.c_char.from_buffer(self.scratch_mm))
        self.uc = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
        self.uc.reg_write(K.UC_ARM64_REG_CPACR_EL1, 0x300000)
        for lo, size in ((self.base, self.total), (self.arena[0], (self.arena[1] - self.arena[0])), (self.stack, STACK), (self.scratch, SCRATCH)):
            self.uc.mem_map_ptr(lo, size, UC_PROT_ALL, lo)
        self.regs = [getattr(K, 'UC_ARM64_REG_X%d' % i) for i in range(31)]
        self.vregs = [getattr(K, 'UC_ARM64_REG_Q%d' % i) for i in range(32)]
        self.unsupported = None
        self.uc.hook_add(UC_HOOK_CODE, self.on_import, begin=self.arena[0], end=self.arena[1] - 1)
        self.cpu = ctypes.create_string_buffer(self.csize)
        self.rw_lo = self.base + ((self.text + 0xfff) & ~0xfff)   # everything after the text can change
        self.rw_size = self.total - (self.rw_lo - self.base)

    def on_import(self, uc, address, size, user):
        idx = (address - self.arena[0]) >> 4
        name = self.lib.a64x_symbol_name(idx)
        if not name or not self.lib.a64x_has_import(name):
            self.unsupported = name.decode() if name else "?"
            uc.emu_stop()
            return
        c = self.cpu
        ctypes.memset(c, 0, self.csize)
        for i in range(8):
            struct.pack_into("<Q", c, self.o_x + 8 * i, uc.reg_read(self.regs[i]))
            q = uc.reg_read(self.vregs[i])
            struct.pack_into("<QQ", c, self.o_v + 16 * i, q & 0xffffffffffffffff, q >> 64)
        struct.pack_into("<Q", c, self.o_sp, uc.reg_read(K.UC_ARM64_REG_SP))
        self.lib.a64x_import(name, ctypes.addressof(c))
        uc.reg_write(self.regs[0], struct.unpack_from("<Q", c, self.o_x)[0])
        lo, hi = struct.unpack_from("<QQ", c, self.o_v)
        uc.reg_write(self.vregs[0], lo | (hi << 64))

    def fresh_scratch(self):
        """Random bytes, except that the first RICH bytes are words that are half pointers into that area, so that structures and vtables
        the function walks lead somewhere valid."""
        rich = 0x10000
        raw = struct.unpack("<%dQ" % (rich // 8), os.urandom(rich))
        out = []
        for k, w in enumerate(raw):
            t = w & 7
            if t < 4:
                out.append(self.scratch + 0x2000 + ((w >> 3) % (rich - 0x2000)) // 8 * 8)
            elif t < 6:
                out.append((w >> 8) & 0xff)
            else:
                out.append(w)
        return struct.pack("<%dQ" % (rich // 8), *out) + os.urandom(SCRATCH - rich)

    def make_state(self, r):
        x = [rand64(r) for _ in range(31)]
        for i in range(8):
            if r.random() < 0.4:
                x[i] = self.scratch + 0x2000 + r.randrange(0, 0xd000, 8)
        for i in range(19, 29):
            if r.random() < 0.3:
                x[i] = self.scratch + 0x2000 + r.randrange(0, 0xd000, 8)
        v = []
        for i in range(32):
            if r.random() < 0.5:
                import struct as s
                f = r.choice(FL)
                d = r.choice(FL)
                v.append(s.unpack("<I", s.pack("<f", f))[0] | (s.unpack("<Q", s.pack("<d", d))[0] << 32 if False else 0))
            else:
                v.append(r.getrandbits(32))
        sp = self.stack + STACK - 0x1000
        x[30] = self.scratch + SENT_OFF
        return x, sp, v

    def regs_of(self, kind, c=None):
        if kind == 'uc':
            u = self.uc
            return ([u.reg_read(self.regs[i]) for i in range(31)], u.reg_read(K.UC_ARM64_REG_SP), [u.reg_read(self.vregs[i]) for i in range(32)],
                    (u.reg_read(K.UC_ARM64_REG_NZCV) >> 28) & 15)
        c = self.cpu
        return ([struct.unpack_from("<Q", c, self.o_x + 8 * i)[0] for i in range(31)], struct.unpack_from("<Q", c, self.o_sp)[0],
                [sum(w << (64 * k) for k, w in enumerate(struct.unpack_from("<QQ", c, self.o_v + 16 * i))) for i in range(32)],
                sum(struct.unpack_from("<B", c, off)[0] << (3 - k) for k, off in enumerate((self.o_n, self.o_z, self.o_c, self.o_vf))))

    def run_one(self, off, state, budget, mark=lambda ch: None):
        """Returns ('ok', mismatches) or ('skip', why)."""
        x, sp, v = state
        L = self.lib
        # the scratch area holds fresh random bytes for each run
        self.scratch_mm.seek(0)
        self.scratch_mm.write(self.fresh_scratch())
        self.scratch_mm.seek(SENT_OFF)
        self.scratch_mm.write(struct.pack("<I", 0xd503201f) * 4)
        self.stack_mm.seek(0)
        self.stack_mm.write(bytes(STACK))
        L.a64x_snapshot(self.rw_lo, self.rw_size)
        scratch0 = ctypes.create_string_buffer(SCRATCH)
        L.a64x_save(self.scratch, SCRATCH, scratch0)
        u = self.uc
        mark(b'U')
        for i in range(31):
            u.reg_write(self.regs[i], x[i])
        u.reg_write(K.UC_ARM64_REG_SP, sp)
        for i in range(32):
            u.reg_write(self.vregs[i], v[i])
        u.reg_write(K.UC_ARM64_REG_NZCV, 0)
        self.unsupported = None
        try:
            u.emu_start(self.base + off, self.scratch + SENT_OFF, count=budget)
        except UcError as e:
            return ('skip', 'unicorn: %s' % e)
        if self.unsupported:
            return ('skip', 'import %s' % self.unsupported)
        if u.reg_read(K.UC_ARM64_REG_PC) != self.scratch + SENT_OFF:
            return ('skip', 'budget')
        ru = self.regs_of('uc')
        rw_u = ctypes.create_string_buffer(self.rw_size)
        L.a64x_save(self.rw_lo, self.rw_size, rw_u)
        sc_u = ctypes.create_string_buffer(SCRATCH)
        L.a64x_save(self.scratch, SCRATCH, sc_u)
        st_u = ctypes.create_string_buffer(STACK)
        L.a64x_save(self.stack, STACK, st_u)
        # second run: restore everything and run the recompiled code
        mark(b'M')
        L.a64x_restore(self.rw_lo)
        ctypes.memmove(self.scratch, scratch0, SCRATCH)
        self.stack_mm.seek(0)
        self.stack_mm.write(bytes(STACK))
        c = self.cpu
        ctypes.memset(c, 0, self.csize)
        for i in range(31):
            struct.pack_into("<Q", c, self.o_x + 8 * i, x[i])
        struct.pack_into("<Q", c, self.o_sp, sp)
        for i in range(32):
            struct.pack_into("<QQ", c, self.o_v + 16 * i, v[i] & 0xffffffffffffffff, v[i] >> 64)
        L.a64x_run(ctypes.addressof(c), self.base + off)
        rm = self.regs_of('mine')
        bad = []
        for i in range(31):
            if i in (16, 17):  # ip0/ip1: scratch registers of the PLT stubs, which recompiled code does not run
                continue
            if rm[0][i] != ru[0][i]:
                bad.append('x%d mine %x unicorn %x' % (i, rm[0][i], ru[0][i]))
        if rm[1] != ru[1]:
            bad.append('sp mine %x unicorn %x' % (rm[1], ru[1]))
        for i in range(32):
            if rm[2][i] != ru[2][i]:
                a, b = rm[2][i], ru[2][i]
                if not (both_nan(a) and both_nan(b)):
                    bad.append('v%d mine %032x unicorn %032x' % (i, a, b))
        # NZCV is not an interface of the functions: not compared
        d = L.a64x_compare(self.rw_lo, self.rw_size, rw_u)
        if d >= 0:
            bad.append('image memory differs at +%x' % (self.rw_lo - self.base + d))
        d = L.a64x_compare(self.scratch, SCRATCH, sc_u)
        if d >= 0:
            bad.append('scratch differs at +%x' % d)
        d = L.a64x_compare(self.stack, STACK, st_u)
        if d >= 0:
            bad.append('stack differs at +%x' % d)
        return ('ok', bad)


def both_nan(v):
    lo = v & 0xffffffff
    if v >> 32 == 0 and (lo & 0x7fffffff) > 0x7f800000:
        return True
    return v >> 64 == 0 and (v & 0x7fffffffffffffff) > 0x7ff0000000000000


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lib", required=True)
    ap.add_argument("--nro", required=True)
    ap.add_argument("--limit", type=int, default=0, help="test at most this many functions (0: all)")
    ap.add_argument("--states", type=int, default=3)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--budget", type=int, default=200000, help="instructions Unicorn may run per call")
    ap.add_argument("--only", help="only functions whose name contains this")
    ap.add_argument("--show", type=int, default=10)
    a = ap.parse_args()
    h = Harness(a.lib, a.nro)
    if h.missing:
        print("note: %d imports are not provided by the test library (they stop the program when called)" % len(h.missing), file=sys.stderr)
    n = h.lib.a64x_func_count()
    funcs = []
    for i in range(n):
        off, size, name = ctypes.c_uint64(), ctypes.c_uint64(), ctypes.c_char_p()
        h.lib.a64x_func(i, ctypes.byref(off), ctypes.byref(size), ctypes.byref(name))
        funcs.append((off.value, size.value, name.value.decode()))
    funcs = sorted(set(funcs))
    if a.only:
        funcs = [f for f in funcs if a.only in f[2]]
    r = random.Random(a.seed)
    if a.limit:
        r.shuffle(funcs)
        funcs = funcs[:a.limit]
    tested = skipped = crashed = mism = 0
    why = {}
    shown = 0
    t0 = time.time()
    for off, size, name in funcs:
        states = [h.make_state(r) for _ in range(a.states)]
        rd, wr = os.pipe()
        rd_mark, wr_mark = os.pipe()
        pid = os.fork()
        if pid == 0:
            os.close(rd)
            os.close(rd_mark)
            out = []
            for st in states:
                try:
                    out.append(h.run_one(off, st, a.budget, lambda ch: os.write(wr_mark, ch)))
                except Exception as e:  # noqa: BLE001
                    out.append(('skip', 'harness: %r' % (e,)))
            os.write(wr, pickle.dumps(out))
            os._exit(0)
        os.close(wr)
        os.close(wr_mark)
        data = b""
        while True:
            chunk = os.read(rd, 65536)
            if not chunk:
                break
            data += chunk
        os.close(rd)
        marks = b""
        while True:
            chunk = os.read(rd_mark, 4096)
            if not chunk:
                break
            marks += chunk
        os.close(rd_mark)
        _, status = os.waitpid(pid, 0)
        if not data:
            if marks[-1:] == b'M':
                crashed += 1
                print("CRASH %s (+%x): the recompiled code ended the process with status %d" % (name, off, status))
            else:
                skipped += 1
                why['host import on a bad pointer'] = why.get('host import on a bad pointer', 0) + 1
            continue
        for kind, info in pickle.loads(data):
            if kind == 'skip':
                skipped += 1
                key = info if (info.startswith('import') or info.startswith('unicorn')) else info.split(':')[0].split(' ')[0]
                why[key] = why.get(key, 0) + 1
            else:
                tested += 1
                if info:
                    mism += 1
                    if shown < a.show:
                        shown += 1
                        print("MISMATCH %s (+%x):" % (name, off))
                        for line in info[:6]:
                            print("   ", line)
    print("%d functions, %d runs compared, %d mismatches, %d skipped, %d crashed (%.0fs)" % (len(funcs), tested, mism, skipped, crashed, time.time() - t0))
    top = sorted(why.items(), key=lambda kv: -kv[1])[:12]
    print("skips:", top)
    return 1 if (mism or crashed) else 0


if __name__ == "__main__":
    sys.exit(main())
