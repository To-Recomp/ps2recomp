#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""A virtual Xbox 360 style game controller through /dev/uinput (Linux; the user needs rw access to /dev/uinput). No dependency but the standard
library. SDL opens it like a real pad (the ids and the layout are those of the Linux xpad driver, which SDL's built-in mapping knows).

  vpad.py [--name NAME] [--ready FILE]    reads commands from standard input, one per line:
      press BTN | release BTN | tap BTN [MS]     BTN: a b x y lb rb back start guide ls rs
      axis NAME VALUE                            NAME: lx ly rx ry lt rt (stick -32768..32767, trigger 0..255)
      hat X Y                                    D-pad, each -1, 0 or 1
      sleep SECONDS | quit
  The device exists while the process runs; `--ready FILE` is written when it does."""
import argparse, ctypes, fcntl, os, struct, sys, time

EV_SYN, EV_KEY, EV_ABS = 0, 1, 3
BTN = {'a': 0x130, 'b': 0x131, 'x': 0x133, 'y': 0x134, 'lb': 0x136, 'rb': 0x137, 'back': 0x13a, 'start': 0x13b, 'guide': 0x13c, 'ls': 0x13d, 'rs': 0x13e}
ABS = {'lx': 0x00, 'ly': 0x01, 'lt': 0x02, 'rx': 0x03, 'ry': 0x04, 'rt': 0x05}
ABS_HAT0X, ABS_HAT0Y = 0x10, 0x11

def _IOC(d, t, nr, size): return (d << 30) | (size << 16) | (ord(t) << 8) | nr
UI_SET_EVBIT, UI_SET_KEYBIT, UI_SET_ABSBIT = _IOC(1, 'U', 100, 4), _IOC(1, 'U', 101, 4), _IOC(1, 'U', 103, 4)
UI_DEV_CREATE, UI_DEV_DESTROY = _IOC(0, 'U', 1, 0), _IOC(0, 'U', 2, 0)

def create(name):
    fd = os.open('/dev/uinput', os.O_WRONLY | os.O_NONBLOCK)
    fcntl.ioctl(fd, UI_SET_EVBIT, EV_KEY); fcntl.ioctl(fd, UI_SET_EVBIT, EV_ABS); fcntl.ioctl(fd, UI_SET_EVBIT, EV_SYN)
    for code in BTN.values(): fcntl.ioctl(fd, UI_SET_KEYBIT, code)
    for code in list(ABS.values()) + [ABS_HAT0X, ABS_HAT0Y]: fcntl.ioctl(fd, UI_SET_ABSBIT, code)
    absmax, absmin = [0] * 64, [0] * 64
    for n, code in ABS.items():
        absmin[code], absmax[code] = (0, 255) if n in ('lt', 'rt') else (-32768, 32767)
    for code in (ABS_HAT0X, ABS_HAT0Y): absmin[code], absmax[code] = -1, 1
    # struct uinput_user_dev: name[80], input_id{bustype,vendor,product,version}, ff_effects_max, absmax[64], absmin[64], absfuzz[64], absflat[64]
    dev = struct.pack('80sHHHHI', name.encode(), 3, 0x045e, 0x028e, 0x0114, 0) + struct.pack('64i', *absmax) + struct.pack('64i', *absmin) + bytes(4 * 64 * 2)
    os.write(fd, dev)
    fcntl.ioctl(fd, UI_DEV_CREATE)
    return fd

def emit(fd, t, code, value):
    os.write(fd, struct.pack('llHHi', 0, 0, t, code, value))
    os.write(fd, struct.pack('llHHi', 0, 0, EV_SYN, 0, 0))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', default='Microsoft X-Box 360 pad (virtual)')
    ap.add_argument('--ready')
    a = ap.parse_args()
    fd = create(a.name)
    time.sleep(0.5)  # udev and SDL notice the new node
    if a.ready: open(a.ready, 'w').write('ready\n')
    for line in sys.stdin:
        w = line.split()
        if not w: continue
        c = w[0]
        if c == 'press': emit(fd, EV_KEY, BTN[w[1]], 1)
        elif c == 'release': emit(fd, EV_KEY, BTN[w[1]], 0)
        elif c == 'tap':
            emit(fd, EV_KEY, BTN[w[1]], 1); time.sleep(float(w[2] if len(w) > 2 else 100) / 1000); emit(fd, EV_KEY, BTN[w[1]], 0)
        elif c == 'axis': emit(fd, EV_ABS, ABS[w[1]], int(w[2]))
        elif c == 'hat': emit(fd, EV_ABS, ABS_HAT0X, int(w[1])); emit(fd, EV_ABS, ABS_HAT0Y, int(w[2]))
        elif c == 'sleep': time.sleep(float(w[1]))
        elif c == 'quit': break
        else: print('vpad: unknown command', line.strip(), file=sys.stderr)
    fcntl.ioctl(fd, UI_DEV_DESTROY)

if __name__ == '__main__': main()
