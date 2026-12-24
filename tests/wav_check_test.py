#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""scripts/wav-check.py on made-up files: a tone, silence, a clipped tone, a file whose header was never updated (a killed run), and
files that are not WAVs. The numbers it prints are the ones that were put in."""
import array
import math
import os
import struct
import subprocess
import sys
import tempfile

tool = os.path.join(sys.argv[1], "scripts", "wav-check.py")
work = tempfile.mkdtemp()


def write(name, samples, size_field=None, rate=48000, channels=2):
    data = array.array("h", samples).tobytes()
    path = os.path.join(work, name)
    with open(path, "wb") as f:
        f.write(b"RIFF" + struct.pack("<I", 36 + len(data)) + b"WAVEfmt " + struct.pack("<IHHIIHH", 16, 1, channels, rate, rate * channels * 2, channels * 2, 16))
        f.write(b"data" + struct.pack("<I", len(data) if size_field is None else size_field) + data)
    return path


def tone(seconds, freq, amp, rate=48000):
    out = []
    for i in range(int(seconds * rate)):
        v = int(amp * math.sin(2 * math.pi * freq * i / rate))
        out += [v, v]
    return out


def run(*args):
    p = subprocess.run([sys.executable, tool] + list(args), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    return p.returncode, p.stdout + p.stderr


failures = 0


def check(cond, what, out=""):
    global failures
    if not cond:
        print("FAIL:", what, out)
        failures += 1


# a 3 s tone of 440 Hz at amplitude 8000: rms 8000/sqrt(2) = 5657, found near 440 Hz
t = write("tone.wav", tone(3, 440, 8000))
rc, out = run(t, "--seconds", "3", "--min-rms", "5000", "--min-active", "0.9", "--max-clip", "0.001")
check(rc == 0, "a tone passes its checks", out)
check("3.00 s" in out and "rms 565" in out, "duration and rms are the ones put in", out)
check("near 4" in out, "the dominant frequency is found", out)
freq = float(out.split("near ")[1].split(" Hz")[0])
check(abs(freq - 440) < 25, "frequency within a coarse grid step of 440 Hz (%.0f)" % freq, out)

# the wrong length, silence, clipping each fail by themselves
rc, out = run(t, "--seconds", "5")
check(rc == 1 and "FAIL" in out and "3.00 s long" in out, "a file of the wrong length fails", out)
s = write("silence.wav", [0] * 96000)
rc, out = run(s, "--min-rms", "100")
check(rc == 1, "silence fails a minimum rms", out)
rc, out = run(s, "--min-active", "0.5")
check(rc == 1, "silence fails a minimum of active seconds", out)
c = write("clipped.wav", tone(1, 200, 40000 // 2) and [32767, 32767] * 48000)
rc, out = run(c, "--max-clip", "0.01")
check(rc == 1 and "clipped" in out, "a clipped file fails", out)

# half silence: half of the seconds are active
h = write("half.wav", tone(2, 300, 4000) + [0] * 2 * 96000)
rc, out = run(h, "--min-active", "0.4")
check(rc == 0, "half active passes 0.4", out)
rc, out = run(h, "--min-active", "0.6")
check(rc == 1, "half active fails 0.6", out)

# a writer that was killed: the header says 0 bytes (or a size too large), the data is there
k = write("killed.wav", tone(2, 440, 8000), size_field=0)
rc, out = run(k, "--seconds", "2")
check(rc == 0, "a header that was never updated is read by length", out)
k2 = write("killed2.wav", tone(2, 440, 8000), size_field=0x7FFFFFFF)
rc, out = run(k2, "--seconds", "2")
check(rc == 0, "a size beyond the end of the file is read by length", out)

# not a WAV
junk = os.path.join(work, "junk.wav")
open(junk, "wb").write(b"hello" * 50)
rc, out = run(junk)
check(rc == 2, "a file that is not a WAV exits 2", out)
rc, out = run(os.path.join(work, "missing.wav"))
check(rc == 2, "a missing file exits 2", out)

print("wav-check tests %s" % ("passed" if not failures else "FAILED (%d)" % failures))
sys.exit(1 if failures else 0)
