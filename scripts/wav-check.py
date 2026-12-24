#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Measures a WAV file the runner wrote with --wav (48 kHz, 16-bit, stereo) and says whether it sounds like a game: how long it is, how
loud (RMS per second, peak), how much of it is silence, how much is clipped, and what the dominant frequency is. The runner keeps the
header valid while the file grows, so a run that was killed still leaves a readable file.

  scripts/wav-check.py FILE.wav [--seconds S [--tolerance 0.05]] [--min-rms R] [--min-active F] [--max-clip F] [--quiet]

--seconds S       the file must be S seconds long (within the tolerance; the guest seconds of the run that wrote it)
--min-rms R       the RMS over the whole file must be at least R (16-bit counts, 0-32767)
--min-active F    at least this fraction of the one-second windows must not be silent (RMS above 16)
--max-clip F      at most this fraction of the samples may sit at full scale
Exit status 0 when every check given passes, 1 when one fails, 2 for a file that is not a WAV of that format.
"""
import argparse
import array
import math
import struct
import sys


def read_wav(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 44 or data[0:4] != b"RIFF" or data[8:12] != b"WAVE":
        raise ValueError("not a RIFF/WAVE file")
    pos, fmt, pcm = 12, None, None
    while pos + 8 <= len(data):
        tag, size = data[pos:pos + 4], struct.unpack("<I", data[pos + 4:pos + 8])[0]
        body = pos + 8
        if tag == b"fmt ":
            fmt = struct.unpack("<HHIIHH", data[body:body + 16])
        elif tag == b"data":
            end = min(len(data), body + size) if size else len(data)
            # a writer that is still running (or was killed) may not have updated the size: trust the bytes that are there
            end = len(data) if size > len(data) - body else end
            pcm = data[body:end]
            break
        pos = body + size + (size & 1)
    if fmt is None or pcm is None:
        raise ValueError("no fmt or data chunk")
    tag, channels, rate, _, _, bits = fmt
    if tag != 1 or bits != 16:
        raise ValueError("only 16-bit PCM is handled (format %d, %d bits)" % (tag, bits))
    pcm = pcm[: len(pcm) // (2 * channels) * 2 * channels]
    samples = array.array("h")
    samples.frombytes(pcm)
    if sys.byteorder == "big":
        samples.byteswap()
    return channels, rate, samples


def goertzel_peak(window, rate, lo=40.0, hi=8000.0, steps=240):
    """The loudest frequency of `window` (mono floats) on a logarithmic grid; a coarse answer that is enough to tell a tone from noise."""
    n = len(window)
    if n == 0:
        return 0.0, 0.0
    best_f, best_p = 0.0, 0.0
    total = sum(x * x for x in window) or 1.0
    for i in range(steps):
        f = lo * (hi / lo) ** (i / (steps - 1))
        w = 2.0 * math.pi * f / rate
        c = 2.0 * math.cos(w)
        s1 = s2 = 0.0
        for x in window:
            s0 = x + c * s1 - s2
            s2, s1 = s1, s0
        p = s1 * s1 + s2 * s2 - c * s1 * s2
        if p > best_p:
            best_f, best_p = f, p
    return best_f, best_p / (total * n / 2.0)


def analyse(channels, rate, samples):
    frames = len(samples) // channels
    seconds = frames / rate
    per_second = []
    sq_total = 0.0
    clipped = 0
    peak = 0
    dc = 0.0
    step = rate * channels
    for start in range(0, len(samples), step):
        chunk = samples[start:start + step]
        sq = sum(x * x for x in chunk)
        sq_total += sq
        per_second.append(math.sqrt(sq / len(chunk)) if chunk else 0.0)
    for x in samples:
        a = -x if x < 0 else x
        if a > peak:
            peak = a
        if a >= 32767:
            clipped += 1
        dc += x
    n = max(1, len(samples))
    result = {
        "channels": channels,
        "rate": rate,
        "seconds": seconds,
        "rms": math.sqrt(sq_total / n),
        "peak": peak,
        "dc": dc / n,
        "clip_fraction": clipped / n,
        "active_fraction": sum(1 for r in per_second if r > 16.0) / max(1, len(per_second)),
        "per_second_rms": per_second,
    }
    # the loudest one-second window, mono, 4096 samples of it: its strongest frequency
    if per_second and frames:
        loud = max(range(len(per_second)), key=lambda i: per_second[i])
        first = loud * rate
        mono = [samples[(first + j) * channels] for j in range(min(4096, frames - first))]
        result["peak_second"] = loud
        result["peak_frequency"], result["peak_frequency_share"] = goertzel_peak(mono, rate)
    return result


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("file")
    ap.add_argument("--seconds", type=float)
    ap.add_argument("--tolerance", type=float, default=0.05)
    ap.add_argument("--min-rms", type=float)
    ap.add_argument("--min-active", type=float)
    ap.add_argument("--max-clip", type=float)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)
    try:
        channels, rate, samples = read_wav(args.file)
    except (OSError, ValueError) as e:
        print("wav-check: %s: %s" % (args.file, e), file=sys.stderr)
        return 2
    r = analyse(channels, rate, samples)
    if not args.quiet:
        print("%s: %d channels, %d Hz, %.2f s" % (args.file, r["channels"], r["rate"], r["seconds"]))
        print("rms %.1f, peak %d, dc %.1f, clipped %.4f%% of the samples" % (r["rms"], r["peak"], r["dc"], 100 * r["clip_fraction"]))
        print("%.0f%% of the seconds are not silent" % (100 * r["active_fraction"]))
        if "peak_frequency" in r:
            print("loudest second %d: strongest component near %.0f Hz (%.0f%% of its power)" % (r["peak_second"], r["peak_frequency"], 100 * min(1.0, r["peak_frequency_share"])))
        print("rms by second: " + " ".join("%.0f" % x for x in r["per_second_rms"][:60]) + (" ..." if len(r["per_second_rms"]) > 60 else ""))
    ok = True
    if args.seconds is not None and abs(r["seconds"] - args.seconds) > args.tolerance * args.seconds:
        print("FAIL: %.2f s long, expected %.2f s (+-%.0f%%)" % (r["seconds"], args.seconds, 100 * args.tolerance))
        ok = False
    if args.min_rms is not None and r["rms"] < args.min_rms:
        print("FAIL: rms %.1f is below %.1f" % (r["rms"], args.min_rms))
        ok = False
    if args.min_active is not None and r["active_fraction"] < args.min_active:
        print("FAIL: only %.0f%% of the seconds are not silent, expected %.0f%%" % (100 * r["active_fraction"], 100 * args.min_active))
        ok = False
    if args.max_clip is not None and r["clip_fraction"] > args.max_clip:
        print("FAIL: %.4f%% of the samples are clipped, at most %.4f%% allowed" % (100 * r["clip_fraction"], 100 * args.max_clip))
        ok = False
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
