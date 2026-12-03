#!/usr/bin/env python3
"""
Continuity check for real-microphone recordings made with TEST_LSB_MARKER = 1.

The firmware puts a PRBS-16 (x^16 + x^14 + x^13 + x^11 + 1) into bit 0 of every sample:
    s[n] = s[n-16] ^ s[n-14] ^ s[n-13] ^ s[n-11]
A lost, repeated, overwritten or zero-filled stretch of samples breaks this recurrence within the
next 16 samples, whatever the audio itself is. Gain, effects, resampling or dither also break it,
so record and export as 16-bit PCM with no processing.

Usage:  python check_lsb_marker.py recording.wav [--channel K] [--list N]
The multichannel firmware puts the same marker bit into every channel of a frame.
"""
import argparse
import array
import math
import struct
import sys

CHUNK = 4_000_000          # samples per processing chunk
TAPS = (16, 14, 13, 11)
HIST = max(TAPS)
BIT0 = bytes(b & 1 for b in range(256))


def open_wav(path):
    f = open(path, 'rb')
    hdr = f.read(12)
    if hdr[:4] not in (b'RIFF', b'RF64') or hdr[8:12] != b'WAVE':
        sys.exit('not a WAV file')
    fmt = None
    while True:
        h = f.read(8)
        if len(h) < 8:
            sys.exit('no data chunk')
        cid, size = h[:4], struct.unpack('<I', h[4:])[0]
        if cid == b'fmt ':
            fmt = struct.unpack('<HHIIHH', f.read(16))
            f.seek(size - 16 + (size & 1), 1)
        elif cid == b'data':
            break
        else:
            f.seek(size + (size & 1), 1)
    tag, ch, rate, _, align, bits = fmt
    if bits != 16 or tag not in (1, 0xFFFE):
        sys.exit(f'need 16-bit PCM WAV, got format {tag}, {bits} bit (export as "Signed 16-bit PCM")')
    if size in (0, 0xFFFFFFFF):          # RF64 / unfinished header: read to end of file
        size = None
    return f, ch, rate, size


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wav')
    ap.add_argument('--channel', type=int, default=1, help='channel to check, 1..N')
    ap.add_argument('--list', type=int, default=20, help='how many discontinuities to print')
    a = ap.parse_args()

    f, ch, rate, size = open_wav(a.wav)
    if not 1 <= a.channel <= ch:
        sys.exit(f'file has {ch} channels')
    off = 2 * (a.channel - 1)
    frame = 2 * ch
    left = size

    prev = b''                 # last HIST marker bits of the previous chunk
    total = 0                  # samples processed
    events = []                # sample index of each discontinuity
    n_events = 0
    viol = 0
    last_viol = -10**9
    smin, smax, ssum, ssq = 32767, -32768, 0, 0

    while True:
        want = CHUNK * frame if left is None else min(CHUNK * frame, left)
        raw = f.read(want)
        raw = raw[:len(raw) - len(raw) % frame]
        if not raw:
            break
        if left is not None:
            left -= len(raw)

        if ch > 1:
            raw = b''.join(raw[i:i + 2] for i in range(off, len(raw), frame))
        n = len(raw) // 2

        # audio statistics with the marker bit removed
        s = array.array('h', raw)
        if sys.byteorder != 'little':
            s.byteswap()
        smin = min(smin, min(s))
        smax = max(smax, max(s))
        ssum += sum(s)
        ssq += sum(x * x for x in s)

        # marker bits, one byte (0/1) per sample; XOR of byte-aligned shifts never carries
        bits = prev + raw[0::2].translate(BIT0)
        B = int.from_bytes(bits, 'little')
        V = B
        for t in TAPS:
            V ^= B << (8 * t)
        vb = V.to_bytes(len(bits) + HIST + 1, 'little')
        start = HIST                                   # bits before this are history only
        base = total - len(prev)                       # file index of bits[0]
        vb = vb[start:len(bits)]
        cnt = vb.count(1)
        viol += cnt
        if cnt and viol < 1_000_000:
            pos = vb.find(1)
            while pos >= 0:
                idx = base + start + pos
                if idx - last_viol > HIST:             # new cluster = new discontinuity
                    n_events += 1
                    if len(events) < a.list:
                        events.append(idx)
                last_viol = idx
                pos = vb.find(1, pos + 1)

        total += n
        prev = bits[-HIST:]

    if total <= HIST:
        sys.exit('file too short')

    checked = total - HIST
    rate_v = viol / checked
    mean = ssum / total
    rms_ac = math.sqrt(max(ssq / total - mean * mean, 0.0))
    dbfs = lambda v: 20 * math.log10(v / 32768) if v > 0 else float('-inf')

    print(f'channel {a.channel}/{ch}: {total} samples ({total / rate:.1f} s) at {rate} Hz')
    print(f'audio: min {smin}  max {smax}  DC {mean:+.0f} ({dbfs(abs(mean)):.1f} dBFS)  '
          f'AC rms {rms_ac:.1f} ({dbfs(rms_ac):.1f} dBFS)')
    if rate_v > 0.05:
        print(f'MARKER NOT FOUND ({rate_v:.0%} of samples fail): firmware without TEST_LSB_MARKER, '
              f'or the audio was processed (gain, effects, dither, resampling, non-16-bit format).')
        sys.exit(2)

    print(f'{n_events} discontinuities ({viol} marker violations)')
    for idx in events:
        print(f'  at sample {idx}  ({idx / rate:.4f} s)')
    if n_events > len(events):
        print(f'  ... {n_events - len(events)} more')
    sys.exit(1 if n_events else 0)


if __name__ == '__main__':
    main()
