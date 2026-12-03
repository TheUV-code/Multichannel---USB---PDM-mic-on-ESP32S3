#!/usr/bin/env python3
"""
Slot-order check for a recording made with ONE_MIC_TEST = 2 (one mic, SEL = VDD, every PDM line on
the same pin, full-array routing ch1 = L0 R, ch2 = L0 L, ch3 = L1 R, ... ch7 = L3 R).

The right slots sample the pin while the mic drives it, through identical decimators, so they must be
bit-identical. The left slots sample the half-period in which the mic has released the line: they
decode a floating, switching pin, so they are loud HF noise, similar to each other but not
bit-identical (each line has its own input synchroniser). Expected if the slot order is right:
    right channels {1, 3, 5, 7} bit-identical, left channels {2, 4, 6} all different from them.
Bit 0 is ignored (LSB marker). The first 0.1 s is skipped (stream start).

Usage:  python check_slot_order.py recording.wav
"""
import array
import math
import sys

sys.path.insert(0, __file__.rsplit('\\', 1)[0].rsplit('/', 1)[0])
from check_lsb_marker import open_wav  # noqa: E402


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    f, ch, rate, size = open_wav(sys.argv[1])
    raw = f.read() if size is None else f.read(size)
    s = array.array('h', raw[:len(raw) - len(raw) % (2 * ch)])
    if sys.byteorder != 'little':
        s.byteswap()
    skip = rate // 10
    chans = [[v & ~1 for v in s[c::ch][skip:]] for c in range(ch)]
    n = len(chans[0])
    print(f'{ch} channels, {n} samples ({n / rate:.1f} s) after skipping 0.1 s')

    for c in range(ch):
        x = chans[c]
        m = sum(x) / n
        rms = math.sqrt(max(sum(v * v for v in x) / n - m * m, 0.0))
        db = 20 * math.log10(rms / 32768) if rms > 0 else float('-inf')
        print(f'  ch{c + 1}: AC rms {rms:8.1f} ({db:6.1f} dBFS)  DC {m:+8.1f}  min {min(x):6d}  max {max(x):6d}')

    print('\nfraction of samples bit-identical (bits 15..1):')
    print('      ' + ''.join(f'  ch{c + 1:<3}' for c in range(ch)))
    same = [[0.0] * ch for _ in range(ch)]
    for a in range(ch):
        row = f'  ch{a + 1}'
        for b in range(ch):
            same[a][b] = sum(1 for x, y in zip(chans[a], chans[b]) if x == y) / n
            row += f'  {same[a][b]:5.3f}'
        print(row)

    # group channels that are (almost) fully identical
    groups, seen = [], set()
    for a in range(ch):
        if a in seen:
            continue
        g = [b for b in range(ch) if same[a][b] > 0.999]
        seen.update(g)
        groups.append([c + 1 for c in g])
    print(f'\nidentical groups: {groups}')

    want_r = [c for c in range(1, ch + 1) if c % 2 == 1]
    want_l = [c for c in range(1, ch + 1) if c % 2 == 0]
    if len(groups) == 1:
        print('INCONCLUSIVE: all channels identical (left slots decode the same data as right slots)')
        sys.exit(2)
    r_group = [g for g in groups if 1 in g][0]
    l_vs_r = max(same[l - 1][r - 1] for l in want_l for r in want_r)
    if sorted(r_group) == want_r and l_vs_r < 0.1:
        print(f'PASS: right slots {want_r} bit-identical, left slots {want_l} different from them '
              f'(max {l_vs_r:.3f} identical) -> slot order line0 R, line0 L, line1 R, ... as the firmware assumes')
        sys.exit(0)
    print(f'FAIL: expected {want_r} bit-identical and {want_l} different from them')
    sys.exit(1)


if __name__ == '__main__':
    main()
