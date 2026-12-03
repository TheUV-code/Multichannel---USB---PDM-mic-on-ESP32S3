"""Check a recording made with TEST_SAWTOOTH=1 for lost or repeated samples.

usage: python check_continuity.py recording.wav [channel]   (channel 1..N, default 1)
With the multichannel firmware channel k counts from (k-1) * 4096, every channel must step by 1.
Export from Audacity as WAV, signed 16-bit PCM, no dither, gain 0 dB.
"""
import sys
import wave
import array

with wave.open(sys.argv[1], "rb") as w:
    ch, sw, fs = w.getnchannels(), w.getsampwidth(), w.getframerate()
    assert sw == 2, "export as signed 16-bit PCM"
    data = array.array("h", w.readframes(w.getnframes()))
sel = int(sys.argv[2]) if len(sys.argv) > 2 else 1
assert 1 <= sel <= ch, f"file has {ch} channels"
x = data[sel - 1::ch]  # selected channel

errors = 0
for i in range(1, len(x)):
    step = (x[i] - x[i - 1]) & 0xFFFF
    if step != 1:
        jump = ((step - 1 + 0x8000) & 0xFFFF) - 0x8000
        errors += 1
        if errors <= 50:
            print(f"t={i / fs:10.4f} s  sample {i}: {x[i-1]} -> {x[i]}  ({jump:+d} samples)")
print(f"channel {sel}/{ch}: {len(x)} samples ({len(x) / fs:.1f} s), {errors} discontinuities")
