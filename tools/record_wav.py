#!/usr/bin/env python3
"""
Record a USB microphone to a 16-bit PCM WAV with only the Windows built-in WinMM API (no packages).

  python record_wav.py --list
  python record_wav.py out.wav --seconds 600 [--device "ESP"] [--rate 48000] [--channels 7]

Keep the Windows recording level of the device at 100 % and turn off "audio enhancements",
otherwise Windows changes the samples (the LSB marker / sawtooth checks will then fail).
"""
import argparse
import array
import ctypes
import ctypes.wintypes as wt
import struct
import sys
import time

winmm = ctypes.WinDLL('winmm')

WAVE_FORMAT_PCM = 1
WAVE_FORMAT_IEEE_FLOAT = 3
WHDR_DONE = 0x1
CALLBACK_NULL = 0
MMSYSERR_NOERROR = 0


class WAVEFORMATEX(ctypes.Structure):
    _pack_ = 1                                      # 18 bytes, as in mmreg.h
    _fields_ = [('wFormatTag', wt.WORD), ('nChannels', wt.WORD), ('nSamplesPerSec', wt.DWORD),
                ('nAvgBytesPerSec', wt.DWORD), ('nBlockAlign', wt.WORD), ('wBitsPerSample', wt.WORD),
                ('cbSize', wt.WORD)]


WAVE_FORMAT_EXTENSIBLE = 0xFFFE
# KSDATAFORMAT_SUBTYPE_IEEE_FLOAT {00000003-0000-0010-8000-00aa00389b71}, as raw GUID bytes
KSDATAFORMAT_SUBTYPE_IEEE_FLOAT = (ctypes.c_ubyte * 16)(
    *struct.pack('<IHH', 3, 0, 0x10), *bytes.fromhex('800000aa00389b71'))


class WAVEFORMATEXTENSIBLE(ctypes.Structure):
    _pack_ = 1
    _fields_ = [('Format', WAVEFORMATEX), ('wValidBitsPerSample', wt.WORD), ('dwChannelMask', wt.DWORD),
                ('SubFormat', ctypes.c_ubyte * 16)]


class WAVEHDR(ctypes.Structure):
    pass


WAVEHDR._fields_ = [('lpData', ctypes.c_void_p), ('dwBufferLength', wt.DWORD), ('dwBytesRecorded', wt.DWORD),
                    ('dwUser', ctypes.c_size_t), ('dwFlags', wt.DWORD), ('dwLoops', wt.DWORD),
                    ('lpNext', ctypes.POINTER(WAVEHDR)), ('reserved', ctypes.c_size_t)]


class WAVEINCAPSW(ctypes.Structure):
    _fields_ = [('wMid', wt.WORD), ('wPid', wt.WORD), ('vDriverVersion', wt.UINT), ('szPname', wt.WCHAR * 32),
                ('dwFormats', wt.DWORD), ('wChannels', wt.WORD), ('wReserved1', wt.WORD)]


def check(rc, what):
    if rc != MMSYSERR_NOERROR:
        buf = ctypes.create_unicode_buffer(256)
        winmm.waveInGetErrorTextW(rc, buf, 256)
        sys.exit(f'{what} failed ({rc}): {buf.value}')


def devices():
    out = []
    for i in range(winmm.waveInGetNumDevs()):
        caps = WAVEINCAPSW()
        if winmm.waveInGetDevCapsW(ctypes.c_size_t(i), ctypes.byref(caps), ctypes.sizeof(caps)) == 0:
            out.append((i, caps.szPname))
    return out


def wav_header(rate, ch, nbytes):
    return (b'RIFF' + struct.pack('<I', 36 + nbytes) + b'WAVEfmt ' +
            struct.pack('<IHHIIHH', 16, WAVE_FORMAT_PCM, ch, rate, rate * ch * 2, ch * 2, 16) +
            b'data' + struct.pack('<I', nbytes))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', nargs='?')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--device', default='ESP', help='part of the device name (case-insensitive)')
    ap.add_argument('--seconds', type=float, default=60)
    ap.add_argument('--rate', type=int, default=48000)
    ap.add_argument('--channels', type=int, default=7)
    ap.add_argument('--mask', type=lambda s: int(s, 0), default=None,
                    help='channel mask to request (default: try 0x4, the firmware descriptor, then 0, then all)')
    a = ap.parse_args()

    devs = devices()
    if a.list or not a.out:
        for i, name in devs:
            print(f'{i}: {name}')
        return
    match = [(i, n) for i, n in devs if a.device.lower() in n.lower()]
    if not match:
        sys.exit(f'no input device matching "{a.device}"; available: ' + ', '.join(n for _, n in devs))
    dev_id, dev_name = match[0]

    # Capture as 32-bit float: Windows converts the device's 16-bit samples to float exactly, while
    # its own float -> 16-bit conversion adds dither (+-1..2 LSB). We convert back to 16-bit ourselves.
    # More than 2 channels need WAVEFORMATEXTENSIBLE. The channel mask must equal the device's own
    # (firmware descriptor: 0x4, front centre), otherwise the Windows mixer remaps the channels:
    # with mask 0 only 2 of 7 channels came through, rescaled. Other masks are only a fallback.
    hwi = wt.HANDLE()
    if a.channels <= 2:
        fmt = WAVEFORMATEX(WAVE_FORMAT_IEEE_FLOAT, a.channels, a.rate, a.rate * a.channels * 4, a.channels * 4, 32, 0)
        rc = winmm.waveInOpen(ctypes.byref(hwi), wt.UINT(dev_id), ctypes.byref(fmt), 0, 0, CALLBACK_NULL)
    else:
        for mask in ([a.mask] if a.mask is not None else (0x4, 0, (1 << a.channels) - 1)):
            fmt = WAVEFORMATEXTENSIBLE(
                WAVEFORMATEX(WAVE_FORMAT_EXTENSIBLE, a.channels, a.rate, a.rate * a.channels * 4,
                             a.channels * 4, 32, 22),
                32, mask, KSDATAFORMAT_SUBTYPE_IEEE_FLOAT)
            rc = winmm.waveInOpen(ctypes.byref(hwi), wt.UINT(dev_id), ctypes.byref(fmt), 0, 0, CALLBACK_NULL)
            if rc == MMSYSERR_NOERROR:
                break
    check(rc, 'waveInOpen')

    nbuf, buf_bytes = 16, a.rate * a.channels * 4 // 20          # 16 x 50 ms of float32
    bufs = [ctypes.create_string_buffer(buf_bytes) for _ in range(nbuf)]
    hdrs = [WAVEHDR() for _ in range(nbuf)]
    for b, h in zip(bufs, hdrs):
        h.lpData = ctypes.cast(b, ctypes.c_void_p)
        h.dwBufferLength = buf_bytes
        check(winmm.waveInPrepareHeader(hwi, ctypes.byref(h), ctypes.sizeof(h)), 'waveInPrepareHeader')
        check(winmm.waveInAddBuffer(hwi, ctypes.byref(h), ctypes.sizeof(h)), 'waveInAddBuffer')

    target = int(a.seconds * a.rate) * a.channels * 2
    written = 0
    inexact = 0          # float samples that were not an exact 16-bit value (= Windows processed them)
    with open(a.out, 'wb') as f:
        f.write(wav_header(a.rate, a.channels, 0))
        print(f'recording {a.seconds:g} s from "{dev_name}" to {a.out} ... (Ctrl+C stops early)')
        check(winmm.waveInStart(hwi), 'waveInStart')
        k, last_print = 0, time.time()
        try:
            while written < target:
                h = hdrs[k]
                while not (h.dwFlags & WHDR_DONE):
                    time.sleep(0.005)
                fl = array.array('f', ctypes.string_at(h.lpData, h.dwBytesRecorded))
                pcm = array.array('h', (min(32767, max(-32768, round(v * 32768.0))) for v in fl))
                inexact += sum(1 for v, p in zip(fl, pcm) if v * 32768.0 != p)
                data = pcm.tobytes()[:target - written]
                f.write(data)
                written += len(data)
                h.dwFlags &= ~WHDR_DONE
                h.dwBytesRecorded = 0
                check(winmm.waveInAddBuffer(hwi, ctypes.byref(h), ctypes.sizeof(h)), 'waveInAddBuffer')
                k = (k + 1) % nbuf
                if time.time() - last_print >= 10:
                    print(f'  {written / (a.rate * a.channels * 2):.0f} s', flush=True)
                    last_print = time.time()
        except KeyboardInterrupt:
            pass
        finally:
            winmm.waveInStop(hwi)
            winmm.waveInReset(hwi)
            for h in hdrs:
                winmm.waveInUnprepareHeader(hwi, ctypes.byref(h), ctypes.sizeof(h))
            winmm.waveInClose(hwi)
        f.seek(0)
        f.write(wav_header(a.rate, a.channels, written))
    print(f'done: {written // (a.channels * 2)} samples ({written / (a.rate * a.channels * 2):.1f} s)')
    if inexact:
        print(f'WARNING: {inexact} samples were not exact 16-bit values: Windows changed the audio '
              f'(recording level not 100 %, audio enhancements, or format conversion).')


if __name__ == '__main__':
    main()
