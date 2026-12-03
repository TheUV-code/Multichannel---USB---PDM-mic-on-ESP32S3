# multichannel_PDM

ESP32-S3 multichannel USB microphone: up to 8 PDM MEMS mics on I2S0 (hardware PDM→PCM), streamed
as one USB Audio Class 2 input device. It uses the same audio path as `pdm_usb_mic` (usb_device_uac
1.3.2, TinyUSB 0.19, the same elastic buffer and ±1-frame rate matching).

Default: **48 kHz, 16 bit, 7 channels**, PDM clock 3.072 MHz (64× OSR). The USB device is
"ESP PDM Mic Array", VID:PID 303A:8407.

## How many channels the ESP32-S3 can stream

| limit | what it allows |
|---|---|
| I2S0 PDM RX: 4 data lines × (left, right) slot | 8 mics |
| USB full speed, 1 KB USB-OTG FIFO → ISO IN packet ≤ 712 B | 48 kHz: **7 ch** · 32 kHz: 8 ch · 96 kHz: 3 ch |

One packet is (fs/1000 + 1) frames × channels × 2 B. At 48 kHz, 8 channels need 784 B. That would
only fit if TinyUSB's FIFO split were patched, which this project doesn't do. `main.c` fails the
build if the configured rate and channel count don't fit.

To change the format, edit `sdkconfig.defaults` (`CONFIG_UAC_SAMPLE_RATE`, `CONFIG_UAC_MIC_CHANNEL_NUM`,
and a **new** `CONFIG_UAC_TUSB_PID`, because Windows caches the format per PID). Also change
`SAMPLE_RATE` in `main.c`, then delete `sdkconfig` and rebuild.

## Wiring

| signal | GPIO (Tenstar board) |
|---|---|
| PDM CLK (to every mic) | 6 |
| line 0 DATA | 7 |
| line 1/2/3 DATA (full array) | 8 / 9 / 10 (a suggestion; edit `LINE_GPIO`) |
| on-board WS2812 level LED | 21 |

Each data line carries two mics: SEL = VDD → right slot, SEL = GND → left slot.

### Single-mic test (`ONE_MIC_TEST = 1`, default)

Connect one IM72D122V to CLK = GPIO6 and DATA = GPIO7, with SEL = VDD. All four PDM data lines read
GPIO7, and every USB channel takes a right slot:

| USB channel | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| source | L0 R | L1 R | L2 R | L3 R | L0 R | L1 R | L2 R |

Channels 1–4 each go through their own hardware decimator. Channels 5–7 are software copies of
lines 0–2. With a single mic the left slots are empty (the mic is high-Z there), so they aren't used.
Every 5 s the serial log shows the level of every channel and how many samples of I2S slots 1–3
differed from slot 0. All of those counts should be 0.

### Slot-order test (`ONE_MIC_TEST = 2`)

This test uses the same single mic on GPIO7 with the full-array routing: 7 I2S slots (lines 0–3,
right and left), every line reading GPIO7. Record it and run `tools\check_slot_order.py out.wav`.
The right channels 1/3/5/7 must be bit-identical. The left channels 2/4/6 sample the half-period
where the mic has released the line, so they decode a floating pin: loud noise around −30 dBFS that
differs from the right channels. Tested on the Tenstar board: PASS. The DMA delivers line 0 R, line 0 L,
line 1 R, … as `routing_init()` assumes.

### Full array (`ONE_MIC_TEST = 0`)

The channels are mapped ch1 = L0 R, ch2 = L0 L, ch3 = L1 R, … ch7 = L3 R. Edit `CH_SRC` / `LINE_GPIO`
in `main.c` to match your wiring.

## Tenstar ESP32-S3 Zero (single USB-C, ESP32-S3FH4R2)

- The firmware uses the chip's only USB port for audio. After flashing, the USB-Serial-JTAG port
  disappears and the board appears as "ESP mic" (303A:8407).
- To flash again, put the board into download mode by hand: hold BOOT, tap RST (or plug in while
  holding BOOT). The COM port then comes back (it was COM8 here).
- esptool's "Hard resetting via RTS" can leave the board in download mode, so press RST after
  flashing. `esptool --before no_reset --after watchdog_reset chip_id` also starts the app.
- The serial statistics come out on UART0 (TX = GPIO43). Read them with a USB-UART adapter (the
  CP210x, COM12) and `tools\monitor.cmd COM12`.

## Tools

- `tools\build.cmd` builds the project. Pass arguments to run any idf.py command, e.g. `tools\build.cmd -p COM12 flash monitor`.
- `tools\monitor.cmd COM12` opens the serial monitor without resetting the board.
- `tools\record_wav.py out.wav --seconds 60 --channels 7` records all channels. Windows knows the device as
  7 channels with channel mask 0x4, because the descriptor sets only "front centre". The recorder
  requests that mask so Windows passes the channels through unchanged. With any other mask the
  Windows mixer remaps them (only 2 of 7 came through, rescaled).
  A glitch in the first ~10 ms of a recording is the stream start; the old GUI ignores the first 100 ms.
- `tools\check_lsb_marker.py out.wav --channel K` runs the continuity check on a real recording (`TEST_LSB_MARKER = 1`).
- `tools\check_slot_order.py out.wav` checks a `ONE_MIC_TEST = 2` recording.
- `tools\check_continuity.py out.wav K` checks a `TEST_SAWTOOTH = 1` recording. Channel K counts from (K-1)·4096.
