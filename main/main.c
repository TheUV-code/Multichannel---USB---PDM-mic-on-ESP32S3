/*
 * ESP32-S3 multichannel USB microphone
 *   up to 8 PDM MEMS mics -> I2S0 PDM RX, 4 data lines x (left, right), hardware PDM->PCM, 64x OSR
 *   -> USB Audio Class 2 via espressif/usb_device_uac 1.3.2 (local copy, TinyUSB 0.19)
 *   48 kHz, 16 bit, NUM_CH channels (default 7), PDM clock 3.072 MHz
 *
 * How many channels
 * -----------------
 *   - PDM side : I2S0 has 4 PDM data lines, each carries two mics (SEL = VDD -> right slot,
 *                SEL = GND -> left slot): 8 mics, all decimated in hardware.
 *   - USB side : full speed, and the ESP32-S3 USB-OTG has only 1 KB of FIFO RAM. TinyUSB keeps
 *                248 B for its RX FIFO and 64 B for EP0, so one isochronous IN packet must fit in
 *                712 B. A packet is (fs/1000 + 1) frames: 48 kHz x 7 ch x 2 B = 686 B fits,
 *                8 ch = 784 B does not. 32 kHz allows all 8, 96 kHz only 3. Checked below.
 *
 * Channel routing
 * ---------------
 * CH_SRC[] says, for every USB channel, which PDM line and which slot (R/L) it comes from, and
 * LINE_GPIO[] which GPIO feeds each line. The I2S slot mask is built from the slots in use and the
 * reader copies each USB channel from its slot, so a slot may feed several channels.
 *
 * ONE_MIC_TEST = 1 (one IM72D122V on PDM_DIN_GPIO, SEL = VDD): every line's data input is routed
 * to that same GPIO through the GPIO matrix and every channel uses a right slot. Channels 1-4 go
 * through four separate hardware decimators (lines 0-3), channels 5-8 reuse lines 0-3. All channels
 * must then carry the same signal; the statistics count samples that differ from channel 1.
 *
 * Clocking (unchanged from the single-mic build)
 * ----------------------------------------------
 * Host <-> ESP mismatch is handled inside TinyUSB 0.19 (EP-IN flow control). I2S <-> ESP mismatch
 * is handled here: i2s_reader_task drains DMA into a StreamBuffer, uac_input_cb returns one frame
 * more or less per 10 ms block depending on the StreamBuffer fill level. No sample is dropped,
 * duplicated or interpolated while streaming. A "frame" here is one sample of every channel.
 *
 * TEST_SAWTOOTH = 1 sends a 16-bit counter instead of the mics, channel k offset by k * 4096
 * (tools/check_continuity.py --channel k).
 * TEST_LSB_MARKER = 1 keeps the real mic signal and hides a PRBS-16 in bit 0 of every frame, the
 * same bit in every channel (tools/check_lsb_marker.py --channel k).
 */

#include <string.h>
#include <inttypes.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "driver/i2s_pdm.h"
#include "usb_device_uac.h"
#include "tusb.h"
#include "led_strip.h"

static const char *TAG = "mc_pdm";

/* ----------------------------------------------------------- audio format -- */
#define SAMPLE_RATE         48000                   /* must match CONFIG_UAC_SAMPLE_RATE */
#define NUM_CH              CONFIG_UAC_MIC_CHANNEL_NUM
#define FRAME_BYTES         (NUM_CH * 2)            /* one 16-bit sample per channel */

_Static_assert(CONFIG_UAC_SAMPLE_RATE == SAMPLE_RATE, "CONFIG_UAC_SAMPLE_RATE must equal SAMPLE_RATE");
_Static_assert(NUM_CH >= 1 && NUM_CH <= 8, "PDM RX on the ESP32-S3 has 8 slots (4 lines x L/R)");
_Static_assert(CONFIG_UAC_BYTES_PER_SAMPLE == 2, "PDM->PCM is 16 bit only: select CONFIG_UAC_BIT_RESOLUTION_16");
_Static_assert((CONFIG_UAC_TUSB_PID & 0x0F) == NUM_CH,
               "new channel count: give the device a new PID (low nibble = channels), Windows caches the format per PID");

/* ESP32-S3 USB-OTG FIFO: 1024 B total - RX FIFO 248 B - EP0 TX 64 B (TinyUSB 0.19, slave mode) */
#define USB_ISO_IN_MAX_BYTES 712
_Static_assert(CFG_TUD_AUDIO_FUNC_1_FORMAT_1_EP_SZ_IN <= USB_ISO_IN_MAX_BYTES,
               "too many channels for this sample rate: the ISO IN packet does not fit the USB FIFO "
               "(48 kHz: max 7 ch, 32 kHz: 8 ch, 96 kHz: 3 ch)");

/* ------------------------------------------------------------------ board -- */
/* 1 = Tenstar ESP32-S3 board, 0 = original dev board */
#define BOARD_TENSTAR       1

#if BOARD_TENSTAR
#define PDM_CLK_GPIO        GPIO_NUM_6              /* clock to every mic */
#define PDM_DIN_GPIO        GPIO_NUM_7              /* the mic of the single-mic test */
#define LED_GPIO            GPIO_NUM_21             /* on-board WS2812 */
#else
#define PDM_CLK_GPIO        GPIO_NUM_18
#define PDM_DIN_GPIO        GPIO_NUM_17
#define LED_GPIO            GPIO_NUM_38
#endif

/* 1 = one mic on PDM_DIN_GPIO feeds every channel (right slots of lines 0-3 only),
 * 2 = slot-order test: one mic, every line reads PDM_DIN_GPIO, but the full-array routing below
 *     (7 slots, right and left). R channels must then be bit-identical to each other, L channels
 *     to each other, and the two groups differ: this checks the DMA slot order before wiring 7 mics.
 * 0 = the full array (one mic per channel) */
#define ONE_MIC_TEST        1

typedef enum { R = 0, L = 1 } pdm_side_t;           /* R: mic SEL = VDD, L: mic SEL = GND */
typedef struct {
    uint8_t    line;                                /* PDM data line 0..3 */
    pdm_side_t side;
} ch_src_t;

#if ONE_MIC_TEST == 1
/* every line reads the same pin; the single mic (SEL = VDD) only talks in the right slot */
static const gpio_num_t LINE_GPIO[4] = { PDM_DIN_GPIO, PDM_DIN_GPIO, PDM_DIN_GPIO, PDM_DIN_GPIO };
static const ch_src_t   CH_SRC[8] = {
    {0, R}, {1, R}, {2, R}, {3, R},                 /* channels 1-4: four hardware decimators */
    {0, R}, {1, R}, {2, R}, {3, R},                 /* channels 5-8: copies of lines 0-3 */
};
#elif ONE_MIC_TEST == 2
/* slot-order test: full-array routing, every line on the single mic's pin */
static const gpio_num_t LINE_GPIO[4] = { PDM_DIN_GPIO, PDM_DIN_GPIO, PDM_DIN_GPIO, PDM_DIN_GPIO };
static const ch_src_t   CH_SRC[8] = {
    {0, R}, {0, L}, {1, R}, {1, L}, {2, R}, {2, L}, {3, R}, {3, L},
};
#else
/* full array: two mics per data line, one with SEL = VDD (R), one with SEL = GND (L).
 * Lines 1-3 pins are a proposal: any free GPIO works (not 0/3/45/46 strapping, 19/20 USB). */
static const gpio_num_t LINE_GPIO[4] = { PDM_DIN_GPIO, GPIO_NUM_8, GPIO_NUM_9, GPIO_NUM_10 };
static const ch_src_t   CH_SRC[8] = {
    {0, R}, {0, L}, {1, R}, {1, L}, {2, R}, {2, L}, {3, R}, {3, L},
};
#endif

/* ------------------------------------------------------------ level meter -- */
/* On-board RGB LED shows the loudest channel (RMS, dBFS re. a full-scale sine), as before:
 * hue blue -> red from LED_FLOOR_DB to 0 dBFS, brightness exponential in dB, peak-meter release. */
#define LED_FLOOR_DB        -84.0f
#define LED_MIN_BRIGHT      2.0f
#define LED_RELEASE_DB_S    24.0f
#define LED_UPDATE_MS       20

/* ------------------------------------------------------------- test modes -- */
#define TEST_SAWTOOTH       0
#define TEST_LSB_MARKER     1       /* ignored when TEST_SAWTOOTH is 1 */

/* ---------------------------------------------------------------- buffers -- */
/* I2S DMA: 2 ms per buffer, 8 buffers = 16 ms headroom */
#define DMA_FRAMES          (SAMPLE_RATE / 1000 * 2)
#define DMA_DESC_NUM        8
#define DMA_CHUNK_BYTES     (DMA_FRAMES * FRAME_BYTES)          /* one DMA buffer, as USB frames */

/* Block the component asks for in every input_cb call */
#define BLOCK_BYTES         (SAMPLE_RATE / 1000 * CONFIG_UAC_MIC_INTERVAL_MS * FRAME_BYTES)

/* Elastic buffer between I2S and USB */
#define SB_BYTES            (6 * BLOCK_BYTES)                   /* 60 ms capacity */
#define SB_TARGET           (3 * BLOCK_BYTES)                   /* 30 ms latency setpoint */
#define SB_HYST             (2 * DMA_CHUNK_BYTES)               /* +-4 ms dead band */
#define SB_AVG_ALPHA        0.05f

#define STREAM_GAP_MS       (5 * CONFIG_UAC_MIC_INTERVAL_MS)

#define READER_TASK_PRIO    (configMAX_PRIORITIES - 3)
#define READER_TASK_CORE    1
#define STATS_PERIOD_MS     5000

/* ------------------------------------------------------------------ state -- */
static i2s_chan_handle_t    s_rx;
static StreamBufferHandle_t s_sb;
static volatile uint32_t    s_last_cb_ms;

/* I2S slot routing, filled by routing_init() */
static uint32_t s_slot_mask;                        /* I2S_PDM_RX_LINEx_SLOT_x bits in use */
static int      s_n_slots;                          /* samples per I2S frame */
static uint8_t  s_ch_slot[NUM_CH];                  /* USB channel -> index in the I2S frame */

static struct {
    volatile uint32_t dma_ovf;
    volatile uint32_t sb_ovf;
    volatile uint32_t underrun;
    volatile uint32_t adj_plus;
    volatile uint32_t adj_minus;
    volatile uint32_t adj_deferred;
    volatile uint32_t usb_fifo_high;
    volatile uint32_t streams;
    volatile uint16_t usb_fifo_min;
    volatile uint16_t usb_fifo_max;
} s_stat;

/* per-channel statistics over one STATS_PERIOD_MS, written by the reader under s_rate_mux */
static portMUX_TYPE s_rate_mux = portMUX_INITIALIZER_UNLOCKED;
static uint64_t     s_rate_frames;
static int64_t      s_rate_t0_us, s_rate_t_us;
static int64_t      s_ch_sumsq[NUM_CH];
static uint32_t     s_ch_frames;
static uint32_t     s_slot_diff[8];                 /* ONE_MIC_TEST: samples != slot 0 */

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static inline bool is_streaming(void)
{
    return (uint32_t)(now_ms() - s_last_cb_ms) < STREAM_GAP_MS;
}

/* ---------------------------------------------------------------- I2S/PDM -- */
static IRAM_ATTR bool on_dma_overflow(i2s_chan_handle_t handle, i2s_event_data_t *event, void *ctx)
{
    s_stat.dma_ovf++;
    return false;
}

/* Slot bit of a (line, side): line n right = bit 2n, left = bit 2n+1 (I2S_PDM_RX_LINEn_SLOT_x).
 * The DMA delivers the enabled slots of one frame in ascending bit order (right before left). */
static void routing_init(void)
{
    s_slot_mask = 0;
    for (int c = 0; c < NUM_CH; c++) {
        s_slot_mask |= 1u << (CH_SRC[c].line * 2 + CH_SRC[c].side);
    }
    s_n_slots = __builtin_popcount(s_slot_mask);
    for (int c = 0; c < NUM_CH; c++) {
        uint32_t bit = 1u << (CH_SRC[c].line * 2 + CH_SRC[c].side);
        s_ch_slot[c] = (uint8_t)__builtin_popcount(s_slot_mask & (bit - 1));
        ESP_LOGI(TAG, "USB ch %d <- line %d %s (GPIO %d), I2S slot %d", c + 1, CH_SRC[c].line,
                 CH_SRC[c].side == R ? "right" : "left ", LINE_GPIO[CH_SRC[c].line], s_ch_slot[c]);
    }
}

static void pdm_mics_init(void)
{
    /* The driver sizes a DMA buffer as dma_frame_num x 2 B x (1 slot in mono, 2 in stereo) and does
     * not know about extra lines. Ask for as many of its "frames" as hold DMA_FRAMES real frames. */
    const int drv_slots = (s_n_slots == 1) ? 1 : 2;

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER); /* PDM RX only on I2S0 */
    chan_cfg.dma_desc_num  = DMA_DESC_NUM;
    chan_cfg.dma_frame_num = DMA_FRAMES * s_n_slots / drv_slots;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &s_rx));

    i2s_pdm_rx_config_t pdm_cfg = {
        .clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                   drv_slots == 1 ? I2S_SLOT_MODE_MONO : I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .clk = PDM_CLK_GPIO,
            .invert_flags = { .clk_inv = false },
        },
    };
    for (int i = 0; i < SOC_I2S_PDM_MAX_RX_LINES; i++) {
        pdm_cfg.gpio_cfg.dins[i] = LINE_GPIO[i];   /* only lines with a slot in the mask are connected */
    }
    pdm_cfg.clk_cfg.dn_sample_mode = I2S_PDM_DSR_8S;    /* 64x OSR: PDM clock = 64 * 48 kHz = 3.072 MHz */
    pdm_cfg.slot_cfg.slot_mask     = (i2s_pdm_slot_mask_t)s_slot_mask;
    ESP_ERROR_CHECK(i2s_channel_init_pdm_rx_mode(s_rx, &pdm_cfg));

    i2s_event_callbacks_t cbs = { .on_recv_q_ovf = on_dma_overflow };
    ESP_ERROR_CHECK(i2s_channel_register_event_callback(s_rx, &cbs, NULL));
}

/* ------------------------------------------------------------ level meter -- */
static volatile float s_level_db = -120.0f;         /* loudest channel, written by the reader */

#define FS_SINE_MS  (32768.0f * 32768.0f / 2.0f)    /* mean square of a 0 dBFS sine */

static float ms_to_db(double ms)
{
    return (ms > 0) ? 10.0f * log10f((float)(ms / FS_SINE_MS)) : -120.0f;
}

static void meter_update(const int64_t *chunk_sumsq, size_t frames)
{
    int64_t max = 0;
    for (int c = 0; c < NUM_CH; c++) {
        if (chunk_sumsq[c] > max) {
            max = chunk_sumsq[c];
        }
    }
    float db   = ms_to_db((double)max / (double)frames);
    float fall = s_level_db - LED_RELEASE_DB_S * (float)frames / (float)SAMPLE_RATE;
    s_level_db = (db > fall) ? db : fall;
}

static void hue_to_rgb(float hue, float v, uint32_t *r, uint32_t *g, uint32_t *b)
{
    float hp = hue / 60.0f;
    float x  = 1.0f - fabsf(fmodf(hp, 2.0f) - 1.0f);
    float fr = 0, fg = 0, fb = 0;
    if      (hp < 1) { fr = 1; fg = x; }
    else if (hp < 2) { fr = x; fg = 1; }
    else if (hp < 3) { fg = 1; fb = x; }
    else             { fg = x; fb = 1; }
    *r = (uint32_t)lroundf(fr * v);
    *g = (uint32_t)lroundf(fg * v);
    *b = (uint32_t)lroundf(fb * v);
}

static void led_task(void *arg)
{
    led_strip_handle_t led;
    led_strip_config_t cfg = {
        .strip_gpio_num = LED_GPIO,
        .max_leds       = 1,
    };
    led_strip_rmt_config_t rmt = {
        .resolution_hz  = 10 * 1000 * 1000,
        .flags.with_dma = false,
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&cfg, &rmt, &led));
    led_strip_clear(led);

    TickType_t wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LED_UPDATE_MS));
        float db = s_level_db;
        uint32_t r = 0, g = 0, b = 0;
        if (db > LED_FLOOR_DB) {
            float p = (db - LED_FLOOR_DB) / -LED_FLOOR_DB;
            if (p > 1.0f) {
                p = 1.0f;
            }
            float v = LED_MIN_BRIGHT * powf(255.0f / LED_MIN_BRIGHT, p);
            hue_to_rgb(240.0f * (1.0f - p), v, &r, &g, &b);
        }
        led_strip_set_pixel(led, 0, r, g, b);
        led_strip_refresh(led);
    }
}

/* ---------------------------------------------------------------- I2S reader -- */
static void i2s_reader_task(void *arg)
{
    static int16_t in[DMA_FRAMES * 8];              /* I2S frames, s_n_slots samples each */
    static int16_t out[DMA_FRAMES * NUM_CH];        /* USB frames, NUM_CH samples each */
    const size_t in_frame_bytes = (size_t)s_n_slots * 2;
#if TEST_SAWTOOTH
    uint16_t saw = 0;
#elif TEST_LSB_MARKER
    uint16_t h = 0xACE1;                            /* PRBS-16 state, see the single-mic build */
#endif

    while (1) {
        size_t n = 0;
        if (i2s_channel_read(s_rx, in, DMA_FRAMES * in_frame_bytes, &n, portMAX_DELAY) != ESP_OK || n == 0) {
            continue;
        }
        const size_t frames = n / in_frame_bytes;
        int64_t t = esp_timer_get_time();

        /* route slots to channels, measure the real mic data */
        int64_t  sumsq[NUM_CH] = {0};
        uint32_t diff[8] = {0};
        for (size_t f = 0; f < frames; f++) {
            const int16_t *src = &in[f * s_n_slots];
            int16_t       *dst = &out[f * NUM_CH];
            for (int c = 0; c < NUM_CH; c++) {
                int16_t v = src[s_ch_slot[c]];
                dst[c] = v;
                sumsq[c] += (int32_t)v * v;
            }
#if ONE_MIC_TEST
            for (int s = 1; s < s_n_slots; s++) {
                diff[s] += (src[s] != src[0]);
            }
#endif
        }
        meter_update(sumsq, frames);

#if TEST_SAWTOOTH
        for (size_t f = 0; f < frames; f++, saw++) {
            for (int c = 0; c < NUM_CH; c++) {
                out[f * NUM_CH + c] = (int16_t)(saw + c * 4096);
            }
        }
#elif TEST_LSB_MARKER
        for (size_t f = 0; f < frames; f++) {
            uint16_t bit = ((h >> 15) ^ (h >> 13) ^ (h >> 12) ^ (h >> 10)) & 1;
            h = (uint16_t)((h << 1) | bit);
            for (int c = 0; c < NUM_CH; c++) {
                int16_t *s = &out[f * NUM_CH + c];
                *s = (int16_t)(((uint16_t)*s & 0xFFFEu) | bit);
            }
        }
#endif

        portENTER_CRITICAL(&s_rate_mux);
        if (s_rate_t0_us == 0) {
            s_rate_t0_us = t;
        } else {
            s_rate_frames += frames;
            s_rate_t_us = t;
        }
        for (int c = 0; c < NUM_CH; c++) {
            s_ch_sumsq[c] += sumsq[c];
        }
        for (int s = 0; s < 8; s++) {
            s_slot_diff[s] += diff[s];
        }
        s_ch_frames += frames;
        portEXIT_CRITICAL(&s_rate_mux);

        const size_t bytes = frames * FRAME_BYTES;
        if (xStreamBufferSpacesAvailable(s_sb) >= bytes) {
            xStreamBufferSend(s_sb, out, bytes, 0);
        } else if (is_streaming()) {
            s_stat.sb_ovf++;
        }
    }
}

/* ------------------------------------------------------------- USB / UAC -- */
static void sb_trim_to_target(uint8_t *scratch, size_t scratch_len)
{
    size_t fill = xStreamBufferBytesAvailable(s_sb);
    size_t drop = (fill > SB_TARGET) ? (fill - SB_TARGET) : 0;
    drop -= drop % FRAME_BYTES;
    scratch_len -= scratch_len % FRAME_BYTES;
    while (drop > 0) {
        size_t d = xStreamBufferReceive(s_sb, scratch, (drop < scratch_len) ? drop : scratch_len, 0);
        if (d == 0) {
            break;
        }
        drop -= d;
    }
}

/* Called from usb_mic_task (component) every CONFIG_UAC_MIC_INTERVAL_MS with len = one interval */
static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *ctx)
{
    static float avg;

    if (!is_streaming()) {
        sb_trim_to_target(buf, len);
        avg = (float)xStreamBufferBytesAvailable(s_sb);
        s_stat.streams++;
    }
    s_last_cb_ms = now_ms();

    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    uint16_t usb_free  = tu_fifo_remaining(ff);
    uint16_t usb_level = tu_fifo_depth(ff) - usb_free;
    if (usb_level < s_stat.usb_fifo_min) s_stat.usb_fifo_min = usb_level;
    if (usb_level > s_stat.usb_fifo_max) s_stat.usb_fifo_max = usb_level;
    if (usb_free < len) {
        s_stat.usb_fifo_high++;
    }

    size_t fill = xStreamBufferBytesAvailable(s_sb);
    avg += SB_AVG_ALPHA * ((float)fill - avg);

    size_t want = len;
    if (avg > SB_TARGET + SB_HYST) {
        if (usb_free >= len + FRAME_BYTES) {        /* one extra frame only if it surely fits */
            want = len + FRAME_BYTES;
            s_stat.adj_plus++;
        } else {
            s_stat.adj_deferred++;
        }
    } else if (avg < SB_TARGET - SB_HYST) {
        want = len - FRAME_BYTES;
        s_stat.adj_minus++;
    }

    size_t got = xStreamBufferReceive(s_sb, buf, want, 0);
    got -= got % FRAME_BYTES;
    if (got < want) {
        s_stat.underrun++;
    }
    *bytes_read = got;
    return ESP_OK;  /* never return an error: usb_mic_task would spin without its delay */
}

/* ------------------------------------------------------------- statistics -- */
static void stats_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(STATS_PERIOD_MS));

        int64_t  sumsq[NUM_CH];
        uint32_t diff[8];
        portENTER_CRITICAL(&s_rate_mux);
        uint64_t frames  = s_rate_frames;
        int64_t  span    = s_rate_t_us - s_rate_t0_us;
        uint32_t ch_frms = s_ch_frames;
        memcpy(sumsq, s_ch_sumsq, sizeof(sumsq));
        memcpy(diff, s_slot_diff, sizeof(diff));
        memset(s_ch_sumsq, 0, sizeof(s_ch_sumsq));
        memset(s_slot_diff, 0, sizeof(s_slot_diff));
        s_ch_frames = 0;
        portEXIT_CRITICAL(&s_rate_mux);

        double ppm = 0.0;
        if (span > 0) {
            double fs = (double)frames * 1e6 / (double)span;
            ppm = (fs / SAMPLE_RATE - 1.0) * 1e6;
        }

        uint16_t fmin = s_stat.usb_fifo_min, fmax = s_stat.usb_fifo_max;
        s_stat.usb_fifo_min = UINT16_MAX;
        s_stat.usb_fifo_max = 0;

        ESP_LOGI(TAG, "%s sb=%u/%u B | I2S %+.1f ppm | adj +%" PRIu32 " -%" PRIu32 " def %" PRIu32
                 " | usbfifo %u..%u high %" PRIu32 " | ERR dma_ovf %" PRIu32 " sb_ovf %" PRIu32 " underrun %" PRIu32,
                 is_streaming() ? "REC " : "idle",
                 (unsigned)xStreamBufferBytesAvailable(s_sb), (unsigned)SB_TARGET, ppm,
                 s_stat.adj_plus, s_stat.adj_minus, s_stat.adj_deferred,
                 is_streaming() ? fmin : 0, is_streaming() ? fmax : 0, s_stat.usb_fifo_high,
                 s_stat.dma_ovf, s_stat.sb_ovf, s_stat.underrun);

        /* per-channel RMS (dBFS) over the period */
        char line[160];
        int  pos = 0;
        for (int c = 0; c < NUM_CH && ch_frms > 0; c++) {
            pos += snprintf(line + pos, sizeof(line) - pos, " %d:%.1f", c + 1,
                            ms_to_db((double)sumsq[c] / ch_frms));
        }
        ESP_LOGI(TAG, "  level dBFS%s", line);

#if ONE_MIC_TEST
        /* all slots read the same pin, so they must be bit-identical to slot 0 */
        pos = 0;
        for (int s = 1; s < s_n_slots; s++) {
            pos += snprintf(line + pos, sizeof(line) - pos, " %d:%" PRIu32, s, diff[s]);
        }
        ESP_LOGI(TAG, "  samples differing from I2S slot 0 (of %" PRIu32 "):%s", ch_frms, pos ? line : " -");
#else
        (void)diff;
#endif
    }
}

/* -------------------------------------------------------------------- main -- */
void app_main(void)
{
    ESP_LOGI(TAG, "PDM USB mic array: %d ch, %d Hz, 16 bit, 64x OSR, USB packet max %d B, interval %d ms%s%s",
             NUM_CH, SAMPLE_RATE, CFG_TUD_AUDIO_FUNC_1_FORMAT_1_EP_SZ_IN, CONFIG_UAC_MIC_INTERVAL_MS,
             ONE_MIC_TEST == 1 ? ", ONE MIC TEST" : (ONE_MIC_TEST == 2 ? ", SLOT ORDER TEST" : ""),
             TEST_SAWTOOTH ? ", SAWTOOTH TEST" : (TEST_LSB_MARKER ? ", LSB MARKER TEST" : ""));

    routing_init();

    s_stat.usb_fifo_min = UINT16_MAX;
    s_sb = xStreamBufferCreate(SB_BYTES, FRAME_BYTES);
    assert(s_sb);

    pdm_mics_init();
    xTaskCreatePinnedToCore(i2s_reader_task, "i2s_reader", 4096, NULL, READER_TASK_PRIO, NULL, READER_TASK_CORE);
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx));

    uac_device_config_t uac_cfg = {
        .skip_tinyusb_init = false,
        .output_cb     = NULL,
        .input_cb      = uac_input_cb,
        .set_mute_cb   = NULL,
        .set_volume_cb = NULL,
        .cb_ctx        = NULL,
    };
    ESP_ERROR_CHECK(uac_device_init(&uac_cfg));

    xTaskCreatePinnedToCore(stats_task, "stats", 4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(led_task, "led", 4096, NULL, 2, NULL, 0);
}
