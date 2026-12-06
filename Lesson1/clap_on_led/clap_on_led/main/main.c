
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <ctype.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"

#include "driver/gpio.h"
#include "driver/i2s_std.h"

#include "esp_log.h"
#include "esp_err.h"
#include "led_strip.h"
#include "esp_partition.h"
#include "esp_heap_caps.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_ssd1306.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"

// ==================================================
// CONFIGURATION
// ==================================================

#define TAG "AUDIO_TEST"

// INMP441 - I2S0 RX
#define MIC_BCLK       GPIO_NUM_5
#define MIC_WS         GPIO_NUM_4
#define MIC_DOUT       GPIO_NUM_6

// MAX98357A - I2S1 TX
#define AMP_BCLK       GPIO_NUM_15
#define AMP_LRC        GPIO_NUM_16
#define AMP_DIN        GPIO_NUM_7

// LED
#define LED_GPIO       GPIO_NUM_2

// Audio
#define SAMPLE_RATE    16000
#define BUFFER_SIZE    128

// Record 2 seconds
#define RECORD_SECONDS 2
#define RECORD_SAMPLES (SAMPLE_RATE * RECORD_SECONDS)

// Playback: auto gain raises the recording to this peak level,
// but never more than PLAYBACK_MAX_GAIN times
#define PLAYBACK_TARGET_PEAK 20000
#define PLAYBACK_MAX_GAIN    16

// Mic output needs time to settle after RX is (re)enabled
#define MIC_SETTLE_MS  300

// Clap detection
#define MIN_AVG_THRESHOLD   500
#define MIN_PEAK_THRESHOLD  20000
#define MAX_PEAK_THRESHOLD  8300000

#define REQUIRED_SOUND_BLOCKS 3

#define LED_ON_TIME_MS 300
#define COOLDOWN_MS    500
#define LOG_INTERVAL_MS 500

// Playback buffer: 256 stereo frames
#define PLAYBACK_CHUNK_FRAMES 256

// ==================================================
// GLOBAL VARIABLES
// ==================================================

static i2s_chan_handle_t rx_handle = NULL;
static i2s_chan_handle_t tx_handle = NULL;

// 2 seconds of 16-bit mono PCM
static int16_t record_buffer[RECORD_SAMPLES];

// Microphone input buffer
static int32_t mic_samples[BUFFER_SIZE];

// Stereo output buffer
static int16_t tx_buffer[PLAYBACK_CHUNK_FRAMES * 2];

static bool led_is_on = false;
static bool has_triggered = false;

static int consecutive_sound_blocks = 0;

static TickType_t led_off_tick = 0;
static TickType_t last_trigger_tick = 0;
static TickType_t last_log_tick = 0;

// ==================================================
// LED
// ==================================================

static void led_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&config));

    gpio_set_level(LED_GPIO, 0);
}

static void led_turn_on(void)
{
    gpio_set_level(LED_GPIO, 1);

    led_is_on = true;

    led_off_tick =
        xTaskGetTickCount() +
        pdMS_TO_TICKS(LED_ON_TIME_MS);
}

static void led_update(void)
{
    if (led_is_on &&
        (int32_t)(
            xTaskGetTickCount() - led_off_tick
        ) >= 0) {

        gpio_set_level(LED_GPIO, 0);

        led_is_on = false;
    }
}

// Turn off the on-board RGB LED (GPIO48 or GPIO38 depending on board)
static void onboard_rgb_off(void)
{
    const int pins[] = {48, 38};

    for (int i = 0; i < 2; i++) {

        led_strip_config_t strip_config = {
            .strip_gpio_num = pins[i],
            .max_leds = 1
        };

        led_strip_rmt_config_t rmt_config = {
            .resolution_hz = 10 * 1000 * 1000
        };

        led_strip_handle_t strip = NULL;

        ESP_ERROR_CHECK(led_strip_new_rmt_device(
            &strip_config,
            &rmt_config,
            &strip
        ));

        ESP_ERROR_CHECK(led_strip_clear(strip));
        ESP_ERROR_CHECK(led_strip_del(strip));
    }
}

// ==================================================
// I2S MICROPHONE INITIALIZATION
// ==================================================

static void i2s_mic_init(void)
{
    i2s_chan_config_t chan_config =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_0,
            I2S_ROLE_MASTER
        );

    ESP_ERROR_CHECK(i2s_new_channel(
        &chan_config,
        NULL,
        &rx_handle
    ));

    i2s_std_config_t std_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT,
            I2S_SLOT_MODE_MONO
        ),

        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_BCLK,
            .ws = MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_DOUT,

            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    // INMP441 L/R nối GND -> LEFT
    std_config.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(
        rx_handle,
        &std_config
    ));

    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));

    ESP_LOGI(TAG, "INMP441 initialized");
}

// ==================================================
// I2S MAX98357A INITIALIZATION
// ==================================================

static void i2s_amp_init(void)
{
    i2s_chan_config_t chan_config =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_1,
            I2S_ROLE_MASTER
        );

    // Send silence when idle instead of repeating old audio
    chan_config.auto_clear = true;

    ESP_ERROR_CHECK(i2s_new_channel(
        &chan_config,
        &tx_handle,
        NULL
    ));

    i2s_std_config_t std_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

        // Stereo: duplicate audio to left and right
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT,
            I2S_SLOT_MODE_STEREO
        ),

        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = AMP_BCLK,
            .ws = AMP_LRC,
            .dout = AMP_DIN,
            .din = I2S_GPIO_UNUSED,

            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(
        tx_handle,
        &std_config
    ));

    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));

    ESP_LOGI(TAG, "MAX98357A initialized");
}

// ==================================================
// AUDIO ANALYSIS
// ==================================================

static void analyze_audio(
    int32_t *data,
    int count,
    int64_t *avg,
    int64_t *peak
)
{
    int64_t sum = 0;
    int64_t max_value = 0;

    for (int i = 0; i < count; i++) {

        // Convert microphone 24-bit sample
        int32_t value = data[i] >> 8;

        int64_t magnitude = value;

        if (magnitude < 0) {
            magnitude = -magnitude;
        }

        sum += magnitude;

        if (magnitude > max_value) {
            max_value = magnitude;
        }
    }

    *avg = sum / count;
    *peak = max_value;
}

// ==================================================
// CLAP DETECTION
// ==================================================

static bool detect_clap(int64_t avg, int64_t peak)
{
    TickType_t now = xTaskGetTickCount();

    if (avg < MIN_AVG_THRESHOLD ||
        peak < MIN_PEAK_THRESHOLD ||
        peak >= MAX_PEAK_THRESHOLD) {

        consecutive_sound_blocks = 0;

        return false;
    }

    consecutive_sound_blocks++;

    if (consecutive_sound_blocks < REQUIRED_SOUND_BLOCKS) {
        return false;
    }

    consecutive_sound_blocks = 0;

    if (has_triggered &&
        (now - last_trigger_tick) <
        pdMS_TO_TICKS(COOLDOWN_MS)) {

        return false;
    }

    last_trigger_tick = now;
    has_triggered = true;

    return true;
}

// ==================================================
// RECORD AUDIO
// ==================================================

// High-pass filter: removes the DC offset of the microphone.
// Works in place on raw I2S samples (24-bit value in the upper bits).
static void remove_dc_offset(int32_t *data, int count)
{
    static float prev_input = 0;
    static float prev_output = 0;

    for (int i = 0; i < count; i++) {

        float input = (float)(data[i] >> 8);
        float output = input - prev_input + 0.97f * prev_output;

        prev_input = input;
        prev_output = output;

        if (output > 8388607.0f) {
            output = 8388607.0f;
        }

        if (output < -8388608.0f) {
            output = -8388608.0f;
        }

        data[i] = (int32_t)output * 256;
    }
}

// Read and throw away audio while the microphone settles
static void settle_microphone(void)
{
    int blocks = SAMPLE_RATE * MIC_SETTLE_MS / 1000 / BUFFER_SIZE;

    for (int n = 0; n < blocks; n++) {

        size_t bytes_read = 0;

        if (i2s_channel_read(rx_handle, mic_samples,
                             sizeof(mic_samples),
                             &bytes_read, 100) == ESP_OK) {

            remove_dc_offset(mic_samples,
                             bytes_read / sizeof(int32_t));
        }

        led_update();
    }
}

static bool record_audio(void)
{
    settle_microphone();

    ESP_LOGI(TAG, "Recording started: %d seconds",
             RECORD_SECONDS);

    size_t recorded = 0;

    last_log_tick = xTaskGetTickCount();

    while (recorded < RECORD_SAMPLES) {

        size_t bytes_read = 0;

        esp_err_t ret = i2s_channel_read(
            rx_handle,
            mic_samples,
            sizeof(mic_samples),
            &bytes_read,
            100
        );

        led_update();

        if (ret != ESP_OK && bytes_read == 0) {

            if (ret != ESP_ERR_TIMEOUT) {
                ESP_LOGE(TAG, "I2S RX error: %s",
                         esp_err_to_name(ret));
                return false;
            }

            continue;
        }

        int count = bytes_read / sizeof(int32_t);

        if (count <= 0) {
            continue;
        }

        // Prevent buffer overflow
        if (count > RECORD_SAMPLES - recorded) {
            count = RECORD_SAMPLES - recorded;
        }

        int64_t avg = 0;
        int64_t peak = 0;

        // Raw range before filtering: 0..0 means no data from the mic
        int32_t raw_min = mic_samples[0] >> 8;
        int32_t raw_max = raw_min;

        for (int i = 1; i < count; i++) {

            int32_t value = mic_samples[i] >> 8;

            if (value < raw_min) {
                raw_min = value;
            }

            if (value > raw_max) {
                raw_max = value;
            }
        }

        if ((xTaskGetTickCount() - last_log_tick) >=
            pdMS_TO_TICKS(LOG_INTERVAL_MS)) {

            ESP_LOGI(TAG, "RAW min=%d max=%d",
                     (int)raw_min, (int)raw_max);
        }

        remove_dc_offset(mic_samples, count);

        analyze_audio(
            mic_samples,
            count,
            &avg,
            &peak
        );

        // Convert to 16-bit PCM (loudness is fixed later by auto gain)
        for (int i = 0; i < count; i++) {

            int32_t value = mic_samples[i] >> 16;

            if (value > 32767) {
                value = 32767;
            }

            if (value < -32768) {
                value = -32768;
            }

            record_buffer[recorded++] = (int16_t)value;
        }

        TickType_t now = xTaskGetTickCount();

        if ((now - last_log_tick) >=
            pdMS_TO_TICKS(LOG_INTERVAL_MS)) {

            ESP_LOGI(
                TAG,
                "Recording AVG=%lld PEAK=%lld",
                (long long)avg,
                (long long)peak
            );

            last_log_tick = now;
        }

        // Keep clap detection active while recording
        if (detect_clap(avg, peak)) {

            ESP_LOGI(TAG, "CLAP DETECTED!");

            led_turn_on();
        }
    }

    ESP_LOGI(TAG, "Recording completed: %u samples",
             (unsigned)recorded);

    return true;
}

// ==================================================
// PLAYBACK AUDIO
// ==================================================

static float find_playback_gain(void)
{
    int32_t peak = 1;

    for (size_t i = 0; i < RECORD_SAMPLES; i++) {

        int32_t magnitude = record_buffer[i];

        if (magnitude < 0) {
            magnitude = -magnitude;
        }

        if (magnitude > peak) {
            peak = magnitude;
        }
    }

    float gain = (float)PLAYBACK_TARGET_PEAK / peak;

    if (gain > PLAYBACK_MAX_GAIN) {
        gain = PLAYBACK_MAX_GAIN;
    }

    ESP_LOGI(TAG, "Recorded peak=%d, playback gain=%.1f",
             (int)peak, gain);

    return gain;
}

static int16_t apply_gain(int16_t sample, float gain)
{
    int32_t value = (int32_t)(sample * gain);

    if (value > 32767) {
        value = 32767;
    }

    if (value < -32768) {
        value = -32768;
    }

    return (int16_t)value;
}

static bool playback_audio(void)
{
    ESP_LOGI(TAG, "Playback started");

    // Pause microphone RX to avoid feedback
    ESP_ERROR_CHECK(i2s_channel_disable(rx_handle));

    size_t played = 0;

    float gain = find_playback_gain();

    while (played < RECORD_SAMPLES) {

        size_t frames = RECORD_SAMPLES - played;

        if (frames > PLAYBACK_CHUNK_FRAMES) {
            frames = PLAYBACK_CHUNK_FRAMES;
        }

        // Duplicate mono audio into stereo
        for (size_t i = 0; i < frames; i++) {

            int16_t sample =
                apply_gain(record_buffer[played + i], gain);

            tx_buffer[i * 2] = sample;
            tx_buffer[i * 2 + 1] = sample;
        }

        size_t bytes_to_write =
            frames * 2 * sizeof(int16_t);

        size_t bytes_written = 0;

        esp_err_t ret = i2s_channel_write(
            tx_handle,
            tx_buffer,
            bytes_to_write,
            &bytes_written,
            1000
        );

        if (ret != ESP_OK || bytes_written == 0) {

            ESP_LOGE(
                TAG,
                "I2S TX error: %s",
                esp_err_to_name(ret)
            );

            i2s_channel_enable(rx_handle);

            return false;
        }

        played += bytes_written /
                  (2 * sizeof(int16_t));

        led_update();
    }

    ESP_LOGI(TAG, "Playback completed");

    // Resume microphone RX
    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));

    return true;
}

// ==================================================
// MAIN AUDIO TASK
// ==================================================

static void audio_task(void *arg)
{
    ESP_LOGI(TAG, "Audio test started");

    while (1) {

        // 1. Record 2 seconds
        bool recorded = record_audio();

        if (!recorded) {
            ESP_LOGW(TAG, "Recording failed, retrying...");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        // 2. Playback recorded audio
        playback_audio();

        // 3. Wait before next recording
        ESP_LOGI(TAG, "Next recording in 1 second");

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ==================================================
// HARDWARE SELF TEST (LED + speaker, no microphone)
// ==================================================

static void hardware_self_test(void)
{
    // 500 Hz square wave: 32 samples per period at 16 kHz
    for (int i = 0; i < PLAYBACK_CHUNK_FRAMES; i++) {

        int16_t sample = ((i % 32) < 16) ? 8000 : -8000;

        tx_buffer[i * 2] = sample;
        tx_buffer[i * 2 + 1] = sample;
    }

    for (int n = 1; n <= 3; n++) {

        ESP_LOGI(TAG, "SELF TEST %d/3: LED ON + BEEP", n);

        gpio_set_level(LED_GPIO, 1);

        for (int sent = 0;
             sent < SAMPLE_RATE;
             sent += PLAYBACK_CHUNK_FRAMES) {

            size_t bytes_written = 0;

            ESP_ERROR_CHECK(i2s_channel_write(
                tx_handle,
                tx_buffer,
                sizeof(tx_buffer),
                &bytes_written,
                1000
            ));
        }

        ESP_LOGI(TAG, "SELF TEST %d/3: OFF", n);

        gpio_set_level(LED_GPIO, 0);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ==================================================
// CONTINUOUS SPEAKER TEST
// ==================================================

// 1 = play tones forever (for checking wiring), 0 = normal program
#define SPEAKER_TEST_MODE 0

// Read back the pad level of an I2S output pin while it is running
static void check_output_pin(const char *name, gpio_num_t pin)
{
    ESP_ERROR_CHECK(gpio_input_enable(pin));

    int high_count = 0;

    for (int i = 0; i < 100000; i++) {
        high_count += gpio_get_level(pin);
    }

    ESP_LOGI(TAG, "PIN CHECK %s (GPIO%d): high %d%%",
             name, (int)pin, high_count / 1000);
}

// Play silence or a 1 kHz tone and return the 1 kHz level heard by the mic
static float measure_1khz(int amplitude)
{
    for (int i = 0; i < PLAYBACK_CHUNK_FRAMES; i++) {

        int16_t sample = ((i % 16) < 8) ? amplitude : -amplitude;

        tx_buffer[i * 2] = sample;
        tx_buffer[i * 2 + 1] = sample;
    }

    float total = 0;
    int blocks = 0;

    for (int n = 0; n < 100; n++) {

        size_t bytes = 0;

        ESP_ERROR_CHECK(i2s_channel_write(
            tx_handle, tx_buffer, sizeof(tx_buffer), &bytes, 1000));

        // Two mic reads of 128 samples match one 256-frame write
        float s = 0;
        float c = 0;

        for (int half = 0; half < 2; half++) {

            ESP_ERROR_CHECK(i2s_channel_read(
                rx_handle, mic_samples, sizeof(mic_samples),
                &bytes, 1000));

            for (int i = 0; i < BUFFER_SIZE; i++) {

                float value = (float)(mic_samples[i] >> 8);
                float angle = 2.0f * (float)M_PI * (i % 16) / 16.0f;

                s += value * sinf(angle);
                c += value * cosf(angle);
            }
        }

        // Skip the first blocks while buffers settle
        if (n >= 30) {
            total += 2.0f * sqrtf(s * s + c * c) / (2 * BUFFER_SIZE);
            blocks++;
        }
    }

    return total / blocks;
}

static void speaker_test_loop(void)
{
    bool high = false;

    // Start the clocks before reading the pins back
    measure_1khz(12000);

    check_output_pin("BCLK", AMP_BCLK);
    check_output_pin("LRC ", AMP_LRC);
    check_output_pin("DIN ", AMP_DIN);

    for (int n = 1; n <= 3; n++) {

        float quiet = measure_1khz(0);
        float tone = measure_1khz(12000);

        ESP_LOGI(TAG, "LOOPBACK %d: silent=%.0f tone=%.0f ratio=%.1f",
                 n, quiet, tone, tone / (quiet + 1.0f));
    }

    while (1) {

        // Samples per period at 16 kHz: 32 = 500 Hz, 16 = 1000 Hz
        int period = high ? 16 : 32;

        for (int i = 0; i < PLAYBACK_CHUNK_FRAMES; i++) {

            int16_t sample =
                ((i % period) < period / 2) ? 12000 : -12000;

            tx_buffer[i * 2] = sample;
            tx_buffer[i * 2 + 1] = sample;
        }

        ESP_LOGI(TAG, "SPEAKER TEST: %d Hz", high ? 1000 : 500);

        gpio_set_level(LED_GPIO, high);

        for (int sent = 0;
             sent < SAMPLE_RATE;
             sent += PLAYBACK_CHUNK_FRAMES) {

            size_t bytes_written = 0;

            ESP_ERROR_CHECK(i2s_channel_write(
                tx_handle,
                tx_buffer,
                sizeof(tx_buffer),
                &bytes_written,
                1000
            ));
        }

        high = !high;
    }
}

// ==================================================
// OLED SSD1306 128x64 (I2C): song title + waveform
// XiaoZhi OLED pins: SDA = GPIO41, SCL = GPIO42
// ==================================================

#define OLED_SDA      GPIO_NUM_41
#define OLED_SCL      GPIO_NUM_42
#define OLED_WIDTH    128
#define OLED_HEIGHT   64
#define OLED_TITLE    "NOI NAY CO ANH"
#define OLED_ARTIST   "SON TUNG M-TP"

#define WAVE_BARS             128
#define WAVE_SAMPLES_PER_BAR  640    // 40 ms of audio per bar
#define WAVE_CENTER_Y         42
#define WAVE_MAX_HEIGHT       21

static esp_lcd_panel_handle_t oled_panel = NULL;
static uint8_t oled_fb[OLED_WIDTH * OLED_HEIGHT / 8];

// Text on the first two lines (changed by the microphone test)
static const char *oled_title = OLED_TITLE;
static const char *oled_artist = OLED_ARTIST;

// Text mode (speech to text): five lines of 21 characters
#define OLED_TEXT_LINES 5
#define OLED_TEXT_COLS  21
static volatile bool oled_text_mode = false;
static char oled_text_lines[OLED_TEXT_LINES][OLED_TEXT_COLS + 1];

static volatile uint8_t wave_bars[WAVE_BARS];
static volatile int wave_head = 0;
static volatile uint32_t wave_seconds = 0;

static int wave_count = 0;
static int wave_peak = 0;
static uint32_t wave_total = 0;

static void wave_reset(void)
{
    for (int i = 0; i < WAVE_BARS; i++) {
        wave_bars[i] = 0;
    }

    wave_head = 0;
    wave_seconds = 0;
    wave_count = 0;
    wave_peak = 0;
    wave_total = 0;
}

// Called for every sample that is sent to the speaker
static void wave_feed(int16_t sample)
{
    int magnitude = sample < 0 ? -(int)sample : sample;

    if (magnitude > wave_peak) {
        wave_peak = magnitude;
    }

    wave_total++;
    wave_seconds = wave_total / SAMPLE_RATE;

    if (++wave_count >= WAVE_SAMPLES_PER_BAR) {

        float level = sqrtf((float)wave_peak / 32768.0f);

        wave_bars[wave_head] = (uint8_t)(level * WAVE_MAX_HEIGHT + 0.5f);
        wave_head = (wave_head + 1) % WAVE_BARS;

        wave_count = 0;
        wave_peak = 0;
    }
}

// Classic 5x7 font, ASCII 32 (space) to 90 ('Z'); one byte per column
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00},
    {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00},
    {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08},
    {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E},
    {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14},
    {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41},
    {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E},
    {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07},
    {0x61,0x51,0x49,0x45,0x43},
};

static void oled_pixel(int x, int y)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }

    oled_fb[(y >> 3) * OLED_WIDTH + x] |= (uint8_t)(1 << (y & 7));
}

static void oled_text(int x, int y, const char *text)
{
    for (; *text; text++, x += 6) {

        char c = *text;

        if (c < 32 || c > 90) {
            c = ' ';
        }

        for (int col = 0; col < 5; col++) {

            uint8_t bits = font5x7[c - 32][col];

            for (int row = 0; row < 7; row++) {
                if (bits & (1 << row)) {
                    oled_pixel(x + col, y + row);
                }
            }
        }
    }
}

static void oled_draw(void)
{
    memset(oled_fb, 0, sizeof(oled_fb));

    // Title centered on the first line
    int title_width = (int)strlen(oled_title) * 6 - 1;
    oled_text((OLED_WIDTH - title_width) / 2, 0, oled_title);

    // Artist on the left, elapsed time on the right
    oled_text(0, 10, oled_artist);

    char clock[8];
    uint32_t seconds = wave_seconds;
    snprintf(clock, sizeof(clock), "%02u:%02u",
             (unsigned)(seconds / 60 % 100), (unsigned)(seconds % 60));
    oled_text(OLED_WIDTH - 5 * 6, 10, clock);

    // Separator line
    for (int x = 0; x < OLED_WIDTH; x++) {
        oled_pixel(x, 19);
    }

    // Waveform: oldest bar on the left, newest on the right
    int head = wave_head;

    if (oled_text_mode) {
        for (int line = 0; line < OLED_TEXT_LINES; line++) {
            oled_text(0, 21 + line * 8, oled_text_lines[line]);
        }
    }

    for (int col = 0; !oled_text_mode && col < WAVE_BARS; col++) {

        int height = wave_bars[(head + col) % WAVE_BARS];

        for (int dy = -height; dy <= height; dy++) {
            oled_pixel(col, WAVE_CENTER_Y + dy);
        }
    }

    static bool draw_error_logged = false;

    esp_err_t draw_result = esp_lcd_panel_draw_bitmap(
        oled_panel, 0, 0, OLED_WIDTH, OLED_HEIGHT, oled_fb);

    if (draw_result != ESP_OK && !draw_error_logged) {
        ESP_LOGE(TAG, "OLED draw failed: %s",
                 esp_err_to_name(draw_result));
        draw_error_logged = true;
    }
}

static void oled_task(void *arg)
{
    while (1) {
        oled_draw();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static bool oled_start(void)
{
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = OLED_SDA,
        .scl_io_num = OLED_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus = NULL;

    if (i2c_new_master_bus(&bus_config, &bus) != ESP_OK) {
        ESP_LOGE(TAG, "OLED: I2C bus init failed");
        return false;
    }

    uint8_t address = 0x3C;

    if (i2c_master_probe(bus, 0x3C, 100) != ESP_OK) {

        if (i2c_master_probe(bus, 0x3D, 100) != ESP_OK) {
            ESP_LOGE(TAG, "OLED not found on I2C (SDA=41, SCL=42) - "
                          "check wiring");
            return false;
        }

        address = 0x3D;
    }

    ESP_LOGI(TAG, "OLED found at 0x%02X", address);

    esp_lcd_panel_io_handle_t io = NULL;

    esp_lcd_panel_io_i2c_config_t io_config = {
        .dev_addr = address,
        .scl_speed_hz = 400 * 1000,
        .control_phase_bytes = 1,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .dc_bit_offset = 6,
    };

    if (esp_lcd_new_panel_io_i2c(bus, &io_config, &io) != ESP_OK) {
        ESP_LOGE(TAG, "OLED: panel io failed");
        return false;
    }

    esp_lcd_panel_ssd1306_config_t ssd1306_config = {
        .height = OLED_HEIGHT,
    };

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = -1,
        .bits_per_pixel = 1,
        .vendor_config = &ssd1306_config,
    };

    if (esp_lcd_new_panel_ssd1306(io, &panel_config, &oled_panel) != ESP_OK ||
        esp_lcd_panel_reset(oled_panel) != ESP_OK ||
        esp_lcd_panel_init(oled_panel) != ESP_OK ||
        esp_lcd_panel_disp_on_off(oled_panel, true) != ESP_OK) {

        ESP_LOGE(TAG, "OLED: panel init failed");
        return false;
    }

    wave_reset();

    // Hardware test: max contrast and every pixel forced ON for 1.5 s.
    // If the screen stays black here, the panel is not powered or the
    // controller is not an SSD1306.
    uint8_t max_contrast = 0xFF;
    esp_lcd_panel_io_tx_param(io, 0x81, &max_contrast, 1);
    esp_lcd_panel_io_tx_param(io, 0xA5, NULL, 0);
    ESP_LOGI(TAG, "OLED: all pixels ON for 1.5 s");
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_lcd_panel_io_tx_param(io, 0xA4, NULL, 0);

    xTaskCreate(oled_task, "oled_task", 4096, NULL, 3, NULL);

    return true;
}

// ==================================================
// MUSIC PLAYER (melody generated by code)
// ==================================================

// 1 = play a song forever (microphone is not used), 0 = normal
#define MUSIC_MODE   1
#define MUSIC_VOLUME 2500   // max 32767 (smaller = quieter)

#define NOTE_REST 0.0f
#define NOTE_C4   261.63f
#define NOTE_D4   293.66f
#define NOTE_E4   329.63f
#define NOTE_F4   349.23f
#define NOTE_G4   392.00f
#define NOTE_A4   440.00f

#define BEAT_MS   400   // quarter note

typedef struct {
    float freq;
    int ms;
} note_t;

// Song written in solfege: Do Re Mi Fa Sol La Si
//   Capital first letter (Do, Re, Mi...) = octave 4
//   lowercase (la, si, sol...)           = one octave lower
// One note per syllable. The last note of each line is held longer.
#define NOTE_MS        300   // length of one note
#define LINE_END_MS    300   // extra length of the last note of a line
#define LINE_PAUSE_MS  150   // silence after each line

static const char *verse[] = {
    "la sol la Do Re Mi Mi Re Re si si Do Do",
    "la sol la Do Re Mi Mi Re Re si si Do Do",
    "Do si la, Re si si Do Re sol",
    "Do si la Mi Mi, la Re Re Do Do",
};

static const char *chorus[] = {
    "Mi Fa Sol, Mi Fa Sol",
    "Mi Fa Sol Sol Mi La Sol",
    "Sol Mi Re Do Re",
    "la Mi Re Do Re Do Re Sol Mi",
    "Mi Fa Sol, Mi Fa Sol",
    "Mi Fa Sol Sol Mi La Sol",
    "Sol Mi Re Do Re",
    "la Mi Re Do Re",
    "Re Re Mi Re Do Do",
};

static const char *verse3[] = {
    "Do Re Mi la Re, Re Re Mi Sol Mi",
    "Do Re Mi la Re, si si Do Do",
    "Do Re Mi la Re, Re Re Mi Sol Mi",
    "Do Re Mi la Re, si si Do Do",
};

static const char *rap[] = {
    "mi Do, Do Do Do si si Do si si la si",
    "Do Do Do Do Do si si la si",
    "Do Do Do Do sol, Do Do Do Do Do Do sol",
    "sol Do sol sol Do sol",
    "sol Do Do sol sol Do sol",
    "Mi Do Do Do Do Re",
    "Mi Do Do Do Do Re",
    "la Mi Do Do Do Do Re",
    "la la Mi Do Do Do Do Re",
    "la Do Do Do Do",
    "Do mi mi Do Do Do Do",
    "Do mi mi Do, Do Do Do Do Re Do",
};

static size_t music_fill = 0;

static void music_flush(void)
{
    if (music_fill == 0) {
        return;
    }

    size_t bytes_written = 0;

    ESP_ERROR_CHECK(i2s_channel_write(
        tx_handle,
        tx_buffer,
        music_fill * 2 * sizeof(int16_t),
        &bytes_written,
        1000
    ));

    music_fill = 0;
}

static void music_push(int16_t sample)
{
    tx_buffer[music_fill * 2] = sample;
    tx_buffer[music_fill * 2 + 1] = sample;
    music_fill++;

    if (music_fill == PLAYBACK_CHUNK_FRAMES) {
        music_flush();
    }
}

static void play_note(float freq, int ms)
{
    int total = SAMPLE_RATE * ms / 1000;
    int gap = SAMPLE_RATE * 40 / 1000;       // short silence between notes
    int attack = SAMPLE_RATE * 10 / 1000;    // fade in, avoids clicks
    int release = SAMPLE_RATE * 30 / 1000;   // fade out
    int sounding = total - gap;

    float phase = 0;
    float step = 2.0f * (float)M_PI * freq / SAMPLE_RATE;

    for (int i = 0; i < total; i++) {

        float value = 0;

        if (freq > 0 && i < sounding) {

            float envelope = 1.0f;

            if (i < attack) {
                envelope = (float)i / attack;
            } else if (i > sounding - release) {
                envelope = (float)(sounding - i) / release;
            }

            value = sinf(phase) * envelope * MUSIC_VOLUME;

            phase += step;

            if (phase > 2.0f * (float)M_PI) {
                phase -= 2.0f * (float)M_PI;
            }
        }

        music_push((int16_t)value);
    }
}

// Convert a solfege name (Do, Re, Mi, Fa, Sol, La, Si) to a frequency
static float solfege_freq(const char *token, int len)
{
    char name[4] = {0};

    for (int i = 0; i < len && i < 3; i++) {
        name[i] = (char)tolower((unsigned char)token[i]);
    }

    float freq;

    if (strcmp(name, "do") == 0)       freq = 261.63f;
    else if (strcmp(name, "re") == 0)  freq = 293.66f;
    else if (strcmp(name, "mi") == 0)  freq = 329.63f;
    else if (strcmp(name, "fa") == 0)  freq = 349.23f;
    else if (strcmp(name, "sol") == 0) freq = 392.00f;
    else if (strcmp(name, "la") == 0)  freq = 440.00f;
    else if (strcmp(name, "si") == 0)  freq = 493.88f;
    else return 0;

    // lowercase first letter = one octave lower
    if (islower((unsigned char)token[0])) {
        freq /= 2.0f;
    }

    return freq;
}

static void play_line(const char *line)
{
    float freqs[32];
    int count = 0;

    const char *p = line;

    while (*p && count < 32) {

        while (*p == ' ' || *p == ',') {
            p++;
        }

        const char *start = p;

        while (*p && *p != ' ' && *p != ',') {
            p++;
        }

        int len = (int)(p - start);

        if (len == 0) {
            continue;
        }

        float freq = solfege_freq(start, len);

        if (freq > 0) {
            freqs[count++] = freq;
        } else {
            ESP_LOGW(TAG, "Unknown note: %.*s", len, start);
        }
    }

    for (int i = 0; i < count; i++) {

        int ms = NOTE_MS;

        if (i == count - 1) {
            ms += LINE_END_MS;
        }

        gpio_set_level(LED_GPIO, i & 1);

        play_note(freqs[i], ms);
    }

    play_note(NOTE_REST, LINE_PAUSE_MS);
}

static void play_section(const char *name,
                         const char **lines,
                         int count)
{
    ESP_LOGI(TAG, "Playing: %s", name);

    for (int i = 0; i < count; i++) {
        play_line(lines[i]);
    }
}

#define LINES(array) (int)(sizeof(array) / sizeof(array[0]))

// 1 = play the song stored in the "music" flash partition (music.bin),
// 0 = play the solfege melody above
#define MUSIC_FROM_FILE   1
#define FILE_VOLUME_PERCENT 12   // 100 = original loudness

// music.bin layout: 4 bytes (little-endian) = size of audio in bytes,
// followed by 16 kHz mono signed 16-bit PCM
static bool play_music_file(void)
{
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA,
        (esp_partition_subtype_t)0x40,
        "music"
    );

    if (part == NULL) {
        ESP_LOGE(TAG, "Partition 'music' not found");
        return false;
    }

    uint32_t audio_bytes = 0;

    ESP_ERROR_CHECK(esp_partition_read(part, 0, &audio_bytes, 4));

    if (audio_bytes == 0 || audio_bytes > part->size - 4) {
        ESP_LOGE(TAG, "No valid audio in 'music' partition (%u bytes)",
                 (unsigned)audio_bytes);
        return false;
    }

    ESP_LOGI(TAG, "Playing file: %.1f seconds",
             (float)audio_bytes / 2 / SAMPLE_RATE);

    static int16_t chunk[512];

    uint32_t offset = 0;
    uint32_t played = 0;

    wave_reset();

    while (offset < audio_bytes) {

        uint32_t size = audio_bytes - offset;

        if (size > sizeof(chunk)) {
            size = sizeof(chunk);
        }

        ESP_ERROR_CHECK(esp_partition_read(
            part, 4 + offset, chunk, size));

        for (uint32_t i = 0; i < size / 2; i++) {

            music_push((int16_t)((int32_t)chunk[i] *
                                 FILE_VOLUME_PERCENT / 100));

            wave_feed(chunk[i]);

            // Blink the LED about twice per second
            if ((++played % (SAMPLE_RATE / 4)) == 0) {
                gpio_set_level(LED_GPIO, (played / (SAMPLE_RATE / 4)) & 1);
            }
        }

        offset += size;
    }

    music_flush();

    gpio_set_level(LED_GPIO, 0);

    return true;
}

static void play_music_loop(void)
{
    while (1) {

        if (MUSIC_FROM_FILE) {

            if (play_music_file()) {

                ESP_LOGI(TAG, "Song finished, repeating in 3 seconds");

                vTaskDelay(pdMS_TO_TICKS(3000));

                continue;
            }

            ESP_LOGW(TAG, "Using the built-in melody instead");
        }

        play_section("verse 1", verse, LINES(verse));
        play_section("verse 2", verse, LINES(verse));
        play_section("chorus", chorus, LINES(chorus));
        play_section("verse 3", verse3, LINES(verse3));
        play_section("rap", rap, LINES(rap));

        music_flush();

        gpio_set_level(LED_GPIO, 0);

        ESP_LOGI(TAG, "Song finished, repeating in 3 seconds");

        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

// ==================================================
// TFT ST7789 240x240 (XiaoZhi pin layout)
// ==================================================

#define LCD_HOST      SPI2_HOST
#define LCD_SCLK      GPIO_NUM_21   // module label: SCL
#define LCD_MOSI      GPIO_NUM_47   // module label: SDA
#define LCD_DC        GPIO_NUM_40
#define LCD_RST       GPIO_NUM_45   // module label: RST / RES
#define LCD_CS        GPIO_NUM_41   // 8-pin modules only
#define LCD_BL        GPIO_NUM_42   // backlight
#define LCD_WIDTH     240
#define LCD_HEIGHT    240
#define LCD_STRIP     20            // rows sent per transfer
#define LCD_SPI_MODE  0             // 8-pin modules: 0, 7-pin (no CS): 3

#define TFT_TEST 0   // 1 = test the ST7789 TFT (conflicts with the OLED)

static esp_lcd_panel_handle_t lcd_panel = NULL;
static esp_lcd_panel_io_handle_t lcd_io = NULL;
static uint16_t *lcd_buffer = NULL;

// RGB565, byte-swapped because the panel wants the high byte first
static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    uint16_t color = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);

    return __builtin_bswap16(color);
}

#define LCD_CHECK(call)                                              \
    do {                                                             \
        esp_err_t err_ = (call);                                     \
        if (err_ != ESP_OK) {                                        \
            ESP_LOGE(TAG, "LCD: %s failed: %s", #call,               \
                     esp_err_to_name(err_));                         \
            return false;                                            \
        }                                                            \
    } while (0)

static bool lcd_init(int spi_mode, int cs_pin)
{
    // Backlight on
    gpio_config_t backlight = {
        .pin_bit_mask = 1ULL << LCD_BL,
        .mode = GPIO_MODE_OUTPUT,
    };

    LCD_CHECK(gpio_config(&backlight));
    gpio_set_level(LCD_BL, 1);

    if (lcd_buffer == NULL)
    lcd_buffer = heap_caps_malloc(
        LCD_WIDTH * LCD_STRIP * sizeof(uint16_t), MALLOC_CAP_DMA);

    if (lcd_buffer == NULL) {
        ESP_LOGE(TAG, "LCD: no memory for the line buffer");
        return false;
    }

    spi_bus_config_t bus = {
        .mosi_io_num = LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_WIDTH * LCD_STRIP * sizeof(uint16_t),
    };

    LCD_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;

    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num = LCD_DC,
        .cs_gpio_num = cs_pin,
        .pclk_hz = 4 * 1000 * 1000,   // slow: long breadboard wires
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = spi_mode,
        .trans_queue_depth = 10,
    };

    LCD_CHECK(esp_lcd_new_panel_io_spi(
        (esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io));

    lcd_io = io;

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };

    LCD_CHECK(esp_lcd_new_panel_st7789(io, &panel_config, &lcd_panel));
    LCD_CHECK(esp_lcd_panel_reset(lcd_panel));
    LCD_CHECK(esp_lcd_panel_init(lcd_panel));
    LCD_CHECK(esp_lcd_panel_invert_color(lcd_panel, true));
    LCD_CHECK(esp_lcd_panel_disp_on_off(lcd_panel, true));

    return true;
}

// Fill the whole screen with one color
static void lcd_fill(uint16_t color)
{
    for (int i = 0; i < LCD_WIDTH * LCD_STRIP; i++) {
        lcd_buffer[i] = color;
    }

    for (int y = 0; y < LCD_HEIGHT; y += LCD_STRIP) {
        esp_lcd_panel_draw_bitmap(
            lcd_panel, 0, y, LCD_WIDTH, y + LCD_STRIP, lcd_buffer);
    }

    // Let the queued transfers finish before the buffer is reused
    vTaskDelay(pdMS_TO_TICKS(150));
}

// Eight vertical color bars
static void lcd_color_bars(void)
{
    const uint16_t bars[8] = {
        rgb565(255, 255, 255), rgb565(255, 255, 0),
        rgb565(0, 255, 255),   rgb565(0, 255, 0),
        rgb565(255, 0, 255),   rgb565(255, 0, 0),
        rgb565(0, 0, 255),     rgb565(0, 0, 0),
    };

    for (int row = 0; row < LCD_STRIP; row++) {
        for (int x = 0; x < LCD_WIDTH; x++) {
            lcd_buffer[row * LCD_WIDTH + x] = bars[x * 8 / LCD_WIDTH];
        }
    }

    for (int y = 0; y < LCD_HEIGHT; y += LCD_STRIP) {
        esp_lcd_panel_draw_bitmap(
            lcd_panel, 0, y, LCD_WIDTH, y + LCD_STRIP, lcd_buffer);
    }

    vTaskDelay(pdMS_TO_TICKS(150));
}

static void lcd_deinit(void)
{
    if (lcd_panel) {
        esp_lcd_panel_del(lcd_panel);
        lcd_panel = NULL;
    }

    if (lcd_io) {
        esp_lcd_panel_io_del(lcd_io);
        lcd_io = NULL;
    }

    spi_bus_free(LCD_HOST);
}

// Tries several SPI settings, because 7-pin and 8-pin modules differ.
// Watch which "LCD try" line is printed while colors appear.
static void lcd_test(void)
{
    const struct {
        int mode;
        int cs;
    } tries[] = {
        {0, LCD_CS},
        {3, -1},
        {0, -1},
        {3, LCD_CS},
    };

    const int count = sizeof(tries) / sizeof(tries[0]);

    for (int t = 0; t < count; t++) {

        ESP_LOGI(TAG, "LCD try %d/%d: SPI mode %d, CS %s",
                 t + 1, count, tries[t].mode,
                 tries[t].cs < 0 ? "none" : "GPIO41");

        if (!lcd_init(tries[t].mode, tries[t].cs)) {
            lcd_deinit();
            continue;
        }

        lcd_fill(rgb565(255, 0, 0));
        vTaskDelay(pdMS_TO_TICKS(700));

        lcd_fill(rgb565(0, 255, 0));
        vTaskDelay(pdMS_TO_TICKS(700));

        lcd_fill(rgb565(0, 0, 255));
        vTaskDelay(pdMS_TO_TICKS(700));

        lcd_fill(rgb565(255, 255, 255));
        vTaskDelay(pdMS_TO_TICKS(700));

        if (t < count - 1) {
            lcd_deinit();
        }
    }

    if (lcd_panel) {
        lcd_color_bars();
    }
}

// ==================================================
// APP MAIN
// ==================================================

// ==================================================
// MICROPHONE TEST: level shown on the OLED and in the log
// ==================================================

// 1 = only test the microphone (no music), 0 = normal
#define MIC_TEST_MODE 1

static char mic_line[16];

static void mic_test_loop(void)
{
    oled_title = "MIC TEST";
    oled_artist = mic_line;
    snprintf(mic_line, sizeof(mic_line), "WAIT...");

    settle_microphone();
    wave_reset();

    TickType_t start = xTaskGetTickCount();
    TickType_t last_log = start;
    int blocks = 0;
    int64_t window_avg = 0;
    int64_t window_peak = 0;
    int32_t raw_min = INT32_MAX;
    int32_t raw_max = INT32_MIN;

    while (1) {

        size_t bytes_read = 0;

        if (i2s_channel_read(rx_handle, mic_samples,
                             sizeof(mic_samples),
                             &bytes_read, 100) != ESP_OK) {
            continue;
        }

        int count = bytes_read / sizeof(int32_t);

        for (int i = 0; i < count; i++) {

            int32_t value = mic_samples[i] >> 8;

            if (value < raw_min) {
                raw_min = value;
            }

            if (value > raw_max) {
                raw_max = value;
            }
        }

        int64_t avg = 0;
        int64_t peak = 0;

        remove_dc_offset(mic_samples, count);
        analyze_audio(mic_samples, count, &avg, &peak);

        if (avg > window_avg) {
            window_avg = avg;
        }

        if (peak > window_peak) {
            window_peak = peak;
        }

        // One waveform bar every 5 blocks (about 40 ms)
        if (++blocks >= 5) {

            // Log scale: AVG 10 -> ~15%, 1000 -> ~43%, 100000 -> ~72%
            float level = log10f((float)window_avg + 1.0f) / 6.9f;

            if (level > 1.0f) {
                level = 1.0f;
            }

            wave_bars[wave_head] = (uint8_t)(level * WAVE_MAX_HEIGHT + 0.5f);
            wave_head = (wave_head + 1) % WAVE_BARS;

            snprintf(mic_line, sizeof(mic_line), "AVG %lld",
                     (long long)window_avg);

            wave_seconds = (xTaskGetTickCount() - start) / configTICK_RATE_HZ;

            blocks = 0;
            window_avg = 0;
        }

        TickType_t now = xTaskGetTickCount();

        if ((now - last_log) >= pdMS_TO_TICKS(500)) {

            ESP_LOGI(TAG, "MIC peak=%lld raw=[%d..%d]",
                     (long long)window_peak, (int)raw_min, (int)raw_max);

            last_log = now;
            window_peak = 0;
            raw_min = INT32_MAX;
            raw_max = INT32_MIN;
        }
    }
}

// ==================================================
// SPEECH TO TEXT BRIDGE over the USB serial port
// ==================================================
// ESP32 -> PC : microphone audio, 16 kHz mono 16-bit
//     frame = A5 5A 'A' len_lo len_hi + PCM bytes
// PC -> ESP32 : text for the OLED (ASCII, upper case)
//     frame = A5 5A 'T' len_lo len_hi + text   (shown as 5 lines)
//     frame = A5 5A 'S' len_lo len_hi + text   (status, line 2)
//
// Logs are switched off in this mode, because the serial port carries
// binary data (baud rate 921600).

#define STT_MODE            1
#define STT_BAUD            2000000
#define STT_UART            UART_NUM_0
#define STT_FRAME_SAMPLES   512
#define STT_SHIFT           11     // 24-bit mic sample -> 16-bit with x32 gain

static char stt_status[16] = "CHO MAY TINH";

// Wrap text into the 5 OLED lines, keeping the last lines if too long
static void stt_show_text(const char *text)
{
    static char wrapped[32][OLED_TEXT_COLS + 1];

    memset(wrapped, 0, sizeof(wrapped));

    int lines = 0;
    int col = 0;
    const char *p = text;

    while (*p && lines < 32) {

        while (*p == ' ') {
            p++;
        }

        const char *word = p;

        while (*p && *p != ' ') {
            p++;
        }

        int len = (int)(p - word);

        if (len == 0) {
            break;
        }

        if (len > OLED_TEXT_COLS) {
            len = OLED_TEXT_COLS;
        }

        if (col > 0 && col + 1 + len > OLED_TEXT_COLS) {
            lines++;
            col = 0;

            if (lines >= 32) {
                break;
            }
        }

        if (col > 0) {
            wrapped[lines][col++] = ' ';
        }

        memcpy(&wrapped[lines][col], word, len);
        col += len;
    }

    int total = (col > 0 && lines < 32) ? lines + 1 : lines;
    int first = total > OLED_TEXT_LINES ? total - OLED_TEXT_LINES : 0;

    for (int i = 0; i < OLED_TEXT_LINES; i++) {

        if (first + i < total) {
            strcpy(oled_text_lines[i], wrapped[first + i]);
        } else {
            oled_text_lines[i][0] = '\0';
        }
    }

    oled_text_mode = true;
}

// Music streamed from the PC is stored here and played by stt_play_task
#define STT_STREAM_BYTES        24576   // 0.75 s of 16 kHz mono 16-bit
#define STT_PREBUFFER_BYTES     8192    // start playing after 0.25 s
#define STT_PLAY_VOLUME_PERCENT 80      // 100 = original loudness

static StreamBufferHandle_t stt_stream = NULL;
static volatile bool stt_flush = false;
static volatile uint32_t stt_rx_audio_bytes = 0;   // received from PC
static volatile uint32_t stt_dropped_bytes = 0;    // buffer was full
static volatile uint32_t stt_played_bytes = 0;     // sent to the speaker
static char stt_title[24] = "";
static char stt_artist[17] = "";

// Plays the audio frames that arrived from the PC and feeds the waveform
static void stt_play_task(void *arg)
{
    static int16_t mono[512];
    static int16_t stereo[512 * 2];

    bool started = false;

    while (1) {

        if (stt_flush) {

            while (xStreamBufferReceive(stt_stream, mono,
                                        sizeof(mono), 0) > 0) {
            }

            stt_flush = false;
            started = false;
        }

        if (!started) {

            if (xStreamBufferBytesAvailable(stt_stream) >= STT_PREBUFFER_BYTES) {
                started = true;
            } else {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
        }

        size_t got = xStreamBufferReceive(stt_stream, mono, sizeof(mono),
                                          pdMS_TO_TICKS(100));

        if (got == 0) {
            started = false;
            continue;
        }

        stt_played_bytes += (uint32_t)got;

        int samples = (int)(got / sizeof(int16_t));

        for (int i = 0; i < samples; i++) {

            int16_t value = (int16_t)((int32_t)mono[i] *
                                      STT_PLAY_VOLUME_PERCENT / 100);

            stereo[i * 2] = value;
            stereo[i * 2 + 1] = value;

            wave_feed(mono[i]);
        }

        size_t written = 0;

        i2s_channel_write(tx_handle, stereo,
                          samples * 2 * sizeof(int16_t), &written, 1000);
    }
}

// Receives frames from the PC
//   'T' text for the screen, 'S' status, 'M' song info "TITLE\nARTIST",
//   'P' music audio (16 kHz mono 16-bit), 'X' stop the music
static void stt_rx_task(void *arg)
{
    static char payload[2048];
    static uint8_t chunk[1024];

    int state = 0;
    uint8_t type = 0;
    uint16_t length = 0;
    uint16_t got = 0;

    while (1) {

        int n = uart_read_bytes(STT_UART, chunk, sizeof(chunk),
                                pdMS_TO_TICKS(20));

        if (n <= 0) {
            continue;
        }

        for (int k = 0; k < n; k++) {

        uint8_t byte = chunk[k];

        switch (state) {

        case 0:
            state = (byte == 0xA5) ? 1 : 0;
            break;

        case 1:
            state = (byte == 0x5A) ? 2 : (byte == 0xA5 ? 1 : 0);
            break;

        case 2:
            type = byte;
            state = 3;
            break;

        case 3:
            length = byte;
            state = 4;
            break;

        case 4:
            length |= (uint16_t)byte << 8;
            got = 0;

            if (length == 0 || length >= sizeof(payload)) {
                state = 0;
            } else {
                state = 5;
            }
            break;

        default:
            payload[got++] = (char)byte;

            if (got >= length) {

                payload[got] = '\0';

                if (type == 'T') {

                    stt_show_text(payload);

                } else if (type == 'S') {

                    snprintf(stt_status, sizeof(stt_status), "%.15s", payload);

                } else if (type == 'M') {

                    char *newline = strchr(payload, '\n');

                    if (newline) {
                        *newline = '\0';
                    }

                    snprintf(stt_title, sizeof(stt_title), "%.21s", payload);
                    snprintf(stt_artist, sizeof(stt_artist), "%.15s",
                             newline ? newline + 1 : "");

                    oled_title = stt_title;
                    oled_artist = stt_artist;
                    oled_text_mode = false;
                    wave_reset();

                } else if (type == 'P') {

                    size_t sent = xStreamBufferSend(stt_stream, payload,
                                                    length, 0);

                    stt_rx_audio_bytes += length;

                    if (sent < length) {
                        stt_dropped_bytes += (uint32_t)(length - sent);
                    }

                } else if (type == 'X') {

                    stt_flush = true;
                }

                state = 0;
            }
            break;
        }
        }
    }
}

static void stt_send_audio(const int16_t *samples, int count)
{
    uint16_t bytes = (uint16_t)(count * sizeof(int16_t));

    uint8_t header[5] = {0xA5, 0x5A, 'A',
                         (uint8_t)(bytes & 0xFF), (uint8_t)(bytes >> 8)};

    uart_write_bytes(STT_UART, header, sizeof(header));
    uart_write_bytes(STT_UART, samples, bytes);
}

static void stt_mode(void)
{
    oled_title = "NOI VAO MIC";
    oled_artist = stt_status;
    stt_show_text("CHAY STT BRIDGE TREN MAY TINH");

    // The serial port now carries binary data: no text logs
    esp_log_level_set("*", ESP_LOG_NONE);

    uart_config_t uart_config = {
        .baud_rate = STT_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(STT_UART, 4096, 8192, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(STT_UART, &uart_config));

    stt_stream = xStreamBufferCreate(STT_STREAM_BYTES, 1);

    xTaskCreate(stt_rx_task, "stt_rx", 4096, NULL, 4, NULL);
    xTaskCreate(stt_play_task, "stt_play", 4096, NULL, 5, NULL);

    settle_microphone();

    TickType_t start = xTaskGetTickCount();

    static int16_t frame[STT_FRAME_SAMPLES];
    int filled = 0;

    gpio_config_t button_config = {
        .pin_bit_mask = 1ULL << GPIO_NUM_0,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };

    gpio_config(&button_config);

    bool button_was_down = false;

    while (1) {

        size_t bytes_read = 0;

        if (i2s_channel_read(rx_handle, mic_samples, sizeof(mic_samples),
                             &bytes_read, 100) != ESP_OK) {
            continue;
        }

        int count = bytes_read / sizeof(int32_t);

        // Once per second: report what the board received and played
        static TickType_t last_report = 0;
        TickType_t tick_now = xTaskGetTickCount();

        if (tick_now - last_report >= pdMS_TO_TICKS(1000)) {

            last_report = tick_now;

            uint32_t info[3] = {stt_rx_audio_bytes, stt_dropped_bytes,
                                stt_played_bytes};
            const uint8_t report_header[5] = {0xA5, 0x5A, 'D',
                                              sizeof(info), 0};

            uart_write_bytes(STT_UART, report_header, sizeof(report_header));
            uart_write_bytes(STT_UART, info, sizeof(info));
        }

        // BOOT button: ask the PC to stop the music
        bool button_down = gpio_get_level(GPIO_NUM_0) == 0;

        if (button_down && !button_was_down) {

            const uint8_t stop_frame[5] = {0xA5, 0x5A, 'B', 0, 0};

            uart_write_bytes(STT_UART, stop_frame, sizeof(stop_frame));
        }

        button_was_down = button_down;

        remove_dc_offset(mic_samples, count);

        for (int i = 0; i < count; i++) {

            int32_t value = mic_samples[i] >> STT_SHIFT;

            if (value > 32767) {
                value = 32767;
            }

            if (value < -32768) {
                value = -32768;
            }

            frame[filled++] = (int16_t)value;

            if (filled == STT_FRAME_SAMPLES) {

                stt_send_audio(frame, STT_FRAME_SAMPLES);
                filled = 0;
            }
        }

        wave_seconds = (xTaskGetTickCount() - start) / configTICK_RATE_HZ;
    }
}

void app_main(void)
{
    led_init();

    onboard_rgb_off();

    i2s_mic_init();

    i2s_amp_init();

    // TFT test uses GPIO41/42, same as the OLED - keep it off
    if (TFT_TEST) {
        lcd_test();
    }

    oled_start();

    if (STT_MODE) {
        stt_mode();
    }

    if (MIC_TEST_MODE) {
        mic_test_loop();
    }

    if (MUSIC_MODE) {
        play_music_loop();
    }

    hardware_self_test();

    if (SPEAKER_TEST_MODE) {
        speaker_test_loop();
    }

    ESP_LOGI(TAG, "ESP32-S3 Audio Record & Playback");

    xTaskCreate(
        audio_task,
        "audio_task",
        6144,
        NULL,
        5,
        NULL
    );
}
