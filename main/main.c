/*
 * USB Audio Speaker на ESP32-S3 + PCM5102A
 * Использует компонент espressif/usb_device_uac
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "esp_err.h"
#include "usb_device_uac.h"

static const char *TAG = "USB_SPK";

// ============================================================
// Конфигурация I2S
// ============================================================
#define I2S_BCK_PIN     GPIO_NUM_4
#define I2S_WS_PIN      GPIO_NUM_5
#define I2S_DOUT_PIN    GPIO_NUM_6

// ============================================================
// Аудио параметры
// ============================================================
#define SAMPLE_RATE     48000
#define BITS_PER_SAMPLE 16
#define NUM_CHANNELS    2
#define FRAME_SIZE      ((BITS_PER_SAMPLE / 8) * NUM_CHANNELS) // 4 байта (16-bit stereo)

// ============================================================
// Кольцевой буфер (100 мс буферизации)
// В I2S мы шлём 32-битные слоты, поэтому 8 байт на фрейм
// ============================================================
#define RINGBUF_SIZE    (SAMPLE_RATE * 8 * NUM_CHANNELS / 10) // ~76 KB
static RingbufHandle_t audio_ringbuf = NULL;
static i2s_chan_handle_t tx_chan = NULL;

// ============================================================
// Статический буфер для конвертации 16→32 бит
// Максимальный размер USB пакета при 48kHz = 192 байта (48 фреймов)
// ============================================================
#define MAX_USB_PACKET_FRAMES  100
static int32_t convert_buf[MAX_USB_PACKET_FRAMES * 2]; // 200 элементов int32_t

// ============================================================
// Задача вывода аудио на I2S
// ============================================================
static void i2s_output_task(void *arg) {
    uint8_t silence[512] = {0};
    size_t bytes_written = 0;
    
    ESP_LOGI(TAG, "I2S output task started");
    
    while (1) {
        size_t item_size = 0;
        uint8_t *item = (uint8_t *)xRingbufferReceive(
            audio_ringbuf, 
            &item_size, 
            pdMS_TO_TICKS(10)
        );
        
        if (item != NULL) {
            // Есть данные от USB - отправляем в I2S
            i2s_channel_write(tx_chan, item, item_size, &bytes_written, pdMS_TO_TICKS(100));
            vRingbufferReturnItem(audio_ringbuf, item);
        } else {
            // Нет данных - отправляем тишину, чтобы I2S не глох
            i2s_channel_write(tx_chan, silence, sizeof(silence), &bytes_written, pdMS_TO_TICKS(10));
        }
        
        // Сброс watchdog
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ============================================================
// Инициализация I2S (32-битные слоты для PCM5102A!)
// ============================================================
static void i2s_init(void) {
    ESP_LOGI(TAG, "Initializing I2S...");
    ESP_LOGI(TAG, "Pins: BCK=GPIO%d, WS=GPIO%d, DOUT=GPIO%d", 
             I2S_BCK_PIN, I2S_WS_PIN, I2S_DOUT_PIN);
    
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = 240;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_chan, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT,  // ⭐ 32-битные слоты для PCM5102A
            I2S_SLOT_MODE_STEREO
        ),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,  // PCM5102A использует PLL от BCK
            .bclk = I2S_BCK_PIN,
            .ws = I2S_WS_PIN,
            .dout = I2S_DOUT_PIN,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));
    
    ESP_LOGI(TAG, "I2S initialized: %d Hz, 32-bit slots, Stereo", SAMPLE_RATE);
}

// ============================================================
// USB UAC Callbacks (сигнатуры из компонента usb_device_uac)
// ============================================================

// 1. Хост отправил аудио-данные (Speaker / Выход)
// Сигнатура: esp_err_t (*)(uint8_t *buf, size_t len, void *cb_ctx)
static esp_err_t uac_output_cb(uint8_t *buf, size_t len, void *cb_ctx) {
    if (audio_ringbuf == NULL || len == 0) {
        return ESP_FAIL;
    }
    
    // Количество стерео-фреймов в пакете (4 байта на фрейм: 16-bit L + 16-bit R)
    size_t num_frames = len / FRAME_SIZE;
    if (num_frames > MAX_USB_PACKET_FRAMES) {
        ESP_LOGW(TAG, "USB packet too large: %u frames", (unsigned)num_frames);
        num_frames = MAX_USB_PACKET_FRAMES;
    }
    
    // Конвертируем 16-битные данные в 32-битные слоты для PCM5102A
    int16_t *in = (int16_t *)buf;
    for (size_t i = 0; i < num_frames; i++) {
        // Левый канал: 16-bit → 32-bit (сдвиг в старшие биты)
        convert_buf[i * 2] = ((int32_t)in[i * 2]) << 16;
        // Правый канал: 16-bit → 32-bit (сдвиг в старшие биты)
        convert_buf[i * 2 + 1] = ((int32_t)in[i * 2 + 1]) << 16;
    }
    
    size_t out_bytes = num_frames * 2 * sizeof(int32_t);
    
    // Отправляем в ring buffer без блокировки
    if (xRingbufferSend(audio_ringbuf, convert_buf, out_bytes, 0) != pdTRUE) {
        // Буфер переполнен - пропускаем пакет (лучше, чем блокировать USB)
        ESP_LOGW(TAG, "Ring buffer overflow, dropped %u bytes", (unsigned)out_bytes);
    }
    
    return ESP_OK;
}

// 2. Хост запросил аудио-данные (Microphone / Вход)
// Сигнатура: esp_err_t (*)(uint8_t *buf, size_t len, size_t *bytes_read, void *cb_ctx)
static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *cb_ctx) {
    // У нас нет микрофона - отправляем тишину
    memset(buf, 0, len);
    *bytes_read = len;
    return ESP_OK;
}

// 3. Коллбэк изменения Mute
// Сигнатура: void (*)(uint32_t mute, void *cb_ctx)
static void uac_set_mute_cb(uint32_t mute, void *cb_ctx) {
    ESP_LOGI(TAG, "Mute %s", mute ? "ON" : "OFF");
}

// 4. Коллбэк изменения Volume
// Сигнатура: void (*)(uint32_t volume, void *cb_ctx)
static void uac_set_volume_cb(uint32_t volume, void *cb_ctx) {
    ESP_LOGI(TAG, "Volume changed to %lu", (unsigned long)volume);
}

// ============================================================
// Главный вход
// ============================================================
void app_main(void) {
    ESP_LOGI(TAG, "=== USB Audio Speaker starting ===");
    ESP_LOGI(TAG, "Target: ESP32-S3 + PCM5102A");
    ESP_LOGI(TAG, "Using component: espressif/usb_device_uac");
    
    // 1. Создаём кольцевой буфер
    audio_ringbuf = xRingbufferCreate(RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    if (audio_ringbuf == NULL) {
        ESP_LOGE(TAG, "Failed to create ring buffer");
        return;
    }
    ESP_LOGI(TAG, "Ring buffer created: %d bytes", RINGBUF_SIZE);
    
    // 2. Инициализируем I2S
    i2s_init();
    
    // 3. Конфигурация USB UAC
    uac_device_config_t uac_config = {
        .skip_tinyusb_init = false,      // Компонент сам инициализирует TinyUSB
        .output_cb = uac_output_cb,      // Коллбэк для динамиков
        .input_cb = uac_input_cb,        // Коллбэк для микрофона (заглушка)
        .set_mute_cb = uac_set_mute_cb,  // Коллбэк mute
        .set_volume_cb = uac_set_volume_cb, // Коллбэк громкости
        .cb_ctx = NULL,                  // Контекст для коллбэков
    };
    
    // 4. Инициализируем USB UAC
    esp_err_t ret = uac_device_init(&uac_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize USB UAC: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "USB UAC device initialized");
    
    // 5. Запускаем задачу вывода на I2S
    xTaskCreatePinnedToCore(
        i2s_output_task,
        "i2s_out",
        4096,
        NULL,
        5,   // Приоритет
        NULL,
        1    // Ядро 1 (USB работает на ядре 0)
    );
    
    ESP_LOGI(TAG, "=== System ready ===");
    ESP_LOGI(TAG, "Connect USB cable to USB port (NOT COM)");
    ESP_LOGI(TAG, "Select 'ESP UAC Device' in OS sound settings");
}
