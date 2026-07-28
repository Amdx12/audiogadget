/*
 * USB Audio Speaker на ESP32-S3 + PCM5102A + VHM-314
 * - USB Audio через TinyUSB (компонент usb_device_uac)
 * - USB MUTE управляет GPIO9 (XMT на PCM5102A)
 * - Отслеживание светодиода VHM-314 через GPIO10 (с фильтром от мигания)
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "usb_device_uac.h"

static const char *TAG = "USB_SPK";

// ============================================================
// Конфигурация пинов
// ============================================================
#define I2S_BCK_PIN         GPIO_NUM_4
#define I2S_WS_PIN          GPIO_NUM_5
#define I2S_DOUT_PIN        GPIO_NUM_6
#define PCM_MUTE_PIN        GPIO_NUM_9   // XMT на PCM5102A
#define BT_LED_PIN          GPIO_NUM_10  // LED на VHM-314

#define SAMPLE_RATE         48000
#define BITS_PER_SAMPLE     16
#define NUM_CHANNELS        2
#define FRAME_SIZE          ((BITS_PER_SAMPLE / 8) * NUM_CHANNELS)

#define RINGBUF_SIZE        (SAMPLE_RATE * 8 * NUM_CHANNELS / 10)
static RingbufHandle_t audio_ringbuf = NULL;
static i2s_chan_handle_t tx_chan = NULL;

#define MAX_USB_PACKET_FRAMES  100
static int32_t convert_buf[MAX_USB_PACKET_FRAMES * 2];

// ============================================================
// Состояния системы
// ============================================================
static bool usb_muted = false;
static bool bt_connected = false;

// ============================================================
// Обновление состояния пина XMT
// ============================================================
static void update_pcm_mute_pin(void) {
    bool should_mute = usb_muted || bt_connected;
    
    if (should_mute) {
        gpio_set_level(PCM_MUTE_PIN, 0);  // LOW = Mute
        ESP_LOGI(TAG, "GPIO9 → LOW (mute: usb=%d, bt=%d)", usb_muted, bt_connected);
    } else {
        gpio_set_level(PCM_MUTE_PIN, 1);  // HIGH = Unmute
        ESP_LOGI(TAG, "GPIO9 → HIGH (unmute: usb=%d, bt=%d)", usb_muted, bt_connected);
    }
}

// ============================================================
// Задача вывода аудио на I2S
// ============================================================
static void i2s_output_task(void *arg) {
    uint8_t silence[512] = {0};
    size_t bytes_written = 0;
    
    while (1) {
        size_t item_size = 0;
        uint8_t *item = (uint8_t *)xRingbufferReceive(
            audio_ringbuf, &item_size, pdMS_TO_TICKS(10)
        );
        
        if (item != NULL) {
            i2s_channel_write(tx_chan, item, item_size, &bytes_written, pdMS_TO_TICKS(100));
            vRingbufferReturnItem(audio_ringbuf, item);
        } else {
            i2s_channel_write(tx_chan, silence, sizeof(silence), &bytes_written, pdMS_TO_TICKS(10));
        }
        
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ============================================================
// Инициализация I2S
// ============================================================
static void i2s_init(void) {
    ESP_LOGI(TAG, "Initializing I2S...");
    
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = 240;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_chan, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT,
            I2S_SLOT_MODE_STEREO
        ),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCK_PIN,
            .ws = I2S_WS_PIN,
            .dout = I2S_DOUT_PIN,
            .din = I2S_GPIO_UNUSED,
        },
    };
    
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));
    
    ESP_LOGI(TAG, "I2S initialized: %d Hz, 32-bit slots", SAMPLE_RATE);
}

// ============================================================
// USB UAC Callbacks
// ============================================================
static esp_err_t uac_output_cb(uint8_t *buf, size_t len, void *cb_ctx) {
    if (audio_ringbuf == NULL || len == 0) return ESP_FAIL;
    
    size_t num_frames = len / FRAME_SIZE;
    if (num_frames > MAX_USB_PACKET_FRAMES) num_frames = MAX_USB_PACKET_FRAMES;
    
    int16_t *in = (int16_t *)buf;
    for (size_t i = 0; i < num_frames; i++) {
        convert_buf[i * 2] = ((int32_t)in[i * 2]) << 16;
        convert_buf[i * 2 + 1] = ((int32_t)in[i * 2 + 1]) << 16;
    }
    
    size_t out_bytes = num_frames * 2 * sizeof(int32_t);
    if (xRingbufferSend(audio_ringbuf, convert_buf, out_bytes, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Ring buffer overflow");
    }
    
    return ESP_OK;
}

static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *cb_ctx) {
    memset(buf, 0, len);
    *bytes_read = len;
    return ESP_OK;
}

static void uac_set_mute_cb(uint32_t mute, void *cb_ctx) {
    usb_muted = (mute != 0);
    ESP_LOGI(TAG, "USB MUTE %s", usb_muted ? "ON" : "OFF");
    update_pcm_mute_pin();
}

static void uac_set_volume_cb(uint32_t volume, void *cb_ctx) {
    ESP_LOGI(TAG, "Volume changed to %lu", (unsigned long)volume);
}

// ============================================================
// Задача мониторинга светодиода VHM-314 (с умным фильтром)
// ============================================================
static void bt_led_monitor_task(void *arg) {
    uint32_t high_time_ms = 0;
    uint32_t low_time_ms = 0;
    
    while (1) {
        int pin_level = gpio_get_level(BT_LED_PIN);
        
        if (pin_level == 1) {
            high_time_ms += 100;
            low_time_ms = 0;
        } else {
            low_time_ms += 100;
            high_time_ms = 0;
        }
        
        // Подключение: сигнал HIGH стабильно более 1.5 сек
        if (!bt_connected && high_time_ms > 1500) {
            bt_connected = true;
            ESP_LOGI(TAG, "BT CONNECTED (LED stable HIGH > 1.5s)");
            update_pcm_mute_pin();
        }
        // Отключение: сигнал LOW стабильно более 2.5 сек
        else if (bt_connected && low_time_ms > 2500) {
            bt_connected = false;
            ESP_LOGI(TAG, "BT DISCONNECTED (LED stable LOW > 2.5s)");
            update_pcm_mute_pin();
        }
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// ============================================================
// Главный вход
// ============================================================
void app_main(void) {
    ESP_LOGI(TAG, "=== USB Audio Speaker with MUTE + BT LED ===");
    
    // 1. Настройка GPIO9 (XMT) как выход, по умолчанию HIGH (звук есть)
    gpio_reset_pin(PCM_MUTE_PIN);
    gpio_set_direction(PCM_MUTE_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(PCM_MUTE_PIN, 1);
    
    // 2. Настройка GPIO10 (LED VHM-314) как вход
    gpio_reset_pin(BT_LED_PIN);
    gpio_set_direction(BT_LED_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BT_LED_PIN, GPIO_PULLUP_ONLY);
    
    // 3. Создаём ring buffer
    audio_ringbuf = xRingbufferCreate(RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    if (!audio_ringbuf) {
        ESP_LOGE(TAG, "Failed to create ring buffer");
        return;
    }
    
    // 4. Инициализация I2S
    i2s_init();
    
    // 5. Инициализация USB UAC
    uac_device_config_t uac_config = {
        .skip_tinyusb_init = false,
        .output_cb = uac_output_cb,
        .input_cb = uac_input_cb,
        .set_mute_cb = uac_set_mute_cb,
        .set_volume_cb = uac_set_volume_cb,
        .cb_ctx = NULL,
    };
    ESP_ERROR_CHECK(uac_device_init(&uac_config));
    ESP_LOGI(TAG, "USB UAC device initialized");
    
    // 6. Запуск задач
    // ⭐ УВЕЛИЧЕН СТЕК: 2048 → 4096 байт (для логирования в update_pcm_mute_pin)
    xTaskCreatePinnedToCore(bt_led_monitor_task, "bt_led", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(i2s_output_task, "i2s_out", 4096, NULL, 5, NULL, 1);
    
    ESP_LOGI(TAG, "=== System ready ===");
    ESP_LOGI(TAG, "GPIO9 (XMT): controlled by USB MUTE + BT LED");
    ESP_LOGI(TAG, "GPIO10: monitoring VHM-314 LED");
}