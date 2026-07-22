/*
 * USB + Bluetooth Audio Speaker на ESP32-S3 + PCM5102A
 * Автоматическое переключение между USB и Bluetooth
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
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_a2dp_api.h"
#include "esp_gap_bt_api.h"

static const char *TAG = "AUDIO_SPK";

// ============================================================
// Конфигурация I2S
// ============================================================
#define I2S_BCK_PIN     GPIO_NUM_4
#define I2S_WS_PIN      GPIO_NUM_5
#define I2S_DOUT_PIN    GPIO_NUM_6

#define SAMPLE_RATE     48000
#define BITS_PER_SAMPLE 16
#define NUM_CHANNELS    2
#define FRAME_SIZE      ((BITS_PER_SAMPLE / 8) * NUM_CHANNELS)

// ============================================================
// Ring buffers для каждого источника
// ============================================================
#define RINGBUF_SIZE    (SAMPLE_RATE * 8 * NUM_CHANNELS / 10) // ~76 KB
static RingbufHandle_t usb_ringbuf = NULL;
static RingbufHandle_t bt_ringbuf = NULL;

static i2s_chan_handle_t tx_chan = NULL;

// ============================================================
// Переключатель источников
// ============================================================
typedef enum {
    SOURCE_USB = 0,
    SOURCE_BT
} audio_source_t;

static audio_source_t active_source = SOURCE_USB;
static bool bt_connected = false;

// Буфер для конвертации
#define MAX_USB_PACKET_FRAMES  100
static int32_t convert_buf[MAX_USB_PACKET_FRAMES * 2];

// ============================================================
// Задача вывода аудио на I2S
// ============================================================
static void i2s_output_task(void *arg) {
    uint8_t silence[512] = {0};
    size_t bytes_written = 0;
    
    ESP_LOGI(TAG, "I2S output task started");
    
    while (1) {
        size_t item_size = 0;
        uint8_t *item = NULL;
        
        // Выбираем активный ring buffer
        RingbufHandle_t active_ringbuf = (active_source == SOURCE_BT) ? bt_ringbuf : usb_ringbuf;
        
        if (active_ringbuf != NULL) {
            item = (uint8_t *)xRingbufferReceive(active_ringbuf, &item_size, pdMS_TO_TICKS(10));
        }
        
        if (item != NULL) {
            i2s_channel_write(tx_chan, item, item_size, &bytes_written, pdMS_TO_TICKS(100));
            vRingbufferReturnItem(active_ringbuf, item);
        } else {
            // Нет данных - отправляем тишину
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
// USB Audio Callbacks
// ============================================================
static esp_err_t uac_output_cb(uint8_t *buf, size_t len, void *cb_ctx) {
    if (usb_ringbuf == NULL || len == 0) return ESP_FAIL;
    
    size_t num_frames = len / FRAME_SIZE;
    if (num_frames > MAX_USB_PACKET_FRAMES) num_frames = MAX_USB_PACKET_FRAMES;
    
    int16_t *in = (int16_t *)buf;
    for (size_t i = 0; i < num_frames; i++) {
        convert_buf[i * 2] = ((int32_t)in[i * 2]) << 16;
        convert_buf[i * 2 + 1] = ((int32_t)in[i * 2 + 1]) << 16;
    }
    
    size_t out_bytes = num_frames * 2 * sizeof(int32_t);
    xRingbufferSend(usb_ringbuf, convert_buf, out_bytes, 0);
    
    return ESP_OK;
}

static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *cb_ctx) {
    memset(buf, 0, len);
    *bytes_read = len;
    return ESP_OK;
}

static void uac_set_mute_cb(uint32_t mute, void *cb_ctx) {
    ESP_LOGI(TAG, "USB Mute %s", mute ? "ON" : "OFF");
}

static void uac_set_volume_cb(uint32_t volume, void *cb_ctx) {
    ESP_LOGI(TAG, "USB Volume: %lu", (unsigned long)volume);
}

// ============================================================
// Bluetooth A2DP Sink Callbacks
// ============================================================

// GAP callback (события подключения/отключения)
static void bt_gap_event_handler(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    switch (event) {
        case ESP_BT_GAP_AUTH_CMPL_EVT:
            if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
                ESP_LOGI(TAG, "BT authentication success");
            }
            break;
        case ESP_BT_GAP_CFM_REQ_EVT:
            ESP_LOGI(TAG, "BT CFM request");
            esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
            break;
        default:
            break;
    }
}

// A2DP callback (получение аудио-данных)
static void bt_a2dp_sink_callback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param) {
    switch (event) {
        case ESP_A2D_CONNECTION_STATE_EVT: {
            esp_a2d_connection_state_t state = param->conn_stat.state;
            
            if (state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                ESP_LOGI(TAG, "Bluetooth connected!");
                bt_connected = true;
                active_source = SOURCE_BT;  // Переключаемся на BT
                ESP_LOGI(TAG, "Switched to Bluetooth source");
            } 
            else if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                ESP_LOGI(TAG, "Bluetooth disconnected!");
                bt_connected = false;
                active_source = SOURCE_USB;  // Возвращаемся к USB
                ESP_LOGI(TAG, "Switched to USB source");
            }
            break;
        }
        case ESP_A2D_AUDIO_STATE_EVT:
            if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
                ESP_LOGI(TAG, "BT audio stream started");
            } else if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STOPPED) {
                ESP_LOGI(TAG, "BT audio stream stopped");
            }
            break;
        default:
            break;
    }
}

// A2DP data callback (приём аудио-данных)
static void bt_a2dp_data_callback(const uint8_t *data, uint32_t len) {
    if (bt_ringbuf == NULL || len == 0) return;
    
    // A2DP присылает 16-bit PCM, конвертируем в 32-bit слоты
    size_t num_frames = len / FRAME_SIZE;
    if (num_frames > MAX_USB_PACKET_FRAMES) num_frames = MAX_USB_PACKET_FRAMES;
    
    int16_t *in = (int16_t *)data;
    for (size_t i = 0; i < num_frames; i++) {
        convert_buf[i * 2] = ((int32_t)in[i * 2]) << 16;
        convert_buf[i * 2 + 1] = ((int32_t)in[i * 2 + 1]) << 16;
    }
    
    size_t out_bytes = num_frames * 2 * sizeof(int32_t);
    xRingbufferSend(bt_ringbuf, convert_buf, out_bytes, 0);
}

// ============================================================
// Инициализация Bluetooth
// ============================================================
static void bt_init(void) {
    ESP_LOGI(TAG, "Initializing Bluetooth...");
    
    // Release classic BT memory if not needed (but we need it for A2DP)
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    
    // Init BT controller
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    
    // Init Bluedroid
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    
    // Register GAP callback
    ESP_ERROR_CHECK(esp_bt_gap_register_callback(bt_gap_event_handler));
    
    // Init A2DP Sink
    ESP_ERROR_CHECK(esp_a2d_register_callback(bt_a2dp_sink_callback));
    ESP_ERROR_CHECK(esp_a2d_sink_register_data_callback(bt_a2dp_data_callback));
    ESP_ERROR_CHECK(esp_a2d_sink_init());
    
    // Set device name
    esp_bt_dev_set_device_name("ESP32-S3 Audio");
    
    // Make device discoverable
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    
    ESP_LOGI(TAG, "Bluetooth initialized. Device name: ESP32-S3 Audio");
}

// ============================================================
// Главный вход
// ============================================================
void app_main(void) {
    ESP_LOGI(TAG, "=== USB + Bluetooth Audio Speaker ===");
    
    // 1. Создаём ring buffers
    usb_ringbuf = xRingbufferCreate(RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    bt_ringbuf = xRingbufferCreate(RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    
    if (!usb_ringbuf || !bt_ringbuf) {
        ESP_LOGE(TAG, "Failed to create ring buffers");
        return;
    }
    
    // 2. Инициализация I2S
    i2s_init();
    
    // 3. Инициализация USB Audio
    uac_device_config_t uac_config = {
        .output_cb = uac_output_cb,
        .input_cb = uac_input_cb,
        .set_mute_cb = uac_set_mute_cb,
        .set_volume_cb = uac_set_volume_cb,
        .cb_ctx = NULL,
    };
    ESP_ERROR_CHECK(uac_device_init(&uac_config));
    ESP_LOGI(TAG, "USB Audio initialized");
    
    // 4. Инициализация Bluetooth
    bt_init();
    
    // 5. Запуск задачи вывода
    xTaskCreatePinnedToCore(i2s_output_task, "i2s_out", 4096, NULL, 5, NULL, 1);
    
    ESP_LOGI(TAG, "=== System ready ===");
    ESP_LOGI(TAG, "Active source: USB");
    ESP_LOGI(TAG, "Connect USB or pair Bluetooth to start");
}
