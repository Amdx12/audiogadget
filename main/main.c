/*
 * USB Audio Speaker на ESP32-S3 + PCM5102A + VHM-314
 * Детектирование режима BT по периодам мигания LED через прерывания
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "freertos/queue.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "usb_device_uac.h"

static const char *TAG = "USB_SPK";

// ============================================================
// Конфигурация пинов
// ============================================================
#define I2S_BCK_PIN         GPIO_NUM_4
#define I2S_WS_PIN          GPIO_NUM_5
#define I2S_DOUT_PIN        GPIO_NUM_6
#define PCM_MUTE_PIN        GPIO_NUM_9
#define BT_LED_PIN          GPIO_NUM_10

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
static bool bt_playing = false;

// ============================================================
// Обновление состояния пина XMT
// ============================================================
static void update_pcm_mute_pin(void) {
    bool should_mute = usb_muted || bt_playing;
    
    if (should_mute) {
        gpio_set_level(PCM_MUTE_PIN, 0);
        ESP_LOGI(TAG, "GPIO9 → LOW (mute: usb=%d, bt_playing=%d)", usb_muted, bt_playing);
    } else {
        gpio_set_level(PCM_MUTE_PIN, 1);
        ESP_LOGI(TAG, "GPIO9 → HIGH (unmute: usb=%d, bt_playing=%d)", usb_muted, bt_playing);
    }
}

// ============================================================
// Пороги суммы периодов (3 цикла × период)
// Быстрое мигание: 3 × 438 мс = 1314 мс → НЕ попадает
// Медленное мигание: 3 × 1071 мс = 3213 мс → ПОПАДАЕТ
// ============================================================
#define PERIOD_SUM_MIN_MS   900    // Нижняя граница суммы (музыка)
#define PERIOD_SUM_MAX_MS   2200   // Верхняя граница суммы (музыка)
#define PERIOD_TIMEOUT_MS   1200   // Если нет прерываний дольше этого → BT не играет
#define CYCLES_TO_ANALYZE   2      // Количество периодов для анализа

// ============================================================
// Данные для прерываний (volatile — доступ из ISR и задачи)
// ============================================================
static volatile int64_t last_rising_time_us = 0;
static volatile int64_t last_event_time_us = 0;
static volatile int64_t period_buffer[CYCLES_TO_ANALYZE];
static volatile int period_count = 0;          // Количество накопленных измерений
static volatile int buffer_index = 0;          // Скользящий индекс (0, 1, 2, 0, 1, 2, ...)
static volatile int64_t period_sum_ms = 0;     // Сумма 3 последних периодов
static volatile bool bt_playing_flag = false;  // Флаг из ISR: BT играет музыку
static portMUX_TYPE led_spinlock = portMUX_INITIALIZER_UNLOCKED;

// ============================================================
// Обработчик прерывания GPIO (минимальный код!)
// ============================================================
static void IRAM_ATTR bt_led_isr_handler(void* arg) {
    int pin_level = gpio_get_level(BT_LED_PIN);
    
    // Обрабатываем ТОЛЬКО rising edge (LOW → HIGH)
    if (pin_level != 1) return;
    
    int64_t now = esp_timer_get_time();
    
    portENTER_CRITICAL_ISR(&led_spinlock);
    
    // Запоминаем время последнего события
    last_event_time_us = now;
    
    // Считаем период между rising edge
    if (last_rising_time_us != 0) {
        int64_t period_ms = (now - last_rising_time_us) / 1000;
        
        // Записываем по скользящему индексу
        period_buffer[buffer_index] = period_ms;
        buffer_index = (buffer_index + 1) % CYCLES_TO_ANALYZE;
        
        // Увеличиваем счётчик (до максимума CYCLES_TO_ANALYZE)
        if (period_count < CYCLES_TO_ANALYZE) {
            period_count++;
        }
        
        // Как только наберётся 3 измерения — считаем сумму и взводим/снимаем флаг
        if (period_count >= CYCLES_TO_ANALYZE) {
            period_sum_ms = period_buffer[0] + period_buffer[1];
            if (period_sum_ms >= PERIOD_SUM_MIN_MS && period_sum_ms <= PERIOD_SUM_MAX_MS) {
                bt_playing_flag = true;
            } else {
                bt_playing_flag = false;
            }
        }
    }
    
    last_rising_time_us = now;
    
    portEXIT_CRITICAL_ISR(&led_spinlock);
}

// ============================================================
// Задача мониторинга LED (обработка флага из ISR)
// ============================================================
static void bt_led_monitor_task(void *arg) {
    bool last_bt_playing = false;  // Состояние на прошлом вызове
    int64_t last_diag_log_time = 0;
    
    ESP_LOGI(TAG, "BT LED monitor task started");
    
    while (1) {
        int64_t now = esp_timer_get_time();
        
        // Читаем volatile-переменные из ISR
        portENTER_CRITICAL(&led_spinlock);
        int count = period_count;
        int idx = buffer_index;
        bool flag = bt_playing_flag;
        int64_t last_event = last_event_time_us;
        int64_t sum = period_sum_ms;
        int64_t periods[CYCLES_TO_ANALYZE];
        for (int i = 0; i < CYCLES_TO_ANALYZE; i++) {
            periods[i] = period_buffer[i];
        }
        portEXIT_CRITICAL(&led_spinlock);
        
        int64_t time_since_last_event_ms = (now - last_event) / 1000;
        
        // Отладка каждые 3 секунды
        if (now - last_diag_log_time > 3000000) {
            last_diag_log_time = now;
            ESP_LOGI(TAG, "DIAG: count=%d idx=%d sum=%lld flag=%d last=%d time_since=%lld ms",
                     count, idx, sum, flag, last_bt_playing, time_since_last_event_ms);
        }
        
        // Определяем текущее состояние BT
        bool current_bt_playing = false;
        
        if (count < CYCLES_TO_ANALYZE) {
            // Не накопили 3 измерения → BT ещё не передаёт звук
            current_bt_playing = false;
        } else if (time_since_last_event_ms > PERIOD_TIMEOUT_MS) {
            // Давно не было прерываний → BT не играет
            current_bt_playing = false;
        } else {
            // ≥ 3 измерений → смотрим на флаг из прерывания
            current_bt_playing = flag;
        }
        
        // Переключаем режим ТОЛЬКО если флаг изменился
        if (current_bt_playing != last_bt_playing) {
            bt_playing = current_bt_playing;
            last_bt_playing = current_bt_playing;
            
            if (bt_playing) {
                ESP_LOGI(TAG, "★ BT PLAYING (sum=%lld ms, periods=[%lld,%lld,%lld])",
                         sum, periods[0], periods[1], periods[2]);
            } else {
                ESP_LOGI(TAG, "★ BT NOT PLAYING (count=%d, sum=%lld, time_since=%lld ms)",
                         count, sum, time_since_last_event_ms);
            }
            update_pcm_mute_pin();
        }
        
        vTaskDelay(pdMS_TO_TICKS(500));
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
// Инициализация GPIO с прерываниями
// ============================================================
static void bt_led_gpio_init(void) {
    ESP_LOGI(TAG, "Initializing BT LED GPIO with interrupts...");
    
    // Настройка пина как вход
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BT_LED_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_ANYEDGE,  // Прерывание по обоим фронтам
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    
    // Установка ISR сервиса
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    
    // Регистрация обработчика прерывания
    ESP_ERROR_CHECK(gpio_isr_handler_add(BT_LED_PIN, bt_led_isr_handler, NULL));
    
    ESP_LOGI(TAG, "BT LED GPIO initialized with ANYEDGE interrupts");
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
// Главный вход
// ============================================================
void app_main(void) {
    ESP_LOGI(TAG, "=== USB Audio Speaker with MUTE + BT LED (ISR) ===");
    
    // 1. Настройка GPIO9 (XMT)
    gpio_reset_pin(PCM_MUTE_PIN);
    gpio_set_direction(PCM_MUTE_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(PCM_MUTE_PIN, 1);
    
    // 2. Инициализация GPIO10 с прерываниями
    bt_led_gpio_init();
    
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
    xTaskCreatePinnedToCore(bt_led_monitor_task, "bt_led", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(i2s_output_task, "i2s_out", 4096, NULL, 5, NULL, 1);
    
    ESP_LOGI(TAG, "=== System ready ===");
    ESP_LOGI(TAG, "Period sum thresholds: music=%d-%d ms (3 cycles)",
             PERIOD_SUM_MIN_MS, PERIOD_SUM_MAX_MS);
}