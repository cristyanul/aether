#include "status_led.h"
#include "finder.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#if CONFIG_AETHER_STATUS_LED_WS2812
#include "led_strip.h"
#elif CONFIG_AETHER_STATUS_LED_PLAIN
#include "driver/gpio.h"
#endif

static const char *TAG = "aether-led";
static volatile led_state_t s_state = LED_STATE_BOOT;

#if CONFIG_AETHER_STATUS_LED_WS2812
static led_strip_handle_t s_strip;
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_strip) return;
    led_strip_set_pixel(s_strip, 0, r, g, b);
    led_strip_refresh(s_strip);
}
#elif CONFIG_AETHER_STATUS_LED_PLAIN
static bool s_gpio_ok;
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_gpio_ok) return;              // any colour -> on; black -> off
    gpio_set_level(CONFIG_AETHER_STATUS_LED_GPIO, (r | g | b) ? 1 : 0);
}
#endif /* NONE: no set_rgb - led_task (the only caller) is compiled out below */

#if !CONFIG_AETHER_STATUS_LED_NONE
// Low-priority renderer: solid colour for most states, a gentle breathe for
// RUNNING. Wakes infrequently so it never competes with the BLE host. On a
// plain GPIO LED the colours collapse to on/off.
static void led_task(void *arg)
{
    int phase = 0;
    for (;;) {
        switch (s_state) {
        case LED_STATE_RUNNING: {
            phase = (phase + 6) % 360;
            int level = (phase < 180) ? (phase * 18 / 180)
                                      : ((360 - phase) * 18 / 180);
            set_rgb(0, (uint8_t)(2 + level), 0);
            vTaskDelay(pdMS_TO_TICKS(30));
            break;
        }
        // Pulsing red↔purple: keep red bright, breathe the blue channel so the
        // hue swings from red toward purple. Reuses the RUNNING triangular wave.
        case LED_STATE_ALERT: {
            phase = (phase + 8) % 360;
            int level = (phase < 180) ? (phase * 80 / 180)
                                      : ((360 - phase) * 80 / 180);
            set_rgb(180, 0, (uint8_t)level);
            vTaskDelay(pdMS_TO_TICKS(30));
            break;
        }
        // Rapid red double-blink: two short red pulses then a longer dark
        // pause - clearly distinct from the slow red/purple sweep of ALERT.
        // 20 steps × 50 ms = 1 s cycle; pulses at steps 0-2 and 5-7.
        case LED_STATE_JAM: {
            phase = (phase + 1) % 20;
            bool on = (phase < 3) || (phase >= 5 && phase < 8);
            set_rgb(on ? 220 : 0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(50));
            break;
        }
        case LED_STATE_FIND: {
            uint16_t every = finder_blink_ms();
            if (!every) { set_rgb(3, 0, 6); vTaskDelay(pdMS_TO_TICKS(100)); break; }
            set_rgb(60, 60, 60);
            vTaskDelay(pdMS_TO_TICKS(50));
            set_rgb(0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(every - 50));
            break;
        }
        case LED_STATE_MAINTENANCE: set_rgb(0,  0, 20); vTaskDelay(pdMS_TO_TICKS(250)); break;
        case LED_STATE_OTA:         set_rgb(22, 13, 0); vTaskDelay(pdMS_TO_TICKS(120)); break;
        case LED_STATE_ERROR:       set_rgb(22, 0,  0); vTaskDelay(pdMS_TO_TICKS(300)); break;
        case LED_STATE_BOOT:
        default:                    set_rgb(2,  2,  2); vTaskDelay(pdMS_TO_TICKS(250)); break;
        }
    }
}
#endif

void status_led_init(void)
{
#if CONFIG_AETHER_STATUS_LED_WS2812
    led_strip_config_t strip_config = {
        .strip_gpio_num   = CONFIG_AETHER_STATUS_LED_GPIO,
        .max_leds         = 1,
        .led_pixel_format = LED_PIXEL_FORMAT_GRB,
        .led_model        = LED_MODEL_WS2812,
        .flags.invert_out = false,
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src        = RMT_CLK_SRC_DEFAULT,
        .resolution_hz  = 10 * 1000 * 1000,
        .flags.with_dma = false,
    };
    esp_err_t err = led_strip_new_rmt_device(&strip_config, &rmt_config, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 init failed: %s (status LED disabled)", esp_err_to_name(err));
        s_strip = NULL;
        return;
    }
    set_rgb(2, 2, 2);
    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL); // priority 2: below BLE (5)
#elif CONFIG_AETHER_STATUS_LED_PLAIN
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_AETHER_STATUS_LED_GPIO,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) == ESP_OK) {
        s_gpio_ok = true;
        set_rgb(2, 2, 2);
        xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
    } else {
        ESP_LOGW(TAG, "status LED GPIO init failed (status LED disabled)");
    }
#else
    ESP_LOGI(TAG, "no status LED configured for this board");
#endif
}

void status_led_set(led_state_t state)
{
    s_state = state;
}
