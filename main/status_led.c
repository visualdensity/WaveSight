#include "status_led.h"

#include <math.h>
#include <stdbool.h>

#define BREATHE_PERIOD_MS 4000

/* `count` flashes of on_ms separated by off_ms, repeating every period_ms. */
static uint32_t blinks(uint32_t t_ms, uint32_t count, uint32_t on_ms, uint32_t off_ms, uint32_t period_ms)
{
    uint32_t t = t_ms % period_ms;
    uint32_t slot = on_ms + off_ms;
    return (t / slot < count && t % slot < on_ms) ? STATUS_LED_MAX_LEVEL : 0;
}

uint32_t status_led_level(status_led_state_t state, uint32_t t_ms)
{
    switch (state) {
    case STATUS_LED_SETUP:        return blinks(t_ms, 1, 500, 500, 1000);
    case STATUS_LED_DISCONNECTED: return blinks(t_ms, 1, 80, 1920, 2000);
    case STATUS_LED_CALIBRATING:  return blinks(t_ms, 1, 100, 100, 200);
    case STATUS_LED_MOVEMENT:     return blinks(t_ms, 4, 100, 150, 1700);
    case STATUS_LED_SOMEONE:      return blinks(t_ms, 2, 100, 150, 1700);
    case STATUS_LED_EMPTY: {
        float phase = (float)(t_ms % BREATHE_PERIOD_MS) / BREATHE_PERIOD_MS;
        float level = (1.0f - cosf(phase * 2.0f * 3.14159265f)) / 2.0f;
        return (uint32_t)(level * level * STATUS_LED_MAX_LEVEL); /* squared: looks even to the eye */
    }
    default:                      return 0;
    }
}

#ifdef ESP_PLATFORM
#include "sdkconfig.h"

#if CONFIG_STATUS_LED_GPIO >= 0
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TICK_MS 10

static const char *TAG = "status_led";

static const char *state_name(status_led_state_t state)
{
    switch (state) {
    case STATUS_LED_SETUP:        return "setup";
    case STATUS_LED_DISCONNECTED: return "disconnected";
    case STATUS_LED_CALIBRATING:  return "calibrating";
    case STATUS_LED_MOVEMENT:     return "movement";
    case STATUS_LED_SOMEONE:      return "someone present";
    case STATUS_LED_EMPTY:        return "empty room";
    default:                      return "off";
    }
}

static void status_led_task(void *arg)
{
    status_led_state_fn_t get_state = (status_led_state_fn_t)arg;
    status_led_state_t shown = STATUS_LED_OFF;
    TickType_t started = xTaskGetTickCount();

    for (;;) {
        status_led_state_t state = get_state();
        if (state != shown) {
            ESP_LOGI(TAG, "%s -> %s", state_name(shown), state_name(state));
            shown = state;
            started = xTaskGetTickCount();
        }
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                      status_led_level(shown, pdTICKS_TO_MS(xTaskGetTickCount() - started)));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}

void status_led_start(status_led_state_fn_t get_state)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    const ledc_channel_config_t channel = {
        .gpio_num = CONFIG_STATUS_LED_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
#ifdef CONFIG_STATUS_LED_ACTIVE_LOW
        .flags.output_invert = 1,
#endif
    };
    if (ledc_timer_config(&timer) != ESP_OK || ledc_channel_config(&channel) != ESP_OK) {
        ESP_LOGE(TAG, "LED setup failed on GPIO %d", CONFIG_STATUS_LED_GPIO);
        return;
    }
    if (xTaskCreate(status_led_task, "status_led", 3072, (void *)get_state, tskIDLE_PRIORITY + 1, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create status LED task");
    }
}
#else
void status_led_start(status_led_state_fn_t get_state) { (void)get_state; }
#endif
#endif /* ESP_PLATFORM */
