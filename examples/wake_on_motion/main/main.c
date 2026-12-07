/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deep sleep until the device is moved.
 *
 * After boot the example streams linear acceleration for 10 seconds, then
 * puts the BNO08x to sleep with its stability detector as the wake source,
 * parks the hub's pins, and puts the ESP into deep sleep with H_INTN (active
 * low) as the wake-up signal. Picking the device up wakes the hub, which
 * raises H_INTN, which wakes the ESP, which starts over.
 */
#include "bno08x_sh2.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
#include "driver/rtc_io.h"
#endif

static const char *TAG = "example";

#define AWAKE_MS 10000
#define WAKE_SENSOR_INTERVAL_US 100000 /* stability detector sample period */
#define STABLE_WAIT_MS 2000

static void on_sensor(const sh2_SensorValue_t *value, void *arg)
{
    if (value->sensorId == SH2_LINEAR_ACCELERATION) {
        static unsigned n;
        if (++n % 50 == 0) {
            ESP_LOGI(TAG, "linear accel %6.2f %6.2f %6.2f m/s^2", value->un.linearAcceleration.x,
                     value->un.linearAcceleration.y, value->un.linearAcceleration.z);
        }
    }
}

static void arm_wakeup_on_hintn(gpio_num_t hintn)
{
#if SOC_PM_SUPPORT_EXT0_WAKEUP
    ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(hintn, 0));
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
    /* EXT0 runs on the RTC IO mux, which has its own pulls. */
    ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(hintn));
    ESP_ERROR_CHECK(rtc_gpio_pullup_en(hintn));
#endif
#elif SOC_GPIO_SUPPORT_DEEPSLEEP_WAKEUP
    ESP_ERROR_CHECK(esp_deep_sleep_enable_gpio_wakeup(1ULL << hintn, ESP_GPIO_WAKEUP_GPIO_LOW));
#else
#error "This target cannot wake from deep sleep on a GPIO level"
#endif
}

void app_main(void)
{
    const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    ESP_LOGI(TAG, "%s", cause == ESP_SLEEP_WAKEUP_UNDEFINED ? "Power-on" : "Woken by motion");

    bno08x_config_t config = BNO08X_CONFIG_DEFAULT();
    config.pin_sclk = CONFIG_EXAMPLE_PIN_SCLK;
    config.pin_mosi = CONFIG_EXAMPLE_PIN_MOSI;
    config.pin_miso = CONFIG_EXAMPLE_PIN_MISO;
    config.pin_cs = CONFIG_EXAMPLE_PIN_CS;
    config.pin_hintn = CONFIG_EXAMPLE_PIN_HINTN;
    config.pin_rst = CONFIG_EXAMPLE_PIN_RST;
    config.pin_wake = CONFIG_EXAMPLE_PIN_WAKE;

    /* bno08x_init() releases the pin holds from the previous sleep and resets the hub. */
    ESP_ERROR_CHECK(bno08x_init(&config, on_sensor, NULL, NULL));
    ESP_ERROR_CHECK(bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, 10000));

    vTaskDelay(pdMS_TO_TICKS(AWAKE_MS));

    const bno08x_wake_config_t wake = {
        .sensor = SH2_STABILITY_DETECTOR,
        .interval_us = WAKE_SENSOR_INTERVAL_US,
        .stable_wait_ms = STABLE_WAIT_MS,
        .disable_other_sensors = true,
    };
    esp_err_t err;
    while ((err = bno08x_sleep_until_motion(&wake)) == ESP_ERR_INVALID_STATE) {
        ESP_LOGI(TAG, "Still moving; put the device down");
        ESP_ERROR_CHECK(bno08x_wake());
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(bno08x_hold_pins_for_deep_sleep());
    arm_wakeup_on_hintn((gpio_num_t)CONFIG_EXAMPLE_PIN_HINTN);
    ESP_LOGI(TAG, "Sleeping until moved");
    esp_deep_sleep_start();
}
