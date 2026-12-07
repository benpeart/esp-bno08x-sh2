/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Streams the game rotation vector at 100 Hz and prints it as yaw/pitch/roll
 * twice a second. Re-enables the sensor whenever the hub resets.
 */
#include <math.h>
#include <stdatomic.h>

#include "bno08x_sh2.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "example";

#define REPORT_INTERVAL_US 10000 /* 100 Hz */

static atomic_bool s_hub_reset;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static sh2_RotationVector_t s_latest;
static atomic_uint s_count;

/* Runs on the driver's service task. Keep it short; never call sh2_*() here. */
static void on_sensor(const sh2_SensorValue_t *value, void *arg)
{
    if (value->sensorId == SH2_GAME_ROTATION_VECTOR) {
        taskENTER_CRITICAL(&s_mux);
        s_latest = value->un.gameRotationVector;
        taskEXIT_CRITICAL(&s_mux);
        atomic_fetch_add(&s_count, 1);
    }
}

static void on_event(const sh2_AsyncEvent_t *event, void *arg)
{
    if (event->eventId == SH2_RESET) {
        atomic_store(&s_hub_reset, true); /* re-enable sensors from our own task */
    }
}

static void to_euler(const sh2_RotationVector_t *q, float *yaw, float *pitch, float *roll)
{
    const float w = q->real, x = q->i, y = q->j, z = q->k;
    *yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * 57.29578f;
    float s = 2.0f * (w * y - z * x);
    s = s > 1.0f ? 1.0f : (s < -1.0f ? -1.0f : s);
    *pitch = asinf(s) * 57.29578f;
    *roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * 57.29578f;
}

void app_main(void)
{
    bno08x_config_t config = BNO08X_CONFIG_DEFAULT();
    config.pin_sclk = CONFIG_EXAMPLE_PIN_SCLK;
    config.pin_mosi = CONFIG_EXAMPLE_PIN_MOSI;
    config.pin_miso = CONFIG_EXAMPLE_PIN_MISO;
    config.pin_cs = CONFIG_EXAMPLE_PIN_CS;
    config.pin_hintn = CONFIG_EXAMPLE_PIN_HINTN;
    config.pin_rst = CONFIG_EXAMPLE_PIN_RST;
    config.pin_wake = CONFIG_EXAMPLE_PIN_WAKE;

    ESP_ERROR_CHECK(bno08x_init(&config, on_sensor, on_event, NULL));
    atomic_store(&s_hub_reset, false);
    ESP_ERROR_CHECK(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, REPORT_INTERVAL_US));

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(500));

        if (atomic_exchange(&s_hub_reset, false)) {
            ESP_LOGW(TAG, "Hub reset; re-enabling the rotation vector");
            ESP_ERROR_CHECK_WITHOUT_ABORT(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, REPORT_INTERVAL_US));
        }

        sh2_RotationVector_t q;
        taskENTER_CRITICAL(&s_mux);
        q = s_latest;
        taskEXIT_CRITICAL(&s_mux);

        float yaw, pitch, roll;
        to_euler(&q, &yaw, &pitch, &roll);
        ESP_LOGI(TAG, "%u reports | yaw %7.2f  pitch %7.2f  roll %7.2f", atomic_exchange(&s_count, 0), yaw, pitch,
                 roll);
    }
}
