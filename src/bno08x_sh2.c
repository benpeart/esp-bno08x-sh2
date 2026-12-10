/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 */
#include "bno08x_sh2.h"

#include <inttypes.h>
#include <string.h>

#include "bno08x_hal.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "bno08x";

/* Local patch to CEVA's library (sh2/UPSTREAM.md), kept out of sh2.h. */
int sh2_openNoReset(sh2_Hal_t *pHal, sh2_EventCallback_t *eventCallback, void *eventCookie);

/* Transfers serviced per lock hold, so a busy hub can't starve other callers. */
#define SERVICE_BATCH 16
/* The service task re-checks the hub this often even without an interrupt. */
#define SERVICE_IDLE_POLL_MS 1000
/* How long to drain reports already queued when the hub is told to sleep. */
#define SLEEP_DRAIN_MS 200
#define SLEEP_DRAIN_QUIET_MS 20

typedef struct {
    bool initialized;
    bno08x_sensor_cb_t sensor_cb;
    bno08x_event_cb_t event_cb;
    void *cb_arg;

    /*
     * Settings made through this component. A hub reset (requested, a
     * brown-out, a watchdog) forgets all of them; they are sent again after
     * every reset (restore_after_reset_locked()).
     */
    uint64_t enabled_mask;                   /* sensors with a non-zero report interval */
    sh2_SensorConfig_t configs[64];          /* their configurations, by sensor ID */
    bool cal_config_set;
    uint8_t cal_config;                      /* SH2_CAL_* bits */
    bool dcd_autosave_set;
    bool dcd_autosave;
    volatile bool restore_pending;           /* the hub has reset since the settings were sent */
    uint32_t hub_resets;

    /* Wake-on-motion bookkeeping (written from the sensor callback). */
    uint16_t stability_flags;   /* last stability detector report, 0 = none yet */
    bool stability_seen;
    sh2_SensorId_t wake_sensor; /* armed while going to sleep; 0 = none */
    bool wake_fired;

    TaskHandle_t task;
    volatile bool task_stop;
    SemaphoreHandle_t task_done;
} bno08x_state_t;

static bno08x_state_t s_state;

static SemaphoreHandle_t s_lock;
static StaticSemaphore_t s_lock_buf;
static portMUX_TYPE s_lock_init_mux = portMUX_INITIALIZER_UNLOCKED;

static void ensure_lock(void)
{
    if (s_lock == NULL) {
        taskENTER_CRITICAL(&s_lock_init_mux);
        if (s_lock == NULL) {
            s_lock = xSemaphoreCreateRecursiveMutexStatic(&s_lock_buf);
        }
        taskEXIT_CRITICAL(&s_lock_init_mux);
    }
}

void bno08x_lock(void)
{
    ensure_lock();
    xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
}

void bno08x_unlock(void)
{
    xSemaphoreGiveRecursive(s_lock);
}

esp_err_t bno08x_err_from_sh2(int sh2_status)
{
    switch (sh2_status) {
    case SH2_OK:
        return ESP_OK;
    case SH2_ERR_BAD_PARAM:
        return ESP_ERR_INVALID_ARG;
    case SH2_ERR_OP_IN_PROGRESS:
        return ESP_ERR_INVALID_STATE;
    case SH2_ERR_TIMEOUT:
        return ESP_ERR_TIMEOUT;
    case SH2_ERR_IO:
    case SH2_ERR_HUB:
    case SH2_ERR:
    default:
        return ESP_FAIL;
    }
}

static inline uint64_t sensor_bit(sh2_SensorId_t sensor)
{
    return (sensor < 64) ? (1ULL << sensor) : 0;
}

/* ---- callbacks from CEVA's library (lock held) ---- */

static void on_sensor_event(void *cookie, sh2_SensorEvent_t *event)
{
    (void)cookie;
    sh2_SensorValue_t value;
    if (sh2_decodeSensorEvent(&value, event) != SH2_OK) {
        return;
    }

    if (value.sensorId == SH2_STABILITY_DETECTOR) {
        s_state.stability_flags = value.un.stabilityDetector.stability;
        s_state.stability_seen = true;
    }
    if (s_state.wake_sensor != 0 && value.sensorId == s_state.wake_sensor) {
        /* For the stability detector only "exited stable" means motion. */
        if (value.sensorId != SH2_STABILITY_DETECTOR ||
            (value.un.stabilityDetector.stability & STABILITY_EXITED)) {
            s_state.wake_fired = true;
        }
    }

    if (s_state.sensor_cb != NULL) {
        s_state.sensor_cb(&value, s_state.cb_arg);
    }
}

static void on_async_event(void *cookie, sh2_AsyncEvent_t *event)
{
    (void)cookie;
    if (event->eventId == SH2_RESET) {
        /* The hub has forgotten every setting. They can't be sent from here
         * (CEVA's library doesn't nest operations), so the service task or
         * the next bno08x_service() sends them. */
        s_state.hub_resets++;
        s_state.restore_pending = true;
        if (s_state.task != NULL) {
            xTaskNotifyGive(s_state.task);
        }
        ESP_LOGD(TAG, "Hub reset");
    }
    if (s_state.event_cb != NULL) {
        s_state.event_cb(event, s_state.cb_arg);
    }
}

/* After a hub reset, send every setting made through this component again.
 * Lock held, outside any SH-2 operation. */
static void restore_after_reset_locked(void)
{
    if (!s_state.restore_pending || bno08x_hal_is_parked()) {
        return;
    }
    /* Cleared first: a reset while restoring sets it again. */
    s_state.restore_pending = false;

    int failures = 0;
    int sent = 0;
    if (s_state.dcd_autosave_set) {
        failures += sh2_setDcdAutoSave(s_state.dcd_autosave) != SH2_OK;
        sent++;
    }
    if (s_state.cal_config_set) {
        failures += sh2_setCalConfig(s_state.cal_config) != SH2_OK;
        sent++;
    }
    for (int id = 1; id < 64; id++) {
        if (s_state.enabled_mask & sensor_bit((sh2_SensorId_t)id)) {
            failures += sh2_setSensorConfig((sh2_SensorId_t)id, &s_state.configs[id]) != SH2_OK;
            sent++;
        }
    }
    if (sent == 0) {
        return;
    }
    if (failures != 0) {
        ESP_LOGW(TAG, "Hub reset: %d of %d settings could not be restored", failures, sent);
    } else {
        ESP_LOGI(TAG, "Hub reset: restored %d settings", sent);
    }
}

/* ---- servicing ---- */

/*
 * Lock held. bno08x_hal_data_pending() is checked under the lock on purpose:
 * an SH-2 request holding the lock reads its own response, which is also the
 * H_INTN edge that woke the service task. Checked before taking the lock, the
 * task would then service a transfer that no longer exists.
 */
static void service_pending_locked(void)
{
    for (int i = 0; i < SERVICE_BATCH && bno08x_hal_data_pending(); i++) {
        sh2_service();
    }
}

static void service_task(void *arg)
{
    (void)arg;
    while (!s_state.task_stop) {
        bno08x_hal_arm_hint();
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SERVICE_IDLE_POLL_MS));
        if (s_state.task_stop) {
            break;
        }
        bno08x_lock();
        service_pending_locked();
        restore_after_reset_locked();
        const bool more = bno08x_hal_data_pending();
        bno08x_unlock();
        if (more) {
            /* Batch limit reached: yield, then carry on without waiting. */
            xTaskNotifyGive(xTaskGetCurrentTaskHandle());
            taskYIELD();
        }
    }
    xSemaphoreGive(s_state.task_done);
    vTaskDelete(NULL);
}

static void stop_service_task(void)
{
    if (s_state.task == NULL) {
        return;
    }
    bno08x_hal_set_notify_task(NULL);
    s_state.task_stop = true;
    xTaskNotifyGive(s_state.task);
    xSemaphoreTake(s_state.task_done, portMAX_DELAY);
    vSemaphoreDelete(s_state.task_done);
    s_state.task_done = NULL;
    s_state.task = NULL;
}

esp_err_t bno08x_service(void)
{
    if (!s_state.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    bno08x_lock();
    while (bno08x_hal_data_pending()) {
        service_pending_locked();
    }
    restore_after_reset_locked();
    bno08x_unlock();
    return ESP_OK;
}

bool bno08x_wait_for_data(TickType_t timeout)
{
    return s_state.initialized && bno08x_hal_wait_for_data(timeout);
}

/* ---- lifecycle ---- */

static bool pin_ok(gpio_num_t pin)
{
    return pin != GPIO_NUM_NC && GPIO_IS_VALID_GPIO(pin);
}

esp_err_t bno08x_init(const bno08x_config_t *config, bno08x_sensor_cb_t sensor_cb,
                      bno08x_event_cb_t event_cb, void *cb_arg)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config is NULL");
    ESP_RETURN_ON_FALSE(pin_ok(config->pin_cs) && GPIO_IS_VALID_OUTPUT_GPIO(config->pin_cs),
                        ESP_ERR_INVALID_ARG, TAG, "pin_cs is required");
    ESP_RETURN_ON_FALSE(pin_ok(config->pin_hintn), ESP_ERR_INVALID_ARG, TAG, "pin_hintn is required");
    ESP_RETURN_ON_FALSE(config->pin_rst == GPIO_NUM_NC || GPIO_IS_VALID_OUTPUT_GPIO(config->pin_rst),
                        ESP_ERR_INVALID_ARG, TAG, "pin_rst is not an output-capable GPIO");
    ESP_RETURN_ON_FALSE(config->pin_wake == GPIO_NUM_NC || GPIO_IS_VALID_OUTPUT_GPIO(config->pin_wake),
                        ESP_ERR_INVALID_ARG, TAG, "pin_wake is not an output-capable GPIO");
    ESP_RETURN_ON_FALSE(!config->init_bus ||
                            (pin_ok(config->pin_sclk) && pin_ok(config->pin_mosi) && pin_ok(config->pin_miso)),
                        ESP_ERR_INVALID_ARG, TAG, "init_bus needs pin_sclk, pin_mosi and pin_miso");

    bno08x_lock();
    if (s_state.initialized) {
        bno08x_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    memset(&s_state, 0, sizeof(s_state));
    s_state.sensor_cb = sensor_cb;
    s_state.event_cb = event_cb;
    s_state.cb_arg = cb_arg;

    if (config->pin_wake == GPIO_NUM_NC) {
        ESP_LOGW(TAG, "No WAKE pin: commands wait for the hub to raise H_INTN on its own");
    }

    esp_err_t err = bno08x_hal_init(config);
    if (err != ESP_OK) {
        bno08x_unlock();
        return err;
    }

    sh2_ProductIds_t ids = {0};
    int rc = SH2_ERR;
    bool resumed = false;
    if (config->resume) {
        /* Take over the hub as it was left (asleep, after a host deep
         * sleep), and wake it, if it answers; otherwise reset it below. */
        bno08x_hal_set_open_without_reset(true);
        rc = sh2_openNoReset(bno08x_hal_get(), on_async_event, NULL);
        bno08x_hal_set_open_without_reset(false);
        if (rc == SH2_OK) {
            sh2_setSensorCallback(on_sensor_event, NULL);
            rc = sh2_getProdIds(&ids);
            if (rc == SH2_OK && ids.numEntries != 0) {
                rc = sh2_devOn();
                resumed = (rc == SH2_OK);
            }
            if (!resumed) {
                ESP_LOGW(TAG, "Sensor hub did not answer without a reset (%d); resetting it", rc);
                sh2_close();
            }
        }
    }

    if (!resumed) {
        rc = sh2_open(bno08x_hal_get(), on_async_event, NULL);
        if (rc != SH2_OK) {
            ESP_LOGE(TAG, "Sensor hub did not respond after reset (%d)", rc);
            bno08x_hal_deinit();
            bno08x_unlock();
            return ESP_ERR_TIMEOUT;
        }
        sh2_setSensorCallback(on_sensor_event, NULL);
    }

    /* sh2_open() succeeds even if the hub never announced itself, so prove
     * the link works with a real request/response (a resumed hub already has). */
    if (!resumed) {
        memset(&ids, 0, sizeof(ids));
        rc = sh2_getProdIds(&ids);
    }
    if (rc != SH2_OK || ids.numEntries == 0) {
        ESP_LOGE(TAG, "Sensor hub is not answering requests (%d)", rc);
        sh2_close();
        bno08x_hal_deinit();
        bno08x_unlock();
        return ESP_ERR_TIMEOUT;
    }
    ESP_LOGI(TAG, "BNO08x part %" PRIu32 ", firmware %u.%u.%u build %" PRIu32 "%s", ids.entry[0].swPartNumber,
             ids.entry[0].swVersionMajor, ids.entry[0].swVersionMinor, ids.entry[0].swVersionPatch,
             ids.entry[0].swBuildNumber, resumed ? " (resumed without reset)" : "");

    if (config->service_task) {
        s_state.task_done = xSemaphoreCreateBinary();
        BaseType_t ok = (s_state.task_done != NULL) &&
                        xTaskCreatePinnedToCore(service_task, "bno08x", config->task_stack_size, NULL,
                                                config->task_priority, &s_state.task, config->task_core) == pdPASS;
        if (!ok) {
            if (s_state.task_done != NULL) {
                vSemaphoreDelete(s_state.task_done);
                s_state.task_done = NULL;
            }
            s_state.task = NULL;
            sh2_close();
            bno08x_hal_deinit();
            bno08x_unlock();
            return ESP_ERR_NO_MEM;
        }
        bno08x_hal_set_notify_task(s_state.task);
        xTaskNotifyGive(s_state.task); /* pick up anything already pending */
    }

    s_state.initialized = true;
    bno08x_unlock();
    return ESP_OK;
}

esp_err_t bno08x_deinit(void)
{
    /* Stop the task first, without the lock: it needs the lock to exit. */
    if (!s_state.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    stop_service_task();

    bno08x_lock();
    sh2_close();
    bno08x_hal_deinit();
    s_state.initialized = false;
    bno08x_unlock();
    return ESP_OK;
}

/* ---- requests ---- */

#define REQUIRE_INIT()                                  \
    do {                                                \
        if (!s_state.initialized || bno08x_hal_is_parked()) { \
            return ESP_ERR_INVALID_STATE;               \
        }                                               \
    } while (0)

esp_err_t bno08x_get_product_ids(sh2_ProductIds_t *ids)
{
    ESP_RETURN_ON_FALSE(ids != NULL, ESP_ERR_INVALID_ARG, TAG, "ids is NULL");
    REQUIRE_INIT();
    bno08x_lock();
    int rc = sh2_getProdIds(ids);
    bno08x_unlock();
    return bno08x_err_from_sh2(rc);
}

static esp_err_t set_config_locked(sh2_SensorId_t sensor, const sh2_SensorConfig_t *config)
{
    int rc = sh2_setSensorConfig(sensor, config);
    if (rc == SH2_OK && sensor < 64) {
        if (config->reportInterval_us != 0) {
            s_state.configs[sensor] = *config;
            s_state.enabled_mask |= sensor_bit(sensor);
        } else {
            s_state.enabled_mask &= ~sensor_bit(sensor);
        }
    }
    return bno08x_err_from_sh2(rc);
}

esp_err_t bno08x_set_sensor_config(sh2_SensorId_t sensor, const sh2_SensorConfig_t *config)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config is NULL");
    REQUIRE_INIT();
    bno08x_lock();
    esp_err_t err = set_config_locked(sensor, config);
    bno08x_unlock();
    return err;
}

esp_err_t bno08x_enable_sensor(sh2_SensorId_t sensor, uint32_t interval_us)
{
    sh2_SensorConfig_t config = {.reportInterval_us = interval_us};
    return bno08x_set_sensor_config(sensor, &config);
}

esp_err_t bno08x_disable_sensor(sh2_SensorId_t sensor)
{
    sh2_SensorConfig_t config = {0};
    return bno08x_set_sensor_config(sensor, &config);
}

static esp_err_t disable_all_locked(sh2_SensorId_t except)
{
    esp_err_t first_err = ESP_OK;
    const sh2_SensorConfig_t off = {0};
    for (int id = 1; id <= SH2_MAX_SENSOR_ID && id < 64; id++) {
        if (id != except && (s_state.enabled_mask & sensor_bit((sh2_SensorId_t)id))) {
            esp_err_t err = set_config_locked((sh2_SensorId_t)id, &off);
            if (err != ESP_OK && first_err == ESP_OK) {
                first_err = err;
            }
        }
    }
    return first_err;
}

esp_err_t bno08x_disable_all_sensors(void)
{
    REQUIRE_INIT();
    bno08x_lock();
    esp_err_t err = disable_all_locked(0);
    bno08x_unlock();
    return err;
}

/* ---- calibration ---- */

esp_err_t bno08x_set_cal_config(uint8_t sensors)
{
    REQUIRE_INIT();
    bno08x_lock();
    int rc = sh2_setCalConfig(sensors);
    if (rc == SH2_OK) {
        s_state.cal_config = sensors;
        s_state.cal_config_set = true;
    }
    bno08x_unlock();
    return bno08x_err_from_sh2(rc);
}

esp_err_t bno08x_set_dcd_autosave(bool enabled)
{
    REQUIRE_INIT();
    bno08x_lock();
    int rc = sh2_setDcdAutoSave(enabled);
    if (rc == SH2_OK) {
        s_state.dcd_autosave = enabled;
        s_state.dcd_autosave_set = true;
    }
    bno08x_unlock();
    return bno08x_err_from_sh2(rc);
}

esp_err_t bno08x_save_dcd(void)
{
    REQUIRE_INIT();
    bno08x_lock();
    int rc = sh2_saveDcdNow();
    bno08x_unlock();
    return bno08x_err_from_sh2(rc);
}

/* ---- power ---- */

/* Service the hub until `done` or the timeout. Lock held. */
static void service_for(TickType_t timeout, bool (*done)(void))
{
    const TickType_t start = xTaskGetTickCount();
    while (!done()) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= timeout) {
            return;
        }
        if (bno08x_hal_wait_for_data(timeout - elapsed)) {
            service_pending_locked();
        }
    }
}

static bool stability_reported(void)
{
    return s_state.stability_seen;
}

esp_err_t bno08x_sleep_until_motion(const bno08x_wake_config_t *wake)
{
    ESP_RETURN_ON_FALSE(wake != NULL && wake->sensor != 0 && wake->interval_us != 0, ESP_ERR_INVALID_ARG, TAG,
                        "wake sensor and interval are required");
    REQUIRE_INIT();
    bno08x_lock();

    esp_err_t err = ESP_OK;
    if (wake->disable_other_sensors) {
        err = disable_all_locked(wake->sensor);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Could not disable every sensor before sleep: %s", esp_err_to_name(err));
        }
    }

    /* Reports from before this point say nothing about the new session. */
    service_pending_locked();
    s_state.stability_seen = false;
    s_state.stability_flags = 0;

    /* The SH-2 manual: a wake-up sensor is only useful if it is also
     * always-on, i.e. keeps running while the hub sleeps. */
    /* The stability detector also reports at its interval while nothing
     * changes, and every report pulls H_INTN low: the host would wake again
     * at once. Report only changes (any change: sensitivity 0). */
    const bool on_change = (wake->sensor == SH2_STABILITY_DETECTOR);
    const sh2_SensorConfig_t config = {
        .changeSensitivityEnabled = on_change,
        .changeSensitivity = 0,
        .wakeupEnabled = true,
        .alwaysOnEnabled = true,
        .reportInterval_us = wake->interval_us,
        .sensorSpecific = wake->sensor_specific,
    };
    err = set_config_locked(wake->sensor, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not enable wake sensor 0x%02x: %s", wake->sensor, esp_err_to_name(err));
        bno08x_unlock();
        return err;
    }

    if (wake->sensor == SH2_STABILITY_DETECTOR && wake->stable_wait_ms != 0) {
        service_for(pdMS_TO_TICKS(wake->stable_wait_ms) + 1, stability_reported);
        if (s_state.stability_seen && (s_state.stability_flags & STABILITY_EXITED)) {
            /* Still moving: its next change would be "stable", not motion. */
            bno08x_unlock();
            return ESP_ERR_INVALID_STATE;
        }
    }

    s_state.wake_fired = false;
    s_state.wake_sensor = wake->sensor;
    int rc = sh2_devSleep();
    if (rc != SH2_OK) {
        s_state.wake_sensor = 0;
        bno08x_unlock();
        return bno08x_err_from_sh2(rc);
    }

    /* Drain whatever was already queued so H_INTN is high when the host goes
     * to sleep, stopping once the line has stayed quiet for a while. */
    const TickType_t start = xTaskGetTickCount();
    while (xTaskGetTickCount() - start < pdMS_TO_TICKS(SLEEP_DRAIN_MS) &&
           bno08x_hal_wait_for_data(pdMS_TO_TICKS(SLEEP_DRAIN_QUIET_MS) + 1)) {
        service_pending_locked();
    }
    s_state.wake_sensor = 0;

    if (s_state.wake_fired) {
        /* The wake event was consumed here, so H_INTN won't wake the host.
         * Report it instead, with the hub awake again. */
        sh2_devOn();
        bno08x_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    bno08x_unlock();
    return ESP_OK;
}

esp_err_t bno08x_wake(void)
{
    REQUIRE_INIT();
    bno08x_lock();
    int rc = sh2_devOn();
    bno08x_unlock();
    return bno08x_err_from_sh2(rc);
}

esp_err_t bno08x_hold_pins_for_deep_sleep(void)
{
    if (!s_state.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    /* The task must not touch SPI once the pins are repurposed. */
    stop_service_task();
    bno08x_lock();
    esp_err_t err = bno08x_hal_park_for_deep_sleep();
    bno08x_unlock();
    return err;
}

void bno08x_get_stats(bno08x_stats_t *stats)
{
    if (stats != NULL) {
        bno08x_hal_get_stats(stats);
        stats->hub_resets = s_state.hub_resets;
    }
}
