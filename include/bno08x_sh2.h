/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * ESP-IDF SPI driver for CEVA/Hillcrest BNO080/BNO085/BNO086 sensor hubs,
 * built on CEVA's official SH-2 library (vendored in sh2/).
 *
 * The SH-2 library keeps a single static session, so this component drives
 * one sensor hub per application.
 *
 * Threading: every sh2_*() call must be made between bno08x_lock() and
 * bno08x_unlock(). The bno08x_*() helpers below take the lock themselves.
 * Sensor and event callbacks run with the lock held, on whichever task is
 * servicing the hub at the time; they must return quickly and must not call
 * sh2_*() operations (CEVA's library does not support nested operations).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CEVA's headers have no C++ linkage guards of their own; without these,
 * direct sh2_*() calls from C++ would not link. */
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"

/** The BNO08x datasheet limits SCLK to 3 MHz. */
#define BNO08X_SPI_MAX_CLOCK_HZ (3 * 1000 * 1000)

/** Largest single SHTP transfer the HAL reads (CEVA's SH2_HAL_MAX_TRANSFER_IN). */
#define BNO08X_SPI_MAX_TRANSFER 1024

typedef struct {
    /** SPI host the hub is attached to, e.g. SPI2_HOST. */
    spi_host_device_t spi_host;

    /**
     * If true, bno08x_init() calls spi_bus_initialize() using pin_sclk,
     * pin_mosi and pin_miso, and bno08x_deinit() frees the bus. If false, the
     * application has already initialized the bus; its max_transfer_sz must
     * be 0 (the default) or at least BNO08X_SPI_MAX_TRANSFER.
     */
    bool init_bus;

    /**
     * SPI bus pins. Required when init_bus is true. When the application
     * owns the bus they are optional (GPIO_NUM_NC) and are used only by
     * bno08x_hold_pins_for_deep_sleep() to park the lines.
     */
    gpio_num_t pin_sclk;
    gpio_num_t pin_mosi;
    gpio_num_t pin_miso;

    /** Chip select (H_CSN). Required. Driven as a GPIO by this component. */
    gpio_num_t pin_cs;

    /** Host interrupt (H_INTN), active low. Required. */
    gpio_num_t pin_hintn;

    /**
     * Reset (NRST), active low. Strongly recommended. Without it the hub is
     * reset by a soft-reset command, which only works if it is responsive.
     */
    gpio_num_t pin_rst;

    /**
     * PS0/WAKE. Strongly recommended. In SPI mode PS0 must be high at reset;
     * the component keeps it high except to wake the hub before a write.
     * Without it, writes wait for the hub to raise H_INTN on its own (when it
     * next has data), so commands can be slow or time out while the hub is
     * idle or asleep. Tie PS0 high if this is GPIO_NUM_NC.
     */
    gpio_num_t pin_wake;

    /** SCLK frequency in Hz. 0 selects BNO08X_SPI_MAX_CLOCK_HZ. */
    int clock_hz;

    /**
     * If true, a task services the hub whenever it raises H_INTN, delivering
     * reports to the callbacks with no application polling. If false, the
     * application must call bno08x_service() regularly.
     */
    bool service_task;
    UBaseType_t task_priority;   /**< Service task priority. */
    uint32_t task_stack_size;    /**< Service task stack, bytes. */
    BaseType_t task_core;        /**< Core to pin to, or tskNO_AFFINITY. */

    /** Longest to wait for the hub's first H_INTN after reset, ms. */
    uint32_t reset_timeout_ms;

    /**
     * Longest a write waits for the hub to raise H_INTN (after asserting
     * WAKE, if fitted), ms. On timeout the command fails with SH2_ERR_TIMEOUT.
     */
    uint32_t write_timeout_ms;

    /**
     * If true, bno08x_init() first tries to take over the hub as it was left,
     * without resetting it: typically after an ESP deep sleep that followed
     * bno08x_sleep_until_motion(), where a reset (and the hub's reboot) is
     * most of the start-up time. The hub must answer a product ID request;
     * then it is taken out of its sleep state (bno08x_wake()). If it does not
     * answer, init resets it as usual. On a resumed session the hub keeps the
     * sensors and settings it had (including the wake sensor), and no
     * SH2_RESET event is reported; the component's own record of enabled
     * sensors starts empty, so settings made before the deep sleep are not
     * restored after a later hub reset unless they are made again.
     */
    bool resume;
} bno08x_config_t;

/** Defaults for everything except the host and pins. */
#define BNO08X_CONFIG_DEFAULT()           \
    {                                     \
        .spi_host = SPI2_HOST,            \
        .init_bus = true,                 \
        .pin_sclk = GPIO_NUM_NC,          \
        .pin_mosi = GPIO_NUM_NC,          \
        .pin_miso = GPIO_NUM_NC,          \
        .pin_cs = GPIO_NUM_NC,            \
        .pin_hintn = GPIO_NUM_NC,         \
        .pin_rst = GPIO_NUM_NC,           \
        .pin_wake = GPIO_NUM_NC,          \
        .clock_hz = 0,                    \
        .service_task = true,             \
        .task_priority = 10,              \
        .task_stack_size = 4096,          \
        .task_core = tskNO_AFFINITY,      \
        .reset_timeout_ms = 1000,         \
        .write_timeout_ms = 100,          \
    }

/**
 * Called for every sensor report, already decoded. `value->sensorId` says
 * which sensor it came from. Runs with the hub lock held.
 */
typedef void (*bno08x_sensor_cb_t)(const sh2_SensorValue_t *value, void *arg);

/**
 * Called for asynchronous hub events. SH2_RESET means the hub has reset (at
 * start-up, by request, or on its own) and forgot every setting. Settings
 * made through this component (bno08x_enable_sensor(),
 * bno08x_set_sensor_config(), bno08x_set_cal_config(),
 * bno08x_set_dcd_autosave()) are sent again automatically by the service
 * task, or by the next bno08x_service() call; settings made with direct
 * sh2_*() calls are the application's to restore. Runs with the hub lock
 * held, so it must not make sh2_*() requests itself.
 */
typedef void (*bno08x_event_cb_t)(const sh2_AsyncEvent_t *event, void *arg);

/**
 * Configure the pins and SPI device, hard-reset the hub (or, with
 * config->resume, take it over without a reset if it answers), and open the
 * SH-2 session. Releases any deep-sleep holds left on the hub's pins by
 * bno08x_hold_pins_for_deep_sleep(). Returns ESP_ERR_TIMEOUT if the hub does
 * not answer, ESP_ERR_INVALID_STATE if already initialized.
 */
esp_err_t bno08x_init(const bno08x_config_t *config, bno08x_sensor_cb_t sensor_cb,
                      bno08x_event_cb_t event_cb, void *cb_arg);

/** Close the session, hold the hub in reset (if RST is fitted), free everything. */
esp_err_t bno08x_deinit(void);

/** Take the hub lock (recursive). Required around any direct sh2_*() call. */
void bno08x_lock(void);

/** Release the hub lock. */
void bno08x_unlock(void);

/**
 * Process every pending transfer from the hub, dispatching callbacks. Needed
 * only when service_task is false; harmless otherwise.
 */
esp_err_t bno08x_service(void);

/**
 * Block until the hub has data (H_INTN low) or the timeout passes. For
 * applications without the service task. Returns true if data is pending.
 */
bool bno08x_wait_for_data(TickType_t timeout);

/** Map an SH-2 status code (SH2_OK, SH2_ERR_*) to an esp_err_t. */
esp_err_t bno08x_err_from_sh2(int sh2_status);

/** Read the hub's product IDs (part number, firmware version). */
esp_err_t bno08x_get_product_ids(sh2_ProductIds_t *ids);

/**
 * Enable a sensor with periodic reports every interval_us microseconds
 * (no batching, no wake-up). Use bno08x_set_sensor_config() for anything else.
 */
esp_err_t bno08x_enable_sensor(sh2_SensorId_t sensor, uint32_t interval_us);

/** Configure a sensor with a full SH-2 sensor configuration. */
esp_err_t bno08x_set_sensor_config(sh2_SensorId_t sensor, const sh2_SensorConfig_t *config);

/** Disable a sensor (report interval 0). */
esp_err_t bno08x_disable_sensor(sh2_SensorId_t sensor);

/**
 * Disable every sensor enabled through this component (via
 * bno08x_enable_sensor / bno08x_set_sensor_config). Sensors enabled by
 * direct sh2_setSensorConfig() calls are not tracked.
 */
esp_err_t bno08x_disable_all_sensors(void);

/**
 * Choose which sensors the hub calibrates while running (motion engine
 * dynamic calibration): an OR of SH2_CAL_ACCEL, SH2_CAL_GYRO, SH2_CAL_MAG and
 * SH2_CAL_PLANAR, or 0 for none. Restored after a hub reset.
 */
esp_err_t bno08x_set_cal_config(uint8_t sensors);

/**
 * Enable or disable the hub's periodic saving of dynamic calibration data
 * (DCD) to its flash. Restored after a hub reset.
 */
esp_err_t bno08x_set_dcd_autosave(bool enabled);

/** Save the current dynamic calibration data (DCD) to the hub's flash now. */
esp_err_t bno08x_save_dcd(void);

/** Options for bno08x_sleep_until_motion(). */
typedef struct {
    /**
     * Sensor that wakes the host, e.g. SH2_STABILITY_DETECTOR,
     * SH2_SIGNIFICANT_MOTION, SH2_TAP_DETECTOR, SH2_STEP_DETECTOR, or
     * SH2_PICKUP_DETECTOR (not supported by every BNO08x part or firmware).
     */
    sh2_SensorId_t sensor;

    /** Report interval for the wake sensor, µs (e.g. 100000). */
    uint32_t interval_us;

    /** Sensor-specific configuration word (see the SH-2 Reference Manual). */
    uint32_t sensor_specific;

    /**
     * For SH2_STABILITY_DETECTOR only: how long to wait for the detector's
     * first report, ms. The detector wakes the host when it next changes
     * state, so if the device is moving when sleep starts, the next change
     * is "stable", not motion. If the first report says the device is still
     * moving, sleep is refused with ESP_ERR_INVALID_STATE. If no report
     * arrives in time, sleep goes ahead, and a first report that comes later
     * wakes the host at once. On a BNO085 lying still it comes 0.5 to over
     * 2.5 s after the detector is enabled, so allow several seconds (e.g.
     * 5000); the wait ends as soon as it arrives. 0 skips the wait.
     */
    uint32_t stable_wait_ms;

    /** If true, disable every tracked sensor except the wake sensor first. */
    bool disable_other_sensors;
} bno08x_wake_config_t;

/**
 * Put the hub into its low-power sleep state with one sensor left running
 * as a wake-up source (wake-up + always-on). When the sensor fires, the hub
 * raises H_INTN; arm H_INTN (active low) as the host's wake source, e.g. with
 * esp_sleep_enable_ext0_wakeup(pin_hintn, 0). Call bno08x_wake() (or simply
 * re-run bno08x_init(), which resets the hub unless config->resume is set)
 * to resume normal operation.
 */
esp_err_t bno08x_sleep_until_motion(const bno08x_wake_config_t *wake);

/** Leave the hub's sleep state (SH-2 "on" command). */
esp_err_t bno08x_wake(void);

/**
 * Park the hub's pins for ESP deep sleep: CS, RST and WAKE held high, SCLK
 * and MOSI driven high (SPI mode 3 idle), MISO pulled up, and the H_INTN
 * interrupt disabled. The pad holds survive deep sleep; bno08x_init()
 * releases them on the next boot. Call after bno08x_sleep_until_motion() and
 * just before esp_deep_sleep_start(). No further hub access is possible
 * until bno08x_deinit() + bno08x_init(). Do not call it while holding
 * bno08x_lock(): it waits for the service task to exit. If other devices
 * share the SPI bus, they cannot be used after this either.
 */
esp_err_t bno08x_hold_pins_for_deep_sleep(void);

/**
 * Release the deep-sleep pad holds that bno08x_hold_pins_for_deep_sleep()
 * left on the pins in `config`. bno08x_init() does this itself; call it
 * directly only if the application initializes the SPI bus before
 * bno08x_init(), because held pads ignore spi_bus_initialize().
 */
void bno08x_release_pin_holds(const bno08x_config_t *config);

/** Diagnostic counters kept by the SPI HAL. */
typedef struct {
    uint32_t transfers;          /**< SPI transactions with the hub. */
    uint32_t wake_timeouts;      /**< Writes abandoned waiting for H_INTN. */
    uint32_t spi_errors;         /**< SPI driver errors. */
    uint32_t invalid_headers;    /**< Transfers whose header read as 0xFFFF (hub absent?). */
    uint32_t hub_resets;         /**< Hub resets reported, including the one at start-up (none if resumed). */
} bno08x_stats_t;

/** Read the HAL's diagnostic counters. */
void bno08x_get_stats(bno08x_stats_t *stats);

#ifdef __cplusplus
}
#endif
