/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host tests for esp-bno08x-sh2: the component and CEVA's SH-2 library,
 * unmodified, against a simulated BNO08x (fakes/fake_hub.c) on fake GPIO,
 * SPI and FreeRTOS (fakes/fake_idf.c) with a simulated clock.
 *
 * After every test the runner also checks that the component lock is free,
 * nothing is leaked, the component was de-initialized, and the hub saw no
 * breach of its SPI rules.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bno08x_sh2.h"
#include "fake_hub.h"
#include "fake_idf.h"

#ifndef TEST_OP_TIMEOUT_MS
#error "TEST_OP_TIMEOUT_MS must match the component's CONFIG_BNO08X_SH2_OP_TIMEOUT_MS"
#endif

/* ---- a minimal test framework ---- */

static int s_checks;
static int s_failures;
static int s_test_failures;
static const char *s_test;

static void check(bool ok, const char *text, const char *file, int line)
{
    s_checks++;
    if (!ok) {
        s_failures++;
        s_test_failures++;
        printf("  FAIL %s:%d [%s]: %s\n", file, line, s_test, text);
    }
}

static void check_eq(long long actual, long long expected, const char *actual_text, const char *expected_text,
                     const char *file, int line)
{
    s_checks++;
    if (actual != expected) {
        s_failures++;
        s_test_failures++;
        printf("  FAIL %s:%d [%s]: %s == %s (got %lld, expected %lld)\n", file, line, s_test, actual_text,
               expected_text, actual, expected);
    }
}

static void check_err(esp_err_t actual, esp_err_t expected, const char *actual_text, const char *file, int line)
{
    s_checks++;
    if (actual != expected) {
        s_failures++;
        s_test_failures++;
        printf("  FAIL %s:%d [%s]: %s returned %s, expected %s\n", file, line, s_test, actual_text,
               esp_err_to_name(actual), esp_err_to_name(expected));
    }
}

#define CHECK(cond) check((cond), #cond, __FILE__, __LINE__)
#define CHECK_EQ(actual, expected) \
    check_eq((long long)(actual), (long long)(expected), #actual, #expected, __FILE__, __LINE__)
#define CHECK_ERR(call, expected) check_err((call), (expected), #call, __FILE__, __LINE__)
#define CHECK_NEAR(actual, expected, tolerance) \
    check(fabs((double)(actual) - (double)(expected)) <= (tolerance), #actual " ~= " #expected, __FILE__, __LINE__)
#define CHECK_BETWEEN(actual, low, high) \
    check((actual) >= (low) && (actual) <= (high), #actual " in [" #low ", " #high "]", __FILE__, __LINE__)

/* ---- fixtures ---- */

#define PIN_SCLK 4
#define PIN_MISO 5
#define PIN_MOSI 6
#define PIN_CS 10
#define PIN_WAKE 12
#define PIN_RST 13
#define PIN_HINTN 14

#define MS 1000u /* microseconds per millisecond */

/* What the callbacks saw. */
typedef struct {
    int reports[64];
    sh2_SensorValue_t last[64];
    TaskHandle_t report_task; /* task that delivered the last report */
    int lock_depth_in_callback;
    int resets;
    int feature_responses;
    sh2_SensorConfigResp_t last_feature;
} recorder_t;

static recorder_t g_rec;

static void on_sensor(const sh2_SensorValue_t *value, void *arg)
{
    recorder_t *r = arg;
    r->reports[value->sensorId & 63]++;
    r->last[value->sensorId & 63] = *value;
    r->report_task = xTaskGetCurrentTaskHandle();
    r->lock_depth_in_callback = fake_lock_depth();
}

static void on_event(const sh2_AsyncEvent_t *event, void *arg)
{
    recorder_t *r = arg;
    if (event->eventId == SH2_RESET) {
        r->resets++;
    } else if (event->eventId == SH2_GET_FEATURE_RESP) {
        r->feature_responses++;
        r->last_feature = event->sh2SensorConfigResp;
    }
}

static bno08x_config_t test_config(void)
{
    bno08x_config_t c = BNO08X_CONFIG_DEFAULT();
    c.pin_sclk = PIN_SCLK;
    c.pin_mosi = PIN_MOSI;
    c.pin_miso = PIN_MISO;
    c.pin_cs = PIN_CS;
    c.pin_hintn = PIN_HINTN;
    c.pin_rst = PIN_RST;
    c.pin_wake = PIN_WAKE;
    c.service_task = false;
    return c;
}

static void attach_hub(const bno08x_config_t *c)
{
    fake_hub_attach(c->pin_cs, c->pin_hintn, c->pin_rst, c->pin_wake);
}

static esp_err_t init(const bno08x_config_t *c)
{
    return bno08x_init(c, on_sensor, on_event, &g_rec);
}

/* Let the hub send whatever it has, and read it. */
static void settle(void)
{
    for (int i = 0; i < 10; i++) {
        fake_advance_ms(1);
        bno08x_service();
    }
}

/* Let the service task read whatever the hub has. */
static void settle_task(void)
{
    for (int i = 0; i < 10; i++) {
        fake_advance_ms(1);
        fake_run_tasks();
    }
}

static void start(const bno08x_config_t *c)
{
    attach_hub(c);
    CHECK_ERR(init(c), ESP_OK);
    if (c->service_task) {
        settle_task();
    } else {
        settle();
    }
}

static bno08x_stats_t stats(void)
{
    bno08x_stats_t s;
    bno08x_get_stats(&s);
    return s;
}

static const sh2_SensorConfig_t k_classifier_config = {
    .changeSensitivityEnabled = true,
    .changeSensitivityRelative = true,
    .changeSensitivity = 5,
    .reportInterval_us = 200000,
    .sensorSpecific = 7,
};

/* ---- tests: basics ---- */

static void test_err_from_sh2(void)
{
    CHECK_ERR(bno08x_err_from_sh2(SH2_OK), ESP_OK);
    CHECK_ERR(bno08x_err_from_sh2(SH2_ERR_BAD_PARAM), ESP_ERR_INVALID_ARG);
    CHECK_ERR(bno08x_err_from_sh2(SH2_ERR_OP_IN_PROGRESS), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_err_from_sh2(SH2_ERR_TIMEOUT), ESP_ERR_TIMEOUT);
    CHECK_ERR(bno08x_err_from_sh2(SH2_ERR_IO), ESP_FAIL);
    CHECK_ERR(bno08x_err_from_sh2(SH2_ERR_HUB), ESP_FAIL);
    CHECK_ERR(bno08x_err_from_sh2(SH2_ERR), ESP_FAIL);
    CHECK_ERR(bno08x_err_from_sh2(-99), ESP_FAIL);
}

static void test_init_rejects_bad_config(void)
{
    const bno08x_config_t good = test_config();
    attach_hub(&good);
    bno08x_config_t c;

    CHECK_ERR(bno08x_init(NULL, on_sensor, on_event, &g_rec), ESP_ERR_INVALID_ARG);
    c = good;
    c.pin_cs = GPIO_NUM_NC;
    CHECK_ERR(init(&c), ESP_ERR_INVALID_ARG);
    c = good;
    c.pin_cs = (gpio_num_t)36; /* input-only */
    CHECK_ERR(init(&c), ESP_ERR_INVALID_ARG);
    c = good;
    c.pin_hintn = GPIO_NUM_NC;
    CHECK_ERR(init(&c), ESP_ERR_INVALID_ARG);
    c = good;
    c.pin_rst = (gpio_num_t)35;
    CHECK_ERR(init(&c), ESP_ERR_INVALID_ARG);
    c = good;
    c.pin_wake = (gpio_num_t)39;
    CHECK_ERR(init(&c), ESP_ERR_INVALID_ARG);
    c = good;
    c.pin_sclk = GPIO_NUM_NC; /* init_bus needs all three bus pins */
    CHECK_ERR(init(&c), ESP_ERR_INVALID_ARG);

    /* Nothing was touched. */
    CHECK(!fake_spi_bus_initialized(SPI2_HOST));
    CHECK_EQ(fake_hub()->pin_resets, 0);
}

static void test_api_requires_init(void)
{
    sh2_ProductIds_t ids;
    const bno08x_wake_config_t wake = {.sensor = SH2_STABILITY_DETECTOR, .interval_us = 100000};

    CHECK_ERR(bno08x_get_product_ids(NULL), ESP_ERR_INVALID_ARG);
    CHECK_ERR(bno08x_get_product_ids(&ids), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_set_sensor_config(SH2_GAME_ROTATION_VECTOR, NULL), ESP_ERR_INVALID_ARG);
    CHECK_ERR(bno08x_disable_sensor(SH2_GAME_ROTATION_VECTOR), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_disable_all_sensors(), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_set_cal_config(0), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_set_dcd_autosave(false), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_save_dcd(), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_wake(), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_sleep_until_motion(NULL), ESP_ERR_INVALID_ARG);
    CHECK_ERR(bno08x_sleep_until_motion(&wake), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_hold_pins_for_deep_sleep(), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_service(), ESP_ERR_INVALID_STATE);
    CHECK(!bno08x_wait_for_data(10));
    CHECK_EQ(fake_now_us(), 0); /* and it didn't wait */
    bno08x_get_stats(NULL);     /* must not crash */
}

/* ---- tests: start-up ---- */

static void test_init_resets_hub_and_reads_product_ids(void)
{
    const bno08x_config_t c = test_config();
    attach_hub(&c);
    CHECK_ERR(init(&c), ESP_OK);

    CHECK(fake_now_us() < 100 * MS);
    CHECK_EQ(fake_hub()->pin_resets, 1);
    CHECK_EQ(fake_hub()->boots, 1);
    CHECK_EQ(g_rec.resets, 1);
    CHECK_EQ(stats().hub_resets, 1);
    CHECK(stats().transfers > 0);
    CHECK(fake_spi_bus_initialized(SPI2_HOST));
    CHECK_EQ(fake_spi_devices(), 1);
    CHECK(fake_gpio_is_output(PIN_CS) && fake_gpio_level(PIN_CS) == 1);
    CHECK(fake_gpio_is_output(PIN_RST) && fake_gpio_level(PIN_RST) == 1);
    CHECK(fake_gpio_is_output(PIN_WAKE) && fake_gpio_level(PIN_WAKE) == 1);
    CHECK(fake_gpio_has_pullup(PIN_HINTN));
    CHECK(fake_gpio_isr_added(PIN_HINTN));
    /* A report wakes the chip from light sleep, which only a level can do. */
    CHECK_EQ(fake_gpio_wakeup_type(PIN_HINTN), GPIO_INTR_LOW_LEVEL);
    CHECK(fake_sleep_gpio_wakeup_enabled());
    CHECK(fake_log_contains("BNO08x part 10004148, firmware 3.2.13 build 6"));

    sh2_ProductIds_t ids = {0};
    CHECK_ERR(bno08x_get_product_ids(&ids), ESP_OK);
    CHECK_EQ(ids.numEntries, 4);
    CHECK_EQ(ids.entry[0].swPartNumber, FAKE_HUB_PART_NUMBER);
    CHECK_EQ(ids.entry[0].swVersionMajor, 3);
    CHECK_EQ(ids.entry[0].swVersionMinor, 2);
    CHECK_EQ(ids.entry[0].swVersionPatch, 13);
    CHECK_EQ(ids.entry[0].swBuildNumber, 6);

    CHECK_ERR(init(&c), ESP_ERR_INVALID_STATE);

    CHECK_ERR(bno08x_deinit(), ESP_OK);
    CHECK_EQ(fake_gpio_level(PIN_RST), 0); /* the hub is held in reset */
    CHECK(!fake_spi_bus_initialized(SPI2_HOST));
    CHECK(!fake_gpio_isr_added(PIN_HINTN));
    CHECK_EQ(fake_gpio_wakeup_type(PIN_HINTN), GPIO_INTR_DISABLE);
}

static void test_init_fails_without_hub(void)
{
    const bno08x_config_t c = test_config();
    CHECK_ERR(init(&c), ESP_ERR_TIMEOUT);
    CHECK_BETWEEN(fake_now_us(), (uint64_t)c.reset_timeout_ms * MS, (uint64_t)(c.reset_timeout_ms + 50) * MS);
    CHECK(fake_log_contains("No H_INTN"));
    CHECK(!fake_spi_bus_initialized(SPI2_HOST));
    CHECK(!fake_gpio_isr_added(PIN_HINTN));

    /* Everything was released, so a later attempt can succeed. */
    attach_hub(&c);
    CHECK_ERR(init(&c), ESP_OK);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_init_fails_when_hub_ignores_requests(void)
{
    const bno08x_config_t c = test_config();
    attach_hub(&c);
    fake_hub_set_silent(true);
    CHECK_ERR(init(&c), ESP_ERR_TIMEOUT);
    /* The SH-2 library's own wait is bounded (sh2/UPSTREAM.md). */
    CHECK_BETWEEN(fake_now_us(), (uint64_t)TEST_OP_TIMEOUT_MS * MS, (uint64_t)(TEST_OP_TIMEOUT_MS + 200) * MS);
    CHECK(fake_log_contains("not answering requests"));
    CHECK(!fake_spi_bus_initialized(SPI2_HOST));
}

static void test_init_on_application_bus(void)
{
    bno08x_config_t c = test_config();
    c.init_bus = false;
    attach_hub(&c);
    CHECK_ERR(init(&c), ESP_ERR_INVALID_STATE); /* the application hasn't set the bus up */
    CHECK(fake_log_contains("spi_bus_add_device failed"));

    const spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCLK, .mosi_io_num = PIN_MOSI, .miso_io_num = PIN_MISO,
        .quadwp_io_num = -1,     .quadhd_io_num = -1,
    };
    CHECK_ERR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO), ESP_OK);
    CHECK_ERR(init(&c), ESP_OK);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
    CHECK(fake_spi_bus_initialized(SPI2_HOST)); /* still the application's */
    CHECK_ERR(spi_bus_free(SPI2_HOST), ESP_OK);
}

static void test_init_soft_reset_without_rst_pin(void)
{
    bno08x_config_t c = test_config();
    c.pin_rst = GPIO_NUM_NC;
    attach_hub(&c);
    fake_advance_ms(100); /* the hub has powered up before the host starts */
    CHECK_ERR(init(&c), ESP_OK);
    CHECK_EQ(fake_hub()->soft_resets, 1);
    CHECK_EQ(fake_hub()->pin_resets, 0);
    CHECK_EQ(fake_hub()->boots, 2);
    CHECK_EQ(g_rec.resets, 1);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_task_create_failure_releases_everything(void)
{
    bno08x_config_t c = test_config();
    c.service_task = true;
    attach_hub(&c);
    fake_fail_next_task_create();
    CHECK_ERR(init(&c), ESP_ERR_NO_MEM);
    CHECK(!fake_spi_bus_initialized(SPI2_HOST));
    CHECK_ERR(init(&c), ESP_OK);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- tests: sensors ---- */

static void test_enable_and_disable_sensors(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    const fake_hub_state_t *hub = fake_hub();

    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_EQ(hub->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_EQ(hub->features[SH2_GAME_ROTATION_VECTOR].flags, 0);

    CHECK_ERR(bno08x_set_sensor_config(SH2_STABILITY_CLASSIFIER, &k_classifier_config), ESP_OK);
    const fake_hub_feature_t *f = &hub->features[SH2_STABILITY_CLASSIFIER];
    CHECK_EQ(f->flags, FAKE_FEAT_CHANGE_SENSITIVITY_ENABLED | FAKE_FEAT_CHANGE_SENSITIVITY_RELATIVE);
    CHECK_EQ(f->change_sensitivity, 5);
    CHECK_EQ(f->interval_us, 200000);
    CHECK_EQ(f->sensor_specific, 7);

    /* The hub answers each Set Feature with a Get Feature Response. */
    settle();
    CHECK_EQ(g_rec.feature_responses, 2);
    CHECK_EQ(g_rec.last_feature.sensorId, SH2_STABILITY_CLASSIFIER);
    CHECK_EQ(g_rec.last_feature.sensorConfig.reportInterval_us, 200000);

    CHECK_ERR(bno08x_disable_sensor(SH2_GAME_ROTATION_VECTOR), ESP_OK);
    CHECK_EQ(hub->features[SH2_GAME_ROTATION_VECTOR].interval_us, 0);

    /* Only sensors still enabled are turned off. */
    CHECK_ERR(bno08x_disable_all_sensors(), ESP_OK);
    CHECK_EQ(hub->features[SH2_STABILITY_CLASSIFIER].interval_us, 0);
    CHECK_EQ(hub->set_feature_count[SH2_GAME_ROTATION_VECTOR], 2);
    CHECK_EQ(hub->set_feature_count[SH2_STABILITY_CLASSIFIER], 2);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_back_to_back_writes_lose_nothing(void)
{
    /* Each write can arrive while the hub is sending its answer to the last
     * one; the HAL keeps that answer and the SH-2 library reads it before
     * retrying the next write. */
    const bno08x_config_t c = test_config();
    start(&c);
    const sh2_SensorId_t sensors[] = {SH2_GAME_ROTATION_VECTOR, SH2_LINEAR_ACCELERATION, SH2_GYROSCOPE_CALIBRATED,
                                      SH2_ACCELEROMETER};
    for (size_t i = 0; i < sizeof(sensors) / sizeof(sensors[0]); i++) {
        CHECK_ERR(bno08x_enable_sensor(sensors[i], 10000), ESP_OK);
    }
    settle();
    for (size_t i = 0; i < sizeof(sensors) / sizeof(sensors[0]); i++) {
        CHECK_EQ(fake_hub()->set_feature_count[sensors[i]], 1);
        CHECK_EQ(fake_hub()->features[sensors[i]].interval_us, 10000);
    }
    CHECK_EQ(g_rec.feature_responses, 4);
    CHECK_EQ(stats().wake_timeouts, 0);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_reports_are_decoded(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle();

    fake_hub_queue_game_rv(0x2000, 0, -0x1000, 0x4000, 1 * MS); /* Q14 */
    fake_hub_queue_stability(STABILITY_ENTERED, 2 * MS);
    settle(); /* one bno08x_service() reads what is ready; the hub raises H_INTN again for the rest */

    CHECK_EQ(g_rec.reports[SH2_GAME_ROTATION_VECTOR], 1);
    const sh2_RotationVector_t *q = &g_rec.last[SH2_GAME_ROTATION_VECTOR].un.gameRotationVector;
    CHECK_NEAR(q->i, 0.5, 1e-4);
    CHECK_NEAR(q->j, 0.0, 1e-4);
    CHECK_NEAR(q->k, -0.25, 1e-4);
    CHECK_NEAR(q->real, 1.0, 1e-4);
    CHECK_EQ(g_rec.last[SH2_GAME_ROTATION_VECTOR].status & 0x03, 3);
    CHECK_EQ(g_rec.reports[SH2_STABILITY_DETECTOR], 1);
    CHECK_EQ(g_rec.last[SH2_STABILITY_DETECTOR].un.stabilityDetector.stability, STABILITY_ENTERED);
    CHECK_EQ(g_rec.lock_depth_in_callback, 1); /* documented: callbacks run with the lock held */
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_packet_received_during_write_is_kept(void)
{
    /* SPI is full duplex: a report the hub clocks out while the host sends a
     * command must still be delivered. */
    const bno08x_config_t c = test_config();
    start(&c);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle();

    fake_hub_queue_game_rv(0, 0, 0, 0x4000, 0);
    fake_advance_ms(1); /* the report is waiting and H_INTN is asserted */
    const uint32_t transfers = stats().transfers;
    CHECK_ERR(bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, 10000), ESP_OK);
    CHECK_EQ(stats().transfers - transfers, 1); /* the report rode along with the command */
    CHECK_EQ(fake_hub()->features[SH2_LINEAR_ACCELERATION].interval_us, 10000);

    CHECK_ERR(bno08x_service(), ESP_OK);
    CHECK_EQ(g_rec.reports[SH2_GAME_ROTATION_VECTOR], 1);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_service_without_data_does_nothing(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    const uint32_t transfers = stats().transfers;
    const uint64_t t = fake_now_us();
    CHECK_ERR(bno08x_service(), ESP_OK);
    CHECK_EQ(stats().transfers, transfers);
    CHECK_EQ(fake_now_us(), t); /* didn't wait for an H_INTN that isn't coming */
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- tests: hub resets ---- */

static void test_hub_reset_restores_settings(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    const fake_hub_state_t *hub = fake_hub();
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_ERR(bno08x_set_sensor_config(SH2_STABILITY_CLASSIFIER, &k_classifier_config), ESP_OK);
    CHECK_ERR(bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, 10000), ESP_OK);
    CHECK_ERR(bno08x_disable_sensor(SH2_LINEAR_ACCELERATION), ESP_OK);
    CHECK_ERR(bno08x_set_cal_config(0), ESP_OK);
    CHECK_ERR(bno08x_set_dcd_autosave(false), ESP_OK);
    settle();
    const uint32_t linear_sets = hub->set_feature_count[SH2_LINEAR_ACCELERATION];

    fake_hub_reset_now(); /* e.g. a brown-out or the hub's watchdog */
    CHECK_EQ(hub->features[SH2_GAME_ROTATION_VECTOR].interval_us, 0);
    CHECK_EQ(hub->cal_config, FAKE_HUB_DEFAULT_CAL_CONFIG);
    CHECK(hub->dcd_autosave);

    fake_advance_ms(60);
    CHECK_ERR(bno08x_service(), ESP_OK);
    settle();

    CHECK_EQ(hub->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    const fake_hub_feature_t *f = &hub->features[SH2_STABILITY_CLASSIFIER];
    CHECK_EQ(f->flags, FAKE_FEAT_CHANGE_SENSITIVITY_ENABLED | FAKE_FEAT_CHANGE_SENSITIVITY_RELATIVE);
    CHECK_EQ(f->change_sensitivity, 5);
    CHECK_EQ(f->interval_us, 200000);
    CHECK_EQ(f->sensor_specific, 7);
    CHECK_EQ(hub->set_feature_count[SH2_LINEAR_ACCELERATION], linear_sets); /* disabled: not sent again */
    CHECK_EQ(hub->cal_config, 0);
    CHECK(!hub->dcd_autosave);
    CHECK_EQ(g_rec.resets, 2);
    CHECK_EQ(stats().hub_resets, 2);
    CHECK(fake_log_contains("Hub reset: restored 4 settings"));
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_reset_while_enabling_is_restored(void)
{
    /* The hub resets just as a sensor is enabled, losing the request. */
    const bno08x_config_t c = test_config();
    start(&c);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle();
    fake_hub_reset_on_next_set_feature();
    CHECK_ERR(bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, 10000), ESP_OK);
    CHECK_EQ(fake_hub()->features[SH2_LINEAR_ACCELERATION].interval_us, 0);

    fake_advance_ms(60);
    CHECK_ERR(bno08x_service(), ESP_OK);
    settle();
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_EQ(fake_hub()->features[SH2_LINEAR_ACCELERATION].interval_us, 10000);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_requested_reset_keeps_wake_high_while_booting(void)
{
    /* PS0/WAKE is also the hub's interface-select strap: after a reset it
     * must stay high until the hub's first H_INTN, even if the application
     * sends a command straight away. */
    const bno08x_config_t c = test_config();
    start(&c);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle();
    bno08x_lock();
    CHECK_EQ(sh2_devReset(), SH2_OK);
    bno08x_unlock();

    const uint64_t t = fake_now_us();
    CHECK_ERR(bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, 10000), ESP_OK); /* waits for the hub to boot */
    CHECK_BETWEEN(fake_now_us() - t, FAKE_HUB_BOOT_US - 1 * MS, FAKE_HUB_BOOT_US + 1 * MS);
    settle();
    CHECK_EQ(fake_hub()->soft_resets, 1);
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_EQ(fake_hub()->features[SH2_LINEAR_ACCELERATION].interval_us, 10000);
    CHECK_EQ(stats().hub_resets, 2);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_restore_failures_are_reported(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    CHECK_ERR(bno08x_set_cal_config(0), ESP_OK);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle();

    fake_hub_set_silent(true); /* the calibration command gets no answer */
    fake_hub_reset_now();
    fake_advance_ms(60);
    const uint64_t t = fake_now_us();
    settle();
    CHECK(fake_now_us() - t >= (uint64_t)TEST_OP_TIMEOUT_MS * MS);
    CHECK(fake_log_contains("Hub reset: 1 of 2 settings could not be restored"));
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- tests: calibration ---- */

static void test_calibration_helpers(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    const fake_hub_state_t *hub = fake_hub();
    CHECK_ERR(bno08x_set_cal_config(SH2_CAL_ACCEL | SH2_CAL_GYRO), ESP_OK);
    CHECK_EQ(hub->cal_config, SH2_CAL_ACCEL | SH2_CAL_GYRO);
    CHECK_ERR(bno08x_set_dcd_autosave(false), ESP_OK);
    CHECK(!hub->dcd_autosave);
    CHECK_ERR(bno08x_set_dcd_autosave(true), ESP_OK);
    CHECK(hub->dcd_autosave);
    CHECK_ERR(bno08x_save_dcd(), ESP_OK);
    CHECK_EQ(hub->dcd_saves, 1);

    fake_hub_set_silent(true);
    CHECK_ERR(bno08x_save_dcd(), ESP_ERR_TIMEOUT);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- tests: signalling ---- */

static void test_without_wake_pin_writes_wait_for_hub(void)
{
    bno08x_config_t c = test_config();
    c.pin_wake = GPIO_NUM_NC;
    start(&c);
    CHECK(fake_log_contains("No WAKE pin"));

    /* The hub is idle, so nothing raises H_INTN. */
    uint64_t t = fake_now_us();
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_ERR_TIMEOUT);
    CHECK_BETWEEN(fake_now_us() - t, (uint64_t)c.write_timeout_ms * MS, (uint64_t)(c.write_timeout_ms + 5) * MS);
    CHECK_EQ(stats().wake_timeouts, 1);
    CHECK_EQ(fake_hub()->set_feature_count[SH2_GAME_ROTATION_VECTOR], 0);

    /* The write goes out with the hub's next report. */
    fake_hub_queue_game_rv(0, 0, 0, 0x4000, 30 * MS);
    t = fake_now_us();
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_BETWEEN(fake_now_us() - t, 30 * MS, 31 * MS);
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_ERR(bno08x_service(), ESP_OK);
    CHECK_EQ(g_rec.reports[SH2_GAME_ROTATION_VECTOR], 1);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_spi_error_is_counted_and_recovers(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    sh2_ProductIds_t ids = {0};
    fake_spi_fail_next(1);
    CHECK_ERR(bno08x_get_product_ids(&ids), ESP_FAIL);
    CHECK_EQ(stats().spi_errors, 1);
    CHECK_ERR(bno08x_get_product_ids(&ids), ESP_OK);
    CHECK_EQ(ids.numEntries, 4);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_invalid_header_is_counted(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle();
    fake_hub_queue_game_rv(0, 0, 0, 0x4000, 0);
    fake_advance_ms(1);
    fake_hub_corrupt_next_transfer(); /* MISO reads 0xFF, as with no hub */
    CHECK_ERR(bno08x_service(), ESP_OK);
    settle();
    CHECK_EQ(stats().invalid_headers, 1);
    CHECK_EQ(g_rec.reports[SH2_GAME_ROTATION_VECTOR], 1); /* read on the next transfer */
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- tests: service task ---- */

static void test_service_task_delivers_reports(void)
{
    bno08x_config_t c = test_config();
    c.service_task = true;
    c.task_priority = 7;
    c.task_core = 1;
    c.task_stack_size = 3072;
    attach_hub(&c);
    CHECK_ERR(init(&c), ESP_OK);
    TaskHandle_t task = fake_last_task();
    fake_task_info_t info = fake_task_info(task);
    CHECK(info.exists);
    CHECK(strcmp(info.name, "bno08x") == 0);
    CHECK_EQ(info.priority, 7);
    CHECK_EQ(info.core, 1);
    CHECK_EQ(info.stack_size, 3072);
    CHECK(info.notifications > 0); /* told to pick up anything already pending */
    settle_task();

    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    settle_task();
    fake_hub_queue_game_rv(0, 0, 0, 0x4000, 1 * MS);
    fake_advance_ms(2); /* H_INTN's interrupt notifies the task */
    CHECK(fake_task_info(task).notifications > 0);
    fake_run_tasks();
    CHECK_EQ(g_rec.reports[SH2_GAME_ROTATION_VECTOR], 1);
    CHECK(g_rec.report_task == task);

    /* The level interrupt turned itself off when it fired; the task turns it
     * back on before it waits, so the next report is seen at once too. */
    for (int i = 2; i <= 5; i++) {
        fake_hub_queue_game_rv(0, 0, 0, 0x4000, 10 * MS);
        fake_advance_ms(11);
        CHECK(fake_task_info(task).notifications > 0);
        fake_run_tasks();
        CHECK_EQ(g_rec.reports[SH2_GAME_ROTATION_VECTOR], i);
    }

    CHECK_ERR(bno08x_deinit(), ESP_OK);
    CHECK(!fake_task_info(task).exists);
}

static void test_service_task_skips_transfer_already_read(void)
{
    /* A request reads its own response under the lock. The H_INTN edge for
     * that response also woke the service task, which must then find nothing
     * to do rather than wait for a transfer that no longer exists. */
    bno08x_config_t c = test_config();
    c.service_task = true;
    start(&c);
    TaskHandle_t task = fake_last_task();

    sh2_ProductIds_t ids = {0};
    CHECK_ERR(bno08x_get_product_ids(&ids), ESP_OK);
    CHECK(fake_task_info(task).notifications > 0);

    const uint32_t transfers = stats().transfers;
    const uint64_t t = fake_now_us();
    fake_run_tasks();
    CHECK_EQ(stats().transfers, transfers);
    CHECK_EQ(fake_now_us(), t);
    CHECK_EQ(stats().hub_resets, 1);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_service_task_restores_after_reset(void)
{
    bno08x_config_t c = test_config();
    c.service_task = true;
    start(&c);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_ERR(bno08x_set_cal_config(0), ESP_OK);
    settle_task();

    fake_hub_reset_now();
    fake_advance_ms(60);
    settle_task();
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_EQ(fake_hub()->cal_config, 0);
    CHECK_EQ(stats().hub_resets, 2);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- tests: sleep ---- */

static const bno08x_wake_config_t k_wake = {
    .sensor = SH2_STABILITY_DETECTOR,
    .interval_us = 100000,
    .stable_wait_ms = 2000,
    .disable_other_sensors = true,
};

static void enable_motion_sensors(void)
{
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_ERR(bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, 10000), ESP_OK);
}

static void test_sleep_until_motion(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    enable_motion_sensors();
    settle();
    fake_hub_stability_on_enable(STABILITY_ENTERED, 50 * MS);

    const uint64_t t = fake_now_us();
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_OK);
    CHECK(fake_now_us() - t < 500 * MS); /* didn't wait the full stable_wait_ms */

    const fake_hub_state_t *hub = fake_hub();
    CHECK(hub->asleep);
    CHECK_EQ(hub->sleep_commands, 1);
    CHECK_EQ(hub->features[SH2_GAME_ROTATION_VECTOR].interval_us, 0);
    CHECK_EQ(hub->features[SH2_LINEAR_ACCELERATION].interval_us, 0);
    CHECK_EQ(hub->features[SH2_STABILITY_DETECTOR].flags,
             FAKE_FEAT_WAKE | FAKE_FEAT_ALWAYS_ON | FAKE_FEAT_CHANGE_SENSITIVITY_ENABLED);
    CHECK_EQ(hub->features[SH2_STABILITY_DETECTOR].change_sensitivity, 0);
    CHECK_EQ(hub->features[SH2_STABILITY_DETECTOR].interval_us, 100000);
    CHECK_EQ(fake_gpio_level(PIN_HINTN), 1); /* drained: only the next motion will pull it low */
    /* Reporting only changes: no "no change" reports to wake the host while still. */
    fake_advance_ms(1000);
    CHECK_EQ(fake_gpio_level(PIN_HINTN), 1);

    CHECK_ERR(bno08x_wake(), ESP_OK);
    CHECK(!hub->asleep);
    CHECK_EQ(hub->on_commands, 1);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_sleep_refused_while_moving(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    enable_motion_sensors();
    settle();
    fake_hub_stability_on_enable(STABILITY_EXITED, 50 * MS);
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_ERR_INVALID_STATE);
    CHECK(!fake_hub()->asleep);
    CHECK_EQ(fake_hub()->sleep_commands, 0);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_sleep_goes_ahead_without_stability_report(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    const uint64_t t = fake_now_us();
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_OK);
    CHECK(fake_now_us() - t >= (uint64_t)k_wake.stable_wait_ms * MS);
    CHECK(fake_hub()->asleep);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_motion_while_going_to_sleep_is_reported(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    fake_hub_stability_on_enable(STABILITY_ENTERED, 10 * MS);
    fake_hub_stability_after_sleep(STABILITY_EXITED, 5 * MS);
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_ERR_INVALID_STATE);
    CHECK(!fake_hub()->asleep); /* turned back on, since the wake event was consumed */
    CHECK_EQ(fake_hub()->on_commands, 1);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_sleep_rejects_bad_wake_config(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    bno08x_wake_config_t w = k_wake;
    CHECK_ERR(bno08x_sleep_until_motion(NULL), ESP_ERR_INVALID_ARG);
    w.sensor = 0;
    CHECK_ERR(bno08x_sleep_until_motion(&w), ESP_ERR_INVALID_ARG);
    w = k_wake;
    w.interval_us = 0;
    CHECK_ERR(bno08x_sleep_until_motion(&w), ESP_ERR_INVALID_ARG);
    CHECK(!fake_hub()->asleep);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_sleep_fails_cleanly_if_wake_sensor_cannot_be_set(void)
{
    const bno08x_config_t c = test_config();
    start(&c);
    fake_spi_fail_next(1);
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_FAIL);
    CHECK_EQ(fake_lock_depth(), 0);
    CHECK(!fake_hub()->asleep);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_hold_pins_then_start_again(void)
{
    /* The wand's deep sleep: sleep the hub, park the pins, and start again
     * after waking. */
    bno08x_config_t c = test_config();
    c.service_task = true;
    start(&c);
    TaskHandle_t task = fake_last_task();
    enable_motion_sensors();
    settle_task();
    fake_hub_stability_on_enable(STABILITY_ENTERED, 10 * MS);
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_OK);

    CHECK_ERR(bno08x_hold_pins_for_deep_sleep(), ESP_OK);
    CHECK(!fake_task_info(task).exists);
    const int high_pins[] = {PIN_CS, PIN_RST, PIN_WAKE, PIN_SCLK, PIN_MOSI};
    for (size_t i = 0; i < sizeof(high_pins) / sizeof(high_pins[0]); i++) {
        CHECK(fake_gpio_held(high_pins[i]));
        CHECK(fake_gpio_is_output(high_pins[i]));
        CHECK_EQ(fake_gpio_level(high_pins[i]), 1);
    }
    CHECK(fake_gpio_held(PIN_MISO));
    CHECK(!fake_gpio_is_output(PIN_MISO));
    CHECK(fake_gpio_has_pullup(PIN_MISO));
    CHECK(fake_gpio_deep_sleep_hold());
    CHECK_EQ(fake_gpio_wakeup_type(PIN_HINTN), GPIO_INTR_DISABLE); /* deep sleep wakes through EXT0/EXT1 */
    CHECK(fake_hub()->asleep);

    /* Parked: no more SPI. */
    sh2_ProductIds_t ids;
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_ERR_INVALID_STATE);
    CHECK_ERR(bno08x_get_product_ids(&ids), ESP_ERR_INVALID_STATE);
    CHECK(!bno08x_wait_for_data(10));
    CHECK_ERR(bno08x_deinit(), ESP_OK);

    /* After waking, init releases the holds and resets the hub. */
    const uint32_t resets = fake_hub()->pin_resets;
    CHECK_ERR(init(&c), ESP_OK);
    CHECK(!fake_gpio_held(PIN_CS));
    CHECK(!fake_gpio_held(PIN_RST));
    CHECK(!fake_gpio_held(PIN_MISO));
    CHECK_EQ(fake_hub()->pin_resets, resets + 1);
    CHECK(!fake_hub()->asleep);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* Put the hub to sleep and park the pins, as before an ESP deep sleep, then
 * close the session as a reboot would (the hub stays asleep). */
static void sleep_and_park(const bno08x_config_t *c)
{
    start(c);
    enable_motion_sensors();
    settle();
    fake_hub_stability_on_enable(STABILITY_ENTERED, 10 * MS);
    CHECK_ERR(bno08x_sleep_until_motion(&k_wake), ESP_OK);
    CHECK_ERR(bno08x_hold_pins_for_deep_sleep(), ESP_OK);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
    CHECK(fake_hub()->asleep);
}

static void test_resume_after_deep_sleep(void)
{
    bno08x_config_t c = test_config();
    sleep_and_park(&c);
    const uint32_t pin_resets = fake_hub()->pin_resets;
    const uint32_t boots = fake_hub()->boots;
    const int resets_seen = g_rec.resets;

    /* The motion that wakes the host is still queued, holding H_INTN low. */
    fake_hub_queue_stability(STABILITY_EXITED, 1 * MS);
    fake_advance_ms(5);
    CHECK_EQ(fake_gpio_level(PIN_HINTN), 0);

    c.resume = true;
    const uint64_t t = fake_now_us();
    CHECK_ERR(init(&c), ESP_OK);
    CHECK(fake_now_us() - t < 10 * MS); /* no reset, no reboot to wait for */
    CHECK_EQ(fake_hub()->pin_resets, pin_resets);
    CHECK_EQ(fake_hub()->boots, boots);
    CHECK(!fake_hub()->asleep);
    CHECK_EQ(g_rec.resets, resets_seen);
    CHECK_EQ(stats().hub_resets, 0);
    CHECK(!fake_gpio_held(PIN_CS));
    CHECK(fake_log_contains("(resumed without reset)"));

    /* The hub kept its settings, including the wake sensor. */
    CHECK_EQ(fake_hub()->features[SH2_STABILITY_DETECTOR].flags,
             FAKE_FEAT_WAKE | FAKE_FEAT_ALWAYS_ON | FAKE_FEAT_CHANGE_SENSITIVITY_ENABLED);

    /* The queued motion report is delivered, and the session works. */
    settle();
    CHECK(g_rec.reports[SH2_STABILITY_DETECTOR] > 0);
    CHECK(g_rec.last[SH2_STABILITY_DETECTOR].un.stabilityDetector.stability & STABILITY_EXITED);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_resume_falls_back_to_reset(void)
{
    bno08x_config_t c = test_config();
    sleep_and_park(&c);
    const uint32_t pin_resets = fake_hub()->pin_resets;

    fake_hub_silent_until_reset();
    c.resume = true;
    CHECK_ERR(init(&c), ESP_OK);
    CHECK_EQ(fake_hub()->pin_resets, pin_resets + 1);
    CHECK(!fake_hub()->asleep);
    CHECK(fake_log_contains("did not answer without a reset"));
    CHECK(!fake_log_contains("(resumed without reset)"));
    CHECK_EQ(fake_hub()->features[SH2_STABILITY_DETECTOR].interval_us, 0); /* forgotten by the reset */
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

static void test_resume_after_power_on(void)
{
    /* A hub that has just booted interrupts the resume with its reset
     * notice; init then resets it as usual. */
    bno08x_config_t c = test_config();
    c.resume = true;
    attach_hub(&c);
    fake_advance_ms(100); /* booted, start-up messages queued */
    CHECK_ERR(init(&c), ESP_OK);
    settle();
    CHECK_EQ(fake_hub()->pin_resets, 1);
    CHECK(!fake_log_contains("(resumed without reset)"));
    CHECK(stats().hub_resets >= 1);
    CHECK_ERR(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000), ESP_OK);
    CHECK_EQ(fake_hub()->features[SH2_GAME_ROTATION_VECTOR].interval_us, 10000);
    CHECK_ERR(bno08x_deinit(), ESP_OK);
}

/* ---- runner ---- */

typedef struct {
    const char *name;
    void (*fn)(void);
} test_t;

#define TEST(fn) {#fn, fn}

static const test_t k_tests[] = {
    TEST(test_err_from_sh2),
    TEST(test_init_rejects_bad_config),
    TEST(test_api_requires_init),
    TEST(test_init_resets_hub_and_reads_product_ids),
    TEST(test_init_fails_without_hub),
    TEST(test_init_fails_when_hub_ignores_requests),
    TEST(test_init_on_application_bus),
    TEST(test_init_soft_reset_without_rst_pin),
    TEST(test_task_create_failure_releases_everything),
    TEST(test_enable_and_disable_sensors),
    TEST(test_back_to_back_writes_lose_nothing),
    TEST(test_reports_are_decoded),
    TEST(test_packet_received_during_write_is_kept),
    TEST(test_service_without_data_does_nothing),
    TEST(test_hub_reset_restores_settings),
    TEST(test_reset_while_enabling_is_restored),
    TEST(test_requested_reset_keeps_wake_high_while_booting),
    TEST(test_restore_failures_are_reported),
    TEST(test_calibration_helpers),
    TEST(test_without_wake_pin_writes_wait_for_hub),
    TEST(test_spi_error_is_counted_and_recovers),
    TEST(test_invalid_header_is_counted),
    TEST(test_service_task_delivers_reports),
    TEST(test_service_task_skips_transfer_already_read),
    TEST(test_service_task_restores_after_reset),
    TEST(test_sleep_until_motion),
    TEST(test_sleep_refused_while_moving),
    TEST(test_sleep_goes_ahead_without_stability_report),
    TEST(test_motion_while_going_to_sleep_is_reported),
    TEST(test_sleep_rejects_bad_wake_config),
    TEST(test_sleep_fails_cleanly_if_wake_sensor_cannot_be_set),
    TEST(test_hold_pins_then_start_again),
    TEST(test_resume_after_deep_sleep),
    TEST(test_resume_falls_back_to_reset),
    TEST(test_resume_after_power_on),
};

int main(int argc, char **argv)
{
    const char *only = (argc > 1) ? argv[1] : NULL;
    int run = 0;
    int failed = 0;
    for (size_t i = 0; i < sizeof(k_tests) / sizeof(k_tests[0]); i++) {
        if (only != NULL && strstr(k_tests[i].name, only) == NULL) {
            continue;
        }
        s_test = k_tests[i].name;
        s_test_failures = 0;
        fake_reset();
        memset(&g_rec, 0, sizeof(g_rec));

        k_tests[i].fn();

        /* Every test must leave the component stopped and tidy. */
        CHECK_EQ(fake_lock_depth(), 0);
        CHECK_ERR(bno08x_deinit(), ESP_ERR_INVALID_STATE);
        CHECK_EQ(fake_heap_outstanding(), 0);
        CHECK_EQ(fake_spi_devices(), 0);
        CHECK_EQ(fake_violations(), 0);

        run++;
        failed += s_test_failures != 0;
        printf("%s %s\n", s_test_failures ? "FAIL" : "ok  ", s_test);
    }
    printf("\n%d tests, %d failed; %d checks, %d failed\n", run, failed, s_checks, s_failures);
    return (run == 0 || s_failures != 0) ? 1 : 0;
}
