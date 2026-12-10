/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPI implementation of CEVA's sh2_Hal_t for ESP-IDF.
 *
 * Timing and signalling follow the BNO080/BNO085 datasheet (v1.17):
 *  - SPI mode 3 (CPOL=1, CPHA=1), SCLK <= 3 MHz.
 *  - H_INTN is active low. The hub asserts it when it has data to send, or
 *    when it is ready to receive after the host drives PS0/WAKE low.
 *  - PS0/WAKE must stay high from before reset until the first H_INTN after
 *    reset, because PS0 is also a protocol-select strap.
 *  - Every SPI transfer is full duplex: an SHTP header (4 bytes, length with
 *    the continuation bit in bit 15) followed by the payload. If the host
 *    reads less than the hub offered, the rest arrives later as a
 *    continuation, which CEVA's SHTP layer reassembles.
 *
 * All HAL entry points run with the component lock held (sh2_* is only ever
 * called under bno08x_lock()), so the HAL state below needs no extra locking
 * except for the fields shared with the ISR.
 */
#include "bno08x_hal.h"

#include <inttypes.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sh2_err.h"
#include "soc/soc_caps.h"

static const char *TAG = "bno08x";

#define SHTP_HEADER_LEN 4
/* SHTP executable channel and its "reset" command (SH-2 Reference Manual). */
#define SHTP_CHAN_EXECUTABLE 1
#define EXECUTABLE_CMD_RESET 1
#define RESET_PULSE_MS 10
#define SOFT_RESET_SETTLE_MS 10

typedef struct {
    sh2_Hal_t hal; /* CEVA passes &hal back to us as `self`. */
    bno08x_config_t cfg;
    spi_device_handle_t spi;
    bool bus_initialized_here;
    bool isr_added;
    bool parked;
    bool open_without_reset; /* the next open() takes over the running hub */

    /* DMA-capable. tx_buf is all zeros except while a write is in flight. */
    uint8_t *tx_buf;
    uint8_t *rx_buf;
    /* Bytes in rx_buf received during a write, not yet returned by read(). */
    uint16_t rx_pending;

    SemaphoreHandle_t hint_sem;
    StaticSemaphore_t hint_sem_buf;
    TaskHandle_t volatile notify_task;

    /* Shared with the ISR. */
    volatile bool hint_irq_on; /* the driver wants H_INTN interrupts (see hint_irq()) */
    volatile uint32_t hint_time_us;
    volatile bool awaiting_first_hint;

    bno08x_stats_t stats;
} bno08x_hal_t;

static bno08x_hal_t s_hal;

static inline bool hint_asserted(void)
{
    return gpio_get_level(s_hal.cfg.pin_hintn) == 0;
}

/*
 * H_INTN interrupts are level-triggered (low), because under automatic light
 * sleep only a level wakes the chip: an edge would wait for the next timer
 * wake, and reports would arrive late and in bursts. A level interrupt fires
 * for as long as the line is low, so the ISR turns it off and every wait turns
 * it back on (bno08x_hal_arm_hint()) before blocking.
 */
static void hint_irq(bool on)
{
    s_hal.hint_irq_on = on;
    if (on) {
        gpio_intr_enable(s_hal.cfg.pin_hintn);
    } else {
        gpio_intr_disable(s_hal.cfg.pin_hintn);
    }
}

void bno08x_hal_arm_hint(void)
{
    if (s_hal.hint_irq_on && !s_hal.parked) {
        gpio_intr_enable(s_hal.cfg.pin_hintn);
    }
}

static void IRAM_ATTR hintn_isr(void *arg)
{
    (void)arg;
    gpio_intr_disable(s_hal.cfg.pin_hintn); /* level-triggered: until re-armed */
    s_hal.hint_time_us = (uint32_t)esp_timer_get_time();
    s_hal.awaiting_first_hint = false;

    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_hal.hint_sem, &woken);
    TaskHandle_t task = s_hal.notify_task;
    if (task != NULL) {
        vTaskNotifyGiveFromISR(task, &woken);
    }
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* Wait for H_INTN to be low. The ISR's semaphore only wakes us; the pin
 * level is the truth, so a stale give just costs one extra loop. */
static bool wait_hint_asserted(TickType_t timeout)
{
    const TickType_t start = xTaskGetTickCount();
    while (!hint_asserted()) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= timeout) {
            return false;
        }
        bno08x_hal_arm_hint();
        xSemaphoreTake(s_hal.hint_sem, timeout - elapsed);
    }
    return true;
}

static void notify_service_task(void)
{
    TaskHandle_t task = s_hal.notify_task;
    if (task != NULL && task != xTaskGetCurrentTaskHandle()) {
        xTaskNotifyGive(task);
    }
}

/*
 * One full-duplex SHTP transfer. Sends tx_len bytes of tx_buf (0 for a pure
 * read) while receiving whatever the hub has queued. The header is clocked
 * first so the length of the hub's transfer is known before the body.
 * Returns the number of valid bytes now in rx_buf (0 if the hub sent
 * nothing), or a negative SH2 error.
 */
static int spi_transfer(uint16_t tx_len)
{
    esp_err_t err = spi_device_acquire_bus(s_hal.spi, portMAX_DELAY);
    if (err != ESP_OK) {
        s_hal.stats.spi_errors++;
        return SH2_ERR_IO;
    }

    /* Acquiring the bus has already applied mode 3, so SCLK idles high
     * before CS falls. The datasheet's CS-to-SCLK setup is 0.1 us. */
    gpio_set_level(s_hal.cfg.pin_cs, 0);
    esp_rom_delay_us(1);

    spi_transaction_t hdr = {
        .length = SHTP_HEADER_LEN * 8,
        .tx_buffer = s_hal.tx_buf,
        .rx_buffer = s_hal.rx_buf,
    };
    err = spi_device_polling_transmit(s_hal.spi, &hdr);

    uint16_t rx_len = 0;
    if (err == ESP_OK) {
        const uint16_t raw = (uint16_t)(s_hal.rx_buf[0] | (s_hal.rx_buf[1] << 8));
        if (raw == 0xFFFF) {
            /* MISO stuck high: no hub, or it is in reset. */
            s_hal.stats.invalid_headers++;
        } else {
            rx_len = raw & 0x7FFF; /* bit 15 is the continuation flag */
            if (rx_len < SHTP_HEADER_LEN) {
                rx_len = 0;
            } else if (rx_len > BNO08X_SPI_MAX_TRANSFER) {
                rx_len = BNO08X_SPI_MAX_TRANSFER; /* the rest follows as a continuation */
            }
        }

        const uint16_t total = (tx_len > rx_len) ? tx_len : rx_len;
        if (total > SHTP_HEADER_LEN) {
            spi_transaction_t body = {
                .length = (size_t)(total - SHTP_HEADER_LEN) * 8,
                .tx_buffer = s_hal.tx_buf + SHTP_HEADER_LEN,
                .rx_buffer = s_hal.rx_buf + SHTP_HEADER_LEN,
            };
            err = spi_device_polling_transmit(s_hal.spi, &body);
        }
    }

    gpio_set_level(s_hal.cfg.pin_cs, 1);
    spi_device_release_bus(s_hal.spi);
    s_hal.stats.transfers++;

    if (err != ESP_OK) {
        s_hal.stats.spi_errors++;
        ESP_LOGW(TAG, "SPI transfer failed: %s", esp_err_to_name(err));
        return SH2_ERR_IO;
    }
    return rx_len;
}

/* Raw write used only for the soft reset when no RST pin is fitted. */
static int hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len);

static int soft_reset(void)
{
    /* SHTP header (length 5, channel 1 = executable, seq 0) + "reset" (1). */
    uint8_t cmd[] = {0x05, 0x00, SHTP_CHAN_EXECUTABLE, 0x00, EXECUTABLE_CMD_RESET};
    int rc = hal_write(&s_hal.hal, cmd, sizeof(cmd));
    s_hal.rx_pending = 0; /* anything received belongs to the old session */
    return (rc == (int)sizeof(cmd)) ? SH2_OK : SH2_ERR_IO;
}

/* sh2_Hal_t.open: reset the hub and wait until it is ready to talk. */
static int hal_open(sh2_Hal_t *self)
{
    (void)self;
    if (s_hal.parked) {
        return SH2_ERR;
    }
    s_hal.rx_pending = 0;
    memset(s_hal.tx_buf, 0, BNO08X_SPI_MAX_TRANSFER);

    /* PS0/WAKE selects SPI at reset and must stay high until the first
     * H_INTN, so drive it high before anything else. */
    if (s_hal.cfg.pin_wake != GPIO_NUM_NC) {
        gpio_set_level(s_hal.cfg.pin_wake, 1);
    }

    if (s_hal.open_without_reset) {
        /* The hub kept running (bno08x_config_t.resume): no reset, no boot
         * to wait for. A report it queued (the wake event) may already be
         * holding H_INTN low; the level, not the edge, is what reads go by. */
        s_hal.awaiting_first_hint = false;
        xSemaphoreTake(s_hal.hint_sem, 0);
        hint_irq(true);
        return SH2_OK;
    }

    hint_irq(false);
    if (s_hal.cfg.pin_rst != GPIO_NUM_NC) {
        s_hal.awaiting_first_hint = true;
        gpio_set_level(s_hal.cfg.pin_rst, 0);
        vTaskDelay(pdMS_TO_TICKS(RESET_PULSE_MS) + 1);
        xSemaphoreTake(s_hal.hint_sem, 0);
        hint_irq(true); /* H_INTN is high in reset: no interrupt until boot */
        gpio_set_level(s_hal.cfg.pin_rst, 1);
    } else {
        hint_irq(true);
        int rc = soft_reset();
        if (rc != SH2_OK) {
            ESP_LOGE(TAG, "Hub did not accept a soft reset (no RST pin configured)");
            return rc;
        }
        s_hal.awaiting_first_hint = true;
        vTaskDelay(pdMS_TO_TICKS(SOFT_RESET_SETTLE_MS) + 1);
        xSemaphoreTake(s_hal.hint_sem, 0);
    }

    /* Wait for the falling edge that says the hub has booted. */
    if (xSemaphoreTake(s_hal.hint_sem, pdMS_TO_TICKS(s_hal.cfg.reset_timeout_ms)) != pdTRUE &&
        !hint_asserted()) {
        ESP_LOGE(TAG, "No H_INTN within %" PRIu32 " ms of reset; check wiring and power",
                 s_hal.cfg.reset_timeout_ms);
        return SH2_ERR_TIMEOUT;
    }
    s_hal.awaiting_first_hint = false;
    return SH2_OK;
}

/* sh2_Hal_t.close: hold the hub in reset. */
static void hal_close(sh2_Hal_t *self)
{
    (void)self;
    if (s_hal.parked) {
        return;
    }
    hint_irq(false);
    if (s_hal.cfg.pin_rst != GPIO_NUM_NC) {
        gpio_set_level(s_hal.cfg.pin_rst, 0);
    }
    s_hal.rx_pending = 0;
}

/*
 * sh2_Hal_t.read: return one transfer from the hub, or 0 if none is ready.
 * CEVA's library calls this in a tight loop while it waits for a response,
 * so when nothing is ready it blocks for up to one tick on the H_INTN
 * semaphore instead of returning at once; that keeps a waiting operation
 * from starving lower-priority tasks and the idle task's watchdog.
 */
static int hal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    (void)self;
    if (s_hal.parked) {
        return 0;
    }

    if (s_hal.rx_pending == 0) {
        if (!wait_hint_asserted(1)) {
            return 0;
        }
        int n = spi_transfer(0);
        if (n <= 0) {
            return 0;
        }
        s_hal.rx_pending = (uint16_t)n;
    }

    unsigned n = s_hal.rx_pending;
    if (n > len) {
        n = len; /* SHTP treats the remainder as lost; never happens with CEVA's 1024-byte buffer */
    }
    memcpy(pBuffer, s_hal.rx_buf, n);
    s_hal.rx_pending = 0;
    *t_us = s_hal.hint_time_us;
    return (int)n;
}

/*
 * sh2_Hal_t.write: send one transfer. If the hub isn't already asserting
 * H_INTN, pull PS0/WAKE low to ask it to, then release WAKE once it has.
 * Data the hub sends during the same transfer is kept for the next read().
 */
static int hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    (void)self;
    if (s_hal.parked) {
        return SH2_ERR;
    }
    if (pBuffer == NULL || len == 0 || len > SH2_HAL_MAX_TRANSFER_OUT) {
        return SH2_ERR_BAD_PARAM;
    }
    if (s_hal.rx_pending != 0) {
        /* Not ready: the caller services (reads) first, then retries. */
        return 0;
    }

    bool ready = hint_asserted();
    if (!ready) {
        /* Never touch PS0/WAKE between reset and the first H_INTN. */
        const bool use_wake = s_hal.cfg.pin_wake != GPIO_NUM_NC && !s_hal.awaiting_first_hint;
        if (use_wake) {
            gpio_set_level(s_hal.cfg.pin_wake, 0);
        }
        ready = wait_hint_asserted(pdMS_TO_TICKS(s_hal.cfg.write_timeout_ms) + 1);
        if (use_wake) {
            gpio_set_level(s_hal.cfg.pin_wake, 1);
        }
    }
    if (!ready) {
        s_hal.stats.wake_timeouts++;
        ESP_LOGW(TAG, "Hub did not raise H_INTN within %" PRIu32 " ms; write dropped",
                 s_hal.cfg.write_timeout_ms);
        return SH2_ERR_TIMEOUT;
    }

    memcpy(s_hal.tx_buf, pBuffer, len);
    int n = spi_transfer((uint16_t)len);
    memset(s_hal.tx_buf, 0, len);
    if (n < 0) {
        return n;
    }
    if (len == SHTP_HEADER_LEN + 1 && pBuffer[2] == SHTP_CHAN_EXECUTABLE && pBuffer[4] == EXECUTABLE_CMD_RESET) {
        /* A reset command (sh2_devReset(), or soft_reset()): the hub reboots
         * and samples PS0 again, so leave WAKE alone until it next raises
         * H_INTN. Writes until then wait for that instead. */
        s_hal.awaiting_first_hint = true;
    }
    if (n > 0) {
        s_hal.rx_pending = (uint16_t)n;
        notify_service_task();
    }
    return (int)len;
}

static uint32_t hal_get_time_us(sh2_Hal_t *self)
{
    (void)self;
    return (uint32_t)esp_timer_get_time();
}

static void release_pin_hold(gpio_num_t pin)
{
    if (pin != GPIO_NUM_NC) {
        gpio_hold_dis(pin);
    }
}

void bno08x_release_pin_holds(const bno08x_config_t *config)
{
    if (config == NULL) {
        return;
    }
    release_pin_hold(config->pin_sclk);
    release_pin_hold(config->pin_mosi);
    release_pin_hold(config->pin_miso);
    release_pin_hold(config->pin_cs);
    release_pin_hold(config->pin_rst);
    release_pin_hold(config->pin_wake);
    release_pin_hold(config->pin_hintn);
}

esp_err_t bno08x_hal_init(const bno08x_config_t *config)
{
    esp_err_t err;
    memset(&s_hal, 0, sizeof(s_hal));
    s_hal.cfg = *config;
    bno08x_config_t *cfg = &s_hal.cfg;
    if (cfg->clock_hz <= 0 || cfg->clock_hz > BNO08X_SPI_MAX_CLOCK_HZ) {
        cfg->clock_hz = BNO08X_SPI_MAX_CLOCK_HZ;
    }

    s_hal.hal.open = hal_open;
    s_hal.hal.close = hal_close;
    s_hal.hal.read = hal_read;
    s_hal.hal.write = hal_write;
    s_hal.hal.getTimeUs = hal_get_time_us;

    s_hal.hint_sem = xSemaphoreCreateBinaryStatic(&s_hal.hint_sem_buf);

    s_hal.tx_buf = heap_caps_calloc(1, BNO08X_SPI_MAX_TRANSFER, MALLOC_CAP_DMA);
    s_hal.rx_buf = heap_caps_calloc(1, BNO08X_SPI_MAX_TRANSFER, MALLOC_CAP_DMA);
    if (s_hal.tx_buf == NULL || s_hal.rx_buf == NULL) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    /* Outputs: set the level before switching the pad to output so it never
     * glitches. CS, RST and WAKE all idle high, and so do SCLK and MOSI
     * (SPI mode 3) until the SPI driver takes them over. */
    uint64_t out_mask = 1ULL << cfg->pin_cs;
    gpio_set_level(cfg->pin_cs, 1);
    if (cfg->pin_wake != GPIO_NUM_NC) {
        gpio_set_level(cfg->pin_wake, 1);
        out_mask |= 1ULL << cfg->pin_wake;
    }
    if (cfg->pin_rst != GPIO_NUM_NC) {
        gpio_set_level(cfg->pin_rst, 1);
        out_mask |= 1ULL << cfg->pin_rst;
    }
    if (cfg->init_bus) {
        gpio_set_level(cfg->pin_sclk, 1);
        gpio_set_level(cfg->pin_mosi, 1);
        out_mask |= (1ULL << cfg->pin_sclk) | (1ULL << cfg->pin_mosi);
    }
    gpio_config_t out = {
        .pin_bit_mask = out_mask,
        .mode = GPIO_MODE_OUTPUT,
    };
    err = gpio_config(&out);
    if (err != ESP_OK) {
        goto fail;
    }
    gpio_set_level(cfg->pin_cs, 1);
    if (cfg->pin_wake != GPIO_NUM_NC) {
        gpio_set_level(cfg->pin_wake, 1);
    }
    if (cfg->pin_rst != GPIO_NUM_NC) {
        gpio_set_level(cfg->pin_rst, 1);
    }
    if (cfg->init_bus) {
        gpio_set_level(cfg->pin_sclk, 1);
        gpio_set_level(cfg->pin_mosi, 1);
    }

    /* Only now undo bno08x_hold_pins_for_deep_sleep() from before a deep
     * sleep: held pads ignore writes, and released before the outputs above
     * were set they would float for a moment, which a hub that kept running
     * (bno08x_config_t.resume) could see. */
    bno08x_release_pin_holds(cfg);

    gpio_config_t in = {
        .pin_bit_mask = 1ULL << cfg->pin_hintn,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_LOW_LEVEL, /* see hint_irq() */
    };
    err = gpio_config(&in);
    if (err != ESP_OK) {
        goto fail;
    }
    gpio_intr_disable(cfg->pin_hintn);
    s_hal.hint_irq_on = false;

    /* Let a report wake the chip from (automatic) light sleep. Light sleep
     * only: deep sleep wakes on H_INTN through EXT0/EXT1, set up by the app. */
    err = gpio_wakeup_enable(cfg->pin_hintn, GPIO_INTR_LOW_LEVEL);
    if (err == ESP_OK) {
        err = esp_sleep_enable_gpio_wakeup();
    }
    if (err != ESP_OK) {
        goto fail;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) { /* already installed is fine */
        goto fail;
    }
    err = gpio_isr_handler_add(cfg->pin_hintn, hintn_isr, NULL);
    if (err != ESP_OK) {
        goto fail;
    }
    s_hal.isr_added = true;

    if (cfg->init_bus) {
        spi_bus_config_t bus = {
            .sclk_io_num = cfg->pin_sclk,
            .mosi_io_num = cfg->pin_mosi,
            .miso_io_num = cfg->pin_miso,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = BNO08X_SPI_MAX_TRANSFER,
        };
        err = spi_bus_initialize(cfg->spi_host, &bus, SPI_DMA_CH_AUTO);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
            goto fail;
        }
        s_hal.bus_initialized_here = true;
    }

    spi_device_interface_config_t dev = {
        .mode = 3,
        .clock_speed_hz = cfg->clock_hz,
        .spics_io_num = -1, /* CS is a GPIO so it can stay low across header + body */
        .queue_size = 1,
    };
    err = spi_bus_add_device(cfg->spi_host, &dev, &s_hal.spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
        goto fail;
    }

    /* The SPI peripheral idles SCLK low until its first mode-3 transaction
     * sets it high. If that first rising edge came with CS low, the hub would
     * read it as a data bit and see the whole transfer shifted by one bit
     * (harmless while it is held in reset, not when it kept running). Clock
     * one byte with CS high so SCLK already idles high when CS first falls. */
    err = spi_device_acquire_bus(s_hal.spi, portMAX_DELAY);
    if (err == ESP_OK) {
        spi_transaction_t idle = {.length = 8, .tx_buffer = s_hal.tx_buf, .rx_buffer = s_hal.rx_buf};
        err = spi_device_polling_transmit(s_hal.spi, &idle);
        spi_device_release_bus(s_hal.spi);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI idle-level setup failed: %s", esp_err_to_name(err));
        goto fail;
    }
    return ESP_OK;

fail:
    bno08x_hal_deinit();
    return err;
}

void bno08x_hal_deinit(void)
{
    if (s_hal.spi != NULL) {
        spi_bus_remove_device(s_hal.spi);
        s_hal.spi = NULL;
    }
    if (s_hal.bus_initialized_here) {
        spi_bus_free(s_hal.cfg.spi_host);
        s_hal.bus_initialized_here = false;
    }
    if (s_hal.isr_added) {
        hint_irq(false);
        gpio_wakeup_disable(s_hal.cfg.pin_hintn);
        gpio_isr_handler_remove(s_hal.cfg.pin_hintn);
        s_hal.isr_added = false;
    }
    if (s_hal.hint_sem != NULL) {
        vSemaphoreDelete(s_hal.hint_sem);
        s_hal.hint_sem = NULL;
    }
    heap_caps_free(s_hal.tx_buf);
    heap_caps_free(s_hal.rx_buf);
    s_hal.tx_buf = NULL;
    s_hal.rx_buf = NULL;
    s_hal.notify_task = NULL;
}

sh2_Hal_t *bno08x_hal_get(void)
{
    return &s_hal.hal;
}

void bno08x_hal_set_notify_task(TaskHandle_t task)
{
    s_hal.notify_task = task;
}

bool bno08x_hal_data_pending(void)
{
    return !s_hal.parked && (s_hal.rx_pending != 0 || hint_asserted());
}

bool bno08x_hal_wait_for_data(TickType_t timeout)
{
    if (s_hal.parked) {
        return false;
    }
    return s_hal.rx_pending != 0 || wait_hint_asserted(timeout);
}

esp_err_t bno08x_hal_park_for_deep_sleep(void)
{
    const bno08x_config_t *cfg = &s_hal.cfg;
    s_hal.parked = true;
    hint_irq(false);
    gpio_wakeup_disable(cfg->pin_hintn);

    /* CS, RST and WAKE are already plain GPIO outputs; make sure they are
     * high (deselected, out of reset, PS0 strap high) and freeze them. */
    gpio_set_level(cfg->pin_cs, 1);
    gpio_hold_en(cfg->pin_cs);
    if (cfg->pin_rst != GPIO_NUM_NC) {
        gpio_set_level(cfg->pin_rst, 1);
        gpio_hold_en(cfg->pin_rst);
    }
    if (cfg->pin_wake != GPIO_NUM_NC) {
        gpio_set_level(cfg->pin_wake, 1);
        gpio_hold_en(cfg->pin_wake);
    }

    /* Park SCLK and MOSI high (mode 3 idle) and pull MISO up, so none of the
     * hub's SPI pins float and draw shoot-through current while asleep. */
    uint64_t out_mask = 0;
    if (cfg->pin_sclk != GPIO_NUM_NC) {
        out_mask |= 1ULL << cfg->pin_sclk;
        gpio_set_level(cfg->pin_sclk, 1);
    }
    if (cfg->pin_mosi != GPIO_NUM_NC) {
        out_mask |= 1ULL << cfg->pin_mosi;
        gpio_set_level(cfg->pin_mosi, 1);
    }
    if (out_mask != 0) {
        gpio_config_t out = {.pin_bit_mask = out_mask, .mode = GPIO_MODE_OUTPUT};
        gpio_config(&out);
        if (cfg->pin_sclk != GPIO_NUM_NC) {
            gpio_set_level(cfg->pin_sclk, 1);
            gpio_hold_en(cfg->pin_sclk);
        }
        if (cfg->pin_mosi != GPIO_NUM_NC) {
            gpio_set_level(cfg->pin_mosi, 1);
            gpio_hold_en(cfg->pin_mosi);
        }
    }
    if (cfg->pin_miso != GPIO_NUM_NC) {
        gpio_config_t in = {
            .pin_bit_mask = 1ULL << cfg->pin_miso,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
        };
        gpio_config(&in);
        gpio_hold_en(cfg->pin_miso);
    }

#if SOC_GPIO_SUPPORT_HOLD_IO_IN_DSLP && !SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP
    /* On these chips, digital pad holds only last through deep sleep with
     * the global switch on. */
    gpio_deep_sleep_hold_en();
#endif
    return ESP_OK;
}

void bno08x_hal_set_open_without_reset(bool enable)
{
    s_hal.open_without_reset = enable;
}

bool bno08x_hal_is_parked(void)
{
    return s_hal.parked;
}

void bno08x_hal_get_stats(bno08x_stats_t *stats)
{
    *stats = s_hal.stats; /* hub_resets is filled in by bno08x_get_stats() */
}
