/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * Internal: the SPI implementation of CEVA's sh2_Hal_t for ESP-IDF.
 */
#pragma once

#include <stdbool.h>

#include "bno08x_sh2.h"
#include "freertos/task.h"
#include "sh2_hal.h"

/** Configure pins, SPI and the H_INTN interrupt. Does not touch the hub. */
esp_err_t bno08x_hal_init(const bno08x_config_t *config);

/** Undo bno08x_hal_init(). */
void bno08x_hal_deinit(void);

/** The sh2_Hal_t to pass to sh2_open(). */
sh2_Hal_t *bno08x_hal_get(void);

/** Task to notify (in addition to the HAL's own waiters) on every H_INTN edge. */
void bno08x_hal_set_notify_task(TaskHandle_t task);

/** True if the hub is waiting to send (H_INTN low) or a received transfer is buffered. */
bool bno08x_hal_data_pending(void);

/** Wait up to `timeout` for bno08x_hal_data_pending() to become true. */
bool bno08x_hal_wait_for_data(TickType_t timeout);

/* Re-enable the H_INTN interrupt (it turns itself off when it fires) before
 * blocking on something it should wake. */
void bno08x_hal_arm_hint(void);

/**
 * Park the pins for deep sleep (see bno08x_hold_pins_for_deep_sleep()).
 * After this, the HAL refuses all transfers.
 */
esp_err_t bno08x_hal_park_for_deep_sleep(void);

/** If true, the next open() takes over the running hub instead of resetting it. */
void bno08x_hal_set_open_without_reset(bool enable);

/** True once bno08x_hal_park_for_deep_sleep() has run. */
bool bno08x_hal_is_parked(void);

void bno08x_hal_get_stats(bno08x_stats_t *stats);
