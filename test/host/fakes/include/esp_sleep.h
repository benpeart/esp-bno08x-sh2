/*
 * Host-test stand-in for esp_sleep.h (see fake_idf.c).
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"

esp_err_t esp_sleep_enable_gpio_wakeup(void);
