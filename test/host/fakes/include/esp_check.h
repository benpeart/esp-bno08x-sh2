/*
 * Host-test stand-in for esp_check.h.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "esp_log.h"

#define ESP_RETURN_ON_FALSE(cond, err_code, tag, ...) \
    do {                                              \
        if (!(cond)) {                                \
            ESP_LOGE(tag, __VA_ARGS__);               \
            return err_code;                          \
        }                                             \
    } while (0)
