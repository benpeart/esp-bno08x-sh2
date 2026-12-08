/*
 * Host-test stand-in for esp_log.h: messages go to fake_idf.c, which keeps
 * them for the tests and prints them if BNO08X_TEST_LOG is set.
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#if defined(__GNUC__)
__attribute__((format(printf, 3, 4)))
#endif
void fake_log(char level, const char *tag, const char *format, ...);

#define ESP_LOGE(tag, ...) fake_log('E', tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) fake_log('W', tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...) fake_log('I', tag, __VA_ARGS__)
#define ESP_LOGD(tag, ...) fake_log('D', tag, __VA_ARGS__)
#define ESP_LOGV(tag, ...) fake_log('V', tag, __VA_ARGS__)
