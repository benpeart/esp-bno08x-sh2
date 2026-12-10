/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * Test controls for the fake ESP-IDF in fake_idf.c.
 *
 * The fakes are single-threaded and run on a simulated clock. Time only
 * moves when the code under test waits (vTaskDelay(), a semaphore with a
 * timeout, esp_rom_delay_us()) or a test calls fake_advance_*(); while it
 * moves, the simulated hub (fake_hub.c) gets to act. Tasks never run on
 * their own: a test lets them run with fake_run_tasks(). Anything that would
 * block forever ends the test program with a message instead of hanging.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/task.h"

#if defined(_MSC_VER)
#define FAKE_NORETURN __declspec(noreturn)
#else
#define FAKE_NORETURN __attribute__((noreturn))
#endif

/** Put every fake (clock, pins, SPI, tasks, log, hub) back to power-on. */
void fake_reset(void);

/* ---- clock ---- */
uint64_t fake_now_us(void);
void fake_advance_us(uint64_t us);
void fake_advance_ms(uint32_t ms);

/* ---- rule violations: misuse of a fake, or of the hub's SPI protocol ---- */
void fake_violation(const char *format, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;
int fake_violations(void);
const char *fake_last_violation(void);
FAKE_NORETURN void fake_fatal(const char *format, ...);

/* ---- GPIO ---- */
int fake_gpio_level(int pin);
bool fake_gpio_is_output(int pin);
bool fake_gpio_has_pullup(int pin);
bool fake_gpio_held(int pin);
bool fake_gpio_deep_sleep_hold(void);
bool fake_gpio_isr_added(int pin);
/* gpio_wakeup_enable() type for the pin (GPIO_INTR_DISABLE if none). */
int fake_gpio_wakeup_type(int pin);
/* esp_sleep_enable_gpio_wakeup() was called. */
bool fake_sleep_gpio_wakeup_enabled(void);
/** Called by the hub when it changes an input pin (H_INTN); runs the ISR on a falling edge. */
void fake_gpio_input_changed(int pin, int level);

/* ---- SPI ---- */
bool fake_spi_bus_initialized(int host);
/** False from spi_bus_initialize() until the first mode-3 transfer sets SCLK's idle level high. */
bool fake_spi_sclk_idle_high(void);
int fake_spi_devices(void);
/** Make the next `count` spi_device_polling_transmit() calls fail. */
void fake_spi_fail_next(int count);

/* ---- tasks ---- */
typedef struct {
    bool exists; /* created and not deleted */
    const char *name;
    uint32_t stack_size;
    UBaseType_t priority;
    BaseType_t core;
    uint32_t notifications; /* pending */
} fake_task_info_t;

/** The task created most recently (deleted or not). */
TaskHandle_t fake_last_task(void);
fake_task_info_t fake_task_info(TaskHandle_t task);
/** Make the next xTaskCreatePinnedToCore() fail. */
void fake_fail_next_task_create(void);
/** Run every task that has a notification, until none do. */
void fake_run_tasks(void);

/* ---- resources ---- */
/** Heap blocks and dynamic semaphores not yet freed. */
long fake_heap_outstanding(void);
/** How many times the component lock (the recursive mutex) is held. */
int fake_lock_depth(void);

/* ---- log ---- */
bool fake_log_contains(const char *text);
void fake_log_clear(void);
