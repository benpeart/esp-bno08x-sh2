/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * Single-threaded fakes for the parts of ESP-IDF and FreeRTOS the component
 * uses, on a simulated clock. See fake_idf.h.
 */
#include "fake_idf.h"

#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "fake_hub.h"
#include "freertos/semphr.h"

#define NUM_PINS GPIO_NUM_MAX
#define NUM_HOSTS 3
#define MAX_TASKS 8
#define MAX_DEVICES 4
#define LOG_LINES 256
#define LOG_LINE_LEN 200
#define TASK_RUN_LIMIT 100000

/* ---- clock ---- */

static uint64_t s_now_us;

/* Advance the clock to `until_us`, letting the hub act at each of its events. */
static void run_until(uint64_t until_us)
{
    for (;;) {
        const uint64_t next = fake_hub_next_event_us();
        if (next > until_us) {
            break;
        }
        if (next > s_now_us) {
            s_now_us = next;
        }
        fake_hub_run_events(s_now_us);
    }
    if (until_us > s_now_us) {
        s_now_us = until_us;
    }
}

uint64_t fake_now_us(void)
{
    return s_now_us;
}

void fake_advance_us(uint64_t us)
{
    run_until(s_now_us + us);
}

void fake_advance_ms(uint32_t ms)
{
    run_until(s_now_us + (uint64_t)ms * 1000u);
}

int64_t esp_timer_get_time(void)
{
    return (int64_t)s_now_us;
}

void esp_rom_delay_us(uint32_t us)
{
    run_until(s_now_us + us);
}

/* ---- violations and fatal errors ---- */

static int s_violations;
static char s_last_violation[256];

void fake_violation(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(s_last_violation, sizeof(s_last_violation), format, args);
    va_end(args);
    s_violations++;
    printf("  VIOLATION at %llu us: %s\n", (unsigned long long)s_now_us, s_last_violation);
}

int fake_violations(void)
{
    return s_violations;
}

const char *fake_last_violation(void)
{
    return s_last_violation;
}

void fake_fatal(const char *format, ...)
{
    char text[256];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    printf("FATAL at %llu us: %s\n", (unsigned long long)s_now_us, text);
    fflush(stdout);
    exit(2);
}

/* ---- log ---- */

static char s_log[LOG_LINES][LOG_LINE_LEN];
static int s_log_count;

void fake_log(char level, const char *tag, const char *format, ...)
{
    char text[LOG_LINE_LEN - 32]; /* leaves room for the level and tag */
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    snprintf(s_log[s_log_count % LOG_LINES], LOG_LINE_LEN, "%c %.24s: %s", level, tag, text);
    s_log_count++;
    if (getenv("BNO08X_TEST_LOG") != NULL) {
        printf("  [%8llu us] %c %s: %s\n", (unsigned long long)s_now_us, level, tag, text);
    }
}

bool fake_log_contains(const char *text)
{
    const int first = (s_log_count > LOG_LINES) ? s_log_count - LOG_LINES : 0;
    for (int i = first; i < s_log_count; i++) {
        if (strstr(s_log[i % LOG_LINES], text) != NULL) {
            return true;
        }
    }
    return false;
}

void fake_log_clear(void)
{
    s_log_count = 0;
}

const char *esp_err_to_name(esp_err_t code)
{
    switch (code) {
    case ESP_OK: return "ESP_OK";
    case ESP_FAIL: return "ESP_FAIL";
    case ESP_ERR_NO_MEM: return "ESP_ERR_NO_MEM";
    case ESP_ERR_INVALID_ARG: return "ESP_ERR_INVALID_ARG";
    case ESP_ERR_INVALID_STATE: return "ESP_ERR_INVALID_STATE";
    case ESP_ERR_INVALID_SIZE: return "ESP_ERR_INVALID_SIZE";
    case ESP_ERR_NOT_FOUND: return "ESP_ERR_NOT_FOUND";
    case ESP_ERR_NOT_SUPPORTED: return "ESP_ERR_NOT_SUPPORTED";
    case ESP_ERR_TIMEOUT: return "ESP_ERR_TIMEOUT";
    default: return "UNKNOWN";
    }
}

/* ---- heap ---- */

static long s_heap_outstanding;

void *heap_caps_calloc(size_t n, size_t size, uint32_t caps)
{
    (void)caps;
    void *p = calloc(n, size);
    if (p != NULL) {
        s_heap_outstanding++;
    }
    return p;
}

void heap_caps_free(void *ptr)
{
    if (ptr != NULL) {
        s_heap_outstanding--;
        free(ptr);
    }
}

long fake_heap_outstanding(void)
{
    return s_heap_outstanding;
}

/* ---- GPIO ---- */

typedef struct {
    int level; /* last level written (outputs) */
    gpio_mode_t mode;
    bool pullup;
    gpio_int_type_t intr_type;
    bool intr_enabled;
    gpio_isr_t isr;
    void *isr_arg;
    bool held;
    gpio_int_type_t wakeup_type; /* gpio_wakeup_enable(), or GPIO_INTR_DISABLE */
} fake_pin_t;

static fake_pin_t s_pins[NUM_PINS];
static bool s_isr_service;
static bool s_deep_sleep_hold;
static bool s_in_isr;
static bool s_sleep_gpio_wakeup;

static bool level_wanted(const fake_pin_t *p, int level)
{
    return (p->intr_type == GPIO_INTR_LOW_LEVEL && level == 0) ||
           (p->intr_type == GPIO_INTR_HIGH_LEVEL && level == 1);
}

/* A level interrupt fires while the level lasts: on the real chip one that is
 * still enabled when its ISR returns fires again at once, forever. */
static void fire_level_isr(int pin)
{
    fake_pin_t *p = &s_pins[pin];
    if (!s_isr_service || !p->intr_enabled || p->isr == NULL ||
        !level_wanted(p, gpio_get_level((gpio_num_t)pin))) {
        return;
    }
    s_in_isr = true;
    p->isr(p->isr_arg);
    s_in_isr = false;
    if (p->intr_enabled && level_wanted(p, gpio_get_level((gpio_num_t)pin))) {
        fake_violation("level interrupt on pin %d still enabled after its ISR: it would fire forever", pin);
        p->intr_enabled = false;
    }
}

static fake_pin_t *pin_or_fail(gpio_num_t pin, const char *function)
{
    if ((int)pin < 0 || (int)pin >= NUM_PINS) {
        fake_violation("%s() on invalid pin %d", function, (int)pin);
        return NULL;
    }
    return &s_pins[pin];
}

esp_err_t gpio_config(const gpio_config_t *config)
{
    if (config == NULL || config->pin_bit_mask == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int pin = 0; pin < NUM_PINS; pin++) {
        if (config->pin_bit_mask & (1ULL << pin)) {
            fake_pin_t *p = &s_pins[pin];
            if ((config->mode & GPIO_MODE_OUTPUT) && !GPIO_IS_VALID_OUTPUT_GPIO(pin)) {
                return ESP_ERR_INVALID_ARG;
            }
            p->mode = config->mode;
            p->pullup = config->pull_up_en == GPIO_PULLUP_ENABLE;
            p->intr_type = config->intr_type;
            p->intr_enabled = config->intr_type != GPIO_INTR_DISABLE; /* as gpio_config() does */
        }
    }
    return ESP_OK;
}

esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_set_level");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (p->held) {
        return ESP_OK; /* a held pad ignores writes */
    }
    const int new_level = level ? 1 : 0;
    if (new_level != p->level) {
        p->level = new_level;
        fake_hub_pin_written((int)pin, new_level);
    }
    return ESP_OK;
}

int gpio_get_level(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_get_level");
    if (p == NULL) {
        return 0;
    }
    if (fake_hub_drives_pin((int)pin)) {
        return fake_hub_pin_level((int)pin);
    }
    return p->level;
}

esp_err_t gpio_intr_enable(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_intr_enable");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    p->intr_enabled = true;
    fire_level_isr((int)pin);
    return ESP_OK;
}

esp_err_t gpio_intr_disable(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_intr_disable");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    p->intr_enabled = false;
    return ESP_OK;
}

esp_err_t gpio_wakeup_enable(gpio_num_t pin, gpio_int_type_t intr_type)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_wakeup_enable");
    if (p == NULL || (intr_type != GPIO_INTR_LOW_LEVEL && intr_type != GPIO_INTR_HIGH_LEVEL)) {
        return ESP_ERR_INVALID_ARG; /* as on the chip: light sleep wakes on a level only */
    }
    if (p->intr_type != intr_type) {
        /* The real function also sets the pin's interrupt type. */
        fake_violation("gpio_wakeup_enable() on pin %d changes its interrupt type", (int)pin);
    }
    p->wakeup_type = intr_type;
    return ESP_OK;
}

esp_err_t gpio_wakeup_disable(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_wakeup_disable");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    p->wakeup_type = GPIO_INTR_DISABLE;
    return ESP_OK;
}

esp_err_t esp_sleep_enable_gpio_wakeup(void)
{
    s_sleep_gpio_wakeup = true;
    return ESP_OK;
}

int fake_gpio_wakeup_type(int pin)
{
    return (int)s_pins[pin].wakeup_type;
}

bool fake_sleep_gpio_wakeup_enabled(void)
{
    return s_sleep_gpio_wakeup;
}

esp_err_t gpio_install_isr_service(int flags)
{
    (void)flags;
    if (s_isr_service) {
        return ESP_ERR_INVALID_STATE;
    }
    s_isr_service = true;
    return ESP_OK;
}

esp_err_t gpio_isr_handler_add(gpio_num_t pin, gpio_isr_t handler, void *arg)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_isr_handler_add");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_isr_service) {
        return ESP_ERR_INVALID_STATE;
    }
    p->isr = handler;
    p->isr_arg = arg;
    return ESP_OK;
}

esp_err_t gpio_isr_handler_remove(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_isr_handler_remove");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    p->isr = NULL;
    p->isr_arg = NULL;
    return ESP_OK;
}

esp_err_t gpio_hold_en(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_hold_en");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    p->held = true;
    return ESP_OK;
}

esp_err_t gpio_hold_dis(gpio_num_t pin)
{
    fake_pin_t *p = pin_or_fail(pin, "gpio_hold_dis");
    if (p == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    p->held = false;
    return ESP_OK;
}

void gpio_deep_sleep_hold_en(void)
{
    s_deep_sleep_hold = true;
}

void fake_gpio_input_changed(int pin, int level)
{
    fake_pin_t *p = &s_pins[pin];
    const bool falling = level == 0;
    const bool edge_wanted = p->intr_type == GPIO_INTR_ANYEDGE ||
                             (falling ? p->intr_type == GPIO_INTR_NEGEDGE : p->intr_type == GPIO_INTR_POSEDGE);
    if (s_isr_service && p->intr_enabled && edge_wanted && p->isr != NULL) {
        s_in_isr = true;
        p->isr(p->isr_arg);
        s_in_isr = false;
    }
    fire_level_isr(pin);
}

int fake_gpio_level(int pin)
{
    return gpio_get_level((gpio_num_t)pin);
}

bool fake_gpio_is_output(int pin)
{
    return (s_pins[pin].mode & GPIO_MODE_OUTPUT) != 0;
}

bool fake_gpio_has_pullup(int pin)
{
    return s_pins[pin].pullup;
}

bool fake_gpio_held(int pin)
{
    return s_pins[pin].held;
}

bool fake_gpio_deep_sleep_hold(void)
{
    return s_deep_sleep_hold;
}

bool fake_gpio_isr_added(int pin)
{
    return s_pins[pin].isr != NULL;
}

/* ---- SPI ---- */

struct fake_spi_device {
    bool in_use;
    spi_host_device_t host;
    spi_device_interface_config_t config;
    bool bus_acquired;
};

static bool s_bus_initialized[NUM_HOSTS];
static struct fake_spi_device s_devices[MAX_DEVICES];
static int s_spi_fail_next;
/* SCLK idles low from spi_bus_initialize() until the first mode-3 transfer
 * (one bus is enough for these tests). */
static bool s_sclk_idle_high;

esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *config, spi_dma_chan_t dma)
{
    (void)dma;
    if ((int)host < 0 || (int)host >= NUM_HOSTS || config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_bus_initialized[host]) {
        return ESP_ERR_INVALID_STATE;
    }
    if (config->max_transfer_sz != 0 && config->max_transfer_sz < 1024) {
        fake_violation("SPI bus max_transfer_sz %d is too small for SHTP", config->max_transfer_sz);
    }
    s_bus_initialized[host] = true;
    s_sclk_idle_high = false;
    return ESP_OK;
}

esp_err_t spi_bus_free(spi_host_device_t host)
{
    if ((int)host < 0 || (int)host >= NUM_HOSTS || !s_bus_initialized[host]) {
        return ESP_ERR_INVALID_STATE;
    }
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (s_devices[i].in_use && s_devices[i].host == host) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    s_bus_initialized[host] = false;
    return ESP_OK;
}

esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *config,
                             spi_device_handle_t *handle)
{
    if ((int)host < 0 || (int)host >= NUM_HOSTS || config == NULL || handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_bus_initialized[host]) {
        return ESP_ERR_INVALID_STATE;
    }
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (!s_devices[i].in_use) {
            /* The BNO08x datasheet: SPI mode 3, SCLK at most 3 MHz. */
            if (config->mode != 3) {
                fake_violation("SPI mode %d; the BNO08x needs mode 3", config->mode);
            }
            if (config->clock_speed_hz <= 0 || config->clock_speed_hz > 3000000) {
                fake_violation("SPI clock %d Hz; the BNO08x allows at most 3 MHz", config->clock_speed_hz);
            }
            s_devices[i] = (struct fake_spi_device){.in_use = true, .host = host, .config = *config};
            *handle = &s_devices[i];
            return ESP_OK;
        }
    }
    return ESP_ERR_NO_MEM;
}

esp_err_t spi_bus_remove_device(spi_device_handle_t handle)
{
    if (handle == NULL || !handle->in_use) {
        return ESP_ERR_INVALID_ARG;
    }
    handle->in_use = false;
    return ESP_OK;
}

esp_err_t spi_device_acquire_bus(spi_device_handle_t handle, TickType_t wait)
{
    (void)wait;
    if (handle == NULL || !handle->in_use) {
        return ESP_ERR_INVALID_ARG;
    }
    if (handle->bus_acquired) {
        fake_violation("SPI bus acquired twice");
    }
    handle->bus_acquired = true;
    return ESP_OK;
}

void spi_device_release_bus(spi_device_handle_t handle)
{
    if (handle == NULL || !handle->bus_acquired) {
        fake_violation("SPI bus released without being acquired");
        return;
    }
    handle->bus_acquired = false;
}

esp_err_t spi_device_polling_transmit(spi_device_handle_t handle, spi_transaction_t *t)
{
    if (handle == NULL || !handle->in_use || t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!handle->bus_acquired) {
        fake_violation("SPI transfer without acquiring the bus");
    }
    if (s_spi_fail_next > 0) {
        s_spi_fail_next--;
        return ESP_FAIL;
    }
    if (t->length % 8 != 0 || (t->rxlength != 0 && t->rxlength != t->length)) {
        fake_violation("SPI transfer of %zu bits (rx %zu bits)", t->length, t->rxlength);
        return ESP_ERR_INVALID_ARG;
    }
    const size_t n = t->length / 8;
    fake_hub_spi_exchange((const uint8_t *)t->tx_buffer, (uint8_t *)t->rx_buffer, n);
    if (handle->config.mode == 3) {
        s_sclk_idle_high = true;
    }
    /* At 3 MHz a byte takes about 2.7 us. */
    run_until(s_now_us + ((uint64_t)n * 8u * 1000000u) / (uint64_t)handle->config.clock_speed_hz);
    return ESP_OK;
}

bool fake_spi_sclk_idle_high(void)
{
    return s_sclk_idle_high;
}

bool fake_spi_bus_initialized(int host)
{
    return s_bus_initialized[host];
}

int fake_spi_devices(void)
{
    int n = 0;
    for (int i = 0; i < MAX_DEVICES; i++) {
        n += s_devices[i].in_use;
    }
    return n;
}

void fake_spi_fail_next(int count)
{
    s_spi_fail_next = count;
}

/* ---- tasks ---- */

struct fake_task {
    bool exists;
    TaskFunction_t fn;
    void *arg;
    const char *name;
    uint32_t stack_size;
    UBaseType_t priority;
    BaseType_t core;
    uint32_t notifications;
};

static struct fake_task s_tasks[MAX_TASKS];
static int s_task_count;
static struct fake_task s_main_task = {.exists = true, .name = "main"};
static struct fake_task *s_current; /* task being run by fake_run_tasks(), or NULL */
static jmp_buf s_task_exit;         /* where a running task goes when it blocks or is deleted */
static bool s_fail_next_task_create;

BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char *name, uint32_t stack_size, void *arg,
                                   UBaseType_t priority, TaskHandle_t *created, BaseType_t core)
{
    if (s_fail_next_task_create) {
        s_fail_next_task_create = false;
        return pdFAIL;
    }
    if (s_task_count >= MAX_TASKS) {
        fake_fatal("too many tasks");
    }
    struct fake_task *t = &s_tasks[s_task_count++];
    *t = (struct fake_task){.exists = true,
                            .fn = fn,
                            .arg = arg,
                            .name = name,
                            .stack_size = stack_size,
                            .priority = priority,
                            .core = core};
    if (created != NULL) {
        *created = t;
    }
    return pdPASS;
}

void vTaskDelete(TaskHandle_t task)
{
    struct fake_task *t = (task == NULL) ? s_current : task;
    if (t == NULL || t == &s_main_task) {
        fake_fatal("vTaskDelete() of the test's main task");
    }
    t->exists = false;
    if (t == s_current) {
        longjmp(s_task_exit, 1);
    }
}

void vTaskDelay(TickType_t ticks)
{
    if (s_in_isr) {
        fake_fatal("vTaskDelay() in an ISR");
    }
    run_until(s_now_us + (uint64_t)ticks * 1000u);
}

TickType_t xTaskGetTickCount(void)
{
    return (TickType_t)(s_now_us / 1000u);
}

TaskHandle_t xTaskGetCurrentTaskHandle(void)
{
    return (s_current != NULL) ? s_current : &s_main_task;
}

uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t timeout)
{
    (void)timeout;
    struct fake_task *t = s_current;
    if (t == NULL) {
        fake_fatal("ulTaskNotifyTake() outside a task");
    }
    if (t->notifications == 0) {
        longjmp(s_task_exit, 1); /* blocks: hand control back to fake_run_tasks() */
    }
    const uint32_t value = t->notifications;
    t->notifications = clear_on_exit ? 0 : value - 1;
    return value;
}

static void notify(TaskHandle_t task)
{
    if (task == NULL || task == &s_main_task) {
        fake_fatal("notification sent to an invalid task");
    }
    if (!task->exists) {
        fake_violation("notification sent to deleted task %s", task->name);
        return;
    }
    task->notifications++;
}

BaseType_t xTaskNotifyGive(TaskHandle_t task)
{
    notify(task);
    return pdPASS;
}

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *higher_priority_task_woken)
{
    notify(task);
    if (higher_priority_task_woken != NULL) {
        *higher_priority_task_woken = pdTRUE;
    }
}

static struct fake_task *next_ready_task(void)
{
    for (int i = 0; i < s_task_count; i++) {
        if (s_tasks[i].exists && s_tasks[i].notifications > 0) {
            return &s_tasks[i];
        }
    }
    return NULL;
}

/*
 * Each run starts the task function from the top. That matches a task whose
 * loop starts by waiting for a notification and keeps no state in locals
 * across iterations, as the component's service task does.
 */
static int s_runs;

static bool run_ready_tasks(void)
{
    if (s_current != NULL) {
        return false;
    }
    /* volatile: both live across setjmp()/longjmp() */
    volatile bool ran = false;
    for (;;) {
        struct fake_task *volatile t = next_ready_task();
        if (t == NULL) {
            return ran;
        }
        if (++s_runs > TASK_RUN_LIMIT) {
            fake_fatal("task %s never stops running", t->name);
        }
        s_current = t;
        if (setjmp(s_task_exit) == 0) {
            t->fn(t->arg);
            fake_fatal("task %s returned instead of deleting itself", s_current->name);
        }
        s_current = NULL;
        ran = true;
    }
}

void fake_run_tasks(void)
{
    if (fake_lock_depth() != 0) {
        fake_fatal("fake_run_tasks() while the component lock is held");
    }
    run_ready_tasks();
}

TaskHandle_t fake_last_task(void)
{
    return (s_task_count > 0) ? &s_tasks[s_task_count - 1] : NULL;
}

fake_task_info_t fake_task_info(TaskHandle_t task)
{
    fake_task_info_t info = {0};
    if (task != NULL) {
        info.exists = task->exists;
        info.name = task->name;
        info.stack_size = task->stack_size;
        info.priority = task->priority;
        info.core = task->core;
        info.notifications = task->notifications;
    }
    return info;
}

void fake_fail_next_task_create(void)
{
    s_fail_next_task_create = true;
}

/* ---- semaphores ---- */

static SemaphoreHandle_t s_recursive_mutex;

static SemaphoreHandle_t sem_init(StaticSemaphore_t *s, bool dynamic, bool recursive)
{
    *s = (struct fake_sem){.in_use = true, .dynamic = dynamic, .recursive = recursive};
    return s;
}

static void check_sem(SemaphoreHandle_t sem, const char *function)
{
    if (sem == NULL || !sem->in_use) {
        fake_fatal("%s() on a deleted or missing semaphore", function);
    }
}

SemaphoreHandle_t xSemaphoreCreateBinary(void)
{
    StaticSemaphore_t *s = heap_caps_calloc(1, sizeof(*s), 0);
    return (s != NULL) ? sem_init(s, true, false) : NULL;
}

SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *buffer)
{
    return sem_init(buffer, false, false);
}

SemaphoreHandle_t xSemaphoreCreateRecursiveMutexStatic(StaticSemaphore_t *buffer)
{
    s_recursive_mutex = sem_init(buffer, false, true);
    return s_recursive_mutex;
}

void vSemaphoreDelete(SemaphoreHandle_t sem)
{
    check_sem(sem, "vSemaphoreDelete");
    sem->in_use = false;
    if (sem->dynamic) {
        heap_caps_free(sem);
    }
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, TickType_t timeout)
{
    check_sem(sem, "xSemaphoreTake");
    if (s_in_isr) {
        fake_fatal("xSemaphoreTake() in an ISR");
    }
    const uint64_t deadline = (timeout == portMAX_DELAY) ? UINT64_MAX : s_now_us + (uint64_t)timeout * 1000u;
    for (;;) {
        if (sem->count > 0) {
            sem->count--;
            return pdTRUE;
        }
        const uint64_t next = fake_hub_next_event_us();
        if (next != UINT64_MAX && next <= deadline) {
            if (next > s_now_us) {
                s_now_us = next;
            }
            fake_hub_run_events(s_now_us);
            continue;
        }
        /* Nothing the hub does will give it. Only a task could. */
        if (timeout == portMAX_DELAY) {
            if (!run_ready_tasks() && sem->count == 0) {
                fake_fatal("waiting forever on a semaphore nothing will give");
            }
            continue;
        }
        s_now_us = deadline;
        return pdFALSE;
    }
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t sem)
{
    check_sem(sem, "xSemaphoreGive");
    if (sem->count > 0) {
        return pdFALSE;
    }
    sem->count = 1;
    return pdTRUE;
}

BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t sem, BaseType_t *higher_priority_task_woken)
{
    if (!s_in_isr) {
        fake_violation("xSemaphoreGiveFromISR() outside an ISR");
    }
    BaseType_t given = xSemaphoreGive(sem);
    if (given == pdTRUE && higher_priority_task_woken != NULL) {
        *higher_priority_task_woken = pdTRUE;
    }
    return given;
}

BaseType_t xSemaphoreTakeRecursive(SemaphoreHandle_t sem, TickType_t timeout)
{
    (void)timeout;
    check_sem(sem, "xSemaphoreTakeRecursive");
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    if (sem->depth > 0 && sem->owner != me) {
        fake_fatal("the component lock is held by another task; this would block");
    }
    sem->owner = me;
    sem->depth++;
    return pdTRUE;
}

BaseType_t xSemaphoreGiveRecursive(SemaphoreHandle_t sem)
{
    check_sem(sem, "xSemaphoreGiveRecursive");
    if (sem->depth == 0 || sem->owner != xTaskGetCurrentTaskHandle()) {
        fake_violation("component lock released by a task that does not hold it");
        return pdFALSE;
    }
    if (--sem->depth == 0) {
        sem->owner = NULL;
    }
    return pdTRUE;
}

int fake_lock_depth(void)
{
    return (s_recursive_mutex != NULL) ? s_recursive_mutex->depth : 0;
}

/* ---- reset ---- */

void fake_reset(void)
{
    s_now_us = 0;
    s_violations = 0;
    s_last_violation[0] = '\0';
    s_log_count = 0;
    s_heap_outstanding = 0;

    memset(s_pins, 0, sizeof(s_pins));
    for (int pin = 0; pin < NUM_PINS; pin++) {
        s_pins[pin].level = 1; /* pulled up until driven */
    }
    s_isr_service = false;
    s_deep_sleep_hold = false;
    s_in_isr = false;
    s_sleep_gpio_wakeup = false;

    memset(s_bus_initialized, 0, sizeof(s_bus_initialized));
    memset(s_devices, 0, sizeof(s_devices));
    s_spi_fail_next = 0;

    memset(s_tasks, 0, sizeof(s_tasks));
    s_task_count = 0;
    s_current = NULL;
    s_fail_next_task_create = false;
    s_runs = 0;
    s_main_task.notifications = 0;

    fake_hub_reset_model();
}
