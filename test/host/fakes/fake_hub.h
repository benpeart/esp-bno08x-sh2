/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * A simulated BNO08x on the fake SPI bus and pins, following the datasheet's
 * SPI rules and the SH-2 messages the component uses:
 *
 *  - It boots after NRST rises (or at power-on), queues its start-up
 *    messages (advertisement, "reset complete", unsolicited initialize
 *    response) and asserts H_INTN.
 *  - H_INTN asserts when it has something to send or PS0/WAKE has been
 *    pulled low, and deasserts when CS falls.
 *  - Every transfer is full duplex: while the host clocks its own packet,
 *    the hub clocks out its oldest queued packet.
 *  - It answers product ID requests, Set/Get Feature, the ME calibration
 *    config command, DCD save, and executable-channel reset/on/sleep, and
 *    keeps the resulting state for tests to check. A reset forgets it all.
 *
 * Breaking an SPI rule (CS without H_INTN, WAKE before the first H_INTN
 * after reset, PS0 low when NRST rises, a truncated packet, ...) is recorded
 * with fake_violation().
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FAKE_HUB_BOOT_US 50000u   /* NRST high to first H_INTN */
#define FAKE_HUB_DATA_HINT_US 50u /* data queued to H_INTN */
#define FAKE_HUB_WAKE_HINT_US 150u /* PS0/WAKE low to H_INTN */

/* Defaults after reset. */
#define FAKE_HUB_DEFAULT_CAL_CONFIG 0x07u /* accel, gyro, mag */
#define FAKE_HUB_PART_NUMBER 10004148u

/* Feature flags as sent in Set Feature. */
#define FAKE_FEAT_CHANGE_SENSITIVITY_RELATIVE 0x01u
#define FAKE_FEAT_CHANGE_SENSITIVITY_ENABLED 0x02u
#define FAKE_FEAT_WAKE 0x04u
#define FAKE_FEAT_ALWAYS_ON 0x08u

typedef struct {
    uint8_t flags;
    uint16_t change_sensitivity;
    uint32_t interval_us;
    uint32_t batch_us;
    uint32_t sensor_specific;
} fake_hub_feature_t;

typedef struct {
    fake_hub_feature_t features[64];  /* by sensor ID, as last set (cleared by reset) */
    uint32_t set_feature_count[64];   /* Set Feature commands received, by sensor ID (kept across resets) */
    uint8_t cal_config;               /* SH2_CAL_* bits */
    bool dcd_autosave;
    bool asleep;
    uint32_t dcd_saves;
    uint32_t boots;                   /* completed boots */
    uint32_t pin_resets;              /* NRST pulses */
    uint32_t soft_resets;             /* executable-channel reset commands */
    uint32_t sleep_commands;
    uint32_t on_commands;
    uint32_t host_packets;            /* packets received from the host */
    uint32_t transfers;               /* CS low..high cycles with data clocked */
} fake_hub_state_t;

/** Remove the hub from the bus (as if not fitted). */
void fake_hub_reset_model(void);

/** Fit a hub on these pins (-1 = not connected) and power it on. */
void fake_hub_attach(int pin_cs, int pin_hintn, int pin_rst, int pin_wake);

/** The hub's state, for checks. */
const fake_hub_state_t *fake_hub(void);

/* ---- test controls ---- */

/** The hub resets on its own (watchdog, brown-out) now. */
void fake_hub_reset_now(void);

/** The hub resets when it receives the next Set Feature, losing it. */
void fake_hub_reset_on_next_set_feature(void);

/** Apply requests but send no responses (command, product ID or feature responses). */
void fake_hub_set_silent(bool silent);

/** As fake_hub_set_silent(true), until the hub next resets. */
void fake_hub_silent_until_reset(void);

/** Clock 0xFF for the whole of the next transfer and keep its packet for later. */
void fake_hub_corrupt_next_transfer(void);

/** Queue a sensor report `after_us` from now. `body` is the report after its 4-byte common header. */
void fake_hub_queue_report(uint8_t sensor, const uint8_t *body, size_t body_len, uint32_t after_us);

/** Queue a game rotation vector report (Q14 components). */
void fake_hub_queue_game_rv(int16_t i, int16_t j, int16_t k, int16_t real, uint32_t after_us);

/** Queue a stability detector report (STABILITY_ENTERED / STABILITY_EXITED). */
void fake_hub_queue_stability(uint16_t flags, uint32_t after_us);

/** Send a stability detector report `after_us` after the detector is next enabled. */
void fake_hub_stability_on_enable(uint16_t flags, uint32_t after_us);

/** Send a stability detector report `after_us` after the next sleep command. */
void fake_hub_stability_after_sleep(uint16_t flags, uint32_t after_us);

/* ---- used by fake_idf.c ---- */
bool fake_hub_drives_pin(int pin);
int fake_hub_pin_level(int pin);
void fake_hub_pin_written(int pin, int level);
void fake_hub_spi_exchange(const uint8_t *tx, uint8_t *rx, size_t n);
uint64_t fake_hub_next_event_us(void); /* UINT64_MAX if none */
void fake_hub_run_events(uint64_t now_us);
