# Changelog

## 0.2.1 (2026-12-09)

- Fix: with the stability detector as the wake sensor, the hub woke the host
  again at once. The detector also reports at its interval while nothing
  changes, and every report pulls H_INTN low. `bno08x_sleep_until_motion()`
  now has it report changes only.
- Fix: with automatic light sleep, reports were read late and in bursts (a
  100 Hz sensor arrived at about 44 Hz), because an H_INTN edge interrupt
  does not wake the chip, only its next timer does. H_INTN is now a
  light-sleep wake source (`gpio_wakeup_enable()` and
  `esp_sleep_enable_gpio_wakeup()`), which takes a level interrupt: it
  turns itself off when it fires, and the component turns it back on
  before each wait. Deep sleep is unchanged: the wake source is removed
  when the pins are parked.

## 0.2.0 (2026-12-09)

- `bno08x_config_t.resume`: after an ESP deep sleep, `bno08x_init()` takes
  over the hub as it was left instead of resetting it (about 170 ms faster
  on a BNO085), and resets it if it does not answer. Uses a local patch to
  the SH-2 library, `sh2_openNoReset()` (see `sh2/UPSTREAM.md`).
- Fix: the first SPI transfer after `bno08x_init()` was shifted by one bit,
  because SCLK still idled low (the SPI peripheral's default) when CS first
  fell, and the hub read the first rising edge as data. A reset hid it.
  `bno08x_init()` now clocks one byte with CS high to set the idle level
  first, and drives the bus pins high before releasing deep-sleep pad holds.

## 0.1.1 (2026-12-08)

- Host tests ([`test/host/`](test/host/)): the component and CEVA's library
  against a simulated BNO08x, run by GitHub Actions on every push (Linux with
  sanitizers, and Windows).
- A reset command sent with `sh2_devReset()` now leaves PS0/WAKE alone until
  the hub's first H_INTN, as `bno08x_init()` already did. PS0 is also the
  hub's interface-select strap, and a command sent while the hub was still
  rebooting used to pull it low; that command now waits for the hub instead.

## 0.1.0 (2026-12-08)

First release.

- SPI transport for CEVA's SH-2 library v1.4.0 on ESP-IDF 5.3+.
- Service task driven by H_INTN, with decoded sensor and event callbacks.
- Recursive lock for sharing the hub between tasks.
- Sensor enable/disable helpers that track what has been enabled.
- Settings made through the component (sensor configurations, calibration
  sensors, calibration autosave) are sent again automatically after a hub
  reset.
- Calibration helpers: `bno08x_set_cal_config()`, `bno08x_set_dcd_autosave()`,
  `bno08x_save_dcd()`.
- `bno08x_sleep_until_motion()` and `bno08x_hold_pins_for_deep_sleep()` for
  wake-on-motion with ESP deep sleep.
- Local patch to the SH-2 library: requests no longer wait forever for a hub
  that never answers (`CONFIG_BNO08X_SH2_OP_TIMEOUT_MS`).
