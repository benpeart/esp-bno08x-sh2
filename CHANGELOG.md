# Changelog

## 0.1.0 (unreleased)

First release.

- SPI transport for CEVA's SH-2 library v1.4.0 on ESP-IDF 5.3+.
- Service task driven by H_INTN, with decoded sensor and event callbacks.
- Recursive lock for sharing the hub between tasks.
- Sensor enable/disable helpers that track what has been enabled.
- `bno08x_sleep_until_motion()` and `bno08x_hold_pins_for_deep_sleep()` for
  wake-on-motion with ESP deep sleep.
- Local patch to the SH-2 library: requests no longer wait forever for a hub
  that never answers (`CONFIG_BNO08X_SH2_OP_TIMEOUT_MS`).
