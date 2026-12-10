# esp-bno08x-sh2

[![CI](https://github.com/benpeart/esp-bno08x-sh2/actions/workflows/build.yml/badge.svg)](https://github.com/benpeart/esp-bno08x-sh2/actions/workflows/build.yml)

An ESP-IDF component for the BNO080, BNO085 and BNO086 IMUs over SPI. It is
built on **CEVA's official SH-2 library** (v1.4.0, vendored in [`sh2/`](sh2/)),
so every sensor, command and FRS record the hub supports is available. The
component adds:

- an SPI transport for ESP-IDF that follows the BNO08x datasheet (mode 3,
  ≤ 3 MHz, H_INTN-driven transfers, PS0/WAKE handling);
- a background task that services the hub whenever it raises H_INTN, so
  reports arrive in your callback without any polling;
- locking, so several tasks can share the hub safely;
- helpers to put the hub to sleep with a wake-on-motion sensor, and to park
  its pins for ESP deep sleep.

This project is not affiliated with or endorsed by CEVA, Inc.

## Requirements

- ESP-IDF 5.3 or later. Tested on 5.5.1 with ESP32, ESP32-S3 and ESP32-C3 builds.
- A BNO080, BNO085 or BNO086 wired for **SPI**. I²C and UART are not supported.

## Wiring

| BNO08x pin | Connect to | Required |
|---|---|---|
| H_CSN | any output GPIO (`pin_cs`) | yes |
| H_INTN | any input GPIO (`pin_hintn`) | yes |
| SCL/SCK | SPI SCLK (`pin_sclk`) | yes |
| SA0/H_MOSI (DI) | SPI MOSI (`pin_mosi`) | yes |
| SDA/H_MISO | SPI MISO (`pin_miso`) | yes |
| NRST | any output GPIO (`pin_rst`) | strongly recommended |
| PS0/WAKE | any output GPIO (`pin_wake`) | strongly recommended |
| PS1 | 3.3 V | yes (selects SPI) |

PS0 and PS1 must both be high when the hub comes out of reset to select SPI.
On many breakout boards that means closing solder jumpers (often labelled P0
and P1). If you connect `pin_wake`, the component keeps PS0 high through
every reset and only pulls it low to wake the hub before sending a command.

Without `pin_wake`, the hub can only accept a command when it next raises
H_INTN by itself, so commands can be slow or time out while the hub is idle
or asleep. Without `pin_rst`, the component resets the hub with a soft-reset
command, which does not recover a hub that has stopped responding.

For wake from deep sleep, `pin_hintn` must be able to wake the chip: an RTC
GPIO for EXT0 on ESP32, ESP32-S2 and ESP32-S3, or a deep-sleep wakeup GPIO on
other targets.

## Installing

Add it to your project's `main/idf_component.yml`:

```yaml
dependencies:
  esp-bno08x-sh2:
    git: https://github.com/benpeart/esp-bno08x-sh2.git
    version: v0.2.1
```

Or clone this repository into your project's `components/` folder.

## Quick start

```c
#include "bno08x_sh2.h"

static void on_sensor(const sh2_SensorValue_t *value, void *arg)
{
    if (value->sensorId == SH2_GAME_ROTATION_VECTOR) {
        const sh2_RotationVector_t *q = &value->un.gameRotationVector;
        // use q->real, q->i, q->j, q->k
    }
}

void app_main(void)
{
    bno08x_config_t config = BNO08X_CONFIG_DEFAULT();
    config.pin_sclk = 12;
    config.pin_mosi = 11;
    config.pin_miso = 13;
    config.pin_cs = 10;
    config.pin_hintn = 4;
    config.pin_rst = 5;
    config.pin_wake = 6;

    ESP_ERROR_CHECK(bno08x_init(&config, on_sensor, NULL, NULL));
    ESP_ERROR_CHECK(bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, 10000)); // 100 Hz
}
```

See [`examples/basic_spi`](examples/basic_spi) and
[`examples/wake_on_motion`](examples/wake_on_motion).

## How it works

### Callbacks and threads

`bno08x_init()` resets the hub, opens an SH-2 session and confirms the hub
answers by reading its product IDs. By default it then starts a service task
that wakes whenever the hub pulls H_INTN low and reads whatever it has
queued. H_INTN is also set up to wake the chip from light sleep, so with
automatic light sleep (`CONFIG_PM_ENABLE` and tickless idle) reports are
still read as they arrive, not at the next timer wake. This enables the
GPIO light-sleep wake source (`esp_sleep_enable_gpio_wakeup()`).

- The **sensor callback** receives every report, already decoded into a
  `sh2_SensorValue_t`.
- The **event callback** receives SH-2 asynchronous events. `SH2_RESET` means
  the hub has reset (including the reset during `bno08x_init()`) and has
  forgotten every setting.

Both callbacks run on the service task with the hub lock held. Keep them
short, and don't call `sh2_*()` or `bno08x_*()` request functions from them:
CEVA's library cannot start one request while another is in progress. Set a
flag or post to a queue and act on it from your own task.

### Hub resets

The hub can reset on its own (a brown-out, its watchdog), and it then comes
back with every sensor off and its calibration settings at their defaults.
The component sends again everything set through its own functions:
sensor configurations (`bno08x_enable_sensor()`,
`bno08x_set_sensor_config()`), which sensors are calibrated
(`bno08x_set_cal_config()`) and calibration autosave
(`bno08x_set_dcd_autosave()`). The service task does this right after the
reset is reported; without the service task, the next `bno08x_service()`
call does. Settings made by calling `sh2_*()` directly are yours to restore
when the event callback reports `SH2_RESET`.

If you set `service_task = false`, call `bno08x_service()` yourself.
`bno08x_wait_for_data()` blocks until the hub has something to send.

### Using the full SH-2 API

The helpers cover common tasks. Anything else in [`sh2/sh2.h`](sh2/sh2.h) is
available directly, between `bno08x_lock()` and `bno08x_unlock()`:

```c
sh2_SensorMetadata_t meta;
bno08x_lock();
int rc = sh2_getMetadata(SH2_PICKUP_DETECTOR, &meta);
bno08x_unlock();
```

Requests wait for the hub's response. CEVA's library has no time limit for
most of them; this component adds one (2 s by default, set by
`CONFIG_BNO08X_SH2_OP_TIMEOUT_MS`), so a disconnected hub returns
`SH2_ERR_TIMEOUT` instead of blocking forever.

`bno08x_disable_all_sensors()` only knows about sensors enabled through
`bno08x_enable_sensor()` or `bno08x_set_sensor_config()`.

### Sleep and wake on motion

`bno08x_sleep_until_motion()` enables one sensor as a wake-up source (with
the wake-up and always-on flags the SH-2 Reference Manual requires) and sends
the hub its sleep command. While asleep, only always-on sensors run. When the
wake sensor fires, the hub raises H_INTN.

With the stability detector, set `stable_wait_ms` so the function first waits
for the detector's initial report. The detector wakes the host when its state
next changes, so going to sleep while the device is still moving would mean
the next change is "became stable", not motion. In that case the function
returns `ESP_ERR_INVALID_STATE` and leaves the hub awake. The first report
can take a while (0.5 to over 2.5 s on a BNO085 lying still), and one that
arrives after the host has gone to sleep wakes it at once, so allow several
seconds; the wait ends as soon as the report arrives. While it is the wake
sensor, the detector reports changes only.

It also returns `ESP_ERR_INVALID_STATE` if the wake sensor fires while the
hub is going to sleep, because that event has already been consumed and
would not wake the host.

For ESP deep sleep, follow it with `bno08x_hold_pins_for_deep_sleep()`, arm
H_INTN low as the wake-up source and call `esp_deep_sleep_start()`. On the
next boot, `bno08x_init()` releases the pin holds and resets the hub.

Resetting the hub after every wake costs time: on a BNO085, about 170 ms of
reset, reboot and handshake. Set `resume` in the configuration on a
deep-sleep wake (`esp_reset_reason() == ESP_RST_DEEPSLEEP`) and
`bno08x_init()` takes over the hub as it was left instead, in a few
milliseconds: it checks that the hub answers a product ID request and takes
it out of its sleep state. The hub keeps its sensors and settings, including
the wake sensor, which you will usually want to disable. If the hub does not
answer (or has just rebooted), `bno08x_init()` resets it as usual.

Not every part supports every wake sensor. The BNO085 datasheet, for
example, does not list the pickup detector. Check with `sh2_getMetadata()`.

### Diagnostics

`bno08x_get_stats()` returns counts of SPI transfers, SPI errors, writes that
timed out waiting for the hub, transfers whose header read `0xFFFF` (usually
no hub, or a wiring fault), and hub resets (including the one at start-up).

## Tests

[`test/host/`](test/host/) runs the component and CEVA's library, unmodified,
on a PC against a simulated BNO08x. The simulator follows the datasheet's SPI
rules (H_INTN before CS, PS0/WAKE handling around reset, full-duplex
transfers) and answers the SH-2 requests the component uses. Fake ESP-IDF
GPIO, SPI and FreeRTOS run on a simulated clock, so timeouts are checked
exactly and the whole suite takes well under a second. The tests cover
start-up and its failures, sensor configuration, report decoding, hub resets
and the settings restored after them, the service task, sleep and wake on
motion, and parking the pins for deep sleep. After each test the runner also
checks that the lock was released, nothing leaked, and the simulated hub saw
no breach of its SPI rules.

Linux or macOS:

```sh
cmake -S test/host -B build-host -DBNO08X_SANITIZE=ON   # ASan + UBSan, optional
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

Windows (Visual Studio 2022 or its Build Tools, from any PowerShell):

```powershell
.\test\host\run_tests.ps1
```

GitHub Actions runs them on every push and pull request (gcc with sanitizers
on Linux, MSVC on Windows), and builds the examples for several targets and
ESP-IDF versions.

## Limitations

- One hub per application: CEVA's library keeps a single static session.
- SPI only.
- Firmware update (DFU) is not included.

## License

Apache License 2.0; see [LICENSE](LICENSE). The SH-2 library in
[`sh2/`](sh2/) is Copyright CEVA, Inc. and also licensed under Apache 2.0.
See [NOTICE](NOTICE), [`sh2/NOTICE.txt`](sh2/NOTICE.txt), and
[`sh2/UPSTREAM.md`](sh2/UPSTREAM.md) for its origin and the one local change.

CEVA and the CEVA logo are trademarks of CEVA, Inc.
