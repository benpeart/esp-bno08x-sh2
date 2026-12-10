/*
 * Copyright 2026 Ben Peart
 * SPDX-License-Identifier: Apache-2.0
 *
 * A simulated BNO08x. See fake_hub.h.
 */
#include "fake_hub.h"

#include <string.h>

#include "fake_idf.h"
#include "sh2.h"
#include "sh2_SensorValue.h"

#define NONE UINT64_MAX
#define SHTP_HEADER 4
#define MAX_PACKET 512
#define MAX_QUEUE 32
#define MAX_SCHEDULED 16
#define MOSI_BUFFER 1024

/* SHTP channels and SH-2 report IDs (SH-2 Reference Manual). */
#define CHAN_COMMAND 0
#define CHAN_EXECUTABLE 1
#define CHAN_CONTROL 2
#define CHAN_INPUT 3
#define CHAN_INPUT_WAKE 4
#define EXEC_RESET 1
#define EXEC_ON 2
#define EXEC_SLEEP 3
#define EXEC_RESET_COMPLETE 1
#define RPT_COMMAND_RESP 0xF1
#define RPT_COMMAND_REQ 0xF2
#define RPT_PROD_ID_RESP 0xF8
#define RPT_PROD_ID_REQ 0xF9
#define RPT_BASE_TIMESTAMP 0xFB
#define RPT_GET_FEATURE_RESP 0xFC
#define RPT_SET_FEATURE 0xFD
#define RPT_GET_FEATURE_REQ 0xFE
#define CMD_DCD 0x06
#define CMD_ME_CAL 0x07
#define CMD_DCD_PERIODIC 0x09
#define CMD_INITIALIZE 0x04
#define CMD_UNSOLICITED 0x80

typedef struct {
    uint8_t data[MAX_PACKET];
    uint16_t len;
} packet_t;

typedef struct {
    uint64_t due_us;
    uint8_t sensor;
    uint8_t body[16];
    uint8_t body_len;
} scheduled_t;

static struct {
    bool attached;
    int pin_cs, pin_hintn, pin_rst, pin_wake;
    fake_hub_state_t pub;

    bool in_reset;      /* NRST held low */
    bool booted;
    uint64_t boot_us;   /* when booting finishes, or NONE */
    bool awaiting_first_hint;
    int hint;           /* H_INTN level: 0 = asserted */
    uint64_t hint_us;   /* when H_INTN asserts next, or NONE */
    bool wake_requested;

    packet_t queue[MAX_QUEUE];
    int queued;
    uint8_t out_seq[8];
    uint8_t report_seq;
    uint8_t command_resp_seq;

    /* the transfer in progress (CS low) */
    bool cs_low;
    bool sending;       /* queue[0] is being clocked out */
    bool corrupt;       /* this transfer clocks 0xFF */
    size_t clocked;
    uint8_t mosi[MOSI_BUFFER];

    scheduled_t scheduled[MAX_SCHEDULED];
    int num_scheduled;

    bool silent;
    bool silent_until_reset;
    bool reset_on_set_feature;
    bool corrupt_next;
    bool stability_on_enable;
    uint16_t stability_on_enable_flags;
    uint32_t stability_on_enable_after_us;
    bool stability_after_sleep;
    /* A real BNO085's stability detector reports at its interval even when
     * nothing changes, unless change sensitivity is enabled; each report
     * pulls H_INTN low. Next such report, or NONE. */
    uint64_t detector_next_us;
    uint16_t stability_after_sleep_flags;
    uint32_t stability_after_sleep_after_us;
} h;

static uint64_t now(void)
{
    return fake_now_us();
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ---- H_INTN ---- */

static void set_hint(int level)
{
    if (h.hint == level) {
        return;
    }
    h.hint = level;
    if (level == 0) {
        h.awaiting_first_hint = false;
    }
    if (h.pin_hintn >= 0) {
        fake_gpio_input_changed(h.pin_hintn, level);
    }
}

/* Assert H_INTN after `delay_us` if there is a reason to. */
static void schedule_hint(uint32_t delay_us)
{
    if (!h.booted || h.in_reset || h.cs_low || h.hint == 0) {
        return;
    }
    if (h.queued > 0 || h.wake_requested) {
        const uint64_t at = now() + delay_us;
        if (h.hint_us == NONE || at < h.hint_us) {
            h.hint_us = at;
        }
    }
}

/* ---- output queue ---- */

static void enqueue(uint8_t chan, const uint8_t *payload, size_t len)
{
    if (h.queued >= MAX_QUEUE || len + SHTP_HEADER > MAX_PACKET) {
        fake_fatal("fake hub output queue overflow");
    }
    packet_t *p = &h.queue[h.queued++];
    p->len = (uint16_t)(len + SHTP_HEADER);
    put16(p->data, p->len);
    p->data[2] = chan;
    p->data[3] = h.out_seq[chan]++;
    memcpy(p->data + SHTP_HEADER, payload, len);
    schedule_hint(FAKE_HUB_DATA_HINT_US);
}

static void dequeue(void)
{
    memmove(&h.queue[0], &h.queue[1], sizeof(h.queue[0]) * (size_t)(h.queued - 1));
    h.queued--;
}

/* ---- reset and boot ---- */

static void forget_everything(void)
{
    if (h.silent_until_reset) {
        h.silent = false;
        h.silent_until_reset = false;
    }
    memset(h.pub.features, 0, sizeof(h.pub.features));
    h.pub.cal_config = FAKE_HUB_DEFAULT_CAL_CONFIG;
    h.pub.dcd_autosave = true;
    h.pub.asleep = false;
    h.detector_next_us = NONE;
    h.booted = false;
    h.boot_us = NONE;
    h.queued = 0;
    memset(h.out_seq, 0, sizeof(h.out_seq));
    h.hint_us = NONE;
    h.wake_requested = false;
    h.awaiting_first_hint = true;
    set_hint(1);
}

static void start_boot(void)
{
    h.boot_us = now() + FAKE_HUB_BOOT_US;
}

static void finish_boot(void)
{
    h.boot_us = NONE;
    h.booted = true;
    h.pub.boots++;

    static const uint8_t advert[] = {0x00, 0x01, 0x04, 0x00, 0x00, 0x00, 0x00};
    enqueue(CHAN_COMMAND, advert, sizeof(advert));
    const uint8_t reset_complete = EXEC_RESET_COMPLETE;
    enqueue(CHAN_EXECUTABLE, &reset_complete, 1);
    uint8_t init[16] = {RPT_COMMAND_RESP, h.command_resp_seq++, CMD_INITIALIZE | CMD_UNSOLICITED};
    init[6] = 1; /* r[1]: SH2_INIT_SYSTEM */
    enqueue(CHAN_CONTROL, init, sizeof(init));

    h.hint_us = NONE;
    set_hint(0);
}

/* ---- responses ---- */

static void send_command_response(uint8_t command, uint8_t command_seq, uint8_t status)
{
    if (h.silent) {
        return;
    }
    uint8_t r[16] = {RPT_COMMAND_RESP, h.command_resp_seq++, command, command_seq, 0};
    r[5] = status;
    enqueue(CHAN_CONTROL, r, sizeof(r));
}

static void send_feature(uint8_t sensor)
{
    if (h.silent) {
        return;
    }
    const fake_hub_feature_t *f = &h.pub.features[sensor & 63];
    uint8_t r[17] = {RPT_GET_FEATURE_RESP, sensor, f->flags};
    put16(r + 3, f->change_sensitivity);
    put32(r + 5, f->interval_us);
    put32(r + 9, f->batch_us);
    put32(r + 13, f->sensor_specific);
    enqueue(CHAN_CONTROL, r, sizeof(r));
}

static void send_product_ids(void)
{
    if (h.silent) {
        return;
    }
    uint8_t r[4 * 16] = {0};
    for (int n = 0; n < 4; n++) {
        uint8_t *e = r + n * 16;
        e[0] = RPT_PROD_ID_RESP;
        e[1] = (n == 0) ? 1 : 0; /* reset cause: power-on */
        e[2] = 3;                /* version 3.2.13 */
        e[3] = 2;
        put32(e + 4, FAKE_HUB_PART_NUMBER + (uint32_t)n);
        put32(e + 8, 6); /* build */
        put16(e + 12, 13);
    }
    enqueue(CHAN_CONTROL, r, sizeof(r));
}

static void schedule_report(uint8_t sensor, const uint8_t *body, size_t body_len, uint32_t after_us)
{
    if (h.num_scheduled >= MAX_SCHEDULED || body_len > sizeof(h.scheduled[0].body)) {
        fake_fatal("too many scheduled reports");
    }
    scheduled_t *s = &h.scheduled[h.num_scheduled++];
    s->due_us = now() + after_us;
    s->sensor = sensor;
    memcpy(s->body, body, body_len);
    s->body_len = (uint8_t)body_len;
}

static void send_report(const scheduled_t *s)
{
    if (!h.booted || h.in_reset) {
        return; /* lost with the reset */
    }
    uint8_t payload[5 + 4 + 16] = {RPT_BASE_TIMESTAMP, 0, 0, 0, 0};
    uint8_t *r = payload + 5;
    r[0] = s->sensor;
    r[1] = h.report_seq++;
    r[2] = 0x03; /* accuracy: high, delay high bits 0 */
    r[3] = 0;
    memcpy(r + 4, s->body, s->body_len);
    const uint8_t chan = (h.pub.features[s->sensor & 63].flags & FAKE_FEAT_WAKE) ? CHAN_INPUT_WAKE : CHAN_INPUT;
    enqueue(chan, payload, 5 + 4 + (size_t)s->body_len);
}

/* ---- requests from the host ---- */

static void handle_control(const uint8_t *p, size_t n)
{
    switch (p[0]) {
    case RPT_PROD_ID_REQ:
        send_product_ids();
        break;
    case RPT_SET_FEATURE: {
        if (n < 17) {
            fake_violation("short Set Feature (%zu bytes)", n);
            return;
        }
        const uint8_t sensor = p[1] & 63;
        h.pub.set_feature_count[sensor]++;
        if (h.reset_on_set_feature) {
            h.reset_on_set_feature = false;
            forget_everything();
            start_boot();
            return;
        }
        fake_hub_feature_t *f = &h.pub.features[sensor];
        f->flags = p[2];
        f->change_sensitivity = get16(p + 3);
        f->interval_us = get32(p + 5);
        f->batch_us = get32(p + 9);
        f->sensor_specific = get32(p + 13);
        send_feature(sensor);
        if (sensor == SH2_STABILITY_DETECTOR) {
            const bool periodic = f->interval_us != 0 && !(f->flags & FAKE_FEAT_CHANGE_SENSITIVITY_ENABLED);
            h.detector_next_us = periodic ? now() + f->interval_us : NONE;
        }
        if (sensor == SH2_STABILITY_DETECTOR && f->interval_us != 0 && h.stability_on_enable) {
            h.stability_on_enable = false;
            fake_hub_queue_stability(h.stability_on_enable_flags, h.stability_on_enable_after_us);
        }
        break;
    }
    case RPT_GET_FEATURE_REQ:
        send_feature(p[1]);
        break;
    case RPT_COMMAND_REQ: {
        if (n < 12) {
            fake_violation("short command request (%zu bytes)", n);
            return;
        }
        const uint8_t seq = p[1];
        const uint8_t command = p[2];
        const uint8_t *param = p + 3;
        switch (command) {
        case CMD_ME_CAL:
            if (param[3] != 0) {
                fake_violation("unexpected ME calibration subcommand %u", param[3]);
                return;
            }
            h.pub.cal_config = (uint8_t)((param[0] ? SH2_CAL_ACCEL : 0) | (param[1] ? SH2_CAL_GYRO : 0) |
                                         (param[2] ? SH2_CAL_MAG : 0) | (param[4] ? SH2_CAL_PLANAR : 0) |
                                         (param[5] ? SH2_CAL_ON_TABLE : 0) | ((param[6] & 3) << 5));
            send_command_response(command, seq, 0);
            break;
        case CMD_DCD_PERIODIC: /* no response */
            h.pub.dcd_autosave = param[0] == 0;
            break;
        case CMD_DCD:
            h.pub.dcd_saves++;
            send_command_response(command, seq, 0);
            break;
        default:
            fake_violation("unexpected command 0x%02x", command);
            break;
        }
        break;
    }
    default:
        fake_violation("unexpected control report 0x%02x", p[0]);
        break;
    }
}

static void handle_host_packet(uint8_t chan, uint8_t seq, const uint8_t *payload, size_t n)
{
    h.pub.host_packets++;
    if (chan >= 8) {
        fake_violation("host packet on channel %u", chan);
        return;
    }
    /* The hub doesn't check the host's sequence numbers: a write the host
     * abandons still uses one up. */
    (void)seq;
    if (n == 0) {
        fake_violation("empty host packet");
        return;
    }

    if (chan == CHAN_EXECUTABLE) {
        switch (payload[0]) {
        case EXEC_RESET:
            h.pub.soft_resets++;
            forget_everything();
            start_boot();
            break;
        case EXEC_ON:
            h.pub.on_commands++;
            h.pub.asleep = false;
            break;
        case EXEC_SLEEP:
            h.pub.sleep_commands++;
            h.pub.asleep = true;
            if (h.stability_after_sleep) {
                h.stability_after_sleep = false;
                fake_hub_queue_stability(h.stability_after_sleep_flags, h.stability_after_sleep_after_us);
            }
            break;
        default:
            fake_violation("unexpected executable command %u", payload[0]);
            break;
        }
    } else if (chan == CHAN_CONTROL) {
        handle_control(payload, n);
    } else {
        fake_violation("host packet on unexpected channel %u", chan);
    }
}

/* ---- pins and SPI ---- */

bool fake_hub_drives_pin(int pin)
{
    return h.attached && pin >= 0 && pin == h.pin_hintn;
}

int fake_hub_pin_level(int pin)
{
    (void)pin;
    return h.hint;
}

static void cs_fell(void)
{
    if (h.in_reset || !h.booted) {
        fake_violation("CS asserted while the hub is %s", h.in_reset ? "in reset" : "booting");
    } else if (h.hint != 0) {
        fake_violation("CS asserted without H_INTN");
    }
    if (!fake_spi_sclk_idle_high()) {
        /* Mode 3: the first rising edge of SCLK would be read as a data bit,
         * shifting the whole transfer (seen on a real BNO085). */
        fake_violation("CS asserted while SCLK idles low");
    }
    h.cs_low = true;
    h.hint_us = NONE;
    set_hint(1);
    h.wake_requested = false;
    h.sending = h.queued > 0;
    h.corrupt = h.corrupt_next;
    h.corrupt_next = false;
    h.clocked = 0;
    memset(h.mosi, 0, sizeof(h.mosi));
}

static void cs_rose(void)
{
    h.cs_low = false;
    if (h.clocked == 0) {
        schedule_hint(FAKE_HUB_DATA_HINT_US);
        return;
    }
    h.pub.transfers++;
    if (h.clocked < SHTP_HEADER) {
        fake_violation("transfer of %zu bytes, shorter than an SHTP header", h.clocked);
    } else {
        if (h.sending && !h.corrupt) {
            if (h.clocked >= h.queue[0].len) {
                dequeue();
            } else {
                fake_violation("host stopped after %zu of the hub's %u bytes", h.clocked, h.queue[0].len);
            }
        }
        const uint16_t host_len = get16(h.mosi) & 0x7FFF;
        if (host_len != 0) {
            if (host_len < SHTP_HEADER || host_len > MOSI_BUFFER) {
                fake_violation("host packet length %u", host_len);
            } else if (h.clocked < host_len) {
                fake_violation("host packet of %u bytes cut off after %zu", host_len, h.clocked);
            } else if (h.mosi[1] & 0x80) {
                fake_violation("host sent a continuation");
            } else {
                handle_host_packet(h.mosi[2], h.mosi[3], h.mosi + SHTP_HEADER, host_len - SHTP_HEADER);
            }
        }
    }
    schedule_hint(FAKE_HUB_DATA_HINT_US);
}

void fake_hub_pin_written(int pin, int level)
{
    if (!h.attached || pin < 0) {
        return;
    }
    if (pin == h.pin_rst) {
        if (level == 0 && !h.in_reset) {
            h.in_reset = true;
            h.pub.pin_resets++;
            forget_everything();
        } else if (level == 1 && h.in_reset) {
            h.in_reset = false;
            if (h.pin_wake >= 0 && fake_gpio_level(h.pin_wake) == 0) {
                fake_violation("PS0/WAKE low when NRST rose (selects the wrong host interface)");
            }
            start_boot();
        }
    } else if (pin == h.pin_wake) {
        if (level == 0) {
            if (h.in_reset || !h.booted || h.awaiting_first_hint) {
                fake_violation("PS0/WAKE pulled low before the first H_INTN after reset");
                return;
            }
            h.wake_requested = true;
            schedule_hint(FAKE_HUB_WAKE_HINT_US);
        }
    } else if (pin == h.pin_cs) {
        if (level == 0) {
            cs_fell();
        } else {
            cs_rose();
        }
    }
}

void fake_hub_spi_exchange(const uint8_t *tx, uint8_t *rx, size_t n)
{
    if (!h.cs_low) {
        /* Ignored by the hub. Allowed only to set SCLK's idle level after
         * spi_bus_initialize(); otherwise it is a CS bug. */
        if (h.attached && fake_spi_sclk_idle_high()) {
            fake_violation("SPI clocked with CS high");
        }
        if (rx != NULL) {
            memset(rx, 0xFF, n);
        }
        return;
    }
    for (size_t i = 0; i < n; i++) {
        const size_t pos = h.clocked + i;
        uint8_t out = 0xFF; /* MISO idles high with no hub, or one in reset */
        if (h.attached && h.booted && !h.in_reset && !h.corrupt) {
            out = (h.sending && pos < h.queue[0].len) ? h.queue[0].data[pos] : 0;
        }
        if (rx != NULL) {
            rx[i] = out;
        }
        if (pos < MOSI_BUFFER) {
            h.mosi[pos] = (tx != NULL) ? tx[i] : 0;
        }
    }
    h.clocked += n;
}

uint64_t fake_hub_next_event_us(void)
{
    if (!h.attached) {
        return NONE;
    }
    uint64_t next = h.boot_us;
    if (h.hint_us < next) {
        next = h.hint_us;
    }
    for (int i = 0; i < h.num_scheduled; i++) {
        if (h.scheduled[i].due_us < next) {
            next = h.scheduled[i].due_us;
        }
    }
    if (h.detector_next_us < next) {
        next = h.detector_next_us;
    }
    return next;
}

void fake_hub_run_events(uint64_t now_us)
{
    if (!h.attached) {
        return;
    }
    if (h.boot_us <= now_us) {
        finish_boot();
    }
    while (h.detector_next_us <= now_us) {
        fake_hub_queue_stability(0, 0); /* "no change" */
        h.detector_next_us += h.pub.features[SH2_STABILITY_DETECTOR].interval_us;
    }
    for (int i = 0; i < h.num_scheduled;) {
        if (h.scheduled[i].due_us <= now_us) {
            const scheduled_t s = h.scheduled[i];
            h.scheduled[i] = h.scheduled[--h.num_scheduled];
            send_report(&s);
        } else {
            i++;
        }
    }
    if (h.hint_us <= now_us) {
        h.hint_us = NONE;
        if (!h.cs_low && h.booted && !h.in_reset && (h.queued > 0 || h.wake_requested)) {
            set_hint(0);
        }
    }
}

/* ---- setup and controls ---- */

void fake_hub_reset_model(void)
{
    memset(&h, 0, sizeof(h));
    h.pin_cs = h.pin_hintn = h.pin_rst = h.pin_wake = -1;
    h.hint = 1;
    h.boot_us = NONE;
    h.hint_us = NONE;
    h.detector_next_us = NONE;
}

void fake_hub_attach(int pin_cs, int pin_hintn, int pin_rst, int pin_wake)
{
    fake_hub_reset_model();
    h.attached = true;
    h.pin_cs = pin_cs;
    h.pin_hintn = pin_hintn;
    h.pin_rst = pin_rst;
    h.pin_wake = pin_wake;
    forget_everything();
    h.in_reset = pin_rst >= 0 && fake_gpio_level(pin_rst) == 0;
    if (!h.in_reset) {
        start_boot(); /* power-on */
    }
}

const fake_hub_state_t *fake_hub(void)
{
    return &h.pub;
}

void fake_hub_reset_now(void)
{
    forget_everything();
    start_boot();
}

void fake_hub_reset_on_next_set_feature(void)
{
    h.reset_on_set_feature = true;
}

void fake_hub_set_silent(bool silent)
{
    h.silent = silent;
    h.silent_until_reset = false;
}

void fake_hub_silent_until_reset(void)
{
    h.silent = true;
    h.silent_until_reset = true;
}

void fake_hub_corrupt_next_transfer(void)
{
    h.corrupt_next = true;
}

void fake_hub_queue_report(uint8_t sensor, const uint8_t *body, size_t body_len, uint32_t after_us)
{
    schedule_report(sensor, body, body_len, after_us);
}

void fake_hub_queue_game_rv(int16_t i, int16_t j, int16_t k, int16_t real, uint32_t after_us)
{
    uint8_t body[8];
    put16(body + 0, (uint16_t)i);
    put16(body + 2, (uint16_t)j);
    put16(body + 4, (uint16_t)k);
    put16(body + 6, (uint16_t)real);
    schedule_report(SH2_GAME_ROTATION_VECTOR, body, sizeof(body), after_us);
}

void fake_hub_queue_stability(uint16_t flags, uint32_t after_us)
{
    uint8_t body[2];
    put16(body, flags);
    schedule_report(SH2_STABILITY_DETECTOR, body, sizeof(body), after_us);
}

void fake_hub_stability_on_enable(uint16_t flags, uint32_t after_us)
{
    h.stability_on_enable = true;
    h.stability_on_enable_flags = flags;
    h.stability_on_enable_after_us = after_us;
}

void fake_hub_stability_after_sleep(uint16_t flags, uint32_t after_us)
{
    h.stability_after_sleep = true;
    h.stability_after_sleep_flags = flags;
    h.stability_after_sleep_after_us = after_us;
}
