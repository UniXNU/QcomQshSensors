/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-kernel HID report descriptors, report packing, atomic proximity/ALS state, and dispatch
 * for SM8550 ADSP/SSC QSH sensors (Accel, Gyro, Mag, ALS, Proximity, Orientation). */
#include <stddef.h>
#include <stdint.h>
#include "fuxi_sensors_hid.h"
#include "SensorsHid.h"

extern int printf(const char *, ...);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);

/* Feature report 2: report interval and report latency (us); IOHIDEventDriver writes iOS demand here. */
#define INTERVAL \
    0x85, 0x02, 0x05, 0x20, 0x0a, 0x0e, 0x03, 0x0a, 0x1b, 0x03, 0x15, 0x00, 0x27, 0xff, 0xff, 0xff, 0x7f, 0x55, 0x00, 0x75, 0x20, \
    0x95, 0x02, 0xb1, 0x02
#define AXES(page_usage, x) \
    0x06, 0x00, 0xff, 0x09, page_usage, 0xa1, 0x01, INTERVAL, 0x85, 0x01, 0x05, 0x20, \
    0x0a, (x) & 0xff, (x) >> 8, 0x0a, ((x) + 1) & 0xff, ((x) + 1) >> 8, 0x0a, ((x) + 2) & 0xff, ((x) + 2) >> 8, \
    0x17, 0x00, 0x00, 0x00, 0x80, 0x27, 0xff, 0xff, 0xff, 0x7f, 0x55, 0x0c, 0x75, 0x20, 0x95, 0x03, 0x81, 0x02, 0xc0

static const uint8_t kAccel[] = {AXES(0x03, 0x0453)};
static const uint8_t kGyro[] = {AXES(0x09, 0x0457)};
static const uint8_t kMag[] = {AXES(0x0a, 0x0485)};
/* Ambient Light: AppleVendor 0xff00/0x04 + Sensor page 0x04d1 illuminance (32-bit unsigned lux). */
static const uint8_t kAls[] = {
    0x06, 0x00, 0xff, 0x09, 0x04, 0xa1, 0x01, INTERVAL,
    0x85, 0x01, 0x05, 0x20, 0x0a, 0xd1, 0x04, 0x15, 0x00, 0x27, 0xff, 0xff, 0xff, 0x7f, 0x75, 0x20, 0x95, 0x01, 0x81, 0x02, 0xc0
};
/* Proximity: AppleVendor 0xff00/0x08 + Consumer 0x0c/0x0109 proximity state (0x00 far, 0xff near). */
static const uint8_t kProx[] = {
    0x06, 0x00, 0xff, 0x09, 0x08, 0xa1, 0x01, 0x85, 0x01, 0x05, 0x0c, 0x0a, 0x09, 0x01,
    0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0xc0
};
/* Orientation: one bit per state on vendor usages 0xff0c/0x64..0x6a + 0xff15/0x02 8-byte timestamp. */
static const uint8_t kOrient[] = {
    0x05, 0x20, 0x09, 0x8a, 0xa1, 0x01, 0x85, 0x01, 0x06, 0x0c, 0xff, 0x19, 0x64, 0x29, 0x6a, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x07, 0x81, 0x02, 0x75, 0x01, 0x95, 0x01, 0x81, 0x03,
    0x06, 0x00, 0xff, 0x09, 0x23, 0xa1, 0x00, 0x15, 0x00, 0x26, 0xff, 0x00, 0x06, 0x15, 0xff, 0x09, 0x02,
    0x95, 0x08, 0x75, 0x08, 0x81, 0x02, 0xc0, 0xc0
};

/* Device Motion / Compass: AppleVendor 0xff0c/0x08 + interval feature + 87-byte input payload (88 bytes with report ID 1). */
static const uint8_t kDevMotion[] = {
    0x06, 0x0c, 0xff, 0x09, 0x08, 0xa1, 0x01, INTERVAL,
    0x85, 0x01, 0x06, 0x0c, 0xff, 0x09, 0x08, 0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x57, 0x81, 0x02, 0xc0
};

const uint8_t *fuxi_sensor_descriptor(int kind, size_t *length)
{
    const uint8_t *d = NULL;
    size_t n = 0;
    switch (kind) {
    case FUXI_SENSOR_ACCEL: d = kAccel; n = sizeof kAccel; break;
    case FUXI_SENSOR_GYRO: d = kGyro; n = sizeof kGyro; break;
    case FUXI_SENSOR_MAG: d = kMag; n = sizeof kMag; break;
    case FUXI_SENSOR_LIGHT: d = kAls; n = sizeof kAls; break;
    case FUXI_SENSOR_PROXIMITY: d = kProx; n = sizeof kProx; break;
    case FUXI_SENSOR_ORIENT: d = kOrient; n = sizeof kOrient; break;
    case FUXI_SENSOR_DEVMOTION: d = kDevMotion; n = sizeof kDevMotion; break;
    default: break;
    }
    if (length) *length = n;
    return d;
}

static fuxi_sensor_sink gSink[FUXI_SENSOR_HID_KINDS];
static void *gSinkContext[FUXI_SENSOR_HID_KINDS];
static void (*gAlsDirectSink)(uint32_t mlux);
static volatile int gProxState;
static volatile uint32_t gAlsLux;
static int gOrient = -1, gOrientForced;

int qcom_qsh_proximity_state(void)
{
    return __atomic_load_n(&gProxState, __ATOMIC_ACQUIRE) ? 1 : 0;
}

void qcom_qsh_proximity_set_state(int near)
{
    __atomic_store_n(&gProxState, near ? 1 : 0, __ATOMIC_RELEASE);
}

uint32_t qcom_qsh_als_lux(void)
{
    return __atomic_load_n(&gAlsLux, __ATOMIC_ACQUIRE);
}

void qcom_qsh_als_set_direct_sink(void (*sink)(uint32_t mlux))
{
    __atomic_store_n(&gAlsDirectSink, sink, __ATOMIC_RELEASE);
}

void fuxi_sensor_hid_set_sink(int kind, fuxi_sensor_sink sink, void *context)
{
    if (kind < 0 || kind >= FUXI_SENSOR_HID_KINDS) return;
    __atomic_store_n(&gSinkContext[kind], context, __ATOMIC_RELEASE);
    __atomic_store_n(&gSink[kind], sink, __ATOMIC_RELEASE);
    printf("[sensors] hid device for kind %d %s\n", kind, sink ? "up" : "down");
    if (sink && kind == FUXI_SENSOR_ORIENT) fuxi_sensors_hid_orientation_replay();
}

static fuxi_sensors_demand_fn gDemand;
static uint32_t gCount[FUXI_SENSOR_HID_KINDS], gDispatched, gUnbound;
static int32_t gLast[FUXI_SENSOR_HID_KINDS][3];
static uint64_t gNextSummary;
static const char *const kNames[FUXI_SENSOR_HID_KINDS] = {"accel", "gyro", "mag", "light", "prox", "pressure", "orient", "devmotion"};

int fuxi_sensors_hid_setup(fuxi_sensors_demand_fn demand)
{
    gDemand = demand;
    if (demand) {
        demand(FUXI_SENSOR_PROXIMITY, 1u);
        demand(FUXI_SENSOR_LIGHT, 1u);
    }
    return 0;
}

void fuxi_sensor_hid_feature(int kind, const uint8_t *r, uint32_t length)
{
    static unsigned logged;
    if (!r) return;
    if (length >= 9 && r[0] == 2) { r++; length--; }
    if (kind < 0 || (kind > FUXI_SENSOR_LIGHT && kind != FUXI_SENSOR_DEVMOTION) || length < 4) return;
    const uint32_t us = (uint32_t)r[0] | ((uint32_t)r[1] << 8) | ((uint32_t)r[2] << 16) | ((uint32_t)r[3] << 24);
    if (logged++ < 40) printf("[sensors] hid demand %s every %u us\n", kNames[kind], us);
    if (gDemand) gDemand((unsigned)kind, us);
}

int fuxi_sensors_hid_publish(unsigned kind) { return kind < FUXI_SENSOR_HID_KINDS ? 0 : -1; }

static int32_t scaled(int32_t q16) { return (int32_t)(((int64_t)q16 * 10000) / 65536); }

void fuxi_sensors_hid_dispatch_sample(unsigned kind, uint64_t timestamp, int32_t v0, int32_t v1, int32_t v2)
{
    if (kind >= FUXI_SENSOR_HID_KINDS) return;
    gDispatched++;
    gLast[kind][0] = v0; gLast[kind][1] = v1; gLast[kind][2] = v2;
    if (!gCount[kind]++) printf("[sensors] first %s sample %d %d %d t=%llu\n", kNames[kind], v0, v1, v2, (unsigned long long)timestamp);

    if (kind == FUXI_SENSOR_PROXIMITY) {
        qcom_qsh_proximity_set_state(v0 != 0);
    } else if (kind == FUXI_SENSOR_LIGHT) {
        const uint32_t lux = v0 > 0 ? (uint32_t)v0 : 0u;
        __atomic_store_n(&gAlsLux, lux, __ATOMIC_RELEASE);
        void (*als_sink)(uint32_t) = __atomic_load_n(&gAlsDirectSink, __ATOMIC_ACQUIRE);
        if (als_sink) {
            const uint32_t mlux = lux > 4000000u ? 4000000000u : lux * 1000u;
            als_sink(mlux);
        }
    }

    fuxi_sensor_sink sink = __atomic_load_n(&gSink[kind], __ATOMIC_ACQUIRE);
    if (sink) {
        uint8_t r[13];
        uint32_t n;
        r[0] = 1;
        if (kind == FUXI_SENSOR_PROXIMITY) {
            r[1] = v0 ? 0xffu : 0x00u;
            n = 2;
        } else if (kind == FUXI_SENSOR_LIGHT) {
            const uint32_t lux = v0 > 0 ? (uint32_t)v0 : 0u;
            for (unsigned b = 0; b < 4; ++b) r[1 + b] = (uint8_t)(lux >> (8 * b));
            n = 5;
        } else {
            const int32_t a[3] = {scaled(v0), scaled(v1), scaled(v2)};
            for (unsigned i = 0; i < 3; ++i)
                for (unsigned b = 0; b < 4; ++b) r[1 + 4 * i + b] = (uint8_t)((uint32_t)a[i] >> (8 * b));
            n = 13;
        }
        sink(__atomic_load_n(&gSinkContext[kind], __ATOMIC_ACQUIRE), r, n);
    } else if (kind != FUXI_SENSOR_LIGHT || !__atomic_load_n(&gAlsDirectSink, __ATOMIC_ACQUIRE)) {
        gUnbound++;
    }

    uint64_t now_ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
    if (now_ns >= gNextSummary) {
        gNextSummary = now_ns + 30000000000ull;
        printf("[sensors] samples accel %u (%d %d %d) gyro %u mag %u light %u (%d) prox %u (%d) unbound %u\n", gCount[0], gLast[0][0],
               gLast[0][1], gLast[0][2], gCount[1], gCount[2], gCount[3], gLast[3][0], gCount[4], gLast[4][0], gUnbound);
    }
}

static void orient_stamp(uint8_t out[8])
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    const uint64_t us = ns / 1000ull;
    for (unsigned b = 0; b < 8; ++b) out[b] = (uint8_t)(us >> (8 * b));
}
static void orient_send(fuxi_sensor_sink sink, uint8_t bits)
{
    uint8_t r[10] = {1, bits};
    orient_stamp(r + 2);
    sink(__atomic_load_n(&gSinkContext[FUXI_SENSOR_ORIENT], __ATOMIC_ACQUIRE), r, sizeof r);
}
static void orient_report(int state)
{
    fuxi_sensor_sink sink = __atomic_load_n(&gSink[FUXI_SENSOR_ORIENT], __ATOMIC_ACQUIRE);
    if (!sink || state < 0 || state > 6) return;
    orient_send(sink, (uint8_t)(1u << state));
}

void fuxi_sensors_hid_orientation(int state)
{
    static unsigned logged;
    if (gOrientForced) return;
    __atomic_store_n(&gOrient, state, __ATOMIC_RELEASE);
    if (logged++ < 40) printf("[sensors] orientation %d\n", state);
    orient_report(state);
}

int fuxi_sensors_hid_orientation_last(uint8_t reply[9])
{
    const int state = __atomic_load_n(&gOrient, __ATOMIC_ACQUIRE);
    if (state < 0) return 0;
    reply[0] = (uint8_t)state;
    orient_stamp(reply + 1);
    return 1;
}

void fuxi_sensors_hid_orientation_replay(void)
{
    const int state = __atomic_load_n(&gOrient, __ATOMIC_ACQUIRE);
    fuxi_sensor_sink sink = __atomic_load_n(&gSink[FUXI_SENSOR_ORIENT], __ATOMIC_ACQUIRE);
    if (state < 0 || !sink) return;
    orient_send(sink, 0);
    orient_report(state);
}

void fuxi_sensors_hid_orientation_test(int state)
{
    gOrientForced = 0;
    if (state >= 0 && state <= 6) { fuxi_sensors_hid_orientation(state); gOrientForced = 1; }
}

void fuxi_sensors_set_demand(unsigned kind, uint32_t interval_us)
{
    if (kind >= FUXI_SENSOR_HID_KINDS) return;
    if (gDemand) gDemand(kind, interval_us);
}

void fuxi_sensors_compass_demand(uint32_t interval_us) { fuxi_sensors_set_demand(FUXI_SENSOR_DEVMOTION, interval_us); }

void fuxi_sensors_light(uint32_t out[2])
{
    out[0] = __atomic_load_n(&gAlsLux, __ATOMIC_ACQUIRE);
    out[1] = gCount[FUXI_SENSOR_LIGHT];
}

void fuxi_sensors_hid_dispatch_compass(uint64_t timestamp, const uint8_t report[88])
{
    (void)timestamp;
    fuxi_sensor_sink sink = __atomic_load_n(&gSink[FUXI_SENSOR_DEVMOTION], __ATOMIC_ACQUIRE);
    if (sink && report) {
        sink(__atomic_load_n(&gSinkContext[FUXI_SENSOR_DEVMOTION], __ATOMIC_ACQUIRE), report, 88u);
    }
}

void fuxi_sensors_hid_counts(uint32_t *dispatched, uint32_t *unbound, uint32_t *restamped)
{
    if (dispatched) *dispatched = gDispatched;
    if (unbound) *unbound = gUnbound;
    if (restamped) *restamped = 0;
}

const char *fuxi_sensor_product(int kind)
{
    const SnsHidKind *k = kind >= 0 ? sns_hid_kind((unsigned)kind) : NULL;
    return k ? k->product : "Qcom ADSP Sensor";
}
