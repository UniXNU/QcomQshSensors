/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-kernel HID report descriptors, report packing, atomic proximity/ALS state, and dispatch
 * for SM8550 ADSP/SSC QSH sensors (Accel, Gyro, Mag, ALS, Proximity, Orientation). */
#include <stddef.h>
#include <stdint.h>
#include "fuxi_sensors_hid.h"
#include "SensorsHid.h"
#include "QcomQshAlsHidCore.h"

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
static QcomQshAlsSampleSinkFn gAlsSampleSink;
static volatile int gProxState;
static volatile uint32_t gAlsLux;
static uint32_t gAlsLastLux;
static uint32_t gAlsLastRawAdc;
static uint32_t gAlsCacheSeq;   /* Seqlock: 0 = no sample yet, odd = writing, even >= 2 = valid */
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

void qcom_qsh_als_set_sample_sink(QcomQshAlsSampleSinkFn sink)
{
    __atomic_store_n(&gAlsSampleSink, sink, __ATOMIC_RELEASE);
}

static void als_cache_store(uint32_t lux, uint32_t raw_adc)
{
    const uint32_t s = __atomic_load_n(&gAlsCacheSeq, __ATOMIC_RELAXED) & ~1u;
    const uint32_t odd = s + 1u;
    const uint32_t even = (odd + 1u == 0u) ? 2u : (odd + 1u);
    __atomic_store_n(&gAlsCacheSeq, odd, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastLux, lux, __ATOMIC_RELAXED);
    __atomic_store_n(&gAlsLastRawAdc, raw_adc, __ATOMIC_RELAXED);
    __atomic_store_n(&gAlsCacheSeq, even, __ATOMIC_RELEASE);
}

static int als_cache_load(uint32_t *lux, uint32_t *raw_adc)
{
    for (unsigned attempt = 0u; attempt < 4u; ++attempt) {
        const uint32_t s1 = __atomic_load_n(&gAlsCacheSeq, __ATOMIC_ACQUIRE);
        if (s1 == 0u) return 0;
        if ((s1 & 1u) != 0u) continue;
        const uint32_t l = __atomic_load_n(&gAlsLastLux, __ATOMIC_RELAXED);
        const uint32_t r = __atomic_load_n(&gAlsLastRawAdc, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gAlsCacheSeq, __ATOMIC_RELAXED) == s1) {
            *lux = l;
            *raw_adc = r;
            return 1;
        }
    }
    return 0;
}

void qcom_qsh_als_wake_replay(void)
{
    uint32_t lux = 0u, raw_adc = 0u;
    if (!als_cache_load(&lux, &raw_adc)) return;
    QcomQshAlsSampleSinkFn sample_sink = __atomic_load_n(&gAlsSampleSink, __ATOMIC_ACQUIRE);
    if (sample_sink) {
        const QcomQshAlsSample sample = {
            .lux = lux,
            .raw_adc = raw_adc,
            .flags = QCOM_QSH_ALS_FLAG_FORCE_REPLAY,
        };
        sample_sink(&sample);
    } else {
        void (*als_sink)(uint32_t) = __atomic_load_n(&gAlsDirectSink, __ATOMIC_ACQUIRE);
        if (als_sink) als_sink(qcom_qsh_als_lux_to_mlux(lux));
    }
}

#ifdef QCOM_QSH_TEST_HOOKS
void fuxi_sensors_als_reset(void)
{
    __atomic_store_n(&gAlsCacheSeq, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLux, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastLux, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastRawAdc, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsSampleSink, (QcomQshAlsSampleSinkFn)NULL, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsDirectSink, (void (*)(uint32_t))NULL, __ATOMIC_RELEASE);
}
#endif

/* ---- Lock-free 512-entry 19.2 MHz QTimer Gyro ring for camera OIS+EIS ---- */
typedef struct QcomQshGyroRingSlot {
    uint64_t seq;             /* Seqlock: 0 = empty, odd = writing, even = ((pos >> 9) + 1) << 1 */
    QcomQshGyroSample sample; /* 24 B -> total slot = 32 B (512 * 32 = 16 KiB) */
} QcomQshGyroRingSlot;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(QcomQshGyroSample) == 24u, "QcomQshGyroSample ABI must remain 24 bytes");
_Static_assert(sizeof(QcomQshGyroRingSlot) == 32u, "QcomQshGyroRingSlot must be 32 bytes");
_Static_assert(QCOM_QSH_GYRO_RING_SIZE == 512u && (QCOM_QSH_GYRO_RING_SIZE & QCOM_QSH_GYRO_RING_MASK) == 0u,
               "QCOM_QSH_GYRO_RING_SIZE must be power-of-two 512");
#endif

static QcomQshGyroRingSlot gGyroRing[QCOM_QSH_GYRO_RING_SIZE];
static uint64_t gGyroWriteCount;
static QcomQshGyroDirectSinkFn gCamGyroSink;
static void *gCamGyroSinkCtx;
static uint32_t gCamGyroSinkSeq;
static fuxi_sensors_camera_gyro_demand_fn gCamGyroDemandHandler;
static uint64_t gCamGyroDemandPacked;
static QcomQshGyroReadStats gGyroReads;

static uint64_t pack_cam_gyro_demand(uint32_t interval_us, uint32_t batch_us, int enable)
{
    return ((uint64_t)(enable ? 1u : 0u) << 48) |
           ((uint64_t)(batch_us & 0xffffffu) << 24) |
           (uint64_t)(interval_us & 0xffffffu);
}

static int gyro_slot_read(const QcomQshGyroRingSlot *slot, QcomQshGyroSample *out, uint64_t *out_seq)
{
    for (unsigned attempt = 0u; attempt < 4u; ++attempt) {
        const uint64_t s1 = __atomic_load_n(&slot->seq, __ATOMIC_ACQUIRE);
        if (s1 == 0ull) return 0;
        if ((s1 & 1ull) != 0ull) continue; /* Writer currently modifying this slot. */
        QcomQshGyroSample tmp;
        tmp.qtimer_ticks = __atomic_load_n(&slot->sample.qtimer_ticks, __ATOMIC_RELAXED);
        tmp.wx_q16       = __atomic_load_n(&slot->sample.wx_q16, __ATOMIC_RELAXED);
        tmp.wy_q16       = __atomic_load_n(&slot->sample.wy_q16, __ATOMIC_RELAXED);
        tmp.wz_q16       = __atomic_load_n(&slot->sample.wz_q16, __ATOMIC_RELAXED);
        tmp.status       = __atomic_load_n(&slot->sample.status, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint64_t s2 = __atomic_load_n(&slot->seq, __ATOMIC_RELAXED);
        if (s1 == s2) {
            *out = tmp;
            if (out_seq) *out_seq = s1;
            return 1;
        }
    }
    return 0;
}

void fuxi_sensors_gyro_push(uint64_t qtimer_ticks, int32_t wx_q16, int32_t wy_q16, int32_t wz_q16, int32_t status)
{
    const uint64_t pos = __atomic_load_n(&gGyroWriteCount, __ATOMIC_RELAXED);
    const uint32_t idx = (uint32_t)(pos & QCOM_QSH_GYRO_RING_MASK);
    const uint64_t seq_odd = ((pos >> 9) << 1) + 1ull;
    const uint64_t seq_even = seq_odd + 1ull;
    const uint32_t norm_status = (status >= 0 && status <= 3) ? (uint32_t)status : 0u;
    QcomQshGyroRingSlot *slot = &gGyroRing[idx];

    /* Mark slot odd (write-in-progress) strictly BEFORE updating payload fields. */
    __atomic_store_n(&slot->seq, seq_odd, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&slot->sample.qtimer_ticks, qtimer_ticks, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->sample.wx_q16, wx_q16, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->sample.wy_q16, wy_q16, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->sample.wz_q16, wz_q16, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->sample.status, norm_status, __ATOMIC_RELAXED);
    __atomic_store_n(&slot->seq, seq_even, __ATOMIC_RELEASE);
    __atomic_store_n(&gGyroWriteCount, pos + 1ull, __ATOMIC_RELEASE);

    /* Invoke optional direct camera sink with a consistent (fn, ctx) snapshot. */
    QcomQshGyroDirectSinkFn sink = NULL;
    void *sink_ctx = NULL;
    for (unsigned attempt = 0u; attempt < 4u; ++attempt) {
        const uint32_t s1 = __atomic_load_n(&gCamGyroSinkSeq, __ATOMIC_ACQUIRE);
        if ((s1 & 1u) != 0u) continue;
        sink = __atomic_load_n(&gCamGyroSink, __ATOMIC_RELAXED);
        sink_ctx = __atomic_load_n(&gCamGyroSinkCtx, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gCamGyroSinkSeq, __ATOMIC_RELAXED) == s1) break;
        sink = NULL;
        sink_ctx = NULL;
    }
    if (sink) {
        const QcomQshGyroSample sample = {
            .qtimer_ticks = qtimer_ticks,
            .wx_q16 = wx_q16,
            .wy_q16 = wy_q16,
            .wz_q16 = wz_q16,
            .status = norm_status,
        };
        sink(sink_ctx, &sample);
    }
}

void fuxi_sensors_gyro_ring_reset(void)
{
    __atomic_store_n(&gGyroWriteCount, 0ull, __ATOMIC_RELEASE);
    for (unsigned i = 0u; i < QCOM_QSH_GYRO_RING_SIZE; ++i) {
        __atomic_store_n(&gGyroRing[i].seq, 0ull, __ATOMIC_RELAXED);
        __atomic_store_n(&gGyroRing[i].sample.qtimer_ticks, 0ull, __ATOMIC_RELAXED);
        __atomic_store_n(&gGyroRing[i].sample.wx_q16, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&gGyroRing[i].sample.wy_q16, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&gGyroRing[i].sample.wz_q16, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&gGyroRing[i].sample.status, 0u, __ATOMIC_RELAXED);
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

void qcom_qsh_gyro_set_camera_sink(QcomQshGyroDirectSinkFn fn, void *ctx)
{
    const uint32_t s = __atomic_load_n(&gCamGyroSinkSeq, __ATOMIC_RELAXED) & ~1u;
    __atomic_store_n(&gCamGyroSinkSeq, s + 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&gCamGyroSink, fn, __ATOMIC_RELAXED);
    __atomic_store_n(&gCamGyroSinkCtx, fn ? ctx : NULL, __ATOMIC_RELAXED);
    __atomic_store_n(&gCamGyroSinkSeq, s + 2u, __ATOMIC_RELEASE);
}

void fuxi_sensors_gyro_set_demand_handler(fuxi_sensors_camera_gyro_demand_fn handler)
{
    __atomic_store_n(&gCamGyroDemandHandler, handler, __ATOMIC_RELEASE);
    if (handler) {
        const uint64_t packed = __atomic_load_n(&gCamGyroDemandPacked, __ATOMIC_ACQUIRE);
        if ((packed >> 48) & 1ull) {
            const uint32_t batch_us = (uint32_t)((packed >> 24) & 0xffffffull);
            const uint32_t interval_us = (uint32_t)(packed & 0xffffffull);
            (void)handler(interval_us, batch_us, 1);
        }
    }
}

int qcom_qsh_gyro_camera_demand(uint32_t interval_us, uint32_t batch_us, int enable)
{
    uint32_t eff_interval = 0u;
    uint32_t eff_batch = 0u;
    const int eff_en = enable ? 1 : 0;
    if (eff_en) {
        eff_interval = interval_us ? interval_us : QCOM_QSH_GYRO_CAMERA_DEFAULT_INTERVAL_US;
        if (eff_interval < QCOM_QSH_GYRO_CAMERA_MIN_INTERVAL_US) {
            eff_interval = QCOM_QSH_GYRO_CAMERA_MIN_INTERVAL_US;
        }
        if (eff_interval > QCOM_QSH_GYRO_CAMERA_MAX_INTERVAL_US) {
            eff_interval = QCOM_QSH_GYRO_CAMERA_MAX_INTERVAL_US;
        }
        eff_batch = batch_us > QCOM_QSH_GYRO_CAMERA_MAX_BATCH_US
            ? QCOM_QSH_GYRO_CAMERA_MAX_BATCH_US : batch_us;
    }
    __atomic_store_n(&gCamGyroDemandPacked, pack_cam_gyro_demand(eff_interval, eff_batch, eff_en), __ATOMIC_RELEASE);
    fuxi_sensors_camera_gyro_demand_fn handler = __atomic_load_n(&gCamGyroDemandHandler, __ATOMIC_ACQUIRE);
    if (!handler) {
        return eff_en ? -19 : 0;
    }
    return handler(eff_interval, eff_batch, eff_en);
}

static uint32_t gyro_read_empty(uint64_t start, uint64_t end, uint64_t oldest, uint64_t newest)
{
    uint32_t *const n = end < oldest ? &gGyroReads.before : start > newest ? &gGyroReads.after : &gGyroReads.between;
    __atomic_fetch_add(n, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&gGyroReads.empty_start, start, __ATOMIC_RELAXED);
    __atomic_store_n(&gGyroReads.empty_end, end, __ATOMIC_RELAXED);
    __atomic_store_n(&gGyroReads.empty_newest, newest, __ATOMIC_RELAXED);
    return 0u;
}

void qcom_qsh_gyro_read_stats(QcomQshGyroReadStats *out)
{
    out->pushed = __atomic_load_n(&gGyroWriteCount, __ATOMIC_RELAXED);
    out->reads = __atomic_load_n(&gGyroReads.reads, __ATOMIC_RELAXED);
    out->copied = __atomic_load_n(&gGyroReads.copied, __ATOMIC_RELAXED);
    out->before = __atomic_load_n(&gGyroReads.before, __ATOMIC_RELAXED);
    out->after = __atomic_load_n(&gGyroReads.after, __ATOMIC_RELAXED);
    out->between = __atomic_load_n(&gGyroReads.between, __ATOMIC_RELAXED);
    out->empty_start = __atomic_load_n(&gGyroReads.empty_start, __ATOMIC_RELAXED);
    out->empty_end = __atomic_load_n(&gGyroReads.empty_end, __ATOMIC_RELAXED);
    out->empty_newest = __atomic_load_n(&gGyroReads.empty_newest, __ATOMIC_RELAXED);
}

uint32_t qcom_qsh_gyro_read_window(uint64_t t_start_ticks, uint64_t t_end_ticks,
                                   QcomQshGyroSample *out, uint32_t max_out)
{
    if (!out || max_out == 0u || t_start_ticks > t_end_ticks) return 0u;
    __atomic_fetch_add(&gGyroReads.reads, 1u, __ATOMIC_RELAXED);
    const uint64_t head = __atomic_load_n(&gGyroWriteCount, __ATOMIC_ACQUIRE);
    if (head == 0ull) return gyro_read_empty(t_start_ticks, t_end_ticks, 0ull, 0ull);
    const uint64_t available = head < (uint64_t)QCOM_QSH_GYRO_RING_SIZE ? head : (uint64_t)QCOM_QSH_GYRO_RING_SIZE;
    const uint64_t oldest = head - available;
    uint32_t copied = 0u;
    uint64_t first_ticks = 0ull, last_ticks = 0ull;
    for (uint64_t pos = oldest; pos < head && copied < max_out; ++pos) {
        const uint64_t expected_seq = ((pos >> 9) + 1ull) << 1;
        QcomQshGyroSample s;
        uint64_t got_seq = 0ull;
        if (!gyro_slot_read(&gGyroRing[pos & QCOM_QSH_GYRO_RING_MASK], &s, &got_seq)) continue;
        if (got_seq != expected_seq) continue; /* Overwritten by a newer lap during scan. */
        if (first_ticks == 0ull) first_ticks = s.qtimer_ticks;
        last_ticks = s.qtimer_ticks;
        if (s.qtimer_ticks >= t_start_ticks && s.qtimer_ticks <= t_end_ticks) {
            out[copied++] = s;
        }
    }
    if (copied == 0u) return gyro_read_empty(t_start_ticks, t_end_ticks, first_ticks, last_ticks);
    __atomic_fetch_add(&gGyroReads.copied, copied, __ATOMIC_RELAXED);
    return copied;
}

int qcom_qsh_gyro_latest(QcomQshGyroSample *out)
{
    if (!out) return 0;
    for (unsigned retry = 0u; retry < 4u; ++retry) {
        const uint64_t head = __atomic_load_n(&gGyroWriteCount, __ATOMIC_ACQUIRE);
        if (head == 0ull) return 0;
        const uint64_t pos = head - 1ull;
        const uint64_t expected_seq = ((pos >> 9) + 1ull) << 1;
        uint64_t got_seq = 0ull;
        if (gyro_slot_read(&gGyroRing[pos & QCOM_QSH_GYRO_RING_MASK], out, &got_seq) &&
            got_seq == expected_seq) {
            return 1;
        }
    }
    return 0;
}

uint32_t qcom_qsh_gyro_sequence(void)
{
    return (uint32_t)__atomic_load_n(&gGyroWriteCount, __ATOMIC_ACQUIRE);
}

#ifdef QCOM_QSH_TEST_HOOKS
void fuxi_sensors_gyro_test_set_slot_seq(uint32_t slot_idx, uint64_t seq)
{
    __atomic_store_n(&gGyroRing[slot_idx & QCOM_QSH_GYRO_RING_MASK].seq, seq, __ATOMIC_RELEASE);
}
#endif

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
        const uint32_t lux = v0 > 0 ? qcom_qsh_als_clamp_value((uint32_t)v0) : 0u;
        const uint32_t raw_adc = v1 > 0 ? qcom_qsh_als_clamp_value((uint32_t)v1) : 0u;
        __atomic_store_n(&gAlsLux, lux, __ATOMIC_RELEASE);
        als_cache_store(lux, raw_adc);
        QcomQshAlsSampleSinkFn sample_sink = __atomic_load_n(&gAlsSampleSink, __ATOMIC_ACQUIRE);
        if (sample_sink) {
            const QcomQshAlsSample sample = {
                .lux = lux,
                .raw_adc = raw_adc,
                .flags = 0u,
            };
            sample_sink(&sample);
        }
        void (*als_sink)(uint32_t) = __atomic_load_n(&gAlsDirectSink, __ATOMIC_ACQUIRE);
        if (als_sink) als_sink(qcom_qsh_als_lux_to_mlux(lux));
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
            const uint32_t lux = v0 > 0 ? qcom_qsh_als_clamp_value((uint32_t)v0) : 0u;
            for (unsigned b = 0; b < 4; ++b) r[1 + b] = (uint8_t)(lux >> (8 * b));
            n = 5;
        } else {
            const int32_t a[3] = {scaled(v0), scaled(v1), scaled(v2)};
            for (unsigned i = 0; i < 3; ++i)
                for (unsigned b = 0; b < 4; ++b) r[1 + 4 * i + b] = (uint8_t)((uint32_t)a[i] >> (8 * b));
            n = 13;
        }
        sink(__atomic_load_n(&gSinkContext[kind], __ATOMIC_ACQUIRE), r, n);
    } else if (kind != FUXI_SENSOR_LIGHT ||
               (!__atomic_load_n(&gAlsSampleSink, __ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&gAlsDirectSink, __ATOMIC_ACQUIRE))) {
        gUnbound++;
    }

    uint64_t now_ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
    if (now_ns >= gNextSummary) {
        gNextSummary = now_ns + 30000000000ull;
        printf("[sensors] hid samples accel %u (%d %d %d) gyro %u mag %u light %u (%d) prox %u (%d) unbound %u\n", gCount[0], gLast[0][0],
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
