/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C11 Ambient Light Sensor (ALS) IOHIDEventService helpers aligned with:
 *   - Qualcomm QSH sns_ambient_light.proto (data[0] = calibrated Lux, data[1] = raw ADC)
 *     for Xiaomi 13 (fuxi, SM8550) sns_tcs3720 / sns_tcs3408
 *   - Apple IOHIDFamily (IOHIDEventService.h / IOHIDEvent.cpp / AppleEmbeddedHIDKeys.h /
 *     IOHIDEventServiceKeys_Private.h)
 *   - CoreBrightness.framework (CBALSNode / CBALSService / CBALSEvent / CBColorFilter /
 *     CBHIDEventManager / CBALSTelemetry)
 *
 * Zero floating-point arithmetic (-mgeneral-regs-only safe) and zero kernel
 * dependencies so host ASan+UBSan unit tests directly verify every path. */
#ifndef QCOM_QSH_ALS_HID_CORE_H
#define QCOM_QSH_ALS_HID_CORE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* AppleVendor ALS HID usages & event type (IOHIDEventTypes / CoreBrightness). */
#define QCOM_QSH_ALS_USAGE_PAGE_APPLE_VENDOR    0xff00u
#define QCOM_QSH_ALS_USAGE_ALS                  0x0004u
#define QCOM_QSH_ALS_EVENT_TYPE_ALS             12u

/* CoreBrightness.framework & AppleEmbeddedHIDKeys.h verified property values:
 * - ALSSensorType = 8: accepted by CBALSNode::useCopyEventOnDisplayWake (bitmask 0xb00:
 *   types 8/9/11) and CBALSTelemetry::setALSService: (types 8/9/11); without "crgb",
 *   CBALSNode::isColorSupported stays false so CBALSNode::copyEvent uses standard type 12.
 * - Placement = 1 (kIOHIDPlacementTypeTop, AppleEmbeddedHIDKeys.h).
 * - Orientation = 1 (kIOHIDOrientationTypeNorth, AppleEmbeddedHIDKeys.h).
 * - SensorLocation = 0x101 (257: front ALS in CBColorFilter::isFrontALS:).
 * - Integration times = 99000 / 100000 / 250000 us (exact CBALSNode::initALSProperties
 *   defaults; 100000 us also published by AppleSPUVD6286).
 * - SensorPropertySupported = 1 (kSensorPropertyReportInterval, IOHIDEventServiceKeys_Private.h). */
#define QCOM_QSH_ALS_SENSOR_TYPE                8u
#define QCOM_QSH_ALS_PLACEMENT_FRONT            1u
#define QCOM_QSH_ALS_ORIENTATION_NORTH          1u
#define QCOM_QSH_ALS_LOCATION_FRONT             0x0101u
#define QCOM_QSH_ALS_FAST_INTEGRATION_US        100000u
#define QCOM_QSH_ALS_SUPER_FAST_INTEGRATION_US  99000u
#define QCOM_QSH_ALS_SLOW_INTEGRATION_US        250000u
#define QCOM_QSH_ALS_SENSOR_PROP_REPORT_INT     1u

/* Report interval bounds (us), matching Sm8550Platform QcomAlsHidCore.h and
 * CBHIDEventManager::setALSReportIntervalForService:displayState: (200000 us ON). */
#define QCOM_QSH_ALS_DEFAULT_INTERVAL_US        250000u
#define QCOM_QSH_ALS_MIN_INTERVAL_US            50000u
#define QCOM_QSH_ALS_MAX_INTERVAL_US            5000000u

/* Non-negative signed-32-bit ceiling matching SensorsFixed sfx_lux() (0..0x7fffffff) and
 * IOHIDEventGetIntegerValue() — NO artificial 100k lux clamp, preserving full QSH
 * sns_tcs3720 / sns_tcs3408 dynamic range for direct-sunlight HBM. */
#define QCOM_QSH_ALS_MAX_VALUE                  0x7fffffffu

typedef struct {
    uint32_t ch0;
    uint32_t ch1;
    uint32_t ch2;
    uint32_t ch3;
} QcomQshAlsChannels;

typedef struct {
    uint32_t report_interval_us;
    uint32_t last_lux;
    uint64_t last_dispatch_ms;
    uint8_t  has_dispatched;
} QcomQshAlsHidFilter;

static inline uint32_t qcom_qsh_als_clamp_value(uint32_t v)
{
    return v > QCOM_QSH_ALS_MAX_VALUE ? QCOM_QSH_ALS_MAX_VALUE : v;
}

static inline uint32_t qcom_qsh_als_lux_to_mlux(uint32_t lux)
{
    const uint32_t max_lux = UINT32_MAX / 1000u;
    return lux > max_lux ? (max_lux * 1000u) : (lux * 1000u);
}

static inline uint32_t qcom_qsh_als_mlux_to_lux(uint32_t mlux)
{
    return (uint32_t)(((uint64_t)mlux + 500ull) / 1000ull);
}

static inline uint32_t qcom_qsh_als_clamp_report_interval_us(uint32_t us)
{
    if (us == 0u) return QCOM_QSH_ALS_DEFAULT_INTERVAL_US;
    if (us < QCOM_QSH_ALS_MIN_INTERVAL_US) return QCOM_QSH_ALS_MIN_INTERVAL_US;
    if (us > QCOM_QSH_ALS_MAX_INTERVAL_US) return QCOM_QSH_ALS_MAX_INTERVAL_US;
    return us;
}

/* Maps QSH sns_ambient_light.proto (data[0] = calibrated lux, data[1] = raw_adc) to
 * IOHIDAmbientLightSensorEventData channels (ch0..ch3) without 16-bit/32-bit overflow.
 * ch0 carries the real broadband/clear raw ADC count when reported, or calibrated lux
 * when raw_adc is absent and lux > 0; ch1..ch3 stay 0 (sns_ambient_light reports no RGB). */
static inline void qcom_qsh_als_derive_channels(uint32_t lux, uint32_t raw_adc,
                                                QcomQshAlsChannels *out)
{
    if (!out) return;
    out->ch0 = 0u;
    out->ch1 = 0u;
    out->ch2 = 0u;
    out->ch3 = 0u;
    if (raw_adc > 0u) {
        out->ch0 = qcom_qsh_als_clamp_value(raw_adc);
    } else if (lux > 0u) {
        out->ch0 = qcom_qsh_als_clamp_value(lux);
    }
}

static inline void qcom_qsh_als_hid_filter_init(QcomQshAlsHidFilter *f, uint32_t interval_us)
{
    if (!f) return;
    f->report_interval_us = qcom_qsh_als_clamp_report_interval_us(interval_us);
    f->last_lux = 0u;
    f->last_dispatch_ms = 0u;
    f->has_dispatched = 0u;
}

static inline void qcom_qsh_als_hid_filter_set_interval(QcomQshAlsHidFilter *f, uint32_t interval_us)
{
    if (!f) return;
    f->report_interval_us = qcom_qsh_als_clamp_report_interval_us(interval_us);
}

/* Returns 1 when an ALS IOHIDEvent should be dispatched:
 * always on the first valid sample, on display-wake force_replay, whenever integer lux
 * changes (including direct-sunlight HBM jumps), or once per report interval. */
static inline int qcom_qsh_als_hid_filter_accept(QcomQshAlsHidFilter *f, uint32_t lux,
                                                 uint64_t now_ms, int force_replay)
{
    if (!f) return 0;
    lux = qcom_qsh_als_clamp_value(lux);
    const uint64_t min_ms = (uint64_t)f->report_interval_us / 1000ull;
    if (!f->has_dispatched ||
        force_replay != 0 ||
        lux != f->last_lux ||
        now_ms < f->last_dispatch_ms ||
        (now_ms - f->last_dispatch_ms) >= min_ms) {
        f->has_dispatched = 1u;
        f->last_lux = lux;
        f->last_dispatch_ms = now_ms;
        return 1;
    }
    return 0;
}

/* Matching predicate for IOHIDEventService::copyMatchingEvent(OSDictionary *matching).
 * Accepts NULL matching dict, matching dict without EventType, or EventType == 12 (ALS). */
static inline int qcom_qsh_als_matching_accepts(int has_event_type, uint32_t event_type)
{
    return (!has_event_type || event_type == QCOM_QSH_ALS_EVENT_TYPE_ALS) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* QCOM_QSH_ALS_HID_CORE_H */
