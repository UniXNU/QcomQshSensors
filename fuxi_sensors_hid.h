/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-kernel C ABI between QSH sensor manager and IOKit HID sensor publisher. */
#ifndef FUXI_SENSORS_HID_H
#define FUXI_SENSORS_HID_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Kind indices match direct sensors (0..5), plus SNS_HID_ORIENT (6) and SNS_HID_DEVMOTION (7). */
enum {
    FUXI_SENSOR_ACCEL = 0,
    FUXI_SENSOR_GYRO = 1,
    FUXI_SENSOR_MAG = 2,
    FUXI_SENSOR_LIGHT = 3,
    FUXI_SENSOR_PROXIMITY = 4,
    FUXI_SENSOR_PRESSURE = 5,
    FUXI_SENSOR_ORIENT = 6,
    FUXI_SENSOR_DEVMOTION = 7,
    FUXI_SENSOR_HID_KINDS = 8,
};

typedef void (*fuxi_sensors_demand_fn)(unsigned kind, uint32_t demand);
typedef void (*fuxi_sensor_sink)(void *context, const uint8_t *report, uint32_t length);

int fuxi_sensors_hid_setup(fuxi_sensors_demand_fn demand);
int fuxi_sensors_hid_publish(unsigned kind);
int fuxi_sensors_hid_node(const char *name);
void fuxi_sensors_hid_dispatch_sample(unsigned kind, uint64_t timestamp,
    int32_t value0, int32_t value1, int32_t value2);
void fuxi_sensors_hid_orientation(int state);
int fuxi_sensors_hid_orientation_last(uint8_t reply[9]);
void fuxi_sensors_hid_orientation_replay(void);
void fuxi_sensors_hid_dispatch_compass(uint64_t timestamp, const uint8_t report[88]);
void fuxi_sensors_hid_counts(uint32_t *dispatched, uint32_t *unbound, uint32_t *restamped);

const uint8_t *fuxi_sensor_descriptor(int kind, size_t *length);
const char *fuxi_sensor_product(int kind);
void fuxi_sensor_hid_set_sink(int kind, fuxi_sensor_sink sink, void *context);
void fuxi_sensor_hid_feature(int kind, const uint8_t *report, uint32_t length);
void fuxi_sensors_set_demand(unsigned kind, uint32_t interval_us);
void fuxi_sensors_light(uint32_t out[2]);

/* Pure-kernel atomic proximity & ALS state exports. */
int qcom_qsh_proximity_state(void);          /* 1 = near, 0 = far */
void qcom_qsh_proximity_set_state(int near);
uint32_t qcom_qsh_als_lux(void);
void qcom_qsh_als_set_direct_sink(void (*sink)(uint32_t mlux));

/* Rich ALS sample sink (preserves QSH sns_ambient_light raw_adc + display-wake replay). */
#define QCOM_QSH_ALS_FLAG_FORCE_REPLAY (1u << 0)

typedef struct QcomQshAlsSample {
    uint32_t lux;        /* calibrated ambient illuminance in lux from sns_ambient_light data[0] */
    uint32_t raw_adc;    /* TCS3720/TCS3408 clear/broadband raw ADC from sns_ambient_light data[1] */
    uint32_t flags;      /* QCOM_QSH_ALS_FLAG_* */
} QcomQshAlsSample;

typedef void (*QcomQshAlsSampleSinkFn)(const QcomQshAlsSample *sample);
void qcom_qsh_als_set_sample_sink(QcomQshAlsSampleSinkFn sink);
void qcom_qsh_als_wake_replay(void);

/* Exported kernel-to-kernel direct 400 Hz QTimer Gyro ring for camera EIS (lock-free SPSC/SPMC). */
#define QCOM_QSH_GYRO_RING_SIZE                  512U      /* 1.28 seconds @ 400 Hz (power of 2) */
#define QCOM_QSH_GYRO_RING_MASK                  (QCOM_QSH_GYRO_RING_SIZE - 1U)
#define QCOM_QSH_GYRO_CAMERA_DEFAULT_INTERVAL_US 2500U     /* 400 Hz EIS gyro cadence */
#define QCOM_QSH_GYRO_CAMERA_MIN_INTERVAL_US     2000U     /* 500 Hz safety ceiling matching pick_rate() */
#define QCOM_QSH_GYRO_CAMERA_MAX_INTERVAL_US     1000000U  /* 1 Hz floor */
#define QCOM_QSH_GYRO_CAMERA_MAX_BATCH_US        1000000U

typedef struct QcomQshGyroSample {
    uint64_t qtimer_ticks;   /* Native 19.2 MHz QTimer tick from SnsSample.timestamp (exact CSID 780 clock domain) */
    int32_t  wx_q16;         /* Device ENU angular velocity X in Q16.16 rad/s */
    int32_t  wy_q16;         /* Device ENU angular velocity Y in Q16.16 rad/s */
    int32_t  wz_q16;         /* Device ENU angular velocity Z in Q16.16 rad/s */
    uint32_t status;         /* SnsSample.status (bias-calibrated accuracy 0..3) */
} QcomQshGyroSample;

typedef void (*QcomQshGyroDirectSinkFn)(void *ctx, const QcomQshGyroSample *sample);
typedef int  (*fuxi_sensors_camera_gyro_demand_fn)(uint32_t interval_us, uint32_t batch_us, int enable);

/* 1. Request dedicated camera gyro rate (e.g. 2500 us = 400 Hz, batch_us=0) bypassing kMotionMinIntervalUs=10000.
 *    enable=0 cleanly releases camera demand, restoring normal HID interval or stopping the gyro stream.
 *    Returns 0 on success, negative errno (-19 / -ENODEV) if sensor streaming is not active. */
int qcom_qsh_gyro_camera_demand(uint32_t interval_us, uint32_t batch_us, int enable);

/* 2. Register optional direct callback invoked inside op_sample() for PaganiSensorGyro BEFORE HID dispatch. */
void qcom_qsh_gyro_set_camera_sink(QcomQshGyroDirectSinkFn fn, void *ctx);

/* 3. Lock-free seqlock-protected range read: copies all samples in [t_start_ticks, t_end_ticks]
 *    in chronological order (oldest -> newest). Returns count written (<= max_out). */
uint32_t qcom_qsh_gyro_read_window(uint64_t t_start_ticks, uint64_t t_end_ticks,
                                   QcomQshGyroSample *out, uint32_t max_out);

/* 4. Lock-free snapshot of the most recent gyro sample (returns 1 if valid, 0 if empty). */
int qcom_qsh_gyro_latest(QcomQshGyroSample *out);

/* 5. Monotonic count of committed gyro samples pushed into the ring (0 if empty). */
uint32_t qcom_qsh_gyro_sequence(void);

/* How the window reads went. A read that found nothing is counted by where its window lay relative to the ring's samples. */
typedef struct QcomQshGyroReadStats {
    uint64_t pushed;                         /* samples put into the ring */
    uint32_t reads, copied;                  /* windows asked for, samples given */
    uint32_t before, after, between;         /* empty reads: window older than the ring, newer than its last sample, in a gap */
    uint64_t empty_start, empty_end, empty_newest; /* the last empty read's window and the newest sample then (ticks) */
} QcomQshGyroReadStats;
void qcom_qsh_gyro_read_stats(QcomQshGyroReadStats *out);

/* One text line with the stream's, the requests' and the reads' counters. Returns its length. */
uint32_t qcom_qsh_gyro_status_text(char *out, uint32_t capacity);

/* Internal glue between fuxi_sensors.c and FuxiSensorsHidLog.c. */
void fuxi_sensors_gyro_set_demand_handler(fuxi_sensors_camera_gyro_demand_fn handler);
void fuxi_sensors_gyro_push(uint64_t qtimer_ticks, int32_t wx_q16, int32_t wy_q16, int32_t wz_q16, int32_t status);
void fuxi_sensors_gyro_ring_reset(void);

/* FastRPC reverse file service. */
int fuxi_sensors_rpc_start(uint32_t log_level);
void fuxi_sensors_rpc_log_smmu(const char *tag);

#ifdef __cplusplus
}
#endif
#endif
