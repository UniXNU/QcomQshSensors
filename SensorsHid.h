/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-kernel HID service descriptors, IOHIDEventDriver personalities, and event conversion
 * for SM8550 ADSP/SSC QSH sensors (Accelerometer, Gyroscope, Compass/Mag, ALS, Proximity,
 * Pressure, Orientation, Device Motion).
 *
 * Proximity (0xff00/0x08 + Consumer 0x0c/0x0109) stamps Built-In=true, Placement=1 (32-bit),
 * and NeedsHostState=false on both the IOHIDDevice and its child IOHIDEventDriver so
 * backboardd blanks the OLED panel and disables touch during handset calls while keeping
 * the display on in speakerphone mode. */
#ifndef SENSORS_HID_H
#define SENSORS_HID_H
#include <stdint.h>
#include "SensorsCore.h"
#ifdef __cplusplus
extern "C" {
#endif

/* The HID kinds: the 6 direct sensors (0..5), then orientation (6) and device motion / compass (7). */
enum {
    SNS_HID_ORIENT = PaganiSensorPressure + 1,
    SNS_HID_DEVMOTION = PaganiSensorPressure + 2,
    SNS_HID_KINDS = PaganiSensorPressure + 3,
};

enum {
    SNS_HID_EVENT_AMBIENT_LIGHT = 12,
    SNS_HID_EVENT_ACCELEROMETER = 13,
    SNS_HID_EVENT_PROXIMITY = 14,
    SNS_HID_EVENT_GYRO = 20,
    SNS_HID_EVENT_COMPASS = 21,
    SNS_HID_EVENT_PRESSURE = 31,
};
#define SNS_HID_PROXIMITY_NEAR 0x40u    /* kIOHIDProximityDetectionReceiver */

typedef struct {
    uint16_t page, usage;
    const char *product;
    uint32_t placement;                 /* 1 = top/front earpiece; 0 = not set */
    uint8_t needs_host_state_false;     /* 1: emit NeedsHostState=false (required for proximity) */
} SnsHidKind;
const SnsHidKind *sns_hid_kind(unsigned kind);

const uint8_t *sns_hid_descriptor(unsigned kind, uint32_t *length);
uint32_t sns_hid_personalities(uint32_t mask, char *out, uint32_t capacity);

typedef struct {
    uint32_t type;                     /* SNS_HID_EVENT_* */
    int32_t x, y, z;                   /* motion: 16.16; pressure: level 16.16 in x */
    uint32_t level;                    /* ambient light: lux; proximity: raw count */
    uint16_t mask;                     /* proximity detection mask */
    uint32_t sequence;
} SnsHidEvent;
int sns_hid_event(const SnsSample *s, uint32_t sequence, SnsHidEvent *out);

enum { SNS_HID_KEY_REPORT_INTERVAL = 1, SNS_HID_KEY_DETECTION_MODE = 2 };
int sns_hid_demand(unsigned kind, unsigned key, uint64_t value, uint32_t *demand);

uint32_t sns_hid_orient_report(int state, uint8_t out[2]);

/* AppleSPULib user client interface ('ashd') for CoreMotion orientation service. */
#define SNS_HID_SPU_CLIENT 0x61736864u   /* 'ashd' */
#define SNS_HID_SPU_PLUGIN_TYPE "7ACF5332-1A35-4893-87CB-BA64E1887FAE"
#define SNS_HID_SPU_PLUGIN_PATH "AppleSPU.kext/PlugIns/AppleSPULib.plugin"
enum { SNS_HID_SPU_OPEN = 4, SNS_HID_SPU_CLOSE = 5, SNS_HID_SPU_COMMAND = 6, SNS_HID_SPU_CONFIG = 0x20 };
int sns_hid_spu_method(uint32_t selector, uint32_t scalars, uint64_t first_scalar, uint32_t *command);

enum { SNS_HID_NODE_ACCEL = 1, SNS_HID_NODE_GYRO = 2 };
unsigned sns_hid_nodes(unsigned mode, uint32_t published, unsigned wanted);

#ifdef __cplusplus
}
#endif
#endif
