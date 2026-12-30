/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026, UniXNU contributors. All rights reserved. */
/* The device orientation. CoreMotion's motion capabilities are chosen by the product-id, which stays J120's: hardware type 62 has the
 * capability "the orientation comes from the always-on processor", so CLOrientationNotifier (in backboardd, also in locationd) waits for
 * orientation events (type 10, usage 0x64 + state) of the HID service 0x20/0x8a. The sensor hub computes it: its device_orient sensor
 * reports 0 upright (y up), 1 turned 90 degrees counter-clockwise (x up), 2 upside down, 3 turned clockwise (x down), -1 unknown, and only
 * when it changes; lying flat keeps the last one. */
#ifndef SENSORS_ORIENT_H
#define SENSORS_ORIENT_H

/* UIDeviceOrientation's order: the event's usage is 0x64 + state. */
enum {SNO_UNKNOWN = 0, SNO_PORTRAIT = 1, SNO_UPSIDE_DOWN = 2, SNO_LANDSCAPE_LEFT = 3, SNO_LANDSCAPE_RIGHT = 4, SNO_FACE_UP = 5,
      SNO_FACE_DOWN = 6, SNO_STATES = 7};

/* The hub's state in iOS's order. */
static inline int sno_from_hub(int state)
{
    return state == 0 ? SNO_PORTRAIT : state == 1 ? SNO_LANDSCAPE_LEFT : state == 2 ? SNO_UPSIDE_DOWN : state == 3 ? SNO_LANDSCAPE_RIGHT
                                                                                                                : SNO_UNKNOWN;
}
#endif
