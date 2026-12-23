// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native SM8550 ADSP Raise-to-Wake (lift-to-view) state machine for Xiaomi 13 (fuxi).
// Runs directly on the ADSP 25 Hz accelerometer (iOS Q16 g frame: face-up z=-1g, portrait upright y=-1g)
// with ADSP proximity pocket rejection; triggers native internal wake pulse (zero USB emulation).
#ifndef FUXI_RAISE_TO_WAKE_CORE_H
#define FUXI_RAISE_TO_WAKE_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FUXI_RTW_G            65536LL
#define FUXI_RTW_GRACE_MS     800ULL   /* ignore putting phone down right after lock */
#define FUXI_RTW_REST_HOLD_MS 240ULL   /* resting pose duration required to arm */
#define FUXI_RTW_LIFT_MAX_MS  1800ULL  /* max transition time from rest to viewing angle */
#define FUXI_RTW_VIEW_HOLD_MS 80ULL    /* steady hold in viewing pose (~2-3 samples @ 25 Hz) */
#define FUXI_RTW_COOLDOWN_MS  1500ULL  /* minimum interval between wake pulses */

enum {
    FUXI_RTW_WAIT_REST = 0,
    FUXI_RTW_ARMED     = 1,
    FUXI_RTW_LIFTING   = 2,
    FUXI_RTW_DISARMED  = 3,
};

typedef struct {
    uint8_t  display_on;
    uint8_t  prox_near;
    uint8_t  state;
    uint8_t  _pad;
    uint64_t sleep_ms;
    uint64_t last_wake_ms;
    uint64_t rest_since_ms;
    uint64_t left_rest_ms;
    uint64_t view_since_ms;
    uint32_t wake_pulses;
    uint32_t pocket_rejects;
} FuxiRaiseToWake;

static inline void fuxi_rtw_init(FuxiRaiseToWake *s) {
    s->display_on = 1;
    s->prox_near = 0;
    s->state = FUXI_RTW_WAIT_REST;
    s->_pad = 0;
    s->sleep_ms = 0;
    s->last_wake_ms = 0;
    s->rest_since_ms = 0;
    s->left_rest_ms = 0;
    s->view_since_ms = 0;
    s->wake_pulses = 0;
    s->pocket_rejects = 0;
}

static inline void fuxi_rtw_set_display(FuxiRaiseToWake *s, int on, uint64_t now_ms) {
    s->display_on = on ? 1u : 0u;
    s->state = FUXI_RTW_WAIT_REST;
    s->rest_since_ms = 0;
    s->left_rest_ms = 0;
    s->view_since_ms = 0;
    if (!on) s->sleep_ms = now_ms;
}

static inline void fuxi_rtw_set_proximity(FuxiRaiseToWake *s, int near) {
    s->prox_near = near ? 1u : 0u;
}

static inline int64_t fuxi_rtw_abs64(int64_t v) { return v < 0 ? -v : v; }

/* Resting pose (not currently held up for viewing): flat on desk, hanging down, face-down, or sideways. */
static inline int fuxi_rtw_is_rest(int32_t x, int32_t y, int32_t z) {
    const int64_t ax = fuxi_rtw_abs64(x), az = fuxi_rtw_abs64(z);
    if (az >= 52429LL && y > -29491LL) return 1; /* |z| >= 0.80g, y > -0.45g (flat) */
    if (y >= 32768LL) return 1;                  /* y >= +0.50g (hanging top-down) */
    if (z >= 29491LL) return 1;                  /* z >= +0.45g (face-down) */
    if (ax >= 49152LL) return 1;                 /* |x| >= 0.75g (sideways) */
    return 0;
}

/* Portrait viewing pose facing user: tilted upright >= ~27 deg, screen facing user, not rolled sideways. */
static inline int fuxi_rtw_is_view(int32_t x, int32_t y, int32_t z) {
    const int64_t ax = fuxi_rtw_abs64(x);
    return (y <= -30146LL) &&                    /* y <= -0.46g (upright portrait) */
           (z <= 16384LL && z >= -57672LL) &&    /* -0.88g <= z <= +0.25g (facing user) */
           (ax <= 27525LL);                      /* |x| <= 0.42g (not sideways) */
}

/* Returns 1 if a clean Raise-to-Wake gesture completed and should wake the display, else 0. */
static inline int fuxi_rtw_on_accel(FuxiRaiseToWake *s, int32_t x, int32_t y, int32_t z, uint64_t now_ms) {
    if (s->display_on) return 0;
    if (s->state == FUXI_RTW_DISARMED) return 0;
    if (now_ms < s->sleep_ms + FUXI_RTW_GRACE_MS) return 0;
    if (s->last_wake_ms && now_ms < s->last_wake_ms + FUXI_RTW_COOLDOWN_MS) return 0;

    /* Reject free-fall or hard shocks (require |a| roughly in [0.74g, 1.50g]). */
    const int64_t g2 = FUXI_RTW_G * FUXI_RTW_G;
    const int64_t norm2 = (int64_t)x * x + (int64_t)y * y + (int64_t)z * z;
    if (norm2 * 100LL < 55LL * g2 || norm2 * 100LL > 225LL * g2) {
        s->view_since_ms = 0;
        return 0;
    }

    const int rest = fuxi_rtw_is_rest(x, y, z);
    const int view = fuxi_rtw_is_view(x, y, z);

    if (s->state == FUXI_RTW_WAIT_REST) {
        if (rest) {
            if (!s->rest_since_ms) s->rest_since_ms = now_ms;
            else if (now_ms - s->rest_since_ms >= FUXI_RTW_REST_HOLD_MS) s->state = FUXI_RTW_ARMED;
        } else {
            s->rest_since_ms = 0;
        }
        return 0;
    }

    if (s->state == FUXI_RTW_ARMED) {
        if (rest) {
            s->left_rest_ms = now_ms;
            return 0;
        }
        s->state = FUXI_RTW_LIFTING;
        s->left_rest_ms = now_ms;
        s->view_since_ms = view ? now_ms : 0;
        return 0;
    }

    /* FUXI_RTW_LIFTING */
    if (rest) {
        s->state = FUXI_RTW_ARMED;
        s->view_since_ms = 0;
        return 0;
    }
    if (now_ms - s->left_rest_ms > FUXI_RTW_LIFT_MAX_MS) {
        s->state = FUXI_RTW_WAIT_REST;
        s->rest_since_ms = 0;
        s->view_since_ms = 0;
        return 0;
    }
    if (!view) {
        s->view_since_ms = 0;
        return 0;
    }
    if (!s->view_since_ms) {
        s->view_since_ms = now_ms;
        return 0;
    }
    if (now_ms - s->view_since_ms < FUXI_RTW_VIEW_HOLD_MS) return 0;

    if (s->prox_near) {
        s->pocket_rejects++;
        s->state = FUXI_RTW_WAIT_REST;
        s->rest_since_ms = 0;
        s->view_since_ms = 0;
        return 0;
    }
    s->state = FUXI_RTW_DISARMED;
    s->last_wake_ms = now_ms;
    s->wake_pulses++;
    return 1;
}

#ifdef __cplusplus
}
#endif
#endif
