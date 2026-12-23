#ifndef FULL_MOTION_CMD_H
#define FULL_MOTION_CMD_H

#include "sbus.h"
#include "stand.h"

/* RC stick -> balance command mapping with deadband and acceleration limits.
 * All fields are in the units expected by balance_step()/MotionCmd. */
typedef struct
{
    MotionCmd cmd;          /* ramped command currently followed by the controller */
    float target_speed;     /* m/s, before ramp */
    float target_turn;      /* rad/s, before ramp */
    float target_leg;       /* m, before ramp */
    float leg_setpoint;     /* persistent height target; CH3 moves it incrementally */
    float accel, risk, measured_speed, shortest, longest;
    float brake_slope; /* 1/s, selected once per stick release, zero when inactive */
    int feedback;
    float stick_speed; /* held throttle before pose/risk derating */
    float filtered_speed; /* small CH2 changes, independent of the drive ramp */
} MotionState;

/* Capture the last solved pose and actual actuator headroom. */
void motion_observe(MotionState *m, const Balance *b, const Sample *s, const float out[N]);

void motion_init(MotionState *m);

/* valid: latest SBUS frame is fresh and not in failsafe/lost-frame state.
 * run:   robot is in HOLD and CH6 is high; otherwise targets return to rest. */
void motion_update(MotionState *m, const sbus_frame_t *frame, int valid, int run, float dt);

#endif /* FULL_MOTION_CMD_H */
