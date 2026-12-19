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
} MotionState;

void motion_init(MotionState *m);

/* valid: latest SBUS frame is fresh and not in failsafe/lost-frame state.
 * run:   robot is in HOLD and CH6 is high; otherwise targets return to rest. */
void motion_update(MotionState *m, const sbus_frame_t *frame, int valid, int run, float dt);

#endif /* FULL_MOTION_CMD_H */
