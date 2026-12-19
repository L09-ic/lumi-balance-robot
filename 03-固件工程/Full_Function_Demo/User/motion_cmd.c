#include "motion_cmd.h"
#include "motion_config.h"
#include <math.h>

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float approach(float current, float target, float rate, float dt)
{
    float step = rate * dt;
    float delta = target - current;

    if (fabsf(delta) <= step) return target;  /* snap: no accumulation drift */
    return current + (delta > 0.0f ? step : -step);
}

/* Convert one stick axis to -1..+1.
 * positive_low=1: raw below centre gives a positive value (speed / turn).
 * positive_low=0: raw above centre gives a positive value (leg extension).
 * MOTION_STICK_DEADBAND is applied in raw counts before normalisation. */
static float stick_axis(uint16_t raw, int reverse, int positive_low)
{
    int raw_i;
    int distance;
    float sign;
    float span;

    if (raw > (uint16_t)MOTION_RAW_MAX) raw = (uint16_t)MOTION_RAW_MAX;
    if (raw < (uint16_t)MOTION_RAW_MIN) raw = (uint16_t)MOTION_RAW_MIN;
    raw_i = (int)raw;

    if (raw_i < MOTION_RAW_CENTER)
    {
        /* Below centre: positive for a "low = positive" axis (speed/turn),
         * negative for a "high = positive" axis (leg extension). */
        distance = MOTION_RAW_CENTER - raw_i;
        sign = positive_low ? 1.0f : -1.0f;
        span = (float)(MOTION_RAW_CENTER - MOTION_RAW_MIN - MOTION_STICK_DEADBAND);
    }
    else
    {
        distance = raw_i - MOTION_RAW_CENTER;
        sign = positive_low ? -1.0f : 1.0f;
        span = (float)(MOTION_RAW_MAX - MOTION_RAW_CENTER - MOTION_STICK_DEADBAND);
    }
    if (reverse) sign = -sign;

    if (distance <= MOTION_STICK_DEADBAND) return 0.0f;
    return sign * clampf((float)(distance - MOTION_STICK_DEADBAND) / span,
                         -1.0f, 1.0f);
}

void motion_init(MotionState *m)
{
    if (m == NULL) return;
    m->cmd.speed = 0.0f;
    m->cmd.turn = 0.0f;
    m->cmd.leg = MOTION_LEG_CENTER;
    m->cmd.leg_rate = 0.0f;
    m->target_speed = 0.0f;
    m->target_turn = 0.0f;
    m->target_leg = MOTION_LEG_CENTER;
    m->leg_setpoint = MOTION_LEG_CENTER;
}

void motion_update(MotionState *m, const sbus_frame_t *frame, int valid, int run, float dt)
{
    float target_speed = 0.0f;
    float target_turn = 0.0f;
    float target_leg = MOTION_LEG_CENTER;
    float old_leg;
    float turn_cap;
    float speed_for_turn;
    float leg_min;
    float leg_axis = 0.0f;
    int move_requested;
    int moving;

    if (m == NULL) return;
    if (!(dt > 0.0f)) dt = 0.002f;

    if (run && valid && frame != NULL)
    {
        target_speed = stick_axis(frame->ch[MOTION_CH_SPEED - 1U],
                                  MOTION_SPEED_REVERSE, 1) * MOTION_SPEED_MAX;
        target_turn = stick_axis(frame->ch[MOTION_CH_TURN - 1U],
                                 MOTION_TURN_REVERSE, 1) * MOTION_TURN_MAX;
        /* CH3 is incremental because the gimbal self-centres: stick
         * deflection is a height RATE, not an absolute height.  Releasing
         * the stick leaves leg_setpoint wherever the pilot put it. */
        leg_axis = stick_axis(frame->ch[MOTION_CH_LEG - 1U],
                              MOTION_LEG_REVERSE, 0);
        m->leg_setpoint += leg_axis * MOTION_LEG_STICK_RATE * dt;
        m->leg_setpoint = clampf(m->leg_setpoint, MOTION_LEG_MIN, MOTION_LEG_MAX);
        target_leg = m->leg_setpoint;
    }
    else if (run && !valid)
    {
        /* Link lost while moving: stop translation/rotation immediately,
         * but hold the current leg length until the arm state machine stops
         * the drives (it treats SBUS loss as a trip). */
        target_leg = m->cmd.leg;
    }
    else
    {
        /* Not HOLD: CH6 low / idle returns the persistent height to 150 mm. */
        m->leg_setpoint = MOTION_LEG_CENTER;
        target_leg = MOTION_LEG_CENTER;
    }

    /* A motion request (stick outside the deadband, or an existing ramped
     * command that has not decayed yet) requires the 120 mm moving floor:
     * MuJoCo shows 105..116 mm can hit a hip stop during 0.6 m/s^2
     * acceleration/braking.  At rest the full 105..160 mm range is allowed. */
    move_requested = (fabsf(target_speed) > MOTION_STILL_SPEED) ||
                     (fabsf(target_turn) > MOTION_STILL_TURN);
    moving = move_requested ||
             (fabsf(m->cmd.speed) > MOTION_STILL_SPEED) ||
             (fabsf(m->cmd.turn) > MOTION_STILL_TURN);
    leg_min = moving ? MOTION_LEG_MIN_MOVING : MOTION_LEG_MIN;
    target_leg = clampf(target_leg, leg_min, MOTION_LEG_MAX);
    /* Keep the persistent height consistent with the effective moving
     * floor: raising it from 105 to 120 to start driving must stay at 120
     * after stopping, not spring back down when the sticks centre. */
    if (run && valid && frame != NULL && target_leg != m->leg_setpoint)
        m->leg_setpoint = target_leg;

    /* Turn authority is reduced with speed (0.80 at rest, 0.50 at 3 m/s).
     * Use the larger of the requested and already-ramped speed so a turn
     * command during deceleration does not get the low-speed allowance. */
    speed_for_turn = fmaxf(fabsf(target_speed), fabsf(m->cmd.speed));
    turn_cap = MOTION_TURN_MAX - MOTION_TURN_DERATE * speed_for_turn;
    turn_cap = clampf(turn_cap, MOTION_TURN_MIN, MOTION_TURN_MAX);

    target_speed = clampf(target_speed, -MOTION_SPEED_MAX, MOTION_SPEED_MAX);
    target_turn = clampf(target_turn, -turn_cap, turn_cap);

    /* Interlock: never accelerate or turn while the leg is below the moving
     * minimum.  Extend the leg first (0.07 m/s); speed/turn targets stay 0
     * until the leg reaches 120 mm. */
    if (move_requested && m->cmd.leg < MOTION_LEG_MIN_MOVING - 1e-4f)
    {
        target_speed = 0.0f;
        target_turn = 0.0f;
        target_leg = MOTION_LEG_MIN_MOVING;
    }

    m->target_speed = target_speed;
    m->target_turn = target_turn;
    m->target_leg = target_leg;

    old_leg = m->cmd.leg;
    m->cmd.speed = approach(m->cmd.speed, target_speed, MOTION_SPEED_ACCEL, dt);
    m->cmd.turn = approach(m->cmd.turn, target_turn, MOTION_TURN_ACCEL, dt);
    m->cmd.leg = approach(m->cmd.leg, target_leg, MOTION_LEG_RATE, dt);
    m->cmd.leg_rate = (m->cmd.leg - old_leg) / dt;
}
