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
    m->accel = m->risk = m->measured_speed = 0.f;
    m->feedback = 0;
    m->stick_speed = m->filtered_speed = 0.f;
    m->brake_slope = 0.f;
    m->shortest = m->longest = MOTION_LEG_CENTER;
    m->cmd.speed = 0.0f;
    m->cmd.turn = 0.0f;
    m->cmd.leg = MOTION_LEG_CENTER;
    m->cmd.leg_rate = 0.0f;
    m->target_speed = 0.0f;
    m->target_turn = 0.0f;
    m->target_leg = MOTION_LEG_CENTER;
    m->leg_setpoint = MOTION_LEG_CENTER;
}

/* Use the worst signal, with fast attack and ~250 ms recovery. A brief
 * one-wheel impact should not immediately reapply full throttle. */
void motion_observe(MotionState *m, const Balance *b, const Sample *s, const float out[N])
{
    float risk = (fabsf(s->imu.pitch)/DEG - 4.f)/5.f;
    int i;
    m->feedback = 1;
    m->measured_speed = b->speed;
    m->shortest = fminf(b->length[0], b->length[1]);
    m->longest = fmaxf(b->length[0], b->length[1]);
    risk = fmaxf(risk, (fabsf(s->imu.roll)/DEG - 2.f)/4.f);
    risk = fmaxf(risk, (fabsf(s->imu.wy) - 0.45f)/0.75f);
    risk = fmaxf(risk, (fabsf(s->imu.wx) - 0.45f)/0.75f);
    risk = fmaxf(risk, (m->longest - m->shortest - 0.006f)/0.012f);
    for (i=0; i<N; ++i) {
        float q, margin;
        if (i%3 == 2) continue;
        q = fabsf(s->pos[i])/DEG;
        margin = fminf(q - 27.5f, 83.5f - q);
        risk = fmaxf(risk, (6.f - margin)/5.f);
        risk = fmaxf(risk, (fabsf(out[i])/JOINT_CAP - 0.85f)/0.15f);
    }
    m->risk = fmaxf(m->risk*0.992f, clampf(risk, 0.f, 1.f));
}

/* Filter the pilot input only. Never retain the previous demand through
 * neutral, a direction change, loss of RC or a deliberate large move.
 * The sliding band moves just enough to follow a slow change in CH2. */
static float throttle(MotionState *m, float request, float dt)
{
    float band;
    if (request*m->stick_speed <= 0.f || fabsf(request) >= MOTION_SPEED_MAX ||
        fabsf(request-m->stick_speed) >= MOTION_THROTTLE_STEP) {
        m->filtered_speed = request;
        return request;
    }
    m->filtered_speed += dt/(MOTION_THROTTLE_TAU+dt)*(request-m->filtered_speed);
    band = fminf(MOTION_THROTTLE_BAND, .25f*fabsf(m->filtered_speed));
    return clampf(m->stick_speed, m->filtered_speed-band, m->filtered_speed+band);
}

/* Use whichever leg has less travel, including a pending height change.
 * Attenuate only increasing speed. Keep braking and crossing zero prompt. */
static float drive_scale(const MotionState *m)
{
    float lo = fminf(m->shortest, fminf(m->target_leg, m->cmd.leg));
    float hi = fmaxf(m->longest, fmaxf(m->target_leg, m->cmd.leg));
    float low = (MOTION_ACCEL_LEG_LOW-lo)/(MOTION_ACCEL_LEG_LOW-MOTION_LEG_MIN_MOVING);
    float high = (hi-MOTION_ACCEL_LEG_HIGH)/(MOTION_LEG_MAX_MOVING-MOTION_ACCEL_LEG_HIGH);
    float edge = clampf(fmaxf(low, high), 0.f, 1.f);
    return 1.f-(1.f-MOTION_EDGE_ACCEL_SCALE)*edge*edge;
}

/* Limit the increase of acceleration. A release or reversal never adds
 * speed in the old direction. Cross zero before starting the opposite ramp. */
static float drive_step(MotionState *m, float target, float dt, int neutral)
{
    float v = m->cmd.speed;
    float lag = fabsf(v - m->measured_speed);
    float authority = 1.f - m->risk;
    float rate;
    int reverse = v*target<0.f;
    if (!neutral || !m->feedback || v==0.f) m->brake_slope=0.f;
    else if (m->brake_slope==0.f && fabsf(v)>=MOTION_BRAKE_ENTRY) {
        /* A short run can end while the chassis is still leaning forward.
           Ease off the brake earlier on such releases. */
        m->brake_slope=2.f+clampf((fabsf(v)-1.8f)/0.6f,0.f,1.f);
    }
    /* Only settle a released stick. A real reversal still ramps through
       zero, and a rolling vehicle must finish braking first. */
    if (target==0.f && fabsf(v)<MOTION_STOP_CMD &&
        fabsf(m->measured_speed)<MOTION_STOP_SPEED) {
        m->accel=0.f;
        m->brake_slope=0.f;
        return 0.f;
    }
    if (reverse) {
        /* A live counter-command must cross zero, but should not wait for
           the neutral parking taper. Keep normal braking while rolling. */
        if (m->feedback && fabsf(v)<.35f && fabsf(m->measured_speed)<.30f) {
            float next=approach(v,0.f,0.60f+1.20f*authority,dt);
            m->accel=next==0.f ? 0.28f*authority : 0.f;
            return next;
        }
        target=0.f;
    }
    if (fabsf(target) <= fabsf(v)) {
        m->accel = 0.f;
        rate = MOTION_SPEED_ACCEL*(0.6f+0.4f*authority);
        if (m->brake_slope>0.f) {
            /* Allow the wheels to move ahead to establish a braking lean.
               Reduce the extra demand if the plant falls behind, the legs
               approach either end of travel or steering needs traction. */
            float room=clampf((MOTION_BRAKE_LAG-lag)/0.17f,0.f,1.f);
            float height=fminf((m->shortest-0.127f)/0.022f,
                               (0.184f-m->longest)/0.031f);
            float turn=clampf(1.f-fabsf(m->cmd.turn),0.f,1.f);
            float extra=room*authority*clampf(height,0.f,1.f)*turn;
            /* Leave time to recover the leg angle before the final stop.
               The ordinary zero-target easing still applies below this. */
            float soft=MOTION_BRAKE_MIN_RATE+m->brake_slope*fabsf(fabsf(v)-MOTION_BRAKE_KNEE);
            rate=fminf(soft,rate+(MOTION_BRAKE_MAX-rate)*extra);
        }
    } else {
        float scale = drive_scale(m);
        if (m->feedback)
            authority *= clampf((MOTION_TRACK_LAG-lag)/0.12f, 0.f, 1.f);
        m->accel = fminf(m->accel + MOTION_JERK*dt*scale,
                         MOTION_DRIVE_ACCEL*authority*scale);
        rate = m->accel;
    }
    /* Ease partial-stick acceleration before reaching cruise so the
       chassis has less forward lean on contact. Keep full-stick launch,
       coasting, reversal and the initial acceleration unchanged. */
    if (target*v>0 && fabsf(target)>fabsf(v) && m->feedback) {
        float blend=clampf((MOTION_SPEED_MAX-fabsf(m->stick_speed))/.40f,0.f,1.f);
        float ease=fmaxf(.16f, .94f*fabsf(target-v));
        /* Always keep the original low-speed easing at a reduced cap. */
        blend=fmaxf(blend,clampf((1.50f-fabsf(target))/.50f,0.f,1.f));
        rate+=blend*(fminf(rate,ease)-rate);
    }
    /* Ease into the target so the balance loop has time to catch up. */
    rate = fminf(rate, fmaxf(0.035f, 3.f*fabsf(target-v)));
    return approach(v, target, rate, dt);
}

void motion_update(MotionState *m, const sbus_frame_t *frame, int valid, int run, float dt)
{
    float target_speed = 0.0f;
    float target_turn = 0.0f;
    float target_leg = MOTION_LEG_CENTER;
    float old_leg;
    float turn_cap, turn_rate = MOTION_TURN_ACCEL;
    float speed_for_turn, boost;
    float leg_min, leg_max, edge = 0.f;
    float leg_axis = 0.0f;
    int move_requested, neutral;
    int moving;

    if (m == NULL) return;
    if (!(dt > 0.0f)) dt = 0.002f;
    if (!run) {
        motion_init(m);
        return;
    }

    if (valid && frame != NULL)
    {
        target_speed = stick_axis(frame->ch[MOTION_CH_SPEED - 1U],
                                  MOTION_SPEED_REVERSE, 1) * MOTION_SPEED_MAX;
        target_turn = stick_axis(frame->ch[MOTION_CH_TURN - 1U],
                                 MOTION_TURN_REVERSE, 1);
        /* CH3 is incremental because the gimbal self-centres: stick
         * deflection is a height RATE, not an absolute height.  Releasing
         * the stick leaves leg_setpoint wherever the pilot put it. */
        leg_axis = stick_axis(frame->ch[MOTION_CH_LEG - 1U],
                              MOTION_LEG_REVERSE, 0);
        m->leg_setpoint += leg_axis * MOTION_LEG_STICK_RATE * dt;
        m->leg_setpoint = clampf(m->leg_setpoint, MOTION_LEG_MIN, MOTION_LEG_MAX);
        target_leg = m->leg_setpoint;
    }
    else
    {
        target_leg = m->cmd.leg;
        m->leg_setpoint = target_leg;
    }

    target_speed = throttle(m, target_speed, dt);
    m->stick_speed = target_speed;
    neutral = valid && frame != NULL && target_speed==0.f;
    move_requested = target_speed != 0.f || target_turn != 0.f;
    moving = move_requested || m->cmd.speed != 0.f || m->cmd.turn != 0.f ||
             fabsf(m->measured_speed) > 0.08f;
    leg_min = moving ? MOTION_LEG_MIN_MOVING : MOTION_LEG_MIN;
    leg_max = moving ? MOTION_LEG_MAX_MOVING : MOTION_LEG_MAX;
    target_leg = clampf(target_leg, leg_min, leg_max);
    m->leg_setpoint = target_leg;

    /* At the ends of travel leave room for balance corrections. Reduce
       requested speed and yaw on uneven ground, keep braking available. */
    if (moving) {
        const float inner_min = MOTION_LEG_MIN_MOVING + MOTION_LEG_EDGE;
        const float inner_max = MOTION_LEG_MAX_MOVING - MOTION_LEG_EDGE;
        float cap;
        float lo = fminf(target_leg, m->cmd.leg);
        float hi = fmaxf(target_leg, m->cmd.leg);
        edge = clampf(fmaxf((inner_min-lo)/MOTION_LEG_EDGE, (hi-inner_max)/MOTION_LEG_EDGE), 0.f, 1.f);
        cap = MOTION_SPEED_MAX - (MOTION_SPEED_MAX-MOTION_EDGE_SPEED)*edge;
        /* Brake before moving into the last 10 mm. Releasing CH3 while
           waiting cancels the deferred travel at the current height. */
        if (fmaxf(fabsf(m->cmd.speed),fabsf(m->measured_speed))>MOTION_EDGE_ENTRY) {
            target_leg = clampf(target_leg, inner_min, inner_max);
            if (leg_axis==0.f) m->leg_setpoint = target_leg;
        }
        cap *= 1.f - m->risk;
        target_speed = clampf(target_speed, -cap, cap);
    }
    /* Steering follows the current vehicle speed, not the final throttle
       request. Keep the faster of the ramp and feedback through braking.
       Above the fade speed both the gain and cap match R19. */
    speed_for_turn = fmaxf(fabsf(m->cmd.speed), fabsf(m->measured_speed));
    boost = (MOTION_TURN_ROLLING-MOTION_TURN_BASE) *
            clampf(1.f-speed_for_turn/MOTION_TURN_FADE_SPEED, 0.f, 1.f);
    {
        /* Extra pivot authority only at low translation. Smooth at both
           ends, with a cubic stick term for fine control near centre. */
        float f=clampf(1.f-speed_for_turn/MOTION_SPIN_FADE,0.f,1.f);
        float spin=(MOTION_TURN_MAX-MOTION_TURN_ROLLING)*f*f*(3.f-2.f*f);
        target_turn *= MOTION_TURN_BASE+boost+spin*target_turn*target_turn;
        turn_cap = fmaxf(MOTION_TURN_MIN, MOTION_TURN_BASE-MOTION_TURN_DERATE*speed_for_turn)+boost+spin;
    }
    target_speed = clampf(target_speed, -MOTION_SPEED_MAX, MOTION_SPEED_MAX);
    if (speed_for_turn > 0.f)
        turn_cap = fminf(turn_cap, MOTION_LATERAL_MAX/speed_for_turn);
    turn_cap *= (1.f - m->risk)*(1.f - 0.35f*edge);
    target_turn = clampf(target_turn, -turn_cap, turn_cap);

    /* Never start from a stationary-only height. In motion a single
       compressed leg is handled by the risk ramp, not a command reset. */
    if (move_requested && m->cmd.speed==0.f && m->cmd.turn==0.f &&
        (m->cmd.leg < MOTION_LEG_MIN_MOVING || m->cmd.leg > MOTION_LEG_MAX_MOVING ||
         m->shortest < MOTION_LEG_MIN_MOVING-0.002f ||
         m->longest > MOTION_LEG_MAX_MOVING+0.002f))
    {
        target_speed = 0.f;
        target_turn = 0.f;
    }

    m->target_speed = target_speed;
    m->target_turn = target_turn;
    m->target_leg = target_leg;

    old_leg = m->cmd.leg;
    m->cmd.speed = drive_step(m, target_speed, dt, neutral);
    /* Ease into large low-speed turns to keep both tires loaded. Steering
       release, reversal and the high-speed ramp keep their original slew. */
    if (target_turn*m->cmd.turn >= 0.f && fabsf(target_turn) > fabsf(m->cmd.turn)) {
        float blend = clampf((fabsf(target_turn)-.81f)/.18f, 0.f, 1.f);
        float rate = clampf(3.f*fabsf(target_turn-m->cmd.turn), .12f, MOTION_TURN_ACCEL);
        turn_rate += blend*(rate-turn_rate);
    }
    /* Brake a fast pivot promptly on release or reversal. */
    if (fabsf(m->cmd.turn)>MOTION_TURN_ROLLING &&
        (m->cmd.turn*target_turn<=0.f || fabsf(target_turn)<fabsf(m->cmd.turn)-.4f))
        turn_rate=6.f;
    m->cmd.turn = approach(m->cmd.turn, target_turn, turn_rate, dt);
    m->cmd.leg = approach(m->cmd.leg, target_leg, MOTION_LEG_RATE, dt);
    m->cmd.leg_rate = (m->cmd.leg - old_leg) / dt;
}
