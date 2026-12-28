#ifndef STAND_H
#define STAND_H
#include <stdint.h>
#ifdef FULL_DEMO
#include "motion_config.h"
#endif

/* Simulation frame X forward, Y left, Z up. Each column is an output shaft.
 * Bus, CAN ID, master ID, sign from driver to simulation (and back). */
#define MOTOR_LAYOUT { {2,6,3, 1}, {2,8,4, 1}, {2,1,0, 1}, \
                       {1,8,4,-1}, {1,6,3,-1}, {1,1,0,-1} }
#define IMU_AXES {1,2,3}  /* signed, one-based, right-handed permutation */
#define FULL_SELF_RIGHT 1
#define FALL_CONFIRM_TICKS 40U
#define RISE_JOINT_CAP 2.87f /* includes MIT rounding margin */
#define MOTOR_JUMP 8
#define JUMP_PEAK 18.f
#define JUMP_RUN_MAX 2.62f /* CH2 and commanded speed, m/s */
#define JUMP_STALL_TICKS 12U /* 24 ms including the torque ramp */
#define JUMP_RECOVER 16
#define MOTOR_RIGHTING 2
#define MOTOR_STAIRS 4 /* OR with the two-bit compression mask */
#define STAIR_JOINT_CAP 9.0f
#define RISE_WHEEL_CAP 1.16f
#define ARM_CHANNEL 6     /* one-based SBUS two-position switch */
#define DT 0.002f
#define DEG 0.01745329252f
#define JOINT_CAP 2.0f
#define LANDING_JOINT_CAP 5.2f /* J4310M rated output, only for confirmed drops */
#define WHEEL_CAP 0.60f

#if defined(FIXED_R13) || defined(FIXED_R14) || defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
/* Bench-measured left gearbox is direction-dependent: forward needs about
   60 mN m more than the right, backward about 110 mN m less. R13 applied a
   positive low-speed bias both ways and raised left-forward to 0.56 N m.
   R13 landed longer with fewer limit stops, but loaded replay still showed
   left intermittent stalls: forward at the 0.56 cap and backward whenever
   the +0.08 backward bias reduced the command. R14 therefore keeps the
   forward bias, removes the backward bias, and gives left-forward 0.62 N m;
   right and left-backward remain at 0.493 N m physical. R14 replay still
   showed left backward stalls at loaded commands around -0.45 N m, so R15
   adds a small negative backward bias (-0.06 N m) and raises left-backward
   to the same 0.62 N m cap. R15's raised cap was not reached (wheelPk 492)
   while left still stalled at 0.49 forward and 0.45 backward, so R16 keeps
   the 0.62 caps and doubles the low-speed bias to +0.16 forward / -0.14
   backward. R16 still stalled left near +0.57 / -0.42 N m while the opposite
   wheel moved; R17 raises the low-speed bias again (+0.24/-0.22) and lifts
   the left caps to 0.70 N m, while right stays 0.493. */
#ifdef FIXED_R17
#define R13_LEFT_FWD_CAP 0.70f
#define R13_LEFT_BIAS 0.24f
#define R13_LEFT_BWD_BIAS -0.22f
#define R15_LEFT_BWD_CAP 0.70f
#elif defined(FIXED_R16)
#define R13_LEFT_FWD_CAP 0.62f
#define R13_LEFT_BIAS 0.16f
#define R13_LEFT_BWD_BIAS -0.14f
#define R15_LEFT_BWD_CAP 0.62f
#elif defined(FIXED_R15)
#define R13_LEFT_FWD_CAP 0.62f
#define R13_LEFT_BIAS 0.08f
#define R13_LEFT_BWD_BIAS -0.06f
#define R15_LEFT_BWD_CAP 0.62f
#elif defined(FIXED_R14)
#define R13_LEFT_FWD_CAP 0.62f
#define R13_LEFT_BIAS 0.08f
#define R13_LEFT_BWD_BIAS 0.0f
#else
#define R13_LEFT_FWD_CAP 0.56f
#define R13_LEFT_BIAS 0.08f
#define R13_LEFT_BWD_BIAS R13_LEFT_BIAS
#endif
#define R13_LEFT_BIAS_SPEED 2.0f
#define R13_LEFT_BIAS_DEADBAND 0.02f
#endif

#if defined(FIXED_R20) || defined(FIXED_R21)
/* R19 replay showed both wheels intermittently near zero while the other
   turned, causing yaw. Add a conditional stall boost to whichever wheel is
   stuck, instead of a constant bias, and give the right wheel modest headroom
   for that boost. Left caps/bias stay at R17 values. */
#ifdef FIXED_R21
#define R20_STALL_BOOST 0.22f
#else
#define R20_STALL_BOOST 0.14f
#endif
#define R20_RIGHT_CAP 0.56f
#endif

#if defined(FIXED_R22) || defined(FIXED_R23)
/* R21 replay showed intervals where BOTH wheels sat near zero while torque
   was already 0.25-0.55 N m (stick-slip of the pair). The one-sided stall
   boost does not trigger there, so add a smaller breakaway push to both
   wheels when both are nearly stationary. */
#ifdef FIXED_R23
#define R22_BOTH_BOOST 0.06f
#else
#define R22_BOTH_BOOST 0.12f
#endif
#endif

#if defined(FIXED_FAST) && !(defined(FIXED_HOST) && defined(REPLAY_R9))
#define FIXED_R10
#if !(defined(FIXED_HOST) && defined(REPLAY_R10))
#define FIXED_R11
#if !(defined(FIXED_HOST) && defined(REPLAY_R11))
#define FIXED_R12
#define HUB_MECH_GR (268.f/17.f)
#define HUB_STOCK_GR (3591.f/187.f)
#endif
#endif
#endif

enum { LA, LE, LW, RA, RE, RW, N };
typedef struct {
    float pitch, roll, wx, wy, wz;  /* radians and rad/s */
} Attitude;
typedef struct {
    float pos[N], vel[N]; /* Hip zero down. R12 hub position is rotor rad, velocity output rad/s. */
    Attitude imu;
} Sample;
int support_pair(const Sample *s,float tolerance,int resting);
int support_gaps(const Sample *s,float gap[2]);
int margin_gaps(const Sample *s,float gap[2]);
int parked_gaps(const Sample *s,float gap[2]);
/* Motion command. speed m/s, turn rad/s (yaw-rate setpoint), leg m, leg_rate m/s.
   balance_step() treats a NULL command as speed 0, turn 0, leg=MOTION_LEG_CENTER
   (150 mm since 2026-12-18; was 120 mm), rate 0. */
typedef struct {
    float speed, turn, leg, leg_rate;
} MotionCmd;
#ifdef FULL_DEMO
enum { J_IDLE, J_SQUAT, J_PUSH, J_TUCK, J_REACH, J_LAND, J_RETURN };
typedef struct {
    unsigned phase, ticks, ease, rolling, prep_mask, low, high, ready, stable, blocked, bumps, unsettled, push, air, land;
    uint32_t frame;
    int abort_push;
    int vertical, rapid, cruise;
    unsigned recent, samples; /* 24-bit clean history during cruise */
    float axis, travel;
    const char *cut;
    float crouch, start, request, speed, entry, ff, launch, last, past;
} Jump;
typedef enum { CURB_NONE, CURB_ROLLING, CURB_STEEP, CURB_LIFT } CurbMode;
#endif
typedef struct {
    float length[2], tilt[2], speed, path, yaw;
#ifdef FULL_DEMO
    float rise_bias;
    unsigned rise_hold;
    int fade_rise_bias;
#endif
#ifdef FIXED_R10
    float prev_hub[2], prev_mount, momentum, drive, load, compensation, trim, rate;
    int initialized;
#endif
#ifdef FIXED_R25
    float wheel_lp[2];
#endif
#ifdef FIXED_R27
    float request[2], assist[2], slow_speed[2], rolling[2];
#ifdef FIXED_R28
    float crawl, settle, blend;
#ifdef FIXED_R30
    float near_origin, load_magnitude;
#endif
#endif
#endif
#ifdef FULL_DEMO
    /* Appended after the R30 prefix so offline builds can compare layouts. */
    float iref, yawref, speed_cmd, turn_cmd, leg_cmd, leg_rate;
    int motion_used; /* driving or waiting to settle */
    unsigned quiet_ticks, capture_ticks;
    int stop_anchor; /* fixed once per translation, independent of yaw settling */
#ifdef FIXED_R35
    float trace_damping[2];
#endif
#ifdef FIXED_R36
    float transfer_request, transfer;
#endif
#ifdef FIXED_R37
    float pair_cut[2];
#endif
#ifdef FIXED_R38
    float pitch_trend;
#endif
#ifdef FIXED_R39
    float early_speed;
#endif
    unsigned drop_ticks, drops, extended, touched, flight_ticks, stair_load, stair_budget;
    int deep_drop, diagonal, leading_leg;
    unsigned level_ticks, heading_ticks, diagonal_count, unloading;
    unsigned push_ticks, tuck_ticks;
    float entry_speed, steer_split, support_force, tuck_length;
    float vertical_g;
    unsigned impact, hits;
    float impact_dir, stick_speed;
    float impact_length, approach_speed, forward_g;
    CurbMode curb;
    int slow_hit, blocked, wheel_block, body_hit, frontal_step;
    /* Ticks at 500 Hz. Cleared on each new HOLD. */
    unsigned catch_ticks, neutral_ticks, catch_count, park_count;
    Jump jump;
#endif
} Balance;

#ifdef FULL_DEMO
/* 2 ms ticks, including a 60 ms lockout at the end. The diagonal
   recovery needs an extra 100 ms to settle after staggered touchdown. */
/* Physical N m per wheel for the push response only, including assist.
   Collision and landing retain their own limits. */
#define PUSH_WHEEL_CAP 1.15f
#define DROP_TICKS 200U
#define DROP_COOLDOWN 30U
#define DIAGONAL_TICKS 250U
static inline int diagonal_active(const Balance *b)
{
    return b->diagonal && b->drop_ticks>DROP_COOLDOWN;
}
static inline int edge_drive(const Balance *b)
{
    return b->diagonal && b->drop_ticks>DIAGONAL_TICKS-145U && !b->touched;
}
static inline int landing_active(const Balance *b)
{
    return b->deep_drop && b->drop_ticks>DROP_COOLDOWN &&
           b->drop_ticks<=(b->diagonal ? DIAGONAL_TICKS : DROP_TICKS)-25U;
}

static inline int drop_joint_boost(const Balance *b)
{
    return diagonal_active(b) || landing_active(b);
}

static inline int impact_drive(const Balance *b)
{
    return b->motion_used && b->impact>IMPACT_TICKS-IMPACT_DRIVE_TICKS;
}
static inline int wheel_recovery(const Balance *b)
{
    return impact_drive(b) || edge_drive(b) || b->catch_ticks;
}
#endif

int balance_check_support(Balance *b, const Sample *in);
int balance_step(Balance *b, const Sample *in, float out[N], int starting, const MotionCmd *cmd);
const char *balance_limit(void); /* why the last step refused to transmit */
#define CAL_SAMPLES 500U
#ifdef FIXED_FAST
/* Short fixed calibration window for the fast-start rig build. */
#define CAL_FAST_SAMPLES 100U
#ifdef FIXED_R10
#ifdef FIXED_R26
#define LQR_SCALE 0.85f
#else
#define LQR_SCALE 1.0f
#endif
#else
#define LQR_SCALE 0.5f /* offline R9 replay */
#endif
/* A 120 mm balance rig may roll more than 150 mm while recovering. */
#define PATH_LIMIT 0.30f
#else
#define LQR_SCALE 1.0f
#define PATH_LIMIT 0.15f
#endif
/* Values also give the white pixel count on the diagnostic display. */
typedef enum {
    IMU_OK=0, IMU_SPI=1, IMU_ACC_ID=2, IMU_GYR_ID=3, IMU_CONFIG=4,
    IMU_STALE=5, IMU_GRAVITY=6, IMU_AXIS=7, IMU_MOTION=8
} ImuFault;
typedef struct {
    ImuFault fault, waiting;
    unsigned stable;
    uint8_t sensor, reg, expected, actual;
    float acc[3], gyro[3];
#ifdef FIXED_R10
    int balancing;
#ifdef FIXED_R11
    float bias_delta; /* additive correction to the calibrated Y gyro bias */
#endif
#endif
#ifdef FIXED_R40
    float z_delta;
#endif
#ifdef FULL_DEMO
    int moving, falling, stair_flight, rising, rear_fold, front_fold, jumping, squatting;
    float front_trim;
    unsigned gyro_only, shock_ticks;
    float speed, speed_lp, forward_acc;
#endif
} ImuDiag;
extern ImuDiag imu_diag;
int imu_init(void);
int imu_calibrate(void); /* -1 fault, 0 waiting, 1 complete */
int imu_sample(Attitude *a);
void imu_bias(float out[3]);
void stand_boot(void);
void stand_task(void *arg);
/* 1 unless TRIPPED/LED_STOP.  R7 ToF warning is state-independent so it can
 * be bench-tested with only the main board + sensor supply (no RC/motors). */
int stand_tof_alert_enabled(void);
#endif
