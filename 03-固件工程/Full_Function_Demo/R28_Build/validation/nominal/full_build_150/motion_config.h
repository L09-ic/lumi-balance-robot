#ifndef FULL_MOTION_CONFIG_H
#define FULL_MOTION_CONFIG_H

/* ==========================================================================
 * Full_Function_Demo: RC motion command configuration
 * --------------------------------------------------------------------------
 * Remote: FlySky-style 10-channel SBUS receiver (172..1811, centre 992).
 * Channel plan follows the SBUS fork of the open-source DM-balance firmware
 * (Mode 2 sticks), plus the channels already verified in this workspace:
 *
 *   CH2  right stick vertical   -> forward / backward speed
 *   CH4  left stick horizontal  -> turn (left / right)
 *   CH3  left stick vertical    -> leg length (extend / retract)
 *   CH6  two-position switch    -> arm / hold (HIGH = run, LOW = stop)
 *   CH9  VRA (potentiometer)    -> high-power LED module brightness
 *
 * Stick values are mapped to command targets only while the robot is in HOLD.
 * R12: measured posture, hip margin and leg tracking govern the ramps.
 * CH3 is incremental, holding its position on release. Speed and steering
 * wait for BOTH measured legs to enter the driving window before launch.
 *
 *   - FULL_HOLD_NO_AUTO_STOP (default 1, added 2026-12-16 after the first
 *     real-machine motion test): in HOLD, LIMIT_LEGS / LATE / TICK / wheel
 *     stall / CAN / DRIVE / IMU / TX problems do NOT disable the drives.
 *     The last torque command is held and control resumes as soon as the
 *     data or geometry is valid again.  ONLY CH6 low, SBUS loss, the
 *     emergency-stop character '!' (USART1), the IWDG reset and the manual
 *     six-motor power switch stop the robot.  Set to 0 to restore R30's
 *     strict auto-stop behaviour in HOLD.
 *
 * If a stick direction feels reversed, flip the matching REVERSE macro.
 * If a channel is different on your transmitter, use the CH1..CH10 serial
 * scan (or sbus_monitor.py) and change the channel numbers below.
 * ========================================================================== */

/* ---- SBUS channel numbers (1-based, matching SBUS_RC_Test) -------------- */
#define MOTION_CH_SPEED             2U
#define MOTION_CH_TURN              4U
#define MOTION_CH_LEG               3U

/* 1 = invert that stick (only needed if the transmitter is reversed) */
/* 2026-12-16 user real-machine test: only forward/backward was reversed
 * (CH2 high = forward, CH2 low = backward); turn and leg direction are
 * correct as-is.  So speed is inverted here; do not invert CH4/CH3. */
#define MOTION_SPEED_REVERSE        1
#define MOTION_TURN_REVERSE         0
#define MOTION_LEG_REVERSE          0

/* HOLD-stage auto-stop policy (see header comment). 1 = keep running.
 * #ifndef allows a host test to build the old strict behaviour with
 * -DFULL_HOLD_NO_AUTO_STOP=0 for A/B comparison against R30. */
#ifndef FULL_HOLD_NO_AUTO_STOP
#define FULL_HOLD_NO_AUTO_STOP      1
#endif

/* SBUS raw values */
#define MOTION_RAW_MIN              172
#define MOTION_RAW_CENTER           992
#define MOTION_RAW_MAX              1811
#define MOTION_STICK_DEADBAND       60

/* ---- Forward / backward speed ------------------------------------------ */
/* Requested hard limit from the user: 3.0 m/s. The 3.4 m/s reference in the
 * live simulation is above this; keep this at 3.0 unless explicitly asked. */
#define MOTION_SPEED_MAX            3.0f
/* R14: retain the normal ramp for partial stick and slow stops.
 * Extra braking requires a centred stick and live motion feedback. */
#define MOTION_SPEED_ACCEL          0.60f
#define MOTION_BRAKE_MAX            2.40f  /* command slew, m/s^2 */
#define MOTION_BRAKE_ENTRY          1.00f  /* m/s */
#define MOTION_BRAKE_LAG            0.55f  /* m/s */
#define MOTION_BRAKE_KNEE           0.25f  /* m/s */
#define MOTION_BRAKE_MIN_RATE       0.06f  /* minimum slew through the knee */
#define MOTION_ANCHOR_SPEED         0.020f /* m/s, lock near actual rest */
#define MOTION_DRIVE_ACCEL          0.42f
#define MOTION_ACCEL_LEG_LOW        0.140f /* full acceleration window, m */
#define MOTION_ACCEL_LEG_HIGH       0.165f
#define MOTION_EDGE_ACCEL_SCALE     0.50f
#define MOTION_THROTTLE_TAU         0.080f /* s, small same-direction inputs */
#define MOTION_THROTTLE_BAND        0.040f /* m/s, about 10 SBUS counts */
#define MOTION_THROTTLE_STEP        0.16f  /* m/s, bypass on deliberate moves */
#define MOTION_BRAKE_FADE           0.30f  /* m/s, release residual position demand */
#define MOTION_JERK                 1.20f
#define MOTION_PATH_ERROR           0.36f
#define MOTION_YAW_ERROR            0.35f
#define MOTION_TRACK_LAG            0.30f

/* ---- Left / right turn -------------------------------------------------- */
/* Full steering at 150 mm. Lateral acceleration and leg travel
 * impose additional limits at speed and at the ends of travel. */
#define MOTION_TURN_MAX             5.00f
#define MOTION_TURN_ROLLING         1.35f
#define MOTION_SPIN_FADE            0.50f
#define MOTION_TURN_BASE            1.05f  /* R19 steering at speed */
#define MOTION_TURN_FADE_SPEED      1.50f  /* m/s, end of low speed boost */
#define MOTION_TURN_MIN             0.66f
#define MOTION_TURN_DERATE          0.16f
#define MOTION_TURN_ACCEL           3.0f
#define MOTION_LATERAL_MAX          1.98f
#define MOTION_ROLL_FEEDFORWARD     3.0f
#define MOTION_STOP_CMD             0.030f
#define MOTION_STOP_SPEED           0.055f

/* ---- Leg length --------------------------------------------------------- */
/* Keep about 4 degrees of leg swing at rest, 8 when driving.
 * Longer travel would approach the 27.5 / 83.5 degree hip limits. */
#define MOTION_LEG_MIN              0.105f
#define MOTION_LEG_MIN_MOVING       0.120f
#define MOTION_LEG_MAX_MOVING       0.185f
#define MOTION_LEG_EDGE             0.010f  /* last 10 mm at each end */
#define MOTION_EDGE_SPEED           1.20f
#define MOTION_EDGE_ENTRY           1.40f
#define MOTION_LEG_MAX              0.200f
#ifndef MOTION_LEG_CENTER
#define MOTION_LEG_CENTER           0.150f
#endif
/* Slew limit of the actual leg command (m/s); full 95 mm travel ~1.36 s. */
#define MOTION_LEG_RATE             0.07f
/* Incremental stick rate (m/s at full CH3 deflection).  Matches LEG_RATE so
 * the ramped leg follows the persistent setpoint without lagging behind. */
#define MOTION_LEG_STICK_RATE       0.07f

/* Impact timings in 2 ms control cycles. */
#define IMPACT_TICKS                250U
#define IMPACT_DRIVE_TICKS          125U
#define IMPACT_STALL_DELAY           45U
#define IMPACT_RELIEF_TICKS          19U
#define IMPACT_PROBE_TICKS            4U  /* classify first 8 ms of travel */
#define IMPACT_CLIMB_TICKS          100U  /* 200 ms before stall detection */
#define IMPACT_LIFT_MIN_CMD          0.37f /* m/s, require continued drive */
#define IMPACT_LIFT_MIN_SPEED        0.40f /* m/s, below this allow a controlled stop */
#define IMPACT_LIFT_MAX_SPEED        0.58f
#define IMPACT_LIFT_TICKS             35U  /* shorten by up to 4 ticks with speed */
#define IMPACT_UNLOAD_TICKS           52U  /* end initial climb assistance at 104 ms */
#define IMPACT_ARREST_TICKS         175U
#define IMPACT_SPEED_DROP           0.060f

/* ---- Balance controller reference --------------------------------------- */
/* control.py / interactive.py use velocity_weight=0.95 for the live UI.
 * At zero command this has no effect, so the R30 station-keeping law is
 * unchanged. */
#define MOTION_VELOCITY_WEIGHT      0.95f
/* Yaw P/D and torque limit are identical to R30 / control.py. */
#define MOTION_YAW_GAIN             0.40f
#define MOTION_YAW_DAMP             0.115f
#define MOTION_YAW_LIMIT            0.36f

#endif /* FULL_MOTION_CONFIG_H */
