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
 * A separate ramp limits how quickly the targets move; the balance controller
 * itself follows the simulation "live" configuration:
 *   velocity_weight = 0.95, speed accel 0.60 m/s^2, turn slew 2.2 rad/s^2,
 *   leg slew 0.07 m/s.  Turn authority is speed-dependent: 1.00 rad/s at
 *   rest down to 0.45 at 3 m/s (validated at the 150 mm default height).
 *
 * Safety:
 *   - Speed magnitude is hard-clamped to MOTION_SPEED_MAX (3.0 m/s).
 *   - Turn magnitude is speed-dependent: 1.00 rad/s at rest, 0.45 at 3 m/s
 *     (see the turn section below).
 *   - Default height is 150 mm; CH3 is INCREMENTAL (stick deflection is a
 *     height rate, release keeps the current height).  Stationary range
 *     105..160 mm; while any motion is requested or still ramping down
 *     120..160 mm.  If the leg is below 120 mm when motion is requested,
 *     speed/turn are held at zero until the legs reach 120 mm.  The VMC
 *     solver window is 98..165 mm.
 *   - With the sticks centred / SBUS invalid, speed/turn return to 0 rad/s
 *     and height holds (CH6 low returns to 150 mm).  CH6 LOW still stops and
 *     disables all six drives.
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
/* Acceleration ramp (m/s^2). Same as interactive.py ACCEL=0.60:
 * 0 -> 3.0 m/s takes 5 s. Raise only after hardware validation. */
#define MOTION_SPEED_ACCEL          0.60f

/* ---- Left / right turn -------------------------------------------------- */
/* Turn command is a yaw-rate setpoint (rad/s); yawref integrates it.
 * 2026-12-18 user request: yaw was too slow.  Re-ran the envelope at the
 * new 150 mm standing height (motion_sim_150.py, 78 cases):
 *   max PASS both dirs: pivot 1.2 (10 ms, marginal); v=0.5 1.0; v=1.0 0.9;
 *                       v=1.5 0.7; v=2.0 0.65; v=2.5 0.55; v=3.0 0.45.
 *   max zero-low-load: pivot 0.8; v=0.5 0.8; v=1.0 0.7; v=1.5 0.6;
 *                      v=2.0 0.6; v=2.5 0.5; v=3.0 0.45.
 * Chosen (all capcheck points PASS both directions):
 *   turn_cap = clamp(MOTION_TURN_MAX - MOTION_TURN_DERATE*|v|,
 *                    MOTION_TURN_MIN, MOTION_TURN_MAX)
 * giving 1.00 at rest, 0.90 at 0.5 m/s, 0.80 at 1.0, 0.70 at 1.5,
 * 0.60 at 2.0, 0.50 at 2.5, 0.45 at 3.0 m/s.
 * That is 15-25% faster than the R2 cap at low/mid speed.  At 150 mm the
 * 3.0 m/s cap must stay 0.45 (0.50 passes only in one direction; combo 150
 * +0.50 L fails at 17.5 ms), so top-speed yaw is unchanged. */
#define MOTION_TURN_MAX             1.00f
#define MOTION_TURN_MIN             0.45f
#define MOTION_TURN_DERATE          0.20f   /* rad/s per m/s of speed */
#define MOTION_TURN_ACCEL           2.2f

/* ---- Leg length --------------------------------------------------------- */
/* 2026-12-18 user request: default/standing height is 150 mm and CH3 is an
 * INCREMENTAL height control (the gimbal self-centres, so absolute stick
 * position cannot be the height).  CH3 deflection changes the persistent
 * height setpoint at MOTION_LEG_STICK_RATE; releasing it leaves the height
 * wherever the pilot put it.  Only HOLD integrates; fresh arming starts at
 * MOTION_LEG_CENTER (150 mm), CH6 low returns to 150 mm.
 *
 * Ranges:
 *   - stationary:      105..160 mm;
 *   - moving / braking: 120..160 mm  (105..116 mm would hit hip stops
 *     during 0.6 m/s^2 acceleration/braking in the MuJoCo leg sweep).
 * If the leg is below 120 mm when speed/turn is requested, the height
 * setpoint is raised to 120 mm and speed/turn stay 0 until the legs arrive.
 * The VMC solver window is 98..165 mm (was 98..155; 150 mm default plus
 * headroom for the 160 mm upper limit). */
#define MOTION_LEG_MIN              0.105f
#define MOTION_LEG_MIN_MOVING       0.120f
#define MOTION_LEG_MAX              0.160f
#ifndef MOTION_LEG_CENTER
#define MOTION_LEG_CENTER           0.150f
#endif
/* Slew limit of the actual leg command (m/s); full 55 mm travel ~0.79 s. */
#define MOTION_LEG_RATE             0.07f
/* Incremental stick rate (m/s at full CH3 deflection).  Matches LEG_RATE so
 * the ramped leg follows the persistent setpoint without lagging behind. */
#define MOTION_LEG_STICK_RATE       0.07f

/* ---- Balance controller reference --------------------------------------- */
/* control.py / interactive.py use velocity_weight=0.95 for the live UI.
 * At zero command this has no effect, so the R30 station-keeping law is
 * unchanged. */
#define MOTION_VELOCITY_WEIGHT      0.95f
/* Yaw P/D and torque limit are identical to R30 / control.py. */
#define MOTION_YAW_GAIN             0.40f
#define MOTION_YAW_DAMP             0.115f
#define MOTION_YAW_LIMIT            0.36f
/* ---- Safety / interlock ------------------------------------------------- */
/* Once speed/turn/leg commands are nonzero, the R30 "near origin" slow
 * correction is disabled so it cannot fight a cruise command. Small values
 * below are treated as stationary. */
#define MOTION_STILL_SPEED          0.02f
#define MOTION_STILL_TURN           0.02f

#endif /* FULL_MOTION_CONFIG_H */
