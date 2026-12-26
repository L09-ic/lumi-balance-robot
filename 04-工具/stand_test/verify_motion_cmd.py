"""Standalone host check of Full_Function_Demo/User/motion_cmd.c.

Checks the SBUS channel mapping, deadbands, hard limits and slew rates without
any HAL, FreeRTOS or hardware dependency (only stub sbus.h + the real
motion_cmd.c / stand.h / motion_config.h).

Run:
  .\\04-工具\\wheel_sim\\.venv\\Scripts\\python.exe -X utf8 04-工具/stand_test/verify_motion_cmd.py
"""
from pathlib import Path
import os
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
USER = ROOT / "03-固件工程" / "Full_Function_Demo" / "User"
TMP = ROOT / "99-临时文件"

SBUS_STUB = r"""
#ifndef SBUS_H
#define SBUS_H
#include <stdint.h>
typedef struct {
    uint16_t ch[16];
    uint8_t flags;
    uint8_t end_byte;
    uint32_t tick;
} sbus_frame_t;
#endif
"""

TEST_C = r"""
#include "motion_cmd.h"
#include "motion_config.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static void frame(sbus_frame_t *f, int ch2, int ch4, int ch3)
{
    int i;
    memset(f, 0, sizeof(*f));
    for (i = 0; i < 16; i++) f->ch[i] = (uint16_t)MOTION_RAW_CENTER;
    f->ch[MOTION_CH_SPEED - 1U] = (uint16_t)ch2;
    f->ch[MOTION_CH_TURN - 1U] = (uint16_t)ch4;
    f->ch[MOTION_CH_LEG - 1U] = (uint16_t)ch3;
}

static void steps(MotionState *m, const sbus_frame_t *f, int valid, int run, int n)
{
    int i;
    for (i = 0; i < n; i++) motion_update(m, f, valid, run, 0.002f);
}

int main(void)
{
    MotionState m;
    sbus_frame_t f, c;
    int n;
    int mid = MOTION_RAW_CENTER;
    int lo = MOTION_RAW_MIN;
    int hi = MOTION_RAW_MAX;
    int db = MOTION_STICK_DEADBAND;
    /* 2026-12-16 real-machine test: CH2 high = forward.  Keep this test
       following the configured MOTION_SPEED_REVERSE direction. */
    int fwd = MOTION_SPEED_REVERSE ? hi : lo;
    int rev = MOTION_SPEED_REVERSE ? lo : hi;
    int fwd_db = MOTION_SPEED_REVERSE ? mid + db + 1 : mid - db - 1;

    printf("=== motion_cmd mapping / limits / slews ===\n");
    motion_init(&m);
    CHECK(m.cmd.speed == 0.0f && m.cmd.turn == 0.0f && m.cmd.leg == MOTION_LEG_CENTER,
          "init defaults");
    CHECK(m.leg_setpoint == MOTION_LEG_CENTER, "init leg setpoint");

    /* All sticks centred -> no command, leg 120 mm. */
    frame(&c, mid, mid, mid);
    steps(&m, &c, 1, 1, 10);
    CHECK(m.cmd.speed == 0.0f && m.cmd.turn == 0.0f && m.cmd.leg == MOTION_LEG_CENTER,
          "centre deadband, got v=%g w=%g leg=%g", m.cmd.speed, m.cmd.turn, m.cmd.leg);

    /* Just outside deadband: tiny positive speed / turn / extension. */
    frame(&f, fwd_db, mid - db - 1, mid + db + 1);
    motion_init(&m);
    motion_update(&m, &f, 1, 1, 0.002f);
    CHECK(m.cmd.speed > 0.0f && m.cmd.speed < 0.01f, "speed deadband edge, got %g", m.cmd.speed);
    CHECK(m.cmd.turn > 0.0f && m.cmd.turn < 0.01f, "turn deadband edge, got %g", m.cmd.turn);
    CHECK(m.cmd.leg > MOTION_LEG_CENTER && m.cmd.leg < MOTION_LEG_CENTER + 0.001f,
          "leg deadband edge, got %g", m.cmd.leg);
    CHECK(m.cmd.leg_rate > 0.0f && m.cmd.leg_rate <= MOTION_LEG_RATE + 1e-6f,
          "leg rate, got %g", m.cmd.leg_rate);

    /* Inside deadband exactly is zero. */
    frame(&f, mid - db, mid - db, mid - db);
    motion_init(&m);
    steps(&m, &f, 1, 1, 5);
    CHECK(m.cmd.speed == 0.0f && m.cmd.turn == 0.0f && m.cmd.leg == MOTION_LEG_CENTER,
          "exact deadband -> 0");

    /* 2026-12-18 incremental CH3 (self-centring gimbal): stick deflection is
     * a height RATE; release holds the new height; CH6 low returns to 150. */
    frame(&f, mid, mid, hi);
    motion_init(&m);
    steps(&m, &f, 1, 1, 50);  /* 0.1 s full up = +7 mm (150 -> 157) */
    {
        float raised = m.target_leg;
        float expect = MOTION_LEG_CENTER + 0.1f * MOTION_LEG_STICK_RATE;
        CHECK(fabsf(raised - expect) < 2e-4f, "incremental raise %g (expect %g)", raised, expect);
        CHECK(fabsf(m.cmd.leg - raised) < 2e-4f, "ramped leg follows %g", m.cmd.leg);
        frame(&f, mid, mid, mid);   /* self-centre = no height change */
        steps(&m, &f, 1, 1, 500);
        CHECK(fabsf(m.target_leg - raised) < 1e-6f, "release holds height %g", m.target_leg);
        CHECK(fabsf(m.cmd.leg - raised) < 1e-6f, "release keeps leg %g", m.cmd.leg);
        frame(&f, mid, mid, lo);
        steps(&m, &f, 1, 1, 100);
        CHECK(m.target_leg < raised - 0.01f, "incremental lower %g", m.target_leg);
        raised = m.target_leg;
        frame(&f, mid, mid, mid);
        steps(&m, &f, 1, 1, 500);
        CHECK(fabsf(m.target_leg - raised) < 1e-6f, "release holds lowered %g", m.target_leg);
        steps(&m, &f, 1, 0, 1000);  /* not HOLD -> home 150 */
        CHECK(fabsf(m.target_leg - MOTION_LEG_CENTER) < 1e-6f &&
              fabsf(m.cmd.leg - MOTION_LEG_CENTER) < 1e-6f, "CH6 low home 150");
    }

    /* Full forward (+3 m/s) after 9 s; check acceleration ramp and hard cap. */
    frame(&f, fwd, mid, mid);
    motion_init(&m);
    motion_update(&m, &f, 1, 1, 0.002f);
    CHECK(fabsf(m.cmd.speed - MOTION_JERK * 0.002f * 0.002f) < 1e-6f,
          "first speed step %g", m.cmd.speed);
    steps(&m, &f, 1, 1, 4499);   /* > 9 s; snap to target */
    CHECK(fabsf(m.cmd.speed - MOTION_SPEED_MAX) < 1e-5f,
          "9 s full forward %g", m.cmd.speed);
    CHECK(m.target_speed == MOTION_SPEED_MAX, "target speed %g", m.target_speed);
    steps(&m, &f, 1, 1, 200);
    CHECK(m.cmd.speed <= MOTION_SPEED_MAX + 1e-6f, "speed capped %g", m.cmd.speed);

    /* Full reverse (-3 m/s). */
    frame(&f, rev, mid, mid);
    motion_init(&m);
    steps(&m, &f, 1, 1, 4500);
    CHECK(fabsf(m.cmd.speed + MOTION_SPEED_MAX) < 1e-5f, "full reverse %g", m.cmd.speed);

    /* Near rest, a live counter-command crosses zero promptly in either
       direction. A fast rolling chassis still uses the ordinary ramp. */
    for (n=-1; n<=1; n+=2) {
        motion_init(&m);
        frame(&f, n>0 ? rev : fwd, mid, mid);
        m.feedback=1;
        m.cmd.speed=.24f*n;
        m.measured_speed=.45f*n;
        steps(&m,&f,1,1,1);
        CHECK(n*m.cmd.speed>.238f, "rolling reversal");
        m.measured_speed=.12f*n;
        steps(&m,&f,1,1,75);
        CHECK(n*m.cmd.speed<0.f, "near-stop reversal %g",m.cmd.speed);
    }

    /* Jitter around a held demand must not feed the ramp. A genuine
       adjustment still follows the stick, with a bounded offset. */
    for (n=-1; n<=1; n+=2) {
        float held, expected;
        int raw = mid + n*300;
        int i;
        motion_init(&m);
        frame(&f, raw, mid, mid);
        steps(&m, &f, 1, 1, 2500);
        held=m.target_speed;
        for (i=0; i<100; ++i) {
            frame(&f, raw+(i%2 ? 10 : -10), mid, mid);
            steps(&m, &f, 1, 1, 7);
            CHECK(m.target_speed==held && m.cmd.speed==held, "throttle jitter %g",m.cmd.speed);
        }
        frame(&f, raw+25*n, mid, mid);
        steps(&m, &f, 1, 1, 400);
        expected=held*(300-db+25)/(300-db);
        CHECK(n*(m.target_speed-held)>.05f && fabsf(m.target_speed-expected)<.041f,
              "small throttle change %g", m.target_speed);
        frame(&f, n>0 ? rev : fwd, mid, mid);
        steps(&m, &f, 1, 1, 1);
        CHECK(n*m.target_speed == -MOTION_SPEED_MAX, "immediate reversal");
        steps(&m, &c, 1, 1, 1);
        CHECK(m.filtered_speed==0.f && m.stick_speed==0.f && m.target_speed==0.f,
              "immediate release");
        steps(&m, &f, 1, 1, 1);
        steps(&m, &f, 0, 1, 1);
        CHECK(!m.filtered_speed && !m.stick_speed, "RC loss clears filter");
    }
    /* Check independent measured and commanded height sources. A single
       shorter/longer leg must derate even before reaching the speed cap. */
    for (n=0; n<7; ++n) {
        float rate;
        motion_init(&m);
        frame(&f, fwd, mid, mid);
        m.feedback=1;
        m.cmd.speed=m.measured_speed=.4f;
        m.accel=MOTION_DRIVE_ACCEL;
        if (n==1) m.shortest=.120f;
        if (n==2) m.longest=.185f;
        if (n==3) m.cmd.leg=m.leg_setpoint=.120f;
        if (n==4) m.cmd.leg=m.leg_setpoint=.185f;
        if (n==5) m.shortest=.130f;
        if (n==6) m.longest=.175f;
        motion_update(&m, &f, 1, 1, .002f);
        rate=(m.cmd.speed-.4f)/.002f;
        CHECK(fabsf(rate-(n==0 ? .42f : n>=5 ? .3675f : .21f))<.0001f,
              "height-dependent drive %d %g",n,rate);
    }

    /* Full left/right turn at rest: allow the longer 5 rad/s ramp. */
#ifndef MOTION_TURN_ROLLING
#define MOTION_TURN_ROLLING MOTION_TURN_MAX
#endif
    frame(&f, mid, lo, mid);
    motion_init(&m);
    steps(&m, &f, 1, 1, 1800);
    CHECK(fabsf(m.cmd.turn - MOTION_TURN_MAX) < 1e-5f, "full left turn %g", m.cmd.turn);
    frame(&f, mid, hi, mid);
    motion_init(&m);
    steps(&m, &f, 1, 1, 1800);
    CHECK(fabsf(m.cmd.turn + MOTION_TURN_MAX) < 1e-5f, "full right turn %g", m.cmd.turn);

    /* Turn authority is speed-dependent: at 3.0 m/s it drops to 0.66 rad/s. */
    frame(&f, fwd, lo, mid);
    motion_init(&m);
    steps(&m, &f, 1, 1, 4500);
    CHECK(fabsf(m.cmd.speed - MOTION_SPEED_MAX) < 1e-5f, "speed at turn derate %g", m.cmd.speed);
    CHECK(fabsf(m.target_turn - MOTION_TURN_MIN) < 1e-5f,
          "turn cap at 3 m/s %g", m.target_turn);
    CHECK(fabsf(m.cmd.turn - MOTION_TURN_MIN) < 1e-5f,
          "turn ramped at 3 m/s %g", m.cmd.turn);
    CHECK(m.target_turn >= -MOTION_TURN_MAX && m.target_turn <= MOTION_TURN_MAX,
          "turn cap within global range");

    /* During braking the measured speed can exceed both target and ramp. */
    frame(&f, mid, lo, mid);
    m.measured_speed = -3.30f;
    motion_update(&m, &f, 1, 1, 0.002f);
    CHECK(fabsf(m.target_turn - 0.60f) < 1e-5f, "lateral cap %g", m.target_turn);
    CHECK(fabsf(m.cmd.turn - (MOTION_TURN_MIN-.002f*MOTION_TURN_ACCEL)) < 1e-5f,
          "steering must ramp down without a step");

    motion_init(&m);
    m.cmd.speed = .020f;
    m.measured_speed = .12f;
    motion_update(&m, &f, 1, 1, .002f);
    CHECK(m.cmd.speed > .018f, "braking while still rolling");
    m.measured_speed = .015f;
    motion_update(&m, &f, 1, 1, .002f);
    CHECK(m.cmd.speed == 0.f, "neutral capture while steering");
    frame(&f, fwd, mid, mid);
    motion_update(&m, &f, 1, 1, .002f);
    CHECK(m.cmd.speed > 0.f, "new forward demand must release the stop");

    /* Hard braking is only available on neutral with feedback present.
       Rate must reduce with lag, steering, restricted leg travel or risk. */
    {
        int dir, test;
        for (dir=-1; dir<=1; dir+=2) {
            for (test=0; test<8; ++test) {
                float initial, delta;
                motion_init(&m);
                m.feedback = test != 1;
                m.cmd.speed = dir * (test == 6 ? .8f : 2.3f);
                m.measured_speed = m.cmd.speed + (test == 2 ? dir*.56f : 0.f);
                if (test == 3) m.risk = 1.f;
                if (test == 4) m.shortest = .120f;
                if (test == 5) m.cmd.turn = 1.f;
                if (test == 7) m.longest = .185f;
                initial = m.cmd.speed;
                motion_update(&m, &c, 1, 1, .002f);
                delta = dir*(initial - m.cmd.speed);
                if (test == 0) {
                    CHECK(m.brake_slope && fabsf(delta-.0048f)<2e-7f, "full brake %g", delta);
                } else {
                    CHECK(delta>0.f && delta<=.0012002f, "brake case %d %g", test, delta);
                }
                frame(&f, dir>0 ? rev : fwd, mid, mid);
                initial = m.cmd.speed;
                motion_update(&m, &f, 1, 1, .002f);
                CHECK(!m.brake_slope && dir*m.cmd.speed>0.f &&
                      dir*(initial-m.cmd.speed)<=.0012002f, "reversal must clear braking");
            }
        }
        motion_init(&m);
        m.feedback = 1;
        m.brake_slope = 3.f;
        m.cmd.speed = m.measured_speed = MOTION_BRAKE_KNEE;
        motion_update(&m, &c, 1, 1, .002f);
        CHECK(fabsf(m.cmd.speed - (.25f-.002f*.06f))<1e-7f, "braking taper");
        motion_update(&m, &c, 1, 0, .002f);
        CHECK(!m.brake_slope && !m.feedback && m.cmd.speed==0.f, "disarm reset");
    }

    /* Mid-speed point of the 150 mm envelope: 1.0 m/s, partial low-speed boost. */
    {
        int raw_v1 = mid + db + (int)((MOTION_RAW_MAX - mid - db) * (1.0f / MOTION_SPEED_MAX));
        frame(&f, raw_v1, lo, mid);
        motion_init(&m);
        steps(&m, &f, 1, 1, 4500);
        CHECK(fabsf(m.cmd.speed - 1.0f) < 0.01f, "mid-speed target %g", m.cmd.speed);
        CHECK(fabsf(m.cmd.turn - (MOTION_TURN_BASE - MOTION_TURN_DERATE + (MOTION_TURN_ROLLING-MOTION_TURN_BASE)/3.f)) < 0.02f,
              "turn cap at 1 m/s %g", m.cmd.turn);
    }

    /* Leg range: raw high -> 200 mm, raw low -> 105 mm; slew 0.07 m/s. */
    frame(&f, mid, mid, hi);
    motion_init(&m);
    motion_update(&m, &f, 1, 1, 0.002f);
    CHECK(fabsf(m.cmd.leg_rate - MOTION_LEG_RATE) < 2e-4f, "leg slew %g", m.cmd.leg_rate);
    n = (int)ceilf((MOTION_LEG_MAX - MOTION_LEG_CENTER) / (MOTION_LEG_RATE * 0.002f));
    steps(&m, &f, 1, 1, n + 10);
    CHECK(fabsf(m.cmd.leg - MOTION_LEG_MAX) < 1e-6f, "leg max %g", m.cmd.leg);
    CHECK(fabsf(m.cmd.leg_rate) < 1e-6f, "leg rate settles to 0, got %g", m.cmd.leg_rate);

    frame(&f, mid, mid, lo);
    steps(&m, &f, 1, 1, 1000);
    CHECK(fabsf(m.cmd.leg - MOTION_LEG_MIN) < 1e-6f, "leg min %g", m.cmd.leg);

    /* Moving leg lower limit: 105 mm is clamped to 120 mm while driving. */
    frame(&f, fwd, mid, lo);
    motion_init(&m);
    steps(&m, &f, 1, 1, 4500);
    CHECK(fabsf(m.target_leg - MOTION_LEG_MIN_MOVING) < 1e-6f,
          "moving leg target %g", m.target_leg);
    CHECK(fabsf(m.cmd.leg - MOTION_LEG_MIN_MOVING) < 1e-6f,
          "moving leg command %g", m.cmd.leg);

    /* Interlock: from 105 mm at rest, a speed request first extends the leg
     * to 120 mm while keeping speed/turn at zero. */
    frame(&f, mid, mid, lo);
    motion_init(&m);
    steps(&m, &f, 1, 1, 1000);
    CHECK(fabsf(m.cmd.leg - MOTION_LEG_MIN) < 1e-6f, "interlock start leg %g", m.cmd.leg);
    frame(&f, fwd, mid, lo);
    steps(&m, &f, 1, 1, 5);
    CHECK(m.target_speed == 0.0f && m.cmd.speed == 0.0f, "interlock holds speed");
    CHECK(m.target_leg == MOTION_LEG_MIN_MOVING, "interlock extends leg target");
    steps(&m, &f, 1, 1, 250);
    CHECK(m.cmd.leg >= MOTION_LEG_MIN_MOVING - 1e-6f, "interlock leg extended %g", m.cmd.leg);
    CHECK(fabsf(m.target_speed - 1.2f) < 1e-5f,
          "interlock releases speed %g", m.target_speed);
    CHECK(m.cmd.speed > 0.0f, "interlock speed ramps after leg ready");

    /* run=0 ramps back to rest; invalid link in run keeps leg, zeros v/w. */
    frame(&f, fwd, lo, hi);
    motion_init(&m);
    steps(&m, &f, 1, 1, 1750);  /* allow for 185 mm drive ramp */
    CHECK(m.cmd.speed > 0.6f && m.cmd.leg > 0.13f, "before stop");
    steps(&m, &f, 1, 0, 1000);
    CHECK(m.cmd.speed == 0.0f && m.cmd.turn == 0.0f && m.cmd.leg == MOTION_LEG_CENTER,
          "run=0 rest %g %g %g", m.cmd.speed, m.cmd.turn, m.cmd.leg);

    motion_init(&m);
    steps(&m, &f, 1, 1, 500);
    {
        float held = m.cmd.leg;
        steps(&m, &c, 0, 1, 1);
        CHECK(m.target_speed == 0.0f && m.target_turn == 0.0f, "invalid link zero targets");
        CHECK(m.cmd.speed < 0.7f && m.cmd.speed > 0.0f, "invalid link ramps v down %g", m.cmd.speed);
        CHECK(m.cmd.leg == held, "invalid link holds leg %g vs %g", m.cmd.leg, held);
        steps(&m, &c, 0, 1, 1000);
        CHECK(m.cmd.speed == 0.0f && m.cmd.turn == 0.0f, "invalid link reaches zero");
    }

    /* NaN / out-of-range channel values are clamped by stick_axis. */
    frame(&f, 0, 65535, 0);
    motion_init(&m);
    steps(&m, &f, 1, 1, 4500);
    CHECK(m.cmd.speed >= -MOTION_SPEED_MAX && m.cmd.speed <= MOTION_SPEED_MAX, "clamp v");
    CHECK(m.cmd.turn >= -MOTION_TURN_MAX && m.cmd.turn <= MOTION_TURN_MAX, "clamp w");
    CHECK(m.cmd.leg >= MOTION_LEG_MIN && m.cmd.leg <= MOTION_LEG_MAX, "clamp leg");

    /* All 11-bit endpoints are symmetric. */
    frame(&f, fwd, hi, hi);
    motion_init(&m);
    steps(&m, &f, 1, 1, 4500);
    CHECK(fabsf(m.cmd.speed - 1.2f) < 1e-5f, "fwd endpoint at upper height");
    CHECK(fabsf(m.cmd.turn + (MOTION_TURN_BASE-1.2f*MOTION_TURN_DERATE+.2f*(MOTION_TURN_ROLLING-MOTION_TURN_BASE))*0.65f) < 1e-5f, "raw max -> -turn cap at speed");
    CHECK(fabsf(m.cmd.leg - MOTION_LEG_MAX_MOVING) < 1e-6f, "raw max -> leg max");

    if (failures == 0)
    {
        printf("PASS: motion_cmd mapping / limits / slews\n");
        return 0;
    }
    printf("FAILURES: %d\n", failures);
    return 1;
}
"""


def find_gcc():
    gcc = shutil.which("gcc")
    if gcc:
        return gcc
    for c in (r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe",):
        if Path(c).exists():
            return c
    return None


def main():
    gcc = find_gcc()
    if not gcc:
        print("gcc not found")
        return 2
    TMP.mkdir(parents=True, exist_ok=True)
    build = TMP / "motion_cmd_verify"
    if build.exists():
        shutil.rmtree(build)
    build.mkdir(parents=True)
    (build / "sbus.h").write_text(SBUS_STUB, encoding="utf-8")
    (build / "test_motion_cmd.c").write_text(TEST_C, encoding="utf-8")
    exe = build / "test_motion_cmd.exe"
    cmd = [gcc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2",
           "-I", str(build), "-I", str(USER),
           str(USER / "motion_cmd.c"), str(build / "test_motion_cmd.c"),
           "-o", str(exe), "-lm"]
    env = os.environ.copy()
    env.update(TMP=str(build), TEMP=str(build), TMPDIR=str(build))
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env.get("PATH", "")
    print("gcc:", gcc)
    subprocess.run(cmd, check=True, env=env)
    r = subprocess.run([str(exe)], check=False, env=env)
    if r.returncode == 0:
        shutil.rmtree(build, ignore_errors=True)
    return r.returncode


if __name__ == "__main__":
    sys.exit(main())
