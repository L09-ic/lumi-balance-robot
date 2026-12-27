/* Host replay for Full_Function_Demo: R30 state machine + RC motion commands.
 *
 * Only board I/O is simulated.  The real production sources from
 * 03-固件工程/Full_Function_Demo/User are compiled unchanged in this
 * translation unit:
 *   motor.c  stand.c  motion_cmd.c  balance.c  lights.c
 * (fixed_motion.h and stand.h are pulled in by them).  imu.c / sbus.c / log.c
 * / freeRTOS tasks / battery / LED / buzzer are replaced by deterministic
 * stubs from host_full_stubs/ and this file - the same boundary the R30
 * replay in 04-工具/stand_test/replay.c uses.
 *
 * run_tick() mirrors one 2 ms iteration of production stand_task():
 *   ctrl_tick_wait -> DWT LATE guard (hold_tolerate("LATE") in relaxed HOLD)
 *   -> step() -> lights_show()
 *   -> every 50 ticks telemetry(), else every 5 ticks replay_motion()
 *   -> every >=1000 ms aux_telemetry()
 * stand_task() itself is an infinite loop, so its body is reproduced here
 * (the only difference is that the loop is driven from Python one tick at a
 * time).  A newer build of stand_task() with a changed schedule needs this
 * wrapper updated alongside verify_full_state.py.
 *
 * Injected `error` codes used by verify_full_state.py:
 *   0..45  mirror replay.c: 1 LA feedback missing, 2 SBUS stale 80 ms,
 *          3 SBUS failsafe flags, 4 bus-off, 5 IMU sample failure,
 *          6 mode != 1, 7 timeout out of range, 8 RW feedback missing while
 *          hot, 10 out-of-window hips (test sets sample[0]=84.5 or 26 deg;
 *          83 deg is now inside the widened 27.5..83.5 deg solve window),
 *          12 '!' stop,
 *          13..20 register/feedback omissions, 21/22 RW silent when active,
 *          25 reversed hip (test mutates sample), 26..32 register mismatches,
 *          33 EP, 34 RW missing first enable ACK, 35 TXBRP, 36 RF0L passive,
 *          37 EP fresh, 38 RF0L active, 39 USART ORE noise,
 *          40 RW ACK delayed 10 ms, 41..45 hub GR variants.
 *   FULL-only:
 *          46 SBUS offline (SBUS_GetLatest returns 0)
 *          47 SBUS frame-lost flag (bit 2)
 *          50 frozen HAL tick (three equal ticks -> TICK)
 *          51 late DWT cycle (wrapper LATE guard)
 *          52 HAL tick advances 2 ms inside step() (in-step LATE)
 *          54 enable frame TX failure (ENABLE_TX)
 *          55 LA torque command TX failure (TX)
 *   56..   reserved.
 *
 * In HOLD, 1/4/5/8/10/22/33/35/36/37/38 and 50/51/52/55 are tolerated when
 * FULL_HOLD_NO_AUTO_STOP=1 (default): the step returns before motor_command
 * (or continues for TICK/LATE/still), the drives keep the last torque, the
 * state stays HOLD and tolerant/tolerant_why are updated.  Compile this file
 * with -DFULL_HOLD_NO_AUTO_STOP=0 (verify_full_state.py's "strict" build) to
 * restore the R30 trip/disable behaviour for A/B comparison.
 *
 * 2026-12-18 leg changes: MOTION_LEG_CENTER defaults to 150 mm and CH3 is an
 * incremental height rate (105..160 mm at rest, 120..160 mm moving, solve()
 * window 98..165 mm).  verify_full_state.py compiles four FULL variants:
 * 150 tolerant/strict (current robot) and legacy120 tolerant/strict, the latter
 * with -DMOTION_LEG_CENTER=0.120f for R30 (fixed 120 mm) comparisons.
 * probe_balance_leg() is a test-only direct balance_step() entry used to check
 * that a NULL/invalid/NaN leg command falls back to MOTION_LEG_CENTER.
 *
 * R12: the probes expose motion/settling state, position and yaw
 * references, stationary compensation, and drive torque after assistance.
 *
 * Other injected controls:
 *   sw        CH6 raw value: 192 low, 992 middle, 1792 high
 *   command   1 = inject USART '!' (emergency stop) on this tick
 *   rc_set()  set CH1..CH16 raw values; CH6 is always overwritten by sw
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "motor.c"
#include "stand.c"
#include "motion_cmd.c"
#include "balance.c"
#include "lights.c"

/* ------------------------------------------------------------------ */
/* Host failure recorder: never abort the whole Python process on a   */
/* protocol/behaviour check; report it through host_error_count().     */
/* ------------------------------------------------------------------ */
static int h_host_fail;
static char h_host_msg[2048];

static void host_fail_at(int line, const char *fmt, ...)
{
    size_t used = strlen(h_host_msg);
    va_list ap;
    if (h_host_fail < 24 && used + 16U < sizeof(h_host_msg)) {
        int n = snprintf(h_host_msg + used, sizeof(h_host_msg) - used, "[L%d] ", line);
        if (n > 0 && (size_t)n < sizeof(h_host_msg) - used) {
            va_start(ap, fmt);
            vsnprintf(h_host_msg + used + (size_t)n, sizeof(h_host_msg) - used - (size_t)n, fmt, ap);
            va_end(ap);
        }
        used = strlen(h_host_msg);
        if (used + 2U < sizeof(h_host_msg)) {
            h_host_msg[used] = ';';
            h_host_msg[used + 1] = ' ';
            h_host_msg[used + 2] = 0;
        }
    }
    h_host_fail++;
}
#define HFAIL(...) host_fail_at(__LINE__, __VA_ARGS__)

/* ------------------------------------------------------------------ */
/* Fake CAN bus + drives (same model as replay.c)                      */
/* ------------------------------------------------------------------ */
static int h_enabled[N];
static int h_pending[N];
static unsigned h_hub_enables, h_hip_enables, h_disabled;
static int h_cmd_frames;
static float h_effort[N];
static int h_fault;
static Sample *h_input;
static int h_inited;

static float mock_ratio(int i)
{
    /* Injecting an IMU failure does not change a configured hub's GR. */
    if (h_fault == 5 && driver[i].gr>0.f) return driver[i].gr;
    if (h_fault == 42 && i == LW) return 0.f;
    if (h_fault == 43 && i == LW) return 7.f;
    if (h_fault == 44) return 15.76470588f;
    if (h_fault == 45) return 19.20320856f;
    return (i == LW) ? 19.20320856f : 15.76470588f;
}

/* ------------------------------------------------------------------ */
/* SBUS frame / RC channels injected by Python                         */
/* ------------------------------------------------------------------ */
static uint16_t h_rc_ch[16];
static int h_rc_ready; /* rc_reset()/rc_set() called, or first tick filled defaults */
static int h_sbus_online = 1;
static uint32_t h_rc_frames;
static sbus_frame_t h_remote;

void rc_reset(void)
{
    int i;
    for (i = 0; i < 16; i++) h_rc_ch[i] = 992U;
    h_rc_ready = 1;
}
void rc_set(int channel1, int raw)
{
    if (channel1 >= 1 && channel1 <= 16) {
        h_rc_ch[channel1 - 1] = (uint16_t)raw;
        h_rc_ready = 1;
    }
}
int read_rc_ch(int channel1)
{
    return (channel1 >= 1 && channel1 <= 16) ? (int)h_rc_ch[channel1 - 1] : -1;
}

void SBUS_Poll(void) { }
uint8_t SBUS_GetLatest(sbus_frame_t *out)
{
    if (!h_sbus_online) return 0;
    *out = h_remote;
    return 1;
}

/* ------------------------------------------------------------------ */
/* Log ring replacement: append to a 1 MiB memory buffer                */
/* ------------------------------------------------------------------ */
#define HOST_LOG_CAP (1U << 20)
static char h_log[HOST_LOG_CAP + 1];
static uint32_t h_log_len;
static uint32_t h_log_dropped;

void log_init(void) { h_log_len = 0U; h_log[0] = 0; }
uint32_t log_free(void) { return HOST_LOG_CAP - h_log_len; }
uint32_t log_dropped(void) { return h_log_dropped; }
void log_write(const char *text)
{
    size_t n;
    if (text == NULL) return;
    n = strlen(text);
    if (n == 0U) return;
    if (h_log_len + (uint32_t)n > HOST_LOG_CAP) { h_log_dropped++; return; }
    memcpy(h_log + h_log_len, text, n);
    h_log_len += (uint32_t)n;
    h_log[h_log_len] = 0;
}
const char *log_data(void) { return h_log; }
uint32_t log_len(void) { return h_log_len; }
void log_clear(void) { h_log_len = 0U; h_log[0] = 0; }

/* ------------------------------------------------------------------ */
/* Battery / LEDRC / WS2812 / buzzer stubs                             */
/* ------------------------------------------------------------------ */
#define HOST_BAT_MV 23456U
uint32_t Battery_GetVoltage_mV(void) { return h_fault==56 ? 20500U : HOST_BAT_MV; }
uint32_t Battery_GetCellVoltage_mV(void) { return HOST_BAT_MV / 6U; }
uint8_t Battery_GetSOC(void) { return 78U; }
uint16_t Battery_GetRaw(void) { return 33456U; }
uint8_t Battery_IsValid(void) { return h_fault!=57; }

static int host_vra_online(void)
{
    return h_sbus_online && !(h_remote.flags & 12U);
}
uint16_t LEDRC_GetRaw(void)
{
    return host_vra_online() ? h_rc_ch[SBUS_LED_CHANNEL - 1U] : 0U;
}
uint8_t LEDRC_GetDuty(void)
{
    int raw;
    if (!host_vra_online()) return 0U;
    raw = (int)h_rc_ch[SBUS_LED_CHANNEL - 1U];
    if (raw <= (int)(SBUS_LED_RAW_MIN + SBUS_LED_DEADBAND)) return 0U;
    if (raw >= (int)(SBUS_LED_RAW_MAX - SBUS_LED_DEADBAND)) return 100U;
    return (uint8_t)(((raw - (int)SBUS_LED_RAW_MIN - (int)SBUS_LED_DEADBAND) * 100) /
                     (int)(SBUS_LED_RAW_MAX - SBUS_LED_RAW_MIN - 2U * SBUS_LED_DEADBAND));
}
uint8_t LEDRC_IsOnline(void) { return (uint8_t)(host_vra_online() ? 1U : 0U); }
uint32_t LEDRC_GetFrames(void) { return h_rc_frames; }

WS2812_Strip_t g_strip_battery = {"battery", 0U, 0U, 0U, 0U, 0U};
WS2812_Strip_t g_strip_ambient1 = {"ambient1", 0U, 0U, 0U, 0U, 0U};
WS2812_Strip_t g_strip_ambient2 = {"ambient2", 0U, 0U, 0U, 0U, 0U};
void WS2812_StripsInit(void) { }
void WS2812_SetAll(WS2812_Strip_t *strip, uint8_t r, uint8_t g, uint8_t b)
{
    strip->r = r;
    strip->g = g;
    strip->b = b;
}
void WS2812_Show(WS2812_Strip_t *strip) { strip->shows++; }
uint32_t WS2812_GetErrorCount(WS2812_Strip_t *strip) { return strip->error_count; }

void Buzzer_PlayStartup(void) { }

/* FreeRTOS / tick / error stubs */
int ctrl_tick_wait(uint32_t timeout_ticks)
{
    (void)timeout_ticks;
    return 1;
}
void Error_Handler(void) { abort(); }
void USART1_IRQHandler(void); /* defined by production stand.c */

/* IMU is represented by the injected Sample, exactly like replay.c. */
ImuDiag imu_diag;
int imu_init(void) { return 1; }
int imu_calibrate(void) { return 1; }
void imu_bias(float out[3]) { out[0] = out[1] = out[2] = 0.f; }
#ifdef FIXED_R40
static int inject_idle_z;
void set_idle_z(float z)
{
    inject_idle_z = 1;
    imu_diag.acc[2] = 1.f;
    imu_diag.gyro[2] = z;
}
float read_idle_z(void) { return imu_diag.z_delta; }
#endif
/* Optional closed loop through the production attitude estimator. */
#include "attitude_filter.h"
static int use_filter;
static int torque_state(void)
{
#ifdef FULL_SELF_RIGHT
    return state==HOLD || state==RISING;
#else
    return state==HOLD;
#endif
}
static float filter_pitch, filter_roll;
static int filter_passive;
void seed_imu(float pitch, float roll)
{
    filter_pitch=pitch;
    filter_roll=roll;
    filter_passive=1;
}
void inject_acc(float x, float y, float z)
{
    use_filter=1;
    imu_diag.acc[0]=x; imu_diag.acc[1]=y; imu_diag.acc[2]=z;
}
float estimated_roll(void) { return filter_roll; }
float estimated_pitch(void) { return filter_pitch; }
int imu_sample(Attitude *a)
{
    *a = h_input->imu;
#ifdef FIXED_R40
    if (inject_idle_z) a->wz += imu_diag.gyro[2] - imu_diag.z_delta;
#endif
    if (h_fault == 5) { imu_diag.fault = IMU_STALE; return 0; }
    if (use_filter && (torque_state() || filter_passive)) {
        float *g=imu_diag.acc;
        float g2=g[0]*g[0]+g[1]*g[1]+g[2]*g[2];
        if (attitude_accel_check(g2,g[2],filter_pitch,filter_roll)!=IMU_OK) return 0;
        a->pitch=filter_pitch;
        a->roll=filter_roll;
        attitude_update(a,g,g2);
        filter_pitch=a->pitch;
        filter_roll=a->roll;
    } else {
        filter_pitch=a->pitch;
        filter_roll=a->roll;
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* FDCAN TX capture: validates protocol and decodes the MIT frame      */
/* ------------------------------------------------------------------ */
static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                         FDCAN_TxHeaderTypeDef *tx, uint8_t *d)
{
    int i, id = tx->Identifier == 0x7ff ? d[0] : (int)tx->Identifier;
    for (i = 0; i < N; i++) if (bus[addr[i].bus] == h && addr[i].id == id) break;
    if (i == N) {
        HFAIL("TX unknown bus/id id=%d len=%u", id, tx->DataLength);
        return 1;
    }
    if (tx->Identifier == 0x7ff) {
        /* Passive register/feedback queries only. */
        if (hot) HFAIL("query while hot state=%d", (int)state);
        if (!(d[2] == 0x33 || d[2] == 0xcc)) HFAIL("bad query code %02X", d[2]);
        if (!(d[2] == 0x33 && tx->DataLength == 4U) &&
            !(d[2] == 0xcc && tx->DataLength == 8U))
            HFAIL("bad query length %u code=%02X", tx->DataLength, d[2]);
        if (h_pending[i]) HFAIL("query collision i=%d pending=%d", i, h_pending[i]);
        h_pending[i] = d[2] == 0x33 ? d[3] : -1;
        return 0;
    }
    if (!hot) HFAIL("enable/command while passive state=%d", (int)state);
    if (tx->DataLength != 8U) HFAIL("bad data length %u", tx->DataLength);
    if (d[0] == 255) {
        if (memcmp(d, "\xff\xff\xff\xff\xff\xff\xff", 7) != 0)
            HFAIL("bad enable/disable prefix");
        if (!(d[7] == 252 || d[7] == 253)) HFAIL("bad enable/disable tail %02X", d[7]);
        if (d[7] == 252) {
            if (h_fault == 54) return 1; /* injected ENABLE_TX failure */
            if (!(state == ENABLING && arm_switch == RC_HIGH))
                HFAIL("enable outside ENABLING state=%d arm=%d", (int)state, (int)arm_switch);
            h_enabled[i] = 1;
            if (i % 3 == 2) h_hub_enables++;
            else {
                if (hot != ALL_ON) HFAIL("hip enable while hot=%d", (int)hot);
                h_hip_enables++;
            }
        } else {
            h_enabled[i] = 0;
            h_effort[i] = 0.f;
            h_disabled++;
        }
        return 0;
    }
    /* MIT torque frame. */
    if (h_fault == 55 && i == LA) return 1; /* injected TX failure */
    if (!(torque_state() && h_enabled[i] && !d[5] && !d[4] && !d[3] && d[6] < 16))
        HFAIL("command invariant state=%d i=%d en=%d d=%02X %02X %02X %02X %02X %02X %02X %02X",
              (int)state, i, h_enabled[i], d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    h_effort[i] = addr[i].sign * (((((d[6] << 8) | d[7]) * 2.f / 4095) - 1)) * driver[i].tmax;
    {
        /* R17/R20 caps are shaft-side limits. Check the wire value and the
         * converted plant value, exactly as replay.c does for R30. */
        float max_t = i == LW ? 0.70f : (i == RW ? 0.56f : JOINT_CAP);
        float ratio = i % 3 == 2 ? mock_ratio(i) : 15.76470588f;
        float scale = i % 3 == 2 ? ratio / 15.76470588f : 1.f;
#ifdef MOTOR_JUMP
        if (i%3!=2 && bal.jump.phase) max_t=bal.jump.phase==J_PUSH ? JUMP_PEAK : LANDING_JOINT_CAP;
#endif
        if (i%3!=2 && drop_joint_boost(&bal)) max_t=LANDING_JOINT_CAP;
#ifdef STAIR_JOINT_CAP
        if (i%3!=2 && (bal.stair_load & (1U<<(i/3))) && landing_active(&bal)) max_t=STAIR_JOINT_CAP;
#endif
        if (i%3==2 && wheel_recovery(&bal)) max_t=driver[i].tmax/scale;
#ifdef FULL_SELF_RIGHT
#ifdef RISE_JOINT_CAP
        if (state==RISING) max_t=i%3==2 ? RISE_WHEEL_CAP : RISE_JOINT_CAP;
#else
        if (state==RISING) max_t=i%3==2 ? RISE_WHEEL_CAP : JOINT_CAP;
#endif
#endif
        if (!(fabsf(h_effort[i]) <= max_t * scale + 1.e-5f))
            HFAIL("wire cap i=%d effort=%.6f max=%.6f", i, h_effort[i], max_t * scale);
        if (i % 3 == 2) {
            if (ratio <= 0.f) { HFAIL("hub ratio %g i=%d", ratio, i); return 1; }
            h_effort[i] *= 15.76470588f / ratio;
        }
        if (!(fabsf(h_effort[i]) <= max_t + 1.e-5f))
            HFAIL("shaft cap i=%d effort=%.6f max=%.6f", i, h_effort[i], max_t);
    }
    h_cmd_frames++;
    return 0;
}

/* Simulate the six drives responding to queries and active output. */
static void host_feed(int i)
{
    const Address *a = &addr[i];
    uint8_t d[8] = {a->id, 0, 0x33};
    float map[] = {12.5f, i % 3 == 2 ? 45.f : 30.f, i % 3 == 2 ? 10.f : 20.f};
    uint32_t values[] = {h_fault == 6 ? 2U : 1U,
                         i % 3 == 2 ? 0x30323636U : 0x30303031U,
                         h_fault == 7 ? 0U : 400U};
    int p, v;

    /* Same omissions/injections as replay.c for the R30 error code table. */
    if (h_fault == 4 || h_fault == 33 || h_fault == 35 || h_fault == 36) {
        h_pending[i] = 0;
        return;
    }
    if (h_fault == 34 && i == RW && hot == ALL_ON && state == ENABLING && h_disabled == 0)
        return;
    if (h_fault == 40 && i == RW && state == ENABLING && now_ms - since < 10U)
        return;

    values[1] = i % 3 == 2 ? 0x30323636U : 0x31323035U;
    values[2] = h_fault == 7 ? 1U : 0U;
    map[1] = i % 3 == 2 ? 200.f : 30.f;
    if (h_fault == 26 && i == LA) values[1] = 0x31323034U;
    if (h_fault == 27 && i == RW) map[1] = 150.f;
    if (h_fault == 28 && i == LA) map[2] = 10.f;
    if (h_fault == 31 && i == LW) map[2] = 20.f;
    if (h_fault == 32 && i == RW) map[2] = 20.f;
    if (!hot && h_fault == 2 && i % 3 == 2 && h_pending[i] < 0) {
        h_pending[i] = 0;
        return;
    }
    if (state == TRIPPED && i == RW && (h_fault == 29 || (h_fault == 30 && attempts < 3U)))
        return;
    if (hot == HUBS_ONLY && i % 3 != 2) return;

    if (!hot) {
        int reg = h_pending[i];
        h_pending[i] = 0;
        if (!reg) return;
        if (h_fault == 13 && ((i == LA && reg < 0) || (i == LE && reg == 0x16) || i == RW))
            return;
        if (h_fault == 14 && reg < 0) return;
        if (h_fault >= 15 && i % 3 == 2) {
            if (reg < 0 && (h_fault != 16 || i == LW)) return;
            if (h_fault == 17 && i == RW) values[1] = 0x30303031U;
            if (h_fault == 18) values[2] = 1U;
            if (h_fault == 19 && reg == 0x17 && i == RW) return;
        }
        if (h_fault == 20 && i == LA && reg < 0) return;
        if (reg == 0x14) {
            float gr = mock_ratio(i);
            if (i != LW && i != RW) { HFAIL("GR query on i=%d", i); return; }
            if (h_fault == 41 && i == LW) return;
            d[3] = 0x14;
            memcpy(d + 4, &gr, 4);
            if (!decode(a->bus, a->mst, d, now_ms, 0))
                HFAIL("GR reply decode failed i=%d", i);
            return;
        }
        if (reg > 0) {
            int k = 0;
            while (k < 6 && rid[k] != reg) k++;
            if (k >= 6) { HFAIL("unknown register %02X i=%d", reg, i); return; }
            d[3] = (uint8_t)reg;
            if (k < 3) memcpy(d + 4, values + k, 4);
            else memcpy(d + 4, map + k - 3, 4);
            if (!decode(a->bus, a->mst, d, now_ms, 0))
                HFAIL("register reply decode failed i=%d reg=%02X", i, reg);
            return;
        }
    }
    if (i == RW && ((h_fault == 21 && hot == HUBS_ONLY) ||
                    (h_fault == 22 && hot == ALL_ON))) return;
    if ((h_fault == 1 && i == LA) || (h_fault == 8 && i == RW && hot)) return;
    d[0] |= (uint8_t)(h_enabled[i] << 4);
    p = lroundf((1 + a->sign * h_input->pos[i] / map[0]) * 32767.5f);
    v = lroundf((1 + a->sign * h_input->vel[i] / map[1]) * 2047.5f);
    if (i % 3 == 2) {
        float angle = remainderf(a->sign * h_input->pos[i] * 15.76470588f, 25.f);
        float speed = a->sign * h_input->vel[i] * 15.76470588f /
                      fmaxf(1.f, mock_ratio(i));
        p = lroundf((1 + angle / 12.5f) * 32767.5f);
        v = lroundf((1 + speed / 200.f) * 2047.5f);
    }
    d[1] = (uint8_t)(p >> 8);
    d[2] = (uint8_t)p;
    d[3] = (uint8_t)(v >> 4);
    d[4] = (uint8_t)(v << 4);
    d[5] = 0;
    d[6] = d[7] = h_fault==58 ? 61 : 30;
    if (!decode(a->bus, a->mst, d, now_ms, state == TRIPPED ? 0 : (int)hot))
        HFAIL("feedback decode failed i=%d state=%d hot=%d fault=%d",
              i, (int)state, (int)hot, h_fault);
}

/* ------------------------------------------------------------------ */
/* Tick driver: one iteration of production stand_task()               */
/* ------------------------------------------------------------------ */
static unsigned h_sched_count;
static uint32_t h_last_aux;
static int h_have_cycle;
static uint32_t h_last_cycle;

int run_tick(Sample *in, float *out, int sw, int command, int error)
{
    uint32_t period = SystemCoreClock / 500U; /* 2 ms in DWT cycles */
    uint32_t cycle, now;
    int i;

    h_input = in;
    h_fault = error;
    h_cmd_frames = 0;

    if (!h_inited) {
        if (!h_rc_ready) rc_reset(); /* keep rc_set() values injected before boot */
        log_init();
        lights_init();
        motor_init();
        h_inited = 1;
    }

    /* R30 replay advanced 2 ms per tick.  Error 50 freezes the HAL tick so
     * step() sees three identical timestamps -> TICK (strict stop, or
     * hold_tolerate("TICK") when FULL_HOLD_NO_AUTO_STOP is active in HOLD). */
    if (error != 50) now_ms += 2U;
    DWT->CYCCNT += (error == 51) ? 2U * period : period;

    /* Injected SBUS frame. */
    if (error!=59) h_remote.tick = now_ms - (error == 2 ? 80U : 0U);
    h_remote.flags = error == 3 ? 8U : (error == 47 ? 4U : 0U);
    h_remote.end_byte = 0;
    for (i = 0; i < 16; i++) h_remote.ch[i] = h_rc_ch[i];
    h_remote.ch[5] = (uint16_t)sw; /* CH6, ARM_CHANNEL */
    h_sbus_online = error != 46;
    if (h_sbus_online && !(h_remote.flags & 12U)) h_rc_frames++;

    /* Optional serial stop input / line noise. */
    if (command) {
        fake.ISR = USART_ISR_RXNE_RXFNE;
        fake.RDR = '!';
        USART1_IRQHandler();
        fake.ISR = 0;
    }
    if (error == 39) {
        fake.ISR = USART_ISR_ORE;
        USART1_IRQHandler();
        fake.ISR = 0;
    }

    /* CAN error bits as used by replay.c. */
    port[0].PSR = error == 4 ? FDCAN_PSR_BO :
                  ((error == 33 || error == 37) ? FDCAN_PSR_EP : 0U);
    port[1].PSR = 0;
    port[0].TXBRP = error == 35 ? 1U : 0U;
    port[0].IR = (error == 36 || error == 38) ? FDCAN_IR_RF0L : 0U;

    /* Drives answer before this tick's control step (same order as replay.c). */
    if (state != TRIPPED || hot) for (i = 0; i < N; i++) host_feed(i);

    /* ---- stand_task() body, one 2 ms cycle ---- */
    if (!ctrl_tick_wait(portMAX_DELAY)) return (int)state;
    cycle = DWT->CYCCNT;
    now = HAL_GetTick();
    if (h_have_cycle) {
        uint32_t delta = cycle - h_last_cycle;
        if (delta > period + period / 2U && state != TRIPPED) {
            /* Mirror stand_task(): FULL_HOLD_NO_AUTO_STOP tolerates LATE. */
            if (hold_relaxed()) hold_tolerate("LATE");
            else stop("LATE", now);
        }
    } else {
        h_have_cycle = 1;
    }
    h_last_cycle = cycle;
    if (error == 52) now_ms += 2U; /* tick advances while step(now) runs */
    step(now);
    lights_show(indicator, arm_switch, now);
    if (++h_sched_count == 50U) {
        h_sched_count = 0;
        telemetry(now);
    } else if (h_sched_count % 5U == 0U) {
        replay_motion();
    }
    if ((now - h_last_aux) >= 1000U && log_free() >= 1600U) {
        h_last_aux = now;
        aux_telemetry(now);
    }

    /* Normal ticks send six torque frames.  With FULL_HOLD_NO_AUTO_STOP a
       tolerated HOLD fault (CAN/IMU/DRIVE/LEGS/TX) skips motor_command for
       that tick, so zero frames is legitimate while state stays HOLD. */
    if (torque_state()) {
        if (h_cmd_frames != 6 && !(hold_relaxed() && h_cmd_frames == 0))
            HFAIL("command frames=%d in HOLD (tolerant=%u why=%s)", h_cmd_frames,
                  tolerant, tolerant_why);
    } else if (h_cmd_frames != 0) {
        HFAIL("command frames=%d state=%d", h_cmd_frames, (int)state);
    }
    if (state == TRIPPED && hot && h_disabled < (hot == HUBS_ONLY ? 2U : 6U))
        HFAIL("disabled frames=%u hot=%d", h_disabled, (int)hot);

    memcpy(out, h_effort, sizeof(h_effort));
    return (int)state;
}

/* ------------------------------------------------------------------ */
/* Motion command probe: unit-test production motion_update() directly */
/* ------------------------------------------------------------------ */
static MotionState h_probe;

void probe_reset(void) { motion_init(&h_probe); }

void probe_update_ex(int speed_raw, int turn_raw, int leg_raw,
                     int valid, int run, int frame_null, float dt)
{
    sbus_frame_t f;
    int i;
    for (i = 0; i < 16; i++) f.ch[i] = 992U;
    f.ch[MOTION_CH_SPEED - 1U] = (uint16_t)speed_raw;
    f.ch[MOTION_CH_TURN - 1U] = (uint16_t)turn_raw;
    f.ch[MOTION_CH_LEG - 1U] = (uint16_t)leg_raw;
    f.flags = 0;
    f.end_byte = 0;
    f.tick = 0;
    motion_update(&h_probe, (valid && !frame_null) ? &f : NULL, valid, run, dt);
}

void probe_update(int speed_raw, int turn_raw, int leg_raw,
                  int valid, int run, float dt)
{
    probe_update_ex(speed_raw, turn_raw, leg_raw, valid, run, 0, dt);
}

void probe_read(float out[8])
{
    out[0] = h_probe.cmd.speed;
    out[1] = h_probe.cmd.turn;
    out[2] = h_probe.cmd.leg;
    out[3] = h_probe.cmd.leg_rate;
    out[4] = h_probe.target_speed;
    out[5] = h_probe.target_turn;
    out[6] = h_probe.target_leg;
    out[7] = h_probe.leg_setpoint;
}

/* Test-only: call production balance_step() with an arbitrary leg command.
 * Out-of-range / NaN leg values must fall back to MOTION_LEG_CENTER (150 mm). */
int probe_balance_leg(const float *in, float *out, int starting, float leg_cmd)
{
    Sample s;
    MotionCmd c;
    Balance b;
    memcpy(&s, in, sizeof(s));
    memset(&c, 0, sizeof(c));
    c.leg = leg_cmd;
    memset(&b, 0, sizeof(b));
    return balance_step(&b, &s, out, starting, &c);
}

/* Test-only: controlled balance_step() run for R5 motion-mode isolation.
 * Starts from a zeroed Balance (only flags/path/settle/trim/load/observer
 * states and speed_cmd preset), runs one production balance_step(), and
 * returns selected post-step fields:
 *   state[0]=motion_used state[1]=near_origin state[2]=trim state[3]=load
 *   state[4]=compensation state[5]=load_magnitude state[6]=blend
 *   state[7]=speed state[8]=crawl
 * The MotionCmd carries speed_cmd only.  motion_used=1 with speed_cmd=0 is
 * "motion run, stick released/still" (R5: near_origin/crawl re-engage, x2 and
 * trim stay in the motion path); speed_cmd>0.02 is "driving" (near_origin=0). */
int probe_balance_iso(const float *in, float *out, float *state,
                      int motion_used, float path, float iref,
                      float settle, float trim, float near_origin,
                      float load, float drive, int initialized,
                      float load_magnitude, float crawl, float speed_cmd)
{
    Sample s;
    MotionCmd c;
    Balance b;
    int ok;
    memcpy(&s, in, sizeof(s));
    memset(&b, 0, sizeof(b));
    memset(&c, 0, sizeof(c));
    b.motion_used = motion_used;
    /* The probe supplies the captured reference during the quiet window. */
    b.stop_anchor = motion_used && speed_cmd == 0.f;
    b.path = path;
    b.iref = iref;
    b.settle = settle;
    b.trim = trim;
    b.near_origin = near_origin;
    b.load = load;
    b.drive = drive;
    b.initialized = initialized;
    b.load_magnitude = load_magnitude;
    b.crawl = crawl;
    c.speed = speed_cmd;
    b.leg_cmd = MOTION_LEG_CENTER;
    ok = balance_step(&b, &s, out, 0, &c);
    state[0] = (float)b.motion_used;
    state[1] = b.near_origin;
    state[2] = b.trim;
    state[3] = b.load;
    state[4] = b.compensation;
    state[5] = b.load_magnitude;
    state[6] = b.blend;
    state[7] = b.speed;
    state[8] = b.crawl;
    return ok;
}

/* Test-only: call production fixed_assist() with a sentinel state.  Returns
 * the post-call wheel torques in out[6] and the assist state in state[8]:
 *   state[0..1]=request, [2..3]=assist, [4..5]=slow_speed, [6..7]=rolling. */
int probe_fixed_assist(const float *in, float *out, float *state,
                       int motion_used, float speed_cmd)
{
    Sample s;
    Balance b;
    int i;
    memcpy(&s, in, sizeof(s));
    memset(&b, 0, sizeof(b));
    memset(out, 0, 6U * sizeof(float));
    b.motion_used = motion_used;
    b.speed_cmd = speed_cmd;
    b.settle = 1.f;
    b.blend = 1.f;
    for (i = 0; i < 2; i++) {
        b.request[i] = 0.2f;
        b.assist[i] = 0.1f;
        b.slow_speed[i] = 0.05f;
        b.rolling[i] = 0.1f;
    }
    out[2] = 0.2f;
    out[5] = 0.2f;
    fixed_assist(&b, &s, out);
    for (i = 0; i < 2; i++) {
        state[i] = b.request[i];
        state[2 + i] = b.assist[i];
        state[4 + i] = b.slow_speed[i];
        state[6 + i] = b.rolling[i];
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* Introspection API                                                   */
/* ------------------------------------------------------------------ */
int read_state(void) { return (int)state; }
const char *status_text(void) { return reason; }
unsigned read_diagonal(void) { return bal.diagonal_count; }
unsigned read_drops(void) { return bal.drops; }
unsigned read_hits(void) { return bal.hits; }
unsigned read_shock_ticks(void) { return imu_diag.shock_ticks; }
int read_blocked(void) { return bal.blocked; }
unsigned read_tolerant(void) { return tolerant; }
const char *read_tolerant_why(void) { return tolerant_why; }
unsigned off_status(void) { return off_mask; }
unsigned expected_off_status(void) { return expected_off; }
unsigned stop_attempts(void) { return attempts; }
unsigned elapsed_ms(void) { return elapsed; }
int read_hot(void) { return (int)hot; }
int read_kill(void) { return kill; }
int read_latched(void) { return latched; }
int read_soft_trip(void) { return soft_trip; }
int read_attempting(void) { return attempting; }
int read_rejected(void) { return rejected; }
int read_normal_exit(void) { return normal_exit; }
unsigned read_channel(void) { return channel; }
int read_rc_ok(void) { return rc_ok; }
int read_arm(void) { return (int)arm_switch; }
int read_indicator(void) { return (int)indicator; }
unsigned read_since(void) { return since; }
unsigned read_expected_off(void) { return expected_off; }
unsigned read_disabled_count(void) { return h_disabled; }
unsigned enabled_hubs(void) { return h_hub_enables; }
unsigned enabled_hips(void) { return h_hip_enables; }

float read_speed(int i) { return sample.vel[i]; }
float read_pos(int i) { return sample.pos[i]; }
float read_path(void) { return bal.path; }
float read_torque(int i) { return torque[i]; } /* pre-ramp command torque (R30 API) */
float read_effort(int i) { return h_effort[i]; } /* post-ramp, post-quantisation */

float read_bal_iref(void) { return bal.iref; }
float read_bal_yawref(void) { return bal.yawref; }
float read_bal_speed_cmd(void) { return bal.speed_cmd; }
float read_bal_turn_cmd(void) { return bal.turn_cmd; }
float read_bal_leg_cmd(void) { return bal.leg_cmd; }
float read_bal_leg_rate(void) { return bal.leg_rate; }
float read_leg_setpoint(void) { return motion.leg_setpoint; }
float read_bal_speed(void) { return bal.speed; }
float read_bal_yaw(void) { return bal.yaw; }
float read_bal_length(int i) { return bal.length[i]; }
float read_bal_trim(void) { return bal.trim; }
float read_bal_compensation(void) { return bal.compensation; }
float read_bal_near_origin(void) { return bal.near_origin; }
float read_bal_blend(void) { return bal.blend; }
float read_bal_load(void) { return bal.load; }
float read_bal_load_magnitude(void) { return bal.load_magnitude; }
float read_bal_crawl(void) { return bal.crawl; }
float read_bal_momentum(void) { return bal.momentum; }
float read_bal_drive(void) { return bal.drive; }
int read_motion_used(void) { return bal.motion_used; }
int read_motion_active(void) { return full_motion_active(&bal); }
float read_bal_assist(int i) { return (i >= 0 && i < 2) ? bal.assist[i] : 0.f; }
float read_bal_rolling(int i) { return (i >= 0 && i < 2) ? bal.rolling[i] : 0.f; }
float read_bal_request(int i) { return (i >= 0 && i < 2) ? bal.request[i] : 0.f; }
float read_bal_slow_speed(int i) { return (i >= 0 && i < 2) ? bal.slow_speed[i] : 0.f; }
float read_cmd_speed(void) { return motion.cmd.speed; }
float read_cmd_turn(void) { return motion.cmd.turn; }
float read_cmd_leg(void) { return motion.cmd.leg; }
float read_cmd_leg_rate(void) { return motion.cmd.leg_rate; }
float read_target_speed(void) { return motion.target_speed; }
float read_target_turn(void) { return motion.target_turn; }
float read_target_leg(void) { return motion.target_leg; }

const char *read_refusal_why(void) { return refusal.why ? refusal.why : ""; }
int read_refusal_oc10(int i) { return (i >= 0 && i < 2) ? refusal.oc10[i] : -1; }
unsigned read_refusal_tick(void) { return refusal.tick; }
int read_refusal_pitch_mdeg(void) { return (int)(refusal.at_edge.imu.pitch * 1000.f / DEG); }

int read_history_pending(void) { return (int)history_pending; }
int read_trend_pending(void) { return (int)trend_pending; }

int led_color(void)
{
    return (int)(((uint32_t)g_strip_ambient1.r << 16) |
                 ((uint32_t)g_strip_ambient1.g << 8) |
                 (uint32_t)g_strip_ambient1.b);
}
int led_color2(void)
{
    return (int)(((uint32_t)g_strip_ambient2.r << 16) |
                 ((uint32_t)g_strip_ambient2.g << 8) |
                 (uint32_t)g_strip_ambient2.b);
}
unsigned led_shows(void) { return g_strip_ambient1.shows; }

const char *last_report(void)
{
    report[sizeof(report) - 1U] = 0;
    return report;
}

/* Same on-demand replay interface as R30's replay.c.  Note that run_tick()
 * already drains pending replay lines through stand_task's schedule, so this
 * is mainly useful for API parity and for replaying while auto-drain is off. */
const char *next_motion(void)
{
    report[0] = 0;
    replay_motion();
    report[sizeof(report) - 1U] = 0;
    return report;
}

int host_error_count(void) { return h_host_fail; }
const char *host_error_text(void) { return h_host_msg; }

#ifdef MOTOR_JUMP
unsigned jump_phase(void) { return bal.jump.phase; }
unsigned jump_number(void) { return jump_count; }
const char *jump_status(void) { return jump_reason; }
#endif
