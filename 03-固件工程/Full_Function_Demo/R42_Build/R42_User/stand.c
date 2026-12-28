#include "motor.h"
#ifdef FIXED_R10
#include "fixed_motion.h"
#endif
#include "lights.h"
#include "sbus.h"
#include "usart.h"
#include "log.h"
#include "motion_cmd.h"
#include "motion_config.h"
#include "battery.h"
#include "led_rc.h"
#include "ws2812_strips.h"
#include "buzzer.h"
#include "ctrl_tick.h"
#include "demo_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tim.h"
#ifndef FIXED_HOST
#include "tof.h"
#endif
#include <string.h>
#include <stdio.h>
#include <math.h>

typedef enum { MONITOR, READY, ENABLING, HOLD, TRIPPED, RISING } State;
static const char *const labels[]={"MONITOR","READY","ENABLING","HOLD","TRIPPED","RISING"};
static State state;
static const char *reason="boot";
static Balance bal;
static Sample sample;
static float torque[N];
static int recovery_sent;
static MotionState motion;
static sbus_frame_t rc_frame;
static int rc_ok;
static uint32_t since;
static DrivePhase hot;
static uint32_t started;
static unsigned elapsed, off_mask, expected_off, attempts;
static float peak_angle[2], peak_path, peak_hip, peak_wheel, peak_error;
static unsigned tolerant;
static const char *tolerant_why="-";
static int normal_exit;
static struct {
    const char *why;
    uint32_t tick;
    int oc10[2];
    Sample at_edge;
} refusal;
#ifndef FIXED_HOST
extern int watchdog_reset;
#endif
#ifdef FIXED_FAST
#define ENABLE_TIMEOUT_MS 30U
#define RETRY_HOLD_MS 100U
#else
#define ENABLE_TIMEOUT_MS 6U
#define RETRY_HOLD_MS 0U
#endif

#ifdef FIXED_R40
#include "fixed_yaw.h"
static YawIdle yaw_idle;
static float yaw_boot;
static void yaw_update(unsigned now, int low)
{
    float biases[3];
    imu_bias(biases);
    yaw_boot=biases[2];
    if (!hot && low && (state==MONITOR || state==READY)) {
        unsigned wheels=(driver[LW].seen && now-driver[LW].tick<100U ? 1U:0U)
                       |(driver[RW].seen && now-driver[RW].tick<100U ? 2U:0U);
        yaw_idle_sample(&yaw_idle,now,imu_diag.acc,imu_diag.gyro,yaw_boot,
                        wheels,driver[LW].p,driver[RW].p);
    } else yaw_idle.n=0;
    /* Applied in imu_sample starting with the next tick, before attitude
       estimation. The last accepted window always ends while CH6 is low. */
    if (!hot && low && yaw_idle.valid) imu_diag.z_delta=yaw_idle.applied-yaw_boot;
}
#endif

static float peak(float old,float value)
{
    value=fabsf(value);
    return old>value?old:value;
}

/* FULL_HOLD_NO_AUTO_STOP: in HOLD, geometry/timing/feedback faults must not
   disable the drives.  Hold the last torque command and resume on the next
   valid sample.  (First real motion test: LIMIT_LEGS at hip -82 deg.) */
static int hold_relaxed(void)
{
#if FULL_HOLD_NO_AUTO_STOP
    return state==HOLD && !bal.jump.phase;
#else
    return 0;
#endif
}

static void hold_tolerate(const char *why)
{
    tolerant++;
    tolerant_why=why;
}

/* A temporarily invalid measurement must not leave the previous high
   command latched. After a successful CAN poll clamp all six outputs
   to their ordinary envelopes. */
static void hold_measurement_fault(const char *why)
{
    hold_tolerate(why);
    if (recovery_sent) {
        int i;
        for (i=0;i<N;i++) if (i%3!=2)
            torque[i]=fmaxf(-JOINT_CAP,fminf(JOINT_CAP,torque[i]));
        torque[LW]=fmaxf(-R15_LEFT_BWD_CAP,fminf(R13_LEFT_FWD_CAP,torque[LW]));
        torque[RW]=fmaxf(-R20_RIGHT_CAP,fminf(R20_RIGHT_CAP,torque[RW]));
        if (motor_command(torque,1.f,0,0)) recovery_sent=0;
    }
}

static volatile int kill;
static char report[640];
static char detail_reason[32];
static unsigned channel;
static SwitchPos arm_switch;
static LightState indicator;
static int soft_trip;
static int latched;
static int rejected;
static int attempting;
static uint32_t retry_at;
#include "self_right.h"

/* Preserve the original stop even if CH6 returns low or an OFF reply is
   missing. No formatting or serial traffic in the fault path. */
static struct {
    char why[32];
    uint32_t at;
    unsigned ticks, contact, handoff, phase, prep_bad;
    uint32_t hold_ms;
    Sample s;
} last_stop;
/* 0 normal arm / no handoff, 1 quiet, 2 rolling. Snapshot on fault. */
static unsigned rise_handoff;

#ifdef FIXED_R10
/* Last 10 seconds, retained across CH6 low until the next HOLD.
   Buffer during control, format only after the drives confirm OFF. */
#define HISTORY_SIZE 250U
typedef struct {
    unsigned ms;
    int16_t pitch,wy,theta,rate,path,speed,wl,wr,tl,tr,load,trim,ax;
#ifdef FIXED_R11
    int16_t bias_y,pl,pr,fl,fr;
#endif
#ifdef FIXED_R27
    int16_t step[2], flips[2];
    uint16_t span[2];
#endif
} Motion;
static Motion history[HISTORY_SIZE];
static unsigned head,stored,history_pending,decimation;

static int16_t milli(float value)
{
    if (value>32.f) return 32000;
    if (value< -32.f) return -32000;
    return (int16_t)(1000.f*value);
}

#ifdef FIXED_R11
static unsigned no_response[2];

/* The R10 stop showed LW near zero while RW accelerated to 11.6 rad/s.
   Detect sustained one-sided lack of motion during common drive only.
   This cannot distinguish mechanical resistance from bad feedback. */
static const char *wheel_response(const Sample *s,const float cmd[N])
{
    int i;
    for (i=0;i<2;i++) {
        int w=3*i+2,other=LW+RW-w;
        if (fabsf(s->vel[w])<0.15f && fabsf(s->vel[other])>1.5f &&
            fabsf(cmd[w])>0.35f && fabsf(cmd[other])>0.15f &&
            cmd[w]*cmd[other]>0.f && cmd[other]*s->vel[other]>0.f) {
            if (++no_response[i]>=60U) return i?"RW_STILL":"LW_STILL";
        } else no_response[i]=0;
    }
    return NULL;
}
#endif

#ifdef FIXED_R27
/* Preserve 2 ms peaks and direction changes between 40 ms snapshots.
   Carry the last command and hysteresis state over window boundaries. */
static struct {
    float previous, step, lo, hi;
    int direction, flips;
} ripple[2];

static void track_ripple(float ramp)
{
    int i;
    for (i=0;i<2;i++) {
        int w=3*i+2;
        float cmd=torque[w]*ramp, speed=sample.vel[w];
        float step=fabsf(cmd-ripple[i].previous);
        int sign=cmd>=0.10f ? 1 : (cmd<=-0.10f ? -1 : 0);
        if (step>ripple[i].step) ripple[i].step=step;
        ripple[i].previous=cmd;
        if (sign) {
            if (sign*ripple[i].direction<0) ripple[i].flips++;
            ripple[i].direction=sign;
        }
        if (decimation==19 || speed<ripple[i].lo) ripple[i].lo=speed;
        if (decimation==19 || speed>ripple[i].hi) ripple[i].hi=speed;
    }
}
#endif

#ifdef FIXED_R30
/* Two minutes of 200 ms summaries alongside the last ten seconds
   of 40 ms snapshots. Only serialize once all drives confirm OFF. */
#define TREND_SIZE 600U
typedef struct {
    unsigned ms;
    int16_t path,lo,hi,speed_peak,pitch,theta,yaw,trim;
} Trend;
static Trend trend[TREND_SIZE];
static unsigned trend_head,trend_stored,trend_pending,trend_ticks;

static void track_trend(void)
{
    static float lo,hi,peak_speed;
    Trend *m;
    if (!trend_ticks) {
        lo=hi=bal.path;
        peak_speed=0.f;
    }
    if (bal.path<lo) lo=bal.path;
    if (bal.path>hi) hi=bal.path;
    if (fabsf(bal.speed)>fabsf(peak_speed)) peak_speed=bal.speed;
    if (++trend_ticks<100U) return;
    trend_ticks=0;
    m=&trend[trend_head];
    m->ms=elapsed;
    m->path=milli(bal.path);
    m->lo=milli(lo); m->hi=milli(hi);
    m->speed_peak=milli(peak_speed);
    m->pitch=milli(sample.imu.pitch);
    m->theta=milli(0.5f*(bal.tilt[0]+bal.tilt[1]));
    m->yaw=milli(bal.yaw);
    m->trim=milli(bal.trim);
    trend_head=(trend_head+1U)%TREND_SIZE;
    if (trend_stored<TREND_SIZE) trend_stored++;
    trend_pending=trend_stored;
}
#endif

static void record_motion(float ramp)
{
    Motion *m;
#ifdef FIXED_R27
    int i;
    track_ripple(ramp);
#ifdef FIXED_R30
    track_trend();
#endif
#endif
    if (decimation) { decimation--; return; }
    decimation=19;
    m=&history[head];
    m->ms=elapsed;
#ifdef FIXED_R27
    for (i=0;i<2;i++) {
        float span=ripple[i].hi-ripple[i].lo;
        m->step[i]=milli(ripple[i].step);
        m->flips[i]=(int16_t)ripple[i].flips;
        m->span[i]=(uint16_t)(span>65.f ? 65000.f : span*1000.f);
        ripple[i].step=0.f;
        ripple[i].flips=0;
    }
#endif
    m->pitch=milli(sample.imu.pitch);
    m->wy=milli(sample.imu.wy);
    m->theta=milli((bal.tilt[0]+bal.tilt[1])*0.5f);
    m->rate=milli(bal.rate);
    m->path=milli(bal.path); m->speed=milli(bal.speed);
    m->wl=milli(sample.vel[LW]); m->wr=milli(sample.vel[RW]);
    m->tl=milli(torque[LW]*ramp); m->tr=milli(torque[RW]*ramp);
    m->load=milli(bal.compensation); m->trim=milli(bal.trim);
    m->ax=milli(imu_diag.acc[0]);
#ifdef FIXED_R11
    {
        float b[3];
        imu_bias(b);
        m->bias_y=milli(b[1]);
        m->pl=milli(sample.pos[LW]); m->pr=milli(sample.pos[RW]);
        m->fl=milli((driver[LW].tq*(2.f/4095)-1.f)*driver[LW].tmax);
        m->fr=milli((1.f-driver[RW].tq*(2.f/4095))*driver[RW].tmax);
#ifdef FIXED_R12
        m->fl=(int16_t)(m->fl/hub_scale(LW));
        m->fr=(int16_t)(m->fr/hub_scale(RW));
#endif
    }
#endif
    head=(head+1U)%HISTORY_SIZE;
    if (stored<HISTORY_SIZE) stored++;
    history_pending=stored;
}

static void replay_motion(void)
{
    const Motion *m;
    if (hot || off_mask!=63U || log_free()<700U) return;
    if (!history_pending) {
#ifdef FIXED_R30
        if (trend_pending) {
            const Trend *t=&trend[(trend_head+TREND_SIZE-trend_pending)%TREND_SIZE];
            snprintf(report,sizeof(report),"T30,%u,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                     t->ms,t->path,t->lo,t->hi,t->speed_peak,t->pitch,t->theta,t->yaw,t->trim);
            log_write(report);
            trend_pending--;
        }
#endif
        return;
    }
    m=&history[(head+HISTORY_SIZE-history_pending)%HISTORY_SIZE];
#ifdef FIXED_R11
#ifdef FIXED_R27
    snprintf(report,sizeof(report),
#ifdef FIXED_R30
        "R30,"
#elif defined(FIXED_R29)
        "R29,"
#elif defined(FIXED_R28)
        "R28,"
#else
        "R27,"
#endif
        "%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"
        ",%d,%d,%d,%d,%d,%d\r\n",
        m->ms,m->pitch,m->wy,m->theta,m->rate,m->path,m->speed,m->wl,m->wr,
        m->tl,m->tr,m->load,m->trim,m->ax,m->bias_y,m->pl,m->pr,m->fl,m->fr,
        m->step[0],m->step[1],m->flips[0],m->flips[1],m->span[0],m->span[1]);
#else
    snprintf(report,sizeof(report),
        "R12,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
        m->ms,m->pitch,m->wy,m->theta,m->rate,m->path,m->speed,m->wl,m->wr,
        m->tl,m->tr,m->load,m->trim,m->ax,m->bias_y,m->pl,m->pr,m->fl,m->fr);
#endif
#else
    snprintf(report,sizeof(report),
        "R10,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
        m->ms,m->pitch,m->wy,m->theta,m->rate,m->path,m->speed,m->wl,m->wr,
        m->tl,m->tr,m->load,m->trim,m->ax);
#endif
    log_write(report);
    history_pending--;
}
#endif

static int due(uint32_t now,uint32_t at)
{
    return (int32_t)(now-at)>=0;
}

static SwitchPos read_switch(void)
{
    sbus_frame_t rc;
    int online;
    SBUS_Poll();
    online=SBUS_GetLatest(&rc);
    channel=online?rc.ch[ARM_CHANNEL-1]:0;
    rc_ok=0;
    if (!online || HAL_GetTick()-rc.tick>60 || (rc.flags&12)) return RC_LOST;
    rc_frame=rc;
    rc_ok=1;
    if (channel>=100 && channel<500) return RC_LOW;
    if (channel>1500 && channel<1950) return RC_HIGH;
    return RC_MIDDLE;
}

/* CH5 is a one-shot request, never an alternate arming path. */
static uint32_t jump_next;
static unsigned jump_count;
static const char *jump_reason="LOW";
/* Preserve the last squat result across CH5 low, including attempts
   that never reached PUSH and have no new takeoff record. */
static const char *prep_result="NONE";
/* Preserve the last impulse even after CH6 low or a protective stop.
   The last pre-contact pitch is an estimate, not a contact measurement. */
static struct {
    const char *cut;
    unsigned push, tuck, reach, min_mv, stage;
    float pitch, rate, peak_pitch, dl, request, entry, exit_speed;
} jump_last;

static void jump_trace(unsigned before)
{
    const Jump *j=&bal.jump;
    if (j->phase==J_PUSH && before!=J_PUSH) {
        memset(&jump_last,0,sizeof(jump_last));
        jump_last.min_mv=Battery_GetVoltage_mV();
        jump_last.cut="ACTIVE";
        jump_last.request=j->request;
        jump_last.entry=j->entry;
    }
    if (before==J_LAND && j->phase==J_IDLE) jump_last.exit_speed=bal.speed;
    if (j->phase==J_PUSH || before==J_PUSH) {
        unsigned mv=Battery_GetVoltage_mV();
        if (mv<jump_last.min_mv) jump_last.min_mv=mv;
        if (j->phase==J_PUSH) jump_last.push=j->ticks;
        else {
            jump_last.cut=j->cut;
            jump_last.dl=j->last;
        }
    }
    if (j->phase>=J_PUSH && j->phase<=J_LAND) jump_last.stage=j->phase;
    if (j->phase>=J_PUSH && j->phase<=J_REACH) {
        jump_last.pitch=sample.imu.pitch;
        jump_last.rate=sample.imu.wy;
        if (fabsf(sample.imu.pitch)>fabsf(jump_last.peak_pitch))
            jump_last.peak_pitch=sample.imu.pitch;
        if (j->phase==J_TUCK) jump_last.tuck=j->ticks+1U;
        if (j->phase==J_REACH) jump_last.reach=j->ticks+1U;
    }
}

static int jump_power(uint32_t now, unsigned age)
{
    unsigned i;
    if (!Battery_IsValid() || Battery_GetVoltage_mV()<21600U) return 0;
    for (i=0;i<N;i++)
        if (now-driver[i].tick>age || driver[i].temp>=60) return 0;
    return 1;
}

static int jump_gate(uint32_t now,const MotionState *m)
{
    Jump *j=&bal.jump;
    int squat=j->phase==J_SQUAT;
    int cruise=squat && j->cruise;
    float wy=fabsf(sample.imu.wy), wx=fabsf(sample.imu.wx);
    float az=fabsf(imu_diag.acc[2]-1.f);
    float error=fabsf(bal.speed-m->cmd.speed);
    int height_trim=rc_frame.ch[2]<932U || rc_frame.ch[2]>1052U;
    if (HAL_GetTick()-rc_frame.tick>30U) { jump_reason="RC_AGE"; return 0; }
    if (!jump_power(now,squat ? 4U : 3U)) { jump_reason="POWER_FB"; return 0; }
    if (elapsed<900U || bal.drop_ticks || bal.impact || bal.blocked || bal.catch_ticks ||
        !(fabsf(sample.imu.pitch)<.10f && fabsf(sample.imu.roll)<.070f &&
          wy<(squat ? 1.f : .60f) && wx<(squat ? .90f : .55f) &&
          fabsf(sample.imu.wz)<(squat ? 1.20f : .40f) &&
          az<(squat ? 1.85f : .4f))) {
        jump_reason="POSE"; return 0;
    }
    if (!(fabsf(m->stick_speed)<=JUMP_RUN_MAX && fabsf(m->cmd.speed)<=JUMP_RUN_MAX &&
          fabsf(bal.speed)<2.76f && error<(squat ? .40f : .25f) &&
          fabsf(m->cmd.turn)<.035f && fabsf(m->target_turn)<.035f &&
          m->cmd.leg>=MOTION_LEG_MIN && m->cmd.leg<=MOTION_LEG_MAX && fabsf(m->cmd.leg_rate)<.002f &&
          (!height_trim || (squat && rc_frame.ch[2]>=922U && rc_frame.ch[2]<=1062U)) &&
          rc_frame.ch[3]>=918U && rc_frame.ch[3]<=1066U)) {
        jump_reason="STICKS"; return 0;
    }
    /* Hold the selected height through a tiny CH3 excursion. Wait
       for centre and a new settled window before granting thrust. */
    if (height_trim) j->blocked=1;
    /* A fast coast through neutral, braking or reversal is not a request
       to jump at the old speed. Require a matching direction and demand. */
    if (fabsf(m->cmd.speed)>.30f && (m->cmd.speed*m->stick_speed<=0.f ||
        fabsf(m->stick_speed)+.15f<fabsf(m->cmd.speed))) {
        jump_reason="BRAKE"; return 0;
    }
    /* In squat only: a brief rate excursion may subside without a
       complete return. Never push on it. Require a new settled dwell. */
    if (squat && (wy>=.60f || wx>=.55f || az>=.90f || error>=.25f)) {
        /* An isolated vertical acceleration transient can postpone the
           push for up to 20 ms. Keep the original speed/rate timeout. */
        unsigned patience=cruise && wy<.60f && wx<.55f && error<.25f ? 10U:4U;
        if (!j->blocked) ++j->bumps;
        j->blocked=1;
        if (++j->unsettled>patience) { jump_reason="UNSTABLE"; return 0; }
    } else j->unsettled=0;
    return 1;
}

static void jump_input(uint32_t now,const MotionState *m)
{
    Jump *j=&bal.jump;
    unsigned ch=rc_frame.ch[4];
    int high=ch>1500U && ch<1950U;
    if (j->phase) {
        if (j->phase==J_SQUAT) {
            int changed=fabsf(m->stick_speed-j->request)>(j->cruise ? .20f:.14f);
            if (!high || !jump_gate(now,m) || changed) {
                j->phase=J_RETURN; j->ticks=0;
                j->start=.5f*(bal.length[0]+bal.length[1]);
                if (!high || changed) jump_reason="CANCEL";
            }
        }
        return;
    }
    if (ch>=100U && ch<500U) {
        j->high=0;
        if (jump_count && !due(now,jump_next)) { j->low=0; jump_reason="COOL"; return; }
        if (j->low<100U) ++j->low;
        if (j->low==100U) jump_reason="ARMED";
        return;
    }
    if (j->low<100U || ch<100U || ch>=1950U) { j->high=j->low=0; return; }
    if (!high) { j->high=0; return; }
    if (!j->high) j->frame=rc_frame.tick;
    if (++j->high<15U) return;
    j->high=j->low=0;
    if (j->frame==rc_frame.tick) { jump_reason="RC_AGE"; return; }
    if (!jump_gate(now,m)) { prep_result=jump_reason; return; }
    j->prep_mask=0; j->phase=J_SQUAT; j->ticks=j->ready=j->stable=j->blocked=j->bumps=j->unsettled=0;
    /* Give a forward or backward acceleration lean time to unwind
       before reaching full crouch. Cruise and standing use R34 timing. */
    j->rolling=fabsf(m->stick_speed)>1.03f ||
        (m->stick_speed*m->cmd.speed>0.f && fabsf(m->stick_speed)-fabsf(m->cmd.speed)>.18f);
    j->ease=(j->rolling && m->accel>.05f && fabsf(m->cmd.speed)>.08f) ?
        (unsigned)(60.f*fminf(1.f,fmaxf(0.f,(fabsf(sample.imu.pitch)-.035f)/.035f))) : 0U;
    /* At a crawl, a loaded stance can be asymmetric even after
       acceleration has ended. Leave normal timing for centred hips. */
    if (m->stick_speed>.03f && m->stick_speed<.50f) {
        float skew=fmaxf(fabsf(sample.pos[LA]+sample.pos[LE]),
                         fabsf(sample.pos[RA]+sample.pos[RE]));
        if (fabsf(sample.imu.pitch)>(skew>.070f ? .025f:.035f)) j->ease=60U;
    }
    j->vertical=fabsf(m->stick_speed)<.01f && fabsf(m->cmd.speed)<.01f &&
                fabsf(bal.speed)<.06f && m->cmd.leg>.14f && m->cmd.leg<.16f;
    j->cruise=fabsf(m->cmd.speed)>.45f && m->cmd.speed*m->stick_speed>0.f &&
        fabsf(m->cmd.speed-m->stick_speed)<.20f;
    j->recent=j->samples=0;
    j->rapid=0;
    j->crouch=j->vertical ? .109f:.111f; j->start=m->cmd.leg; j->request=m->stick_speed; j->speed=m->cmd.speed;
    j->push=j->air=j->land=0; j->ff=j->launch=j->last=j->past=0.f;
    jump_reason="SQUAT";
}

static void new_run(void)
{
    refusal.why=NULL;
    elapsed=off_mask=expected_off=attempts=0;
    normal_exit=0;
    rejected=0;
    recovery_sent=0;
    imu_diag.gyro_only=imu_diag.shock_ticks=0;
    imu_diag.fault=IMU_OK; /* discard a fault from an earlier run */
    peak_angle[0]=peak_angle[1]=peak_path=peak_hip=peak_wheel=peak_error=0;
    tolerant=0; tolerant_why="-";
    bal.motion_used=0; /* new HOLD: start in R41 standstill mode until a stick moves */
    motion_init(&motion);
}

/* After a stop, the 6620 hubs may fall silent once disabled. Drop every
   cached identity/position so the passive poll can rediscover them. */
static void reacquire(void)
{
    memset(driver,0,sizeof(driver));
    memset(&sample,0,sizeof(sample));
    memset(&bal,0,sizeof(bal));
    tolerant=0; tolerant_why="-";
    motion_init(&motion);
}

static void stop(const char *why, uint32_t now)
{
    /* Only a still-held HIGH request may auto-retry a failed enable.
       CH6 low, SBUS loss or an emergency stop must go through a low first. */
    if ((state==HOLD || rise.active) && !normal_exit) {
        unsigned i=0;
        while (i+1<sizeof(last_stop.why) && why[i]) {
            last_stop.why[i]=why[i];
            ++i;
        }
        last_stop.why[i]=0;
        last_stop.at=now;
        last_stop.s=sample;
        last_stop.ticks=rise.ticks+rise.waiting;
        last_stop.contact=rise.contact_ticks;
        last_stop.handoff=rise_handoff;
        last_stop.phase=bal.jump.phase;
        last_stop.prep_bad=bal.jump.bumps;
        last_stop.hold_ms=state==HOLD ? now-started : 0U;
    }
    if (bal.jump.phase==J_SQUAT) prep_result=normal_exit ? "CH6" : "TRIP";
    if (bal.jump.phase>=J_PUSH && bal.jump.phase<=J_LAND) {
        jump_reason=normal_exit ? "CH6":"TRIP";
        if (bal.jump.phase==J_PUSH) jump_last.cut="TRIP";
    }
    memset(&bal.jump,0,sizeof(bal.jump));
    imu_diag.jumping=0;
    soft_trip=(state==ENABLING)&&!rise.active&&!kill&&arm_switch==RC_HIGH;
    memset(&rise,0,sizeof(rise));
    if (!soft_trip) attempting=0;
    rejected=0;
    state=TRIPPED;
    indicator=LED_STOP;
    since=now;
    reason=why;
    motor_abort();
    if (hot) {
        int i;
        expected_off=hot==HUBS_ONLY?((1U<<LW)|(1U<<RW)):((1U<<N)-1U);
        for (i=0;i<N;i++) driver[i].seen=0;
        off_mask=0; attempts=1;
        indicator=normal_exit?LED_WAIT:LED_STOP;
        (void)motor_switch(hot,0);
    }
}

/* Turn a runtime envelope rejection into a serial-friendly reason. */
static void stop_at_limit(const char *prefix, uint32_t now)
{
    snprintf(detail_reason,sizeof(detail_reason),"%s_%s",prefix,balance_limit());
    stop(detail_reason,now);
}

/* Latch the first reason. Only fresh status from the addressed drives
   counts as disabled. This cannot remove power on a broken CAN bus. */
static void service_stop(uint32_t now)
{
    int i;
    if (!hot) return;
    if (motor_poll(now,0)) {
        off_mask=0;
        for (i=0;i<N;i++) {
            const Driver *m=&driver[i];
            if ((expected_off&(1U<<i)) && m->seen && !m->err && now-m->tick<=10U)
                off_mask|=1U<<i;
        }
        if (off_mask==expected_off) {
            hot=PASSIVE;
            if (normal_exit) {
                /* The 6620 hubs can fall silent once off. Reacquire all
                   register and position data, including both hub identities. */
                reacquire();
                normal_exit=0;
                state=MONITOR;
                reason="RECHECK";
                indicator=LED_WAIT;
                soft_trip=0;
                attempting=0;
                rejected=0;
            } else indicator=LED_STOP;
            return;
        }
    }
    if (now-since>=100U) {
        normal_exit=0; indicator=LED_STOP; reason="OFF_MISSING";
        motor_abort();
        hot=PASSIVE;
        latched=1;
        soft_trip=0;
        attempting=0;
        return;
    }
    if (now-since>=10U*attempts) {
        motor_abort();
        attempts++;
        (void)motor_switch(hot,0);
    }
}

/* Optional emergency stop only. USART1 cannot arm the drives. */
void USART1_IRQHandler(void)
{
    uint32_t flags=USART1->ISR;
    if (flags & (USART_ISR_ORE|USART_ISR_FE|USART_ISR_NE)) {
        /* Clear line noise, but do not treat it as an emergency stop:
           plugging/unplugging the optional USB-TTL can raise these flags. */
        USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;
    }
    if (flags & USART_ISR_RXNE_RXFNE) {
        if ((uint8_t)USART1->RDR=='!') kill=1;
    }
}

static int display_range(float x)
{
    return (x>0 && x<1000)?(int)(100*x):0;
}

/* Passive diagnostics only. Report folded or hanging legs even when the
   controller correctly refuses this pose. Never feed this value into VMC. */
static int monitor_length(int n,uint32_t now)
{
    float qa=sample.pos[n],qe=sample.pos[n+1];
    float a,b,c,d,dx,dz,h,x,z;
    if (motor_problem(n,now,0) || motor_problem(n+1,now,0) ||
        !(qa>0 && qa<90*DEG && qe<0 && qe>-90*DEG)) return -1;
    a=-90*sinf(qa); b=90*cosf(qa);
    c=-90*sinf(qe); d=90*cosf(qe);
    dx=95+c-a; dz=d-b;
    h=sqrtf(25600/(dx*dx+dz*dz)-0.25f);
    x=(a+c)*0.5f-h*dz; z=(b+d)*0.5f+h*dx;
    return (int)(sqrtf(x*x+z*z)*10+0.5f);
}

/* bal.length may contain only the left result if check_pose returned early.
   Store independent lengths and the same sample that failed the CH6 edge. */
static void capture_refusal(uint32_t now)
{
    refusal.why=reason;
    refusal.tick=now;
    refusal.at_edge=sample;
    refusal.oc10[0]=monitor_length(LA,now);
    refusal.oc10[1]=monitor_length(RA,now);
}

static void imu_report(void)
{
    const ImuDiag *d=&imu_diag;
    snprintf(report,sizeof(report),
        "LOCKED IMU=%u dev=%u reg=%02X expected=%02X got=%02X "
        "acc_mg=%d,%d,%d gyro_mrad_s=%d,%d,%d ch%d=%u\r\n",
        (unsigned)d->fault,d->sensor,d->reg,d->expected,d->actual,
        (int)(d->acc[0]*1000),(int)(d->acc[1]*1000),(int)(d->acc[2]*1000),
        (int)(d->gyro[0]*1000),(int)(d->gyro[1]*1000),(int)(d->gyro[2]*1000),
        ARM_CHANNEL,channel);
}

static void telemetry(uint32_t now)
{
    static unsigned next;
    int i=next++%N;
    const Driver *m=&driver[i];
    const Sample *s=&sample;
    const char *problem=motor_problem(i,now,hot==ALL_ON || (hot==HUBS_ONLY && i%3==2));
    static unsigned phase;
    if (log_free()<800U) return;
    if (refusal.why && (++phase%3U)==0) {
        const Sample *r=&refusal.at_edge;
        snprintf(report,sizeof(report),
            "FULL LAST_REJECT %s tick=%lu OC10=%d,%d PR10=%d,%d q10=%d,%d,%d,%d "
            "qd100=%d,%d,%d,%d gyro100=%d,%d,%d\r\n",
            refusal.why,(unsigned long)refusal.tick,refusal.oc10[0],refusal.oc10[1],
            (int)(r->imu.pitch*10/DEG),(int)(r->imu.roll*10/DEG),
            (int)(r->pos[LA]*10/DEG),(int)(r->pos[LE]*10/DEG),
            (int)(r->pos[RA]*10/DEG),(int)(r->pos[RE]*10/DEG),
            (int)(r->vel[LA]*100),(int)(r->vel[LE]*100),
            (int)(r->vel[RA]*100),(int)(r->vel[RE]*100),
            (int)(r->imu.wx*100),(int)(r->imu.wy*100),(int)(r->imu.wz*100));
        log_write(report);
        return;
    }
    if (state==TRIPPED || state==HOLD || state==RISING) {
        snprintf(report,sizeof(report),
            "FULL %s %s ms=%u off=%02X/%02X tries=%u ch6=%u imu=%u can=%d "
            "PR10=%d,%d L10=%d,%d q10=%d,%d,%d,%d W100=%d,%d path=%d spd=%d yaw=%d "
            "peakPR10=%d,%d err10=%d pathPk=%d hipPk=%d wheelPk=%d tol=%u tolwhy=%s\r\n",
            normal_exit?"STOPPING":labels[state],reason,elapsed,off_mask,expected_off,attempts,channel,(unsigned)imu_diag.fault,motor_poll_fault(),
            (int)(s->imu.pitch*10/DEG),(int)(s->imu.roll*10/DEG),
            (int)(bal.length[0]*10000),(int)(bal.length[1]*10000),
            (int)(s->pos[LA]*10/DEG),(int)(s->pos[LE]*10/DEG),
            (int)(s->pos[RA]*10/DEG),(int)(s->pos[RE]*10/DEG),
            (int)(s->vel[LW]*100),(int)(s->vel[RW]*100),
            (int)(bal.path*1000),(int)(bal.speed*1000),(int)(bal.yaw*1000),
            (int)(peak_angle[0]*10/DEG),(int)(peak_angle[1]*10/DEG),
            (int)(peak_error*10000),(int)(peak_path*1000),
            (int)(peak_hip*1000),(int)(peak_wheel*1000),
            (unsigned)tolerant,tolerant_why);
        log_write(report);
        return;
    }
    if (i%3==2 && hubs_pending() && problem && !strcmp(problem,"FEEDBACK"))
        problem="PENDING";
    snprintf(report,sizeof(report),
        "FULL %s %s ch%d=%u link=%d P/R=%d,%d q=%d,%d,%d,%d W=%d,%d OC10=%d,%d v=%d x=%d "
        "hubPending=%d lastOff=%02X/%02X ms=%u peakPR10=%d,%d err10=%d pathPk=%d hipPk=%d wheelPk=%d | %s %s age=%lu err=%u T=%u mode=%lu fw=%lu to=%lu map=%d,%d,%d Gr1e5=%ld,%ld\r\n",
        labels[state],reason,ARM_CHANNEL,channel,arm_switch!=RC_LOST,
        (int)(s->imu.pitch*10/DEG),(int)(s->imu.roll*10/DEG),
        (int)(s->pos[LA]*10/DEG),(int)(s->pos[LE]*10/DEG),
        (int)(s->pos[RA]*10/DEG),(int)(s->pos[RE]*10/DEG),
        (int)(s->vel[LW]*100),(int)(s->vel[RW]*100),
        monitor_length(LA,now),monitor_length(RA,now),
        (int)(bal.speed*1000),(int)(bal.path*1000),
        hubs_pending(),off_mask,expected_off,elapsed,
        (int)(peak_angle[0]*10/DEG),(int)(peak_angle[1]*10/DEG),
        (int)(peak_error*10000),(int)(peak_path*1000),
        (int)(peak_hip*1000),(int)(peak_wheel*1000),
        (const char *[]){"LA","LE","LW","RA","RE","RW"}[i],
        problem?problem:"OK",
        (unsigned long)(m->seen?now-m->tick:9999),m->err,m->temp,
        (unsigned long)m->mode,(unsigned long)m->version,(unsigned long)m->timeout,
        display_range(m->pmax),display_range(m->vmax),display_range(m->tmax),
#ifdef FIXED_R12
        (long)((driver[LW].gr>0 && driver[LW].gr<100)?driver[LW].gr*100000.f+0.5f:0),
        (long)((driver[RW].gr>0 && driver[RW].gr<100)?driver[RW].gr*100000.f+0.5f:0));
#else
        0L,0L);
#endif
    log_write(report);
}

/* Retained battery / LED / RC / motion diagnostics from the earlier demos.
 * One block per second, non-blocking via the USART1 ring. */
static void aux_telemetry(uint32_t now)
{
    char buf[320];
    uint32_t v = Battery_GetVoltage_mV();
    uint32_t cell = Battery_GetCellVoltage_mV();
    (void)now;

    snprintf(buf,sizeof(buf),
        "[BAT] %lu.%03lu V | %lu.%03lu V/cell | SoC %u%% | ADC %u | %s\r\n",
        (unsigned long)(v/1000U),(unsigned long)(v%1000U),
        (unsigned long)(cell/1000U),(unsigned long)(cell%1000U),
        (unsigned)Battery_GetSOC(),(unsigned)Battery_GetRaw(),
        Battery_IsValid()?"OK":"NO_BAT");
    log_write(buf);

    snprintf(buf,sizeof(buf),
        "[ERR] LED frame errors: BAT %lu | AMB1 %lu | AMB2 %lu | log_drop %lu\r\n",
        (unsigned long)WS2812_GetErrorCount(&g_strip_battery),
        (unsigned long)WS2812_GetErrorCount(&g_strip_ambient1),
        (unsigned long)WS2812_GetErrorCount(&g_strip_ambient2),
        (unsigned long)log_dropped());
    log_write(buf);

    snprintf(buf,sizeof(buf),
        "[RC] VRA CH%u raw=%u duty=%u%% online=%u frames=%lu\r\n",
        (unsigned)SBUS_LED_CHANNEL,(unsigned)LEDRC_GetRaw(),
        (unsigned)LEDRC_GetDuty(),(unsigned)LEDRC_IsOnline(),
        (unsigned long)LEDRC_GetFrames());
    log_write(buf);

    snprintf(buf,sizeof(buf),
        "[RC] CH1..CH10: %u %u %u %u %u %u %u %u %u %u\r\n",
        (unsigned)(rc_ok?rc_frame.ch[0]:0),(unsigned)(rc_ok?rc_frame.ch[1]:0),
        (unsigned)(rc_ok?rc_frame.ch[2]:0),(unsigned)(rc_ok?rc_frame.ch[3]:0),
        (unsigned)(rc_ok?rc_frame.ch[4]:0),(unsigned)(rc_ok?rc_frame.ch[5]:0),
        (unsigned)(rc_ok?rc_frame.ch[6]:0),(unsigned)(rc_ok?rc_frame.ch[7]:0),
        (unsigned)(rc_ok?rc_frame.ch[8]:0),(unsigned)(rc_ok?rc_frame.ch[9]:0));
    log_write(buf);

    snprintf(buf,sizeof(buf),
        "[MOT] cmd v=%d mm/s w=%d mrad/s leg=%d mm | tgt v=%d w=%d leg=%d | "
        "iref=%d mm yawref=%d mrad drive=%d risk=%d%% zCorr=%d urad/s hits=%u blocked=%d gyroTicks=%u drops=%u diag=%u obstacle=%d\r\n",
        (int)(motion.cmd.speed*1000.f),(int)(motion.cmd.turn*1000.f),
        (int)(motion.cmd.leg*1000.f),
        (int)(motion.target_speed*1000.f),(int)(motion.target_turn*1000.f),
        (int)(motion.target_leg*1000.f),
        (int)(bal.iref*1000.f),(int)(bal.yawref*1000.f),bal.motion_used,
        (int)(motion.risk*100.f),
#ifdef FIXED_R40
        (int)(imu_diag.z_delta*1.e6f),
#else
        0,
#endif
        bal.hits,bal.blocked,imu_diag.shock_ticks,bal.drops,bal.diagonal_count,
        bal.curb ? 2+(int)bal.curb : bal.wheel_block+2*bal.body_hit);
    log_write(buf);

    snprintf(buf,sizeof(buf),
        "[R42_JUMP] ch5=%u phase=%u why=%s count=%u push_ms=%u tuck_ms=%u reach_ms=%u prep_bad=%u ready=%u last_prep=%s crouch_mm=%d prep_mask=%u cruise=%d vertical=%d rapid=%d\r\n",
        (unsigned)(rc_ok?rc_frame.ch[4]:0),bal.jump.phase,jump_reason,jump_count,
        2U*jump_last.push,2U*jump_last.tuck,2U*jump_last.reach,bal.jump.bumps,bal.jump.ready,prep_result,(int)(bal.jump.crouch*1000.f),bal.jump.prep_mask,
        bal.jump.cruise,bal.jump.vertical,bal.jump.rapid);
    log_write(buf);
    snprintf(buf,sizeof(buf),
        "[R42_TAKEOFF] n=%u cut=%s stage=%u min_mv=%u dl_mm_s=%d pkP10=%d preP10=%d preWy100=%d reqV=%d inV=%d outV=%d\r\n",
        jump_count,jump_last.cut ? jump_last.cut:"NONE",jump_last.stage,jump_last.min_mv,
        (int)(jump_last.dl*1000.f),(int)(jump_last.peak_pitch*(10.f/DEG)),
        (int)(jump_last.pitch*(10.f/DEG)),(int)(jump_last.rate*100.f),
        (int)(jump_last.request*1000.f),(int)(jump_last.entry*1000.f),(int)(jump_last.exit_speed*1000.f));
    log_write(buf);

    /* R21: correlate parking reference, raw sticks, wheel odometry,
       measured yaw rate and feedback validity in one timestamped record.
       req is the capped request, not a claim that the driver accepted it.
       tqraw is the driver-reported MIT torque code, with age per motor. */
#if defined(FIXED_R11) && !defined(FIXED_HOST)
    if (!hot && arm_switch==RC_LOW && (rise.parked_low || state==TRIPPED ||
        (state==MONITOR && fabsf(sample.imu.pitch)>24*DEG))) {
        int valid=state==READY && rest_valid;
        snprintf(buf,sizeof(buf),
            "[R42_GATE] ms=%lu why=%s low_ms=%u need_ms=%u gap_valid=%d gap10=%d,%d P10=%d R10=%d calm=%u "
            "ch2=%u ch3=%u ch4=%u gyro100=%d,%d,%d qd100=%d,%d,%d,%d q10=%d,%d,%d,%d L10=%d,%d end=%u sweep=%u still_ms=%u hint=%u\r\n",
            (unsigned long)now,reason,2U*rise.low_ticks,2U*rise_dwell(),valid,
            valid?(int)(rest_gap[0]*10000.f):0,valid?(int)(rest_gap[1]*10000.f):0,
            (int)(sample.imu.pitch*(10.f/DEG)),(int)(sample.imu.roll*(10.f/DEG)),rise.calm,
            (unsigned)rc_frame.ch[1],(unsigned)rc_frame.ch[2],(unsigned)rc_frame.ch[3],
            (int)(sample.imu.wx*100),(int)(sample.imu.wy*100),(int)(sample.imu.wz*100),
            (int)(sample.vel[LA]*100),(int)(sample.vel[LE]*100),
            (int)(sample.vel[RA]*100),(int)(sample.vel[RE]*100),
            (int)(sample.pos[LA]*10/DEG),(int)(sample.pos[LE]*10/DEG),
            (int)(sample.pos[RA]*10/DEG),(int)(sample.pos[RE]*10/DEG),
            monitor_length(LA,now),monitor_length(RA,now),rise.end_mask,rise.sweep_mask,2U*rise.margin_ticks,wait_hint);
        log_write(buf);
    }
    if (!hot && last_stop.why[0]) {
        const Sample *s=&last_stop.s;
        snprintf(buf,sizeof(buf),
            "[R42_LAST] ms=%lu why=%s rise_ms=%u contact_ms=%u P10=%d R10=%d wy100=%d "
            "q10=%d,%d,%d,%d w100=%d,%d off=%u handoff=%u hold_ms=%lu phase=%u prep_bad=%u\r\n",
            (unsigned long)last_stop.at,last_stop.why,2U*last_stop.ticks,2U*last_stop.contact,
            (int)(s->imu.pitch*(10.f/DEG)),(int)(s->imu.roll*(10.f/DEG)),(int)(100.f*s->imu.wy),
            (int)(s->pos[LA]*(10.f/DEG)),(int)(s->pos[LE]*(10.f/DEG)),
            (int)(s->pos[RA]*(10.f/DEG)),(int)(s->pos[RE]*(10.f/DEG)),
            (int)(100.f*s->vel[LW]),(int)(100.f*s->vel[RW]),off_mask,
            last_stop.handoff,(unsigned long)last_stop.hold_ms,last_stop.phase,last_stop.prep_bad);
        log_write(buf);
    }
    snprintf(buf,sizeof(buf),
        "[R42] ms=%lu rc=%d ch2=%u ch4=%u v=%d w=%d x=%d ref=%d trim=%d comp=%d "
        "active=%d anchor=%d park=%u catch=%u imu=%u tol=%u why=%s "
        "req=%d,%d,%d,%d,%d,%d tqraw=%u,%u,%u,%u,%u,%u age=%lu,%lu,%lu,%lu,%lu,%lu\r\n",
        (unsigned long)now,rc_ok,(unsigned)(rc_ok?rc_frame.ch[1]:0),
        (unsigned)(rc_ok?rc_frame.ch[3]:0),(int)(bal.speed*1000.f),
        (int)(sample.imu.wz*1000.f),(int)(bal.path*1000.f),(int)(bal.iref*1000.f),
        (int)(bal.trim*1000.f),(int)(bal.compensation*1000.f),bal.motion_used,bal.stop_anchor,
        bal.park_count,bal.catch_count,(unsigned)imu_diag.fault,tolerant,tolerant_why,
        (int)(torque[LA]*1000.f),(int)(torque[LE]*1000.f),(int)(torque[LW]*1000.f),
        (int)(torque[RA]*1000.f),(int)(torque[RE]*1000.f),(int)(torque[RW]*1000.f),
        (unsigned)driver[LA].tq,(unsigned)driver[LE].tq,(unsigned)driver[LW].tq,
        (unsigned)driver[RA].tq,(unsigned)driver[RE].tq,(unsigned)driver[RW].tq,
        (unsigned long)(driver[LA].seen?now-driver[LA].tick:9999U),
        (unsigned long)(driver[LE].seen?now-driver[LE].tick:9999U),
        (unsigned long)(driver[LW].seen?now-driver[LW].tick:9999U),
        (unsigned long)(driver[RA].seen?now-driver[RA].tick:9999U),
        (unsigned long)(driver[RE].seen?now-driver[RE].tick:9999U),
        (unsigned long)(driver[RW].seen?now-driver[RW].tick:9999U));
    log_write(buf);
#endif


#ifndef FIXED_HOST
    {
        TofSample f, r;
        Tof_Get(TOF_CH_FRONT, &f);
        Tof_Get(TOF_CH_REAR, &r);
        snprintf(buf,sizeof(buf),
            "[TOF] front=%u mm conf=%u online=%u valid=%u age=%lu | "
            "rear=%u mm conf=%u online=%u valid=%u age=%lu | "
            "F frames=%lu bad=%lu bytes=%lu err=%lu | "
            "R frames=%lu bad=%lu bytes=%lu err=%lu\r\n",
            (unsigned)f.distance_mm,(unsigned)f.confidence,
            (unsigned)f.online,(unsigned)f.valid,(unsigned long)f.age_ms,
            (unsigned)r.distance_mm,(unsigned)r.confidence,
            (unsigned)r.online,(unsigned)r.valid,(unsigned long)r.age_ms,
            (unsigned long)f.frames,(unsigned long)f.bad_frames,
            (unsigned long)f.bytes,(unsigned long)f.uart_errors,
            (unsigned long)r.frames,(unsigned long)r.bad_frames,
            (unsigned long)r.bytes,(unsigned long)r.uart_errors);
        log_write(buf);
    }
#endif
}

static void step(uint32_t now)
{
    static unsigned cycles, stalled;
    static uint32_t previous;
    int motors,low,on,link;
    arm_switch=read_switch();
    if (state!=HOLD || arm_switch!=RC_HIGH) motion_init(&motion);
    if (state==TRIPPED) {
        service_stop(now);
        /* Keep attitude current after the six OFF acknowledgements.
           No CAN queries or enabling while the switch remains high. */
        if (!hot && state==TRIPPED && !latched && !kill) {
            imu_diag.balancing=imu_diag.moving=imu_diag.rising=0;
            (void)imu_sample(&sample.imu);
        }
        if (state!=TRIPPED) return;
        if (kill || latched) return;
        if (soft_trip) {
            if (now-since>=RETRY_HOLD_MS) {
                if (arm_switch!=RC_HIGH) attempting=0;
                soft_trip=0;
                reacquire();
                state=MONITOR;
                indicator=LED_WAIT;
                reason="RECHECK";
                rejected=0;
                retry_at=now;
                motor_abort();
            }
        } else if (arm_switch==RC_LOW && now-since>=RETRY_HOLD_MS) {
            reacquire();
            state=MONITOR;
            indicator=LED_WAIT;
            reason="RECHECK";
            rejected=0;
            attempting=0;
            retry_at=now;
            motor_abort();
        }
        return;
    }
    stalled=now==previous?stalled+1:0;
    previous=now;
    if (stalled>=3) {
        if (hold_relaxed()) { stalled=0; hold_tolerate("TICK"); }
        else { stop("TICK",now); return; }
    }
    if (kill) { stop("STOP",now); return; }
    link=arm_switch!=RC_LOST;
    low=arm_switch==RC_LOW;
    on=arm_switch==RC_HIGH;
    if (state==HOLD || state==RISING) elapsed=now-started;
    if (state==HOLD && now-rise.contact_at>3U) rise.contact_ticks=0;
    if (hot && !on) {
        normal_exit=low;
        stop(low?"CH6":"SBUS",now); return;
    }
    {
        int poll_ok=1;
        if (!motor_poll(now,hot)) {
            if (hot) {
                if (hold_relaxed() && fabsf(sample.imu.pitch)<24*DEG &&
                    fabsf(sample.imu.roll)<20*DEG) { motor_abort(); hold_tolerate("CAN"); return; }
                stop("CAN",now); return;
            }
            /* No motor ACK while passive is expected with the manual power
               switch open. Abort the pending query and keep watching instead
               of latching a CAN trip that needs a reset. */
            motor_abort();
            poll_ok=0;
        }
#ifdef FIXED_R10
    imu_diag.balancing=(state==HOLD || state==RISING);
    /* Previous solved wheel speed, filtered over 80 ms for dV/dt.
       Keep tracking the filter at rest so launch has no derivative kick. */
    imu_diag.squatting=state==HOLD && bal.jump.phase==J_SQUAT;
    imu_diag.jumping=state==HOLD && bal.jump.phase>=J_PUSH && bal.jump.phase<=J_LAND;
    imu_diag.rising=state==RISING;
    imu_diag.front_fold=state==RISING && rise.extended && rise.direction>0 && rise.ticks<25U;
    imu_diag.front_trim=(state==RISING && rise.ticks>200U && rise.ticks<=208U) ?
                         rise.trim*.125f : 0.f;
    if (state==RISING && rise.ticks>=176U && rise.ticks<196U)
        imu_diag.front_trim=rise.settle_trim*.05f;
    imu_diag.rear_fold=state==RISING && rise.direction<0 &&
                       rise.ticks>=210U && rise.ticks<=285U;
    imu_diag.moving=imu_diag.balancing && bal.motion_used;
    imu_diag.falling=bal.deep_drop && bal.drop_ticks>DROP_COOLDOWN;
    imu_diag.stair_flight=imu_diag.falling && bal.flight_ticks && !bal.diagonal;
    imu_diag.speed=imu_diag.balancing ? bal.speed : 0.f;
    imu_diag.forward_acc=(imu_diag.speed-imu_diag.speed_lp)/0.080f;
    imu_diag.speed_lp+=DT*imu_diag.forward_acc;
    if (!imu_diag.balancing) imu_diag.speed_lp=0.f;
#endif
    if (!imu_sample(&sample.imu)) {
        if (hold_relaxed() && fabsf(sample.imu.pitch)<24*DEG &&
            fabsf(sample.imu.roll)<20*DEG) { hold_measurement_fault("IMU"); return; }
        stop("IMU",now); return;
    }
#ifdef FIXED_R40
    yaw_update(now,low);
#endif
    /* A tolerated HOLD IMU fault has recovered: drop the stale fault flag so
       telemetry reports the live state again (strict mode still stops). */
    if (hold_relaxed() && imu_diag.fault != IMU_OK) imu_diag.fault=IMU_OK;
    if (hot && kill) { stop("STOP",now); return; }
    if (hot && HAL_GetTick()-now>=2U) {
        if (hold_relaxed()) hold_tolerate("LATE");
        else { stop("LATE",now); return; }
    }

    if (!hot) {
        int request;
        motors=poll_ok && motor_sample(&sample,now,PASSIVE);
        request=rise_edge(motors,now);
        if (!motors || !link) wait_hint=1U;
        /* Arm only after CH6 was low at boot / after a stop. Once a high
           request is latched, keep retrying while high so a temporary pose
           or ACK failure does not force the operator to cycle the switch. */
        if (!link || !on) { attempting=0; rejected=0; }
        if (on && motors && (request || state==READY || attempting) && due(now,retry_at)) {
            int valid;
            memset(&bal,0,sizeof(bal));
            /* A rejected fallen request must never become an ordinary
               start if the chassis is picked up with CH6 still high. */
            valid=request || (!rise.parked_low && balance_step(&bal,&sample,torque,1,NULL));
            if (!valid) {
                rejected=1;
                /* A failed fallen-pose request must not re-arm by itself
                   when someone subsequently picks the robot up. */
                attempting=!rise.parked_low && fabsf(sample.imu.pitch)<40*DEG &&
                           fabsf(sample.imu.roll)<7*DEG &&
                           !support_pair(&sample,.012f,0);
                retry_at=now+RETRY_HOLD_MS;
                state=MONITOR;
                indicator=LED_STOP;
                reason=(fabsf(sample.imu.pitch)>=15*DEG || fabsf(sample.imu.roll)>=12*DEG)?
                       "TILT_LIMIT":"SUPPORT_LIMIT";
                if (rise.parked_low) reason=rise_wait;
                capture_refusal(now);
                if (!motor_query()) motor_abort();
                return;
            }
            new_run();
            rise.active=request;
            rise_handoff=0;
            rise.contact_ticks=0;
            attempting=!request;
            indicator=LED_WAIT;
            hot=ALL_ON;
            state=ENABLING; since=now; reason=request?"RISE_ACK":"ACK";
            if (!motor_switch(hot,1)) stop("ENABLE_TX",now);
            return;
        }
        state=(motors && low)?READY:MONITOR;
        if (rejected && on) indicator=LED_STOP;
        else {
            indicator=state==READY?LED_READY:LED_WAIT;
            reason=!link?"NO_RC":!motors?"CHECK_DRIVES":!low?"SWITCH_LOW":"SWITCH_HIGH";
            if (state==READY && fabsf(sample.imu.pitch)>24*DEG) {
                if (rise.low_ticks>=rise_dwell()) reason=rise.direction>0?"FRONT_READY":"REAR_READY";
                else if (margin_ready()) reason=sample.imu.pitch>0.f?"FRONT_MARGIN":"REAR_MARGIN";
                else { indicator=LED_WAIT; reason=rise_wait; }
            }
        }
        if (!motor_query()) motor_abort();
        return;
    }
    }

    if (state==ENABLING) {
        if (rise.active && !sticks_centered()) { stop("RISE_STICK",now); return; }
        if (!motor_sample(&sample,now,ALL_ON)) {
            if (now-since>=ENABLE_TIMEOUT_MS) stop("NO_ACK",now);
            return;
        }
        if (rise.active) {
            if (rise.margin ? !margin_ack() :
                (parked_side()!=rise.direction || (rest_extra && !rise.extended) ||
                 (rest_end & ~rise.end_mask) || rest_sweep!=rise.sweep_mask)) { stop("RISE_START",now); return; }
            state=RISING; started=now; reason=rise.direction>0?"RISE_FRONT":"RISE_REAR";
            indicator=LED_WAIT;
        }
    }
    if (state==RISING) {
        const char *fault;
        if (!motor_sample(&sample,now,ALL_ON)) { stop("RISE_DRIVE",now); return; }
        fault=rise_control(now);
        if (fault) { stop(fault,now); return; }
        if (kill) { stop("STOP",now); return; }
        if (rise.upright<25U && rise.rolling<50U) {
            if (!motor_command(torque,1.f,1,MOTOR_RIGHTING)) stop("RISE_TX",now);
            return;
        }
    }
    if (state==ENABLING || state==RISING) {
        memset(&bal,0,sizeof(bal));
        if (!balance_step(&bal,&sample,torque,1,NULL)) { stop_at_limit("START",now); return; }
        memset(&bal,0,sizeof(bal));
#ifdef FIXED_R10
        head=stored=history_pending=0;
#ifdef FIXED_R30
        trend_head=trend_stored=trend_pending=trend_ticks=0;
#endif
#ifdef FIXED_R27
        memset(ripple,0,sizeof(ripple));
        decimation=19; /* first complete window ends at 38 ms */
#else
        decimation=0;
#endif
#ifdef FIXED_R11
        no_response[0]=no_response[1]=0;
#endif
#endif
        /* Hips are already carrying weight after self-righting. */
        cycles=rise.active ? 10U : 0U;
        if (rise.active) {
            bal.rise_bias=rise.align_bias;
            /* Ignore small corrections and preserve the verified encoder
               alignment when available. Neither alters measured angles. */
            if (fabsf(rise.shift)>1.f*DEG && rise.align_bias==0.f)
                bal.rise_bias=-rise_limit(.80f*rise.shift,2.5f*DEG);
            bal.rise_hold=1U;
        }
        if (rise.active) rise_handoff=rise.upright>=25U ? 1U : 2U;
        memset(&rise,0,sizeof(rise));
        started=now; state=HOLD; indicator=LED_HOLD; reason="STAND";
        attempting=0;
    }
    if (!motor_sample(&sample,now,ALL_ON)) {
        if (hold_relaxed() && fabsf(sample.imu.pitch)<24*DEG &&
            fabsf(sample.imu.roll)<20*DEG) { hold_measurement_fault("DRIVE"); return; }
        stop("DRIVE",now); return;
    }
    /* This hard stop precedes the relaxed HOLD path, including at a hip
       stop where the ordinary leg solver would reject the measurement. */
    {
        /* Both rollers on the same end must remain near the tire plane.
           A bounce, a return towards upright or a missing sample breaks
           continuity. Keep independent gross-tip and drive fault stops. */
        int dir=support_pair(&sample,.002f,0);
        rise.contact_at=now;
        if (dir!=rise.direction) rise.contact_ticks=0;
        rise.direction=dir;
        if (dir && dir*sample.imu.wy>=-.20f) {
            if (++rise.contact_ticks>=FALL_CONFIRM_TICKS) {
                stop(dir>0?"FALL_FRONT":"FALL_REAR",now);
                return;
            }
        } else rise.contact_ticks=0;
        if (fabsf(sample.imu.pitch)>=65*DEG || fabsf(sample.imu.roll)>=55*DEG) {
            stop("FALL_TIP",now); return;
        }
    }
#ifdef FIXED_R11
    if (cycles>=10 && !bal.jump.phase) {
        const char *missing=wheel_response(&sample,torque);
        if (missing) {
            if (hold_relaxed()) hold_tolerate(missing);
            else { stop(missing,now); return; }
        }
    }
#endif
    {
        unsigned before=bal.jump.phase;
        MotionState next=motion;
        if (before && before!=J_RETURN) {
            unsigned k;
            /* Squat can absorb one late feedback interval. Never use
               it to start a pulse. All dynamic stages retain 3 ms. */
            bal.jump.blocked=0;
            for (k=0;k<N;k++) {
                uint32_t age=now-driver[k].tick;
                if (age<=3U) continue;
                if (before!=J_SQUAT || age>4U) { stop("JUMP_FB",now); return; }
                bal.jump.blocked=1;
            }
            if (before==J_SQUAT && (imu_diag.gyro_only || fabsf(imu_diag.acc[2]-1.f)>=.90f))
                bal.jump.blocked=1;
            if (bal.jump.blocked) ++bal.jump.bumps;
        }
        if (cycles) motion_update(&next,&rc_frame,rc_ok,1,DT);
        jump_input(now,&next);
        bal.jump.abort_push=before==J_PUSH && !jump_power(now,3U);
        if (bal.jump.phase && bal.jump.phase!=J_RETURN &&
            !(before==J_LAND && bal.jump.ticks>=65U)) {
            /* Carry the existing ramp briefly during crouch. Taper only
               the increase already allowed by the motion controller. */
            if (before==J_SQUAT && bal.jump.rolling && bal.jump.ticks<100U &&
                next.cmd.speed*motion.cmd.speed>0.f &&
                fabsf(next.cmd.speed)>fabsf(motion.cmd.speed)) {
                float w=1.f-.01f*(float)bal.jump.ticks;
                bal.jump.speed+=w*(next.cmd.speed-motion.cmd.speed);
            }
            next.cmd.speed=bal.jump.speed;
            next.cmd.turn=next.cmd.leg_rate=0.f;
            /* Land at the tested neutral height, then slew back via CH3. */
            next.cmd.leg=(before>=J_PUSH && before<=J_LAND) ? MOTION_LEG_CENTER : motion.cmd.leg;
            next.leg_setpoint=motion.leg_setpoint;
            if (bal.jump.phase!=J_SQUAT || !bal.jump.rolling || bal.jump.ticks>=100U) next.accel=0.f;
        }
        /* Discard the old forward demand when pinned. A new stick command
           away from the obstacle remains available without a timer. */
        bal.stick_speed=next.stick_speed;
        bal.forward_g=imu_diag.acc[0];
        bal.vertical_g=imu_diag.acc[2];
        if (bal.blocked && bal.stick_speed*bal.impact_dir<=0.f) {
            bal.blocked=0;
            bal.impact_dir=0.f; /* do not re-latch on the previous impact */
        }
        if (bal.blocked && next.cmd.speed*bal.impact_dir>0.f) {
            next.accel=0.f;
            next.cmd.speed=0.f;
        }
        if (!balance_step(&bal,&sample,torque,0,&next.cmd)) {
            if (hold_relaxed()) { hold_measurement_fault("LEGS"); return; }
            stop_at_limit("LIMIT",now); return;
        }
        if (before || bal.jump.phase) jump_trace(before);
        if (bal.jump.phase==J_PUSH && before!=J_PUSH) {
            ++jump_count; jump_next=now+3000U; jump_reason="PUSH";
        }
        if (before==J_SQUAT && bal.jump.phase==J_RETURN && !strcmp(jump_reason,"SQUAT"))
            jump_reason="SETTLE";
        if (before==J_SQUAT && bal.jump.phase!=J_SQUAT) prep_result=jump_reason;
        if (before==J_LAND && !bal.jump.phase) jump_reason=bal.jump.air ? "END":"NO_LIFT";
        next.cmd.speed=bal.speed_cmd;
        motion=next;
    }
#ifdef FIXED_R27
    if (bal.jump.phase==J_SQUAT)
        bal.jump.ff+=.08f*(.5f*(torque[LW]+torque[RW])-bal.jump.ff);
    if (bal.jump.phase<J_PUSH || bal.jump.phase>J_REACH) {
        fixed_assist(&bal,&sample,torque);
#ifdef FIXED_R31
        fixed_sync(&bal,&sample,torque);
#endif
    }
#else
#if defined(FIXED_R13) || defined(FIXED_R14) || defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
    {
        /* Low-speed left bias from the bench breakaway test. R13 used the
           same positive bias both ways; R14 removes it for reverse so loaded
           reverse correction keeps full authority. Fade out at rolling speed
           so it does not become a constant yaw or forward push. */
        float blend=1.f-fabsf(sample.vel[LW])/R13_LEFT_BIAS_SPEED;
        if (blend>0.f) {
            if (torque[LW]>R13_LEFT_BIAS_DEADBAND)
                torque[LW]+=R13_LEFT_BIAS*blend;
            else if (torque[LW]<-R13_LEFT_BIAS_DEADBAND)
                torque[LW]+=R13_LEFT_BWD_BIAS*blend;
        }
    }
#endif
#ifdef FIXED_R20
    {
        /* Both R17/R19 replays contained single-wheel near-stall episodes:
           left at ~-0.06 rad/s, right at ~+0.06 rad/s, while the opposite
           wheel was already moving. Boost only the stuck wheel, in its
           command direction, within the per-wheel caps. */
        int s, w, o;
        for (s=0;s<2;++s) {
            w=3*s+2; o=LW+RW-w;
            if (fabsf(sample.vel[w])<0.25f && fabsf(sample.vel[o])>0.8f &&
                torque[w]*torque[o]>0.f &&
                fabsf(torque[w])>0.15f && fabsf(torque[o])>0.08f)
                torque[w]+=torque[w]>0.f?R20_STALL_BOOST:-R20_STALL_BOOST;
        }
    }
#endif
#ifdef FIXED_R22
    {
        /* Both wheels near zero with substantial torque: push each in its
           command direction. This targets the paired stick-slip seen around
           61.4-62.0 s and 66.4-66.8 s in R21. */
        if (fabsf(sample.vel[LW])<0.25f && fabsf(sample.vel[RW])<0.25f) {
            if (torque[LW]>0.15f) torque[LW]+=R22_BOTH_BOOST;
            else if (torque[LW]<-0.15f) torque[LW]-=R22_BOTH_BOOST;
            if (torque[RW]>0.08f) torque[RW]+=R22_BOTH_BOOST;
            else if (torque[RW]<-0.08f) torque[RW]-=R22_BOTH_BOOST;
        }
    }
#endif
#ifdef FIXED_R25
    {
        /* R24 still chattered around zero wheel speed. Smooth the two wheel
           torque commands with a short first-order filter (alpha 0.25 at
           2 ms, ~6 ms) to attenuate fast sign reversals; hips are unchanged. */
        int ws, ww;
        for (ws=0;ws<2;++ws) {
            ww=3*ws+2;
            bal.wheel_lp[ws]+=0.25f*(torque[ww]-bal.wheel_lp[ws]);
            torque[ww]=bal.wheel_lp[ws];
        }
    }
#endif
#endif
    {
        float ramp=cycles<10?(cycles+1)*0.1f:1.f;
        int i;
#ifdef FIXED_R10
        int clipped=0;
#endif
#ifdef FIXED_R12
        /* Cap both physical request and driver wire value. Give the
           observer and logger the realizable torque, including clipping. */
        for (i=LW;i<N;i+=3) {
            float cap=WHEEL_CAP/hub_scale(i);
#if defined(FIXED_R13) || defined(FIXED_R14) || defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
            if (i==LW && torque[i]>0.f) cap=R13_LEFT_FWD_CAP;
#if defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
            else if (i==LW && torque[i]<0.f) cap=R15_LEFT_BWD_CAP;
#endif
#endif
#ifdef FIXED_R20
            if (i==RW) cap=R20_RIGHT_CAP;
#endif
            if (wheel_recovery(&bal)) cap=driver[i].tmax/hub_scale(i);
            if (bal.catch_ticks) cap=fminf(cap,PUSH_WHEEL_CAP);
            if (torque[i]>cap) { torque[i]=cap; clipped=1; }
            if (torque[i]< -cap) { torque[i]=-cap; clipped=1; }
        }
#endif
        /* A failed send can still have updated one side. */
        if (wheel_recovery(&bal) || drop_joint_boost(&bal)) recovery_sent=1;
        if (!motor_command(torque,ramp,wheel_recovery(&bal),
                           bal.jump.phase==J_PUSH ? MOTOR_JUMP :
                           bal.jump.phase ? JUMP_RECOVER :
                           bal.stair_load ? (MOTOR_STAIRS | (int)bal.stair_load) : drop_joint_boost(&bal))) {
            if (hold_relaxed()) { hold_tolerate("TX"); return; }
            stop("TX",now); return;
        }
#ifdef FIXED_R10
        recovery_sent=bal.jump.phase || wheel_recovery(&bal) || drop_joint_boost(&bal);
        fixed_sent(&bal,torque,ramp,clipped);
        if (!bal.jump.phase || (bal.jump.phase==J_LAND && bal.jump.ticks>=65U && fabsf(bal.jump.request)>1.03f))
            motion_observe(&motion,&bal,&sample,torque);
        record_motion(ramp);
#endif
        if (cycles<10) cycles++;
        peak_angle[0]=peak(peak_angle[0],sample.imu.pitch);
        peak_angle[1]=peak(peak_angle[1],sample.imu.roll);
        peak_path=peak(peak_path,bal.path);
        for (i=0;i<2;i++) peak_error=peak(peak_error,bal.length[i]-motion.cmd.leg);
        for (i=0;i<N;i++) {
            if (i%3==2) peak_wheel=peak(peak_wheel,torque[i]*ramp);
            else peak_hip=peak(peak_hip,torque[i]*ramp);
        }
    }
}

static int calibrate_at_boot(void)
{
    int result;
    uint32_t last=HAL_GetTick();
    if (!imu_init()) return 0;
    do {
        HAL_Delay(2);
        if (kill) return 0;
        result=imu_calibrate();
        if (HAL_GetTick()-last>=500U && !result && imu_diag.waiting) {
            last=HAL_GetTick();
            printf("FULL CAL wait=%u stable=%u\r\n",imu_diag.waiting,imu_diag.stable);
        }
        if (result<0) return 0;
        arm_switch=read_switch();
        lights_show(LED_WAIT,arm_switch,HAL_GetTick());
    } while (!result);
    {
        float b[3];
        imu_bias(b);
        printf("FULL CAL OK stable=%u bias mrad/s=%d,%d,%d\r\n",
               (unsigned)imu_diag.stable,
               (int)(b[0]*1000),(int)(b[1]*1000),(int)(b[2]*1000));
    }
    return !kill;
}

int stand_tof_alert_enabled(void)
{
    return (state!=TRIPPED && indicator!=LED_STOP) ? 1 : 0;
}

void stand_boot(void)
{
    uint32_t count=0;

    lights_show(LED_WAIT,RC_LOST,HAL_GetTick());
    printf("FULL: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
    printf("FULL MOTION: CH2 speed +-3.0 m/s, CH4 turn 5.00->0.66 rad/s, CH3 incremental leg 150 default (105..200; moving 120..185), CH5 LOW-HIGH jump, CH9 VRA LED.\r\n");
#ifdef FIXED_HOST
    (void)count;
#endif
    USART1->RQR=USART_RQR_RXFRQ;
    USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;
    HAL_NVIC_SetPriority(USART1_IRQn,6,0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    USART1->CR1|=USART_CR1_RXNEIE_RXFNEIE;
#ifndef FIXED_HOST
    if (watchdog_reset) {
        printf("FULL LOCKED watchdog reset, cut motor power\r\n");
        for (;;) {
            lights_show(LED_STOP,read_switch(),HAL_GetTick());
            HAL_Delay(20);
        }
    }
#endif
    if (!calibrate_at_boot()) {
        indicator=LED_STOP;
        for (;;) {
            lights_show(indicator,read_switch(),HAL_GetTick());
            if (count++%25U==0) {
                if (imu_diag.fault) { imu_report(); printf("%s",report); }
                else printf("LOCKED STOP\r\n");
            }
            HAL_Delay(20);
        }
    }
#if (DEMO_BUZZER_ENABLE != 0)
    Buzzer_PlayStartup();   /* ~0.7 s, after IMU cal so it cannot disturb it */
#endif
    motor_init();
#ifndef FIXED_HOST
    /* 8 kHz LSI/4; RLR=999 -> ~125 ms. The 500 Hz control task kicks it every
       2 ms. The R30 40 ms timeout is unnecessarily tight around RTOS startup. */
    IWDG1->KR=0xcccc;
    IWDG1->KR=0x5555;
    IWDG1->PR=0;
    IWDG1->RLR=999;
    while (IWDG1->SR) {}
    IWDG1->KR=0xaaaa;
#endif
}

void stand_task(void *arg)
{
    const uint32_t period=SystemCoreClock/500U;
    uint32_t now,count=0,last_aux=0,last_cycle=0;
    int have_cycle=0;
    (void)arg;

    for (;;) {
        uint32_t cycle;
        if (!ctrl_tick_wait(portMAX_DELAY)) continue;
        cycle=DWT->CYCCNT;
        now=HAL_GetTick();

        /* Timing guard: TIM15 should release this task every 2 ms. Allow up
           to 1 ms of wake jitter (R30's LATE rule); a missed tick is >3 ms. */
        if (have_cycle) {
            uint32_t delta=cycle-last_cycle;
            if (delta > period+period/2U && state!=TRIPPED) {
                if (hold_relaxed()) hold_tolerate("LATE");
                else stop("LATE",now);
            }
        } else {
            have_cycle=1;
        }
        last_cycle=cycle;

        step(now);
#ifndef FIXED_HOST
        IWDG1->KR=0xaaaa;
#endif
        lights_show(indicator,arm_switch,now);
        if (++count==50) { count=0; telemetry(now); }
#ifdef FIXED_R10
        else if (count%5U==0) replay_motion();
#endif
        if ((now-last_aux)>=1000U && log_free()>=1600U) {
            last_aux=now;
            aux_telemetry(now);
        }
    }
}

