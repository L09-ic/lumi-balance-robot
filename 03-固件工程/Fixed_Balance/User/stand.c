#include "motor.h"
#ifdef FIXED_R10
#include "fixed_motion.h"
#endif
#include "lights.h"
#include "sbus.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

typedef enum { MONITOR, READY, ENABLING, HOLD, TRIPPED } State;
static const char *const labels[]={"MONITOR","READY","ENABLING","HOLD","TRIPPED"};
static State state;
static const char *reason="boot";
static Balance bal;
static Sample sample;
static float torque[N];
static uint32_t since;
static DrivePhase hot;
static uint32_t started;
static unsigned elapsed, off_mask, expected_off, attempts;
static float peak_angle[2], peak_path, peak_hip, peak_wheel, peak_error;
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

static float peak(float old,float value)
{
    value=fabsf(value);
    return old>value?old:value;
}
static volatile int kill;
static char report[640];
static char detail_reason[32];
static unsigned cursor;
static unsigned channel;
static SwitchPos arm_switch;
static LightState indicator;
static int soft_trip;
static int latched;
static int rejected;
static int attempting;
static uint32_t retry_at;
#ifdef FIXED_R40
#include "fixed_yaw.h"
static YawIdle yaw_idle;
static float yaw_boot, yaw_sum;
static unsigned yaw_pending;
static struct {
    unsigned begin, calibrated, cal_ms, stop_ms;
    int boot_urad, used_urad;
    unsigned hold_fault, hold_ms, post_fault, post_ms;
} yaw_run;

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
#ifdef FIXED_R40
#ifndef FIXED_R39
#error R40 requires R39
#endif
#ifdef FIXED_R41
#ifdef FIXED_R42
#define MOTION_REV "42"
#else
#define MOTION_REV "41"
#endif
#else
#define MOTION_REV "40"
#endif
#elif defined(FIXED_R39)
#ifndef FIXED_R38
#error R39 requires R38
#endif
#define MOTION_REV "39"
#elif defined(FIXED_R38)
#define MOTION_REV "38"
#elif defined(FIXED_R37)
#define MOTION_REV "37"
#elif defined(FIXED_R36)
#define MOTION_REV "36"
#elif defined(FIXED_R35)
#define MOTION_REV "35"
#elif defined(FIXED_R34)
#define MOTION_REV "34"
#elif defined(FIXED_R33)
#define MOTION_REV "33"
#elif defined(FIXED_R32)
#define MOTION_REV "32"
#elif defined(FIXED_R31)
#define MOTION_REV "31"
#else
#define MOTION_REV "30"
#endif
/* Two minutes of 200 ms summaries alongside the last ten seconds
   of 40 ms snapshots. Only serialize once all drives confirm OFF. */
#define TREND_SIZE 600U
typedef struct {
    unsigned ms;
    int16_t path,lo,hi,speed_peak,pitch,theta,yaw,trim;
#ifdef FIXED_R31
    int16_t hub_mm[2],half_diff,sync;
    uint8_t only[2];
#ifdef FIXED_R40
    int16_t raw_z; /* mean over 100 samples in 0.1 mrad/s, uses padding */
#endif
#endif
} Trend;
static Trend trend[TREND_SIZE];
static unsigned trend_head,trend_stored,trend_pending,trend_ticks;

#ifdef FIXED_R31
static float sync_torque;
static struct {
    float previous[2],hub[2],window[2],half_diff,sync;
    uint8_t only[2];
} pair_log;

/* Unwrap before decimation. This is rotor-derived distance, including
   any gear play, not a ground contact measurement. Diagnostic only. */
static void track_pair(float ramp)
{
    int i;
    pair_log.half_diff+=0.5f*ramp*(torque[RW]-torque[LW]);
    pair_log.sync+=ramp*sync_torque;
    for (i=0;i<2;i++) {
        int w=3*i+2;
        float d=sample.pos[w]-pair_log.previous[i];
        pair_log.previous[i]=sample.pos[w];
        if (d>12.5f) d-=25.f;
        if (d< -12.5f) d+=25.f;
        d/=HUB_MECH_GR;
        if (fabsf(d-DT*sample.vel[w])>=0.002f) d=DT*sample.vel[w];
        pair_log.hub[i]+=0.068f*d;
        pair_log.window[i]+=0.068f*d;
    }
    if (!decimation) {
        int l=fabsf(pair_log.window[0])>0.0005f;
        int r=fabsf(pair_log.window[1])>0.0005f;
        if (l!=r) pair_log.only[r]++;
        pair_log.window[0]=pair_log.window[1]=0.f;
    }
}
#endif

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
#ifdef FIXED_R40
    yaw_sum+=imu_diag.gyro[2];
#endif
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
#ifdef FIXED_R40
    {
        float z=yaw_sum*100.f;
        m->raw_z=(int16_t)(z>32767.f ? 32767.f : z< -32767.f ? -32767.f :
                           z+(z<0.f ? -0.5f : 0.5f));
        yaw_sum=0.f;
    }
#endif
    m->trim=milli(bal.trim);
#ifdef FIXED_R31
    m->hub_mm[0]=milli(pair_log.hub[0]);
    m->hub_mm[1]=milli(pair_log.hub[1]);
    m->half_diff=milli(pair_log.half_diff*0.01f);
    m->sync=milli(pair_log.sync*0.01f);
    m->only[0]=pair_log.only[0]; m->only[1]=pair_log.only[1];
    pair_log.half_diff=pair_log.sync=0.f;
    pair_log.only[0]=pair_log.only[1]=0;
#endif
    trend_head=(trend_head+1U)%TREND_SIZE;
    if (trend_stored<TREND_SIZE) trend_stored++;
    trend_pending=trend_stored;
}
#endif

#ifdef FIXED_R35
/* Per successful CAN command, last 10 s at 500 Hz. No formatting or
   clearing the large buffer on the control path. Commands are physical
   wheel-side values, before MIT quantization. Q follows the matching R and T records. */
#define TRACE_SIZE 5000U
typedef struct {
    unsigned ms;
    int16_t pitch,wy,path,speed,wl,wr;
    int16_t lqr,yaw,comp,al,ar,dl,dr,sync;
    int16_t tl,tr,fl,fr,weight,ramp;
#ifdef FIXED_R36
    int16_t transfer_request,transfer;
#endif
#ifdef FIXED_R37
    int16_t pair_cut[2];
#endif
} TorqueTrace;
static TorqueTrace torque_trace[TRACE_SIZE];
static unsigned trace_head,trace_stored,trace_pending;
#ifdef FIXED_R39
/* First 4 seconds, every eighth control tick. Leave the 2 ms ring intact. */
#define START_ROWS 250U
typedef struct {
    TorqueTrace q;
    int16_t theta,trim,yaw,early_speed;
} StartRecord;
static StartRecord start_log[START_ROWS];
static unsigned start_stored,start_pending;
#endif

#ifdef FIXED_R41
/* CPU-only DTCM. No DMA, bulk clearing or in-loop serial formatting.
   Keep the last 1500 ticks before the trigger, the trigger itself and
   another 1000 ticks. Short runs retain only their actual samples. */
#define EVENT_PRE 1500U
#define EVENT_ROWS (EVENT_PRE+1U+1000U)
typedef struct {
    unsigned ms;
    int16_t pitch,wy,path,speed,wl,wr;
    int16_t lqr,yaw,comp,al,ar,dl,dr,sync;
    int16_t tl,tr,fl,fr,weight,ramp,transfer_request,transfer;
    uint16_t rotor[2]; /* raw CAN counts, no sign change or unwrap */
} EventRecord;
typedef char EventSizeCheck[(sizeof(EventRecord)==52U &&
                              EVENT_ROWS*sizeof(EventRecord)<=0x20000U)?1:-1];
#ifndef FIXED_HOST
__attribute__((at(0x20000000),zero_init))
#endif
static EventRecord event_log[EVENT_ROWS];
static struct {
    unsigned trigger_ms,head,count,pending,header;
} event41;

static void reset_event(void)
{
    memset(&event41,0,sizeof(event41));
    event41.header=1;
}

static void record_event(const TorqueTrace *t,float path,uint16_t left,uint16_t right)
{
    EventRecord *e;
    if (event41.count==EVENT_ROWS) return;
    e=&event_log[event41.head];
    e->ms=t->ms; e->pitch=t->pitch; e->wy=t->wy; e->path=t->path;
    e->speed=t->speed; e->wl=t->wl; e->wr=t->wr;
    e->lqr=t->lqr; e->yaw=t->yaw; e->comp=t->comp;
    e->al=t->al; e->ar=t->ar; e->dl=t->dl; e->dr=t->dr; e->sync=t->sync;
    e->tl=t->tl; e->tr=t->tr; e->fl=t->fl; e->fr=t->fr;
    e->weight=t->weight; e->ramp=t->ramp;
    e->transfer_request=t->transfer_request; e->transfer=t->transfer;
    e->rotor[0]=left; e->rotor[1]=right;
    if (++event41.head==EVENT_ROWS) event41.head=0;
    if (!event41.trigger_ms && t->ms>=15000U && fabsf(path)>=0.015f)
        event41.trigger_ms=t->ms;
    if (event41.trigger_ms || event41.count<EVENT_PRE) event41.count++;
    if (event41.trigger_ms) event41.pending=event41.count;
}

static void replay_event(void)
{
    const EventRecord *e=&event_log[(event41.head+EVENT_ROWS-event41.pending)%EVENT_ROWS];
    snprintf(report,sizeof(report),
        "E" MOTION_REV ",%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u\r\n",
        e->ms,e->pitch,e->wy,e->path,e->speed,e->wl,e->wr,
        e->lqr,e->yaw,e->comp,e->al,e->ar,e->dl,e->dr,e->sync,
        e->tl,e->tr,e->fl,e->fr,e->weight,e->ramp,e->transfer_request,e->transfer,
        (unsigned)e->rotor[0],(unsigned)e->rotor[1]);
    cursor=0;
    event41.pending--;
}
#endif

static void record_trace(float ramp)
{
    TorqueTrace *t=&torque_trace[trace_head];
    t->ms=elapsed;
    t->pitch=milli(sample.imu.pitch); t->wy=milli(sample.imu.wy);
    t->path=milli(bal.path); t->speed=milli(bal.speed);
    t->wl=milli(sample.vel[LW]); t->wr=milli(sample.vel[RW]);
    t->lqr=milli(bal.trace_lqr); t->yaw=milli(bal.trace_yaw);
    t->comp=milli(bal.compensation);
    t->al=milli(bal.assist[0]); t->ar=milli(bal.assist[1]);
    t->dl=milli(bal.trace_damping[0]); t->dr=milli(bal.trace_damping[1]);
    t->sync=milli(sync_torque);
    t->tl=milli(torque[LW]*ramp); t->tr=milli(torque[RW]*ramp);
    t->fl=(int16_t)(milli((driver[LW].tq*(2.f/4095)-1.f)*driver[LW].tmax)/hub_scale(LW));
    t->fr=(int16_t)(milli((1.f-driver[RW].tq*(2.f/4095))*driver[RW].tmax)/hub_scale(RW));
    t->weight=milli(bal.near_origin); t->ramp=milli(ramp);
#ifdef FIXED_R36
    t->transfer_request=milli(bal.transfer_request);
    t->transfer=milli(bal.transfer);
#endif
#ifdef FIXED_R37
    t->pair_cut[0]=milli(bal.pair_cut[0]);
    t->pair_cut[1]=milli(bal.pair_cut[1]);
#endif
#ifdef FIXED_R39
    if (start_stored<START_ROWS && (trace_stored%8U)==0U) {
        StartRecord *s=&start_log[start_stored++];
        s->q=*t;
        s->theta=milli(0.5f*(bal.tilt[0]+bal.tilt[1]));
        s->trim=milli(bal.trim);
        s->yaw=milli(bal.yaw);
        s->early_speed=milli(bal.early_speed);
        start_pending=start_stored;
    }
#endif
#ifdef FIXED_R41
    record_event(t,bal.path,driver[LW].p,driver[RW].p);
#endif
    if (++trace_head==TRACE_SIZE) trace_head=0;
    if (trace_stored<TRACE_SIZE) trace_stored++;
    trace_pending=trace_stored;
}

#ifdef FIXED_R39
static void replay_start(void)
{
    const StartRecord *s=&start_log[start_stored-start_pending];
    const TorqueTrace *t=&s->q;
    snprintf(report,sizeof(report),
        "S" MOTION_REV ",%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"
        ",%d,%d,%d,%d,%d,%d,%d,%d\r\n",
        t->ms,t->pitch,t->wy,t->path,t->speed,t->wl,t->wr,
        t->lqr,t->yaw,t->comp,t->al,t->ar,t->dl,t->dr,t->sync,
        t->tl,t->tr,t->fl,t->fr,t->weight,t->ramp,
        t->transfer_request,t->transfer,t->pair_cut[0],t->pair_cut[1],
        s->theta,s->trim,s->yaw,s->early_speed);
    cursor=0;
    start_pending--;
}
#endif

static void replay_trace(void)
{
    const TorqueTrace *t=&torque_trace[(trace_head+TRACE_SIZE-trace_pending)%TRACE_SIZE];
    snprintf(report,sizeof(report),
        "Q" MOTION_REV ",%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"
#ifdef FIXED_R36
        ",%d,%d"
#endif
#ifdef FIXED_R37
        ",%d,%d"
#endif
        "\r\n",
        t->ms,t->pitch,t->wy,t->path,t->speed,t->wl,t->wr,
        t->lqr,t->yaw,t->comp,t->al,t->ar,t->dl,t->dr,t->sync,
        t->tl,t->tr,t->fl,t->fr,t->weight,t->ramp
#ifdef FIXED_R36
        ,t->transfer_request,t->transfer
#endif
#ifdef FIXED_R37
        ,t->pair_cut[0],t->pair_cut[1]
#endif
        );
    cursor=0;
    trace_pending--;
}
#endif

static void record_motion(float ramp)
{
    Motion *m;
#ifdef FIXED_R27
    int i;
    track_ripple(ramp);
#ifdef FIXED_R31
    track_pair(ramp);
#ifdef FIXED_R35
    record_trace(ramp);
#endif
#endif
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
    if (hot || off_mask!=63U || report[cursor]) return;
    if (!history_pending) {
#ifdef FIXED_R30
#ifdef FIXED_R40
        if (yaw_pending) {
            snprintf(report,sizeof(report),
                     "Y" MOTION_REV ",%u,%u,%u,%u,%d,%d,%u,%u,%u,%u\r\n",
                     yaw_run.begin,yaw_run.calibrated,yaw_run.cal_ms,yaw_run.stop_ms,
                     yaw_run.boot_urad,yaw_run.used_urad,yaw_run.hold_fault,
                     yaw_run.hold_ms,yaw_run.post_fault,yaw_run.post_ms);
            cursor=0;
            yaw_pending=0;
            return;
        }
#endif
#ifdef FIXED_R41
        if (event41.header) {
            snprintf(report,sizeof(report),"D" MOTION_REV ",%u,%u,%u\r\n",
                     yaw_run.begin,event41.trigger_ms,event41.trigger_ms?event41.count:0U);
            cursor=0;
            event41.header=0;
            return;
        }
#endif
        if (trend_pending) {
            const Trend *t=&trend[(trend_head+TREND_SIZE-trend_pending)%TREND_SIZE];
#ifdef FIXED_R40
            snprintf(report,sizeof(report),"T" MOTION_REV ",%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                     t->ms,t->path,t->lo,t->hi,t->speed_peak,t->pitch,t->theta,t->yaw,t->trim,
                     t->hub_mm[0],t->hub_mm[1],t->half_diff,t->sync,t->only[0],t->only[1],
                     t->raw_z*100,t->raw_z*100-yaw_run.used_urad,t->hub_mm[1]-t->hub_mm[0]);
#elif defined(FIXED_R31)
            snprintf(report,sizeof(report),"T" MOTION_REV ",%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                     t->ms,t->path,t->lo,t->hi,t->speed_peak,t->pitch,t->theta,t->yaw,t->trim,
                     t->hub_mm[0],t->hub_mm[1],t->half_diff,t->sync,t->only[0],t->only[1]);
#else
            snprintf(report,sizeof(report),"T" MOTION_REV ",%u,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                     t->ms,t->path,t->lo,t->hi,t->speed_peak,t->pitch,t->theta,t->yaw,t->trim);
#endif
            cursor=0;
            trend_pending--;
        }
#ifdef FIXED_R35
#ifdef FIXED_R39
        else if (start_pending) replay_start();
#endif
#ifdef FIXED_R41
        else if (event41.pending) replay_event();
#endif
        else if (trace_pending) replay_trace();
#endif
#endif
        return;
    }
    m=&history[(head+HISTORY_SIZE-history_pending)%HISTORY_SIZE];
#ifdef FIXED_R11
#ifdef FIXED_R27
    snprintf(report,sizeof(report),
#ifdef FIXED_R30
        "R" MOTION_REV ","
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
    cursor=0;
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
    if (!online || HAL_GetTick()-rc.tick>60 || (rc.flags&12)) return RC_LOST;
    if (channel>=100 && channel<500) return RC_LOW;
    if (channel>1500 && channel<1950) return RC_HIGH;
    return RC_MIDDLE;
}

static void new_run(void)
{
    refusal.why=NULL;
    elapsed=off_mask=expected_off=attempts=0;
    normal_exit=0;
    rejected=0;
    imu_diag.fault=IMU_OK; /* discard a fault from an earlier run */
    peak_angle[0]=peak_angle[1]=peak_path=peak_hip=peak_wheel=peak_error=0;
}

/* After a stop, the 6620 hubs may fall silent once disabled. Drop every
   cached identity/position so the passive poll can rediscover them. */
static void reacquire(void)
{
    memset(driver,0,sizeof(driver));
    memset(&sample,0,sizeof(sample));
    memset(&bal,0,sizeof(bal));
}

static void stop(const char *why, uint32_t now)
{
    /* Only a still-held HIGH request may auto-retry a failed enable.
       CH6 low, SBUS loss or an emergency stop must go through a low first. */
#ifdef FIXED_R40
    yaw_idle.n=0;
    if (state==HOLD) {
        yaw_run.stop_ms=now-yaw_run.begin;
        yaw_pending=1;
    }
#endif
    soft_trip=(state==ENABLING)&&!kill&&arm_switch==RC_HIGH;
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

/* Nonblocking diagnostic output. */
static void console(void)
{
    if (report[cursor] && (USART1->ISR & USART_ISR_TXE_TXFNF))
        USART1->TDR=(uint8_t)report[cursor++];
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
    cursor=0;
}

static void telemetry(uint32_t now)
{
    static unsigned next;
    int i=next++%N;
    const Driver *m=&driver[i];
    const Sample *s=&sample;
    const char *problem=motor_problem(i,now,hot==ALL_ON || (hot==HUBS_ONLY && i%3==2));
    static unsigned phase;
    if (report[cursor]) return;
    if (refusal.why && (++phase%3U)==0) {
        const Sample *r=&refusal.at_edge;
        snprintf(report,sizeof(report),
            "FIXED LAST_REJECT %s tick=%lu OC10=%d,%d PR10=%d,%d q10=%d,%d,%d,%d "
            "qd100=%d,%d,%d,%d gyro100=%d,%d,%d\r\n",
            refusal.why,(unsigned long)refusal.tick,refusal.oc10[0],refusal.oc10[1],
            (int)(r->imu.pitch*10/DEG),(int)(r->imu.roll*10/DEG),
            (int)(r->pos[LA]*10/DEG),(int)(r->pos[LE]*10/DEG),
            (int)(r->pos[RA]*10/DEG),(int)(r->pos[RE]*10/DEG),
            (int)(r->vel[LA]*100),(int)(r->vel[LE]*100),
            (int)(r->vel[RA]*100),(int)(r->vel[RE]*100),
            (int)(r->imu.wx*100),(int)(r->imu.wy*100),(int)(r->imu.wz*100));
        cursor=0;
        return;
    }
    if (state==TRIPPED || state==HOLD) {
        snprintf(report,sizeof(report),
            "FIXED %s %s ms=%u off=%02X/%02X tries=%u ch6=%u imu=%u can=%d "
            "PR10=%d,%d L10=%d,%d q10=%d,%d,%d,%d W100=%d,%d path=%d spd=%d yaw=%d "
            "peakPR10=%d,%d err10=%d pathPk=%d hipPk=%d wheelPk=%d\r\n",
            normal_exit?"STOPPING":labels[state],reason,elapsed,off_mask,expected_off,attempts,channel,(unsigned)imu_diag.fault,motor_poll_fault(),
            (int)(s->imu.pitch*10/DEG),(int)(s->imu.roll*10/DEG),
            (int)(bal.length[0]*10000),(int)(bal.length[1]*10000),
            (int)(s->pos[LA]*10/DEG),(int)(s->pos[LE]*10/DEG),
            (int)(s->pos[RA]*10/DEG),(int)(s->pos[RE]*10/DEG),
            (int)(s->vel[LW]*100),(int)(s->vel[RW]*100),
            (int)(bal.path*1000),(int)(bal.speed*1000),(int)(bal.yaw*1000),
            (int)(peak_angle[0]*10/DEG),(int)(peak_angle[1]*10/DEG),
            (int)(peak_error*10000),(int)(peak_path*1000),
            (int)(peak_hip*1000),(int)(peak_wheel*1000));
        cursor=0;
        return;
    }
    if (i%3==2 && hubs_pending() && problem && !strcmp(problem,"FEEDBACK"))
        problem="PENDING";
    snprintf(report,sizeof(report),
        "%s %s ch%d=%u link=%d "
#ifdef FIXED_R32
        "R" MOTION_REV " "
#endif
        "P/R=%d,%d q=%d,%d,%d,%d W=%d,%d OC10=%d,%d v=%d x=%d "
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
    cursor=0;
}

static void step(uint32_t now)
{
    static unsigned cycles, stalled;
    static uint32_t previous;
    int motors,low,on,link;
    arm_switch=read_switch();
    if (state==TRIPPED) {
        service_stop(now);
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
    if (stalled>=3) { stop("TICK",now); return; }
    if (kill) { stop("STOP",now); return; }
    link=arm_switch!=RC_LOST;
    low=arm_switch==RC_LOW;
    on=arm_switch==RC_HIGH;
    if (state==HOLD) elapsed=now-started;
    if (hot && !on) {
        normal_exit=low;
        stop(low?"CH6":"SBUS",now); return;
    }
    {
        int poll_ok=1;
        if (!motor_poll(now,hot)) {
            if (hot) { stop("CAN",now); return; }
            /* No motor ACK while passive is expected with the manual power
               switch open. Abort the pending query and keep watching instead
               of latching a CAN trip that needs a reset. */
            motor_abort();
            poll_ok=0;
        }
#ifdef FIXED_R10
    imu_diag.balancing=(state==HOLD);
#endif
    if (!imu_sample(&sample.imu)) {
#ifdef FIXED_R40
        if (state==HOLD && !yaw_run.hold_fault) {
            yaw_run.hold_fault=imu_diag.fault;
            yaw_run.hold_ms=now-yaw_run.begin;
        } else if (!hot && yaw_run.stop_ms && !yaw_run.post_fault) {
            yaw_run.post_fault=imu_diag.fault;
            yaw_run.post_ms=now-yaw_run.begin;
            yaw_pending=1; /* refresh an already streamed summary */
        }
#endif
        stop("IMU",now); return;
    }
#ifdef FIXED_R40
    yaw_update(now,low);
#endif
    if (hot && (kill || HAL_GetTick()-now>=2U)) {
        stop(kill?"STOP":"LATE",now); return;
    }

    if (!hot) {
        motors=poll_ok && motor_sample(&sample,now,PASSIVE);
        /* Arm only after CH6 was low at boot / after a stop. Once a high
           request is latched, keep retrying while high so a temporary pose
           or ACK failure does not force the operator to cycle the switch. */
        if (!link || !on) { attempting=0; rejected=0; }
        if (on && motors && (state==READY || attempting) && due(now,retry_at)) {
            int valid;
            memset(&bal,0,sizeof(bal));
            valid=balance_step(&bal,&sample,torque,1);
            if (!valid) {
                rejected=1;
                attempting=1;
                retry_at=now+RETRY_HOLD_MS;
                state=MONITOR;
                indicator=LED_STOP;
                reason=(fabsf(sample.imu.pitch)>=15*DEG || fabsf(sample.imu.roll)>=12*DEG)?
                       "TILT_LIMIT":"SUPPORT_LIMIT";
                capture_refusal(now);
                if (!motor_query()) motor_abort();
                return;
            }
            new_run();
            attempting=1;
            indicator=LED_WAIT;
            hot=ALL_ON;
            state=ENABLING; since=now; reason="ACK";
            if (!motor_switch(hot,1)) stop("ENABLE_TX",now);
            return;
        }
        state=(motors && low)?READY:MONITOR;
        if (rejected && on) indicator=LED_STOP;
        else {
            indicator=state==READY?LED_READY:LED_WAIT;
            reason=!link?"NO_RC":!motors?"CHECK_DRIVES":!low?"SWITCH_LOW":"SWITCH_HIGH";
        }
        if (!motor_query()) motor_abort();
        return;
    }
    }

    if (state==ENABLING) {
        if (!motor_sample(&sample,now,ALL_ON)) {
            if (now-since>=ENABLE_TIMEOUT_MS) stop("NO_ACK",now);
            return;
        }
        memset(&bal,0,sizeof(bal));
        if (!balance_step(&bal,&sample,torque,1)) { stop_at_limit("START",now); return; }
        memset(&bal,0,sizeof(bal));
#ifdef FIXED_R10
        head=stored=history_pending=0;
#ifdef FIXED_R35
        trace_head=trace_stored=trace_pending=0;
#ifdef FIXED_R41
        reset_event();
#endif
#ifdef FIXED_R39
        start_stored=start_pending=0;
#endif
#endif
#ifdef FIXED_R30
        trend_head=trend_stored=trend_pending=trend_ticks=0;
#ifdef FIXED_R31
        memset(&pair_log,0,sizeof(pair_log));
        pair_log.previous[0]=sample.pos[LW];
        pair_log.previous[1]=sample.pos[RW];
#endif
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
#ifdef FIXED_R40
        memset(&yaw_run,0,sizeof(yaw_run));
        yaw_run.begin=now;
        yaw_run.calibrated=yaw_idle.valid;
        yaw_run.cal_ms=yaw_idle.accepted_ms;
        yaw_run.boot_urad=(int)(yaw_boot*1.e6f);
        yaw_run.used_urad=(int)((yaw_idle.valid?yaw_idle.applied:yaw_boot)*1.e6f);
        yaw_pending=0;
        yaw_sum=0.f;
#endif
        started=now; state=HOLD; indicator=LED_HOLD; reason="STAND"; cycles=0;
        attempting=0;
    }
    if (!motor_sample(&sample,now,ALL_ON)) { stop("DRIVE",now); return; }
#ifdef FIXED_R11
    if (cycles>=10) {
        const char *missing=wheel_response(&sample,torque);
        if (missing) { stop(missing,now); return; }
    }
#endif
    if (!balance_step(&bal,&sample,torque,0)) { stop_at_limit("LIMIT",now); return; }
#ifdef FIXED_R27
    fixed_assist(&bal,&sample,torque);
#ifdef FIXED_R31
    sync_torque=fixed_sync(&bal,&sample,torque);
#endif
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
            if (torque[i]>cap) { torque[i]=cap; clipped=1; }
            if (torque[i]< -cap) { torque[i]=-cap; clipped=1; }
        }
#endif
        if (!motor_command(torque,ramp)) { stop("TX",now); return; }
#ifdef FIXED_R10
        fixed_sent(&bal,torque,ramp,clipped);
        record_motion(ramp);
#endif
        if (cycles<10) cycles++;
        peak_angle[0]=peak(peak_angle[0],sample.imu.pitch);
        peak_angle[1]=peak(peak_angle[1],sample.imu.roll);
        peak_path=peak(peak_path,bal.path);
        for (i=0;i<2;i++) peak_error=peak(peak_error,bal.length[i]-0.120f);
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
            printf("FIXED CAL wait=%u stable=%u\r\n",imu_diag.waiting,imu_diag.stable);
        }
        if (result<0) return 0;
        arm_switch=read_switch();
        lights_show(LED_WAIT,arm_switch,HAL_GetTick());
    } while (!result);
    {
        float b[3];
        imu_bias(b);
        printf("FIXED CAL OK stable=%u bias mrad/s=%d,%d,%d\r\n",
               (unsigned)imu_diag.stable,
               (int)(b[0]*1000),(int)(b[1]*1000),(int)(b[2]*1000));
    }
    return !kill;
}

void stand_run(void)
{
    uint32_t period=SystemCoreClock/500U,deadline,tick,now,count=0;
    lights_init();
    HAL_Delay(30); /* external 5 V has settled before the first PWM frame */
    lights_show(LED_WAIT,RC_LOST,HAL_GetTick());
#ifdef FIXED_FAST
#if defined(FIXED_R31)
    printf("FIXED FAST R" MOTION_REV ": hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R30)
    printf("FIXED FAST R30: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R29)
    printf("FIXED FAST R29: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R28)
    printf("FIXED FAST R28: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R27)
    printf("FIXED FAST R27: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R26)
    printf("FIXED FAST R26: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R25)
    printf("FIXED FAST R25: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R24)
    printf("FIXED FAST R24: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R23)
    printf("FIXED FAST R23: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R22)
    printf("FIXED FAST R22: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R21)
    printf("FIXED FAST R21: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R20)
    printf("FIXED FAST R20: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R19)
    printf("FIXED FAST R19: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17) && defined(FIXED_R18)
    printf("FIXED FAST R18: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R17)
    printf("FIXED FAST R17: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R16)
    printf("FIXED FAST R16: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R15)
    printf("FIXED FAST R15: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R14)
    printf("FIXED FAST R14: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#elif defined(FIXED_R13)
    printf("FIXED FAST R13: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#else
    printf("FIXED FAST R12: hold still ~0.2 s for %u-sample IMU cal. CH%d LOW=ready, HIGH=run, LOW=stop.\r\n",
           (unsigned)CAL_FAST_SAMPLES,ARM_CHANNEL);
#endif
#else
    printf("Keep still. CH%d LOW: BLUE=link ready only. Check P/R, HIGH to balance, LOW to stop.\r\n",ARM_CHANNEL);
#endif
    USART1->RQR=USART_RQR_RXFRQ;
    USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;
    HAL_NVIC_SetPriority(USART1_IRQn,6,0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    USART1->CR1|=USART_CR1_RXNEIE_RXFNEIE;
#ifndef FIXED_HOST
    if (watchdog_reset) {
        printf("FIXED LOCKED watchdog reset, cut motor power\r\n");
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
    motor_init();
#ifndef FIXED_HOST
    IWDG1->KR=0xcccc;
    IWDG1->KR=0x5555;
    IWDG1->PR=0;
    IWDG1->RLR=319;
    while (IWDG1->SR) {}
    IWDG1->KR=0xaaaa;
#endif
    deadline=DWT->CYCCNT+period;
    for (;;) {
        console();
        tick=DWT->CYCCNT;
        if ((int32_t)(tick-deadline)<0) continue;
        now=HAL_GetTick();
        if (tick-deadline>period/2 && state!=TRIPPED) {
            stop("LATE",now);
            deadline=tick;
        }
        deadline+=period;
        step(now);
#ifndef FIXED_HOST
        IWDG1->KR=0xaaaa;
#endif
        lights_show(indicator,arm_switch,now);
        if (++count==50) { count=0; telemetry(now); }
#ifdef FIXED_R10
        else if (count%5U==0) replay_motion();
#endif
    }
}
