/* Standing subset of wheel_sim/contact/control.py. No HAL dependencies. */
#include "stand.h"
#include "gains.h"
#include <math.h>
#ifdef FIXED_R10
#include "fixed_motion.h"
#endif

typedef struct {
    float l, angle, la, le, ba, be, dl, db, housing;
#ifdef FIXED_R10
    float mount;
#endif
} Leg;

static const char *why="OK";
const char *balance_limit(void) { return why; }

static float limit(float x, float cap)
{
    return x > cap ? cap : (x < -cap ? -cap : x);
}

static int solve(Leg *r, const Sample *s, int n, int support)
{
    const float u=0.090f, v=0.160f, e=0.0475f;
    float qa=s->pos[n], qe=s->pos[n+1], va=s->vel[n], ve=s->vel[n+1];
    float a,b,c,d,dx,dz,h,x,z,g,i,j,k,det,m,t,l;
    /* CAD stops 26.743..84.138 degrees away from vertical.
       R30 used 29..82 deg; the first real 3 m/s motion test pitched ~9 deg
       and the knee hit exactly -82 deg at 4.27 s, tripping LIMIT_LEGS.
       Widen to 27.5..83.5 deg (0.64 deg inside the CAD stop) so the pilot
       can lean/drive without nuisance trips; HOLD also tolerates any
       remaining out-of-window ticks instead of disabling the drives.
       qA=pi/2+qa and qE=pi/2+qe in the contact model. */
    if (support) {
        if (!(qa>25*DEG && qa<86*DEG && qe< -25*DEG && qe> -86*DEG)) return 0;
    } else if (!(qa>27.5f*DEG && qa<83.5f*DEG && qe< -27.5f*DEG && qe> -83.5f*DEG)) return 0;
    a=-u*sinf(qa); b=u*cosf(qa);
    c=-u*sinf(qe); d=u*cosf(qe);
    dx=2*e+c-a; dz=d-b;
    h=v*v/(dx*dx+dz*dz)-0.25f;
    if (!(h>0.001f)) return 0;
    h=sqrtf(h);
    x=(a+c)*0.5f-h*dz; z=(b+d)*0.5f+h*dx;
    l=sqrtf(x*x+z*z);
    /* Keep the start screen unchanged. In HOLD allow measured travel
       around both CH3 endpoints, within the 92..214 mm gain fit. */
    if (!(l>(support?.085f:.098f) && l<(support?.225f:.210f) && z>0)) return 0;
    g=x+e-a; i=z-b; j=x-e-c; k=z-d;
    det=g*k-i*j;
    if (!(fabsf(det)>0.0001f)) return 0;
    m=(i*a-g*b)/det; t=(k*c-j*d)/det;
    r->l=l; r->angle=atan2f(-x,z);
    r->la=(x*k-z*j)*m/l; r->le=(z*g-x*i)*t/l;
    r->ba=(-z*k-x*j)*m/(l*l); r->be=(z*i+x*g)*t/(l*l);
    r->dl=r->la*va+r->le*ve;
    r->db=r->ba*va+r->be*ve;
    /* Left hub carried by BC, right by DC. DM3520 reports output rad/s. */
#ifdef FIXED_R10
    if (n==LA) r->mount=atan2f(-g,i);
    else r->mount=atan2f(-j,k);
#endif
    r->housing=n==LA ? (-m*(g*j+i*k)-g*a-i*b)/(v*v)*va+t*ve
                     : -m*va+(t*(j*g+k*i)-j*c-k*d)/(v*v)*ve;
    return 1;
}

/* Estimate both roller clearances on the local tire plane from the
   assembled roller centres (m). X forward, Y left, Z up. Allow negative
   clearance during a fall, but require a plausible rest pose to restart. */
static int solve_gaps(const Sample *s,float gaps[2],float max_roll)
{
    float p=s->imu.pitch, roll=s->imu.roll;
    float sp,cp,cr,sr,front,offset;
    int i;
    if (!(fabsf(p)>24*DEG && fabsf(p)<72*DEG && fabsf(roll)<max_roll)) return 0;
    sp=sinf(p); cp=cosf(p); cr=cosf(roll); sr=sinf(roll);
    front=p>0.f ? .163f : -.164f;
    offset=p>0.f ? .07865f : .08065f;
    for (i=0;i<2;i++) {
        Leg leg;
        float gap,x,z,side=i ? -1.f : 1.f;
        if (!solve(&leg,s,3*i,1)) return 0;
        x=-leg.l*sinf(leg.angle);
        z=leg.l*cosf(leg.angle);
        gap=.058f-(front-x)*sp+cp*((z-.03956f)*cr+side*(offset-.1325f)*sr);
        gaps[i]=gap;
    }
    return p>0.f ? 1 : -1;
}

int support_gaps(const Sample *s,float gaps[2])
{
    return solve_gaps(s,gaps,7*DEG);
}

/* Passive long-leg qualification only. The wheel push still uses support_pair. */
int margin_gaps(const Sample *s,float gaps[2])
{
    return solve_gaps(s,gaps,10*DEG);
}

/* Wider roll is only for a passive front start. Wheel push, fall
   detection and balance use the original two-sided envelope. */
int parked_gaps(const Sample *s,float gaps[2])
{
    return solve_gaps(s,gaps,(s->imu.pitch>0.f ? 8.5f:7.f)*DEG);
}

int support_pair(const Sample *s,float tolerance,int resting)
{
    float gap[2];
    int i,dir=support_gaps(s,gap);
    if (!dir) return 0;
    for (i=0;i<2;i++)
        if (!(gap[i]<=tolerance && (!resting || gap[i]>=-tolerance))) return 0;
    return dir;
}

static int check_pose(Balance *b, const Sample *s, Leg r[2], int starting, int check_wheels)
{
    const Attitude *a=&s->imu;
    int i,n;
    int enforce=1;
#ifdef FIXED_NO_RUN_ENVELOPE
    /* The standing rig build disables the soft running envelope. Kinematics
       must still solve; every other running check is skipped for HOLD. */
    if (!starting) enforce=0;
#endif
#ifdef FIXED_FAST
    /* The fast build starts on the running envelope; the extra loaded-pose
       window and low-speed pre-arm gates are gone. */
    const int strict=0;
    (void)starting;
#else
    const int strict=starting;
#endif
#ifdef FIXED_DIRECT
    /* Fixed_Balance uses the running envelope on the very first frame. */
    const int narrow_angles=0;
#else
    const int narrow_angles=strict;
#endif
    if (enforce) {
        if (!(fabsf(a->pitch)<(narrow_angles?4:15)*DEG)) { why="PITCH"; return 0; }
        if (!(fabsf(a->roll)<(narrow_angles?4:12)*DEG)) { why="ROLL"; return 0; }
        if (!(fabsf(a->wx)<(strict?0.25f:4.0f) &&
              fabsf(a->wy)<(strict?0.25f:4.0f) &&
              fabsf(a->wz)<(strict?0.25f:3.0f))) { why="RATE"; return 0; }
    }
    for (i=0;i<2;i++) {
        n=3*i;
        if (!solve(&r[i],s,n,0)) { why="LEGS"; return 0; }
        b->length[i]=r[i].l;
        b->tilt[i]=r[i].angle+a->pitch;
        if (enforce) {
            if (!(fabsf(b->tilt[i])<(narrow_angles?5:15)*DEG)) { why="TILT"; return 0; }
            if (!(fabsf(s->vel[n])<(strict?0.3f:6.0f) &&
                  fabsf(s->vel[n+1])<(strict?0.3f:6.0f))) { why="HIP_V"; return 0; }
            if (check_wheels && !(fabsf(s->vel[n+2])<(strict?0.7f:12.0f))) {
                why="WHEEL_V"; return 0;
            }
        }
#ifdef FIXED_FAST
        if (starting && r[i].l>=0.165f) { why="LENGTH"; return 0; }
        /* The starting geometry and speed envelope above already
           rejects unsupported or folded poses. */
#elif defined(FIXED_DIRECT)
        /* The loaded chassis can settle to 109 mm before the hips take load.
           This only changes the supported start interval, not the setpoint. */
        if (strict && enforce && !(r[i].l>=0.108f && r[i].l<=0.127f)) { why="LENGTH"; return 0; }
#else
        if (strict && enforce && fabsf(r[i].l-0.120f)>0.007f) { why="LENGTH"; return 0; }
#endif
    }
    if (enforce && !(fabsf(b->tilt[0]-b->tilt[1])<(narrow_angles?4:12)*DEG)) {
        why="TILT_DIFF"; return 0;
    }
    return 1;
}

/* Only for the passive 6620 preflight. No wheel speed is assumed and
   no control output is computed until both hubs return actual status. */
int balance_check_support(Balance *b, const Sample *s)
{
    Leg r[2];
    why="OK";
    return check_pose(b,s,r,1,0);
}

#ifdef FULL_DEMO
/* The two wheels cannot measure the step height. Only arm the early
   response after steady forward travel on level ground at nominal height. */
static int diagonal_entry(Balance *b, const Leg r[2], const Attitude *a)
{
    int first=r[0].l>r[1].l?0:1;
    const Leg *lead=&r[first], *rear=&r[1-first];
    unsigned previous=b->unloading;
    b->unloading=0;
    if (b->drop_ticks || b->impact || b->blocked || !b->motion_used ||
        b->speed_cmd<.48f || b->speed_cmd>1.22f ||
        fabsf(b->speed-b->speed_cmd)>.08f || fabsf(b->stick_speed-b->speed_cmd)>.08f ||
        fabsf(b->turn_cmd)>.03f || fabsf(b->leg_cmd-.150f)>.0005f ||
        fabsf(b->leg_rate)>.001f || fabsf(a->roll)>.035f || fabsf(a->pitch)>.065f ||
        fabsf(a->wz)>.12f || fabsf(a->wx)>.20f ||
        b->vertical_g<.80f || b->vertical_g>1.2f ||
        lead->l>.152f || rear->l<.1485f) {
        b->level_ticks=0;
        return 0;
    }
    if (b->level_ticks<50U) {
        ++b->level_ticks;
        return 0;
    }
    /* Require a developing extension on the same side over two frames. */
    if (lead->l>.15025f && lead->dl>.04f && lead->l-rear->l>.0003f)
        b->unloading=1U<<first;
    if (previous!=(1U<<first) || b->vertical_g>=.97f || lead->l<=.1507f || lead->dl<=.08f ||
        rear->l>.1504f || fabsf(rear->dl)>.045f || lead->l-rear->l<.00065f) return 0;
    b->leading_leg=first;
    /* More time separating the two contacts needs a longer initial push
       and a little more clearance on the trailing side. Latch the schedule
       so risk derating during flight cannot change its timing. */
    {
        float v=b->speed_cmd;
        float slow=fminf(1.f,fmaxf(0.f,(.965f-v)/.315f));
        float crawl=fminf(1.f,fmaxf(0.f,(.60f-v)/.05f));
        float fast=fminf(1.f,fmaxf(0.f,(v-1.f)/.10f));
        b->entry_speed=b->speed;
        b->push_ticks=(unsigned)(11.5f+3.f*slow+5.f*crawl-2.f*fast);
        b->tuck_ticks=84U+(unsigned)(7.f*crawl+.5f);
        b->steer_split=1.16f+.14f*slow-.09f*crawl+.02f*fast;
        b->support_force=65.f+10.f*slow-5.f*fast;
        b->tuck_length=.159f+.006f*fast;
    }
    b->heading_ticks=800U;
    ++b->diagonal_count;
    return 1;
}

static void track_drop(Balance *b, const Leg r[2], const Attitude *a)
{
    int i;
    if (b->drop_ticks) --b->drop_ticks;
    /* Preserve the pre-edge heading through the transient. A new steering
       input immediately restores the normal reference tracking bounds. */
    if (b->heading_ticks) --b->heading_ticks;
    if (b->turn_cmd!=0.f || b->speed_cmd<=0.f || b->impact) b->heading_ticks=0;
    if (!b->drop_ticks) b->diagonal=0;
    if (diagonal_entry(b,r,a)) {
        b->diagonal=1;
        b->drop_ticks=DIAGONAL_TICKS;
        b->extended=b->touched=0;
        b->deep_drop=1;
        ++b->drops;
    } else if (!b->drop_ticks && b->motion_used && !b->impact && !b->blocked &&
        fabsf(b->speed)>.25f && fabsf(b->turn_cmd)<.2f &&
        fabsf(b->leg_cmd-.150f)<.015f && fabsf(b->leg_rate)<.01f &&
        b->vertical_g<.85f &&
        ((r[0].l>b->leg_cmd+.003f && r[0].dl>.18f) ||
         (r[1].l>b->leg_cmd+.003f && r[1].dl>.18f))) {
        b->drop_ticks=DROP_TICKS;
        b->extended=b->touched=0;
        b->deep_drop=0;
        ++b->drops;
    }
    /* On successive edges a second flight can start before the first
       landing timer expires. Extend only on measured unloading, never
       on a speed command alone. Keep the original single-step onset. */
    if (!b->diagonal && !b->flight_ticks) b->entry_speed=b->speed;
    if (b->diagonal || b->drop_ticks<=DROP_COOLDOWN) b->flight_ticks=0;
    if (b->flight_ticks) --b->flight_ticks;
    if (!b->diagonal && b->drop_ticks>DROP_COOLDOWN && b->deep_drop &&
        b->drop_ticks<DROP_TICKS-60U && b->vertical_g<.55f &&
        b->motion_used && b->speed_cmd>1.0f && fabsf(b->turn_cmd)<.25f &&
        ((b->touched && (r[0].dl>.12f || r[1].dl>.12f)) ||
         (b->drop_ticks<DROP_TICKS-95U && !b->touched))) {
        if (!b->flight_ticks) ++b->drops;
        b->flight_ticks=105U;
        b->drop_ticks=DROP_TICKS-60U;
    }
    /* Allow a brief eccentric arrest on a second flight. Each active
       sample costs four quiet samples. The budget survives the flight. */
    b->stair_load=0;
    if (b->flight_ticks && landing_active(b) && !b->diagonal &&
        b->stair_budget<=156U) {
        for (i=0;i<2;i++)
            if (r[i].dl<-.45f && r[i].l<.19f) b->stair_load|=1U<<i;
    }
    if (b->stair_load) b->stair_budget+=4U;
    else if (b->stair_budget) --b->stair_budget;
    if (b->drop_ticks<=DROP_COOLDOWN) return;
    for (i=0;i<2;i++) {
        unsigned bit=1U<<i;
        if (r[i].l>b->leg_cmd+.020f) b->deep_drop=1;
        if (r[i].l>b->leg_cmd+.005f) b->extended|=bit;
        /* Retraction over the lip is commanded, not a landing. */
        if (b->diagonal) {
            if (b->drop_ticks<DIAGONAL_TICKS-96U && r[i].dl<-.45f && r[i].l>.155f)
                b->touched|=bit;
        } else if ((b->extended & bit) && r[i].dl<-.30f) b->touched|=bit;
    }
    /* A short single-wheel bump can also unload one tire. Stop unloading
       the other leg if the leading one returns or travel stays small. */
    if (!b->deep_drop && (b->touched || b->drop_ticks<=DROP_TICKS-25U))
        b->drop_ticks=DROP_COOLDOWN;
}

/* On a diagonal edge the trailing side can compress while still on
   the upper floor. Apply landing damping only after that leg extended. */
static float drop_force(const Balance *b, const Leg *r, int i, float roll)
{
    unsigned bit=1U<<i;
    float force;
    if (b->diagonal) {
        unsigned age=DIAGONAL_TICKS-b->drop_ticks;
        int first=i==b->leading_leg;
        /* A brief push while both tires still have purchase, then tuck
           the trailing leg until it clears the top. Limit both ends of
           the stroke using measured axial speed, including in flight. */
        if (age<b->push_ticks)
            force=first ? 80.f : b->support_force;
        else if (age<(first?78U:b->tuck_ticks))
            force=1100.f*((first?b->tuck_length:.133f)-r->l)-44.f*r->dl;
        else if (!(b->touched & bit))
            force=850.f*(.182f-r->l)-38.f*r->dl;
        else
            force=16.f+850.f*(b->leg_cmd-r->l)-85.f*r->dl+(i?roll:-roll);
        force=fmaxf(force,2200.f*(.113f-r->l)-52.f*r->dl);
        force=fminf(force,3000.f*(.195f-r->l)-53.f*r->dl);
        return fminf(100.f,fmaxf(-50.f,force));
    }
    if (b->flight_ticks && !b->diagonal) {
        force=1100.f*(0.180f-r->l)-(r->dl<0.f ? 100.f : 48.f)*r->dl+(i?roll:-roll);
        force=fminf(force,2200.f*(.191f-r->l)-54.f*r->dl);
        return fminf(165.f,fmaxf(-45.f,force));
    }
    if (b->touched & bit)
        force=16.f+850.f*(b->leg_cmd-r->l)-85.f*r->dl+(i?roll:-roll);
    else if (b->drop_ticks>DROP_TICKS-90U && !(b->extended & bit) && r->dl<.18f)
        force=fmaxf(0.f,2300.f*(.107f-r->l)-60.f*r->dl);
    else
        force=850.f*(.184f-r->l)-38.f*r->dl;
    /* Allow modest retraction to arrest extension before the linkage stop. */
    return fminf(100.f,fmaxf(-12.f,force));
}
#endif

/* starting checks the supported pose before enabling. Reject invalid values
 * with positive bounds, including NaN. Callers never transmit a failed step. */
#ifdef FULL_DEMO
/* All times in ticks at 500 Hz. Both legs share phase changes. */
static void jump_ramp(float from,float to,unsigned tick,unsigned span,float *l,float *v)
{
    float x=fminf(1.f,(float)tick/span);
    *l=from+(to-from)*x*x*(3.f-2.f*x);
    *v=(to-from)*(6.f*x*(1.f-x))/(DT*span);
}

/* Reserve folded-side clearance for a swept leg. Long pulses indicate
   delayed drive response: reduce tuck depth progressively at 36..42 ms.
   Match the start of the reach ramp to the same reference. */
static float jump_tuck_length(const Jump *j,const Sample *s)
{
    float slow=fminf(1.f,fmaxf(0.f,((float)j->push-18.f)/3.f));
    /* A biased hip reaches its folded stop earlier. Reserve extra
       compression travel all the way through the tuck/reach transition. */
    float fold_room=.113f+fminf(.027f,10.f*fmaxf(0.f,j->crouch-.111f));
    float pose=.113f+limit(.16f*fabsf(s->imu.pitch),.016f);
    float target=fmaxf(fmaxf(fold_room,pose),.113f+.019f*slow);
    if (j->vertical && j->crouch<.1111f && (j->rapid || (j->push<=17U && j->launch<2.35f))) {
        float depth=assist_fraction((.046f-fabsf(s->imu.pitch))/.030f);
        float blend=j->phase==J_TUCK ? assist_fraction(((float)j->ticks-25.f)/18.f):1.f;
        target-=.0085f*depth*blend;
    }
    /* Delayed drive and high extension speed can leave too little
       room for the first rebound. Soften the tuck only on rolling jumps. */
    if (fabsf(j->speed)>.45f && j->push>=17U && j->launch>1.85f) {
        float extra=assist_fraction((j->launch-1.85f)/.25f);
        target=fmaxf(target,.113f+.023f*extra);
    }
    return target;
}

static void jump_step(Balance *b,const Sample *s,const Leg r[2],float *target,float *rate)
{
    Jump *j=&b->jump;
    float l=.5f*(r[0].l+r[1].l), dl=.5f*(r[0].dl+r[1].dl);
    unsigned i;
    ++j->ticks;
    if (j->phase==J_SQUAT) {
        /* A swept leg folds one hip earlier. Reserve travel before it
           reaches the encoder guard, without changing the hard stops. */
        float sweep=fmaxf(fabsf(r[0].angle),fabsf(r[1].angle));
        unsigned span=175U+j->ease+(unsigned)(3300.f*fmaxf(0.f,j->start-.155f));
        unsigned bad=1U;
        int aligned=0,cruise_ready=0;
        float shock=fabsf(b->vertical_g-1.f);
        float reserve=.111f+fminf(.010f,.16f*fmaxf(0.f,sweep-.045f));
        if (j->vertical && sweep<.045f) reserve=.109f+.002f*assist_fraction((sweep-.022f)/.023f);
        if (reserve>j->crouch) j->crouch=fminf(reserve,j->crouch+.0002f);
        if (j->ticks>=span) {
            /* Remember the last failed alignment sample for the operator. */
            bad=(j->blocked ? 1U:0U) |
                (fabsf(l-j->crouch)<.0055f ? 0U:2U) |
                (fabsf(r[0].l-r[1].l)<.008f ? 0U:4U) |
                (sweep<.131f ? 0U:8U) |
                (fabsf(s->imu.roll)<.045f && fabsf(s->imu.pitch)<.078f ? 0U:16U) |
                (fabsf(s->imu.wy)<.40f ? 0U:32U) |
                (fabsf(dl)<.060f ? 0U:64U) | (shock<.24f ? 0U:128U);
            if (bad) j->prep_mask=bad;
            aligned=!(bad & 31U) && fabsf(s->imu.wy)<.50f;
        }
        jump_ramp(j->start,j->crouch,j->ticks,span,target,rate);
        if (!bad) {
            ++j->ready;
            ++j->stable;
        } else {
            /* Small rate or acceleration ripple may keep partial
               credit. Always finish with six consecutive clean ticks. */
            if (aligned && j->ready>2U && fabsf(dl)<.075f && shock<.50f)
                j->ready-=2U;
            else j->ready=0;
            j->stable=0;
        }
        /* A rolling tyre can generate brief periodic encoder and IMU
           ripple. Keep a second, finite window only on straight cruise.
           Never count a stale sample or allow thrust on a bad frame. */
        if (j->cruise && j->ticks>=span) {
            if ((bad & 31U) || shock>.60f || fabsf(dl)>.23f ||
                fabsf(s->imu.wy)>.58f) j->recent=j->samples=0;
            else {
                j->recent=((j->recent<<1) | (bad ? 0U:1U)) & 0xffffffU;
                if (j->samples<24U) ++j->samples;
            }
        }
        /* Cruise needs 19 of 24 clean samples including the last five. */
        if (j->cruise && j->samples>=24U && j->stable>=5U && !bad) {
            unsigned count=0,bits=j->recent;
            while (bits) { bits&=bits-1U; ++count; }
            if (count>=19U) cruise_ready=1;
        }
        /* The two original uninterrupted / partial dwell paths remain. */
        if (cruise_ready || (j->ready>=20U && j->stable>=6U) ||
            (j->ticks>=span+60U && j->stable>=14U)) {
            j->phase=J_PUSH; j->ticks=1; j->entry=b->speed;
            j->travel=b->path;
            j->axis=s->imu.pitch; j->start=l;
        }
        else if (j->ticks>=span+150U) { j->phase=J_RETURN; j->start=l; j->ticks=0; }
    }
    if (j->phase==J_PUSH) {
        /* Only use additional predicted stroke with two consistent
           speed samples, actual travel, and similar leg rates at rest.
           Rapid acceleration still selects the conservative predictor. */
        if (j->ticks==10U && j->vertical && l-j->start>.0045f &&
            j->last>.72f && dl>1.f && dl<1.8f && fabsf(r[0].dl-r[1].dl)<.25f)
            j->rapid=1;
        /* Blocked drive is cut at 24 ms. Confirmed two-leg motion may
           use 6 ms more to build speed. Never exceed 52 ms total. */
        j->cut=0;
        if (j->abort_push) j->cut="POWER";
        else if (j->ticks>26U) j->cut="TIME";
        else if (fabsf(s->imu.roll)>.080f || fabsf(s->imu.pitch)>.13f) j->cut="POSE";
        else if (fabsf(r[0].l-r[1].l)>.012f) j->cut="SPLIT";
        else if (j->ticks>JUMP_STALL_TICKS && dl<.20f) {
            /* A late motor response first appears as upward acceleration.
               Require encoder travel as well as motion on BOTH legs. */
            float travel=l-j->start;
            int moving=travel>=.00045f || (travel>=.00008f && b->vertical_g>1.75f);
            if (j->ticks>JUMP_STALL_TICKS+3U || !moving ||
                r[0].dl<.040f || r[1].dl<.040f) j->cut="SLOW";
        }
        for (i=0;i<2;i++) {
            /* Compare extension rates 4 ms apart. A rapid start leaves
               residual thrust in the motor and CAN pipeline. */
            float joint_lead=fabsf(r[i].angle)>.055f ? .040f : .025f;
            float lead=dl-j->past>.325f && r[i].dl>1.50f ? .035f : .024f;
            if (j->ticks>=17U && fabsf(j->speed)>.45f && joint_lead<.034f)
                joint_lead=.034f;
            /* Long motor rundown is a two-leg event. An isolated
               velocity spike must not select the long predictor.
               Normal per-leg stroke and joint checks always apply. */
            if (j->ticks>=(j->vertical ? 12U:13U) && dl-j->past>.38f && r[i].dl>1.16f &&
                l<(j->vertical ? .135f:.121f) && fabsf(r[0].dl-r[1].dl)<.40f &&
                j->last>.55f && l-j->start>.003f)
                lead=j->vertical ? .060f:.055f;
            if (j->vertical && j->ticks>=12U && dl-j->past>.415f &&
                l>.116f && r[i].dl>.90f && j->last>.55f && l-j->start>.003f &&
                fabsf(r[0].dl-r[1].dl)<.40f) lead=.075f;
            if (!j->cut && r[i].l+lead*fmaxf(0.f,r[i].dl)>(j->rapid && lead<.030f ? .199f:.180f))
                j->cut=lead>.05f ? "FAST_STROKE" : "STROKE";
            /* Allow for asymmetric branch travel during motor rundown. */
            if (!j->cut && (s->pos[3*i]+joint_lead*s->vel[3*i]<36.f*DEG ||
               -s->pos[3*i+1]-joint_lead*s->vel[3*i+1]<36.f*DEG)) j->cut="ANGLE";
        }
        j->past=j->last; j->last=dl;
        if (j->cut) {
            j->push=j->ticks-1U; j->ticks=0;
            j->phase=(dl>.50f && l>.115f) ? J_TUCK : J_LAND;
        }
    }
    if (j->phase==J_TUCK) {
        /* Leave more room for the shorter side of a tilted linkage. */
        *target=jump_tuck_length(j,s); *rate=0.f;
        /* Use the highest extension rate while still unloading the tires
           to place the tuck near the apex. Bound both flight windows. */
        if (j->ticks<15U && dl>j->launch) j->launch=dl;
        j->air=(unsigned)fminf(102.f,fmaxf(50.f,76.f+45.f*(j->launch-2.05f)));
        if (j->ticks>=j->air) { j->phase=J_REACH; j->ticks=0; }
    }
    if (j->phase==J_REACH) {
        jump_ramp(jump_tuck_length(j,s),.161f,j->ticks,46U,target,rate);
        /* With a long drive pulse the delayed leg rebound can exceed
           2.25 g while both legs are still extending. Keep compression
           detection live and suppress only that early acceleration cue. */
        if ((j->ticks>18U && (dl<-.70f || (b->vertical_g>2.25f &&
             (j->push<23U || j->ticks>43U || dl<=0.f)))) ||
             j->ticks>=115U) {
            j->land=j->ticks; j->phase=J_LAND; j->ticks=0;
        }
    }
    if (j->phase==J_LAND) {
        /* Carry the landing support through initial compression. */
        *target=b->leg_cmd+(.161f-b->leg_cmd)*fmaxf(0.f,1.f-j->ticks/45.f);
        *rate=0.f;
        if (j->ticks>=150U) j->phase=J_IDLE;
    }
    if (j->phase==J_RETURN) {
        unsigned span=145U+(unsigned)(3300.f*fmaxf(0.f,b->leg_cmd-.155f));
        jump_ramp(j->start,b->leg_cmd,j->ticks,span,target,rate);
        if (j->ticks>=span) j->phase=J_IDLE;
    }
}
#endif

int balance_step(Balance *b, const Sample *s, float out[N], int starting, const MotionCmd *cmd)
{
    const Attitude *a=&s->imu;
    Leg r[2];
    float l,theta,rate,omega,roll,yaw,force,hp,side,cap;
    float x[6], u[2]={0,0}, speed_fb;
    int i,n,guard=1;
#ifdef FULL_DEMO
    float jt=0.f,jv=0.f;
    float previous_speed=b->speed_cmd;
    int arrest=0, preload=0, climb=0, lift=0;
    int compression_hit, step_response, fast_step;
    float boost=0.f;
    unsigned hold;
    {
        float speed=0.f, turn=0.f, leg=MOTION_LEG_CENTER, leg_rate=0.f;
        if (cmd) {
            speed=cmd->speed; turn=cmd->turn;
            leg=cmd->leg; leg_rate=cmd->leg_rate;
        }
        if (!(speed==speed)) speed=0.f;
        if (!(turn==turn)) turn=0.f;
        if (!(leg_rate==leg_rate)) leg_rate=0.f;
        /* Reject unsupported targets before computing the leg force. */
        if (!(leg>=MOTION_LEG_MIN && leg<=MOTION_LEG_MAX)) leg=MOTION_LEG_CENTER;
        b->speed_cmd=speed;
        b->turn_cmd=turn;
        b->leg_cmd=leg;
        b->leg_rate=leg_rate;
    }
#else
    (void)cmd;
#endif
    why="OK";
    if (!check_pose(b,s,r,starting,1)) return 0;
#ifdef FIXED_NO_RUN_ENVELOPE
    if (!starting) guard=0;
#endif
    omega=0;
    for (i=0;i<2;i++) {
        n=3*i;
        omega+=s->vel[n+2]+r[i].housing+a->wy;
    }
    l=(r[0].l+r[1].l)*0.5f;
    theta=(b->tilt[0]+b->tilt[1])*0.5f;
    rate=(r[0].db+r[1].db)*0.5f+a->wy;
#ifdef FULL_DEMO
    if (b->jump.phase) jump_step(b,s,r,&jt,&jv);
    else track_drop(b,r,a);
    /* Compare instantaneous ground speed to the previous filtered value.
       Exclude ordinary braking, wheel overspeed on a drop and stationary stick-slip. */
    if (b->impact) --b->impact;
    /* After stick release or above the usual approach band, require
       simultaneous rapid wheel deceleration and leg compression. */
    compression_hit=(b->stick_speed==0.f ||
        (b->stick_speed>0.f && b->speed>=1.40f)) && b->speed_cmd>.15f &&
        b->speed>.23f && b->speed<1.80f && fabsf(b->turn_cmd)<.20f &&
        fabsf(b->leg_rate)<.005f && fabsf(b->leg_cmd-.15f)<.01f &&
        b->speed-omega*.034f>.08f && (r[0].dl+r[1].dl)<-.12f;
    if (!b->jump.phase && !b->drop_ticks && !b->impact && b->motion_used && !b->blocked &&
        fabsf(b->speed_cmd)>.12f && (b->stick_speed*b->speed_cmd>0.f || compression_hit) &&
        b->speed*b->speed_cmd>0.f && fabsf(b->speed)>.15f &&
        (compression_hit || (fabsf(b->speed)<1.40f && fabsf(b->speed)<fabsf(b->speed_cmd)+.16f)) &&
        fabsf(l-b->leg_cmd)<.007f && fabsf(a->roll)<.15f &&
        ((b->speed-omega*.034f)*(b->speed>0.f?1.f:-1.f)>IMPACT_SPEED_DROP ||
         (b->forward_g*b->speed< -1.f && rate*b->speed<0.f))) {
        b->impact=IMPACT_TICKS;
        b->impact_dir=b->speed>0.f?1.f:-1.f;
        b->slow_hit=fabsf(b->speed_cmd)<.65f;
        b->impact_length=l;
        b->approach_speed=fabsf(b->speed);
        b->curb=CURB_NONE;
        b->wheel_block=0;
        b->frontal_step=0;
        /* Chassis contact can stop the body while the wheels keep moving. */
        b->body_hit=b->forward_g*b->speed< -1.f && rate*b->speed<0.f;
        ++b->hits;
    }
    if (b->impact==IMPACT_TICKS-IMPACT_PROBE_TICKS && !b->body_hit) {
        /* A lifting wheel shortens the leg. A wheel pinned against a
           vertical face can spin up without any corresponding compression. */
        b->wheel_block=b->impact_length-l<.00065f && rate*b->impact_dir>0.f;
        /* Latch once. One-sided compression suggests an oblique edge. */
        b->frontal_step=!b->wheel_block && fabsf(r[0].l-r[1].l)<.0012f;
    }
    arrest=b->wheel_block && b->impact>IMPACT_TICKS-IMPACT_ARREST_TICKS;
#endif
    b->speed+=0.35f*(omega*0.034f-b->speed);
#ifdef FULL_DEMO
    if (b->impact==IMPACT_TICKS-IMPACT_PROBE_TICKS && !b->body_hit &&
        !b->wheel_block && fabsf(b->turn_cmd)<.20f && fabsf(b->leg_rate)<.01f &&
        b->leg_cmd>.135f && b->leg_cmd<.165f &&
        b->approach_speed>.33f && b->approach_speed<IMPACT_LIFT_MAX_SPEED) {
        if (b->speed*b->impact_dir<.60f*b->approach_speed) {
            b->curb=CURB_STEEP;
            /* A freely spinning wheel alone must not initiate a lift. */
            if (b->approach_speed>IMPACT_LIFT_MIN_SPEED &&
                b->speed_cmd*b->impact_dir>IMPACT_LIFT_MIN_CMD)
                b->curb=CURB_LIFT;
        } else if (b->approach_speed<.48f) b->curb=CURB_ROLLING;
    }
    if (b->curb && b->stick_speed*b->impact_dir<=0.f) b->curb=CURB_NONE;
    /* R24: wait for the 8 ms wheel probe. Keep wall, drop and turning
       responses separate. Faster approaches are outside the lift band. */
    step_response=b->impact && b->frontal_step &&
        !starting && !b->body_hit && !b->wheel_block && !b->blocked &&
        !b->drop_ticks && b->impact_dir>0.f && fabsf(b->turn_cmd)<.20f &&
        fabsf(b->leg_cmd-.150f)<.010f && fabsf(b->leg_rate)<.005f;
    fast_step=step_response && b->approach_speed>1.f;
    /* Lift only on a steep edge with enough approach speed. Maintain
       support until the chassis moves over the wheel. At higher speed,
       return to traction sooner to preserve hip travel. */
    lift=b->curb==CURB_LIFT;
    hold=b->curb==CURB_ROLLING ? 39U : 6U;
    if (lift) {
        boost=assist_fraction((.50f-b->approach_speed)/.06f);
        hold=IMPACT_LIFT_TICKS-(unsigned)(4.f*assist_fraction((b->approach_speed-.50f)/.07f));
    }
    preload=b->curb && b->impact>IMPACT_TICKS-hold;
    climb=b->curb && !preload && b->impact>IMPACT_TICKS-IMPACT_CLIMB_TICKS;
#endif
#ifdef FIXED_R10
    fixed_odometry(b,s,r[0].mount+r[1].mount+2.f*a->pitch);
#ifdef FULL_DEMO
    if (b->jump.phase>=J_PUSH && b->jump.phase<=J_REACH) {
        /* Keep updating encoder history, but do not count free wheel
           rotation as translation. */
        b->jump.travel+=b->jump.entry*DT;
        b->path=b->jump.travel;
        b->speed=b->jump.entry;
    } else if (b->jump.phase==J_LAND && b->jump.ticks<30U && b->jump.air) {
        /* The pitch correction spins the free wheels. Restore encoder
           weight over 60 ms as the tires load during compression. */
        float w=b->jump.ticks/30.f;
        b->speed=b->jump.entry+w*(b->speed-b->jump.entry);
        b->jump.travel+=b->speed*DT;
        b->path=b->jump.travel+w*(b->path-b->jump.travel);
    }
#endif
#else
    b->path+=DT*b->speed;
#endif
    b->yaw+=DT*a->wz;
    if (guard) {
        if (!(fabsf(b->path)<PATH_LIMIT)) { why="PATH"; return 0; }
        if (!(fabsf(b->speed)<0.6f)) { why="SPEED"; return 0; }
        if (!(fabsf(b->yaw)<0.5f)) { why="YAW"; return 0; }
    }
#ifdef FULL_DEMO
    /* A tire can briefly stick on a ledge and roll back after capture.
       Release that false anchor once the chassis moves away under load. */
    if (b->blocked && b->curb && b->stop_anchor && b->motion_used &&
        (b->path-b->iref)*b->impact_dir<-.045f && b->speed*b->impact_dir<-.075f)
        b->stop_anchor=0;
    /* Neutral must eventually stop the moving target even when the
       velocity never crosses the normal speed capture threshold. */
    if (!b->motion_used || b->speed_cmd!=0.f || b->turn_cmd!=0.f ||
        b->stick_speed!=0.f || b->blocked || b->impact || b->drop_ticks ||
        fabsf(b->leg_rate)>.005f || fabsf(b->speed)>.28f ||
        fabsf(a->wy)>.55f || fabsf(a->wz)>.40f || fabsf(a->pitch)>.12f ||
        fabsf(a->roll)>.10f || fabsf(theta)>.12f)
        b->neutral_ticks=0;
    else if (b->neutral_ticks<350U) ++b->neutral_ticks;
    /* 240 ms of slow, upright neutral. Latch once, even with persistent
       bias or drag. Never chase the wheels after the latch. */
    if (b->neutral_ticks>=120U && !b->stop_anchor) {
        ++b->park_count;
        b->stop_anchor=1;
        b->iref=b->path;
        b->capture_ticks=0;
    }
    /* Once translation ends, capture position even if yaw is still
       settling. Never let a moving reference follow a slow rollback. */
    if (b->speed_cmd!=0.f) {
        b->stop_anchor=0;
        b->capture_ticks=0;
    } else if (b->motion_used && !b->stop_anchor) {
        /* Locking too early pulls the wheels back to a point before rest.
           Bound the wait if stick-slip prevents a clean zero reading. */
        if (b->blocked && b->curb && (b->impact || fabsf(theta)>.09f || fabsf(a->wy)>.15f ||
                           fabsf(a->wz)>.25f || fabsf(b->speed)>=MOTION_STOP_SPEED)) {
            /* The first zero can be a pinned tire, not a settled chassis.
               Forget slip before capturing the post-impact parking point. */
            b->iref+=.025f*(b->path-b->iref);
            b->capture_ticks=0;
        } else if (fabsf(b->speed)>=MOTION_STOP_SPEED) b->capture_ticks=0;
        else if (fabsf(b->speed)<MOTION_ANCHOR_SPEED || ++b->capture_ticks>=125U) {
            b->stop_anchor=1;
            b->iref=b->path;
            b->capture_ticks=0;
        }
    }
    if (b->speed_cmd!=0.f || b->turn_cmd!=0.f) {
        if (!b->motion_used) {
            b->stop_anchor=0;
            b->iref=b->path-limit(fixed_position(b),MOTION_PATH_ERROR);
            b->motion_used=1;
        }
        /* Bleed only the position error that would pull us back after
           braking. Keep the speed loop and continuous cruise intact. */
        if (fabsf(previous_speed)>fabsf(b->speed_cmd) &&
            (b->path-b->iref)*b->speed_cmd>0.f)
            b->iref+=0.009f*assist_fraction(1.f-fabsf(b->speed_cmd)/MOTION_BRAKE_FADE)
                *(b->path-b->iref);
        b->quiet_ticks=0;
    } else if (b->motion_used) {
        /* Let the old tracking error decay before re-anchoring. Avoid a
           discontinuous torque change on stick release at cruising speed. */
        if (!b->stop_anchor) b->iref+=0.006f*(b->path-b->iref);
        b->yawref+=0.006f*(b->yaw-b->yawref);
        /* The ordinary 250 ms settle test below can keep restarting in
           stick-slip. Hand back to the standing loop with a bounded error. */
        if (b->stop_anchor && b->neutral_ticks>=175U && fabsf(b->speed)<.24f &&
            fabsf(b->path-b->iref)<.11f && fabsf(a->wy)<.35f) {
            b->motion_used=0;
            b->yawref=b->yaw;
            b->trim=0.f;
        } else if (b->stop_anchor && fabsf(b->speed)<0.075f && fabsf(a->wz)<0.36f &&
            fabsf(a->wy)<0.20f && fabsf(a->pitch)<5.f*DEG &&
            fabsf(a->roll)<5.f*DEG && (fabsf(b->path-b->iref)<0.045f || b->neutral_ticks>=350U) &&
            fabsf(b->yaw-b->yawref)<0.09f) {
            if (++b->quiet_ticks>=125U) {
                b->motion_used=0;
                b->yawref=b->yaw;
                b->trim=0.f;
            }
        } else b->quiet_ticks=0;
    }
    /* Do not integrate the missing distance into a lunge after release. */
    if (arrest && b->speed_cmd*b->impact_dir>0.f) {
        b->speed_cmd*=.92f;
        b->iref+=.1f*(b->path-b->iref);
        if (fabsf(b->speed_cmd)<.01f && b->stick_speed*b->impact_dir>0.f)
            b->blocked=1;
    } else if (b->impact && b->impact<IMPACT_TICKS-(b->curb?IMPACT_CLIMB_TICKS:IMPACT_STALL_DELAY) &&
        b->speed*b->impact_dir<.15f && b->speed_cmd*b->impact_dir>0.f &&
        !(b->curb && theta*b->impact_dir<.16f && b->speed*b->impact_dir>.05f)) {
        b->iref+=.06f*(b->path-b->iref);
        b->speed_cmd*=.94f;
        if (b->speed_cmd*b->impact_dir<.01f && b->stick_speed*b->impact_dir>0.f)
            b->blocked=1;
    }
    /* Partial-stick cruise: once the wheels overtake the ramp, do not
       accelerate further to recover distance lost during the launch. */
    if (!b->impact && b->speed_cmd*b->stick_speed>0.f &&
        (b->speed-b->speed_cmd)*b->speed_cmd>0.f &&
        (b->path-b->iref)*b->speed_cmd<0.f) {
        float blend=assist_fraction((fabsf(b->speed_cmd)-.55f)/.20f)*
                    assist_fraction((1.50f-fabsf(b->stick_speed))/.50f);
        b->iref+=.003f*blend*(b->path-b->iref);
    }
    b->iref+=b->speed_cmd*DT;
    b->yawref+=b->turn_cmd*DT;
    if (b->motion_used) {
        if (fabsf(b->iref-b->path)>MOTION_PATH_ERROR)
            b->iref=b->path+limit(b->iref-b->path,MOTION_PATH_ERROR);
        if (!b->heading_ticks && fabsf(b->yawref-b->yaw)>MOTION_YAW_ERROR)
            b->yawref=b->yaw+limit(b->yawref-b->yaw,MOTION_YAW_ERROR);
    }
#endif
    speed_fb=b->speed;
#ifdef FIXED_R24
    /* R22/R23 showed low-speed wheel torque chattering; zero the LQR wheel
       speed feedback in a small window around zero without changing odometry
       or the physical speed used for limits. */
    if (fabsf(speed_fb)<0.015f) speed_fb=0.f;
#endif
    x[0]=theta; x[1]=rate;
#ifdef FULL_DEMO
    if (b->rise_hold && (b->motion_used || b->jump.phase ||
        fabsf(b->turn_cmd)>.01f || fabsf(b->leg_rate)>.001f))
        b->rise_hold=0;
    /* Small, attempt-local leg reference for the first stationary hold.
       The raw joint, safety checks and VMC geometry remain unmodified. */
    if (b->rise_bias!=0.f) {
        if (b->motion_used || b->jump.phase || fabsf(b->turn_cmd)>.01f ||
            fabsf(b->leg_rate)>.001f) b->fade_rise_bias=1;
        if (b->fade_rise_bias) b->rise_bias-=limit(b->rise_bias,.00020f);
        x[0]-=b->rise_bias;
    }
#endif
#ifdef FULL_DEMO
    /* Weight the velocity setpoint only; full speed feedback stays in x[3]. */
    x[3]=speed_fb-MOTION_VELOCITY_WEIGHT*b->speed_cmd;
#else
    x[3]=speed_fb;
#endif
#ifdef FIXED_R28
    /* Preserve R27 fast feedback. Fade in the extra slow-speed and
       position terms between 1.5 and 3 s, independent of CH6 arming. */
    b->settle+=DT/3.f;
    if (b->settle>1.f) b->settle=1.f;
    b->blend=b->settle>0.5f ? 2.f*(b->settle-0.5f) : 0.f;
#ifdef FIXED_R30
    /* Fade the local response out on a push or a large excursion. */
    b->crawl+=0.08f*(speed_fb-b->crawl);
    /* Fade out on a free-rolling drivetrain. Use a smoothed load
       magnitude, not the sign of a single noisy acceleration sample. */
    b->load_magnitude+=0.008f*(fabsf(b->load)-b->load_magnitude);
#ifdef FULL_DEMO
    if (!full_motion_active(b)) {
        /* Under FULL_DEMO the local window follows the current reference so
           the correction still works after stopping away from the origin. */
        b->near_origin=b->blend*assist_fraction((b->load_magnitude-0.022f)/0.030f)
            *assist_fraction((0.052f-fabsf(b->path-b->iref))/0.040f)
            *assist_fraction((0.12f-fabsf(speed_fb-b->speed_cmd))/0.07f);
        x[3]+=b->blend*limit((1.f+1.20f*b->near_origin)*b->crawl,0.06f);
#ifdef FIXED_R39
        b->early_speed=(assist_fraction((b->settle-0.10f)/0.30f)-b->blend)
            *assist_fraction(((b->path-b->iref)*b->crawl)/0.001f)*limit(b->crawl,0.060f);
        x[3]+=b->early_speed;
#endif
    } else {
        /* No stationary wheel synchronization during an intentional turn. */
        b->near_origin=0.f;
    }
#else
    b->near_origin=b->blend*assist_fraction((b->load_magnitude-0.022f)/0.030f)
        *assist_fraction((0.052f-fabsf(b->path))/0.040f)
        *assist_fraction((0.12f-fabsf(b->speed))/0.07f);
    x[3]+=b->blend*limit((1.f+1.20f*b->near_origin)*b->crawl,0.06f);
#endif
#else
    b->crawl+=0.06f*(speed_fb-b->crawl);
#ifdef FIXED_R29
    /* Twice the extra slope close to rest, same +/-0.06 m/s ceiling. */
    x[3]+=b->blend*limit(b->crawl,0.06f);
#else
    x[3]+=0.5f*b->blend*limit(b->crawl,0.12f);
#endif
#endif
#endif
#ifdef FIXED_NO_RUN_ENVELOPE
#ifdef FIXED_R28
#ifdef FULL_DEMO
    if (!full_motion_active(b)) {
        /* R41 standstill station-keeping: blend/near_origin/trim. */
        x[2]=limit(fixed_position(b),FIXED_POSITION_LIMIT);
    } else {
        /* Keep physical load and friction compensation while driving. */
        b->trim=0.f;
        x[2]=limit(b->path-b->iref,MOTION_PATH_ERROR);
    }
#else
    x[2]=limit(fixed_position(b),FIXED_POSITION_LIMIT);
#endif
#elif defined(FIXED_R10)
#ifdef FULL_DEMO
    x[2]=limit(b->path-b->iref+b->trim,0.40f);
#else
    x[2]=limit(b->path+b->trim,0.40f);
#endif
#else
#ifdef FULL_DEMO
    x[2]=limit(b->path-b->iref,MOTION_PATH_ERROR);
#else
    x[2]=limit(b->path,0.40f);
#endif
#endif
#else
#ifdef FULL_DEMO
    x[2]=b->path-b->iref;
#else
    x[2]=b->path;
#endif
#endif
#ifdef FULL_DEMO
    /* After a rise, restore position and damping gains while the
       ordinary stationary controller blends in. Both share the same
       position cap. Pilot input cancels the extra terms above. */
    if (b->rise_hold) {
        float capture=1.f-b->blend;
        x[2]=limit(x[2]+capture*1.30f*(b->path-b->iref+b->trim),FIXED_POSITION_LIMIT);
        x[3]+=capture*limit(.95f*b->crawl,.20f);
        if (capture<=0.f) b->rise_hold=0;
    }
    /* Free-spinning wheels misreport travel. Keep full attitude feedback
       and reduce the influence of wheel odometry until landing settles. */
    if (landing_active(b)) {
        x[2]*=.50f;
        x[3]*=.70f;
    }
#endif
#ifdef FULL_DEMO
    /* During a pivot, accumulated travel rotates with the chassis.
       Fade its pull and keep the velocity and attitude feedback. */
    if (fabsf(b->turn_cmd)>MOTION_TURN_ROLLING && fabsf(b->speed_cmd)<.15f)
        x[2]*=1.f-limit((fabsf(b->turn_cmd)-MOTION_TURN_ROLLING)/1.5f,1.f);
#endif
    x[4]=-a->pitch; x[5]=-a->wy;
#ifdef FULL_DEMO
    /* During a push let the axle catch the chassis before pulling back
       to the original parking point. Do not move the reference. At speed
       require an overrun, so a blocked wheel still uses impact detection. */
    if (b->catch_ticks) --b->catch_ticks;
    if (starting || b->jump.phase || b->impact || b->drop_ticks || b->blocked ||
        fabsf(b->leg_cmd-.150f)>=.010f || fabsf(b->leg_rate)>=.005f ||
        fabsf(b->turn_cmd)>=.05f || fabsf(b->speed_cmd)>=1.20f ||
        (b->motion_used && fabsf(b->stick_speed-b->speed_cmd)>.08f))
        b->catch_ticks=0;
    else if ((!b->motion_used || (b->speed_cmd*b->speed>0.f &&
             fabsf(b->speed)>fabsf(b->speed_cmd)+.14f)) &&
             (fabsf(theta)>.055f || fabsf(rate)>1.0f || fabsf(a->pitch)>.08f) &&
             (fabsf(b->speed-b->speed_cmd)>.14f || fabsf(rate)>1.8f)) {
        if (!b->catch_ticks) ++b->catch_count;
        b->catch_ticks=180U;
    }
    if (b->catch_ticks) {
        /* Full relief for 60 ms, then fade back over 300 ms. */
        x[2]*=1.f-.50f*assist_fraction(b->catch_ticks/150.f);
    }
    /* Recover leg swing relative to the chassis after abrupt wheel arrest. */
    if (b->impact && b->motion_used)
        x[4]+=limit((b->curb?.55f:(b->slow_hit?.65f:.40f))*(theta-a->pitch),.16f);
#endif
    for (i=0;i<12;i++) {
        const float *g=gain[i];
        u[i/6]-=(((g[0]*l+g[1])*l+g[2])*l+g[3])*x[i%6];
    }
    u[0]*=LQR_SCALE;
    u[1]*=LQR_SCALE;
#ifdef FIXED_R10
    u[0]+=fixed_load(b,omega,l,rate);
#endif
#ifdef FULL_DEMO
    /* When the axle cannot translate, wheel odometry mostly measures slip.
       Arrest leg swing with angle/rate feedback and keep pitch damping. */
    if (arrest) {
        u[0]=9.f*theta+rate-.4f*b->speed;
        u[1]=-2.8f*theta-.21f*rate+8.f*a->pitch+.52f*a->wy;
    }
#endif
    roll=275*a->roll+5.5f*a->wx;
#ifdef FULL_DEMO
    /* At low speed allow the full climb interval before correcting
       nose-down pitch. Keep speed demand unchanged. Fade over 80 ms. */
    if (step_response && !b->blocked) {
        unsigned delay=fast_step ? 25U : IMPACT_CLIMB_TICKS;
        float fade=assist_fraction((float)b->impact/40.f);
        if (fast_step) u[1]+=fade*limit(.85f*a->wy,.90f);
        if (b->impact<IMPACT_TICKS-delay && a->pitch>.012f && !preload &&
            /* On a slow climb, give heading control priority when a tire
               hangs up and the two sides begin to diverge. */
            (fast_step || (fabsf(r[0].l-r[1].l)<.0035f &&
                           fabsf(b->yaw-b->yawref)<.10f))) {
            float tilt=limit(a->pitch-.012f,.16f);
            u[1]+=fade*limit((fast_step ? 4.f : 2.f)*tilt+.30f*fmaxf(a->wy,0.f),fast_step ? 0.85f : .60f);
        }
    }
    /* Rate-dependent return damping: blend, rather than switch, at the
       approach/return boundary. Preserve the normal 15 N force bound. */
    if (!starting && !b->impact && !b->drop_ticks &&
        fabsf(b->leg_cmd-.150f)<.010f && fabsf(b->leg_rate)<.005f &&
        fabsf(b->speed_cmd)<1.2f && fabsf(b->turn_cmd)<.05f && a->roll*a->wx<0.f) {
        float w=assist_fraction((fabsf(a->wx)-.25f)/.35f);
        roll+=(w*(120.f*a->roll+15.f*a->wx-roll));
    }
#endif
#ifdef FULL_DEMO
    /* Share vertical load according to actual lateral acceleration.
       Leave the R41 standing law and total roll force limit unchanged. */
    if (b->motion_used)
        roll+=limit(MOTION_ROLL_FEEDFORWARD*b->speed*a->wz,7.5f);
#endif
    roll=limit(roll,15);
#ifdef FULL_DEMO
    yaw=limit(-MOTION_YAW_GAIN*limit(b->yaw-b->yawref,MOTION_YAW_ERROR)
              -MOTION_YAW_DAMP*(a->wz-b->turn_cmd),MOTION_YAW_LIMIT);
#else
    yaw=limit(-0.40f*b->yaw-0.115f*a->wz,0.36f);
#endif
    for (i=0;i<2;i++) {
        n=3*i; side=i?-1.0f:1.0f;
#ifdef FULL_DEMO
        force=(3.15f/2+0.35f*0.14f)*(4.95f/5.09f)*9.81f
              +850*(b->leg_cmd-r[i].l)+38*(b->leg_rate-r[i].dl)-side*roll;
#else
        force=(3.15f/2+0.35f*0.14f)*(4.95f/5.09f)*9.81f
              +850*(0.120f-r[i].l)-38*r[i].dl-side*roll;
#endif
#ifdef FULL_DEMO
        if (preload) force=(lift ? 22.f+3.f*boost : 16.f)-6.f*r[i].dl;
        else if (climb) {
            force+=side*(lift ? 7.f : 3.f)*b->drive;
            /* Unload the tires as they rise. The mirrored carriers and
               yaw error otherwise let one tire crest before the other. */
            if (lift && b->impact>IMPACT_TICKS-IMPACT_UNLOAD_TICKS)
                force+=-5.f+side*(6.f*a->wz+5.f*b->drive);
        }
        else if (b->slow_hit && b->impact>IMPACT_TICKS-IMPACT_RELIEF_TICKS)
            force=12.f;
        /* Opposite lower links carry the hubs. Offset the opposite axial
           reactions using the local mount slope near 150 mm (rad/m). */
        if (arrest && impact_drive(b)) force+=3.5f*side*limit(u[0],2.87f);
        /* Allow early leg compression for 140 ms, then restore full
           damping. Keep the support force within its existing bounds. */
        if (fast_step && b->impact>IMPACT_TICKS-70U) force+=36.f*limit(r[i].dl,.6f);
#endif
        force=limit(force,45);
        if (force<0) force=0;
#ifdef FULL_DEMO
        if (b->drop_ticks>DROP_COOLDOWN) force=drop_force(b,&r[i],i,roll);
#endif
        hp=u[1]-12*(b->tilt[i]-theta)-0.48f*(r[i].db+a->wy-rate);
#ifdef FULL_DEMO
        if (edge_drive(b) && b->drop_ticks>DIAGONAL_TICKS-115U)
            hp-=16.f*(b->tilt[i]-theta)+.28f*(r[i].db+a->wy-rate);
#endif
#ifdef FULL_DEMO
        if (b->jump.phase) {
            unsigned phase=b->jump.phase;
            /* Full stall demand, then taper as back EMF rises.
               The independent pulse window and MIT cap apply below. */
            if (phase==J_PUSH) {
                /* Build the pulse over five control samples. */
                float ramp=fminf(1.f,.22f*b->jump.ticks);
                /* A large static leg sweep has less remaining extension
                   on one branch. Avoid storing a large impulse in the drive. */
                if (b->jump.vertical && b->jump.start>.113f)
                    ramp*=1.f-.22f*assist_fraction((b->jump.start-.113f)/.002f);
                force=16.f+ramp*(fmaxf(100.f,330.f-105.f*r[i].dl)-16.f)-side*roll;
            }
            else if (phase==J_TUCK || phase==J_REACH)
                force=limit(1050.f*(jt-r[i].l)+42.f*(jv-r[i].dl)
                            +(phase==J_REACH ? 16.f:0.f)-side*roll,85.f);
            else force=limit(16.f+1050.f*(jt-r[i].l)+42.f*(jv-r[i].dl)-side*roll,85.f);
            /* A delayed but fast extension can rebound into the folded
               stop. Leave more stroke and ease the tuck in that case. */
            if (phase==J_TUCK && b->jump.push>=12U && (b->jump.launch>2.5f ||
                (b->jump.push==12U && b->jump.launch>1.75f))) {
                force=limit(850.f*(fmaxf(.122f,jt)-r[i].l)-36.f*r[i].dl-side*roll,85.f);
            }
            if (phase==J_TUCK && r[i].l<.152f && r[i].dl<-.8f)
                force+=fmaxf(0.f,b->jump.launch-2.2f)*22.f;
            /* Dampen pitch as the legs re-centre during compression. */
            if (phase==J_LAND && b->jump.ticks<100U)
                hp+=.25f*a->wy-5.0f*r[i].angle-.08f*r[i].db;
            if (phase>=J_PUSH && phase<=J_REACH) {
                float pitch=a->pitch-b->jump.axis;
                hp=-3.5f*b->tilt[i]-.42f*(r[i].db+a->wy)+8.f*a->pitch+.8f*a->wy;
                if (phase==J_PUSH) {
                    /* Reserve room for pitch correction on both branches. */
                    float spare;
                    hp+=14.f*pitch+.45f*a->wy;
                    spare=fminf((JUMP_PEAK+r[i].ba*hp)/fmaxf(.001f,-r[i].la),
                                (JUMP_PEAK-r[i].be*hp)/fmaxf(.001f,r[i].le));
                    force=fmaxf(0.f,fminf(force,spare));
                }
            }
        }
#endif
        out[n]=r[i].la*force+r[i].ba*hp;
        out[n+1]=r[i].le*force+r[i].be*hp;
#ifdef FULL_DEMO
        if (diagonal_active(b)) {
            /* With one hip already at rated torque, reduce load on the
               opposite linkage before compression reaches the outer stop.
               Predict 20 ms ahead. The measured 27.5..83.5 deg guard and
               the final motor limits remain independent. */
            float qa=s->pos[n]+.020f*s->vel[n];
            float qe=-s->pos[n+1]-.020f*s->vel[n+1];
            if (qe>81.f*DEG && qe>qa)
                out[n]+=30.f*(qe-81.f*DEG);
            else if (qa>81.f*DEG)
                out[n+1]-=30.f*(qa-81.f*DEG);
        }
#endif
        out[n+2]=u[0]-side*yaw;
#ifdef FULL_DEMO
        if (b->jump.phase>=J_PUSH && b->jump.phase<=J_REACH) {
            /* Match free wheel speed to approach speed. Counter launch
               pitch from an off-centre axle and compensate running drag. */
            float err=b->jump.entry-.068f*(s->vel[n+2]+r[i].housing+a->wy);
            float ff=fabsf(b->jump.speed)>.10f ? b->jump.ff:0.f;
            if (b->jump.phase==J_PUSH) ff+=5.f*r[i].angle;
            /* Keep the launch law. Once thrust ends, use the wheel
               reaction torque for pitch while retaining speed matching. */
            if (b->jump.phase!=J_PUSH)
                ff+=limit(.50f*a->wy+8.f*a->pitch,.45f);
            out[n+2]=limit(ff+.55f*a->wy+9.f*a->pitch+.17f*err,
                           b->jump.phase==J_PUSH ? .54f : WHEEL_CAP);
        }
        /* Correct free-running tire speed toward entry speed. */
        if (b->flight_ticks && !b->diagonal && b->vertical_g<.55f && r[i].dl>-.4f) {
            float err=b->entry_speed-.068f*(s->vel[n+2]+r[i].housing+a->wy);
            out[n+2]=0.70f*out[n+2]+limit(0.45f*err,0.32f);
        }
        if (edge_drive(b)) {
            /* Advance the trailing tire for 32 ms. Then match the two
               speeds before contact, damping the common leg swing. */
            unsigned age=DIAGONAL_TICKS-b->drop_ticks;
            float split=.068f*(s->vel[n+2]+r[i].housing+a->wy-.5f*omega);
            float diff=age<16U ? b->steer_split : 0.f;
            out[n+2]=.6f*(b->entry_speed-.034f*omega)
                    +(age<105U ? 8.f*theta+.4f*rate : 0.f)
                    +limit(2.f*((i==b->leading_leg?-diff:diff)-split),2.8f);
        }
        if (impact_drive(b) && !arrest) {
            float damping=b->slow_hit && b->impact>IMPACT_TICKS-(b->curb?90U:40U) ? 2.5f:1.2f;
            out[n+2]+=damping*(b->speed_cmd-b->speed);
            if (preload) {
                float push=b->curb==CURB_ROLLING ? .2f : .4f;
                if (lift) push=.2f-.1f*boost;
                out[n+2]=push*b->impact_dir-b->speed;
            } else if (b->curb) {
                float split=.068f*(s->vel[n+2]+r[i].housing+a->wy-.5f*omega);
                float slip_gain=b->curb==CURB_ROLLING ? 1.f : .6f;
                float angle_gain=b->curb==CURB_ROLLING ? 2.f : 1.5f;
                /* A slipping tire is a poor heading reference. Rely more
                   on the gyro until both wheels regain traction. */
                if (lift) { slip_gain=.3f; angle_gain=3.f; }
                out[n+2]-=limit(slip_gain*split,1.2f);
                if (lift) out[n+2]+=side*limit(.5f*(a->wz-b->turn_cmd),1.2f);
                if (climb) out[n+2]+=angle_gain*theta+.3f*rate;
            }
        }
#endif
    }
    /* R21 candidate: when an external disturbance pushes a moving joint
       toward a mechanical stop, use a bounded restoring term before the
       normal caps. Also predict joint travel on fast frontal steps at
       nominal height. Exclude wall arrest and landing schedules. */
#ifdef FULL_DEMO
    if (!starting && !b->jump.phase && (!b->impact || fast_step) && !b->drop_ticks &&
        fabsf(b->leg_cmd-.150f)<.010f && fabsf(b->leg_rate)<.005f &&
        (fast_step || fabsf(b->speed_cmd)<1.20f) && fabsf(b->turn_cmd)<.05f &&
        (fabsf(b->speed-b->speed_cmd)>.12f || fabsf(a->wx)>.40f ||
         fabsf(a->wy)>.40f || fabsf(theta)>.12f)) {
        for (i=0;i<N;i++) {
            float sign,q,dq,predict;
            if (i%3==2) continue;
            sign=s->pos[i]>=0.f?1.f:-1.f;
            q=sign*s->pos[i]; dq=sign*s->vel[i];
            /* Blend the R22 increment during normal braking. Keep full
               predictive protection during a fast frontal step. */
            float p21=q+.040f*dq, t21=0.f, t22=0.f, w=1.f;
            predict=q+.060f*dq;
            if (dq>0.f && p21>78.f*DEG)
                t21=-sign*limit(16.f*(p21-78.f*DEG),.65f);
            else if (dq<0.f && p21<33.f*DEG)
                t21=sign*limit(16.f*(33.f*DEG-p21),.65f);
            if (dq>0.f && predict>76.f*DEG)
                t22=-sign*limit(22.f*(predict-76.f*DEG),1.00f);
            else if (dq<0.f && predict<35.f*DEG)
                t22=sign*limit(22.f*(35.f*DEG-predict),1.00f);
            if (!fast_step && b->motion_used && fabsf(b->stick_speed)<.03f)
                w=assist_fraction((1.20f-fabsf(b->speed))/.40f);
            out[i]+=t21+w*(t22-t21);
        }
    }
#endif

    for (i=0;i<N;i++) {
        cap=(i%3==2)?WHEEL_CAP:JOINT_CAP;
#ifdef FULL_DEMO
        if (i%3!=2 && b->jump.phase)
            cap=b->jump.phase==J_PUSH ? JUMP_PEAK : LANDING_JOINT_CAP;
        else if (i%3!=2 && drop_joint_boost(b))
            cap=(b->stair_load & (1U<<(i/3))) && out[i]*s->vel[i]<0.f ? STAIR_JOINT_CAP : LANDING_JOINT_CAP;
#endif
        if (guard && !(fabsf(out[i])<20)) { why="TORQUE"; return 0; }
#ifdef FULL_DEMO
        /* During recovery the final wheel bound is the MIT driver range. */
        if (i%3==2 && wheel_recovery(b)) {
            if (b->catch_ticks) out[i]=limit(out[i],PUSH_WHEEL_CAP);
            continue;
        }
#endif
        out[i]=limit(out[i],cap);
    }
    return 1;
}

