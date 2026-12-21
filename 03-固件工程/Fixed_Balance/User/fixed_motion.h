#ifndef FIXED_MOTION_H
#define FIXED_MOTION_H
#include "stand.h"
#include <math.h>

#ifdef FIXED_R19
/* R19: R18 showed the R10/R11 feed-forward and trim are beneficial; raise
   their ceilings slightly now that the left wheel no longer stalls. */
#define FIXED_LOAD_LIMIT 0.12f
#define FIXED_COMP_LIMIT 0.09f
#define FIXED_TRIM_LIMIT 0.15f
#else
#define FIXED_LOAD_LIMIT 0.08f
#define FIXED_COMP_LIMIT 0.06f
#define FIXED_TRIM_LIMIT 0.10f
#endif

/* Hub rotor positions wrap at +/-PMAX (12.5 rad). Divide the signed
   increment once by the mechanical GR. Include the lower links via their
   world angles instead of integrating gyro and hip speed quantization.
   At an encoder wrap or inconsistent jump, fall back to wheel velocity. */
static inline void fixed_odometry(Balance *b,const Sample *s,float mount)
{
    float delta=mount-b->prev_mount;
    int i;
    b->prev_mount=mount;
    for (i=0;i<2;i++) {
        int n=3*i+2;
        float err=s->pos[n]-b->prev_hub[i];
#ifdef FIXED_R12
        if (err>12.5f) err-=25.f;
        if (err< -12.5f) err+=25.f;
        err/=HUB_MECH_GR;
#endif
        err-=DT*s->vel[n];
        delta+=DT*s->vel[n];
        if (fabsf(err)<0.002f) delta+=err;
        b->prev_hub[i]=s->pos[n];
    }
    b->path+=b->initialized?0.034f*delta:DT*b->speed;
}

/* Near upright, wheel torque per side is dP/dt plus resistance.
   P = (M/2 + Iwheel/R^2)*R*v + (Mbody/2 + Mleg/2)*R*L*theta_dot.
   Nominal model: M=4.95 kg, R=.068 m, spinning mass=.564 kg.
   Use raw synchronized velocity here, not the delayed LQR speed filter.
   Residual also includes model error and external forces. Limit its effect. */
static inline float fixed_load(Balance *b,float omega,float l,float rate)
{
    float momentum=0.1875f*0.034f*omega+0.109f*l*rate;
    b->rate=rate;
    if (b->initialized) {
        float residual=b->drive-(momentum-b->momentum)/DT;
#ifdef FIXED_R11
        b->load+=0.055f*(residual-b->load); /* about 36 ms */
#else
        b->load+=0.04f*(residual-b->load);
#endif
        if (b->load>FIXED_LOAD_LIMIT) b->load=FIXED_LOAD_LIMIT;
        if (b->load< -FIXED_LOAD_LIMIT) b->load=-FIXED_LOAD_LIMIT;
    }
    b->initialized=1;
    b->momentum=momentum;
#ifdef FIXED_R30
    /* Reduce load feedback only during fine corrections. */
#ifdef FIXED_R34
    /* Limit common load feedback while both hubs are nearly stationary.
       Interpolate on filtered chassis speed, not either noisy encoder.
       At full near_origin: 0.35 at rest to 0.63 at 25 mm/s and above.
       Outside the local region the original 0.95 still applies. */
    {
        float moving=fabsf(b->crawl)/0.025f;
        if (moving>1.f) moving=1.f;
        b->compensation=(0.95f-(0.60f-0.28f*moving)*b->near_origin)*b->load;
    }
#elif defined(FIXED_R32)
    /* At full near_origin, reduce common load feedback from 70% to 57%.
       Leave the observer, startup and off-centre recovery unchanged. */
    b->compensation=(0.95f-0.38f*b->near_origin)*b->load;
#else
    b->compensation=(0.95f-0.25f*b->near_origin)*b->load;
#endif
#elif defined(FIXED_R11)
    b->compensation=0.95f*b->load;
#else
    b->compensation=0.90f*b->load;
#endif
    if (b->compensation>FIXED_COMP_LIMIT) b->compensation=FIXED_COMP_LIMIT;
    if (b->compensation< -FIXED_COMP_LIMIT) b->compensation=-FIXED_COMP_LIMIT;
#ifdef FIXED_R18
    /* R18 A/B: left bias stays, but disable the R10/R11 load feed-forward. */
    b->compensation=0.f;
#endif
    return b->compensation;
}

#ifdef FIXED_R28
/* This limit is on the weighted LQR input, not on travel or torque. */
#define FIXED_POSITION_LIMIT 0.45f
static inline float fixed_position(const Balance *b)
{
    float demand=(1.f+1.30f*b->blend)*(b->path+b->trim);
#ifdef FIXED_R30
    /* Apply the extra slope to displacement only. Do not multiply
       the learned offset, or turning this term on would move the target. */
    float local=b->path;
    if (local>0.012f) local=0.012f;
    if (local< -0.012f) local=-0.012f;
    demand+=1.60f*b->near_origin*local;
#endif
    return demand;
}
#endif

/* Called only after successful transmission, with the ramp and per-wheel
   caps included. Never learn an offset during recovery or saturation. */
static inline void fixed_sent(Balance *b,const float out[N],float ramp,int clipped)
{
    float common=0.5f*ramp*(out[LW]+out[RW]);
    b->drive+=0.18f*(common-b->drive); /* approximate 4 ms delay + 6 ms lag */
#ifndef FIXED_R18
    if (!clipped && ramp>=1.f && fabsf(out[LW])<WHEEL_CAP && fabsf(out[RW])<WHEEL_CAP &&
#ifdef FIXED_R28
        fabsf(b->speed)<0.15f) {
        float demand=fixed_position(b);
        float error=b->path;
        /* Large offsets used to freeze trim permanently. Bound its
           rate to 16 mm/s. At saturation only allow unwinding. */
        if (fabsf(demand)>=FIXED_POSITION_LIMIT && demand*error>=0.f) return;
        if (error>0.08f) error=0.08f;
        if (error< -0.08f) error=-0.08f;
        b->trim+=0.20f*DT*error;
#else
        fabsf(b->path)<0.15f && fabsf(b->speed)<0.15f) {
        b->trim+=0.25f*DT*b->path;
#endif
        if (b->trim>FIXED_TRIM_LIMIT) b->trim=FIXED_TRIM_LIMIT;
        if (b->trim< -FIXED_TRIM_LIMIT) b->trim=-FIXED_TRIM_LIMIT;
    }
#endif
}
#ifdef FIXED_R27
/* R22 could add 0.24 + 0.12 Nm as soon as a 20 mNm threshold
   was crossed. Shape the friction correction separately from the LQR. */
static inline float assist_fraction(float x)
{
    if (x<0.f) return 0.f;
    if (x>1.f) return 1.f;
    return x;
}

static inline void fixed_assist(Balance *b,const Sample *s,float out[N])
{
    float slow[2],dir[2],base[2],want[2];
    int i;
#ifdef FIXED_R38
    /* 2 ms tick, ~39 ms time constant. Update once for both wheels. */
    b->pitch_trend+=0.05f*(s->imu.wy-b->pitch_trend);
#endif
    for (i=0;i<2;i++) {
        int w=3*i+2;
        b->request[i]+=0.18f*(out[w]-b->request[i]);
        b->slow_speed[i]+=0.25f*(fabsf(s->vel[w])-b->slow_speed[i]);
        slow[i]=assist_fraction((0.45f-b->slow_speed[i])/0.33f);
        dir[i]=b->request[i]>=0.f ? 1.f : -1.f;
        base[i]=fabsf(b->request[i]);
        want[i]=0.f;
    }
    /* Use the unassisted request for every threshold. The directional
       correction cannot trigger a second boost by itself. */
    want[0]=(dir[0]>0.f?R13_LEFT_BIAS:-R13_LEFT_BWD_BIAS)
        *assist_fraction(1.f-b->slow_speed[0]/R13_LEFT_BIAS_SPEED)
        *assist_fraction((base[0]-0.012f)/0.065f);
    for (i=0;i<2;i++) {
        int w=3*i+2, o=1-i;
        float pair=slow[o]*R22_BOTH_BOOST*assist_fraction((base[i]-0.035f)/0.065f);
        float single=0.f,delta,target;
        if (dir[i]==dir[o])
            single=R20_STALL_BOOST*assist_fraction((b->slow_speed[o]-0.45f)/0.55f)
                *assist_fraction((base[i]-0.055f)/0.095f)
                *assist_fraction((base[o]-0.04f)/0.055f);
#ifdef FIXED_R37
        /* Counterfactual one-tick increment, using this tick's same state. */
        {
            float old=dir[i]*(want[i]+slow[i]*(pair+single))-b->assist[i];
            if (old>0.030f) old=0.030f;
            if (old< -0.030f) old=-0.030f;
            b->pair_cut[i]=old;
        }
        /* Reduce the common target only in the rising part of the pair
           boost. The external slow[i] makes the factor symmetric. Both
           the 35 mNm onset and 100 mNm full boost remain unchanged. */
        if (dir[i]==dir[o]) {
            float hi=base[i]>base[o]?base[i]:base[o];
            float lo=base[i]<base[o]?base[i]:base[o];
            float weight=b->near_origin*assist_fraction((0.150f-hi)/0.050f);
            float rising=assist_fraction((lo-0.035f)/0.065f);
#ifdef FIXED_R38
            /* Fade out only the R37 reduction as pitch builds in the
               requested direction. Wheel motion still removes pair boost. */
            weight*=assist_fraction((0.030f-dir[i]*b->pitch_trend)/0.024f);
#endif
            pair-=slow[o]*weight*0.080f*rising*(1.f-rising);
        }
#endif
        target=dir[i]*(want[i]+slow[i]*(pair+single));
        delta=target-b->assist[i];
        if (delta>0.030f) delta=0.030f;
        if (delta< -0.030f) delta=-0.030f;
#ifdef FIXED_R37
        b->pair_cut[i]-=delta;
#endif
        b->assist[i]+=delta;
        /* Wash out steady wheel speed. Dampen rapid hub motion only,
           with a bounded correction and no delay in the LQR path. */
        {
            float dv=s->vel[w]-b->rolling[i];
            float damper=0.12f*dv;
            b->rolling[i]+=0.08f*dv;
            if (damper>0.12f) damper=0.12f;
            if (damper< -0.12f) damper=-0.12f;
#ifdef FIXED_R29
            /* During recovery rapid hub acceleration can be intentional.
               Keep the full R27 damper at rest and during start-up.
               Use chassis speed so a single hub rattling cannot turn
               off its own damping. Do not change physical torque caps. */
            damper*=1.f-0.90f*b->blend*assist_fraction((fabsf(b->speed)-0.07f)/0.13f);
#endif
#ifdef FIXED_R35
            b->trace_damping[i]=-damper; /* signed contribution */
#endif
            out[w]+=b->assist[i]-damper;
        }
    }
}

#ifdef FIXED_R31
/* Additional differential torque after breakaway assistance. Positive
   yaw means the right hub advances. Keep the R30 common command intact,
   including when either hub runs out of headroom. */
#ifdef FIXED_R32
#define SYNC_CAP 0.080f
#else
#define SYNC_CAP 0.070f
#endif
/* R33 isolates the assist split. Keep R32 common feedback and headroom. */
#if defined(FIXED_R32) && !defined(FIXED_R33)
#define SYNC_ASSIST_SHARE 0.380f
#else
#define SYNC_ASSIST_SHARE 0.270f
#endif
#ifdef FIXED_R36
/* A rolling wheel can receive part of the stationary wheel's assist
   through the R33 split. Return a bounded amount to the lagging side.
   Positive return value transfers torque from left to right. */
static inline float breakaway_transfer(const Balance *b)
{
    float dir=b->request[0]>=0.f ? 1.f : -1.f;
    float demand=dir*b->request[0],other=dir*b->request[1];
    float left,right;
    if (other<demand) demand=other;
    if (demand<=0.020f) return 0.f;
    left=assist_fraction((dir*b->rolling[0]-0.18f)/0.35f)
        *assist_fraction((0.30f-b->slow_speed[1])/0.18f);
    right=assist_fraction((dir*b->rolling[1]-0.18f)/0.35f)
        *assist_fraction((0.30f-b->slow_speed[0])/0.18f);
    /* Fade out if the wheel that is moving is already correcting yaw. */
    left*=assist_fraction((0.02f-dir*b->yaw)/0.020f);
    right*=assist_fraction((0.02f+dir*b->yaw)/0.020f);
    return 0.030f*dir*assist_fraction((demand-0.020f)/0.060f)*(left-right);
}
#endif
#ifdef FIXED_R42
/* At 500 Hz, remember a paired pause of at least 200 ms. Re-arm only
   after another pause. Stop as soon as both filtered speeds are up. */
#define LAUNCH_PAUSE_TICKS 100U
static inline void launch_window(Balance *b,const Sample *s)
{
    if (b->settle<1.f || b->near_origin<=0.f) {
        b->pause_ticks=b->launch_ticks=0;
        return;
    }
    if (b->launch_ticks) --b->launch_ticks;
    if (fabsf(s->vel[LW])<0.12f && fabsf(s->vel[RW])<0.12f) {
        if (b->pause_ticks<LAUNCH_PAUSE_TICKS) ++b->pause_ticks;
        if (b->pause_ticks==LAUNCH_PAUSE_TICKS) b->launch_ticks=0;
    } else {
        if (b->pause_ticks==LAUNCH_PAUSE_TICKS) b->launch_ticks=60U;
        b->pause_ticks=0;
    }
    if (b->slow_speed[0]>=0.30f && b->slow_speed[1]>=0.30f)
        b->launch_ticks=0;
}

/* R36's signed request already checks common demand, lagging hub,
   rolling direction and yaw. After the headroom clamp, only attenuate
   residual sync favouring the moving side. Never reverse that term. */
static inline float launch_relief(const Balance *b,float diff,float l,float r)
{
    float q=b->transfer_request, cut, dir=b->request[0]>=0.f?1.f:-1.f;
    if (!b->launch_ticks || diff*q>=0.f || dir*l<=0.f || dir*r<=0.f)
        return 0.f;
    cut=0.5f*fabsf(diff);
    if (cut>0.020f) cut=0.020f;
    return cut*(q/0.030f)*assist_fraction(b->launch_ticks/20.f);
}
#endif
static inline float fixed_sync(Balance *b,const Sample *s,float out[N])
{
    float left=R13_LEFT_FWD_CAP-fabsf(out[LW]);
    float right=R20_RIGHT_CAP-fabsf(out[RW]);
    float room=left<right?left:right;
    float diff;
#ifdef FIXED_R36
    float original;
    b->transfer_request=b->transfer=0.f;
#endif
#ifdef FIXED_R42
    launch_window(b,s);
#endif
    if (room<=0.f || b->near_origin<=0.f) return 0.f;
    if (room>SYNC_CAP) room=SYNC_CAP;
    /* Subtract twice SYNC_ASSIST_SHARE from the differential assist fraction
       at full weight, subject to headroom.
       Use the filtered hub speeds to avoid reacting to gear rattle. */
    diff=0.030f*(b->rolling[0]-b->rolling[1])-0.350f*b->yaw
        +SYNC_ASSIST_SHARE*(b->assist[0]-b->assist[1])-0.030f*s->imu.wz;
#ifdef FIXED_R36
    /* Record the effective change from R35 after both clamps and weighting.
       The overall cap still applies to the combined differential command. */
    original=diff;
    if (original>room) original=room;
    if (original< -room) original=-room;
    b->transfer_request=breakaway_transfer(b);
    diff+=b->transfer_request;
#endif
    if (diff>room) diff=room;
    if (diff< -room) diff=-room;
#ifdef FIXED_R42
    {
        float change=launch_relief(b,diff,out[LW],out[RW]);
        diff+=change;
        b->transfer_request+=change; /* log full R36 + R42 request */
    }
#endif
    diff*=b->near_origin;
#ifdef FIXED_R36
    b->transfer=diff-original*b->near_origin;
#endif
    out[LW]-=diff;
    out[RW]+=diff;
    return diff;
}
#endif
#endif
#endif
