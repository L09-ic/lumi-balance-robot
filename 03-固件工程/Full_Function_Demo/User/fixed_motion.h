#ifndef FIXED_MOTION_H
#define FIXED_MOTION_H
#include "stand.h"
#include <math.h>

#ifdef FULL_DEMO
/* FULL_DEMO: true while the speed/turn command is inside the still window. */
static inline int full_motion_still(const Balance *b)
{
    return fabsf(b->speed_cmd)<=MOTION_STILL_SPEED &&
           fabsf(b->turn_cmd)<=MOTION_STILL_TURN;
}

/* Any motion command seen in this HOLD (latched), or one currently ramping.
 * R5 uses this only to keep the POSITION path on the live form:
 *   x[2]=clip(path-iref, 0.40) and trim=0 (no R28 2.3x/near_origin/trim),
 * so the car is not pulled back to an old reference.  R30's real-hardware
 * stabilisers (fixed_load, fixed_assist, and near_origin/crawl when still)
 * remain active: removing them in R4 made the robot flip immediately. */
static inline int full_motion_active(const Balance *b)
{
    return b->motion_used || !full_motion_still(b);
}
#endif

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
    b->compensation=(0.95f-0.25f*b->near_origin)*b->load;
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
#ifdef FULL_DEMO
    float error=b->path-b->iref;
#else
    float error=b->path;
#endif
    float demand=(1.f+1.30f*b->blend)*(error+b->trim);
#ifdef FIXED_R30
    /* Apply the extra slope to displacement only. Do not multiply
       the learned offset, or turning this term on would move the target. */
    float local=error;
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
#ifdef FULL_DEMO
        !full_motion_active(b) &&
#endif
#ifdef FIXED_R28
        fabsf(b->speed)<0.15f) {
        float demand=fixed_position(b);
#ifdef FULL_DEMO
        float error=b->path-b->iref;
#else
        float error=b->path;
#endif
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
        target=dir[i]*(want[i]+slow[i]*(pair+single));
        delta=target-b->assist[i];
        if (delta>0.030f) delta=0.030f;
        if (delta< -0.030f) delta=-0.030f;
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
            out[w]+=b->assist[i]-damper;
        }
    }
}
#endif
#endif
