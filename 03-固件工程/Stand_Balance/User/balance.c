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

static int solve(Leg *r, const Sample *s, int n)
{
    const float u=0.090f, v=0.160f, e=0.0475f;
    float qa=s->pos[n], qe=s->pos[n+1], va=s->vel[n], ve=s->vel[n+1];
    float a,b,c,d,dx,dz,h,x,z,g,i,j,k,det,m,t,l;
    /* CAD stops 26.743..84.138 degrees away from vertical. Keep margin.
       qA=pi/2+qa and qE=pi/2+qe in the contact model. */
    if (!(qa>29*DEG && qa<82*DEG && qe< -29*DEG && qe> -82*DEG)) return 0;
    a=-u*sinf(qa); b=u*cosf(qa);
    c=-u*sinf(qe); d=u*cosf(qe);
    dx=2*e+c-a; dz=d-b;
    h=v*v/(dx*dx+dz*dz)-0.25f;
    if (!(h>0.001f)) return 0;
    h=sqrtf(h);
    x=(a+c)*0.5f-h*dz; z=(b+d)*0.5f+h*dx;
    l=sqrtf(x*x+z*z);
    if (!(l>0.098f && l<0.155f && z>0)) return 0;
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
        if (!solve(&r[i],s,n)) { why="LEGS"; return 0; }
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
        /* The running 98..155 mm geometry and speed envelope above already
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

/* starting checks the supported pose before enabling. Reject invalid values
 * with positive bounds, including NaN. Callers never transmit a failed step. */
int balance_step(Balance *b, const Sample *s, float out[N], int starting)
{
    const Attitude *a=&s->imu;
    Leg r[2];
    float l,theta,rate,omega,roll,yaw,force,hp,side,cap;
    float x[6], u[2]={0,0}, speed_fb;
    int i,n,guard=1;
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
    b->speed+=0.35f*(omega*0.034f-b->speed);
#ifdef FIXED_R10
    fixed_odometry(b,s,r[0].mount+r[1].mount+2.f*a->pitch);
#else
    b->path+=DT*b->speed;
#endif
    b->yaw+=DT*a->wz;
    if (guard) {
        if (!(fabsf(b->path)<PATH_LIMIT)) { why="PATH"; return 0; }
        if (!(fabsf(b->speed)<0.6f)) { why="SPEED"; return 0; }
        if (!(fabsf(b->yaw)<0.5f)) { why="YAW"; return 0; }
    }
    speed_fb=b->speed;
#ifdef FIXED_R24
    /* R22/R23 showed low-speed wheel torque chattering; zero the LQR wheel
       speed feedback in a small window around zero without changing odometry
       or the physical speed used for limits. */
    if (fabsf(speed_fb)<0.015f) speed_fb=0.f;
#endif
    x[0]=theta; x[1]=rate; x[3]=speed_fb;
#ifdef FIXED_R28
    /* Preserve R27 fast feedback. Fade in the extra slow-speed and
       position terms between 1.5 and 3 s, independent of CH6 arming. */
    b->settle+=DT/3.f;
    if (b->settle>1.f) b->settle=1.f;
    b->blend=b->settle>0.5f ? 2.f*(b->settle-0.5f) : 0.f;
#ifdef FIXED_R30
    /* Bias correction remains referenced to the starting point. Fade
       the local response out on a push or a large excursion. */
    b->crawl+=0.08f*(speed_fb-b->crawl);
    /* Fade out on a free-rolling drivetrain. Use a smoothed load
       magnitude, not the sign of a single noisy acceleration sample. */
    b->load_magnitude+=0.008f*(fabsf(b->load)-b->load_magnitude);
    b->near_origin=b->blend*assist_fraction((b->load_magnitude-0.022f)/0.030f)
        *assist_fraction((0.052f-fabsf(b->path))/0.040f)
        *assist_fraction((0.12f-fabsf(b->speed))/0.07f);
    x[3]+=b->blend*limit((1.f+1.20f*b->near_origin)*b->crawl,0.06f);
#ifdef FIXED_R39
    /* path*crawl is positive only for filtered motion away from home.
       Phase in only the speed term from 0.3 to 1.2 s. As R38
       takes over (1.5 to 3 s), keep their combined cap at 60 mm/s. */
    b->early_speed=(assist_fraction((b->settle-0.10f)/0.30f)-b->blend)
        *assist_fraction((b->path*b->crawl)/0.001f)*limit(b->crawl,0.060f);
    x[3]+=b->early_speed;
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
    x[2]=limit(fixed_position(b),FIXED_POSITION_LIMIT);
#elif defined(FIXED_R10)
    x[2]=limit(b->path+b->trim,0.40f);
#else
    x[2]=limit(b->path,0.40f);
#endif
#else
    x[2]=b->path;
#endif
    x[4]=-a->pitch; x[5]=-a->wy;
    for (i=0;i<12;i++) {
        const float *g=gain[i];
        u[i/6]-=(((g[0]*l+g[1])*l+g[2])*l+g[3])*x[i%6];
    }
    u[0]*=LQR_SCALE;
    u[1]*=LQR_SCALE;
#ifdef FIXED_R10
#ifdef FIXED_R35
    b->trace_lqr=u[0];
#endif
    u[0]+=fixed_load(b,omega,l,rate);
#endif
    roll=limit(275*a->roll+5.5f*a->wx,15);
    yaw=limit(-0.40f*b->yaw-0.115f*a->wz,0.36f);
#ifdef FIXED_R35
    b->trace_yaw=yaw;
#endif
    for (i=0;i<2;i++) {
        n=3*i; side=i?-1.0f:1.0f;
        force=(3.15f/2+0.35f*0.14f)*(4.95f/5.09f)*9.81f
              +850*(0.120f-r[i].l)-38*r[i].dl-side*roll;
        force=limit(force,45);
        if (force<0) force=0;
        hp=u[1]-12*(b->tilt[i]-theta)-0.48f*(r[i].db+a->wy-rate);
        out[n]=r[i].la*force+r[i].ba*hp;
        out[n+1]=r[i].le*force+r[i].be*hp;
        out[n+2]=u[0]-side*yaw;
    }
    for (i=0;i<N;i++) {
        cap=(i%3==2)?WHEEL_CAP:JOINT_CAP;
        if (guard && !(fabsf(out[i])<20)) { why="TORQUE"; return 0; }
        out[i]=limit(out[i],cap);
    }
    return 1;
}
