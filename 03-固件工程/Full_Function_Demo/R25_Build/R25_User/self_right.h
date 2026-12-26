#ifndef SELF_RIGHT_H
#define SELF_RIGHT_H

/* Private to stand.c. All times are 2 ms control ticks except wall-clock
   deadlines. A low switch qualifies a single attempt, never a high retry. */
typedef struct {
    unsigned low_ticks, ticks, upright, contact_ticks;
    uint32_t low_at;
    int direction, active, lifted;
    float rate, speed, initial[N];
} Righting;
static Righting rise;

static int sticks_centered(void)
{
    int i;
    for (i=1;i<=3;i++) {
        int delta=(int)rc_frame.ch[i]-MOTION_RAW_CENTER;
        if (delta < -MOTION_STICK_DEADBAND || delta>MOTION_STICK_DEADBAND) return 0;
    }
    return rc_ok;
}

/* During passive contact a hip can rest on the CAD stop. The ordinary
   27.5..83.5 degree balance envelope is still required for handoff. */
static int parked_side(void)
{
    const Attitude *a=&sample.imu;
    float pitch=fabsf(a->pitch);
    int i;
    if (!(pitch>26*DEG && pitch<65*DEG && fabsf(a->roll)<7*DEG &&
          fabsf(a->wx)<.22f && fabsf(a->wy)<.22f && fabsf(a->wz)<.22f &&
          sticks_centered())) return 0;
    /* A near-zero gyro alone cannot establish a valid gravity reference. */
    if (!(fabsf(imu_diag.acc[0]+sinf(a->pitch))<.09f &&
          fabsf(imu_diag.acc[1])<.16f &&
          fabsf(imu_diag.acc[2]-cosf(a->pitch))<.09f)) return 0;
    for (i=0;i<N;i++)
        if (!(fabsf(sample.vel[i])<(i%3==2 ? 2.f : .45f))) return 0;
    if (fabsf(sample.pos[LA]-sample.pos[RA])>12*DEG ||
        fabsf(sample.pos[LE]-sample.pos[RE])>12*DEG) return 0;
    return support_pair(&sample,.012f,1);
}

static int rise_edge(int motors, uint32_t now)
{
    int dir=motors ? parked_side() : 0;
    if (!dir || !rc_ok || dir!=rise.direction) rise.low_ticks=0;
    rise.direction=dir;
    if (arm_switch==RC_LOW && dir) {
        rise.low_at=now;
        if (rise.low_ticks<50U) ++rise.low_ticks;
    } else if (arm_switch==RC_HIGH) {
        int edge=dir && rise.low_ticks>=50U && now-rise.low_at<=400U;
        rise.low_ticks=0;
        return edge;
    } else if (now-rise.low_at>400U) rise.low_ticks=0;
    return 0;
}

static float rise_limit(float t,float cap)
{
    return t>cap ? cap : t< -cap ? -cap : t;
}

/* No position or speed target from the remote during righting. Use both
   axles' mean speed for pitch capture. Differential feedback opposes yaw. */
static const char *rise_control(uint32_t now)
{
    const Attitude *a=&sample.imu;
    int n,quiet=1;
    float mean=.5f*(sample.vel[LW]+sample.vel[RW]);
    float wheel, ramp, push;
    float lean=rise.direction*a->pitch;
    unsigned k=rise.ticks++;
    if (!sticks_centered()) return "RISE_STICK";
    if (now-started>=2600U || k>=1300U) return "RISE_TIMEOUT";
    if (!(lean> -24*DEG && lean<68*DEG && fabsf(a->roll)<14*DEG &&
          fabsf(a->wx)<6.f && fabsf(a->wy)<8.4f && fabsf(a->wz)<5.f))
        return "RISE_POSE";
    if (k<=200U && lean<22*DEG) return "RISE_MOVED";
    if (k>420U && lean>24*DEG) return "RISE_STALL";
    if (lean<20*DEG) rise.lifted=1;
    if (rise.lifted && support_pair(&sample,.005f,0)) return "RISE_FALL";
    /* Blend hips in for 50 ms and interpolate from the measured joints
       over 300 ms. Wait 400 ms before accelerating the wheels. */
    ramp=k<25U ? (k+1)*.04f : 1.f;
    push=k<=200U ? 0.f : k>=255U ? 1.f : (k-200U)/55.f;
    rise.rate+=.25f*(a->wy-rise.rate);
    rise.speed+=.20f*(mean+a->wy-rise.speed);
    wheel=3.4f*a->pitch+0.340f*rise.rate+0.066f*rise_limit(rise.speed,12.f);
    /* Capture drift as upright is approached. A small CoM offset and
       gearbox drag can otherwise keep both wheels rolling at handoff. */
    if (k>430U) wheel+=rise_limit((k-430U)/150.f,1.f)*.05f*rise_limit(rise.speed,5.f);
    for (n=0;n<N;n+=3) {
        int j;
        float w=sample.vel[n+2];
        if (!(fabsf(w)<34.f)) return "RISE_WHEEL";
        if (fabsf(w)>3.f) quiet=0;
        for (j=n;j<n+2;j++) {
            float sign=j==n ? 1.f : -1.f;
            float q=sign*sample.pos[j], dq=sign*sample.vel[j];
            float t, blend=k<150U ? k/150.f : 1.f;
            if (!k) rise.initial[j]=q;
            t=9.f*(rise.initial[j]+blend*(62*DEG-rise.initial[j])-q)-.21f*dq;
            if (!(q>25*DEG && q<86*DEG && fabsf(dq)<19.f)) return "RISE_HIP";
            if (k>=200U && !(q>27.5f*DEG && q<83.5f*DEG)) return "RISE_TRAVEL";
            if (k==200U && fabsf(q-62*DEG)>13*DEG) return "RISE_FOLD";
            if (fabsf(dq)>1.5f) quiet=0;
            torque[j]=sign*rise_limit(t,1.95f)*ramp;
        }
        /* Leave one MIT quantisation step inside the shaft-side bound. */
        torque[n+2]=rise_limit(push*(wheel+.018f*mean)-.018f*w,RISE_WHEEL_CAP-.01f)*ramp;
    }
    if (k>380U && quiet && fabsf(a->pitch)<5*DEG && fabsf(a->roll)<5*DEG &&
        fabsf(a->wy)<.45f && fabsf(a->wx)<.55f && fabsf(a->wz)<.55f)
        ++rise.upright;
    else rise.upright=0;
    return NULL;
}
#endif
