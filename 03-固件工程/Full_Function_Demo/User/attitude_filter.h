#ifndef ATTITUDE_FILTER_H
#define ATTITUDE_FILTER_H
#include "stand.h"
#include <math.h>

/* Body rates are already bias corrected. Keep tilt from the previous tick. */
static inline void attitude_update(Attitude *v,const float a[3],float g2)
{
    float sr,cr,pitch=v->pitch,roll=v->roll;
    float pitch_gain=0.002f;
#ifdef FIXED_R11
    /* A short calibration can include nearly constant body motion. Estimate
       the residual Y bias from persistent gravity innovation. Both the rate
       feedback and attitude propagation must use the same corrected gyro. */
    float bias_gain=1.f;
    pitch_gain=2.f*DT;
    if (imu_diag.balancing) {
        pitch_gain=0.60f*DT;
        bias_gain=0.10f;
    }
    v->wy-=imu_diag.bias_delta;
#elif defined(FIXED_R10)
    /* Horizontal acceleration can look like tilt even with |a| near 1 g.
       During balance trust the gyro over a longer (4 s) time scale. */
    if (imu_diag.balancing) pitch_gain=0.0005f;
#endif
    sr=sinf(roll); cr=cosf(roll);
    roll+=DT*(v->wx+tanf(pitch)*(sr*v->wy+cr*v->wz));
    pitch+=DT*(cr*v->wy-sr*v->wz);
    /* Slow gravity correction near 1 g. Gyro supplies fast feedback. */
    if (fabsf(g2-1)<0.12f) {
        float error=atan2f(-a[0],sqrtf(a[1]*a[1]+a[2]*a[2]))-pitch;
#ifdef FIXED_R11
        /* Bound the contribution from chassis acceleration and shock.
           Freeze bias adaptation away from upright and during rapid rotation. */
        if (fabsf(pitch)<0.90f && fabsf(roll)<0.35f && fabsf(v->wy)<0.6f) {
            float innovation=error;
            if (innovation>0.12f) innovation=0.12f;
            if (innovation< -0.12f) innovation=-0.12f;
            imu_diag.bias_delta-=DT*bias_gain*innovation;
            if (imu_diag.bias_delta>0.04f) imu_diag.bias_delta=0.04f;
            if (imu_diag.bias_delta< -0.04f) imu_diag.bias_delta=-0.04f;
        }
#endif
        pitch+=pitch_gain*error;
        roll+=0.002f*(atan2f(a[1],a[2])-roll);
    }
    v->pitch=pitch; v->roll=roll;
}
#endif
