#ifndef ATTITUDE_FILTER_H
#define ATTITUDE_FILTER_H
#include "stand.h"
#include <math.h>

/* A short unload or landing during travel invalidates gravity, not
   a fresh gyro. Only bridge transient specific-force faults during motion.
   The caller still rejects stale data, bad axes/configuration and SPI faults. */
static inline ImuFault attitude_accel_check(float g2,float az,float pitch,float roll)
{
    ImuFault fault=(g2<0.16f || g2>6.25f) ? IMU_GRAVITY :
                   (az<0.2f ? IMU_AXIS : IMU_OK);
#ifdef FULL_DEMO
    /* Rapid hip motion briefly invalidates specific force. Integrate fresh
       gyro samples across at most 40 ms of invalid force, 70 ms on the rear fold, or 110 ms near
       upright. SPI, stale samples and IDs still fail. */
    /* During squat, bridge one isolated positive Z spike only. A second
       invalid sample, inverted axis, bad gyro or SPI fault still trips.
       A bridged sample disqualifies the entire launch dwell. */
    if (imu_diag.squatting && fault!=IMU_OK) {
        if (imu_diag.gyro_only || !(az>2.4f && g2<10.24f &&
            fabsf(pitch)<.10f && fabsf(roll)<.070f)) return fault;
        ++imu_diag.gyro_only;
        ++imu_diag.shock_ticks;
        return IMU_OK;
    }
    if (imu_diag.jumping && fault!=IMU_OK) {
        if (imu_diag.gyro_only>=210U || !(fabsf(pitch)<.35f && fabsf(roll)<.30f)) return fault;
        ++imu_diag.gyro_only;
        ++imu_diag.shock_ticks;
        return IMU_OK;
    }
    if (imu_diag.rising && fault!=IMU_OK) {
        /* A resting steep front start can put Z just below 0.2 g
           during initial hip loading. Only bridge one isolated positive-Z
           excursion inside the confirmed front fold envelope. */
        if (imu_diag.front_fold && pitch>=1.20f && pitch<69.5f*DEG &&
            fabsf(roll)<.15f && fault==IMU_AXIS && az>.16f &&
            imu_diag.acc[0]<-.55f && fabsf(imu_diag.acc[1])<.12f &&
            g2>.34f && g2<1.6f && !imu_diag.gyro_only &&
            fabsf(imu_diag.acc[0]*cosf(pitch)+az*sinf(pitch))<.12f) {
            ++imu_diag.gyro_only;
            ++imu_diag.shock_ticks;
            return IMU_OK;
        }
        if (imu_diag.gyro_only>=(fabsf(pitch)<.35f?55U:imu_diag.rear_fold?35U:20U) || !(fabsf(pitch)<1.20f && fabsf(roll)<.25f))
            return fault;
        ++imu_diag.gyro_only;
        ++imu_diag.shock_ticks;
        return IMU_OK;
    }
    /* A bump can invalidate gravity even with a neutral stick. Bridge
       at most 32 ms on fresh gyro data in the pitch recovery region. */
    if (fault!=IMU_OK && imu_diag.balancing && !imu_diag.rising &&
        fabsf(pitch)>=.35f && fabsf(pitch)<.96f && fabsf(roll)<.25f) {
        if (imu_diag.gyro_only>=16U) return fault;
        ++imu_diag.gyro_only;
        ++imu_diag.shock_ticks;
        return IMU_OK;
    }
    if (fault==IMU_OK || !imu_diag.moving || !imu_diag.balancing) imu_diag.gyro_only=0;
    else if (imu_diag.gyro_only<(imu_diag.stair_flight?195U:imu_diag.falling?125U:55U) &&
             fabsf(pitch)<0.35f && fabsf(roll)<0.30f) {
        ++imu_diag.gyro_only;
        ++imu_diag.shock_ticks;
        return IMU_OK;
    }
#else
    (void)pitch; (void)roll;
#endif
    return fault;
}

/* Body rates are already bias corrected. Keep tilt from the previous tick. */
static inline void attitude_update(Attitude *v,const float a[3],float g2)
{
    float sr,cr,pitch=v->pitch,roll=v->roll;
    float pitch_gain=0.002f,roll_gain=0.002f;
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
#ifdef FULL_DEMO
    /* Gravity innovation must not integrate a sustained turn as roll, or
       braking as pitch. Project the estimated horizontal acceleration into
       body coordinates. Keep the raw IMU diagnostics and fault checks intact. */
    float gravity[3];
    /* During the bounded righting manoeuvre, translational acceleration
       corrupts the gravity reference. Freeze bias learning until handoff. */
    if (imu_diag.rising) pitch+=imu_diag.front_trim;
    if (imu_diag.gyro_only || imu_diag.rising || imu_diag.jumping) {
        v->pitch=pitch;
        v->roll=roll;
        return;
    }
    if (imu_diag.moving && fabsf(pitch)<0.45f && fabsf(roll)<0.35f) {
        float ax=fmaxf(-2.4f,fminf(2.4f,imu_diag.forward_acc))/9.81f;
        float ay=fmaxf(-3.5f,fminf(3.5f,imu_diag.speed*v->wz))/9.81f;
        float z=ax*sinf(pitch);
        gravity[0]=a[0]-ax*cosf(pitch);
        gravity[1]=a[1]-z*sr-ay*cr;
        gravity[2]=a[2]-z*cr+ay*sr;
        a=gravity;
        g2=a[0]*a[0]+a[1]*a[1]+a[2]*a[2];
#ifdef FIXED_R11
        bias_gain=0.f;
#endif
    }
#endif
    /* Slow gravity correction near 1 g. Gyro supplies fast feedback. */
    if (fabsf(g2-1)<0.12f) {
        float error=atan2f(-a[0],sqrtf(a[1]*a[1]+a[2]*a[2]))-pitch;
#if defined(FULL_DEMO) && defined(FIXED_R11)
        /* After disable, a folded leg can change the resting pitch by
           tens of degrees. Reacquire gravity while stationary and passive. */
        if (!imu_diag.balancing && fabsf(pitch+error)>.4f &&
            fabsf(v->wy)<.10f && fabsf(v->wx)<.10f && fabsf(v->wz)<.10f) {
            /* A fall can leave a large roll integration error. Use
               both gravity angles only while passive and still. */
            pitch_gain=roll_gain=.06f;
            bias_gain=0.f;
        }
#endif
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
        roll+=roll_gain*(atan2f(a[1],a[2])-roll);
    }
    v->pitch=pitch; v->roll=roll;
}
#endif
