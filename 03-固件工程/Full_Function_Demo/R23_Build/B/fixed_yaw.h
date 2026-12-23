#ifndef FIXED_YAW_H
#define FIXED_YAW_H

/* Called at 500 Hz only while disarmed and receiving CH6 LOW. No wait
   on the arming path. Bias values are in rad/s and live in RAM only. */
typedef struct {
    unsigned n, last_ms, valid, accepted_ms;
    float reference[3], first, second, squares, applied;
    unsigned wheels;
    uint16_t rotor[2];
} YawIdle;

static void yaw_idle_sample(YawIdle *z, unsigned now, const float acc[3],
                            const float gyro[3], float boot, unsigned wheels,
                            uint16_t left, uint16_t right)
{
    float g2=0.f, w2=0.f, mean;
    unsigned i;
    if (now-z->last_ms>4U || z->wheels!=wheels) z->n=0;
    z->last_ms=now;
    z->wheels=wheels;
    if (!z->n) {
        z->first=z->second=z->squares=0.f;
        z->rotor[0]=left; z->rotor[1]=right;
        for (i=0;i<3;i++) z->reference[i]=acc[i];
    }
    for (i=0;i<3;i++) {
        if (fabsf(acc[i]-z->reference[i])>0.025f) { z->n=0; return; }
        g2+=acc[i]*acc[i];
        w2+=gyro[i]*gyro[i];
    }
    /* Reject a change of more than 80 encoder counts (~0.13 mm
       wheel travel). A wrap also invalidates the window. */
    if (!(g2>0.90f && g2<1.10f && acc[2]>0.50f && w2<0.025f*0.025f) ||
        ((wheels&1U) && fabsf((float)left-z->rotor[0])>80.f) ||
        ((wheels&2U) && fabsf((float)right-z->rotor[1])>80.f)) {
        z->n=0;
        return;
    }
    if (z->n<400U) z->first+=gyro[2];
    else z->second+=gyro[2];
    z->squares+=gyro[2]*gyro[2];
    if (++z->n<800U) return;
    z->n=0;
    mean=(z->first+z->second)/800.f;
    /* Check both half-window means and the scatter. Do not accumulate
       incremental corrections or overwrite a good value on rejection. */
    if (fabsf(z->first-z->second)/400.f>0.0015f ||
        z->squares/800.f-mean*mean>0.008f*0.008f ||
        fabsf(mean)>0.006f || fabsf(mean-boot)>0.008f) return;
    z->applied=mean;
    z->accepted_ms=now;
    z->valid=1U;
}
#endif
