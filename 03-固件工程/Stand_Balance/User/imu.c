/* DM-balance SPI2 wiring. Blocking, bounded transfers leave DMA1 for SBUS. */
#include "main.h"
#include "stand.h"
#include "attitude_filter.h"
#include <math.h>
#include <string.h>

#define ACC GPIO_PIN_0
#define GYR GPIO_PIN_3
static SPI_HandleTypeDef spi;
static float bias[3],pitch,roll;
static float acc_sum[3],gyro_sum[3];
#ifdef FIXED_R12
static struct {
    unsigned n;
    float first,last,gyro;
} parked;
#endif
ImuDiag imu_diag;

static int fail(ImuFault fault)
{
    imu_diag.fault=fault;
    return 0;
}

static int transfer(uint16_t pin, uint8_t *tx, uint8_t *rx, uint16_t count)
{
    HAL_StatusTypeDef ok;
    HAL_GPIO_WritePin(GPIOC,pin,GPIO_PIN_RESET);
    /* HAL compares elapsed whole ticks with >=. One tick can be only a few
       microseconds when the transaction straddles SysTick. */
    ok=HAL_SPI_TransmitReceive(&spi,tx,rx,count,2);
    HAL_GPIO_WritePin(GPIOC,pin,GPIO_PIN_SET);
    if (ok!=HAL_OK) {
        imu_diag.sensor=pin==ACC?1:2;
        imu_diag.reg=tx[0]&0x7f;
        imu_diag.expected=HAL_OK;
        imu_diag.actual=(uint8_t)ok;
        return fail(IMU_SPI);
    }
    return 1;
}

static int read_reg(uint16_t pin, uint8_t reg, uint8_t *data, int n)
{
    uint8_t tx[8]={0},rx[8];
    int skip=pin==ACC?2:1; /* extra dummy byte on the accelerometer */
    tx[0]=reg|0x80;
    if (!transfer(pin,tx,rx,n+skip)) return 0;
    memcpy(data,rx+skip,n);
    return 1;
}

static int check(uint16_t pin, uint8_t reg, int expected, int mask, ImuFault error)
{
    uint8_t data;
    if (!read_reg(pin,reg,&data,1)) return 0;
    if ((data&mask)==(expected&mask)) return 1;
    imu_diag.sensor=pin==ACC?1:2;
    imu_diag.reg=reg;
    imu_diag.actual=data;
    imu_diag.expected=(uint8_t)expected;
    return fail(error);
}

static int write_reg(uint16_t pin, uint8_t reg, uint8_t value)
{
    uint8_t tx[2],rx[2];
    tx[0]=reg; tx[1]=value;
    return transfer(pin,tx,rx,2);
}

static int config(uint16_t pin, uint8_t reg, uint8_t value, int mask)
{
    if (!write_reg(pin,reg,value)) return 0;
    HAL_Delay(10);
    return check(pin,reg,value,mask,IMU_CONFIG);
}

/* Match DM-MC02 CtrBoard-H7_IMU. ACC needs a dummy read to reselect SPI
   after reset. Do not write configuration until both identities match. */
static int identify(void)
{
    uint8_t dummy;
    if (!read_reg(ACC,0,&dummy,1)) return 0;
    HAL_Delay(2);
    return check(ACC,0,0x1e,255,IMU_ACC_ID) && check(GYR,0,0x0f,255,IMU_GYR_ID);
}

static int sensors_start(void)
{
    if (!identify() || !write_reg(ACC,0x7e,0xb6) || !write_reg(GYR,0x14,0xb6))
        return 0;
    HAL_Delay(80);
    if (!identify()) return 0;
    return config(ACC,0x7d,4,255) && config(ACC,0x7c,0,255) &&
           config(ACC,0x40,0xab,255) && config(ACC,0x41,1,3) &&
           config(GYR,0x0f,2,7) && config(GYR,0x10,0x82,7) &&
           config(GYR,0x11,0,255);
}

static int raw(float acc[3],float gyro[3])
{
    static const int axes[3]=IMU_AXES;
    static uint8_t prev[6];
    static int repeats;
    uint8_t a[6],w[6];
    int i,j,sign;
    if (!check(GYR,0,0x0f,255,IMU_GYR_ID) || !check(ACC,0,0x1e,255,IMU_ACC_ID) ||
        !check(ACC,3,128,128,IMU_STALE) || !read_reg(ACC,0x12,a,6) ||
        !read_reg(GYR,2,w,6)) return 0;
    repeats=memcmp(w,prev,6)==0?repeats+1:0;
    memcpy(prev,w,6);
    if (repeats>=5) {
        imu_diag.sensor=2; imu_diag.reg=2;
        return fail(IMU_STALE);
    }
    for (i=0;i<3;i++) {
        sign=axes[i]<0?-1:1;
        j=2*(sign*axes[i]-1);
        if (j<0 || j>4) return fail(IMU_AXIS);
        acc[i]=sign*(int16_t)(a[j]|(a[j+1]<<8))*(6.0f/32768);
        gyro[i]=sign*(int16_t)(w[j]|(w[j+1]<<8))*(500*DEG/32768);
    }
    memcpy(imu_diag.acc,acc,sizeof(imu_diag.acc));
    memcpy(imu_diag.gyro,gyro,sizeof(imu_diag.gyro));
    return 1;
}

static float norm2(const float *v)
{
    return v[0]*v[0]+v[1]*v[1]+v[2]*v[2];
}

int imu_init(void)
{
    GPIO_InitTypeDef io={0};
    RCC_PeriphCLKInitTypeDef clk={0};
    int attempt;
    clk.PeriphClockSelection=RCC_PERIPHCLK_SPI2;
    clk.Spi123ClockSelection=RCC_SPI123CLKSOURCE_PLL;
    if (HAL_RCCEx_PeriphCLKConfig(&clk)!=HAL_OK) return fail(IMU_SPI);
    __HAL_RCC_SPI2_CLK_ENABLE();
    io.Pin=ACC|GYR; io.Mode=GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_WritePin(GPIOC,io.Pin,GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOC,&io);
    io.Mode=GPIO_MODE_AF_PP; io.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
    io.Alternate=GPIO_AF5_SPI2;
    io.Pin=GPIO_PIN_1|GPIO_PIN_2; HAL_GPIO_Init(GPIOC,&io);
    io.Pin=GPIO_PIN_13; HAL_GPIO_Init(GPIOB,&io);
    spi.Instance=SPI2;
    spi.Init.Mode=SPI_MODE_MASTER;
    spi.Init.Direction=SPI_DIRECTION_2LINES;
    spi.Init.DataSize=SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity=SPI_POLARITY_HIGH;
    spi.Init.CLKPhase=SPI_PHASE_2EDGE;
    spi.Init.NSS=SPI_NSS_SOFT;
    spi.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_32;
    spi.Init.FifoThreshold=SPI_FIFO_THRESHOLD_01DATA;
    spi.Init.MasterKeepIOState=SPI_MASTER_KEEP_IO_STATE_ENABLE;
    if (HAL_SPI_Init(&spi)!=HAL_OK) return fail(IMU_SPI);
    for (attempt=0;attempt<3;attempt++) {
        memset(&imu_diag,0,sizeof(imu_diag));
        HAL_Delay(100);
        if (sensors_start()) break;
    }
    if (attempt==3) return 0;
    HAL_Delay(100);
    memset(acc_sum,0,sizeof(acc_sum));
    memset(gyro_sum,0,sizeof(gyro_sum));
#ifdef FIXED_R12
    parked.n=0;
#endif
    return 1;
}

/* Pre-arm only. Invalid attitude/motion restarts the stationary window without
   a deadline. Device/transfer faults are fatal. No CAN runs in this phase. */
#ifdef FIXED_FAST
/* Fast start: a short window, but still reject a moving rig. The old absolute
   gyro gate would hang on a genuine constant offset, so motion is detected by
   deviation from the running mean instead. A constant gyro bias is accepted
   and removed; acceleration/gyro variation restarts the window. */
int imu_calibrate(void)
{
    float a[3],w[3];
    unsigned n=imu_diag.stable;
    ImuFault bad=IMU_OK;
    int j;
    if (n>=CAL_FAST_SAMPLES) return 1;
    if (!raw(a,w)) return -1;
    if (norm2(a)<0.50f || norm2(a)>1.50f) bad=IMU_GRAVITY;
    else if (a[2]<0.20f) bad=IMU_AXIS;
    else if (norm2(w)>0.25f) bad=IMU_MOTION;
    else if (n>10) {
        for (j=0;j<3;j++) {
            if (fabsf(w[j]-gyro_sum[j]/n)>0.020f) bad=IMU_MOTION;
            if (fabsf(a[j]-acc_sum[j]/n)>0.025f) bad=IMU_MOTION;
        }
    }
    if (bad!=IMU_OK) {
        imu_diag.waiting=bad;
        imu_diag.stable=0;
        memset(acc_sum,0,sizeof(acc_sum));
        memset(gyro_sum,0,sizeof(gyro_sum));
        return 0;
    }
    for (j=0;j<3;j++) { gyro_sum[j]+=w[j]; acc_sum[j]+=a[j]; }
    imu_diag.stable=++n;
    imu_diag.waiting=IMU_OK;
    if (n<CAL_FAST_SAMPLES) return 0;
    for (j=0;j<3;j++) bias[j]=gyro_sum[j]/CAL_FAST_SAMPLES;
    pitch=atan2f(-acc_sum[0],sqrtf(acc_sum[1]*acc_sum[1]+acc_sum[2]*acc_sum[2]));
    roll=atan2f(acc_sum[1],acc_sum[2]);
    return 1;
}
#else
int imu_calibrate(void)
{
    float a[3],w[3];
    unsigned n=imu_diag.stable;
    ImuFault bad=IMU_OK;
    int j;
    if (n>=CAL_SAMPLES) return 1;
    if (!raw(a,w)) return -1;
    if (norm2(a)<0.90f || norm2(a)>1.10f) bad=IMU_GRAVITY;
#ifdef FIXED_DIRECT
    /* Estimate gyro bias while parked on the front support. atan2f below
       initializes the real gravity angle, never a new upright reference. */
    else if (a[2]<0.50f) bad=IMU_AXIS;
#else
    else if (a[2]<0.90f) bad=IMU_AXIS;
#endif
    else if (norm2(w)>0.0025f) bad=IMU_MOTION;
    else if (n>10) {
        for (j=0;j<3;j++)
            if (fabsf(a[j]-acc_sum[j]/n)>0.035f) bad=IMU_MOTION;
    }
    if (bad!=IMU_OK) {
        imu_diag.waiting=bad;
        imu_diag.stable=0;
        memset(acc_sum,0,sizeof(acc_sum));
        memset(gyro_sum,0,sizeof(gyro_sum));
        return 0;
    }
    for (j=0;j<3;j++) { gyro_sum[j]+=w[j]; acc_sum[j]+=a[j]; }
    /* Keep a brief disturbance visible before drawing progress again. */
    imu_diag.stable=++n;
    if (n>=50) imu_diag.waiting=IMU_OK;
    if (n<CAL_SAMPLES) return 0;
    for (j=0;j<3;j++) bias[j]=gyro_sum[j]/CAL_SAMPLES;
    pitch=atan2f(-acc_sum[0],sqrtf(acc_sum[1]*acc_sum[1]+acc_sum[2]*acc_sum[2]));
    roll=atan2f(acc_sum[1],acc_sum[2]);
    return 1;
}
#endif

void imu_bias(float out[3])
{
    int i;
    for (i=0;i<3;i++) out[i]=bias[i];
#ifdef FIXED_R11
    out[1]+=imu_diag.bias_delta;
#endif
}

#ifdef FIXED_R12
/* Background recovery from motion during the 200 ms boot calibration.
   No arm delay. Never re-anchor under torque or from a single sample. */
static void stationary_update(const float a[3],const float w[3],float g2)
{
    float tilt;
    if (imu_diag.balancing || norm2(w)>0.025f*0.025f ||
        fabsf(g2-1.f)>0.10f || a[2]<0.5f) {
        parked.n=0;
        return;
    }
    if (!parked.n) memset(&parked,0,sizeof(parked));
    tilt=atan2f(-a[0],sqrtf(a[1]*a[1]+a[2]*a[2]));
    if (parked.n<100U) parked.first+=tilt;
    if (parked.n>=200U) parked.last+=tilt;
    parked.gyro+=w[1];
    if (++parked.n==300U) {
        if (fabsf(parked.last-parked.first)<0.20f) {
            float mean=parked.gyro/300.f;
            if (fabsf(mean-bias[1]-imu_diag.bias_delta)>0.003f) {
                bias[1]=mean;
                imu_diag.bias_delta=0;
                pitch=parked.last/100.f;
            }
        }
        parked.n=0;
    }
}
#endif

int imu_sample(Attitude *v)
{
    float a[3],w[3],g2;
    if (!raw(a,w)) return 0;
    g2=norm2(a);
    if (g2<0.16f || g2>6.25f) return fail(IMU_GRAVITY);
    if (a[2]<0.2f) return fail(IMU_AXIS);
#ifdef FIXED_R12
    stationary_update(a,w,g2);
#endif
    v->wx=w[0]-bias[0]; v->wy=w[1]-bias[1]; v->wz=w[2]-bias[2];
#ifdef FIXED_R40
    v->wz-=imu_diag.z_delta; /* same correction for attitude and yaw */
#endif
    v->pitch=pitch; v->roll=roll;
    attitude_update(v,a,g2);
    pitch=v->pitch; roll=v->roll;
    return 1;
}
