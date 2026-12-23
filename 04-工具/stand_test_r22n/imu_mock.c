/* Host-only register model for the production BMI088 startup and runtime checks. */
#include "stm32h7xx_hal.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

#ifdef FIXED_FAST
#define MOCK_SPIKE_SAMPLE 50
#else
#define MOCK_SPIKE_SAMPLE 250
#endif

typedef int HAL_StatusTypeDef;
typedef struct {int Pin,Mode,Speed,Alternate;} GPIO_InitTypeDef;
typedef struct {int PeriphClockSelection,Spi123ClockSelection;} RCC_PeriphCLKInitTypeDef;
typedef struct {
    int Instance;
    struct {int Mode,Direction,DataSize,CLKPolarity,CLKPhase,NSS,BaudRatePrescaler,
                FifoThreshold,MasterKeepIOState;} Init;
} SPI_HandleTypeDef;
#define HAL_OK 0
#define RCC_PERIPHCLK_SPI2 1
#define RCC_SPI123CLKSOURCE_PLL 1
#define HAL_RCCEx_PeriphCLKConfig(c) ((void)(c),0)
#define __HAL_RCC_SPI2_CLK_ENABLE() ((void)0)
#define GPIO_PIN_0 1
#define GPIO_PIN_1 2
#define GPIO_PIN_2 4
#define GPIO_PIN_3 8
#define GPIO_PIN_13 8192
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_MODE_AF_PP 2
#define GPIO_SPEED_FREQ_VERY_HIGH 3
#define GPIO_AF5_SPI2 5
#define HAL_GPIO_Init(...) ((void)0)
#define SPI2 2
#define SPI_MODE_MASTER 1
#define SPI_DIRECTION_2LINES 1
#define SPI_DATASIZE_8BIT 8
#define SPI_POLARITY_HIGH 1
#define SPI_PHASE_2EDGE 1
#define SPI_NSS_SOFT 1
#define SPI_BAUDRATEPRESCALER_32 32
#define SPI_FIFO_THRESHOLD_01DATA 1
#define SPI_MASTER_KEEP_IO_STATE_ENABLE 1
#define HAL_SPI_Init(s) ((void)(s),HAL_OK)
#undef HAL_Delay
#undef HAL_GPIO_WritePin
#define HAL_Delay(t) (now_ms+=(t))
#define HAL_GPIO_WritePin(port,pin,level) (selected=(level)?0:(pin))
static int selected,scenario,samples,resets,dummy;
#ifdef FIXED_DIRECT
static float mock_pitch_deg, mock_rate_deg_s;
#endif
static uint8_t regs[2][128];

static int HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi,uint8_t *tx,uint8_t *rx,
                                   uint16_t n,uint32_t timeout)
{
    int gyro=selected==GPIO_PIN_3, reg=tx[0]&127;
    uint8_t *d=rx+(gyro?1:2);
    assert(spi->Instance==2 && timeout>=2);
    assert(gyro || selected==GPIO_PIN_0);
    if (scenario==1) return 3;
    if (!(tx[0]&128)) {
        assert(n==2);
        if (reg==(gyro?0x14:0x7e)) {
            assert(tx[1]==0xb6);
            if (!gyro) dummy=1;
            resets++;
        } else regs[gyro][reg]=tx[1];
        return 0;
    }
    memset(rx,0,n);
    if (reg==0) {
        if (!gyro && dummy) {dummy=0; return 0;}
        *d=gyro?(scenario==3?0:15):(scenario==2?0:30);
    } else if (!gyro && reg==3) {
        *d=scenario==5?0:128;
    } else if (!gyro && reg==0x12) {
        int16_t z=scenario==6?0:(scenario==7?-5461:5461);
        assert(n==8);
        if (scenario==10) {
#ifdef FIXED_DIRECT
            /* Measured stationary -0.609 g X, +0.772 g Z. */
            int16_t x=-3326;
            z=4216;
#else
            int16_t x=-3277;
            z=4369;
#endif
            memcpy(d,&x,2);
        }
#ifdef FIXED_DIRECT
        if (scenario==11) {
            float angle=mock_pitch_deg*0.01745329252f;
            int16_t x=(int16_t)lroundf(-5461*sinf(angle));
            z=(int16_t)lroundf(5461*cosf(angle));
            memcpy(d,&x,2);
        }
#endif
        memcpy(d+4,&z,2);
    } else if (gyro && reg==2) {
        assert(n==7);
        samples++;
#ifdef FIXED_DIRECT
        if (scenario==11) {
            int16_t y=(int16_t)lroundf(mock_rate_deg_s*32768.f/500.f);
            memcpy(d+2,&y,2);
        }
#endif
#ifdef FIXED_FAST
        if (scenario==12) {
            int16_t y=-522; /* constant -0.139 rad/s Y bias */
            memcpy(d+2,&y,2);
        }
#endif
        if (scenario==8) {
            int16_t gx=(samples%2)?280:-280;
            memcpy(d,&gx,2);
        } else if (scenario==9 && samples==MOCK_SPIKE_SAMPLE) {
            int16_t gx=220;
            memcpy(d,&gx,2);
        } else d[0]=samples%2;
    } else *d=(scenario==4 && reg==0x40)?0:regs[gyro][reg];
    return 0;
}

#include "imu.c"

int main(void)
{
    Attitude att;
    (void)fake;
#ifdef FIXED_FAST
    assert(CAL_FAST_SAMPLES==100);
    for (int k=0;k<=10;k++) {
        scenario=k; dummy=1; samples=resets=0;
        now_ms=0xfffffe00U;
        if (k>=1 && k<=4) {
            assert(!imu_init() && (int)imu_diag.fault==k);
            continue;
        }
        assert(imu_init() && imu_diag.fault==IMU_OK && resets==2);
        if (k==5) {
            assert(imu_calibrate()==-1 && imu_diag.fault==IMU_STALE);
            continue;
        }
        if (k==10) {
            uint32_t t0=now_ms;
            for (unsigned i=1;i<=CAL_FAST_SAMPLES;i++) {
                HAL_Delay(2);
                assert(imu_calibrate()==(i==CAL_FAST_SAMPLES));
            }
            assert(now_ms-t0==2U*CAL_FAST_SAMPLES);
            assert(imu_sample(&att));
            assert(fabsf(att.pitch/DEG-38.3f)<0.15f && fabsf(att.roll)<.001f);
#ifdef FIXED_R40
            imu_diag.z_delta=-.004f;
            HAL_Delay(2);
            assert(imu_sample(&att));
            assert(fabsf(att.wz-(imu_diag.gyro[2]-bias[2]+.004f))<1.e-6f);
            imu_diag.z_delta=0.f;
#endif
            /* Return from the measured resting pose in one second, then
               settle without recalibrating or resetting the estimator. */
            scenario=11;
            for (int j=1;j<=600;j++) {
                float t=j<=500?j/500.f:1.f;
                mock_pitch_deg=38.3f*(1-t*t*(3-2*t));
                mock_rate_deg_s=-38.3f*6*t*(1-t);
                HAL_Delay(2);
                assert(imu_sample(&att));
                assert(fabsf(att.pitch/DEG-mock_pitch_deg)<.2f);
            }
            printf("PASS: 38.3 deg parked -> upright, estimated %.3f deg\n",att.pitch/DEG);
            continue;
        }
        if (k==6 || k==7) {
            for (int i=0;i<1000;i++) {
                HAL_Delay(2);
                assert(!imu_calibrate() && !imu_diag.stable);
                assert((int)imu_diag.waiting==(k==6?IMU_GRAVITY:IMU_AXIS));
                assert(imu_diag.fault==IMU_OK);
            }
            scenario=0;
        }
        if (k==8) {
            for (int i=0;i<600;i++) {
                HAL_Delay(2);
                assert(!imu_calibrate());
                assert(imu_diag.fault==IMU_OK);
            }
            scenario=5;
            assert(!imu_sample(&att) && (int)imu_diag.fault==IMU_STALE);
            continue;
        }
        if (k==9) {
            for (unsigned i=1;i<=CAL_FAST_SAMPLES+MOCK_SPIKE_SAMPLE;i++) {
                HAL_Delay(2);
                assert(imu_calibrate()==(i==CAL_FAST_SAMPLES+MOCK_SPIKE_SAMPLE));
            }
            assert(imu_diag.stable==CAL_FAST_SAMPLES && imu_diag.waiting==IMU_OK);
            scenario=5;
            assert(!imu_sample(&att) && (int)imu_diag.fault==IMU_STALE);
            continue;
        }
        int before=samples;
        uint32_t t0=now_ms;
        for (unsigned i=1;i<=CAL_FAST_SAMPLES;i++) {
            HAL_Delay(2);
            assert(imu_calibrate()==(i==CAL_FAST_SAMPLES));
        }
        assert(now_ms-t0==2U*CAL_FAST_SAMPLES);
        assert(samples-before==CAL_FAST_SAMPLES);
        assert(imu_diag.waiting==IMU_OK && imu_diag.stable==CAL_FAST_SAMPLES);
        assert(imu_sample(&att) && fabsf(att.pitch)<0.001f && fabsf(att.roll)<0.001f);
        scenario=k==7?7:5;
        assert(!imu_sample(&att) && (int)imu_diag.fault==scenario);
    }
    /* A transfer fault in the middle of the short window stays fatal. */
    scenario=0; dummy=1; samples=resets=0; now_ms=0xfffffe00U;
    assert(imu_init() && imu_diag.fault==IMU_OK && resets==2);
    for (unsigned i=1;i<=CAL_FAST_SAMPLES/2;i++) {
        HAL_Delay(2);
        assert(imu_calibrate()==0);
    }
    scenario=5;
    assert(imu_calibrate()==-1 && (int)imu_diag.fault==IMU_STALE);
    /* A genuine constant gyro offset (the R5 run measured -7.95 deg/s) must
       still calibrate; only motion/variation restarts the window. */
    scenario=12; dummy=1; samples=resets=0; now_ms=0xfffffe00U;
    assert(imu_init() && imu_diag.fault==IMU_OK && resets==2);
    uint32_t t12=now_ms;
    for (unsigned i=1;i<=CAL_FAST_SAMPLES;i++) {
        HAL_Delay(2);
        assert(imu_calibrate()==(i==CAL_FAST_SAMPLES));
    }
    assert(now_ms-t12==2U*CAL_FAST_SAMPLES);
    {
        float b[3];
        imu_bias(b);
        assert(fabsf(b[1]+0.139f)<0.01f);
    }
    assert(imu_sample(&att) && fabsf(att.wy)<0.01f);
#ifdef FIXED_R11
    /* R10 field log: 0.023723 rad/s entered as bias at boot, then stopped. */
    for (int active=0;active<=1;active++) {
        float b[3];
        scenario=11; dummy=1; samples=resets=0;
        mock_rate_deg_s=1.359f; mock_pitch_deg=0.f;
        assert(imu_init());
        for (unsigned i=1;i<=CAL_FAST_SAMPLES;i++) {
            HAL_Delay(2);
            assert(imu_calibrate()==(i==CAL_FAST_SAMPLES));
        }
        imu_bias(b);
        assert(fabsf(b[1]-0.02372f)<0.0003f);
        mock_rate_deg_s=0;
        imu_diag.balancing=active;
        for (int n=0;n<(active?10000:3500);n++) {
            HAL_Delay(2);
            assert(imu_sample(&att));
        }
        imu_bias(b);
        assert(fabsf(b[1])<0.0006f && fabsf(att.wy)<0.0006f);
        assert(fabsf(att.pitch)<0.001f);
        printf("PASS: Y bias settles in %s, residual %f rad/s\n",
               active?"HOLD":"standby",b[1]);
    }
#endif
#ifdef FIXED_R12
    scenario=11; dummy=1; samples=resets=0;
    mock_rate_deg_s=2.924f; mock_pitch_deg=0.f;
    assert(imu_init());
    for (unsigned i=1;i<=CAL_FAST_SAMPLES;i++) {
        HAL_Delay(2);
        assert(imu_calibrate()==(i==CAL_FAST_SAMPLES));
    }
    mock_rate_deg_s=0.f;
    for (int k=0;k<300;k++) {
        HAL_Delay(2);
        assert(imu_sample(&att));
    }
    assert(fabsf(att.wy)<.001f && fabsf(att.pitch)<.001f);
    puts("PASS: standby recovers 51 mrad/s boot error in 600 ms");
#endif
    puts("PASS: fast IMU still window 100, motion rejected, constant bias accepted, 8 codes, runtime faults");
    return 0;
#else
    for (int k=0;k<=10;k++) {
        scenario=k; dummy=1; samples=resets=0;
        now_ms=0xfffffe00U;
        if (k>=1 && k<=4) {
            assert(!imu_init() && (int)imu_diag.fault==k);
            continue;
        }
        assert(imu_init() && imu_diag.fault==IMU_OK && resets==2);
        if (k==5) {
            assert(imu_calibrate()==-1 && imu_diag.fault==IMU_STALE);
            continue;
        }
#ifdef FIXED_DIRECT
        if (k==10) {
            for (unsigned i=1;i<=CAL_SAMPLES;i++) {
                HAL_Delay(2);
                assert(imu_calibrate()==(i==CAL_SAMPLES));
            }
            assert(imu_sample(&att));
            assert(fabsf(att.pitch/DEG-38.3f)<0.15f && fabsf(att.roll)<.001f);
            /* Return from the measured resting pose in one second, then
               settle without recalibrating or resetting the estimator. */
            scenario=11;
            for (int j=1;j<=600;j++) {
                float t=j<=500?j/500.f:1.f;
                mock_pitch_deg=38.3f*(1-t*t*(3-2*t));
                mock_rate_deg_s=-38.3f*6*t*(1-t);
                HAL_Delay(2);
                assert(imu_sample(&att));
                assert(fabsf(att.pitch/DEG-mock_pitch_deg)<.2f);
            }
            printf("PASS: 38.3 deg parked -> upright, estimated %.3f deg\n",att.pitch/DEG);
            continue;
        }
#endif
        if ((k>=6 && k<=8) || k==10) {
            for (int i=0;i<5000;i++) {
                HAL_Delay(2);
                if (k==10 && i==3000) scenario=8;
                assert(!imu_calibrate() && !imu_diag.stable);
                assert((int)imu_diag.waiting==(scenario==10?7:scenario));
                assert(imu_diag.fault==IMU_OK);
            }
            scenario=0;
        }
        int before=samples;
        for (int i=1;i<=(k==9?750:500);i++) {
            HAL_Delay(2);
            assert(imu_calibrate()==(i==(k==9?750:500)));
            if (k==9 && i==250) assert(imu_diag.waiting==IMU_MOTION && !imu_diag.stable);
        }
        assert(samples-before==(k==9?750:500));
        assert(imu_diag.waiting==IMU_OK && imu_diag.stable==500);
        assert(imu_sample(&att) && fabsf(att.pitch)<0.001f && fabsf(att.roll)<0.001f);
        scenario=k==7?7:5;
        assert(!imu_sample(&att) && (int)imu_diag.fault==scenario);
    }
    puts("PASS: IMU reset, 10s inverted/motion wait, 500 stable samples, 8 codes, runtime faults");
    return 0;
#endif
}
