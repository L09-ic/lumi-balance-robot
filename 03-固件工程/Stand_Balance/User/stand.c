#include "motor.h"
#include "lights.h"
#include "sbus.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

typedef enum { MONITOR, READY, ENABLING, HOLD, TRIPPED } State;
static const char *const labels[]={"MONITOR","READY","ENABLING","HOLD","TRIPPED"};
static State state;
static const char *reason="boot";
static Balance bal;
static Sample sample;
static float torque[N];
static uint32_t since;
static DrivePhase hot;
static volatile int kill;
static char report[360];
static unsigned cursor;
static unsigned channel;
static SwitchPos arm_switch;
static LightState indicator;

static SwitchPos read_switch(void)
{
    sbus_frame_t rc;
    int online;
    SBUS_Poll();
    online=SBUS_GetLatest(&rc);
    channel=rc.ch[ARM_CHANNEL-1];
    if (!online || HAL_GetTick()-rc.tick>60 || (rc.flags&12)) return RC_LOST;
    if (channel>=100 && channel<500) return RC_LOW;
    if (channel>1500 && channel<1950) return RC_HIGH;
    return RC_MIDDLE;
}

static LightState blocked_light(uint32_t now)
{
    int i;
    for (i=0;i<N;i++) {
        unsigned missing=motor_missing(i,now,0);
        if (i%3==2 && !driver[LW].seen && !driver[RW].seen)
            missing&=~MISSING_STATUS;
        if (missing) return LED_FEEDBACK;
    }
    return LED_CONFIG;
}

static void stop(const char *why, uint32_t now)
{
    state=TRIPPED;
    indicator=!strcmp(why,"IMU")?LED_IMU:LED_STOP;
    since=now;
    reason=why;
    motor_abort();
    if (hot) (void)motor_switch(hot,0);
}

/* Optional emergency stop only. USART1 cannot arm the drives. */
void USART1_IRQHandler(void)
{
    uint32_t flags=USART1->ISR;
    if (flags & (USART_ISR_ORE|USART_ISR_FE|USART_ISR_NE)) {
        USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;
        kill=1;
    }
    if (flags & USART_ISR_RXNE_RXFNE) {
        if ((uint8_t)USART1->RDR=='!') kill=1;
    }
}

/* Nonblocking diagnostic output. */
static void console(void)
{
    if (report[cursor] && (USART1->ISR & USART_ISR_TXE_TXFNF))
        USART1->TDR=(uint8_t)report[cursor++];
}

static int display_range(float x)
{
    return (x>0 && x<1000)?(int)(100*x):0;
}

static void imu_report(void)
{
    const ImuDiag *d=&imu_diag;
    snprintf(report,sizeof(report),
        "LOCKED IMU=%u dev=%u reg=%02X expected=%02X got=%02X "
        "acc_mg=%d,%d,%d gyro_mrad_s=%d,%d,%d ch%d=%u\r\n",
        (unsigned)d->fault,d->sensor,d->reg,d->expected,d->actual,
        (int)(d->acc[0]*1000),(int)(d->acc[1]*1000),(int)(d->acc[2]*1000),
        (int)(d->gyro[0]*1000),(int)(d->gyro[1]*1000),(int)(d->gyro[2]*1000),
        ARM_CHANNEL,channel);
    cursor=0;
}

static void telemetry(uint32_t now)
{
    static int next;
    int i=next++%N;
    const Driver *m=&driver[i];
    const Sample *s=&sample;
    const char *problem=motor_problem(i,now,hot==ALL_ON || (hot==HUBS_ONLY && i%3==2));
    if (report[cursor]) return;
    if (indicator==LED_IMU) { imu_report(); return; }
    snprintf(report,sizeof(report),
        "%s %s ch%d=%u link=%d P/R=%d,%d q=%d,%d,%d,%d W=%d,%d L=%d,%d v=%d x=%d "
        "| %s %s age=%lu err=%u T=%u mode=%lu fw=%lu to=%lu map=%d,%d,%d\r\n",
        labels[state],reason,ARM_CHANNEL,channel,arm_switch!=RC_LOST,
        (int)(s->imu.pitch*10/DEG),(int)(s->imu.roll*10/DEG),
        (int)(s->pos[LA]*10/DEG),(int)(s->pos[LE]*10/DEG),
        (int)(s->pos[RA]*10/DEG),(int)(s->pos[RE]*10/DEG),
        (int)(s->vel[LW]*100),(int)(s->vel[RW]*100),
        (int)(bal.length[0]*1000),(int)(bal.length[1]*1000),
        (int)(bal.speed*1000),(int)(bal.path*1000),
        (const char *[]){"LA","LE","LW","RA","RE","RW"}[i],
        problem?problem:"OK",
        (unsigned long)(m->seen?now-m->tick:9999),m->err,m->temp,
        (unsigned long)m->mode,(unsigned long)m->version,(unsigned long)m->timeout,
        display_range(m->pmax),display_range(m->vmax),display_range(m->tmax));
    cursor=0;
}

static void step(uint32_t now)
{
    static int stable,high,cycles;
    int motors,pose,low,on,link;
    arm_switch=read_switch();
    if (state==TRIPPED) {
        if (hot && now-since<100) (void)motor_switch(hot,0);
        else if (hot) {
            HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13|GPIO_PIN_14,GPIO_PIN_RESET);
            hot=PASSIVE;
        }
        return;
    }
    if (kill) { stop("STOP",now); return; }
    link=arm_switch!=RC_LOST;
    low=arm_switch==RC_LOW;
    on=arm_switch==RC_HIGH;
    if (hot && !on) { stop("SBUS",now); return; }
    if (!motor_poll(now,hot)) { stop("CAN",now); return; }
    if (!imu_sample(&sample.imu)) { stop("IMU",now); return; }

    if (!hot) {
        int pending=hubs_pending();
        motors=motor_sample(&sample,now,PASSIVE);
        memset(&bal,0,sizeof(bal));
        pose=motors && (pending?balance_check_support(&bal,&sample):
                                 balance_step(&bal,&sample,torque,1));
        indicator=!link?LED_NO_RC:!motors?blocked_light(now):!pose?LED_POSE:LED_LOW;
        if (state==MONITOR) {
            /* Require a fresh low dwell after boot, link loss or bad pose.
               A switch already high can never start the robot. */
            stable=(motors && pose && low)?stable+1:0;
            reason=!link?"NO_RC":!motors?"CHECK_DRIVES":!pose?"CHECK_POSE":!low?"SWITCH_LOW":"WAIT";
            if (stable>=250) {
                since=now; state=READY; high=0; reason="SWITCH_HIGH";
            }
        } else if (!link || !motors || !pose || now-since>10000) {
            stable=0; state=MONITOR; reason="CANCEL";
        } else {
            if (low) since=now; /* allow waiting at low indefinitely */
            high=on?high+1:0;
            if (high>=100) {
                indicator=LED_STARTING;
                hot=pending?HUBS_ONLY:ALL_ON;
                state=ENABLING; since=now; reason=pending?"HUB_ACK":"ACK";
                if (!motor_switch(hot,1)) stop("ENABLE_TX",now);
                return;
            }
        }
        if (state==READY) indicator=on?LED_STARTING:(pending?LED_HUB_READY:LED_READY);
        if (!motor_query()) stop("QUERY",now);
        return;
    }

    if (state==ENABLING) {
        if (!motor_sample(&sample,now,hot)) {
            if (now-since>=6) stop(hot==HUBS_ONLY?"NO_HUB_ACK":"NO_ACK",now);
            return;
        }
        memset(&bal,0,sizeof(bal));
        if (!balance_step(&bal,&sample,torque,1)) { stop("START_POSE",now); return; }
        if (hot==HUBS_ONLY) {
            /* Both wheels now report enabled and stationary, hips still
               disabled. Request one synchronous fresh ACK from all six. */
            hot=ALL_ON; since=now; reason="ACK";
            if (!motor_switch(hot,1)) stop("ENABLE_TX",now);
            return;
        }
        memset(&bal,0,sizeof(bal));
        state=HOLD; indicator=LED_HOLD; reason="STAND"; cycles=0;
    }
    if (!motor_sample(&sample,now,ALL_ON)) { stop("DRIVE",now); return; }
    if (!balance_step(&bal,&sample,torque,0)) { stop("LIMIT",now); return; }
    if (cycles<10) cycles++;
    if (!motor_command(torque,cycles*0.1f)) stop("TX",now);
}

static int calibrate_at_boot(void)
{
    int result;
    if (!imu_init()) return 0;
    do {
        HAL_Delay(2);
        if (kill) return 0;
        result=imu_calibrate();
        if (result<0) return 0;
        arm_switch=read_switch();
        lights_show(LED_CAL,arm_switch,HAL_GetTick());
    } while (!result);
    return !kill;
}

void stand_run(void)
{
    uint32_t period=SystemCoreClock/500U,deadline,tick,now,count=0;
    lights_init();
    HAL_Delay(30); /* external 5 V has settled before the first PWM frame */
    lights_show(LED_BOOT,RC_LOST,HAL_GetTick());
    printf("BMI088 calibration: keep still. SBUS CH%d LOW 0.5s then HIGH 0.2s to stand.\r\n",ARM_CHANNEL);
    USART1->RQR=USART_RQR_RXFRQ;
    USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;
    HAL_NVIC_SetPriority(USART1_IRQn,6,0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    USART1->CR1|=USART_CR1_RXNEIE_RXFNEIE;
    if (!calibrate_at_boot()) {
        indicator=imu_diag.fault?LED_IMU:LED_STOP;
        HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13|GPIO_PIN_14,GPIO_PIN_RESET);
        for (;;) {
            lights_show(indicator,read_switch(),HAL_GetTick());
            if (count++%25U==0) {
                if (indicator==LED_IMU) { imu_report(); printf("%s",report); }
                else printf("LOCKED STOP\r\n");
            }
            HAL_Delay(20);
        }
    }
    motor_init();
    deadline=DWT->CYCCNT+period;
    for (;;) {
        console();
        tick=DWT->CYCCNT;
        if ((int32_t)(tick-deadline)<0) continue;
        now=HAL_GetTick();
        if (tick-deadline>period/2 && state!=TRIPPED) {
            stop("LATE",now);
            deadline=tick;
        }
        deadline+=period;
        step(now);
        lights_show(indicator,arm_switch,now);
        if (++count==50) { count=0; telemetry(now); }
    }
}
