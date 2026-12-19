/* One CH6 edge -> one finite VMC stroke on a suspended chassis. */
#include "motor.h"
#include "sbus.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#ifndef HOST_TEST
#include "usart.h"
#endif

Trial trial;
static Stage state=WAIT_RC;
static Sample sample;
static Switch sw;
static unsigned low_ticks,code,ch6;
static uint32_t since;
static float out[N],max_cmd[N],max_fb[N],max_dq[N];
unsigned off_mask;
static unsigned retries;
static int attempted;

static void record_peak(float *peak,float x)
{
    if (fabsf(x)>fabsf(*peak)) *peak=x;
}

static Switch read_switch(uint32_t now)
{
    sbus_frame_t rc;
    SBUS_Poll();
    if (!SBUS_GetLatest(&rc)) return LOST;
    ch6=rc.ch[5];
    /* A DMA completion may have happened after 'now' was captured. */
    if ((int32_t)(now-rc.tick)>60 || (rc.flags&12)) return LOST;
    if (ch6>=100 && ch6<500) return DOWN;
    if (ch6>1500 && ch6<1950) return UP;
    return OTHER;
}

/* PC13/14 are not connected to the motor supply on this chassis.
   Never send a legacy disable to unidentified devices during startup. */
static void begin_disable(void)
{
    int i;
    motor_abort();
    off_mask=0;
    for (i=0;i<N;i++) driver[i].seen=0;
    (void)motor_switch(0);
}

static int disabled(void)
{
    int i;
    off_mask=0;
    for (i=0;i<N;i++)
        if (driver[i].seen && driver[i].err==0) off_mask|=1U<<i;
    return off_mask==15;
}

static void fault(unsigned why)
{
    if (state==FAULT) return;
    state=FAULT; code=why;
    if (attempted) {
        retries=50;
        begin_disable();
    } else motor_abort();
}

static void fault_service(uint32_t now)
{
    if (!retries) return;
    if (motor_poll(now,0) && disabled()) {
        retries=0; attempted=0;
        return;
    }
    if (--retries==0) { motor_abort(); return; }
    if (retries%5==0) {
        motor_abort();
        (void)motor_switch(0);
    }
}

static void stop(uint32_t now)
{
    state=STOPPING; since=now;
    begin_disable();
}

static void step(uint32_t now)
{
    int i;
    static uint32_t previous;
    static unsigned stalled;
    sw=read_switch(now);
    stalled=now==previous?stalled+1:0;
    previous=now;
    if (state==FAULT) { fault_service(now); return; }
    if (stalled>=3) { fault(7); return; }
    if (state==RUN || state==ENABLING) {
        if (sw==DOWN) { stop(now); return; }
        if (sw!=UP) { fault(1); return; }
    }
    if (!motor_poll(now,state==RUN || state==ENABLING)) { fault(2); return; }
    if (state==STOPPING) {
        if (disabled()) { attempted=0; state=DONE; since=now; low_ticks=0; return; }
        if (now-since>=10U || !motor_switch(0)) fault(6);
        return;
    }
    if (state==ENABLING) {
        if (!motor_sample(&sample,now,1)) {
            if (now-since>=6U) fault(3);
            return;
        }
        if (!capture(&trial,&sample)) { fault(5); return; }
        since=now; state=RUN;
    }
    if (state==RUN) {
        if (now-since>=DURATION_MS) { stop(now); return; }
        if (!motor_sample(&sample,now,1)) { fault(4); return; }
        if (!vmc(&trial,&sample,now-since,out)) { fault(5); return; }
        for (i=0;i<N;i++) {
            record_peak(&max_fb[i],sample.feedback[i]);
            record_peak(&max_dq[i],sample.pos[i]-trial.home[i]);
        }
        /* Do not hold a stalled/asymmetric leg against the stop. */
        if (now-since>=700U && (trial.peak[0]<0.001f || trial.peak[1]<0.001f ||
                               fabsf(trial.peak[0]-trial.peak[1])>0.003f)) {
            fault(9); return;
        }
        if (!motor_command(out)) { fault(2); return; }
        for (i=0;i<2;i++) trial.clipped[i]+=trial.at_limit[i];
        for (i=0;i<N;i++) record_peak(&max_cmd[i],out[i]);
        return;
    }
    if (state==DONE && (sw!=DOWN || now-since<500U)) return;
    if (state==READY && sw==UP && motor_sample(&sample,now,0) && capture(&trial,&sample)) {
        memset(max_cmd,0,sizeof(max_cmd));
        memset(max_fb,0,sizeof(max_fb));
        memset(max_dq,0,sizeof(max_dq));
        off_mask=0; attempted=1;
        state=ENABLING; since=now; low_ticks=0;
        if (!motor_switch(1)) fault(2);
        return;
    }
    if (sw==LOST) state=WAIT_RC;
    else if (!motor_sample(&sample,now,0)) state=CHECK;
    else if (!capture(&trial,&sample)) state=POSE;
    else if (sw!=DOWN) state=LOW;
    else {
        if (low_ticks<100) low_ticks++;
        state=low_ticks>=100?READY:LOW;
        if (!motor_query()) fault(2);
        return;
    }
    low_ticks=0;
    if (!motor_query()) fault(2);
}

#ifndef HOST_TEST
static char line[320];
static unsigned cursor;
static void log_status(void)
{
    static const char *const names[]={"RC","CHECK","POSE","LOW","READY","ACK","RUN","STOP","DONE","FAULT"};
    static unsigned alternate;
    if (line[cursor]) return;
    if ((state==FAULT || state==DONE || state==RUN) && (++alternate&1)) {
        snprintf(line,sizeof(line),
            "VMC %s code=%u off=%02X peak10=%d,%d dq100=%d,%d,%d,%d cmdPk=%d,%d,%d,%d fbPk=%d,%d,%d,%d halfMs=%d,%d clipTicks=%u,%u cap10=%d\r\n",
            names[state],code,off_mask,(int)(trial.peak[0]*10000),(int)(trial.peak[1]*10000),
            (int)(max_dq[0]*100/DEG),(int)(max_dq[1]*100/DEG),(int)(max_dq[2]*100/DEG),(int)(max_dq[3]*100/DEG),
            (int)(max_cmd[0]*1000),(int)(max_cmd[1]*1000),(int)(max_cmd[2]*1000),(int)(max_cmd[3]*1000),
            (int)(max_fb[0]*1000),(int)(max_fb[1]*1000),(int)(max_fb[2]*1000),(int)(max_fb[3]*1000),
            trial.half_mm_ms[0],trial.half_mm_ms[1],trial.clipped[0],trial.clipped[1],
            (int)(PULL_LIMIT_N*10));
        cursor=0; return;
    }
    snprintf(line,sizeof(line),
        "VMC %s code=%u ch6=%u q10=%d,%d,%d,%d L10=%d,%d goal10=%d,%d peak10=%d,%d mNm=%d,%d,%d,%d\r\n",
        names[state],code,ch6,(int)(sample.pos[0]*10/DEG),(int)(sample.pos[1]*10/DEG),
        (int)(sample.pos[2]*10/DEG),(int)(sample.pos[3]*10/DEG),
        (int)(trial.length[0]*10000),(int)(trial.length[1]*10000),
        (int)(trial.goal[0]*10000),(int)(trial.goal[1]*10000),
        (int)(trial.peak[0]*10000),(int)(trial.peak[1]*10000),
        state==RUN?(int)(out[0]*1000):0,state==RUN?(int)(out[1]*1000):0,
        state==RUN?(int)(out[2]*1000):0,state==RUN?(int)(out[3]*1000):0);
    cursor=0;
}

void bench_run(int locked)
{
    uint32_t next,tick,period=SystemCoreClock/500U,frames=0;
    lights_init();
    HAL_Delay(40);
    /* Watchdog reset locks out further commands. It cannot cut power
       or guarantee drive shutdown if the bus or controller fails. */
    IWDG1->KR=0xcccc;
    IWDG1->KR=0x5555;
    IWDG1->PR=0;
    IWDG1->RLR=319;
    while (IWDG1->SR) {}
    IWDG1->KR=0xaaaa;
    if (!locked) {
        for (tick=0;tick<120;tick++) {
            HAL_Delay(9); IWDG1->KR=0xaaaa;
            lights_show(CHECK,read_switch(HAL_GetTick()),0,HAL_GetTick());
        }
        motor_init();
    } else { state=FAULT; code=8; }
    next=DWT->CYCCNT+period;
    for (;;) {
        if (line[cursor] && (USART1->ISR & USART_ISR_TXE_TXFNF))
            USART1->TDR=(uint8_t)line[cursor++];
        tick=DWT->CYCCNT;
        if ((int32_t)(tick-next)<0) continue;
        if (tick-next>period/2 && state!=FAULT) { fault(7); next=tick; }
        next+=period;
        step(HAL_GetTick());
        lights_show(state,sw,code,HAL_GetTick());
        if (++frames==25) { log_status(); frames=0; }
        IWDG1->KR=0xaaaa;
    }
}
#endif
