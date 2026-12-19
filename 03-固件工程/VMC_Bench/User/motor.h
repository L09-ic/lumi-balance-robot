#ifndef MOTOR_H
#define MOTOR_H
#include "bench.h"

typedef struct {
    uint32_t mode, version, timeout;
    float pmax, vmax, tmax;
    uint32_t tick, reg_tick[6];
    uint16_t p, v, tq;
    uint8_t err, temp, seen, mask;
} Driver;
extern Driver driver[N];
void motor_init(void);
void motor_abort(void);
int motor_poll(uint32_t now,int active);
int motor_query(void);
int motor_sample(Sample *s,uint32_t now,int enabled);
int motor_switch(int enable);
int motor_command(const float out[N]);
#endif
