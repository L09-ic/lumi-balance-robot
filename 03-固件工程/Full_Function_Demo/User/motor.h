#ifndef MOTOR_H
#define MOTOR_H
#include "stand.h"

typedef struct {
    uint32_t mode, version, timeout;
    float pmax, vmax, tmax;
    uint32_t tick, reg_tick[6];
    uint16_t p, v;
#ifdef FIXED_R11
    uint16_t tq;
#ifdef FIXED_R12
    float gr;
    uint32_t gr_tick;
    uint8_t gr_seen;
#endif
#endif
    uint8_t err, temp, seen, mask;
} Driver;
extern Driver driver[N];
typedef enum { PASSIVE=0, ALL_ON=1, HUBS_ONLY=2 } DrivePhase;
int hubs_pending(void);
enum { MISSING_STATUS=1, MISSING_REGS=2 };
unsigned motor_missing(int index, uint32_t now, int enabled);
const char *motor_problem(int index, uint32_t now, int enabled);

#ifdef FIXED_R12
float hub_scale(int index);
#endif
void motor_init(void);
void motor_abort(void);
int motor_poll(uint32_t now, int active);
#ifdef FIXED_DIRECT
int motor_poll_fault(void);
#endif
int motor_query(void);
int motor_sample(Sample *s, uint32_t now, DrivePhase phase);
int motor_switch(DrivePhase scope, int enable);
int motor_command(const float out[N], float ramp, int recovery, int landing);
#endif
