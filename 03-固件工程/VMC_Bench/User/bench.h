#ifndef BENCH_H
#define BENCH_H
#include <stdint.h>
enum { N=4 };
#define DEG 0.01745329252f
#define TORQUE_LIMIT 0.58f
#define PULL_LIMIT_N 13.0f
#define DURATION_MS 1800U
typedef struct { float pos[N],vel[N],feedback[N]; } Sample;
typedef struct {
    float l, angle, la, le, ba, be, dl, db;
} Leg;
typedef struct {
    float home[N], l0[2], b0[2], length[2], peak[2],goal[2];
    int half_mm_ms[2]; /* First measured 0.5 mm contraction, -1 if never reached. */
    unsigned clipped[2],at_limit[2];
} Trial;
typedef enum { WAIT_RC, CHECK, POSE, LOW, READY, ENABLING, RUN, STOPPING, DONE, FAULT } Stage;
typedef enum { LOST, DOWN, OTHER, UP } Switch;
int solve(Leg *r,const Sample *s,int n);
int capture(Trial *trial,const Sample *s);
int vmc(Trial *trial,const Sample *s,unsigned ms,float out[N]);
extern Trial trial;
void lights_init(void);
void lights_show(Stage stage,Switch sw,unsigned code,uint32_t now);
extern unsigned off_mask;
void bench_run(int locked);
#endif
