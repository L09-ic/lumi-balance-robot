#ifndef LEG_READBACK_H
#define LEG_READBACK_H
#include <stdint.h>
typedef struct {
    float q[4], delta[4], mm[2], pull[2];
    unsigned valid, unsafe;
} Reading;
void lights_init(void);
void lights_show(const Reading *r,uint32_t now);
void readback_run(void);
#endif
