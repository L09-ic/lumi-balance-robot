/* Static measurement only. No control, driver enable/disable or register writes. */
#include "readback.h"
#include "fdcan.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifndef HOST_TEST
#include "usart.h"
#endif

typedef struct { uint8_t bus,id,mst; int8_t sign; uint16_t home; } Address;
/* Encoder counts recorded while hanging on 2026-12-15. Not encoder offsets. */
static const Address addr[4]={
    {2,6,3,1,33737}, {2,8,4,1,31646}, {1,8,4,-1,31660}, {1,6,3,-1,33745}
};
static FDCAN_HandleTypeDef *const bus[3]={0,&hfdcan1,&hfdcan2};
static const uint8_t rid[]={0x0a,0x0e,0x15};
typedef struct {
    uint32_t mode,version,last[4];
    float pmax;
    unsigned seen,raw;
} Feedback;
static Feedback joint[4];
static unsigned unsafe;
static void start_can(void)
{
    FDCAN_FilterTypeDef f={0};
    int i;
    f.IdType=FDCAN_STANDARD_ID;
    f.FilterType=FDCAN_FILTER_MASK;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    for (i=1;i<=2;i++) {
        if (HAL_FDCAN_ConfigFilter(bus[i],&f)!=HAL_OK ||
            HAL_FDCAN_ConfigGlobalFilter(bus[i],FDCAN_REJECT,FDCAN_REJECT,
                FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK ||
            HAL_FDCAN_Start(bus[i])!=HAL_OK) Error_Handler();
    }
}

/* Only TX site, ID fixed at 0x7ff. Even slots poll status, odd slots
   read mode, firmware or position scale. No remote switch input. */
static int query(void)
{
    static unsigned slot;
    unsigned i;
    FDCAN_TxHeaderTypeDef tx={0};
    uint8_t d[8]={0};
    tx.Identifier=0x7ff;
    tx.IdType=FDCAN_STANDARD_ID;
    tx.TxFrameType=FDCAN_DATA_FRAME;
    tx.FDFormat=FDCAN_CLASSIC_CAN;
    tx.DataLength=(slot&1)?4:8;
    d[2]=(slot&1)?0x33:0xcc;
    if (slot&1) d[3]=rid[slot/4];
    for (i=(slot/2)%2;i<4;i+=2) {
        d[0]=addr[i].id;
        if (HAL_FDCAN_AddMessageToTxFifoQ(bus[addr[i].bus],&tx,d)!=HAL_OK) return 0;
    }
    slot=(slot+1)%12;
    return 1;
}

static void decode(unsigned port,unsigned id,const uint8_t d[8],uint32_t now)
{
    unsigned i,k;
    Feedback *f;
    for (i=0;i<4;i++) if (addr[i].bus==port && addr[i].mst==id) break;
    if (i==4) return;
    if ((d[0]&15)!=addr[i].id || (d[0]>>4)!=0) { unsafe=1; return; }
    f=&joint[i];
    if (!d[1] && d[2]==0x33) {
        for (k=0;k<3;k++) if (rid[k]==d[3]) break;
        if (k==3) return;
        if (k==0) memcpy(&f->mode,d+4,4);
        else if (k==1) memcpy(&f->version,d+4,4);
        else memcpy(&f->pmax,d+4,4);
    } else {
        k=3; f->raw=((unsigned)d[1]<<8)|d[2];
    }
    f->seen|=1U<<k;
    f->last[k]=now;
}

static int receive(uint32_t now)
{
    unsigned port,n;
    for (port=1;port<=2;port++) {
        FDCAN_HandleTypeDef *h=bus[port];
        if ((h->Instance->PSR&(FDCAN_PSR_BO|FDCAN_PSR_EP)) ||
            (h->Instance->IR&FDCAN_IR_RF0L) || h->Instance->TXBRP) return 0;
        n=HAL_FDCAN_GetRxFifoFillLevel(h,FDCAN_RX_FIFO0);
        while (n--) {
            FDCAN_RxHeaderTypeDef rx;
            uint8_t data[64];
            if (HAL_FDCAN_GetRxMessage(h,FDCAN_RX_FIFO0,&rx,data)!=HAL_OK ||
                rx.IdType!=FDCAN_STANDARD_ID || rx.RxFrameType!=FDCAN_DATA_FRAME ||
                rx.DataLength!=8) return 0;
            decode(port,rx.Identifier,data,now);
        }
    }
    return 1;
}

/* Distance OC in mm. Same downward intersection as the VMC model. */
static float length_mm(float qa,float qe)
{
    float a=-90*sinf(qa),b=90*cosf(qa),c=-90*sinf(qe),d=90*cosf(qe);
    float dx=95+c-a,dz=d-b;
    float h=sqrtf(25600/(dx*dx+dz*dz)-0.25f);
    float x=(a+c)*0.5f-h*dz,z=(b+d)*0.5f+h*dx;
    return sqrtf(x*x+z*z);
}

static void measure(Reading *r,uint32_t now)
{
    unsigned i,j;
    const float scale=25.f/65535;
    memset(r,0,sizeof(*r));
    r->unsafe=unsafe;
    if (unsafe) return;
    for (i=0;i<4;i++) {
        Feedback *f=&joint[i];
        if (f->seen!=15 || f->version!=0x31323035U || f->mode!=1 || f->pmax!=12.5f) continue;
        for (j=0;j<4;j++) if (now-f->last[j]>(j==3?60U:200U)) break;
        if (j!=4) continue;
        r->q[i]=addr[i].sign*(f->raw*scale-12.5f);
        r->delta[i]=addr[i].sign*((int)f->raw-addr[i].home)*scale;
        if (!(fabsf(r->delta[i])<0.35f)) continue;
        r->valid|=1U<<i;
    }
    for (i=0;i<2;i++) {
        j=2*i;
        if (((r->valid>>j)&3U)!=3) continue;
        r->mm[i]=length_mm(r->q[j],r->q[j+1]);
        r->pull[i]=length_mm(r->q[j]-r->delta[j],r->q[j+1]-r->delta[j+1])-r->mm[i];
    }
}

#ifndef HOST_TEST
void readback_run(void)
{
    Reading r;
    uint32_t now,last=0;
    lights_init();
    HAL_Delay(1100);
    start_can();
    for (;;) {
        HAL_Delay(3);
        now=HAL_GetTick();
        if (!unsafe && (!receive(now) || (!unsafe && !query()))) unsafe=1;
        measure(&r,now);
        lights_show(&r,now);
        if (now-last>=100) {
            last=now;
            printf("READONLY bad=%u valid=%02X raw=%u,%u,%u,%u dq100=%d,%d,%d,%d L10=%d,%d pull10=%d,%d\r\n",
                r.unsafe,r.valid,joint[0].raw,joint[1].raw,joint[2].raw,joint[3].raw,
                (int)(r.delta[0]*5729.578f),(int)(r.delta[1]*5729.578f),
                (int)(r.delta[2]*5729.578f),(int)(r.delta[3]*5729.578f),
                (int)(r.mm[0]*10),(int)(r.mm[1]*10),(int)(r.pull[0]*10),(int)(r.pull[1]*10));
        }
    }
}
#endif
