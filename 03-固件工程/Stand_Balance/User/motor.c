#include "motor.h"
#include "fdcan.h"
#include <string.h>
#include <math.h>

typedef struct { uint8_t bus,id,mst; int8_t sign; } Address;
static const Address addr[N]=MOTOR_LAYOUT;
static FDCAN_HandleTypeDef *const bus[3]={0,&hfdcan1,&hfdcan2};
static const uint8_t rid[]={0x0a,0x0e,9,0x15,0x16,0x17};
Driver driver[N];

void motor_init(void)
{
    FDCAN_FilterTypeDef f={0};
    int i;
    f.IdType=FDCAN_STANDARD_ID;
    f.FilterType=FDCAN_FILTER_MASK;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    for (i=1;i<=2;i++) {
        /* Still in configuration mode after MX_FDCANx_Init. The lower-ID
           replies can win arbitration against the other two commands. */
        CLEAR_BIT(bus[i]->Instance->CCCR,FDCAN_CCCR_DAR);
        if (HAL_FDCAN_ConfigFilter(bus[i],&f)!=HAL_OK ||
            HAL_FDCAN_ConfigGlobalFilter(bus[i],FDCAN_REJECT,FDCAN_REJECT,
                FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK ||
            HAL_FDCAN_Start(bus[i])!=HAL_OK) Error_Handler();
    }
}

static int send(int i, int id, uint8_t *data, int len)
{
    FDCAN_TxHeaderTypeDef tx={0};
    tx.Identifier=id;
    tx.IdType=FDCAN_STANDARD_ID;
    tx.TxFrameType=FDCAN_DATA_FRAME;
    tx.FDFormat=FDCAN_CLASSIC_CAN;
    tx.DataLength=len;
    return HAL_FDCAN_AddMessageToTxFifoQ(bus[addr[i].bus],&tx,data)==HAL_OK;
}

/* One read request per bus per tick. Separate register and feedback slots. */
int motor_query(void)
{
    static int slot;
    int i,j=slot/2;
    uint8_t req[8]={0};
    for (i=j%3;i<N;i+=3) {
        req[0]=addr[i].id;
        if (slot%2==0) {
            req[2]=0xcc;
            if (!send(i,0x7ff,req,8)) return 0;
        } else {
            req[2]=0x33; req[3]=rid[j/3];
            if (!send(i,0x7ff,req,4)) return 0;
        }
    }
    slot=(slot+1)%36;
    return 1;
}

static int decode(int port, uint32_t id, const uint8_t *d, uint32_t now, int active)
{
    int i,k;
    Driver *m;
    for (i=0;i<N;i++) if (addr[i].bus==port && addr[i].mst==id) break;
    if (i==N || (d[0]&15)!=addr[i].id) return 0;
    m=&driver[i];
    if (d[0]==addr[i].id && !d[1] && d[2]==0x33) {
        if (active) return 0;
        for (k=0;k<6;k++) if (d[3]==rid[k]) break;
        if (k==6) return 0;
        switch (k) {
            case 0: memcpy(&m->mode,d+4,4); break;
            case 1: memcpy(&m->version,d+4,4); break;
            case 2: memcpy(&m->timeout,d+4,4); break;
            case 3: memcpy(&m->pmax,d+4,4); break;
            case 4: memcpy(&m->vmax,d+4,4); break;
            case 5: memcpy(&m->tmax,d+4,4); break;
        }
        m->mask|=(1U<<k);
        m->reg_tick[k]=now;
        return 1;
    }
    m->err=d[0]>>4;
    m->p=(d[1]<<8)|d[2];
    m->v=(d[3]<<4)|(d[4]>>4);
    m->temp=d[6]>d[7]?d[6]:d[7];
    m->tick=now; m->seen=1;
    return !active || (m->err==1 && m->temp<70);
}

/* Poll in the main context, bounded by the hardware FIFO depth. */
int motor_poll(uint32_t now, int active)
{
    int i,n;
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[64];
    for (i=1;i<=2;i++) {
        if (bus[i]->Instance->PSR & (FDCAN_PSR_BO|FDCAN_PSR_EP)) return 0;
        if (bus[i]->Instance->IR & FDCAN_IR_RF0L) return 0;
        /* A whole 2 ms slot has elapsed. Do not build a queue of old torque. */
        if (bus[i]->Instance->TXBRP) return 0;
        n=HAL_FDCAN_GetRxFifoFillLevel(bus[i],FDCAN_RX_FIFO0);
        while (n-->0) {
            if (HAL_FDCAN_GetRxMessage(bus[i],FDCAN_RX_FIFO0,&rx,data)!=HAL_OK ||
                rx.IdType!=FDCAN_STANDARD_ID || rx.RxFrameType!=FDCAN_DATA_FRAME ||
                rx.DataLength!=8 || !decode(i,rx.Identifier,data,now,active)) return 0;
        }
    }
    return 1;
}

static int valid_ranges(const Driver *m, int wheel)
{
    return m->pmax>=3 && m->pmax<=100 && m->vmax>=10 && m->vmax<=150 &&
           m->tmax>= (wheel?WHEEL_CAP:JOINT_CAP) && m->tmax<=50;
}

/* A single new register reply must not refresh five older values. */
unsigned motor_missing(int index, uint32_t now, int enabled)
{
    const Driver *m=&driver[index];
    unsigned k,missing=0;
    if (!m->seen || now-m->tick>(enabled?6U:24U)) missing|=MISSING_STATUS;
    if (m->mask!=63U) missing|=MISSING_REGS;
    if (!enabled) {
        for (k=0;k<6;k++)
            if (now-m->reg_tick[k]>160U) missing|=MISSING_REGS;
    }
    return missing;
}

/* Verify all six register replies even for hubs silent on status reads. */
static const char *setup_problem(int index, uint32_t now, int enabled)
{
    const Driver *m=&driver[index];
    int wheel=index%3==2;
    unsigned missing=motor_missing(index,now,enabled);
    if (missing&MISSING_REGS) return "REGISTERS";
    if (m->mode!=1) return "MODE";
    if (m->timeout<200 || m->timeout>1000) return "TIMEOUT";
    if (!valid_ranges(m,wheel)) return "RANGE";
    if (wheel ? m->version!=0x30323636U :
        (!m->version || m->version!=driver[LA].version)) return "VERSION";
    return NULL;
}

const char *motor_problem(int index, uint32_t now, int enabled)
{
    const Driver *m=&driver[index];
    const char *problem=setup_problem(index,now,enabled);
    if (problem) return problem;
    if (!m->seen || now-m->tick>(enabled?6U:24U)) return "FEEDBACK";
    if (m->err!=enabled) return "STATE";
    if (m->temp>=70) return "TEMP";
    return NULL;
}

/* This pair of 6620 hubs answers register reads but can stay silent on
   0xCC. Never accept a previously responding hub going stale or a lone loss. */
int hubs_pending(void)
{
    return !driver[LW].seen && !driver[RW].seen &&
           driver[LW].version==0x30323636U && driver[RW].version==0x30323636U;
}

int motor_sample(Sample *s, uint32_t now, DrivePhase phase)
{
    int ok=1,i;
    for (i=0;i<N;i++) {
        const Driver *m=&driver[i];
        int wheel=i%3==2;
        int enabled=phase==ALL_ON || (phase==HUBS_ONLY && wheel);
        if (phase==PASSIVE && wheel && hubs_pending()) {
            if (setup_problem(i,now,0)) ok=0;
            continue;
        }
        if (motor_problem(i,now,enabled)) ok=0;
        if (!m->seen || !valid_ranges(m,wheel)) continue;
        s->pos[i]=addr[i].sign*((float)m->p*(2.0f/65535)-1)*m->pmax;
        s->vel[i]=addr[i].sign*((float)m->v*(2.0f/4095)-1)*m->vmax;
    }
    return ok;
}

/* Abort queued commands before stopping. No zero/store/clear commands. */
void motor_abort(void)
{
    int i;
    for (i=1;i<=2;i++)
        (void)HAL_FDCAN_AbortTxRequest(bus[i],bus[i]->Instance->TXBRP);
}

int motor_switch(DrivePhase scope, int enable)
{
    uint8_t data[8]={255,255,255,255,255,255,255,253};
    int i,ok=1;
    if (enable) data[7]=252;
    for (i=0;i<N;i++) {
        if (scope==HUBS_ONLY && i%3!=2) continue;
        if (enable) driver[i].seen=0; /* require a new ACK from each drive */
        if (!send(i,addr[i].id,data,8)) {
            if (enable) return 0;
            ok=0; /* still attempt to disable every other drive */
        }
    }
    return ok;
}

int motor_command(const float out[N], float ramp)
{
    /* Pure MIT feed-forward. Both 12-bit gains are exactly zero. */
    uint8_t data[8]={0x80,0,0x80,0,0,0,0,0};
    int i,code;
    for (i=0;i<N;i++) {
        float t=addr[i].sign*out[i]*ramp;
        if (!(fabsf(t)<=(i%3==2?WHEEL_CAP:JOINT_CAP))) return 0;
        code=(int)((1+t/driver[i].tmax)*2047.5f+0.5f);
        if (code<0 || code>4095) return 0;
        data[6]=code>>8; data[7]=code&255;
        if (!send(i,addr[i].id,data,8)) return 0;
    }
    return 1;
}
