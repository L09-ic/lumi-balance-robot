#include "motor.h"
#include "fdcan.h"
#include <string.h>
#include <math.h>

typedef struct { uint8_t bus,id,mst; int8_t sign; } Address;
static const Address addr[N]=MOTOR_LAYOUT;
static FDCAN_HandleTypeDef *const bus[3]={0,&hfdcan1,&hfdcan2};
static const uint8_t rid[]={0x0a,0x0e,9,0x15,0x16,0x17};
Driver driver[N];

/* Preserve which bus failed even if later disable retries also fail. */
static int can_fault;
int motor_poll_fault(void) { return can_fault; }
static int poll_failed(int port,int code)
{
    if (!can_fault) can_fault=10*port+code;
    return 0;
}

void motor_init(void)
{
    FDCAN_FilterTypeDef f={0};
    int i;
    f.IdType=FDCAN_STANDARD_ID;
    f.FilterType=FDCAN_FILTER_MASK;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    for (i=1;i<=2;i++) {
        /* Still in configuration mode after MX_FDCANx_Init. The lower-ID
           replies can win arbitration against the other two commands, so
           automatic retransmission is enabled here (DAR=0). On an unpowered
           or unplugged bus an un-ACKed query then stays in TXBRP; passive
           polling must abort it instead of treating it as a fatal CAN trip. */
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
    if (id==0x7ff) {
        if (data[0]!=addr[i].id || data[1] ||
            !((data[2]==0x33 && len==4) || (data[2]==0xcc && len==8))) return 0;
    } else if (id!=addr[i].id || len!=8) return 0;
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
#ifdef FIXED_R12
    if (slot==36) {
        slot=0;
        req[0]=1; req[2]=0x33; req[3]=0x14;
        return send(LW,0x7ff,req,4) && send(RW,0x7ff,req,4);
    }
#endif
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
#ifdef FIXED_R12
    slot++;
#else
    slot=(slot+1)%36;
#endif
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
#ifdef FIXED_R12
        if (i%3==2 && d[3]==0x14) {
            memcpy(&m->gr,d+4,4);
            m->gr_tick=now;
            m->gr_seen=1;
            return 1;
        }
#endif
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
#ifdef FIXED_R11
    m->tq=((d[4]&15)<<8)|d[5];
#endif
    m->temp=d[6]>d[7]?d[6]:d[7];
    m->tick=now; m->seen=1;
    return !active || (m->err==1 && m->temp<70);
}

/* Poll in the main context, bounded by the hardware FIFO depth. */
/* A passive bus with unpowered or unplugged drives can sit in error passive
   or bus-off. Clear a bus-off so the board can join again when motors return. */
static void recover_bus(int port)
{
    FDCAN_HandleTypeDef *h=bus[port];
    int n;
    if (!(h->Instance->CCCR & FDCAN_CCCR_INIT)) {
        h->Instance->CCCR|=FDCAN_CCCR_INIT;
        for (n=0;n<20000 && !(h->Instance->CCCR & FDCAN_CCCR_INIT);n++) {}
    }
    h->Instance->CCCR&=~FDCAN_CCCR_INIT;
}

int motor_poll(uint32_t now, int active)
{
    int i,n,failed=0;
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[64];
    static uint32_t bo_retry[3];
    static int bo_pending[3];
    can_fault=0;
    for (i=1;i<=2;i++) {
        FDCAN_HandleTypeDef *h=bus[i];
        uint32_t psr=h->Instance->PSR;
        if (psr & FDCAN_PSR_BO) {
            if (active) {
                bo_pending[i]=0;
                bo_retry[i]=0;
                poll_failed(i,1); failed=1;
                continue;
            }
            /* Bus-off recovery needs a normal-mode 129x11 recessive-bit
               sequence; do not restart it every 2 ms tick. */
            if (!bo_pending[i] || now-bo_retry[i]>=100U) {
                recover_bus(i);
                bo_retry[i]=now;
                bo_pending[i]=1;
            }
            poll_failed(i,6); failed=1;
            continue;
        }
        if (bo_pending[i]) {
            bo_pending[i]=0;
            bo_retry[i]=0;
        }
        if (psr & FDCAN_PSR_EP) {
            /* A degraded bus may not arm. In passive standby this is only
               "not ready" (never a latched trip); in active it stops. */
            poll_failed(i,1); failed=1;
        }
        if (h->Instance->IR & FDCAN_IR_RF0L) {
            /* Sticky W1C flag. Clear it or one overflow permanently poisons
               polling, even after the motors and ACKs come back. */
            h->Instance->IR=FDCAN_IR_RF0L;
            if (active) { poll_failed(i,2); failed=1; }
        }
        /* A whole 2 ms slot has elapsed. Do not build a queue of old torque. */
        if (h->Instance->TXBRP) {
            poll_failed(i,3); failed=1;
            /* An un-ACKed frame stays pending with auto-retransmission on.
               Drop it so it cannot hold the FIFO or hide the other bus. */
            if (!active) (void)HAL_FDCAN_AbortTxRequest(h,h->Instance->TXBRP);
        }
        n=HAL_FDCAN_GetRxFifoFillLevel(h,FDCAN_RX_FIFO0);
        while (n-->0) {
            if (HAL_FDCAN_GetRxMessage(h,FDCAN_RX_FIFO0,&rx,data)!=HAL_OK ||
                rx.IdType!=FDCAN_STANDARD_ID || rx.RxFrameType!=FDCAN_DATA_FRAME ||
                rx.DataLength!=8) { poll_failed(i,4); failed=1; break; }
            if (!decode(i,rx.Identifier,data,now,active)) {
                poll_failed(i,5); failed=1; break;
            }
        }
    }
    return !failed;
}

static int valid_ranges(const Driver *m, int wheel)
{
    /* Select one complete profile. ARMCC 5.06u5 reused the VMAX comparison
       flags for the TMAX ternary and compared both hubs against 20. */
    static const float profile[2][3]={{12.5f,30.f,20.f},{12.5f,200.f,10.f}};
    const float *expected=profile[wheel];
    return m->pmax==expected[0] && m->vmax==expected[1] && m->tmax==expected[2];
}

#ifdef FIXED_R12
/* GR register describes the driver's velocity and torque conversion.
   The encoder angle is on the rotor, independent of configured GR. */
float hub_scale(int index)
{
    return driver[index].gr/HUB_MECH_GR;
}
#endif

/* A single new register reply must not refresh five older values. */
unsigned motor_missing(int index, uint32_t now, int enabled)
{
    const Driver *m=&driver[index];
    unsigned k,missing=0;
    if (!m->seen || now-m->tick>(enabled?6U:24U)) missing|=MISSING_STATUS;
    if (m->mask!=63U) missing|=MISSING_REGS;
#ifdef FIXED_R12
    if (index%3==2 && (!m->gr_seen || (!enabled && now-m->gr_tick>160U)))
        missing|=MISSING_REGS;
#endif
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
#ifdef FIXED_R12
    if (wheel && !(fabsf(m->gr-HUB_MECH_GR)<0.01f ||
                   fabsf(m->gr-HUB_STOCK_GR)<0.01f)) return "HUB_GR";
#endif
    if (m->mode!=1) return "MODE";
    /* This fixture has a separate physical disconnect and TIMEOUT=0.
       A lost bus can leave the last torque active. No driver writes. */
    if (m->timeout!=0 && (m->timeout<200 || m->timeout>1000)) return "TIMEOUT";
    if (!valid_ranges(m,wheel)) return "RANGE";
    if (m->version!=(wheel?0x30323636U:0x31323035U)) return "VERSION";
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
#ifdef FIXED_R12
        if (wheel) s->vel[i]*=hub_scale(i);
#endif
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

int motor_command(const float out[N], float ramp, int recovery, int landing)
{
    const float normal_cap=landing==MOTOR_JUMP ? JUMP_PEAK :
                          landing==JUMP_RECOVER ? LANDING_JOINT_CAP :
                          landing==MOTOR_RIGHTING ? RISE_JOINT_CAP :
                          landing ? LANDING_JOINT_CAP : JOINT_CAP;
    /* Pure MIT feed-forward. Both 12-bit gains are exactly zero. */
    uint8_t data[8]={0x80,0,0x80,0,0,0,0,0};
    int i,code,floor_code;
    for (i=0;i<N;i++) {
        float joint_cap=((landing & MOTOR_STAIRS) && (landing & (1<<(i/3)))) ?
                        STAIR_JOINT_CAP : normal_cap;
        float t=addr[i].sign*out[i]*ramp;
        float wire_cap=WHEEL_CAP;
        float phys_cap=(i%3==2)?WHEEL_CAP:joint_cap;
#if defined(FIXED_R13) || defined(FIXED_R14) || defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
        if (i==LW) {
            if (t>0.f) phys_cap=R13_LEFT_FWD_CAP;
#if defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
            else if (t<0.f) phys_cap=R15_LEFT_BWD_CAP;
#endif
        }
#endif
#ifdef FIXED_R20
        if (i==RW) phys_cap=R20_RIGHT_CAP;
#endif
        if (recovery && i%3==2) phys_cap=driver[i].tmax/hub_scale(i);
        if (!(fabsf(t)<=phys_cap)) return 0;
#ifdef FIXED_R12
        if (i%3==2) {
            t*=hub_scale(i);
            /* R13 equalises the left gearbox's direction-dependent drag with
               a low-speed left bias; only left-forward gets extra wire room. */
#if defined(FIXED_R13) || defined(FIXED_R14) || defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
            if (i==LW && t>0.f) wire_cap=R13_LEFT_FWD_CAP*hub_scale(i);
#if defined(FIXED_R15) || defined(FIXED_R16) || defined(FIXED_R17)
            else if (i==LW && t<0.f) wire_cap=R15_LEFT_BWD_CAP*hub_scale(i);
#endif
#endif
#ifdef FIXED_R20
            if (i==RW) wire_cap=R20_RIGHT_CAP*hub_scale(i);
#endif
            if (recovery) wire_cap=driver[i].tmax;
            if (!(fabsf(t)<=wire_cap+0.00001f)) return 0;
        }
#endif
        code=(int)((1+t/driver[i].tmax)*2047.5f+0.5f);
        /* Round toward the interior when the nearest code exceeds the cap. */
        floor_code=(int)ceilf((1-((i%3==2)?wire_cap:joint_cap)/driver[i].tmax)*2047.5f);
        if (code<floor_code) code=floor_code;
        if (code>4095-floor_code) code=4095-floor_code;
        data[6]=code>>8; data[7]=code&255;
        if (!send(i,addr[i].id,data,8)) return 0;
    }
    return 1;
}
