/* Simulate only board I/O. Run the production parser, interlocks and MIT encoder. */
#include "motor.c"
#include "stand.c"
#include "lights.c"
#include "ws2812.c"

static int enabled[N], fault, count, disabled;
static int pending[N], hub_enables, hip_enables;
int enabled_hubs(void) {return hub_enables;}
int enabled_hips(void) {return hip_enables;}
static float effort[N];
#ifdef FIXED_R12
/* Default: left driver reports stock GR. 44/45 model matched drivers. */
static float mock_ratio(int i) {
    if (fault==42 && i==LW) return 0.f;
    if (fault==43 && i==LW) return 7.f;
    if (fault==44) return 15.76470588f;
    if (fault==45) return 19.20320856f;
    return (i==LW)?19.20320856f:15.76470588f;
}
#ifdef FIXED_R31
float probe_load(float weight,float crawl,float load)
{
    Balance b;
    memset(&b,0,sizeof(b));
    b.near_origin=weight;
    b.crawl=crawl;
    b.load=load;
    return fixed_load(&b,0.f,.12f,0.f);
}
float probe_sync(float *out,float blend,float yaw,float wz,float velocity_diff,float assist_diff)
{
    Balance b;
    Sample s;
    memset(&b,0,sizeof(b));
    memset(&s,0,sizeof(s));
    b.near_origin=blend;
    b.yaw=yaw;
    s.imu.wz=wz;
    b.rolling[0]=velocity_diff;
    b.assist[0]=assist_diff;
    return fixed_sync(&b,&s,out);
}
#endif
#ifdef FIXED_R37
void probe_pair(float *io)
{
    Balance b;
    Sample s;
    float out[N]={0};
    int i;
    memset(&b,0,sizeof(b));
    memset(&s,0,sizeof(s));
    b.near_origin=io[4];
#ifdef FIXED_R38
    b.pitch_trend=io[11];
    s.imu.wy=io[12];
#endif
    for (i=0;i<2;i++) {
        int w=3*i+2;
        out[w]=b.request[i]=io[i];
        s.vel[w]=b.rolling[i]=io[i+2];
        b.slow_speed[i]=fabsf(io[i+2]);
        b.assist[i]=io[i+5];
    }
    fixed_assist(&b,&s,out);
#ifdef FIXED_R38
    io[11]=b.pitch_trend;
#endif
    for (i=0;i<2;i++) {
        io[7+i]=b.assist[i];
        io[9+i]=b.pair_cut[i];
    }
}
#endif
#ifdef FIXED_R36
void probe_breakaway(float *io)
{
    Balance b;
    Sample s;
    float out[N]={0};
    memset(&b,0,sizeof(b));
    memset(&s,0,sizeof(s));
    b.request[0]=io[0]; b.request[1]=io[1];
    b.rolling[0]=io[2]; b.rolling[1]=io[3];
    b.slow_speed[0]=fabsf(io[2]); b.slow_speed[1]=fabsf(io[3]);
    b.yaw=io[4]; b.near_origin=io[5]; b.speed=io[6];
    out[LW]=io[7]; out[RW]=io[8];
    io[9]=fixed_sync(&b,&s,out);
    io[10]=b.transfer_request; io[11]=b.transfer;
    io[12]=out[LW]; io[13]=out[RW];
}
#endif
#ifdef FIXED_R42
/* Inputs use the real update order: fixed_assist updates filtered speeds
   before fixed_sync. Compare two identical frames with and without history. */
void probe_launch(float *io)
{
    Balance b,old;
    Sample s;
    float a[N]={0},c[N]={0};
    memset(&b,0,sizeof(b));
    memset(&s,0,sizeof(s));
    b.settle=io[0]; b.near_origin=io[1]; b.yaw=io[2];
    b.request[0]=io[3]; b.request[1]=io[4];
    b.rolling[0]=s.vel[LW]=io[5]; b.rolling[1]=s.vel[RW]=io[6];
    b.slow_speed[0]=fabsf(io[5]); b.slow_speed[1]=fabsf(io[6]);
    b.assist[0]=io[7]; b.assist[1]=io[8];
    a[LW]=c[LW]=io[9]; a[RW]=c[RW]=io[10];
    old=b;
    b.pause_ticks=(uint8_t)io[11]; b.launch_ticks=(uint8_t)io[12];
    io[13]=fixed_sync(&old,&s,c);
    io[14]=fixed_sync(&b,&s,a);
    io[15]=a[LW]; io[16]=a[RW];
    io[17]=b.pause_ticks; io[18]=b.launch_ticks;
    io[19]=b.transfer_request; io[20]=b.transfer;
}

/* Feed logged R41 values to the production window and attenuation code. */
void replay_launch(float *io)
{
    static Balance b;
    Sample s;
    memset(&s,0,sizeof(s));
    if (io[0]) memset(&b,0,sizeof(b));
    b.settle=1.f; b.near_origin=io[1];
    s.vel[LW]=io[2]; s.vel[RW]=io[3];
    b.slow_speed[0]+=.25f*(fabsf(io[2])-b.slow_speed[0]);
    b.slow_speed[1]+=.25f*(fabsf(io[3])-b.slow_speed[1]);
    launch_window(&b,&s);
    b.transfer_request=io[4];
    b.request[0]=io[5]; /* sign from filtered left request */
    io[9]=b.near_origin>0.f?b.near_origin*launch_relief(&b,io[6]/b.near_origin,io[7],io[8]):0.f;
}
#endif
float read_speed(int i) {return sample.vel[i];}
float read_path(void) {return bal.path;}
#ifdef FIXED_R41
void set_estimated_path(float x) {bal.path=x;}
#endif
#ifdef FIXED_R39
float read_early_speed(void) {return bal.early_speed;}
#endif
float read_torque(int i) {return torque[i];}
#endif
static Sample *input;
ImuDiag imu_diag;
#ifdef FIXED_HOST
#include "attitude_filter.h"
static int with_acc;
static float acc[3];
static Attitude estimate;
void set_acc(float x,float y,float z) {
#ifdef FIXED_R11
    if (!with_acc) imu_diag.bias_delta=0;
#endif
    acc[0]=x; acc[1]=y; acc[2]=z; with_acc=1;
}
void motion_trace(float *t) {
    t[0]=bal.path; t[1]=bal.speed; t[2]=sample.imu.pitch;
#ifdef FIXED_R10
    t[3]=bal.compensation; t[4]=bal.trim;
#endif
}
#endif
void Error_Handler(void) { abort(); }
int imu_init(void) {return 1;}
int imu_calibrate(void) {return 1;}
#ifdef FIXED_R40
static float boot_z;
void mock_boot_z(float z) {boot_z=z;}
float read_z(void) {return sample.imu.wz;}
float idle_z(void) {return yaw_idle.valid?yaw_idle.applied:boot_z;}
unsigned idle_valid(void) {return yaw_idle.valid;}
void imu_bias(float out[3]) {out[0]=out[1]=0; out[2]=boot_z;}
#else
void imu_bias(float out[3]) {out[0]=out[1]=out[2]=0;}
#endif
int imu_sample(Attitude *a)
{
    *a=input->imu;
#ifdef FIXED_R40
    imu_diag.gyro[0]=a->wx; imu_diag.gyro[1]=a->wy; imu_diag.gyro[2]=a->wz;
    a->wz-=boot_z+imu_diag.z_delta;
    for (int j=0;j<3;j++) imu_diag.acc[j]=with_acc?acc[j]:(j==2?1.f:0.f);
#endif
#ifdef FIXED_HOST
    if (state!=HOLD && state!=ENABLING) with_acc=0;
    if (with_acc) {
        float g2=acc[0]*acc[0]+acc[1]*acc[1]+acc[2]*acc[2];
        if (g2<0.16f || g2>6.25f || acc[2]<0.2f) return 0;
        if (state==HOLD) {
            a->pitch=estimate.pitch; a->roll=estimate.roll;
            attitude_update(a,acc,g2);
        }
        estimate=*a;
    }
#endif
    if (fault==5) imu_diag.fault=IMU_STALE;
    return fault!=5;
}

static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *tx,uint8_t *d)
{
    int i,id=tx->Identifier==0x7ff?d[0]:(int)tx->Identifier;
    for (i=0;i<N;i++) if (bus[addr[i].bus]==h && addr[i].id==id) break;
    assert(i<N);
    if (tx->Identifier==0x7ff) {
        assert(!hot && (d[2]==0x33 || d[2]==0xcc));
        assert(tx->DataLength==(d[2]==0x33?4U:8U) && !pending[i]);
        pending[i]=d[2]==0x33?d[3]:-1;
        return 0;
    }
    assert(hot && tx->DataLength==8);
    if (d[0]==255) {
        assert(!memcmp(d,"\xff\xff\xff\xff\xff\xff\xff",7));
        assert(d[7]==252 || d[7]==253);
        enabled[i]=d[7]==252;
        if (enabled[i]) {
            assert(state==ENABLING && arm_switch==RC_HIGH);
            if (i%3==2) hub_enables++;
            else {assert(hot==ALL_ON); hip_enables++;}
        }
        if (!enabled[i]) {effort[i]=0; disabled++;}
    } else {
        assert(state==HOLD && enabled[i] && !d[5] && !d[4] && !d[3] && d[6]<16);
        effort[i]=addr[i].sign*((((d[6]<<8)|d[7])*2.f/4095)-1)*driver[i].tmax;
#ifdef FIXED_HOST
#ifdef FIXED_R22
        /* R17/R20 caps are shaft-side limits. Check the encoded frame
           against the actual GR and again after conversion to the plant. */
        float max_t=i==LW?.70f:(i==RW?.56f:JOINT_CAP);
        float scale=i%3==2?mock_ratio(i)/15.76470588f:1.f;
        assert(fabsf(effort[i])<=max_t*scale+1.e-5f);
#else
        assert(fabsf(effort[i])<=(i%3==2?WHEEL_CAP:JOINT_CAP));
#endif
#ifdef FIXED_R12
        if (i%3==2) effort[i]*=15.76470588f/mock_ratio(i);
#ifdef FIXED_R22
        assert(fabsf(effort[i])<=max_t+1.e-5f);
#endif
#endif
#endif
        count++;
    }
    return 0;
}

static void feed(int i)
{
    const Address *a=&addr[i];
    uint8_t d[8]={a->id,0,0x33};
    float map[]={12.5f,i%3==2?45:30,i%3==2?10:20};
    uint32_t values[]={fault==6?2:1,i%3==2?0x30323636:0x30303031,fault==7?0:400};
    int p,v;
    /* New recovery cases: 33 models an error-passive bus with no feedback;
       34 drops only RW during the first all-six enable attempt. */
    if (fault==4 || fault==33 || fault==35 || fault==36) { pending[i]=0; return; }
    if (fault==34 && i==RW && hot==ALL_ON && state==ENABLING && disabled==0) return;
    if (fault==40 && i==RW && state==ENABLING && now_ms-since<10U) return;
#ifdef FIXED_HOST
    values[1]=i%3==2?0x30323636U:0x31323035U;
    values[2]=fault==7?1:0;
    map[1]=i%3==2?200.f:30.f;
    if (fault==26 && i==LA) values[1]=0x31323034U;
    if (fault==27 && i==RW) map[1]=150;
    if (fault==28 && i==LA) map[2]=10;
    if (fault==31 && i==LW) map[2]=20;
    if (fault==32 && i==RW) map[2]=20;
    if (!hot && fault==2 && i%3==2 && pending[i]<0) { pending[i]=0; return; }
    if (state==TRIPPED && i==RW && (fault==29 || (fault==30 && attempts<3))) return;
#endif
    if (hot==HUBS_ONLY && i%3!=2) return;
    if (!hot) {
        int reg=pending[i];
        pending[i]=0;
        if (!reg) return;
        /* Mixed losses. Drop only one register from LE while others refresh. */
        if (fault==13 && ((i==LA && reg<0) || (i==LE && reg==0x16) || i==RW)) return;
        if (fault==14 && reg<0) return;
        if (fault>=15 && i%3==2) {
            if (reg<0 && (fault!=16 || i==LW)) return;
            if (fault==17 && i==RW) values[1]=0x30303031;
#ifdef FIXED_HOST
            if (fault==18) values[2]=1;
#else
            if (fault==18) values[2]=0;
#endif
            if (fault==19 && reg==0x17 && i==RW) return;
        }
        if (fault==20 && i==LA && reg<0) return;
#ifdef FIXED_R12
        if (reg==0x14) {
            float gr=mock_ratio(i);
            assert(i==LW || i==RW);
            if (fault==41 && i==LW) return;
            d[3]=reg;
            memcpy(d+4,&gr,4);
            assert(decode(a->bus,a->mst,d,now_ms,0));
            return;
        }
#endif
        if (reg>0) {
            int k=0;
            while (k<6 && rid[k]!=reg) k++;
            assert(k<6);
            d[3]=reg;
            if (k<3) memcpy(d+4,values+k,4); else memcpy(d+4,map+k-3,4);
            assert(decode(a->bus,a->mst,d,now_ms,0));
            return;
        }
    }
    if (i==RW && ((fault==21 && hot==HUBS_ONLY) ||
                  (fault==22 && hot==ALL_ON))) return;
    if ((fault==1 && i==LA) || (fault==8 && i==RW && hot)) return;
    d[0]|=enabled[i]<<4;
    p=lroundf((1+a->sign*input->pos[i]/map[0])*32767.5f);
    v=lroundf((1+a->sign*input->vel[i]/map[1])*2047.5f);
#ifdef FIXED_R12
    if (i%3==2) {
        float angle=remainderf(a->sign*input->pos[i]*15.76470588f,25.f);
        float speed=a->sign*input->vel[i]*15.76470588f/fmaxf(1.f,mock_ratio(i));
        p=lroundf((1+angle/12.5f)*32767.5f);
        v=lroundf((1+speed/200.f)*2047.5f);
    }
#endif
    d[1]=p>>8; d[2]=p; d[3]=v>>4; d[4]=v<<4; d[5]=0; d[6]=d[7]=30;
    assert(decode(a->bus,a->mst,d,now_ms,state==TRIPPED?0:hot));
}

int run_tick(Sample *in,float *out,int sw,int command,int error)
{
    input=in; now_ms+=2; fault=error; count=0;
    remote.tick=now_ms-(fault==2?80:0);
    remote.flags=fault==3?8:0;
    /* Physical channel numbers are deliberately independent of ARM_CHANNEL. */
    remote.ch[4]=(now_ms/600)%3==0?172:((now_ms/600)%3==1?992:1811);
    remote.ch[5]=sw;
    if (now_ms==2) lights_init();
#ifdef FIXED_HOST
    if (state!=TRIPPED || hot) for (int i=0;i<N;i++) feed(i);
#else
    if (state!=TRIPPED) for (int i=0;i<N;i++) feed(i);
#endif
    if (command) {
        fake.ISR=USART_ISR_RXNE_RXFNE;
        fake.RDR='!';
        USART1_IRQHandler();
        console();
        fake.ISR=0;
    }
    if (fault==39) {
        fake.ISR=USART_ISR_ORE;
        USART1_IRQHandler();
        fake.ISR=0;
    }
    port[0].PSR=fault==4?FDCAN_PSR_BO:(fault==33||fault==37?FDCAN_PSR_EP:0);
    port[1].PSR=0;
    port[0].TXBRP=fault==35?1:0;
    port[0].IR=(fault==36||fault==38)?FDCAN_IR_RF0L:0;
    step(now_ms);
    lights_show(indicator,arm_switch,now_ms);
    assert(!memcmp(pixels[0],pixels[1],sizeof(pixels[0])));
    assert(!memcmp(pwm[0],pwm[1],sizeof(pwm[0])));
    assert(!side[0].busy && !side[1].busy);
    assert(count==(state==HOLD?6:0));
    if (state==TRIPPED && hot) assert(disabled>=(hot==HUBS_ONLY?2:6));
    memcpy(out,effort,sizeof(effort));
    return state;
}

unsigned balance_bytes(void) { return sizeof(Balance); }
const char *status_text(void) { return reason; }
#ifdef FIXED_HOST
#ifdef FIXED_R10
const char *next_motion(void) {
    report[cursor]=0;
    replay_motion();
    return report+cursor;
}
#endif
unsigned off_status(void) { return off_mask; }
unsigned stop_attempts(void) { return attempts; }
unsigned elapsed_ms(void) { return elapsed; }
const char *last_report(void) { report[cursor]=0; telemetry(now_ms); return report; }
#endif

int led_pixel(int i)
{
    const uint8_t *p=&pixels[0][i*3];
    return p[0]*65536+p[1]*256+p[2];
}

#ifndef FIXED_HOST
void show_imu_code(int code)
{
    imu_diag.fault=(ImuFault)code;
    now_ms+=25;
    lights_show(LED_IMU,RC_HIGH,now_ms);
    assert(!memcmp(pixels[0],pixels[1],sizeof(pixels[0])));
}

void show_calibration(int waiting,unsigned n)
{
    imu_diag.waiting=(ImuFault)waiting;
    imu_diag.stable=n;
    now_ms+=25;
    lights_show(LED_CAL,RC_LOW,now_ms);
    assert(!memcmp(pixels[0],pixels[1],sizeof(pixels[0])));
}
#endif
