/* Host adapter. Only replace peripheral I/O, retain packet encoding and checks. */
#define HOST_TEST
#include "motor.c"
#include "bench.c"
#include "lights.c"
#include "ws2812.c"

static int enabled[N],pending[N],torques,disable_requests;
static float actual[N];
void Error_Handler(void) { abort(); }
static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *tx,uint8_t *d)
{
    int id=tx->Identifier==0x7ff?d[0]:(int)tx->Identifier;
    assert(id==6 || id==8);
    int i=h==&hfdcan2?(id==6?0:1):(id==8?2:3);
    if (tx->Identifier==0x7ff) {
        assert(sw!=UP || state==LOW || state==CHECK || state==POSE);
        assert(!enabled[i] && (d[2]==0x33 || d[2]==0xcc));
        pending[i]=d[2]==0x33?d[3]:-1;
        return 0;
    }
    assert(tx->DataLength==8);
    if (d[0]==255) {
        assert(!memcmp(d,"\xff\xff\xff\xff\xff\xff\xff",7));
        assert((d[7]==252 && state==ENABLING && sw==UP) || (d[7]==253 && (state==STOPPING || state==FAULT)));
        if (d[7]==253) disable_requests++;
        enabled[i]=d[7]==252;
        actual[i]=0;
    } else {
        assert(state==RUN && sw==UP && enabled[i] && !d[3] && !d[4] && !d[5] && d[6]<16);
        actual[i]=(i<2?1:-1)*(((d[6]<<8)|d[7])*40.f/4095-20);
        assert(fabsf(actual[i])<=TORQUE_LIMIT);
        torques++;
    }
    pending[i]=-1;
    return 0;
}
int tick(float *in,float *outp,int ch,int error)
{
    (void)fake;
    now_ms+=2;
    remote.ch[5]=ch; remote.ch[4]=(now_ms/100)%2?1811:192;
    remote.tick=now_ms-(error==1?80:0);
    remote.flags=error==2?4:0;
    if (now_ms==2) lights_init();
    torques=0;
    for (int i=0;i<N;i++) {
        int req=pending[i];pending[i]=0;
        if (!req || (error==3 && i==1)) continue;
        int id[]={6,8,8,6},mst[]={3,4,4,3};
        uint8_t d[8]={(uint8_t)id[i],0,0x33};
        if (req>0) {
            uint32_t regs[]={1,error==4?0:825372725,0};
            float map[]={12.5f,30,20};
            int k=0;
            while (k<6 && rid[k]!=req) k++;
            assert(k<6);
            d[3]=req;
            if (k<3) memcpy(d+4,regs+k,4); else memcpy(d+4,map+k-3,4);
        } else {
            int sign=i<2?1:-1;
            int p=lroundf((1+sign*in[i]/12.5f)*32767.5f);
            int v=lroundf((1+sign*in[i+4]/30)*2047.5f);
            d[0]|=enabled[i]<<4;
            d[1]=p>>8;d[2]=p;d[3]=v>>4;d[4]=v<<4;d[6]=28;
            int tq=lroundf((1+sign*actual[i]/20)*2047.5f);
            d[4]|=tq>>8;d[5]=tq&255;
        }
        assert(decode(i<2?2:1,mst[i],d,now_ms,state==RUN || state==ENABLING));
    }
    step(now_ms);
    lights_show(state,sw,code,now_ms);
    assert(!memcmp(pixels[0],pixels[1],sizeof(pixels[0])));
    assert(!memcmp(pwm[0],pwm[1],sizeof(pwm[0])));
    assert(torques==(state==RUN?4:0));
    if (state==FAULT && attempted) assert(disable_requests>=4);
    memcpy(outp,actual,sizeof(actual));
    return state;
}
int why(void) {return code;}
int half_ms(int i) {return trial.half_mm_ms[i];}
int clipped_ticks(int i) {return (int)trial.clipped[i];}
int off_status(void) {return off_mask;}
int disable_count(void) {return disable_requests;}
int logged(int i) {return fabsf(max_cmd[i])>.2f && fabsf(max_fb[i])>.2f;}

int bar_count(int side_index)
{
    int count=0;
    for (int j=0;j<10;j++) {
        uint8_t *rgb=&pixels[0][3*(side_index?16+j:13-j)];
        count+=rgb[0]==255 && rgb[1]==255 && rgb[2]==255;
    }
    return count;
}
