"""Test the target lights.c pixel path, replacing only timers, strips and ToF input."""
import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path
from verify_full_state import find_gcc,run_gcc

STUB = r'''
#include <assert.h>
typedef struct {unsigned rgb[30];} WS2812_Strip_t;
extern WS2812_Strip_t g_strip_ambient1,g_strip_ambient2;
#define WS2812_StripsInit() ((void)0)
#define WS2812_GetLedCount(strip) 30U
#define WS2812_Show(strip) ((void)0)
static void WS2812_SetPixel(WS2812_Strip_t *s,unsigned i,unsigned r,unsigned g,unsigned b)
{
    assert(i<30);
    s->rgb[i]=r*65536+g*256+b;
}
static void WS2812_SetAll(WS2812_Strip_t *s,unsigned r,unsigned g,unsigned b)
{
    unsigned i;
    for(i=0;i<30;i++) WS2812_SetPixel(s,i,r,g,b);
}
'''
MAIN = r'''
#include "lights.c"
WS2812_Strip_t g_strip_ambient1,g_strip_ambient2;
int Tof_Get(uint8_t ch,TofSample *s)
{
    s->valid=1;
    s->filtered_mm=ch?700:80;
    return 1;
}
static void check(unsigned count,unsigned base,int warning)
{
    int i,j;
    for(i=0;i<2;i++){
        unsigned *rgb=i?g_strip_ambient1.rgb:g_strip_ambient2.rgb;
        unsigned white=0;
        for(j=0;j<30;j++){
            if(warning && (j<5 || j>=25)) {
                assert(rgb[j]==rgb[j<5?0:29]);
                assert(rgb[j]!=base && rgb[j]!=0xc8c8c8);
            } else if(rgb[j]==0xc8c8c8) {
                assert(j>5 && j<24 && rgb[j-1]==base);
                white++;
            } else assert(rgb[j]==base);
        }
        if(warning) assert(rgb[0]!=rgb[29]);
        assert(white==count);
    }
}
int main(void)
{
    unsigned k,t=0;
    lights_init();
    for(k=1;k<=6;k++){
        lights_wait_hint(k,t);
        lights_show(LED_WAIT,RC_LOW,t);
        lights_wait_hint(k,t+749);
        lights_show(LED_WAIT,RC_LOW,t+749);
        check(0,0xff7300,1);
        lights_wait_hint(k,t+750);
        lights_show(LED_WAIT,RC_LOW,t+750);
        check(k,0xff7300,1);
        lights_show(LED_WAIT,RC_HIGH,t+752);
        check(0,0xff7300,1);
        lights_wait_hint(0,t+754);
        lights_show(LED_READY,RC_LOW,t+754);
        check(0,0x0000ff,1);
        lights_show(LED_HOLD,RC_HIGH,t+756);
        check(0,0x00ff00,1);
        lights_show(LED_STOP,RC_LOW,t+758);
        check(0,0xff0000,0);
        t+=1000;
    }
    return 0;
}
'''
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    args=ap.parse_args()
    with tempfile.TemporaryDirectory() as td:
        p=Path(td)
        for name in ('lights.c','lights.h','tof.h','tof_config.h','tof_protocol.c','tof_protocol.h'):
            shutil.copy2(args.src/name,p/name)
        (p/'main.h').write_text('typedef void UART_HandleTypeDef;\n')
        (p/'tim.h').write_text('#define MX_TIM1_Init() ((void)0)\n#define MX_TIM2_Init() ((void)0)\n')
        (p/'ws2812_strips.h').write_text(STUB)
        (p/'check.c').write_text(MAIN)
        run_gcc(find_gcc(),p,['-std=c99','-Wall','-Wextra','-Werror','check.c','tof_protocol.c','-o','check.exe'])
        subprocess.run([str(p/'check.exe')],check=True)
        print('PASS 6 hint counts x 2 strips, timing, CH6, state colours and ToF zones')
