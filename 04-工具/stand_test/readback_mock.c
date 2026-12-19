/* Offline only. Compile beside the Leg_Readback sources and mock headers. */
#define HOST_TEST
#include "readback.c"
#include "lights.c"
#include "ws2812.c"

static int lift;
static unsigned frames;
void Error_Handler(void) { abort(); }

static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *tx,uint8_t *d)
{
    int side=h==&hfdcan2?0:1;
    int i=side? (d[0]==8?2:3):(d[0]==6?0:1);
    uint8_t rx[8]={0};
    const unsigned home[]={33737,31646,31660,33745};
    const int diff[]={150,-146,-147,150}; /* ~5 mm inward */
    assert(tx->Identifier==0x7ff && !d[1] && (d[0]==6 || d[0]==8));
    assert(!d[4] && !d[5] && !d[6] && !d[7]);
    frames++;
    rx[0]=d[0];
    if (d[2]==0xcc) {
        assert(tx->DataLength==8 && !d[3]);
        unsigned p=home[i]+(side==lift?diff[i]:0);
        rx[1]=p>>8;rx[2]=p;
    } else {
        assert(d[2]==0x33 && tx->DataLength==4);
        assert(d[3]==10 || d[3]==14 || d[3]==21);
        uint32_t value=d[3]==10?1U:d[3]==14?825372725U:0x41480000U;
        rx[2]=d[2];rx[3]=d[3];
        memcpy(rx+4,&value,4);
    }
    decode(side?1:2,d[0]==6?3:4,rx,now_ms);
    return HAL_OK;
}

int main(void)
{
    Reading r;
    (void)fake;
    start_can();
    lights_init();
    now_ms=0xffffff00U;
    for (lift=-1;lift<=1;lift++) {
        for (int i=0;i<60;i++) {
            now_ms+=4;
            assert(receive(now_ms) && query());
            measure(&r,now_ms);
            lights_show(&r,now_ms);
        }
        assert(r.valid==15 && !r.unsafe);
        assert(!memcmp(pixels[0],pixels[1],sizeof(pixels[0])));
        for (int side=0;side<2;side++) {
            assert(fabsf(r.pull[side]-(side==lift?5:0))<.05f);
            for (int n=2*side;n<2*side+2;n++) {
                unsigned k=3*(4+6*n);
                if (side==lift) assert(pixels[0][k+1]==255 && pixels[0][k]==0);
                else assert(pixels[0][k+2]==96);
            }
        }
        printf("lift side %d: %.3f, %.3f mm\n",lift,r.pull[0],r.pull[1]);
    }
    joint[1].version=0;
    measure(&r,now_ms);
    assert(r.valid==13);
    measure(&r,now_ms+220);
    assert(!r.valid);
    uint8_t bad[8]={0x16};
    decode(2,3,bad,now_ms);
    measure(&r,now_ms);
    assert(!r.valid && r.unsafe);
    printf("PASS %u read-only requests, side mapping, LEDs, stale/invalid/active status\n",frames);
    return 0;
}
