/* Wheel_Breakaway R1: no-instrument left/right wheel breakaway comparison.
 *
 * Only the two wheel hubs (CAN ID 1 on FDCAN1/FDCAN2) are enabled. Hips are
 * explicitly kept disabled. No Gr register is written, no balance or IMU code
 * is linked. A slow physical-equivalent torque ramp is applied to one wheel at
 * a time while both wheels are off the ground; rotor motion and driver torque
 * feedback determine the breakaway point. CH6 must be LOW at boot and then
 * HIGH to start; returning it LOW immediately stops and disables all motors.
 */
#include "main.h"
#include "fdcan.h"
#include "usart.h"
#include "dma.h"
#include "sbus.h"
#include <stdio.h>
#include <string.h>

void SystemClock_Config(void);

#define GR_MECH        (268.f/17.f)  /* confirmed mechanical ratio */
#define MAX_PHYS_NM    0.80f         /* physical-equivalent ramp ceiling */
#define STEP_PHYS_NM   0.01f         /* 10 mN m per 100 ms */
#define MAX_WIRE_NM    1.20f         /* hard wire torque ceiling for bench */
#define HOLD_LOOPS     10            /* 10 x 10 ms */
#define LOOP_MS        10
#define MOVE_ROTOR_RAD 0.80f         /* rotor rad: ~2.9 deg at the wheel */
#define MOVE_SPEED_RAD 1.00f         /* driver-config output rad/s */
#define ARM_CHANNEL    6U            /* same CH6 two-position switch as R12 */

typedef struct {
    uint16_t p, v, tq;
    uint8_t err, temp, seen;
    uint32_t tick;
} Hub;

static Hub hub[2];
static FDCAN_HandleTypeDef *const hbus[2] = {&hfdcan2, &hfdcan1}; /* LW, RW */
static const char *const hname[2] = {"LW", "RW"};
static float kscale[2], pmax[2], vmax[2], tmax[2], maxphys[2];
static unsigned rc_channel;
static int stop_requested;

typedef enum { SW_LOST = 0, SW_LOW, SW_MID, SW_HIGH } SwitchPos;

static void rails_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    GPIOC->BSRR = GPIO_PIN_15; /* external 5 V for the SBUS receiver */
    gpio.Pin = GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOC, &gpio);
}

static SwitchPos read_switch(void)
{
    sbus_frame_t rc;
    SBUS_Poll();
    if (!SBUS_GetLatest(&rc) || HAL_GetTick() - rc.tick > 60U || (rc.flags & 12U)) {
        rc_channel = 0;
        return SW_LOST;
    }
    rc_channel = rc.ch[ARM_CHANNEL - 1U];
    if (rc_channel >= 100U && rc_channel < 500U) return SW_LOW;
    if (rc_channel > 1500U && rc_channel < 1950U) return SW_HIGH;
    return SW_MID;
}

static const char *switch_name(SwitchPos s)
{
    return s == SW_LOW ? "LOW" : s == SW_HIGH ? "HIGH" : s == SW_MID ? "MID" : "LOST";
}

static void wait_ch6_low(void)
{
    uint32_t t0 = HAL_GetTick();
    for (;;) {
        SwitchPos s = read_switch();
        if (s == SW_LOW) return;
        if (HAL_GetTick() - t0 >= 1000U) {
            printf("WAIT CH6 LOW (now %s, ch6=%u)\r\n", switch_name(s), rc_channel);
            t0 = HAL_GetTick();
        }
        HAL_Delay(20);
    }
}

static void wait_ch6_high(void)
{
    uint32_t t0 = HAL_GetTick();
    for (;;) {
        SwitchPos s = read_switch();
        if (s == SW_HIGH) return;
        if (HAL_GetTick() - t0 >= 1000U) {
            printf("WAIT CH6 HIGH (now %s, ch6=%u)\r\n", switch_name(s), rc_channel);
            t0 = HAL_GetTick();
        }
        HAL_Delay(20);
    }
}

static float absf_(float x) { return x < 0.f ? -x : x; }

static void flush_tx(FDCAN_HandleTypeDef *h)
{
    if (h->Instance->TXBRP)
        (void)HAL_FDCAN_AbortTxRequest(h, h->Instance->TXBRP);
}

static int send_frame(FDCAN_HandleTypeDef *h, uint32_t id, const uint8_t *d, uint32_t len)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    tx.Identifier = id;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.DataLength = (len == 4) ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8;
    return HAL_FDCAN_AddMessageToTxFifoQ(h, &tx, (uint8_t *)d) == HAL_OK;
}

static void start_bus(FDCAN_HandleTypeDef *h)
{
    FDCAN_FilterTypeDef f = {0};
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterType = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID2 = 0x7ff;
    SET_BIT(h->Instance->CCCR, FDCAN_CCCR_DAR);
    if (HAL_FDCAN_ConfigFilter(h, &f) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT,
            FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(h) != HAL_OK) Error_Handler();
}

/* Hips stay disabled; wheel IDs are 1, hip IDs are 6 and 8 on both buses. */
static void disable_all(void)
{
    static const uint8_t ids[3] = {1, 6, 8};
    uint8_t d[8] = {255, 255, 255, 255, 255, 255, 255, 253};
    int i;
    for (i = 0; i < 3; ++i) {
        flush_tx(&hfdcan1);
        flush_tx(&hfdcan2);
        (void)send_frame(&hfdcan1, ids[i], d, 8);
        (void)send_frame(&hfdcan2, ids[i], d, 8);
    }
    HAL_Delay(30);
}

static int read_reg(int side, uint8_t reg, uint32_t *bits, float *value)
{
    FDCAN_HandleTypeDef *h = hbus[side];
    FDCAN_RxHeaderTypeDef rx;
    uint8_t req[4] = {1, 0, 0x33, reg};
    uint8_t d[8];
    uint32_t t0;
    flush_tx(h);
    if (!send_frame(h, 0x7ff, req, 4)) return 0;
    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < 200U) {
        if (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) == 0) {
            HAL_Delay(1);
            continue;
        }
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx, d) != HAL_OK) continue;
        if (rx.Identifier == 0 && rx.IdType == FDCAN_STANDARD_ID &&
            rx.DataLength == FDCAN_DLC_BYTES_8 &&
            d[0] == 1 && d[1] == 0 && d[2] == 0x33 && d[3] == reg) {
            memcpy(bits, d + 4, 4);
            memcpy(value, d + 4, 4);
            return 1;
        }
    }
    return 0;
}

static int read_config(void)
{
    int s;
    for (s = 0; s < 2; ++s) {
        uint32_t b;
        float g, p, v, t;
        if (!read_reg(s, 0x14, &b, &g) ||
            !read_reg(s, 0x15, &b, &p) ||
            !read_reg(s, 0x16, &b, &v) ||
            !read_reg(s, 0x17, &b, &t)) {
            printf("CONFIG FAIL %s (no Gr/PMAX/VMAX/TMAX reply)\r\n", hname[s]);
            return 0;
        }
        if (!(g > 1.f && g < 100.f) || !(p > 0.1f) || !(v > 0.1f) || !(t > 0.1f)) {
            printf("CONFIG FAIL %s bad register values\r\n", hname[s]);
            return 0;
        }
        kscale[s] = g / GR_MECH;
        pmax[s] = p;
        vmax[s] = v;
        tmax[s] = t;
        maxphys[s] = MAX_PHYS_NM;
        if (maxphys[s] * kscale[s] > MAX_WIRE_NM)
            maxphys[s] = MAX_WIRE_NM / kscale[s];
        printf("CONFIG %s Gr1e5=%ld k1e3=%ld P1e3=%ld V1e3=%ld T1e3=%ld max_mNm=%ld\r\n",
               hname[s], (long)(g * 100000.f + 0.5f),
               (long)(kscale[s] * 1000.f + 0.5f),
               (long)(p * 1000.f + 0.5f),
               (long)(v * 1000.f + 0.5f),
               (long)(t * 1000.f + 0.5f),
               (long)(maxphys[s] * 1000.f + 0.5f));
    }
    return 1;
}

static void poll_status(void)
{
    int s;
    for (s = 0; s < 2; ++s) {
        FDCAN_HandleTypeDef *h = hbus[s];
        FDCAN_RxHeaderTypeDef rx;
        uint8_t d[8];
        while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0) {
            if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx, d) != HAL_OK) break;
            if (rx.Identifier != 0 || rx.IdType != FDCAN_STANDARD_ID ||
                rx.DataLength != FDCAN_DLC_BYTES_8) continue;
            /* register reply with ID 1 is not a feedback frame */
            if (d[0] == 1 && d[1] == 0 && d[2] == 0x33) continue;
            if ((d[0] & 0x0f) != 1) continue;
            hub[s].err = d[0] >> 4;
            hub[s].p = (uint16_t)((d[1] << 8) | d[2]);
            hub[s].v = (uint16_t)((d[3] << 4) | (d[4] >> 4));
            hub[s].tq = (uint16_t)(((d[4] & 15) << 8) | d[5]);
            hub[s].temp = d[6] > d[7] ? d[6] : d[7];
            hub[s].seen = 1;
            hub[s].tick = HAL_GetTick();
        }
    }
}

static int query_status(int side)
{
    uint8_t q[8] = {1, 0, 0xcc, 0, 0, 0, 0, 0};
    return send_frame(hbus[side], 0x7ff, q, 8);
}

static float pos_rad(int s)
{
    return ((float)hub[s].p * (2.f / 65535.f) - 1.f) * pmax[s];
}

static float vel_cfg(int s)
{
    return ((float)hub[s].v * (2.f / 4095.f) - 1.f) * vmax[s];
}

static float tq_wire(int s)
{
    return ((float)hub[s].tq * (2.f / 4095.f) - 1.f) * tmax[s];
}

/* Pure MIT feed-forward: position/velocity at center, Kp=Kd=0, torque in
   bytes 6..7. The driver converts wire torque to output torque using its own
   configured Gr, so this bench applies command physical * k. */
static int send_mit(int side, float phys)
{
    float wire = phys * kscale[side];
    int code;
    uint8_t d[8] = {0x80, 0, 0x80, 0, 0, 0, 0, 0};
    if (wire > MAX_WIRE_NM) wire = MAX_WIRE_NM;
    if (wire < -MAX_WIRE_NM) wire = -MAX_WIRE_NM;
    code = (int)((1.f + wire / tmax[side]) * 2047.5f + 0.5f);
    if (code < 0) code = 0;
    if (code > 4095) code = 4095;
    d[6] = (uint8_t)(code >> 8);
    d[7] = (uint8_t)(code & 255);
    return send_frame(hbus[side], 1, d, 8);
}

static void command_wheels(float lphys, float rphys)
{
    flush_tx(&hfdcan1);
    flush_tx(&hfdcan2);
    (void)send_mit(0, lphys);
    (void)send_mit(1, rphys);
    (void)query_status(0);
    (void)query_status(1);
}

static int enable_wheels(void)
{
    uint8_t en[8] = {255, 255, 255, 255, 255, 255, 255, 252};
    uint32_t t0 = HAL_GetTick();
    int t;
    for (t = 0; t < 2; ++t) {
        hub[t].seen = 0;
        hub[t].err = 0;
    }
    while (HAL_GetTick() - t0 < 1000U) {
        if (read_switch() != SW_HIGH) return 0;
        flush_tx(&hfdcan1);
        flush_tx(&hfdcan2);
        (void)send_frame(&hfdcan1, 1, en, 8);
        (void)send_frame(&hfdcan2, 1, en, 8);
        (void)query_status(0);
        (void)query_status(1);
        HAL_Delay(20);
        poll_status();
        if (hub[0].seen && hub[1].seen && hub[0].err == 1 && hub[1].err == 1)
            return 1;
    }
    printf("ENABLE FAIL LW seen=%u err=%u RW seen=%u err=%u\r\n",
           (unsigned)hub[0].seen, (unsigned)hub[0].err,
           (unsigned)hub[1].seen, (unsigned)hub[1].err);
    return 0;
}

static int wait_rest(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    int stable = 0;
    while (HAL_GetTick() - t0 < timeout_ms) {
        command_wheels(0.f, 0.f);
        HAL_Delay(LOOP_MS);
        poll_status();
        if (hub[0].seen && hub[1].seen &&
            absf_(vel_cfg(0)) < 0.35f && absf_(vel_cfg(1)) < 0.35f) {
            if (++stable >= 5) return 1;
        } else {
            stable = 0;
        }
    }
    return 0;
}

/* Cut torque, then gently brake the tested free wheel if it is still coasting. */
static void stop_wheel(int side)
{
    int t;
    float v;
    command_wheels(0.f, 0.f);
    if (read_switch() != SW_HIGH) return;
    for (t = 0; t < 8; ++t) {
        HAL_Delay(LOOP_MS);
        poll_status();
    }
    v = vel_cfg(side);
    if (absf_(v) > 0.35f) {
        float brake = (v > 0.f ? -1.f : 1.f) * 0.15f;
        uint32_t t0 = HAL_GetTick();
        while (HAL_GetTick() - t0 < 1500U) {
            if (read_switch() != SW_HIGH) break;
            command_wheels(side == 0 ? brake : 0.f, side == 1 ? brake : 0.f);
            HAL_Delay(LOOP_MS);
            poll_status();
            if (absf_(vel_cfg(side)) < 0.25f) break;
        }
    }
    command_wheels(0.f, 0.f);
    HAL_Delay(100);
    poll_status();
}

static void run_case(int side, int dir)
{
    int steps = (int)(maxphys[side] / STEP_PHYS_NM + 0.5f);
    int s, hold, moved = 0, abort = 0;
    float p0, cmd = 0.f, delta = 0.f, v = 0.f;
    float max_delta = 0.f, last_v = 0.f;
    char ds = dir > 0 ? '+' : '-';

    if (read_switch() != SW_HIGH) {
        stop_requested = 1;
        printf("CASE %s %c STOP CH6 not HIGH\r\n", hname[side], ds);
        return;
    }
    if (!wait_rest(1500U)) {
        if (read_switch() != SW_HIGH) stop_requested = 1;
        printf("CASE %s %c SKIP wheel not at rest\r\n", hname[side], ds);
        return;
    }
    poll_status();
    p0 = pos_rad(side);
    last_v = vel_cfg(side);

    for (s = 1; s <= steps && !moved; ++s) {
        cmd = (float)dir * (float)s * STEP_PHYS_NM;
        if (cmd * kscale[side] > MAX_WIRE_NM + 0.0001f) break;
        for (hold = 0; hold < HOLD_LOOPS; ++hold) {
            int ok = 1;
            if (read_switch() != SW_HIGH) {
                stop_requested = 1;
                abort = 1;
                break;
            }
            flush_tx(&hfdcan1);
            flush_tx(&hfdcan2);
            if (side == 0) {
                ok &= send_mit(0, cmd);
                ok &= send_mit(1, 0.f);
            } else {
                ok &= send_mit(0, 0.f);
                ok &= send_mit(1, cmd);
            }
            ok &= query_status(0);
            ok &= query_status(1);
            if (!ok) {
                abort = 1;
                break;
            }
            HAL_Delay(LOOP_MS);
            poll_status();
            if (HAL_GetTick() - hub[0].tick > 200U ||
                HAL_GetTick() - hub[1].tick > 200U) {
                abort = 1;
                break;
            }
            if (!hub[side].seen) continue;
            delta = pos_rad(side) - p0;
            if (delta > pmax[side]) delta -= 2.f * pmax[side];
            if (delta < -pmax[side]) delta += 2.f * pmax[side];
            v = vel_cfg(side);
            last_v = v;
            if (absf_(delta) > max_delta) max_delta = absf_(delta);
            if (absf_(delta) > MOVE_ROTOR_RAD || absf_(v) > MOVE_SPEED_RAD) {
                moved = 1;
                break;
            }
        }
        if (abort || moved) break;
        if (s % 10 == 0)
            printf("PROGRESS %s %c %ld mNm\r\n", hname[side], ds,
                   (long)(cmd * 1000.f));
    }

    if (abort) {
        if (stop_requested)
            printf("CASE %s %c STOP CH6 released\r\n", hname[side], ds);
        else {
            stop_requested = 1;
            printf("CASE %s %c ABORT CAN send or feedback timeout\r\n", hname[side], ds);
        }
        command_wheels(0.f, 0.f);
        return;
    }
    if (moved) {
        float fbw = tq_wire(side);
        float fbp = fbw / kscale[side];
        printf("RESULT %s %c BREAK phys_cmd=%ld wire_cmd=%ld fb_phys=%ld fb_wire=%ld rotor=%ld speed=%ld step=%d/%d\r\n",
               hname[side], ds,
               (long)(cmd * 1000.f),
               (long)(cmd * kscale[side] * 1000.f),
               (long)(fbp * 1000.f),
               (long)(fbw * 1000.f),
               (long)(delta * 1000.f),
               (long)(v * kscale[side] * 1000.f),
               s, steps);
        stop_wheel(side);
    } else {
        printf("RESULT %s %c STALL max_phys=%ld mNm max_wire=%ld mNm max_rotor=%ld mrad last_speed=%ld mrad/s step=%d/%d\r\n",
               hname[side], ds,
               (long)(cmd * 1000.f),
               (long)(cmd * kscale[side] * 1000.f),
               (long)(max_delta * 1000.f),
               (long)(last_v * kscale[side] * 1000.f),
               s - 1, steps);
        command_wheels(0.f, 0.f);
        HAL_Delay(200);
    }
}

int main(void)
{
    SCB_EnableICache();
    HAL_Init();
    SystemClock_Config();
    rails_init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_UART5_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    if ((uint32_t)SBUS_GetRxBuffer() < 0x24000000U ||
        (uint32_t)SBUS_GetRxBuffer() >= 0x24050000U) Error_Handler();
    SBUS_Start();
    start_bus(&hfdcan1);
    start_bus(&hfdcan2);

    for (;;) {
        disable_all();
        HAL_Delay(150);
        printf("\r\nWHEEL BREAKAWAY R1 (CH6 trigger)\r\n");
        printf("Support chassis; BOTH wheels off ground; motor power ON.\r\n");
        printf("Hips stay disabled; Gr is read only.\r\n");
        printf("CH6 LOW first, then HIGH to start; LOW during test stops.\r\n");
        wait_ch6_low();
        printf("CH6 LOW: ready. Flip CH6 HIGH to start; LOW stops.\r\n");
        wait_ch6_high();
        stop_requested = 0;

        disable_all();
        HAL_Delay(50);
        if (read_switch() != SW_HIGH) {
            disable_all();
            continue;
        }
        if (!read_config()) {
            disable_all();
            continue;
        }
        if (read_switch() != SW_HIGH) {
            disable_all();
            continue;
        }
        if (!enable_wheels()) {
            disable_all();
            continue;
        }
        printf("ENABLED: zero torque, settling\r\n");
        command_wheels(0.f, 0.f);
        HAL_Delay(300);
        poll_status();

        run_case(0, 1);   /* LW + */
        if (!stop_requested) run_case(1, 1);   /* RW + */
        if (!stop_requested) run_case(0, -1);  /* LW - */
        if (!stop_requested) run_case(1, -1);  /* RW - */

        command_wheels(0.f, 0.f);
        HAL_Delay(200);
        disable_all();
        if (stop_requested)
            printf("STOPPED: CH6 low/lost or CAN abort; wheels disabled. Return CH6 LOW, then HIGH to repeat.\r\n");
        else
            printf("DONE: wheels disabled. Return CH6 LOW, then HIGH to repeat.\r\n");
        HAL_Delay(300);
    }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;      /* 80 MHz FDCAN kernel clock */
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
    Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
