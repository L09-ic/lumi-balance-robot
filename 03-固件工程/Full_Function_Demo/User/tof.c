#include "tof.h"
#include "tof_config.h"
#include "usart.h"
#include "buzzer.h"
#include <string.h>

typedef struct
{
    UART_HandleTypeDef *huart;
    TofParser parser;
    uint8_t rx_byte;
    uint16_t last_mm;
    uint16_t filtered_mm;
    uint8_t last_conf;
    uint32_t last_ok_tick;
    uint8_t have_frame;
    uint32_t uart_errors;
} TofChannel;

static TofChannel s_ch[2];
static uint8_t s_alert_active[2];
static uint32_t s_alert_start[2];
static uint8_t s_beep_on;

static int channel_for_uart(const UART_HandleTypeDef *h)
{
    if (h == 0) return -1;
    if (h->Instance == UART7)
        return TOF_UART7_IS_FRONT ? (int)TOF_CH_FRONT : (int)TOF_CH_REAR;
    if (h->Instance == USART10)
        return TOF_UART7_IS_FRONT ? (int)TOF_CH_REAR : (int)TOF_CH_FRONT;
    return -1;
}

static void rx_start(int ch)
{
    if (ch < 0 || ch > 1 || s_ch[ch].huart == 0) return;
    if (HAL_UART_Receive_IT(s_ch[ch].huart, &s_ch[ch].rx_byte, 1U) != HAL_OK)
    {
        s_ch[ch].uart_errors++;
    }
}

void Tof_Init(void)
{
    memset(s_ch, 0, sizeof(s_ch));
    memset(s_alert_active, 0, sizeof(s_alert_active));
    memset(s_alert_start, 0, sizeof(s_alert_start));
    s_beep_on = 0U;

    if (TOF_UART7_IS_FRONT)
    {
        s_ch[TOF_CH_FRONT].huart = &huart7;
        s_ch[TOF_CH_REAR].huart = &huart10;
    }
    else
    {
        s_ch[TOF_CH_FRONT].huart = &huart10;
        s_ch[TOF_CH_REAR].huart = &huart7;
    }
    TofParser_Reset(&s_ch[0].parser);
    TofParser_Reset(&s_ch[1].parser);

    rx_start(TOF_CH_FRONT);
    rx_start(TOF_CH_REAR);
}

int Tof_Get(uint8_t channel, TofSample *out)
{
    TofChannel *c;
    uint32_t now;
    uint32_t age;

    if (out == 0) return 0;
    memset(out, 0, sizeof(*out));
    if (channel > 1U) return 0;
    c = &s_ch[channel];

    out->distance_mm = c->last_mm;
    out->filtered_mm = c->filtered_mm;
    out->confidence = c->last_conf;
    out->frames = c->parser.frames_ok;
    out->bad_frames = c->parser.frames_bad;
    out->bytes = c->parser.bytes;
    out->uart_errors = c->uart_errors;
    if (!c->have_frame)
    {
        out->age_ms = 0xFFFFFFFFUL;
        return 0;
    }

    now = HAL_GetTick();
    age = now - c->last_ok_tick;
    out->age_ms = age;
    out->online = (age <= TOF_SENSOR_TIMEOUT_MS) ? 1U : 0U;
    out->valid = (out->online &&
                  c->last_mm >= TOF_DIST_MIN_MM && c->last_mm <= TOF_DIST_MAX_MM &&
                  c->last_conf >= TOF_CONF_MIN && c->last_conf <= TOF_CONF_MAX) ? 1U : 0U;
    return out->online ? 1 : 0;
}

/* HAL UART receive-complete callback (interrupt context).  Only UART7 and
 * USART10 use HAL_UART_Receive_IT in this project; UART5/SBUS uses the DMA
 * idle path (HAL_UARTEx_RxEventCallback in sbus.c). */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    int ch = channel_for_uart(huart);
    TofChannel *c;
    uint16_t mm;
    uint8_t conf;

    if (ch < 0) return;
    c = &s_ch[ch];
    if (TofParser_Feed(&c->parser, c->rx_byte, &mm, &conf))
    {
        if (!c->have_frame)
            c->filtered_mm = mm;
        else
            c->filtered_mm = (uint16_t)(((uint32_t)c->filtered_mm + mm + 1U) / 2U);
        c->last_mm = mm;
        c->last_conf = conf;
        c->last_ok_tick = HAL_GetTick();
        c->have_frame = 1U;
    }
    rx_start(ch);
}

void Tof_OnUartError(UART_HandleTypeDef *huart)
{
    int ch = channel_for_uart(huart);

    if (ch < 0) return;
    s_ch[ch].uart_errors++;
    /* Drop the stale result immediately; a single bad byte must not keep an
     * old obstacle alarm alive.  The next good frame restores it. */
    s_ch[ch].have_frame = 0U;
    (void)HAL_UART_AbortReceive_IT(huart);
    rx_start(ch);
}

void Tof_UpdateAlert(int enabled, uint32_t now)
{
    uint8_t ch;
    uint8_t any=0U,have_start=0U;
    uint16_t nearest=0xFFFFU;
    uint32_t start=0U;

    for (ch=0U; ch<2U; ch++)
    {
        TofSample s;
        int online;
        uint16_t d;

        if (!enabled || (ch==TOF_CH_REAR && TOF_REAR_BUZZER_ENABLE==0U))
        {
            s_alert_active[ch]=0U;
            continue;
        }
        online=Tof_Get(ch,&s);
        if (!online || !s.valid)
        {
            s_alert_active[ch]=0U;
            continue;
        }
        d=s.distance_mm;
        if (d <= TOF_FRONT_ALERT_ENTER_MM)
        {
            if (!s_alert_active[ch])
            {
                s_alert_active[ch]=1U;
                s_alert_start[ch]=now;
            }
        }
        else if (d > TOF_FRONT_ALERT_EXIT_MM)
        {
            s_alert_active[ch]=0U;
        }
        if (!s_alert_active[ch]) continue;

        any=1U;
        if (!have_start || (int32_t)(s_alert_start[ch]-start)<0)
        {
            start=s_alert_start[ch];
            have_start=1U;
        }
        if (d<nearest) nearest=d;
    }

    if (!any)
    {
        if (s_beep_on)
        {
            Buzzer_Off();
            s_beep_on=0U;
        }
        return;
    }

    if (Tof_BuzzerPhase(now-start, nearest))
    {
        Buzzer_Tone(TOF_BEEP_HZ);
        s_beep_on=1U;
    }
    else
    {
        Buzzer_Off();
        s_beep_on=0U;
    }
}
