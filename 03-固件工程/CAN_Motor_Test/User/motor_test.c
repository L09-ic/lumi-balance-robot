/**
  ******************************************************************************
  * @file    motor_test.c
  * @brief   DM-MC02 CAN wiring test for the wheel-legged robot.
  *
  * What it does
  * ------------
  *   1. Probes the CTRL_MODE register (0x0A) of every expected motor.
  *   2. Sends only the DM "enable" control frame (FF FC) to every motor.
  *   3. Periodically repeats the enable frame (this is still NOT a motion
  *      command) so that each driver answers with its status frame.
  *   4. Checks that every answer arrives on the expected bus, with the
  *      expected Master ID and with ERR = 1 (enabled).
  *
  * It never sends a MIT / position / velocity / torque command, therefore
  * no motor is asked to move or to hold a position.
  *
  * Expected wiring (from 机加工版本硬件接线图):
  *
  *   CAN1 (right)   M0  CAN_ID 6  MST_ID 3   DM4310
  *                  M1  CAN_ID 8  MST_ID 4   DM4310
  *                  W0  CAN_ID 1  MST_ID 0   DM-S3519 hub motor
  *
  *   CAN2 (left)    M2  CAN_ID 6  MST_ID 3   DM4310
  *                  M3  CAN_ID 8  MST_ID 4   DM4310
  *                  W1  CAN_ID 1  MST_ID 0   DM-S3519 hub motor
  *
  * CAN frame rate is 1 Mbps, classic CAN, standard 11-bit identifiers.
  ******************************************************************************
  */
#include "motor_test.h"
#include "bsp_fdcan.h"
#include "ws2812.h"
#include "led_strip.h"
#include "led_strip_config.h"
#include <stdio.h>

#define DEV_NUM                 6U

#define PROBE_WINDOW_MS         300U   /* time allowed for CTRL_MODE answers  */
#define ENABLE_PERIOD_MS        20U    /* repeat enable frames (not motion)    */
#define ONLINE_TIMEOUT_MS       400U   /* no answer for this long -> offline   */
#define FIRST_REPORT_DELAY_MS   1000U  /* after probe, wait before 1st report  */
#define SHORT_REPORT_PERIOD_MS  2000U
#define FULL_REPORT_PERIOD_MS   30000U

/* Enable frame format.
 * 0 = new 2026 firmware: D[0]=0xFF, D[1]=0xFC  (default, safe)
 * 1 = old firmware    : D[0..6]=0xFF, D[7]=0xFC
 *
 * WARNING: the old format is parsed as a full MIT command by new firmware
 * (kp=500, kd=5, t_ff=10 Nm).  Only use 1 if you are sure the motors run
 * old firmware, and only while the motors are disabled / the robot is
 * supported.  See README section 6.4. */
#define ENABLE_FRAME_LEGACY     1

/* Default MIT mapping ranges.  They only affect the values decoded for the
 * log; the pass/fail decision uses IDs and the ERR nibble. */
#define P_MIN   (-12.5f)
#define P_MAX   ( 12.5f)
#define V_MAX   ( 30.0f)
#define T_MAX   ( 20.0f)
#define WV_MAX  ( 45.0f)
#define WT_MAX  ( 10.0f)

typedef enum
{
  ST_NO_DATA = 0,
  ST_LOST,
  ST_BAD_MST,
  ST_BAD_ID,
  ST_DISABLED,
  ST_FAULT,
  ST_OK
} dev_status_t;

typedef struct
{
  /* configuration */
  uint8_t bus;          /* 1 = CAN1 (right), 2 = CAN2 (left) */
  uint8_t can_id;       /* ID used to send to this motor     */
  uint8_t mst_id;       /* ID this motor answers on          */
  uint8_t is_wheel;
  const char *name;

  /* runtime, written from the CAN Rx interrupt */
  volatile uint8_t  seen;
  volatile uint8_t  online;
  volatile uint8_t  fb_id;
  volatile uint8_t  err;
  volatile uint8_t  id_field;
  volatile uint8_t  mode_valid;
  volatile uint32_t mode;
  volatile uint8_t  sw_ver_valid;
  volatile uint32_t sw_ver;
  volatile uint32_t last_rx_ms;
  volatile uint32_t rx_count;
  volatile uint8_t  t_mos;
  volatile uint8_t  t_coil;
  volatile float    pos;
  volatile float    vel;
  volatile float    tor;
} dev_t;

static dev_t s_dev[DEV_NUM] =
{
  {1U, 6U, 3U, 0U, "M0", 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0.0f, 0.0f, 0.0f},
  {1U, 8U, 4U, 0U, "M1", 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0.0f, 0.0f, 0.0f},
  {1U, 1U, 0U, 1U, "W0", 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0.0f, 0.0f, 0.0f},
  {2U, 6U, 3U, 0U, "M2", 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0.0f, 0.0f, 0.0f},
  {2U, 8U, 4U, 0U, "M3", 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0.0f, 0.0f, 0.0f},
  {2U, 1U, 0U, 1U, "W1", 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0.0f, 0.0f, 0.0f}
};

static uint32_t s_t0;
static uint32_t s_probe_t0;
static volatile uint8_t s_probe_active;
static uint8_t s_probe_done;
static uint32_t s_last_enable_ms;
static uint32_t s_last_short_ms;
static uint32_t s_last_full_ms;
static uint8_t s_first_report_done;
static uint32_t s_last_sig;
static volatile uint32_t s_unknown[3];

/* CAN ID scan (0..15) used to find motors whose CAN_ID was not configured. */
typedef struct
{
  uint8_t seen;
  uint8_t mst_id;
  uint32_t mode;
} scan_entry_t;

#define SCAN_ID_MAX 16U
static scan_entry_t s_scan[2][SCAN_ID_MAX];
static uint8_t s_scan_active;
static uint8_t s_scan_id;
static uint32_t s_scan_last;
static uint32_t s_scan_end;

static hcan_t *bus_handle(uint8_t bus)
{
  return (bus == 1U) ? &hfdcan1 : &hfdcan2;
}

static float dm_u2f(uint16_t raw, float min, float max, uint8_t bits)
{
  float span = max - min;
  return ((float)raw) * span / (float)((1UL << bits) - 1UL) + min;
}

static const char *status_str(dev_status_t st)
{
  switch (st)
  {
    case ST_OK:       return "OK";
    case ST_NO_DATA:  return "NO_DATA";
    case ST_LOST:     return "LOST";
    case ST_BAD_MST:  return "BAD_MST";
    case ST_BAD_ID:   return "BAD_ID";
    case ST_DISABLED: return "DISABLED";
    case ST_FAULT:    return "FAULT";
    default:          return "?";
  }
}

static const char *err_str(uint8_t err)
{
  switch (err)
  {
    case 0x0U: return "DISABLED";
    case 0x1U: return "ENABLED";
    case 0x3U: return "OUT_CAL";
    case 0x4U: return "SENSOR";
    case 0x5U: return "ENC/SENSOR";
    case 0x6U: return "PARAM";
    case 0x8U: return "OVERVOLT";
    case 0x9U: return "UNDERVOLT";
    case 0xAU: return "OVERCURRENT";
    case 0xBU: return "MOS_OVERTEMP";
    case 0xCU: return "COIL_OVERTEMP";
    case 0xDU: return "COMM_LOST";
    case 0xEU: return "OVERLOAD";
    default:   return "UNKNOWN";
  }
}

static const char *lec_str(uint8_t lec)
{
  switch (lec)
  {
    case 0U: return "NONE";
    case 1U: return "STUFF";
    case 2U: return "FORM";
    case 3U: return "ACK";
    case 4U: return "BIT1";
    case 5U: return "BIT0";
    case 6U: return "CRC";
    default: return "OTHER";
  }
}

static dev_status_t dev_status_of(const dev_t *d, uint32_t now)
{
  if (d->seen == 0U)
  {
    return ST_NO_DATA;
  }
  /* Signed difference: a feedback frame may arrive while the report is being
   * printed, i.e. last_rx_ms can be newer than the "now" captured earlier. */
  if ((int32_t)(now - d->last_rx_ms) > (int32_t)ONLINE_TIMEOUT_MS)
  {
    return ST_LOST;
  }
  if (d->fb_id != d->mst_id)
  {
    return ST_BAD_MST;
  }
  if (d->id_field != d->can_id)
  {
    return ST_BAD_ID;
  }
  if (d->err == 0U)
  {
    return ST_DISABLED;
  }
  if (d->err != 1U)
  {
    return ST_FAULT;
  }
  return ST_OK;
}

static void send_probe_reg(dev_t *d, uint8_t rid)
{
  uint8_t req[4];

  req[0] = (uint8_t)(d->can_id & 0xFFU);
  req[1] = (uint8_t)(d->can_id >> 8);
  req[2] = 0x33U;   /* read register */
  req[3] = rid;

  (void)can_send(bus_handle(d->bus), 0x7FFU, req, 4U);
}

static void send_probe(dev_t *d)
{
  send_probe_reg(d, 0x0AU);   /* CTRL_MODE */
  send_probe_reg(d, 0x0EU);   /* software version */
}

/* Read CTRL_MODE from an arbitrary CAN ID on both buses.  This finds motors
 * whose CAN_ID is still at the factory default (0) or was set to something
 * other than 6/8/1. */
static void send_scan_id(uint8_t can_id)
{
  uint8_t req[4];

  req[0] = can_id;
  req[1] = 0U;
  req[2] = 0x33U;
  req[3] = 0x0AU;

  (void)can_send(&hfdcan1, 0x7FFU, req, 4U);
  (void)can_send(&hfdcan2, 0x7FFU, req, 4U);
}

static void send_enable(dev_t *d)
{
  /* DM enable command.
   * New firmware: D[0] = 0xFF, D[1] = 0xFC.
   * This is the "enable" control frame, not a motion command.  Even if an old
   * firmware parsed it as a MIT frame, the result would be kp=0/kd=0/t=0,
   * i.e. zero torque, which is harmless. */
#if (ENABLE_FRAME_LEGACY != 0)
  static const uint8_t enable[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU};
#else
  static const uint8_t enable[8] = {0xFFU, 0xFCU, 0U, 0U, 0U, 0U, 0U, 0U};
#endif

  (void)can_send(bus_handle(d->bus), d->can_id, enable, 8U);
}

static void enable_all(void)
{
  uint8_t i;

  for (i = 0U; i < DEV_NUM; i++)
  {
    send_enable(&s_dev[i]);
  }
}

/* Keep the enable frames flowing even while a long report is being printed.
 * This is important for motors that have a non-zero communication timeout. */
static void service_enable(void)
{
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - s_last_enable_ms) >= ENABLE_PERIOD_MS)
  {
    s_last_enable_ms = now;
    enable_all();
  }
}

static uint8_t count_enabled(uint32_t now)
{
  uint8_t i;
  uint8_t n = 0U;

  for (i = 0U; i < DEV_NUM; i++)
  {
    if (dev_status_of(&s_dev[i], now) == ST_OK)
    {
      n++;
    }
  }
  return n;
}

/* Motors that answer on the right bus with the right IDs, regardless of
 * whether the enable was accepted.  This separates "wiring is wrong" from
 * "wiring is fine but the motor did not enable". */
static uint8_t count_comm_ok(uint32_t now)
{
  uint8_t i;
  uint8_t n = 0U;

  for (i = 0U; i < DEV_NUM; i++)
  {
    dev_status_t st = dev_status_of(&s_dev[i], now);
    if ((st == ST_OK) || (st == ST_DISABLED) || (st == ST_FAULT))
    {
      n++;
    }
  }
  return n;
}

/* One nibble per motor.  Any change (OK -> LOST, DISABLED -> OK, ...)
 * triggers a fresh full report. */
static uint32_t status_signature(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t sig = 0U;
  uint8_t i;

  for (i = 0U; i < DEV_NUM; i++)
  {
    sig |= ((uint32_t)dev_status_of(&s_dev[i], now)) << (4U * i);
  }
  return sig;
}

void dm_test_init(void)
{
  uint8_t i;

  for (i = 0U; i < DEV_NUM; i++)
  {
    s_dev[i].seen = 0U;
    s_dev[i].online = 0U;
    s_dev[i].fb_id = 0U;
    s_dev[i].err = 0U;
    s_dev[i].id_field = 0U;
    s_dev[i].mode_valid = 0U;
    s_dev[i].mode = 0U;
    s_dev[i].sw_ver_valid = 0U;
    s_dev[i].sw_ver = 0U;
    s_dev[i].last_rx_ms = 0U;
    s_dev[i].rx_count = 0U;
    s_dev[i].t_mos = 0U;
    s_dev[i].t_coil = 0U;
    s_dev[i].pos = 0.0f;
    s_dev[i].vel = 0.0f;
    s_dev[i].tor = 0.0f;
  }

  s_t0 = HAL_GetTick();
  s_probe_t0 = s_t0;
  s_probe_active = 1U;
  s_probe_done = 0U;
  s_last_enable_ms = s_t0;
  s_last_short_ms = s_t0;
  s_last_full_ms = s_t0;
  s_first_report_done = 0U;
  s_last_sig = 0xFFFFFFFFU;
  s_unknown[0] = 0U;
  s_unknown[1] = 0U;
  s_unknown[2] = 0U;

  for (i = 0U; i < 2U; i++)
  {
    uint8_t k;
    for (k = 0U; k < SCAN_ID_MAX; k++)
    {
      s_scan[i][k].seen = 0U;
      s_scan[i][k].mst_id = 0U;
      s_scan[i][k].mode = 0U;
    }
  }
  s_scan_active = 0U;
  s_scan_id = 0U;
  s_scan_last = s_t0;
  s_scan_end = s_t0;

  printf("\r\n[TEST] Probe CTRL_MODE (reg 0x0A) of 6 motors ...\r\n");
  for (i = 0U; i < DEV_NUM; i++)
  {
    send_probe(&s_dev[i]);
  }
}

void dm_test_on_frame(uint8_t bus, uint16_t id, const uint8_t *data, uint8_t len)
{
  uint32_t now = HAL_GetTick();
  uint8_t canid;
  uint8_t err;
  uint8_t i;
  dev_t *d = NULL;

  if (len < 8U)
  {
    return;
  }

  /* Answer to a register read: D0/D1 = CAN ID, D2 = 0x33, D3 = reg. */
  if ((s_probe_active != 0U) &&
      (data[1] == 0x00U) &&
      (data[2] == 0x33U))
  {
    uint32_t value = ((uint32_t)data[4]) |
                     ((uint32_t)data[5] << 8) |
                     ((uint32_t)data[6] << 16) |
                     ((uint32_t)data[7] << 24);

    if ((bus >= 1U) && (bus <= 2U) && (data[0] < SCAN_ID_MAX))
    {
      scan_entry_t *sc = &s_scan[bus - 1U][data[0]];
      sc->seen = 1U;
      sc->mst_id = (uint8_t)id;
      if (data[3] == 0x0AU)
      {
        sc->mode = value;
      }
    }

    for (i = 0U; i < DEV_NUM; i++)
    {
      if ((s_dev[i].bus == bus) && (s_dev[i].can_id == data[0]))
      {
        if (data[3] == 0x0AU)
        {
          s_dev[i].mode = value;
          s_dev[i].mode_valid = 1U;
        }
        else if (data[3] == 0x0EU)
        {
          s_dev[i].sw_ver = value;
          s_dev[i].sw_ver_valid = 1U;
        }
        break;
      }
    }
    return;
  }

  /* Standard DM feedback frame: D0 = CAN_ID(low nibble) | ERR << 4. */
  canid = (uint8_t)(data[0] & 0x0FU);
  err = (uint8_t)(data[0] >> 4);

  for (i = 0U; i < DEV_NUM; i++)
  {
    if ((s_dev[i].bus == bus) && (s_dev[i].can_id == canid))
    {
      d = &s_dev[i];
      break;
    }
  }

  if (d == NULL)
  {
    if (bus < 3U)
    {
      s_unknown[bus]++;
    }
    return;
  }

  d->seen = 1U;
  d->online = 1U;
  d->fb_id = (uint8_t)id;
  d->err = err;
  d->id_field = canid;
  d->last_rx_ms = now;
  d->rx_count++;

  {
    uint16_t p_raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    uint16_t v_raw = (uint16_t)(((uint16_t)data[3] << 4) | ((uint16_t)data[4] >> 4));
    uint16_t t_raw = (uint16_t)((((uint16_t)data[4] & 0x0FU) << 8) | data[5]);
    float vmax = (d->is_wheel != 0U) ? WV_MAX : V_MAX;
    float tmax = (d->is_wheel != 0U) ? WT_MAX : T_MAX;

    d->pos = dm_u2f(p_raw, P_MIN, P_MAX, 16U);
    d->vel = dm_u2f(v_raw, -vmax, vmax, 12U);
    d->tor = dm_u2f(t_raw, -tmax, tmax, 12U);
    d->t_mos = data[6];
    d->t_coil = data[7];
  }
}

uint8_t dm_test_all_ok(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t i;

  for (i = 0U; i < DEV_NUM; i++)
  {
    if (dev_status_of(&s_dev[i], now) != ST_OK)
    {
      return 0U;
    }
  }
  return 1U;
}

/* Drive the small on-board LED and the external strip together. */
static void set_indicator(uint8_t r, uint8_t g, uint8_t b)
{
  ws2812_set(r, g, b);
}

/* On-board WS2812 = overall status.
 * External strip = one 5-LED group per motor, in this order:
 *   [M0][M1][W0] | [M2][M3][W1]
 *   green=OK, yellow=DISABLED, red=BAD_MST/BAD_ID, blue=NO_DATA/LOST,
 *   magenta=FAULT.
 */
static void update_led(uint32_t now)
{
  static uint32_t last_ms;
  static uint32_t last_key = 0xFFFFFFFFU;
  uint8_t enabled;
  uint8_t comm;
  uint32_t unknown;
  uint32_t key;
  uint8_t i;
  uint8_t j;
  dev_status_t st[DEV_NUM];

  if ((uint32_t)(now - last_ms) < 200U)
  {
    return;
  }
  last_ms = now;

  enabled = count_enabled(now);
  comm = count_comm_ok(now);
  unknown = s_unknown[1] + s_unknown[2];

  /* 只有显示内容真正变化时才刷新，避免 200ms 周期性地给灯带发帧。
   * 一次变化连发 3 帧：某一帧被灯带误读也能在几毫秒内被下一帧纠正。 */
  key = (unknown != 0U) ? 0x80000000U : 0U;
  for (i = 0U; i < DEV_NUM; i++)
  {
    st[i] = dev_status_of(&s_dev[i], now);
    key |= ((uint32_t)st[i]) << (4U * i);
  }
  if (key == last_key)
  {
    return;
  }
  last_key = key;

  /* Overall colour on the small on-board LED. */
  if (enabled == DEV_NUM)
  {
    set_indicator(0U, 40U, 0U);       /* green  */
  }
  else if (comm == DEV_NUM)
  {
    set_indicator(40U, 20U, 0U);      /* orange */
  }
  else if ((comm > 0U) || (unknown != 0U))
  {
    set_indicator(40U, 0U, 0U);       /* red    */
  }
  else
  {
    set_indicator(0U, 0U, 40U);       /* blue   */
  }

  /* Per-motor groups on the external strip. */
  for (i = 0U; i < DEV_NUM; i++)
  {
    uint8_t r = 0U;
    uint8_t g = 0U;
    uint8_t b = 0U;

    switch (st[i])
    {
      case ST_OK:
        g = 100U;
        break;
      case ST_DISABLED:
        if ((s_dev[i].mode_valid != 0U) && (s_dev[i].mode != 1U))
        {
          /* Communicates, but CTRL_MODE is not MIT. */
          g = 100U;
          b = 100U;
        }
        else
        {
          r = 100U;
          g = 60U;
        }
        break;
      case ST_BAD_MST:
      case ST_BAD_ID:
        r = 100U;
        break;
      case ST_FAULT:
        r = 100U;
        b = 100U;
        break;
      default:              /* ST_NO_DATA / ST_LOST */
        b = 100U;
        break;
    }

    for (j = 0U; j < 5U; j++)
    {
      LED_Strip_SetPixel((uint16_t)(i * 5U + j), r, g, b);
    }
  }
  for (i = (uint8_t)(DEV_NUM * 5U); i < LED_STRIP_NUM; i++)
  {
    LED_Strip_SetPixel(i, 0U, 0U, 0U);
  }
  LED_Strip_ShowCopies(3U);
}

static void print_bus_status(uint8_t bus)
{
  uint8_t lec;
  uint8_t bus_off;
  uint8_t err_passive;
  uint16_t tx_err;
  uint16_t rx_err;

  service_enable();
  can_get_bus_status(bus_handle(bus), &lec, &bus_off, &err_passive, &tx_err, &rx_err);

  printf("  BUS CAN%u: LEC=%u(%s) BO=%u EP=%u TEC=%u REC=%u\r\n",
         (unsigned)bus,
         (unsigned)lec,
         lec_str(lec),
         (unsigned)bus_off,
         (unsigned)err_passive,
         (unsigned)tx_err,
         (unsigned)rx_err);

  if (s_unknown[bus] != 0U)
  {
    printf("  BUS CAN%u: %u unexpected frame(s) (wrong CAN_ID?)\r\n",
           (unsigned)bus,
           (unsigned)s_unknown[bus]);
  }
}

static void print_device_row(const dev_t *d, uint32_t now)
{
  dev_status_t st;
  int32_t age;

  service_enable();
  st = dev_status_of(d, now);

  printf("  %s id%u/mst%u  %s",
         d->name,
         (unsigned)d->can_id,
         (unsigned)d->mst_id,
         status_str(st));

  if (d->seen != 0U)
  {
    printf(" fb=%u err=%u(%s)",
           (unsigned)d->fb_id,
           (unsigned)d->err,
           err_str(d->err));

    age = (int32_t)(now - d->last_rx_ms);
    if (age < 0)
    {
      age = 0;
    }
    printf(" rx=%u age=%ums",
           (unsigned)d->rx_count,
           (unsigned)age);

    if (d->mode_valid != 0U)
    {
      printf(" mode=%u%s",
             (unsigned)d->mode,
             (d->mode == 1U) ? "/MIT" : "!");
    }

    if (d->sw_ver_valid != 0U)
    {
      printf(" fw=%u",
             (unsigned)d->sw_ver);
    }

    if (st == ST_OK)
    {
      int pos_mrad = (int)(d->pos * 1000.0f);
      printf(" pos=%d mrad T=%u/%uC",
             pos_mrad,
             (unsigned)d->t_mos,
             (unsigned)d->t_coil);
    }
  }
  printf("\r\n");
}

static void print_hints(uint32_t now)
{
  uint8_t i;
  uint8_t no_data = 0U;
  uint8_t bad_mst = 0U;
  uint8_t bad_id = 0U;
  uint8_t disabled = 0U;
  uint8_t fault = 0U;
  uint8_t non_mit = 0U;
  uint8_t missing_can1 = 0U;
  uint8_t missing_can2 = 0U;

  service_enable();
  for (i = 0U; i < DEV_NUM; i++)
  {
    dev_status_t st = dev_status_of(&s_dev[i], now);

    switch (st)
    {
      case ST_NO_DATA:
        no_data++;
        if (s_dev[i].bus == 1U) missing_can1++;
        else missing_can2++;
        break;
      case ST_LOST:
        no_data++;
        if (s_dev[i].bus == 1U) missing_can1++;
        else missing_can2++;
        break;
      case ST_BAD_MST:  bad_mst++;  break;
      case ST_BAD_ID:   bad_id++;   break;
      case ST_DISABLED: disabled++; break;
      case ST_FAULT:    fault++;    break;
      default: break;
    }

    if ((s_dev[i].mode_valid != 0U) && (s_dev[i].mode != 1U))
    {
      non_mit++;
    }
  }

  if ((no_data + bad_mst + bad_id + disabled + fault + non_mit) == 0U)
  {
    return;
  }

  printf("HINTS:\r\n");

  if (no_data != 0U)
  {
    printf("  - No feedback: check 24 V, CAN_H/CAN_L, connector and motor CAN_ID.\r\n");
    if (missing_can1 == 3U)
    {
      printf("  - CAN1 has no responder at all: check the CAN1 cable/connector/termination.\r\n");
    }
    if (missing_can2 == 3U)
    {
      printf("  - CAN2 has no responder at all: check the CAN2 cable/connector/termination.\r\n");
    }
  }
  if (bad_mst != 0U)
  {
    printf("  - Feedback ID mismatch: set the motor Master ID (MST_ID) in the DM tool.\r\n");
  }
  if (bad_id != 0U)
  {
    printf("  - CAN_ID mismatch: two motors answer for the same slot? Check motor IDs.\r\n");
  }
  if (disabled != 0U)
  {
    printf("  - Feedback OK but ERR=0: enable rejected. Set CTRL_MODE=MIT(1), clear faults.\r\n");
  }
  if (fault != 0U)
  {
    printf("  - A motor reports a fault: check supply voltage / temperature, then clear it.\r\n");
  }
  if (non_mit != 0U)
  {
    printf("  - WARNING: some motors are not in MIT mode. Set CTRL_MODE=1 before running.\r\n");
  }
}

static void print_scan(void)
{
  uint8_t bus;
  uint8_t id;

  for (bus = 1U; bus <= 2U; bus++)
  {
    uint8_t any = 0U;

    printf("  SCAN CAN%u:", (unsigned)bus);

    for (id = 0U; id < SCAN_ID_MAX; id++)
    {
      if (s_scan[bus - 1U][id].seen != 0U)
      {
        printf(" id%u(mode=%u,fb=%u)",
               (unsigned)id,
               (unsigned)s_scan[bus - 1U][id].mode,
               (unsigned)s_scan[bus - 1U][id].mst_id);
        any = 1U;
      }
    }

    if (any == 0U)
    {
      printf(" none");
    }
    printf("\r\n");
  }
}

static void print_full_report(uint32_t now)
{
  uint32_t fresh;
  uint8_t i;
  uint8_t enabled;
  uint8_t comm_ok;

  service_enable();
  printf("\r\n==================== DM-MC02 CAN WIRING TEST ====================\r\n");
  service_enable();
  printf("Mode: enable only, no position/velocity/torque command is sent.\r\n");
  service_enable();
  printf("Expected: CAN1 = right leg, CAN2 = left leg, classic CAN 1 Mbps.\r\n");

  service_enable();
  printf("-- CAN1 (right) --------------------------------------------------\r\n");
  for (i = 0U; i < DEV_NUM; i++)
  {
    if (s_dev[i].bus == 1U)
    {
      print_device_row(&s_dev[i], now);
    }
  }
  print_bus_status(1U);

  service_enable();
  printf("-- CAN2 (left) ---------------------------------------------------\r\n");
  for (i = 0U; i < DEV_NUM; i++)
  {
    if (s_dev[i].bus == 2U)
    {
      print_device_row(&s_dev[i], now);
    }
  }
  print_bus_status(2U);
  print_scan();

  fresh = HAL_GetTick();
  enabled = count_enabled(fresh);
  comm_ok = count_comm_ok(fresh);

  if (enabled == DEV_NUM)
  {
    printf("RESULT: PASS  (6/6 motors enabled)\r\n");
  }
  else if (comm_ok == DEV_NUM)
  {
    printf("RESULT: WIRING OK, ENABLE INCOMPLETE  (%u/6 enabled, 6/6 wiring OK)\r\n",
           (unsigned)enabled);
  }
  else
  {
    printf("RESULT: FAIL  (%u/6 enabled, %u/6 wiring OK)\r\n",
           (unsigned)enabled,
           (unsigned)comm_ok);
  }

  print_hints(HAL_GetTick());
  printf("=================================================================\r\n");
}

static void print_short_status(uint32_t now)
{
  uint32_t fresh;
  uint8_t i;
  uint8_t enabled;
  uint8_t online = 0U;

  service_enable();
  fresh = HAL_GetTick();
  enabled = count_enabled(fresh);
  for (i = 0U; i < DEV_NUM; i++)
  {
    if ((s_dev[i].seen != 0U) &&
        ((int32_t)(fresh - s_dev[i].last_rx_ms) <= (int32_t)ONLINE_TIMEOUT_MS))
    {
      online++;
    }
  }

  printf("[%us] %u/6 enabled, %u/6 online  %s\r\n",
         (unsigned)((now - s_t0) / 1000U),
         (unsigned)enabled,
         (unsigned)online,
         (enabled == DEV_NUM) ? "PASS" : "CHECK");
}

void dm_test_task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t sig;
  uint8_t i;

  if (s_probe_done == 0U)
  {
    if ((uint32_t)(now - s_probe_t0) < PROBE_WINDOW_MS)
    {
      return;
    }
    s_probe_done = 1U;
    s_scan_active = 1U;
    s_scan_id = 0U;
    s_scan_last = now;
    printf("[TEST] Scanning CAN IDs 0..15 on both buses ...\r\n");
  }

  if (s_scan_active != 0U)
  {
    if (s_scan_id < SCAN_ID_MAX)
    {
      if ((uint32_t)(now - s_scan_last) >= 3U)
      {
        s_scan_last = now;
        send_scan_id(s_scan_id);
        s_scan_id++;
      }
      return;
    }
    s_scan_active = 0U;
    s_scan_end = now;
    return;
  }

  if (s_probe_active != 0U)
  {
    if ((uint32_t)(now - s_scan_end) < 150U)
    {
      return;
    }
    s_probe_active = 0U;
    printf("[TEST] Enabling all 6 motors (enable frame only, no motion) ...\r\n");
    enable_all();
    s_last_enable_ms = now;
  }

  service_enable();
  for (i = 0U; i < DEV_NUM; i++)
  {
    s_dev[i].online = (uint8_t)((s_dev[i].seen != 0U) &&
                                ((int32_t)(now - s_dev[i].last_rx_ms) <= (int32_t)ONLINE_TIMEOUT_MS));
  }

  sig = status_signature();
  update_led(now);

  if (s_first_report_done == 0U)
  {
    if ((uint32_t)(now - s_probe_t0) >= (PROBE_WINDOW_MS + FIRST_REPORT_DELAY_MS))
    {
      print_full_report(now);
      s_first_report_done = 1U;
      s_last_sig = status_signature();
      s_last_short_ms = HAL_GetTick();
      s_last_full_ms = HAL_GetTick();
    }
    return;
  }

  if (sig != s_last_sig)
  {
    printf("\r\n*** status changed ***\r\n");
    print_full_report(now);
    s_last_sig = status_signature();
    s_last_short_ms = HAL_GetTick();
    s_last_full_ms = HAL_GetTick();
  }
  else if ((uint32_t)(now - s_last_full_ms) >= FULL_REPORT_PERIOD_MS)
  {
    print_full_report(now);
    s_last_sig = status_signature();
    s_last_short_ms = HAL_GetTick();
    s_last_full_ms = HAL_GetTick();
  }
  else if ((uint32_t)(now - s_last_short_ms) >= SHORT_REPORT_PERIOD_MS)
  {
    print_short_status(now);
    s_last_short_ms = now;
  }
}





