"""Host check of the TinyF laser range finder integration.

Compiles the real User/tof.c + User/tof_protocol.c against small HAL/buzzer
stubs, then feeds ASCII frames byte-by-byte (the same way UART IRQs do).

Covers:
  * `" 327, 61\\n"` + real `" 299, 100\\n"` (3-digit confidence) frames, CRLF,
    boundaries, confidence filter, bad frames
  * UART7=front / USART10=rear channel mapping and timeout
  * green->red distance gradient, red at 100 mm / 70 mm
  * buzzer entry <=100 mm, release >120 mm, 80/120 ms pulse, fast <=70 mm
  * UART error recovery / re-arm
  * R9: front/rear LED zone mapping (15+15 per 30-LED strip, orientation) and
    rear-channel alert (USART10) with the same hysteresis/beep rhythm

Run:
  .\\04-工具\\wheel_sim\\.venv\\Scripts\\python.exe -X utf8 04-工具\\stand_test\\verify_tof.py
"""
from pathlib import Path
import os
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
USER = ROOT / "03-固件工程" / "Full_Function_Demo" / "R22_Build" / "experiments" / "N"
TMP = ROOT / "99-临时文件"

MAIN_STUB = r"""
#ifndef STUB_MAIN_H
#define STUB_MAIN_H
#include <stdint.h>

typedef struct { int id; } USART_TypeDef;
extern USART_TypeDef g_usart7;
extern USART_TypeDef g_usart10;
#define UART7   (&g_usart7)
#define USART10 (&g_usart10)

typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2 } HAL_StatusTypeDef;

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *huart);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
#endif
"""

USART_STUB = r"""
#ifndef STUB_USART_H
#define STUB_USART_H
#include "main.h"
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart10;
#endif
"""

BUZZER_STUB = r"""
#ifndef STUB_BUZZER_H
#define STUB_BUZZER_H
#include <stdint.h>
void Buzzer_Tone(uint16_t freq_hz);
void Buzzer_Off(void);
#endif
"""

TEST_C = r"""
#include "tof.h"
#include "tof_config.h"
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

USART_TypeDef g_usart7 = { 7 };
USART_TypeDef g_usart10 = { 10 };
UART_HandleTypeDef huart7 = { &g_usart7 };
UART_HandleTypeDef huart10 = { &g_usart10 };

static uint8_t *s_rx[2];
static int s_armed[2];
static uint32_t s_tick;
static int s_tone;
static uint16_t s_tone_hz;
static int s_tone_calls;
static int s_off_calls;

uint32_t HAL_GetTick(void) { return s_tick; }

static int idx_of(UART_HandleTypeDef *h)
{
    if (h && h->Instance == UART7) return 0;
    if (h && h->Instance == USART10) return 1;
    return -1;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *data, uint16_t size)
{
    int i = idx_of(h);
    if (i < 0) return HAL_ERROR;
    s_rx[i] = data;
    s_armed[i] = (int)size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *h)
{
    int i = idx_of(h);
    if (i < 0) return HAL_ERROR;
    s_armed[i] = 0;
    return HAL_OK;
}

void Buzzer_Tone(uint16_t freq_hz)
{
    s_tone = 1;
    s_tone_hz = freq_hz;
    s_tone_calls++;
}

void Buzzer_Off(void)
{
    s_tone = 0;
    s_off_calls++;
}

/* Feed a string one byte at a time through the production RxCplt callback,
 * exactly as the UART IRQ would. */
static void deliver(int uart, const char *s)
{
    UART_HandleTypeDef *h = (uart == 0) ? &huart7 : &huart10;
    for (; *s; s++)
    {
        if (!s_armed[uart] || s_rx[uart] == 0)
        {
            failures++;
            printf("FAIL line %d: RX not armed for UART%d at '%c'\n", __LINE__, uart, *s);
            return;
        }
        *s_rx[uart] = (uint8_t)*s;
        s_armed[uart] = 0;
        HAL_UART_RxCpltCallback(h);
    }
}

static void front_at(uint32_t t, uint16_t mm, uint8_t conf)
{
    char b[24];
    s_tick = t;
    snprintf(b, sizeof(b), " %u, %u\n", (unsigned)mm, (unsigned)conf);
    deliver(0, b);
}

static void color(uint16_t mm, int *r, int *g, int *b)
{
    uint8_t rr, gg, bb;
    Tof_WarningColor(mm, &rr, &gg, &bb);
    *r = rr; *g = gg; *b = bb;
}

int main(void)
{
    TofSample f, r;
    int rr, gg, bb, i;
    uint32_t frames0;

    CHECK(TOF_UART7_IS_FRONT == 1, "test expects UART7=front default");

    s_tick = 1000U;
    Tof_Init();
    CHECK(s_armed[0] == 1 && s_armed[1] == 1, "both UART RX armed after Tof_Init");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 0 && f.online == 0, "no frame -> offline");

    /* 1. Basic frame + UART7=front mapping. */
    deliver(0, " 327, 61\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1, "front online");
    CHECK(f.valid == 1 && f.distance_mm == 327 && f.confidence == 61, "front 327/61");
    CHECK(f.frames == 1 && f.age_ms == 0, "front frames=1 age=0");
    CHECK(f.bytes == 9, "front raw byte counter (9-byte frame)");
    CHECK(Tof_Get(TOF_CH_REAR, &r) == 0 && r.online == 0, "rear still offline");

    /* Real modules measured in the prior working test: " 299, 100" at ~94 fps.
     * Confidence 100 is 3 digits and above the manual's 0..62 range. */
    s_tick = 1005U;
    deliver(0, " 299, 100\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.valid == 1 &&
          f.distance_mm == 299 && f.confidence == 100 && f.frames == 2,
          "real 299/100 (3-digit confidence) accepted");
    CHECK(f.filtered_mm == 313, "R11 LED EMA: (327+299+1)/2 = 313 (got %u)", f.filtered_mm);

    /* 2. USART10 = rear. */
    s_tick = 1010U;
    deliver(1, " 1200, 40\n");
    CHECK(Tof_Get(TOF_CH_REAR, &r) == 1 && r.valid == 1 && r.distance_mm == 1200, "rear 1200");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 299, "front unaffected by rear");

    /* 3. Timeout boundary: 200 ms online, 201 ms offline. */
    s_tick = 1210U;  /* front frame at 1000 -> age 210 -> offline */
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 0 && f.online == 0 && f.valid == 0, "front timed out at 210 ms");
    CHECK(f.distance_mm == 299, "last distance retained for telemetry");
    front_at(1250U, 400, 50);
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 400, "front recovers");
    s_tick = 1450U;
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.age_ms == 200, "age==200 still online");
    s_tick = 1451U;
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 0 && f.age_ms == 201, "age==201 offline");

    /* 4. CRLF + multiple frames + noise resync. */
    s_tick = 1500U;
    deliver(0, " 250, 33\r\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 250 && f.confidence == 33, "CRLF accepted");
    deliver(0, " 123, 45\n 234, 46\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 234 && f.confidence == 46, "two frames, last wins");
    deliver(0, "xx 456, 55\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 456 && f.confidence == 55, "noise then frame resync");

    /* 5. Boundaries and rejection counters. */
    s_tick = 1600U;
    Tof_Get(TOF_CH_FRONT, &f);
    frames0 = f.frames;
    deliver(0, " 19, 60\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.frames == frames0, "19 mm rejected");
    CHECK(f.bad_frames >= 1, "bad counter incremented for 19 mm");
    deliver(0, " 4501, 60\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.frames == frames0, "4501 mm rejected");
    deliver(0, " 300, 101\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.frames == frames0, "confidence 101 rejected");
    deliver(0, " 4500, 100\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 4500 && f.confidence == 100 && f.frames == frames0 + 1, "4500/100 accepted");
    deliver(0, " 300, 63\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 300 && f.confidence == 63 && f.frames == frames0 + 2, "63 accepted (manual 0..62 was not actual)");
    deliver(0, " 20, 0\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 20 && f.frames == frames0 + 3, "20/0 frame parsed");
    CHECK(f.online == 1 && f.valid == 0, "conf 0 parsed but filtered invalid");
    deliver(0, " 200, 60\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.valid == 1 && f.distance_mm == 200, "valid after conf 0");

    /* 6. Gradient: green at far, red at <=100 mm, monotonic. */
    color(1000, &rr, &gg, &bb); CHECK(rr == 0 && gg == 255 && bb == 0, "1000 mm green");
    color(1500, &rr, &gg, &bb); CHECK(rr == 0 && gg == 255 && bb == 0, "1500 mm green");
    color(550, &rr, &gg, &bb);  CHECK(rr == 128 && gg == 127 && bb == 0, "550 mm half-way (%d,%d)", rr, gg);
    color(100, &rr, &gg, &bb);  CHECK(rr == 255 && gg == 0 && bb == 0, "100 mm red");
    color(70, &rr, &gg, &bb);   CHECK(rr == 255 && gg == 0, "70 mm red");
    color(0, &rr, &gg, &bb);    CHECK(rr == 255 && gg == 0, "0 mm red");
    {
        int prev_r = -1;
        for (i = 1000; i >= 100; i -= 50)
        {
            color((uint16_t)i, &rr, &gg, &bb);
            CHECK(rr >= prev_r && rr + gg == 255 && bb == 0, "monotonic gradient at %d", i);
            prev_r = rr;
        }
    }

    /* 6b. R9 zone mapping: each 30-LED strip has 15 front + 15 rear LEDs. */
    {
        uint16_t first = 999, count = 999;
        CHECK(TOF_FRONT_ZONE_LEDS == 5 && TOF_REAR_ZONE_LEDS == 5, "R10 config: 5 front + 5 rear");
        Tof_ZoneRange(30, TOF_FRONT_ZONE_LEDS, TOF_REAR_ZONE_LEDS, 1, 1, &first, &count);
        CHECK(first == 0 && count == 5, "R10 front zone = LEDs 0..4");
        Tof_ZoneRange(30, TOF_FRONT_ZONE_LEDS, TOF_REAR_ZONE_LEDS, 1, 0, &first, &count);
        CHECK(first == 25 && count == 5, "R10 rear zone = LEDs 25..29");
        Tof_ZoneRange(30, 15, 15, 1, 1, &first, &count);
        CHECK(first == 0 && count == 15, "front zone: index0 is front");
        Tof_ZoneRange(30, 15, 15, 1, 0, &first, &count);
        CHECK(first == 15 && count == 15, "rear zone: index0 is front");
        Tof_ZoneRange(30, 15, 15, 0, 1, &first, &count);
        CHECK(first == 15 && count == 15, "front zone when strip reversed");
        Tof_ZoneRange(30, 15, 15, 0, 0, &first, &count);
        CHECK(first == 0 && count == 15, "rear zone when strip reversed");
        Tof_ZoneRange(30, 10, 8, 1, 1, &first, &count);
        CHECK(first == 0 && count == 10, "front zone 10 LEDs");
        Tof_ZoneRange(30, 10, 8, 1, 0, &first, &count);
        CHECK(first == 22 && count == 8, "rear zone 8 LEDs at far end");
        Tof_ZoneRange(30, 25, 20, 1, 0, &first, &count);
        CHECK(first == 25 && count == 5, "rear zone clamped to avoid overlap");
        Tof_ZoneRange(30, 0, 0, 1, 1, &first, &count);
        CHECK(count == 0, "zero-sized zone");
    }

    /* 7. Buzzer: enters at <=100 mm, hysteresis exit >120 mm, 80/120 ms pulse. */
    s_tone = 0; s_tone_calls = 0; s_off_calls = 0;
    front_at(2000U, 500, 60); Tof_UpdateAlert(1, 2000U); CHECK(!s_tone, "500 mm no beep");
    front_at(2100U, 101, 60); Tof_UpdateAlert(1, 2100U); CHECK(!s_tone, "101 mm no beep");
    front_at(2110U, 100, 60); Tof_UpdateAlert(1, 2110U); CHECK(s_tone && s_tone_hz == TOF_BEEP_HZ, "100 mm beep on");
    front_at(2189U, 100, 60); Tof_UpdateAlert(1, 2189U); CHECK(s_tone, "elapsed 79 on");
    front_at(2190U, 100, 60); Tof_UpdateAlert(1, 2190U); CHECK(!s_tone, "elapsed 80 off");
    front_at(2310U, 100, 60); Tof_UpdateAlert(1, 2310U); CHECK(s_tone, "next period on at 200 ms");
    front_at(2320U, 110, 60); Tof_UpdateAlert(1, 2320U); CHECK(s_tone, "110 mm inside hysteresis keeps alert");
    front_at(2350U, 121, 60); Tof_UpdateAlert(1, 2350U); CHECK(!s_tone, "121 mm releases alert");

    /* 8. 70 mm fast beep: 45 on / 55 off. */
    front_at(3000U, 70, 60); Tof_UpdateAlert(1, 3000U); CHECK(s_tone, "70 mm enter beep");
    front_at(3044U, 70, 60); Tof_UpdateAlert(1, 3044U); CHECK(s_tone, "fast elapsed 44 on");
    front_at(3045U, 70, 60); Tof_UpdateAlert(1, 3045U); CHECK(!s_tone, "fast elapsed 45 off");

    /* 9. Disabled / invalid / sensor loss turns beep off. */
    front_at(3060U, 70, 60); Tof_UpdateAlert(0, 3060U); CHECK(!s_tone, "disabled silences");
    front_at(4000U, 100, 0); Tof_UpdateAlert(1, 4000U); CHECK(!s_tone, "conf 0 does not alert");
    front_at(5000U, 100, 60); Tof_UpdateAlert(1, 5000U); CHECK(s_tone, "100 mm enter again");
    s_tick = 5201U; Tof_UpdateAlert(1, 5201U); CHECK(!s_tone, "sensor timeout silences");

    /* 10. UART error: channel invalidated, reception re-armed, next frame works. */
    Tof_OnUartError(&huart7);
    CHECK(s_armed[0] == 1, "UART7 re-armed after error");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 0, "front invalid after UART error");
    CHECK(f.uart_errors >= 1, "uart error counted");
    front_at(5300U, 300, 50);
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.valid == 1 && f.distance_mm == 300, "front works after error");

    /* 11. Truncated frame followed by a good one resynchronises. */
    deliver(0, " 123,");
    deliver(0, " 456, 50\n");
    /* The partial fragment may consume the first following frame; the next
       complete frame must be accepted again. */
    deliver(0, " 321, 44\n");
    CHECK(Tof_Get(TOF_CH_FRONT, &f) == 1 && f.distance_mm == 321 && f.confidence == 44, "resync after truncated frame");

    /* 12. R9: rear channel (USART10) also alerts.  Front is offline at 7000 ms. */
    s_tone = 0;
    s_tick = 7000U;
    deliver(1, " 80, 100\n");
    Tof_UpdateAlert(1, 7000U);
    CHECK(s_tone, "rear 80 mm beeps");
    s_tick = 7079U; Tof_UpdateAlert(1, 7079U); CHECK(s_tone, "rear elapsed 79 on");
    s_tick = 7080U; Tof_UpdateAlert(1, 7080U); CHECK(!s_tone, "rear elapsed 80 off");
    s_tick = 7210U; deliver(1, " 125, 100\n"); Tof_UpdateAlert(1, 7210U);
    CHECK(!s_tone, "rear 125 mm releases");
    s_tick = 8000U; deliver(1, " 70, 100\n"); Tof_UpdateAlert(1, 8000U);
    CHECK(s_tone, "rear 70 mm enters fast");
    s_tick = 8044U; Tof_UpdateAlert(1, 8044U); CHECK(s_tone, "rear fast elapsed 44 on");
    s_tick = 8045U; Tof_UpdateAlert(1, 8045U); CHECK(!s_tone, "rear fast elapsed 45 off");
    Tof_UpdateAlert(0, 8050U); CHECK(!s_tone, "disabled silences rear");

    if (failures == 0)
    {
        printf("PASS: TinyF parser / gradient / buzzer / error recovery\n");
        return 0;
    }
    printf("FAILURES: %d\n", failures);
    return 1;
}
"""


def find_gcc():
    gcc = shutil.which("gcc")
    if gcc:
        return gcc
    for c in (r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe",):
        if Path(c).exists():
            return c
    return None


def main():
    gcc = find_gcc()
    if not gcc:
        print("gcc not found")
        return 2
    TMP.mkdir(parents=True, exist_ok=True)
    build = TMP / "tof_verify"
    if build.exists():
        shutil.rmtree(build, ignore_errors=True)
    build.mkdir(parents=True)
    (build / "main.h").write_text(MAIN_STUB, encoding="utf-8")
    (build / "usart.h").write_text(USART_STUB, encoding="utf-8")
    (build / "buzzer.h").write_text(BUZZER_STUB, encoding="utf-8")
    (build / "test_tof.c").write_text(TEST_C, encoding="utf-8")
    exe = build / "test_tof.exe"
    cmd = [gcc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2",
           "-I", str(build), "-I", str(USER),
           str(USER / "tof_protocol.c"), str(USER / "tof.c"),
           str(build / "test_tof.c"), "-o", str(exe)]
    env = os.environ.copy()
    env.update(TMP=str(build), TEMP=str(build), TMPDIR=str(build))
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env.get("PATH", "")
    print("gcc:", gcc)
    subprocess.run(cmd, check=True, env=env)
    r = subprocess.run([str(exe)], check=False, env=env)
    if r.returncode == 0:
        shutil.rmtree(build, ignore_errors=True)
    return r.returncode


if __name__ == "__main__":
    sys.exit(main())
