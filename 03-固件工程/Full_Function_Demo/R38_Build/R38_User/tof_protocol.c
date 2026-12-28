#include "tof_protocol.h"
#include "tof_config.h"
#include <string.h>

/* Parser states.  The frame head is a space, so a new valid frame starts when
 * a space is followed by at least one distance digit and a comma. */
enum
{
    P_WAIT_HEAD = 0,
    P_DIST,
    P_WAIT_SEP,
    P_CONF,
    P_WAIT_LF
};

static void parser_reset_state(TofParser *p)
{
    p->state = P_WAIT_HEAD;
    p->len = 0U;
    p->buf[0] = '\0';
}

void TofParser_Reset(TofParser *p)
{
    if (p == 0) return;
    memset(p, 0, sizeof(*p));
    parser_reset_state(p);
}

static int parse_digits(const char *s, uint8_t n, uint16_t *out)
{
    uint32_t v = 0U;
    uint8_t i;
    if (n == 0U) return 0;
    for (i = 0U; i < n; i++)
    {
        if (s[i] < '0' || s[i] > '9') return 0;
        v = v * 10U + (uint32_t)(s[i] - '0');
        if (v > 65535U) return 0;
    }
    *out = (uint16_t)v;
    return 1;
}

int TofParser_Feed(TofParser *p, uint8_t byte, uint16_t *mm, uint8_t *conf)
{
    char c = (char)byte;
    uint16_t d;
    uint16_t cf;

    if (p == 0) return 0;
    p->bytes++;

    switch (p->state)
    {
    case P_WAIT_HEAD:
        if (c == ' ')
        {
            p->state = P_DIST;
            p->len = 0U;
        }
        return 0;

    case P_DIST:
        if (c >= '0' && c <= '9')
        {
            if (p->len < 5U) p->buf[p->len++] = c;
            else { p->frames_bad++; parser_reset_state(p); }
            return 0;
        }
        if (c == ',' && p->len > 0U)
        {
            p->buf[p->len] = '\0';
            if (!parse_digits(p->buf, p->len, &d))
            {
                p->frames_bad++;
                parser_reset_state(p);
                return 0;
            }
            p->last_mm = d;
            p->state = P_WAIT_SEP;
            p->len = 0U;
            return 0;
        }
        p->frames_bad++;
        parser_reset_state(p);
        return 0;

    case P_WAIT_SEP:
        if (c == ' ')
        {
            p->state = P_CONF;
            p->len = 0U;
        }
        else
        {
            p->frames_bad++;
            parser_reset_state(p);
        }
        return 0;

    case P_CONF:
        if (c >= '0' && c <= '9')
        {
            if (p->len < 3U) p->buf[p->len++] = c;
            else { p->frames_bad++; parser_reset_state(p); }
            return 0;
        }
        if ((c == '\n' || c == '\r') && p->len > 0U)
        {
            p->buf[p->len] = '\0';
            if (!parse_digits(p->buf, p->len, &cf) || cf > TOF_CONF_MAX ||
                p->last_mm < TOF_DIST_MIN_MM || p->last_mm > TOF_DIST_MAX_MM)
            {
                p->frames_bad++;
                parser_reset_state(p);
                return 0;
            }
            p->last_conf = (uint8_t)cf;
            if (c == '\r')
            {
                p->state = P_WAIT_LF;
                return 0;
            }
            p->frames_ok++;
            if (mm) *mm = p->last_mm;
            if (conf) *conf = p->last_conf;
            parser_reset_state(p);
            return 1;
        }
        p->frames_bad++;
        parser_reset_state(p);
        return 0;

    case P_WAIT_LF:
        if (c == '\n' && p->last_conf <= TOF_CONF_MAX &&
            p->last_mm >= TOF_DIST_MIN_MM && p->last_mm <= TOF_DIST_MAX_MM)
        {
            p->frames_ok++;
            if (mm) *mm = p->last_mm;
            if (conf) *conf = p->last_conf;
            parser_reset_state(p);
            return 1;
        }
        p->frames_bad++;
        parser_reset_state(p);
        return 0;

    default:
        parser_reset_state(p);
        return 0;
    }
}

void Tof_WarningColor(uint16_t mm, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint32_t rr, gg;

    if (mm >= TOF_FRONT_WARN_FAR_MM)
    {
        rr = 0U;
        gg = 255U;
    }
    else if (mm <= TOF_FRONT_WARN_NEAR_MM)
    {
        rr = 255U;
        gg = 0U;
    }
    else
    {
        /* t=0 at FAR (green), t=1 at NEAR (red). */
        uint32_t span = (uint32_t)TOF_FRONT_WARN_FAR_MM - TOF_FRONT_WARN_NEAR_MM;
        uint32_t t = ((uint32_t)TOF_FRONT_WARN_FAR_MM - mm) * 1000U / span;
        rr = (t * 255U + 500U) / 1000U;
        if (rr > 255U) rr = 255U;
        gg = 255U - rr;
    }
    if (r) *r = (uint8_t)rr;
    if (g) *g = (uint8_t)gg;
    if (b) *b = 0U;
}

int Tof_BuzzerPhase(uint32_t ms_since_alert, uint16_t mm)
{
    uint32_t on, off, period, phase;

    if (mm <= TOF_BEEP_FAST_MM)
    {
        on = TOF_BEEP_FAST_ON_MS;
        off = TOF_BEEP_FAST_OFF_MS;
    }
    else
    {
        on = TOF_BEEP_ON_MS;
        off = TOF_BEEP_OFF_MS;
    }
    period = on + off;
    if (period == 0U) return 0;
    phase = ms_since_alert % period;
    return (phase < on) ? 1 : 0;
}

void Tof_ZoneRange(uint16_t led_count, uint16_t front_leds, uint16_t rear_leds,
                   uint8_t front_at_index0, uint8_t is_front,
                   uint16_t *first, uint16_t *count)
{
    uint16_t f = front_leds;
    uint16_t r = rear_leds;

    if (f > led_count) f = led_count;
    if (r > (uint16_t)(led_count - f)) r = (uint16_t)(led_count - f);

    if (is_front)
    {
        if (count) *count = f;
        if (first) *first = (f == 0U) ? 0U :
                            (front_at_index0 ? 0U : (uint16_t)(led_count - f));
    }
    else
    {
        if (count) *count = r;
        if (first) *first = (r == 0U) ? 0U :
                            (front_at_index0 ? (uint16_t)(led_count - r) : 0U);
    }
}
