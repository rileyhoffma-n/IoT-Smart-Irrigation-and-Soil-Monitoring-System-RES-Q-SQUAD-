#include "moisture.h"
#include <math.h>

void moisture_cal_clear(moisture_cal_t *c) { c->n = 0; }

int moisture_cal_add(moisture_cal_t *c, uint32_t ticks, uint16_t pct_x100)
{
    if (c->n >= CAL_MAX_POINTS || ticks == 0 || pct_x100 > 10000) return -1;

    uint8_t pos = 0;
    while (pos < c->n && c->pt[pos].ticks < ticks) pos++;
    if (pos < c->n && c->pt[pos].ticks == ticks) return -1;               /* duplicate */
    if (pos > 0    && c->pt[pos - 1].pct_x100 > pct_x100) return -1;      /* not monotonic */
    if (pos < c->n && c->pt[pos].pct_x100     < pct_x100) return -1;

    for (uint8_t i = c->n; i > pos; i--) c->pt[i] = c->pt[i - 1];
    c->pt[pos].ticks = ticks;
    c->pt[pos].pct_x100 = pct_x100;
    c->n++;
    return 0;
}

int moisture_cal_2pt(moisture_cal_t *c, uint32_t ticks_dry, uint32_t ticks_wet)
{
    if (ticks_dry == 0 || ticks_dry >= ticks_wet) return -1;
    moisture_cal_clear(c);
    if (moisture_cal_add(c, ticks_dry, 0) != 0) return -1;
    if (moisture_cal_add(c, ticks_wet, 10000) != 0) { moisture_cal_clear(c); return -1; }
    return 0;
}

int moisture_convert(const moisture_cal_t *c, uint32_t ticks, uint16_t *pct_x100)
{
    if (c->n < 2) return MOIST_BAD_CAL;
    const cal_point_t *lo = &c->pt[0], *hi = &c->pt[c->n - 1];

    if (ticks < lo->ticks / 2) return MOIST_FAULT_LOW;
    if ((uint64_t)ticks > 2ull * hi->ticks) return MOIST_FAULT_HIGH;

    if (ticks <= lo->ticks) { *pct_x100 = lo->pct_x100; return MOIST_OK; }
    if (ticks >= hi->ticks) { *pct_x100 = hi->pct_x100; return MOIST_OK; }

    for (uint8_t i = 1; i < c->n; i++) {
        if (ticks <= c->pt[i].ticks) {
            const cal_point_t *a = &c->pt[i - 1], *b = &c->pt[i];
            uint64_t span = b->ticks - a->ticks;
            int64_t  dp   = (int64_t)b->pct_x100 - (int64_t)a->pct_x100;
            int64_t  v    = (int64_t)a->pct_x100 + dp * (int64_t)(ticks - a->ticks) / (int64_t)span;
            *pct_x100 = (uint16_t)v;
            return MOIST_OK;
        }
    }
    return MOIST_BAD_CAL;
}

uint32_t median_u32(uint32_t *a, size_t n)
{
    if (n == 0) return 0;
    for (size_t i = 1; i < n; i++) {                 /* insertion sort */
        uint32_t v = a[i]; size_t j = i;
        while (j > 0 && a[j - 1] > v) { a[j] = a[j - 1]; j--; }
        a[j] = v;
    }
    return a[n / 2];
}

double rc_cap_pf(uint32_t ticks, double tick_hz, double r_ohm, double v0, double vth)
{
    if (tick_hz <= 0 || r_ohm <= 0 || vth <= 0 || v0 <= vth) return -1.0;
    double t = (double)ticks / tick_hz;
    return t / (r_ohm * log(v0 / vth)) * 1e12;
}
