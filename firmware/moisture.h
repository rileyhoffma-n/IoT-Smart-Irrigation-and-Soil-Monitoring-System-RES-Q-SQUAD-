/*
 * moisture.h - soil-moisture conversion from a raw sensor reading to percent.
 *
 * "ticks" is any raw number that INCREASES as soil gets wetter. The SEN0193 ADC reading
 * falls as soil gets wetter, so the bench tool prints ticks = 4095 - raw for it.
 *
 * Calibration is a monotonic piecewise-linear table (up to CAL_MAX_POINTS points), filled
 * from soil samples of known moisture. Two points (dry/wet) is the minimum.
 */
#ifndef RESQ_MOISTURE_H
#define RESQ_MOISTURE_H

#include <stddef.h>
#include <stdint.h>

#define CAL_MAX_POINTS 8

typedef struct {
    uint32_t ticks;
    uint16_t pct_x100;     /* 0..10000 = 0.00..100.00 % */
} cal_point_t;

typedef struct {
    cal_point_t pt[CAL_MAX_POINTS];   /* sorted by ticks ascending */
    uint8_t     n;
} moisture_cal_t;

typedef enum {
    MOIST_OK         = 0,
    MOIST_FAULT_LOW  = 1,   /* far below the dry point: shorted/disconnected probe */
    MOIST_FAULT_HIGH = 2,   /* far above the wet point: probe shorted to a rail / flooded */
    MOIST_BAD_CAL    = -1
} moist_status_t;

void moisture_cal_clear(moisture_cal_t *c);

/* Insert a calibration point. Returns 0, or -1 if the table is full, ticks is 0 or a
 * duplicate, pct > 100.00 %, or the result would not be monotonic (wetter must never
 * read fewer ticks). On failure the table is unchanged. */
int moisture_cal_add(moisture_cal_t *c, uint32_t ticks, uint16_t pct_x100);

/* Convenience: dry reading = 0 %, wet reading = 100 % (requires dry < wet). */
int moisture_cal_2pt(moisture_cal_t *c, uint32_t ticks_dry, uint32_t ticks_wet);

/* Convert ticks to moisture. Values outside the table are clamped to the end points, but a
 * reading below half the dry point or above twice the wet point is reported as a fault
 * (and *pct_x100 is left untouched). Returns moist_status_t. */
int moisture_convert(const moisture_cal_t *c, uint32_t ticks, uint16_t *pct_x100);

/* Median of n samples (n <= 15 recommended). Sorts the array in place. */
uint32_t median_u32(uint32_t *a, size_t n);

/* Capacitance in pF implied by a discharge time (for the timer-tick probe). Returns -1.0 if
 * parameters are invalid. */
double rc_cap_pf(uint32_t ticks, double tick_hz, double r_ohm, double v0, double vth);

#endif
