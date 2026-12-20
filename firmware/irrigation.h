/* irrigation.h - portable irrigation controller for RES-Q-SQUAD.
 *
 * No HAL, no floats, no malloc, no globals. Time is in whole minutes, moisture is in
 * hundredths of a percent (the same 0.01 % unit as the uplink payload), so the same file
 * builds for the STM32WLE5 and for the PC simulation.
 *
 * Rules (design defaults, not calibrated):
 *   - open when a valid report reads below low_cpct, close when it reads high_cpct or more
 *   - open at most max_open_min, then locked out for lockout_min (enforced by irr_tick,
 *     independent of any report, so it still works if reports stop arriving)
 *   - an invalid report closes the valve and the valve stays closed until a valid report
 *   - no valid report for stale_min closes the valve (gateway or link is gone)
 *   - after a full watering cycle ends at the cap, the next valid report must show at least
 *     min_rise_cpct more moisture than when the cycle started; if not, watering is
 *     ineffective (stuck probe, no water) and the controller latches a fault and stays closed
 */
#ifndef RESQ_IRRIGATION_H
#define RESQ_IRRIGATION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t low_cpct;        /* open below this (3500 = 35.00 %) */
    int32_t high_cpct;       /* close at or above this (4500 = 45.00 %) */
    int32_t max_open_min;    /* hard cap on one opening (30) */
    int32_t lockout_min;     /* lockout after a cap trip (60) */
    int32_t min_rise_cpct;   /* required rise after a capped cycle; <= 0 disables the check */
    int32_t stale_min;       /* no valid report this long => close; <= 0 disables */
} irr_cfg_t;

typedef enum {
    IRR_FAULT_NONE = 0,
    IRR_FAULT_STALE,         /* no valid report for stale_min; clears on the next valid report */
    IRR_FAULT_INEFFECTIVE    /* latched until irr_clear_fault() */
} irr_fault_t;

typedef struct {
    irr_cfg_t cfg;
    bool      valve_open;
    int32_t   open_since_min;
    int32_t   lock_until_min;
    int32_t   baseline_cpct;     /* moisture when the current/last cycle started */
    bool      eval_pending;      /* a capped cycle ended; check the next valid report */
    int32_t   last_valid_min;    /* time of the last valid report */
    irr_fault_t fault;
    uint32_t  opens;             /* statistics, useful on the bench too */
    uint32_t  cap_trips;
} irr_t;

void        irr_default_cfg(irr_cfg_t *cfg);
void        irr_init(irr_t *c, const irr_cfg_t *cfg, int32_t now_min);

/* A report arrived. valid=false when the node's flags say the probe is faulty. */
void        irr_report(irr_t *c, int32_t now_min, bool valid, int32_t moisture_cpct);

/* Call at least once a minute from a timer, after any report for that minute. */
void        irr_tick(irr_t *c, int32_t now_min);

/* Operator or dashboard cleared the latched fault (command 0x04). */
void        irr_clear_fault(irr_t *c, int32_t now_min);

static inline bool        irr_valve_open(const irr_t *c) { return c->valve_open; }
static inline irr_fault_t irr_fault(const irr_t *c)      { return c->fault; }

#endif
