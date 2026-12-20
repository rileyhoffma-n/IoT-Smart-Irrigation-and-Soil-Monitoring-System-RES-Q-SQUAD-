/* irrigation.c - see irrigation.h. Portable C, no hardware calls. */
#include "irrigation.h"

void irr_default_cfg(irr_cfg_t *cfg)
{
    cfg->low_cpct      = 3500;
    cfg->high_cpct     = 4500;
    cfg->max_open_min  = 30;
    cfg->lockout_min   = 60;
    cfg->min_rise_cpct = 200;   /* 2.00 points */
    cfg->stale_min     = 20;    /* two missed 10-minute reports */
}

void irr_init(irr_t *c, const irr_cfg_t *cfg, int32_t now_min)
{
    c->cfg            = *cfg;
    c->valve_open     = false;   /* latching valve cannot report state: start closed */
    c->open_since_min = 0;
    c->lock_until_min = now_min - 1;
    c->baseline_cpct  = 0;
    c->eval_pending   = false;
    c->last_valid_min = now_min;
    c->fault          = IRR_FAULT_NONE;
    c->opens          = 0;
    c->cap_trips      = 0;
}

static void close_valve(irr_t *c)
{
    c->valve_open = false;
}

void irr_report(irr_t *c, int32_t now_min, bool valid, int32_t moisture_cpct)
{
    if (!valid) {
        close_valve(c);          /* never open, and close if open, while readings are bad */
        return;
    }

    c->last_valid_min = now_min;
    if (c->fault == IRR_FAULT_STALE) {
        c->fault = IRR_FAULT_NONE;   /* reports are back */
    }

    /* Did the last capped cycle actually add water? */
    if (c->eval_pending) {
        c->eval_pending = false;
        if (c->cfg.min_rise_cpct > 0 &&
            (moisture_cpct - c->baseline_cpct) < c->cfg.min_rise_cpct) {
            c->fault = IRR_FAULT_INEFFECTIVE;
        }
    }

    if (c->fault == IRR_FAULT_INEFFECTIVE) {
        close_valve(c);
        return;
    }

    if (c->valve_open) {
        if (moisture_cpct >= c->cfg.high_cpct) {
            close_valve(c);      /* reached the target before the cap */
        }
    } else if (moisture_cpct < c->cfg.low_cpct && now_min >= c->lock_until_min) {
        c->valve_open     = true;
        c->open_since_min = now_min;
        c->baseline_cpct  = moisture_cpct;
        c->opens++;
    }
}

void irr_tick(irr_t *c, int32_t now_min)
{
    /* Hard cap: does not depend on any report. */
    if (c->valve_open && (now_min - c->open_since_min) >= c->cfg.max_open_min) {
        close_valve(c);
        c->lock_until_min = now_min + c->cfg.lockout_min;
        c->cap_trips++;
        c->eval_pending = true;  /* baseline stays from when this cycle opened */
    }

    /* Stale watchdog: reports stopped, so do not keep watering on old data. */
    if (c->cfg.stale_min > 0 && (now_min - c->last_valid_min) >= c->cfg.stale_min) {
        if (c->valve_open) {
            close_valve(c);
        }
        if (c->fault == IRR_FAULT_NONE) {
            c->fault = IRR_FAULT_STALE;
        }
    }
}

void irr_clear_fault(irr_t *c, int32_t now_min)
{
    c->fault          = IRR_FAULT_NONE;
    c->eval_pending   = false;
    c->last_valid_min = now_min;
}
