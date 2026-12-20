/* sim_main.c - PC test and simulation harness for irrigation.c.
 *
 * The controller under test is the same irrigation.c that goes on the Wio-E5.
 * The SOIL MODEL here is an assumption, not a measurement (see soil_step()).
 * Build:  gcc -std=c11 -O2 -Wall -Wextra -o sim sim_main.c irrigation.c -lm
 * Run:    ./sim            (writes CSV files into out/, exits nonzero if a check fails)
 */
#include "irrigation.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SAMPLE_MIN 10
#define MAX_MIN    (48 * 60)

/* ------------------------------------------------------------------ checks */
static int g_pass, g_fail;
#define CHK(cond, ...) do { \
    int ok_ = (cond) ? 1 : 0; \
    if (ok_) g_pass++; else g_fail++; \
    printf("  [%s] ", ok_ ? "PASS" : "FAIL"); printf(__VA_ARGS__); printf("\n"); \
} while (0)

/* --------------------------------------------------------------------- rng */
static double g_noise = 0.3;
static bool g_write = true;
static uint64_t g_rng;
static void rng_seed(uint64_t s) { g_rng = s * 0x9E3779B97F4A7C15ULL + 0x1234567ULL; }
static double rng_u(void)
{
    g_rng ^= g_rng >> 12; g_rng ^= g_rng << 25; g_rng ^= g_rng >> 27;
    return (double)((g_rng * 0x2545F4914F6CDD1DULL) >> 11) / 9007199254740992.0;
}
static double rng_gauss(double sd)
{
    double u1 = rng_u(), u2 = rng_u();
    if (u1 < 1e-12) u1 = 1e-12;
    return sd * sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

/* ------------------------------------------------------- assumed soil model */
typedef struct { double base_dry, wet_rate, theta; } soil_t;
static void soil_step(soil_t *s, int minute, bool valve_open)
{
    double diurnal = 1.0 + 0.6 * sin(6.283185307179586 * ((minute / 60.0) - 9.0) / 24.0);
    s->theta -= s->base_dry * diurnal;
    if (valve_open) s->theta += s->wet_rate;
    if (s->theta < 0.0) s->theta = 0.0;
    if (s->theta > 100.0) s->theta = 100.0;
}

/* ---------------------------------------------------------------- scenarios */
typedef struct {
    const char *id, *what;
    int hours;
    int fault_start, fault_end;      /* probe reports invalid at samples in [start,end); -1 = none */
    int stuck_start; double stuck_val;/* from stuck_start the probe reads a valid but wrong value */
    int outage_start, outage_end;    /* gateway outage: reports delivered in [start,end) are lost */
    int latency_min;                 /* sample-to-controller delay (Class A downlink wait) */
    double base_dry;
    bool plausibility;               /* stuck-probe check on */
} scn_t;

typedef struct {
    int opens, open_min, max_cont, cap_trips;
    double min_theta, max_theta, peak_after_first_open, max_meas_after_first_open;
    double pct_30_50;
    int first_open_min;
    int fault_min;                   /* minute the INEFFECTIVE fault latched, -1 none */
    int invalid_open_violations;     /* valve open right after an invalid report */
    int open_during_outage;          /* closed->open transitions inside the outage window */
    int stale_violations;            /* minutes valve open with no valid report for >= stale_min */
    int min_after_fault_open;        /* minutes valve stayed open after the fault began (C, F) */
    int final_fault;
    uint32_t ctrl_opens;
} res_t;

typedef struct { double theta[MAX_MIN]; unsigned char valve[MAX_MIN]; int n;
                 double meas[MAX_MIN / SAMPLE_MIN + 1]; int meas_t[MAX_MIN / SAMPLE_MIN + 1]; int nm; } log_t;

typedef struct { int deliver_at; bool valid; int cpct; } pend_t;

static void run(const scn_t *s, res_t *r, log_t *lg, int fault_after_open_min)
{
    memset(r, 0, sizeof *r);
    r->fault_min = -1; r->first_open_min = -1;
    rng_seed(1);
    soil_t soil = { s->base_dry, 0.50, 50.0 };
    irr_cfg_t cfg; irr_default_cfg(&cfg);
    if (!s->plausibility) cfg.min_rise_cpct = 0;
    irr_t c; irr_init(&c, &cfg, 0);

    int fs = s->fault_start, fe = s->fault_end;
    if (fault_after_open_min >= 0) { fs = fault_after_open_min + 1; fe = fs + 180; }
    int os = s->outage_start, oe = s->outage_end;
    if (os == -2) { os = fault_after_open_min + 1; oe = os + 180; } /* outage right after first open */

    pend_t q[16]; int nq = 0;
    int n = s->hours * 60, cur = 0, open_after = 0, in_band = 0;
    int last_delivered_valid = 0;
    bool prev_valve = false, counting_after = false;
    lg->n = n; lg->nm = 0;
    r->min_theta = 1e9; r->max_theta = -1e9; r->peak_after_first_open = -1e9;
    r->max_meas_after_first_open = -1e9;

    for (int m = 0; m < n; m++) {
        if (m % SAMPLE_MIN == 0) {
            bool invalid = (fs >= 0 && m >= fs && m < fe);
            double meas = 0.0;
            if (!invalid) {
                meas = soil.theta + rng_gauss(g_noise);
                if (s->stuck_start >= 0 && m >= s->stuck_start) meas = s->stuck_val + rng_gauss(g_noise);
                lg->meas[lg->nm] = meas; lg->meas_t[lg->nm] = m; lg->nm++;
                if (r->first_open_min >= 0 && meas > r->max_meas_after_first_open)
                    r->max_meas_after_first_open = meas;
            }
            int cp = (int)lround(meas * 100.0);
            if (cp < 0) cp = 0;
            if (cp > 10000) cp = 10000;
            q[nq++] = (pend_t){ m + s->latency_min, !invalid, cp };
        }
        for (int i = 0; i < nq; ) {
            if (q[i].deliver_at != m) { i++; continue; }
            bool lost = (os >= 0 && m >= os && m < oe);
            if (!lost) {
                irr_report(&c, m, q[i].valid, q[i].cpct);
                if (q[i].valid) last_delivered_valid = m;
                if (!q[i].valid && c.valve_open) r->invalid_open_violations++;
            }
            q[i] = q[--nq];
        }
        irr_tick(&c, m);

        bool v = irr_valve_open(&c);
        if (v && !prev_valve) {
            if (r->first_open_min < 0) r->first_open_min = m;
            if (os >= 0 && m >= os && m < oe) r->open_during_outage++;
        }
        if (c.fault == IRR_FAULT_INEFFECTIVE && r->fault_min < 0) r->fault_min = m;
        if (v && c.cfg.stale_min > 0 && (m - last_delivered_valid) >= c.cfg.stale_min)
            r->stale_violations++;
        if (v) { cur++; r->open_min++; if (cur > r->max_cont) r->max_cont = cur; } else cur = 0;

        int fault_ref = (fs >= 0) ? fs : os;
        if (fault_after_open_min >= 0 && m == fault_ref) counting_after = true;
        if (counting_after) { if (v && open_after == m - fault_ref) open_after++; else counting_after = false; }

        lg->theta[m] = soil.theta; lg->valve[m] = v ? 1 : 0;
        if (soil.theta < r->min_theta) r->min_theta = soil.theta;
        if (soil.theta > r->max_theta) r->max_theta = soil.theta;
        if (r->first_open_min >= 0 && soil.theta > r->peak_after_first_open)
            r->peak_after_first_open = soil.theta;
        if (soil.theta >= 30.0 && soil.theta <= 50.0) in_band++;
        soil_step(&soil, m, v);
        prev_valve = v;
    }
    r->opens = (int)c.opens; r->cap_trips = (int)c.cap_trips; r->ctrl_opens = c.opens;
    r->pct_30_50 = 100.0 * in_band / n;
    r->min_after_fault_open = open_after;
    r->final_fault = (int)c.fault;
}

static void write_csv(const char *id, const log_t *lg)
{
    if (!g_write) return;
    char path[96];
    snprintf(path, sizeof path, "out/%s.csv", id);
    FILE *f = fopen(path, "w");
    if (!f) { perror(path); return; }
    fprintf(f, "t_min,theta,valve\n");
    for (int i = 0; i < lg->n; i++) fprintf(f, "%d,%.3f,%d\n", i, lg->theta[i], lg->valve[i]);
    fclose(f);
    snprintf(path, sizeof path, "out/%s_samples.csv", id);
    f = fopen(path, "w");
    if (!f) { perror(path); return; }
    fprintf(f, "t_min,meas\n");
    for (int i = 0; i < lg->nm; i++) fprintf(f, "%d,%.3f\n", lg->meas_t[i], lg->meas[i]);
    fclose(f);
}

/* -------------------------------------------------------------- unit tests */
static void unit_tests(void)
{
    printf("Controller unit tests (irrigation.c, no soil model)\n");
    irr_cfg_t cfg; irr_default_cfg(&cfg);
    irr_t c;

    irr_init(&c, &cfg, 0);
    CHK(!irr_valve_open(&c), "U1 starts closed");
    irr_report(&c, 0, true, 4000);
    CHK(!irr_valve_open(&c), "U2 40.00 %% while closed stays closed");
    irr_report(&c, 1, true, 3500);
    CHK(!irr_valve_open(&c), "U3 exactly 35.00 %% does not open (strictly below)");
    irr_report(&c, 2, true, 3499);
    CHK(irr_valve_open(&c), "U4 34.99 %% opens");
    irr_report(&c, 3, true, 4400);
    CHK(irr_valve_open(&c), "U5 44.00 %% while open stays open (hysteresis)");
    irr_report(&c, 4, true, 4500);
    CHK(!irr_valve_open(&c), "U6 exactly 45.00 %% closes");

    irr_init(&c, &cfg, 0);
    irr_report(&c, 0, true, 3000);
    irr_report(&c, 5, false, 0);
    CHK(!irr_valve_open(&c), "U7 invalid report closes an open valve");
    irr_report(&c, 6, false, 0);
    CHK(!irr_valve_open(&c), "U8 invalid report never opens");

    irr_init(&c, &cfg, 0);
    irr_report(&c, 0, true, 3000);
    for (int m = 1; m < 30; m++) { irr_report(&c, m, true, 3000); irr_tick(&c, m); }
    CHK(irr_valve_open(&c), "U9 still open at 29 min");
    irr_tick(&c, 30);
    CHK(!irr_valve_open(&c), "U10 cap closes at 30 min even with readings still low");
    irr_report(&c, 31, true, 3400);   /* rose 4 points, still below 35 %% */
    CHK(!irr_valve_open(&c), "U11 locked out right after the cap");
    irr_report(&c, 89, true, 3400);
    CHK(!irr_valve_open(&c), "U12 still locked out at 89 min");
    irr_report(&c, 90, true, 3400);
    CHK(irr_valve_open(&c), "U13 lockout ends at 90 min");

    irr_init(&c, &cfg, 0);
    irr_report(&c, 0, true, 3000);
    irr_tick(&c, 19);
    CHK(irr_valve_open(&c), "U14 19 min without a report: still open");
    irr_tick(&c, 20);
    CHK(!irr_valve_open(&c) && irr_fault(&c) == IRR_FAULT_STALE, "U15 20 min without a report closes the valve (stale)");
    irr_report(&c, 21, true, 4000);
    CHK(irr_fault(&c) == IRR_FAULT_NONE, "U16 stale fault clears on the next valid report");

    irr_init(&c, &cfg, 0);                                  /* effective cycle */
    irr_report(&c, 0, true, 3000);
    for (int m = 1; m <= 30; m++) { if (m % 10 == 0 && m < 30) irr_report(&c, m, true, 3000 + m * 30); irr_tick(&c, m); }
    irr_report(&c, 40, true, 3900);
    CHK(irr_fault(&c) == IRR_FAULT_NONE, "U17 capped cycle that raised moisture: no fault");

    irr_init(&c, &cfg, 0);                                  /* ineffective cycle */
    irr_report(&c, 0, true, 3000);
    for (int m = 1; m <= 30; m++) { if (m % 10 == 0 && m < 30) irr_report(&c, m, true, 3000); irr_tick(&c, m); }
    irr_report(&c, 40, true, 3050);
    CHK(irr_fault(&c) == IRR_FAULT_INEFFECTIVE, "U18 capped cycle with +0.50 point rise: ineffective fault");
    irr_report(&c, 500, true, 2000);
    CHK(!irr_valve_open(&c), "U19 latched fault keeps the valve closed after the lockout");
    irr_clear_fault(&c, 501);
    irr_report(&c, 502, true, 2000);
    CHK(irr_valve_open(&c), "U20 clearing the fault re-enables watering");

    cfg.min_rise_cpct = 0;                                  /* check disabled */
    irr_init(&c, &cfg, 0);
    irr_report(&c, 0, true, 3000);
    for (int m = 1; m <= 30; m++) { if (m % 10 == 0 && m < 30) irr_report(&c, m, true, 3000); irr_tick(&c, m); }
    irr_report(&c, 40, true, 3000);
    CHK(irr_fault(&c) == IRR_FAULT_NONE, "U21 plausibility check can be switched off");
}

/* ------------------------------------------------------------------- main */
static void print_row(const scn_t *s, const res_t *r)
{
    printf("  %-3s %-44s opens %2d  min %3d  longest %2d  caps %2d  moisture %.1f/%.1f\n",
           s->id, s->what, r->opens, r->open_min, r->max_cont, r->cap_trips, r->min_theta, r->max_theta);
}

int main(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "--noise") == 0) { g_noise = atof(argv[2]); g_write = false; }
    unit_tests();

    static log_t lg;
    res_t A, B, C, D, E0, E, F, G, H0, H;
    const scn_t base = { "", "", 48, -1, -1, -1, 0.0, -1, -1, 0, 0.015, true };
    scn_t sA = base, sB = base, sC = base, sD = base, sE0 = base, sE = base, sF = base, sG = base, sH0 = base, sH = base;
    sA.id = "A";  sA.what = "Nominal";
    sB.id = "B";  sB.what = "Probe invalid hours 30-33";           sB.fault_start = 30 * 60; sB.fault_end = 33 * 60;
    sC.id = "C";  sC.what = "Probe fault 1 min after the valve opens";
    sD.id = "D";  sD.what = "Heat wave (dry-down x3)";             sD.base_dry = 0.045;
    sE0.id = "E0"; sE0.what = "Stuck probe at 20 %, check OFF";    sE0.stuck_start = 6 * 60; sE0.stuck_val = 20.0; sE0.plausibility = false;
    sE.id = "E";  sE.what = "Stuck probe at 20 %, check ON";       sE.stuck_start = 6 * 60; sE.stuck_val = 20.0;
    sF.id = "F";  sF.what = "Gateway outage 1 min after valve opens"; sF.outage_start = -2;
    sG.id = "G";  sG.what = "Gateway outage hours 14-26 (valve closed)"; sG.outage_start = 14 * 60; sG.outage_end = 26 * 60;
    sH0.id = "H0"; sH0.what = "Nominal, data age 0 min";
    sH.id = "H";  sH.what = "Nominal, data age 10 min";            sH.latency_min = 10;

    printf("\nSimulation scenarios (soil model assumed, not measured)\n");
    run(&sA, &A, &lg, -1);   write_csv("A", &lg);   print_row(&sA, &A);
    int t_open = A.first_open_min;
    run(&sB, &B, &lg, -1);   write_csv("B", &lg);   print_row(&sB, &B);
    run(&sC, &C, &lg, t_open); write_csv("C", &lg); print_row(&sC, &C);
    run(&sD, &D, &lg, -1);   write_csv("D", &lg);   print_row(&sD, &D);
    run(&sE0, &E0, &lg, -1); write_csv("E0", &lg);  print_row(&sE0, &E0);
    run(&sE, &E, &lg, -1);   write_csv("E", &lg);   print_row(&sE, &E);
    run(&sF, &F, &lg, t_open); write_csv("F", &lg); print_row(&sF, &F);
    run(&sG, &G, &lg, -1);   write_csv("G", &lg);   print_row(&sG, &G);
    run(&sH0, &H0, &lg, -1); write_csv("H0", &lg);  print_row(&sH0, &H0);
    run(&sH, &H, &lg, -1);   write_csv("H", &lg);   print_row(&sH, &H);

    printf("\nDetails\n");
    printf("  first open at minute %d (A)\n", t_open);
    printf("  C: valve stayed open %d min after the fault began\n", C.min_after_fault_open);
    printf("  E0: ineffective fault never latches (min %d), E: fault latched at minute %d, valve open %d of %d min\n",
           E0.fault_min, E.fault_min, E.open_min, 48 * 60);
    printf("  F: valve stayed open %d min after reports stopped\n", F.min_after_fault_open);
    printf("  G: soil fell to %.1f %% during the outage because the valve stayed closed (A min %.1f)\n", G.min_theta, A.min_theta);
    printf("  H0 peak after first watering %.1f (max sample %.1f) vs H peak %.1f (max sample %.1f)\n",
           H0.peak_after_first_open, H0.max_meas_after_first_open, H.peak_after_first_open, H.max_meas_after_first_open);

    printf("\nScenario checks\n");
    const res_t *all[] = { &A, &B, &C, &D, &E0, &E, &F, &G, &H0, &H };
    const char *ids[]  = { "A", "B", "C", "D", "E0", "E", "F", "G", "H0", "H" };
    for (int i = 0; i < 10; i++) {
        CHK(all[i]->max_cont <= 30, "%s: never open more than 30 continuous minutes (longest %d)", ids[i], all[i]->max_cont);
        CHK(all[i]->invalid_open_violations == 0, "%s: valve closed right after every invalid report", ids[i]);
        CHK(all[i]->stale_violations == 0, "%s: valve never open 20+ min after the last valid report", ids[i]);
    }
    CHK(A.opens >= 1, "A: valve opens at least once in 48 h (%d)", A.opens);
    CHK(A.min_theta >= 30.0, "A: moisture stays above 30 %% (min %.1f)", A.min_theta);
    CHK(A.fault_min < 0 && D.fault_min < 0, "A, D: no false ineffective-watering fault");
    CHK(B.fault_min < 0 && C.fault_min < 0, "B, C: no false ineffective-watering fault");
    CHK(D.min_theta >= 30.0, "D: heat wave keeps moisture above 30 %% (min %.1f)", D.min_theta);
    CHK(C.min_after_fault_open <= SAMPLE_MIN, "C: valve closed within one sample interval of the fault (%d min)", C.min_after_fault_open);
    CHK(E0.cap_trips >= 1 && E0.open_min <= 0.36 * 48 * 60, "E0: without the check, cap and lockout hold duty to about one third (%d min)", E0.open_min);
    CHK(E.fault_min >= 0, "E: stuck probe detected (fault at minute %d)", E.fault_min);
    CHK(E.opens == 1 && E.open_min <= 30, "E: watering stops after one capped cycle (%d opens, %d min)", E.opens, E.open_min);
    CHK(E.open_min < E0.open_min, "E: check cuts open time from %d to %d min", E0.open_min, E.open_min);
    CHK(F.min_after_fault_open <= 20, "F: valve closed within 20 min of the last report (%d min)", F.min_after_fault_open);
    CHK(F.open_during_outage == 0 && G.open_during_outage == 0, "F, G: valve never opens during an outage");
    CHK(G.opens >= 1 && G.min_theta > 0.0, "G: control resumes after the outage (%d opens)", G.opens);
    CHK(H.min_theta >= 30.0, "H: 10-minute-old data still keeps moisture above 30 %% (min %.1f)", H.min_theta);

    printf("\nTOTAL: %d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
