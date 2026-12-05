/*
 * Example OrbitSDR plugin: a power squelch with a level meter.
 *
 * I/Q in -> the same I/Q out while its power is above the threshold
 * (with a hang time), nothing otherwise; a second output gives the power
 * in dB (real, one value per input sample) for a Scope.
 *
 *   gcc -O2 -shared -fPIC -I.. -o power_squelch.so power_squelch.c -lm      (Linux)
 *   gcc -O2 -shared -I.. -o power_squelch.dll power_squelch.c               (Windows)
 */
#include "orbitsdr_plugin.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

typedef struct {
    double threshold_db, hang_s, alpha;
    double power;      /* smoothed |x|^2 */
    double open_left;  /* seconds the squelch stays open */
    float* db;         /* the dB output */
    size_t db_cap;
    long long opened;
    int was_open;
} squelch;

static void* create(void) { squelch* s = (squelch*)calloc(1, sizeof(squelch)); s->threshold_db = -30; s->hang_s = 0.2; s->alpha = 0.01; return s; }
static void destroy(void* p) { squelch* s = (squelch*)p; free(s->db); free(s); }
static void set_param(void* p, int i, double v) {
    squelch* s = (squelch*)p;
    if (i == 0) s->threshold_db = v;
    if (i == 1) s->hang_s = v;
    if (i == 2) s->alpha = v > 0 && v <= 1 ? v : 0.01;
}
static void reset(void* p) { squelch* s = (squelch*)p; s->power = 0; s->open_left = 0; s->was_open = 0; }

static void process(void* p, const orb_input* in, int n, orb_host* h) {
    squelch* s = (squelch*)p;
    if (n < 1 || in[0].type != ORB_IQ || in[0].count == 0) return;
    const size_t k = in[0].count;
    if (s->db_cap < k) { s->db = (float*)realloc(s->db, k * sizeof(float)); s->db_cap = k; }
    const float* x = in[0].samples;
    size_t run_start = 0;
    int open = s->open_left > 0;
    for (size_t i = 0; i < k; i++) {
        const double pw = (double)x[2 * i] * x[2 * i] + (double)x[2 * i + 1] * x[2 * i + 1];
        s->power += s->alpha * (pw - s->power);
        const double db = 10.0 * log10(s->power + 1e-20);
        s->db[i] = (float)db;
        if (db > s->threshold_db) s->open_left = s->hang_s;
        else if (s->open_left > 0) s->open_left -= 1.0 / in[0].rate;
        const int now = s->open_left > 0;
        if (now != open) {   /* pass the open stretch on */
            if (open) h->out_iq(h, 0, x + 2 * run_start, i - run_start);
            else run_start = i;
            open = now;
        }
    }
    if (open) h->out_iq(h, 0, x + 2 * run_start, k - run_start);
    if (open && !s->was_open) s->opened++;
    s->was_open = open;
    h->out_real(h, 1, s->db, k);
    char st[96];
    snprintf(st, sizeof(st), "%s, %.1f dB, opened %lld times", open ? "OPEN" : "closed", s->db[k - 1], s->opened);
    h->status(h, st);
}

static const int ins[] = {ORB_IQ};
static const int outs[] = {ORB_IQ, ORB_REAL};
static const char* const names[] = {"Threshold (dB)", "Hang time (s)", "Smoothing (0..1)"};
static const double defs[] = {-30.0, 0.2, 0.01};
static const orb_plugin plugin = {ORBITSDR_PLUGIN_ABI, "Power squelch (plugin)", "I/Q passes while its power is above the threshold",
                                  1, ins, 2, outs, 3, names, defs, create, destroy, set_param, reset, process};

ORB_EXPORT const orb_plugin* orbitsdr_plugin(void) { return &plugin; }
