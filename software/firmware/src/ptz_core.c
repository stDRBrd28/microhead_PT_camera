// micro PTZ v6 - hardware independent control core. See ../../PROTOCOL.md
#include "ptz_core.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VEL_TIMEOUT_MS 300.0f
#define SETTLE_TOL 0.3f          // output deg
#define SETTLE_MS 100.0f
#define GIVEUP_MS 1500.0f        // stop driving even if friction keeps us off by < tolerance
#define DEADBAND 0.1f            // shaft deg
#define INTEG_MAX 0.4f
#define STALL_MS 800.0f
#define OVERCURRENT_MA 380.0f    // DRV8833 chops at 400 mA with ISEN 0.5 ohm
#define OVERCURRENT_MS 300.0f
#define HOLD_TOL 1.0f            // output deg
#define KV_ADJ_MAX 0.03f         // duty per deg/s
#define TRACK_ERR 6.0f           // shaft deg: a wrong motor/sensor direction runs away -> stop quickly
#define TRACK_MS 60.0f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float wrap180(float x) {
    x = fmodf(x + 180.0f, 360.0f);
    if (x < 0) x += 360.0f;
    return x - 180.0f;
}

void ptz_cfg_default(ptz_cfg_t *c) {
    memset(c, 0, sizeof(*c));
    c->magic = PTZ_CFG_MAGIC;
    c->size = sizeof(*c);
    c->vmax = 30.0f;
    c->amax = 60.0f;
    c->pmin = -170.0f; c->pmax = 170.0f;
    c->tmin = PTZ_TILT_MIN; c->tmax = PTZ_TILT_MAX;
    c->kp[0] = 0.08f; c->ki[0] = 0.4f; c->kd[0] = 0.0015f;
    c->kp[1] = 0.05f; c->ki[1] = 0.25f; c->kd[1] = 0.0010f;
    c->kv[0] = 0.005f; c->kv[1] = 0.0015f;
    c->dmin[0] = c->dmin[1] = 0.12f;
    c->dmax = 0.9f;
    c->mdir[0] = c->mdir[1] = 1.0f;
    c->sdir[0] = c->sdir[1] = 1.0f;
    c->hold = 1.0f;
    c->sleep_ms = 2000.0f;
}

uint32_t ptz_crc32(const void *data, int len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (int i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

void ptz_init(ptz_t *t, const ptz_cfg_t *cfg) {
    memset(t, 0, sizeof(*t));
    t->cfg = *cfg;
    t->mode = MODE_SLEEP;
    t->out.sleep = true;
}

bool ptz_ready(const ptz_t *t) { return t->sens_init[SH_P] && t->sens_init[SH_S]; }
float ptz_pan(const ptz_t *t) { return t->ang[SH_P]; }
float ptz_tilt(const ptz_t *t) { return (t->ang[SH_S] - t->ang[SH_P]) / PTZ_K; }

static void refs_to_measured(ptz_t *t) {
    t->prof[AX_PAN].x = t->prof[AX_PAN].xt = ptz_pan(t);
    t->prof[AX_TILT].x = t->prof[AX_TILT].xt = ptz_tilt(t);
    t->prof[AX_PAN].v = t->prof[AX_TILT].v = 0.0f;
    t->integ[0] = t->integ[1] = 0.0f;
}

void ptz_sensor(ptz_t *t, int s, float raw, bool ok) {
    if (!ok) {
        if (++t->sens_err[s] > 5) t->flags |= (s == SH_P) ? FL_SENS_P : FL_SENS_S;
        return;
    }
    t->sens_err[s] = 0;
    float r = t->cfg.sdir[s] * raw;
    if (!t->sens_init[s]) {
        float off = t->cfg.off[s];
        if (s == SH_P) {
            t->cont[s] = off + wrap180(r - off);            // pan range < +-180: unambiguous
        } else {
            if (!t->sens_init[SH_P]) return;
            // the tilt range is not centred on 0, so |S - P| can exceed 180: unwrap around its middle
            float mid = t->ang[SH_P] + PTZ_K * PTZ_TILT_MID;
            t->cont[s] = off + mid + wrap180(r - off - mid);
        }
        t->sens_init[s] = true;
        t->raw_last[s] = r;
        t->ang[s] = t->prev[s] = t->cont[s] - off;
        t->vmeas[s] = 0.0f;
        if (ptz_ready(t)) {
            refs_to_measured(t);
            t->mode = MODE_IDLE;
            t->idle_ms = 0.0f;
        }
        return;
    }
    t->cont[s] += wrap180(r - t->raw_last[s]);
    t->raw_last[s] = r;
    t->ang[s] = t->cont[s] - t->cfg.off[s];
}

// trapezoidal reference; returns true when a position move has arrived
static bool prof_step(ptz_prof_t *p, float dt, bool velmode, float vcmd, float lo, float hi, bool *lim) {
    float a = p->amax, vdes;
    float dist = p->xt - p->x;
    if (velmode) {
        vdes = clampf(vcmd, -p->vmax, p->vmax);
    } else {
        if (fabsf(dist) < 1e-4f && fabsf(p->v) <= a * dt) {
            p->x = p->xt;
            p->v = 0.0f;
            return true;
        }
        vdes = copysignf(fminf(p->vmax, sqrtf(2.0f * a * fabsf(dist))), dist);
    }
    p->v += clampf(vdes - p->v, -a * dt, a * dt);
    float nx = p->x + p->v * dt;
    if (!velmode && ((dist > 0 && nx > p->xt) || (dist < 0 && nx < p->xt))) {
        nx = p->xt;
        p->v = 0.0f;
    }
    if (nx < lo) { nx = lo; p->v = 0.0f; *lim = true; }
    if (nx > hi) { nx = hi; p->v = 0.0f; *lim = true; }
    p->x = nx;
    return !velmode && p->x == p->xt && p->v == 0.0f;
}

static void go_idle(ptz_t *t, float epan, float etilt) {
    t->mode = MODE_IDLE;
    t->idle_ms = 0.0f;
    t->integ[0] = t->integ[1] = 0.0f;
    t->idle_err[0] = fabsf(epan);
    t->idle_err[1] = fabsf(etilt);
}

const ptz_out_t *ptz_step(ptz_t *t, float dt, bool drv_fault, float i_p, float i_s) {
    ptz_cfg_t *c = &t->cfg;
    ptz_out_t *o = &t->out;
    float kf = fminf(1.0f, dt / 0.02f);
    t->i_ma[0] += (i_p - t->i_ma[0]) * kf;
    t->i_ma[1] += (i_s - t->i_ma[1]) * kf;
    for (int s = 0; s < 2; s++) {
        float vm = (t->ang[s] - t->prev[s]) / dt;
        t->prev[s] = t->ang[s];
        t->vmeas[s] += (vm - t->vmeas[s]) * kf;
    }
    if (drv_fault) t->flags |= FL_DRVFAULT;

    o->duty[0] = o->duty[1] = 0.0f;
    o->brake = false;
    o->sleep = true;
    if (t->flags & FL_FAULTS) {
        t->mode = MODE_FAULT;
        return o;
    }
    if (!ptz_ready(t)) return o;

    bool done = true, lim = false;
    if (t->mode == MODE_VEL) {
        t->vel_age_ms += dt * 1000.0f;
        if (t->vel_age_ms > VEL_TIMEOUT_MS) ptz_stop(t);  // lost the joystick: decelerate
    }
    if (t->mode == MODE_MOVE || t->mode == MODE_VEL) {
        bool vm = (t->mode == MODE_VEL);
        bool d0 = prof_step(&t->prof[AX_PAN], dt, vm, t->vel_cmd[0], c->pmin, c->pmax, &lim);
        bool d1 = prof_step(&t->prof[AX_TILT], dt, vm, t->vel_cmd[1], c->tmin, c->tmax, &lim);
        done = d0 && d1;
        if (lim) t->flags |= FL_LIMIT;
    }

    // shaft references from the output references (differential)
    float ref[2], vref[2], e[2];
    ref[SH_P] = t->prof[AX_PAN].x;
    ref[SH_S] = t->prof[AX_PAN].x + PTZ_K * t->prof[AX_TILT].x;
    vref[SH_P] = t->prof[AX_PAN].v;
    vref[SH_S] = t->prof[AX_PAN].v + PTZ_K * t->prof[AX_TILT].v;
    e[SH_P] = ref[SH_P] - t->ang[SH_P];
    e[SH_S] = ref[SH_S] - t->ang[SH_S];
    float epan = e[SH_P], etilt = (e[SH_S] - e[SH_P]) / PTZ_K;

    if (t->mode == MODE_IDLE) {
        o->sleep = false;
        o->brake = true;
        t->idle_ms += dt * 1000.0f;
        if (c->hold > 0.5f && (fabsf(epan) > fmaxf(HOLD_TOL, t->idle_err[0] + 0.5f) ||
                               fabsf(etilt) > fmaxf(HOLD_TOL, t->idle_err[1] + 0.5f))) {
            t->mode = MODE_MOVE;                 // pushed off target: drive back
            t->settle_ms = t->done_ms = 0.0f;
        } else {
            if (t->idle_ms > c->sleep_ms) t->mode = MODE_SLEEP;
            return o;
        }
    }
    if (t->mode == MODE_SLEEP) return o;

    // MOVE / VEL: closed loop on both shafts
    o->sleep = false;
    for (int s = 0; s < 2; s++) {
        // Integral action in two forms so that it never carries a cruise duty into the deceleration:
        //  - moving at constant speed: learn the feedforward gain (duty per deg/s), which then scales
        //    down by itself as the reference slows -> no overshoot even if kv is badly guessed
        //  - reference stationary: ordinary integrator against static load / friction
        bool accel = fabsf(vref[s] - t->vref_prev[s]) > 1e-4f;
        t->vref_prev[s] = vref[s];
        if (fabsf(vref[s]) > 1.0f) {
            if (!accel)
                t->kv_adj[s] = clampf(t->kv_adj[s] + c->ki[s] * e[s] * dt / vref[s], -c->kv[s], KV_ADJ_MAX);
        } else if (fabsf(vref[s]) < 1e-3f && fabsf(e[s]) > DEADBAND) {
            t->integ[s] = clampf(t->integ[s] + c->ki[s] * e[s] * dt, -INTEG_MAX, INTEG_MAX);
        }
        float u = c->kp[s] * e[s] + t->integ[s] + c->kd[s] * (vref[s] - t->vmeas[s]) +
                  (c->kv[s] + t->kv_adj[s]) * vref[s];
        t->u[s] = u;
        float duty = 0.0f;
        bool moving_ref = fabsf(vref[s]) > 1e-3f;
        if ((fabsf(e[s]) > DEADBAND || moving_ref) && fabsf(u) > 1e-4f)
            duty = copysignf(fminf(c->dmin[s] + fabsf(u), c->dmax), u);
        o->duty[s] = c->mdir[s] * duty;

        // stall: pushing hard but not turning, or sitting at the chopping current
        if (fabsf(duty) >= 0.6f * c->dmax && fabsf(t->vmeas[s]) < 0.5f) t->stall_ms[s] += dt * 1000.0f;
        else t->stall_ms[s] = 0.0f;
        if (t->i_ma[s] > OVERCURRENT_MA) t->over_i_ms[s] += dt * 1000.0f;
        else t->over_i_ms[s] = 0.0f;
        // runaway: far off target, or clearly moving away from it while driven
        bool away = fabsf(e[s]) > 2.0f && e[s] * t->vmeas[s] < 0.0f && fabsf(t->vmeas[s]) > 10.0f && duty != 0.0f;
        if (fabsf(e[s]) > TRACK_ERR || away) t->track_ms[s] += dt * 1000.0f;
        else t->track_ms[s] = 0.0f;
        if (t->stall_ms[s] > STALL_MS || t->over_i_ms[s] > OVERCURRENT_MS || t->track_ms[s] > TRACK_MS) {
            t->flags |= (s == SH_P) ? FL_STALL_P : FL_STALL_S;
            t->mode = MODE_FAULT;
            o->duty[0] = o->duty[1] = 0.0f;
            o->sleep = true;
            return o;
        }
    }

    if (done && t->mode == MODE_MOVE) {
        t->done_ms += dt * 1000.0f;
        if (fabsf(epan) < SETTLE_TOL && fabsf(etilt) < SETTLE_TOL) t->settle_ms += dt * 1000.0f;
        else t->settle_ms = 0.0f;
        if (t->settle_ms > SETTLE_MS || t->done_ms > GIVEUP_MS) {
            go_idle(t, epan, etilt);
            o->duty[0] = o->duty[1] = 0.0f;
            o->brake = true;
        }
    }
    return o;
}

static int check_ready(const ptz_t *t) {
    if (!ptz_ready(t)) return -3;
    if (t->flags & FL_FAULTS) return -2;
    return 0;
}

static void start_from_rest(ptz_t *t) {
    if (t->mode == MODE_SLEEP || t->mode == MODE_IDLE) refs_to_measured(t);
    t->flags &= (uint8_t)~FL_LIMIT;
    t->settle_ms = t->done_ms = 0.0f;
    t->stall_ms[0] = t->stall_ms[1] = 0.0f;
    t->track_ms[0] = t->track_ms[1] = 0.0f;
}

int ptz_goto(ptz_t *t, float pan, float tilt, float speed) {
    int r = check_ready(t);
    if (r) return r;
    ptz_cfg_t *c = &t->cfg;
    if (pan < c->pmin - 0.01f || pan > c->pmax + 0.01f || tilt < c->tmin - 0.01f || tilt > c->tmax + 0.01f) return -1;
    start_from_rest(t);
    float v = speed > 0.0f ? speed : c->vmax;
    float tgt[2] = {clampf(pan, c->pmin, c->pmax), clampf(tilt, c->tmin, c->tmax)};
    float d[2], m = 1e-3f;
    for (int i = 0; i < 2; i++) {
        d[i] = fabsf(tgt[i] - t->prof[i].x);
        m = fmaxf(m, d[i]);
    }
    for (int i = 0; i < 2; i++) {                 // scale both axes so they arrive together
        float f = d[i] / m;
        t->prof[i].xt = tgt[i];
        t->prof[i].vmax = fmaxf(v * f, 0.2f);
        t->prof[i].amax = fmaxf(c->amax * f, 0.5f);
    }
    t->mode = MODE_MOVE;
    return 0;
}

int ptz_vel(ptz_t *t, float pr, float tr) {
    int r = check_ready(t);
    if (r) return r;
    if (t->mode != MODE_VEL) {
        start_from_rest(t);
        for (int i = 0; i < 2; i++) {
            t->prof[i].vmax = t->cfg.vmax;
            t->prof[i].amax = t->cfg.amax;
        }
    }
    t->vel_cmd[0] = pr;
    t->vel_cmd[1] = tr;
    t->vel_age_ms = 0.0f;
    t->mode = MODE_VEL;
    return 0;
}

void ptz_stop(ptz_t *t) {
    if (t->mode != MODE_MOVE && t->mode != MODE_VEL) return;
    ptz_cfg_t *c = &t->cfg;
    float lo[2] = {c->pmin, c->tmin}, hi[2] = {c->pmax, c->tmax};
    for (int i = 0; i < 2; i++) {
        ptz_prof_t *p = &t->prof[i];
        float stop = p->v * fabsf(p->v) / (2.0f * c->amax);
        p->xt = clampf(p->x + stop, lo[i], hi[i]);
        p->amax = c->amax;
        p->vmax = fmaxf(fabsf(p->v), 0.2f);
        t->vel_cmd[i] = 0.0f;
    }
    t->mode = MODE_MOVE;
    t->settle_ms = t->done_ms = 0.0f;
}

void ptz_sleep(ptz_t *t) {
    if (t->mode == MODE_FAULT || !ptz_ready(t)) return;
    refs_to_measured(t);
    t->mode = MODE_SLEEP;
}

void ptz_clear(ptz_t *t) {
    t->flags &= (uint8_t)~(FL_FAULTS | FL_LIMIT);
    t->sens_err[0] = t->sens_err[1] = 0;
    for (int s = 0; s < 2; s++) t->stall_ms[s] = t->over_i_ms[s] = t->track_ms[s] = 0.0f;
    if (ptz_ready(t)) {
        refs_to_measured(t);
        t->mode = MODE_SLEEP;
    }
}

static void shift_shaft(ptz_t *t, int s, float d) {
    t->cfg.off[s] += d;
    t->ang[s] -= d;
    t->prev[s] -= d;
}

void ptz_cal_pan0(ptz_t *t) {
    if (!ptz_ready(t)) return;
    float d = t->ang[SH_P];
    shift_shaft(t, SH_P, d);
    shift_shaft(t, SH_S, d);                       // keep the tilt
    t->cfg.calibrated |= 1u;
    refs_to_measured(t);
    if (t->mode != MODE_FAULT) t->mode = MODE_SLEEP;
}

void ptz_cal_tilt0(ptz_t *t) {
    if (!ptz_ready(t)) return;
    shift_shaft(t, SH_S, t->ang[SH_S] - t->ang[SH_P]);
    t->cfg.calibrated |= 2u;
    refs_to_measured(t);
    if (t->mode != MODE_FAULT) t->mode = MODE_SLEEP;
}

// ------------------------------------------------------------------ protocol

static int append_csum(char *out, int n) {
    int len = (int)strlen(out);
    uint8_t x = 0;
    for (int i = 0; i < len; i++) x ^= (uint8_t)out[i];
    if (len + 3 < n) snprintf(out + len, (size_t)(n - len), "*%02X", x);
    return (int)strlen(out);
}

static void reply(char *out, int n, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(out, (size_t)n, fmt, ap);
    va_end(ap);
    append_csum(out, n);
}

int ptz_format_state(const ptz_t *t, char *out, int n) {
    uint8_t fl = t->flags;
    if ((t->cfg.calibrated & 3u) != 3u) fl |= FL_NOCAL;
    snprintf(out, (size_t)n, "S %.2f %.2f %.2f %.2f %d %d %c %02X", (double)ptz_pan(t), (double)ptz_tilt(t),
             (double)t->prof[AX_PAN].xt, (double)t->prof[AX_TILT].xt, (int)t->i_ma[0], (int)t->i_ma[1], (char)t->mode, fl);
    return append_csum(out, n);
}

static float *cfg_key(ptz_cfg_t *c, const char *k) {
    static const struct { const char *name; size_t off; } keys[] = {
        {"vmax", offsetof(ptz_cfg_t, vmax)},     {"amax", offsetof(ptz_cfg_t, amax)},
        {"pmin", offsetof(ptz_cfg_t, pmin)},     {"pmax", offsetof(ptz_cfg_t, pmax)},
        {"tmin", offsetof(ptz_cfg_t, tmin)},     {"tmax", offsetof(ptz_cfg_t, tmax)},
        {"kp0", offsetof(ptz_cfg_t, kp[0])},     {"ki0", offsetof(ptz_cfg_t, ki[0])},
        {"kd0", offsetof(ptz_cfg_t, kd[0])},     {"kp1", offsetof(ptz_cfg_t, kp[1])},
        {"ki1", offsetof(ptz_cfg_t, ki[1])},     {"kd1", offsetof(ptz_cfg_t, kd[1])},
        {"kv0", offsetof(ptz_cfg_t, kv[0])},     {"kv1", offsetof(ptz_cfg_t, kv[1])},
        {"dmin0", offsetof(ptz_cfg_t, dmin[0])}, {"dmin1", offsetof(ptz_cfg_t, dmin[1])},
        {"dmax", offsetof(ptz_cfg_t, dmax)},     {"mdir0", offsetof(ptz_cfg_t, mdir[0])},
        {"mdir1", offsetof(ptz_cfg_t, mdir[1])}, {"sdir0", offsetof(ptz_cfg_t, sdir[0])},
        {"sdir1", offsetof(ptz_cfg_t, sdir[1])}, {"hold", offsetof(ptz_cfg_t, hold)},
        {"sleep_ms", offsetof(ptz_cfg_t, sleep_ms)},
    };
    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++)
        if (strcmp(keys[i].name, k) == 0) return (float *)((char *)c + keys[i].off);
    return NULL;
}

static bool parse_f(const char *s, float *v) {
    if (!s) return false;
    char *end;
    *v = strtof(s, &end);
    return end != s && *end == 0 && isfinite(*v);
}

static void upper(char *s) { for (; *s; s++) *s = (char)toupper((unsigned char)*s); }
static void lower(char *s) { for (; *s; s++) *s = (char)tolower((unsigned char)*s); }

void ptz_proto_line(ptz_t *t, const char *line, char *out, int n, const ptz_hooks_t *h) {
    char buf[96];
    size_t len = strlen(line);
    while (len && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) len--;
    if (len >= sizeof(buf)) { reply(out, n, "ERR LONG"); return; }
    memcpy(buf, line, len);
    buf[len] = 0;

    char *star = strrchr(buf, '*');
    if (star) {
        unsigned int want;
        if (strlen(star) != 3 || sscanf(star + 1, "%2x", &want) != 1) { reply(out, n, "ERR CSUM"); return; }
        uint8_t x = 0;
        for (char *p = buf; p < star; p++) x ^= (uint8_t)*p;
        if (x != want) { reply(out, n, "ERR CSUM"); return; }
        *star = 0;
    }

    char *tok[6] = {0};
    int nt = 0;
    for (char *p = strtok(buf, " \t"); p && nt < 6; p = strtok(NULL, " \t")) tok[nt++] = p;
    if (nt == 0) { reply(out, n, "ERR EMPTY"); return; }
    upper(tok[0]);
    const char *cmd = tok[0];
    float a, b, c;

    if (!strcmp(cmd, "PING")) { reply(out, n, "OK PONG"); return; }
    if (!strcmp(cmd, "VER?")) { reply(out, n, "OK VER microptz-fw %s", PTZ_FW_VERSION); return; }
    if (!strcmp(cmd, "STATE?")) { ptz_format_state(t, out, n); return; }
    if (!strcmp(cmd, "GOTO") || !strcmp(cmd, "VEL")) {
        if (!parse_f(tok[1], &a) || !parse_f(tok[2], &b)) { reply(out, n, "ERR ARG"); return; }
        int r;
        if (cmd[0] == 'G') {
            c = 0.0f;
            if (nt > 3 && !parse_f(tok[3], &c)) { reply(out, n, "ERR ARG"); return; }
            r = ptz_goto(t, a, b, c);
        } else {
            r = ptz_vel(t, a, b);
        }
        static const char *err[] = {"OK", "ERR LIMIT", "ERR FAULT", "ERR NOTREADY"};
        reply(out, n, "%s", err[-r]);
        return;
    }
    if (!strcmp(cmd, "STOP")) { ptz_stop(t); reply(out, n, "OK"); return; }
    if (!strcmp(cmd, "SLEEP")) { ptz_sleep(t); reply(out, n, "OK"); return; }
    if (!strcmp(cmd, "CLEAR")) { ptz_clear(t); reply(out, n, "OK"); return; }
    if (!strcmp(cmd, "STREAM")) {
        if (!parse_f(tok[1], &a) || a < 0 || a > 50) { reply(out, n, "ERR ARG"); return; }
        if (h && h->stream) h->stream((int)a);
        reply(out, n, "OK");
        return;
    }
    if (!strcmp(cmd, "CAL") && nt > 1) {
        upper(tok[1]);
        if (!strcmp(tok[1], "PAN0") || !strcmp(tok[1], "TILT0")) {
            if (!ptz_ready(t)) { reply(out, n, "ERR NOTREADY"); return; }
            if (tok[1][0] == 'P') ptz_cal_pan0(t); else ptz_cal_tilt0(t);
            reply(out, n, "OK");
            return;
        }
        reply(out, n, "ERR ARG");
        return;
    }
    if (!strcmp(cmd, "CFG") || !strcmp(cmd, "CFG?")) {
        if (nt < 2) { reply(out, n, "ERR ARG"); return; }
        lower(tok[1]);
        float *p = cfg_key(&t->cfg, tok[1]);
        if (!p) { reply(out, n, "ERR KEY"); return; }
        if (cmd[3] == '?') { reply(out, n, "OK CFG %s %g", tok[1], (double)*p); return; }
        if (!parse_f(tok[2], &a)) { reply(out, n, "ERR ARG"); return; }
        if (strstr(tok[1], "dir")) a = a < 0 ? -1.0f : 1.0f;
        if ((!strcmp(tok[1], "tmin") || !strcmp(tok[1], "tmax")) && (a < PTZ_TILT_MIN || a > PTZ_TILT_MAX)) {
            reply(out, n, "ERR LIMIT");                    // beyond what the head and the flex can do
            return;
        }
        *p = a;
        if (!strncmp(tok[1], "sdir", 4)) {                 // sensor sign changed: re-initialise
            t->sens_init[0] = t->sens_init[1] = false;
            t->mode = MODE_SLEEP;
        }
        reply(out, n, "OK");
        return;
    }
    if (!strcmp(cmd, "SAVE")) {
        if (!h || !h->save) { reply(out, n, "ERR NOSUPPORT"); return; }
        t->cfg.magic = PTZ_CFG_MAGIC;
        t->cfg.size = sizeof(ptz_cfg_t);
        t->cfg.crc = ptz_crc32(&t->cfg, (int)offsetof(ptz_cfg_t, crc));
        h->save(&t->cfg);
        reply(out, n, "OK");
        return;
    }
    if (!strcmp(cmd, "REBOOT")) {
        bool boot = nt > 1 && (upper(tok[1]), !strcmp(tok[1], "BOOT"));
        reply(out, n, "OK");
        if (h && h->reboot) h->reboot(boot);           // caller sends the reply before rebooting
        return;
    }
    reply(out, n, "ERR CMD");
}
