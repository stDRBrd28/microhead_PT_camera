// Host test for ptz_core: the control core against a simple plant model.
// Build: python -m ziglang cc -O2 -std=c11 -Wall -Wextra -Isrc test/host_test.c src/ptz_core.c -o host_test.exe
// Plant per shaft: coreless motor (first-order speed lag), static friction, gear backlash, 14-bit sensor.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ptz_core.h"

static int fails, checks;
#define CHECK(cond, ...)                                  \
    do {                                                  \
        checks++;                                         \
        if (!(cond)) {                                    \
            fails++;                                      \
            printf("  FAIL %s:%d  ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while (0)

typedef struct {
    float wmax;        // shaft speed at full duty (deg/s)
    float tau;         // motor speed lag (s)
    float stiction;    // duty needed to start moving
    float backlash;    // deg
    float w, m, x;     // motor speed, motor-side position, shaft position (deg)
    bool blocked;
    bool reversed;     // motor wired the other way round
} shaft_t;

typedef struct {
    ptz_t t;
    shaft_t sh[2];
    float time;
    float raw0[2];     // sensor raw reading at shaft position 0
    float noise;
} sim_t;

static float frand(void) { return (float)rand() / (float)RAND_MAX * 2.0f - 1.0f; }

static float sensor_raw(sim_t *s, int i) {
    float deg = s->raw0[i] + s->t.cfg.sdir[i] * s->sh[i].x + s->noise * frand();
    deg = fmodf(deg, 360.0f);
    if (deg < 0) deg += 360.0f;
    return floorf(deg / 360.0f * 16384.0f) * (360.0f / 16384.0f);       // 14-bit
}

static void plant(sim_t *s, const ptz_out_t *o, float dt) {
    for (int i = 0; i < 2; i++) {
        shaft_t *p = &s->sh[i];
        float d = o->sleep ? 0.0f : o->duty[i] * s->t.cfg.mdir[i] * (p->reversed ? -1.0f : 1.0f);
        float target;
        if (fabsf(d) < p->stiction && fabsf(p->w) < 1.0f) target = 0.0f;
        else target = p->wmax * copysignf(fmaxf(0.0f, fabsf(d) - 0.5f * p->stiction), d) / (1.0f - 0.5f * p->stiction);
        float tau = (d == 0.0f && o->brake) ? 0.005f : (d == 0.0f ? 0.02f : p->tau);
        p->w += (target - p->w) * fminf(1.0f, dt / tau);
        if (p->blocked) p->w = 0.0f;
        p->m += p->w * dt;
        if (p->m - p->x > p->backlash / 2) p->x = p->m - p->backlash / 2;
        if (p->m - p->x < -p->backlash / 2) p->x = p->m + p->backlash / 2;
    }
}

static const ptz_out_t *sim_tick(sim_t *s) {
    const float dt = 0.001f;
    ptz_sensor(&s->t, SH_P, sensor_raw(s, 0), true);
    ptz_sensor(&s->t, SH_S, sensor_raw(s, 1), true);
    float ip = fabsf(s->t.out.duty[0]) * 150.0f + (s->sh[0].blocked ? 400.0f * fabsf(s->t.out.duty[0]) : 0.0f);
    float is = fabsf(s->t.out.duty[1]) * 150.0f + (s->sh[1].blocked ? 400.0f * fabsf(s->t.out.duty[1]) : 0.0f);
    const ptz_out_t *o = ptz_step(&s->t, dt, false, ip, is);
    plant(s, o, dt);
    s->time += dt;
    return o;
}

static float true_pan(sim_t *s) { return s->sh[0].x; }
static float true_tilt(sim_t *s) { return (s->sh[1].x - s->sh[0].x) / PTZ_K; }

static void sim_init(sim_t *s, float pan0, float tilt0) {
    memset(s, 0, sizeof(*s));
    ptz_cfg_t c;
    ptz_cfg_default(&c);
    c.calibrated = 3;
    // sensors mounted at arbitrary angles: calibration offsets say where zero is
    s->raw0[0] = 350.0f;
    s->raw0[1] = 123.4f;
    c.off[0] = 350.0f;
    c.off[1] = 123.4f;
    ptz_init(&s->t, &c);
    s->noise = 0.02f;
    s->sh[0] = (shaft_t){.wmax = 120.0f, .tau = 0.03f, .stiction = 0.10f, .backlash = 0.3f};
    s->sh[1] = (shaft_t){.wmax = 300.0f, .tau = 0.03f, .stiction = 0.10f, .backlash = 0.3f};
    s->sh[0].x = s->sh[0].m = pan0;
    s->sh[1].x = s->sh[1].m = pan0 + PTZ_K * tilt0;
    sim_tick(s);
}

static void cmd(sim_t *s, const char *line, char *out) {
    char buf[96];
    ptz_proto_line(&s->t, line, buf, sizeof(buf), NULL);
    if (out) strcpy(out, buf);
}

// run until the controller stops driving (IDLE) or timeout; track worst errors
typedef struct { float t_arrive, max_over_pan, max_tilt_dev, end_err_pan, end_err_tilt; } move_t;

static move_t run_move(sim_t *s, float tgt_pan, float tgt_tilt, float timeout, FILE *csv) {
    move_t r = {-1, 0, 0, 0, 0};
    float start_pan = true_pan(s), start_tilt = true_tilt(s), t0 = s->time;
    float dir = tgt_pan >= start_pan ? 1.0f : -1.0f;
    while (s->time - t0 < timeout) {
        const ptz_out_t *o = sim_tick(s);
        float over = (true_pan(s) - tgt_pan) * dir;
        if (over > r.max_over_pan) r.max_over_pan = over;
        if (fabsf(tgt_tilt - start_tilt) < 0.5f) {           // tilt is supposed to stay put
            float dev = fabsf(true_tilt(s) - start_tilt);
            if (dev > r.max_tilt_dev) r.max_tilt_dev = dev;
        }
        if (csv && ((int)lroundf((s->time - t0) * 1000.0f)) % 5 == 0)
            fprintf(csv, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%c\n", s->time - t0, s->t.prof[0].x, true_pan(s),
                    s->t.prof[1].x, true_tilt(s), o->duty[0], o->duty[1], s->t.mode);
        if (s->t.mode == MODE_IDLE && r.t_arrive < 0) r.t_arrive = s->time - t0;
        if (r.t_arrive >= 0 && s->time - t0 > r.t_arrive + 0.2f) break;
    }
    r.end_err_pan = fabsf(true_pan(s) - tgt_pan);
    r.end_err_tilt = fabsf(true_tilt(s) - tgt_tilt);
    return r;
}

static void run_for(sim_t *s, float sec) {
    float t0 = s->time;
    while (s->time - t0 < sec) sim_tick(s);
}

int main(void) {
    sim_t s;
    char out[96];
    srand(1);

    printf("[boot] sensors read pan -10 / tilt 5, zero offsets 350 / 123.4 deg (pan crosses the 0/360 raw seam)\n");
    sim_init(&s, -10.0f, 5.0f);
    CHECK(ptz_ready(&s.t), "not ready after first readings");
    CHECK(fabsf(ptz_pan(&s.t) + 10.0f) < 0.05f && fabsf(ptz_tilt(&s.t) - 5.0f) < 0.05f, "boot angles %.3f %.3f",
          ptz_pan(&s.t), ptz_tilt(&s.t));
    CHECK(s.t.mode == MODE_IDLE, "mode %c", s.t.mode);

    printf("[boot] power-up anywhere in the range reads the right tilt (K x tilt goes past 180 deg)\n");
    float worst_boot = 0.0f;
    for (int pan = -170; pan <= 170; pan += 10) {
        for (int k = 0; k <= 38; k++) {
            sim_t b;
            float tilt = PTZ_TILT_MIN + 2.5f * (float)k;             // -20 .. 75
            sim_init(&b, (float)pan, tilt);
            worst_boot = fmaxf(worst_boot, fmaxf(fabsf(ptz_tilt(&b.t) - tilt), fabsf(ptz_pan(&b.t) - (float)pan)));
        }
    }
    printf("       worst error %.3f deg\n", worst_boot);
    CHECK(worst_boot < 0.1f, "boot angle off by %.2f deg", worst_boot);

    printf("[tilt range] -20 and 75 are reached, beyond is refused\n");
    {
        sim_t r;
        sim_init(&r, 0.0f, 0.0f);
        const float ends[2] = {PTZ_TILT_MAX, PTZ_TILT_MIN};
        for (int k = 0; k < 2; k++) {
            char line[32];
            snprintf(line, sizeof(line), "GOTO 0 %g", (double)ends[k]);
            cmd(&r, line, out);
            CHECK(!strncmp(out, "OK", 2), "%s -> %s", line, out);
            move_t q = run_move(&r, 0.0f, ends[k], 10.0f, NULL);
            printf("       %s: arrived %.2f s, final error %.3f\n", line, q.t_arrive, q.end_err_tilt);
            CHECK(q.t_arrive > 0 && q.end_err_tilt < 0.35f && r.t.mode != MODE_FAULT, "%s: error %.3f mode %c", line,
                  q.end_err_tilt, r.t.mode);
        }
        cmd(&r, "GOTO 0 76", out);
        CHECK(!strncmp(out, "ERR LIMIT", 9), "76 -> %s", out);
        cmd(&r, "GOTO 0 -21", out);
        CHECK(!strncmp(out, "ERR LIMIT", 9), "-21 -> %s", out);
        for (int k = 0; k < 60; k++) {
            cmd(&r, "VEL 0 30", out);
            run_for(&r, 0.1f);
        }
        run_for(&r, 1.0f);
        CHECK(true_tilt(&r) < 75.5f && true_tilt(&r) > 74.0f && r.t.mode != MODE_FAULT, "VEL up: tilt %.2f mode %c",
              true_tilt(&r), r.t.mode);
        cmd(&r, "CFG tmax 90", out);
        CHECK(!strncmp(out, "ERR LIMIT", 9) && r.t.cfg.tmax == PTZ_TILT_MAX, "tmax 90 -> %s", out);
        cmd(&r, "CFG tmax 40", out);
        CHECK(!strncmp(out, "OK", 2) && r.t.cfg.tmax == 40.0f, "tmax 40 -> %s", out);
    }

    printf("[goto] 90 / 20 at 30 deg/s (diagonal move)\n");
    FILE *csv = fopen("goto_trace.csv", "w");
    if (csv) fprintf(csv, "t,pan_ref,pan,tilt_ref,tilt,duty_p,duty_s,mode\n");
    cmd(&s, "GOTO 90 20 30", out);
    CHECK(!strncmp(out, "OK", 2), "reply %s", out);
    move_t m = run_move(&s, 90.0f, 20.0f, 10.0f, csv);
    if (csv) fclose(csv);
    printf("       arrived %.2f s, overshoot %.3f deg, final error pan %.3f tilt %.3f\n", m.t_arrive, m.max_over_pan,
           m.end_err_pan, m.end_err_tilt);
    CHECK(m.t_arrive > 0 && m.t_arrive < 4.5f, "arrival time %.2f", m.t_arrive);
    CHECK(m.max_over_pan < 0.5f, "overshoot %.3f", m.max_over_pan);
    CHECK(m.end_err_pan < 0.35f && m.end_err_tilt < 0.35f, "final error %.3f %.3f", m.end_err_pan, m.end_err_tilt);

    printf("[robustness] same move with the motors 0.6x / 1.6x as fast as assumed (gains not retuned)\n");
    for (int k = 0; k < 2; k++) {
        sim_t r;
        float sc = k ? 1.6f : 0.6f;
        sim_init(&r, -10.0f, 5.0f);
        r.sh[0].wmax *= sc;
        r.sh[1].wmax *= sc;
        cmd(&r, "GOTO 90 20 30", out);
        move_t q = run_move(&r, 90.0f, 20.0f, 12.0f, NULL);
        printf("       x%.1f: arrived %.2f s, overshoot %.3f, final error pan %.3f tilt %.3f\n", sc, q.t_arrive,
               q.max_over_pan, q.end_err_pan, q.end_err_tilt);
        CHECK(q.t_arrive > 0 && q.max_over_pan < 0.8f && q.end_err_pan < 0.35f && q.end_err_tilt < 0.35f,
              "x%.1f arrive %.2f over %.3f err %.3f %.3f", sc, q.t_arrive, q.max_over_pan, q.end_err_pan, q.end_err_tilt);
    }

    printf("[pan only] 90 -> -60 with tilt 20 held (differential compensation)\n");
    cmd(&s, "GOTO -60 20", out);
    m = run_move(&s, -60.0f, 20.0f, 12.0f, NULL);
    printf("       arrived %.2f s, tilt deviation during the pan %.3f deg\n", m.t_arrive, m.max_tilt_dev);
    CHECK(m.max_tilt_dev < 0.6f, "tilt moved %.3f deg while panning", m.max_tilt_dev);
    CHECK(m.end_err_pan < 0.35f && m.end_err_tilt < 0.35f, "final error %.3f %.3f", m.end_err_pan, m.end_err_tilt);

    printf("[idle] brake, then driver sleep after 2 s\n");
    run_for(&s, 0.5f);
    CHECK(s.t.mode == MODE_IDLE && s.t.out.brake && s.t.out.duty[0] == 0.0f, "not braking quietly (mode %c)", s.t.mode);
    run_for(&s, 2.0f);
    CHECK(s.t.mode == MODE_SLEEP && s.t.out.sleep, "not asleep (mode %c)", s.t.mode);

    printf("[vel] joystick 20 deg/s right, refreshed every 100 ms for 1 s, then the link drops\n");
    float p0 = true_pan(&s);
    for (int k = 0; k < 10; k++) {
        cmd(&s, "VEL 20 0", out);
        run_for(&s, 0.1f);
    }
    float p1 = true_pan(&s);
    run_for(&s, 1.5f);
    float p2 = true_pan(&s);
    run_for(&s, 0.5f);
    printf("       moved %.2f deg while held, %.2f deg after the last VEL, then %c\n", p1 - p0, p2 - p1, s.t.mode);
    CHECK(p1 - p0 > 12.0f && p1 - p0 < 22.0f, "moved %.2f", p1 - p0);
    CHECK(p2 - p1 < 9.0f, "coasted %.2f deg after watchdog", p2 - p1);
    CHECK(s.t.mode == MODE_IDLE || s.t.mode == MODE_SLEEP, "mode %c", s.t.mode);

    printf("[limits] GOTO 200 rejected; VEL into +170 stops there\n");
    cmd(&s, "GOTO 200 0", out);
    CHECK(!strncmp(out, "ERR LIMIT", 9), "reply %s", out);
    cmd(&s, "GOTO 160 0", out);
    run_move(&s, 160.0f, 0.0f, 15.0f, NULL);
    for (int k = 0; k < 20; k++) {
        cmd(&s, "VEL 30 0", out);
        run_for(&s, 0.1f);
    }
    run_for(&s, 2.0f);
    printf("       pan %.2f, flags %02X\n", true_pan(&s), s.t.flags);
    CHECK(true_pan(&s) < 170.5f && true_pan(&s) > 168.5f, "pan %.2f", true_pan(&s));
    CHECK(s.t.flags & FL_LIMIT, "limit flag not set");

    printf("[hold] push the pan 3 deg by hand while idle -> drives back\n");
    run_for(&s, 0.3f);
    cmd(&s, "GOTO 100 -10", out);
    run_move(&s, 100.0f, -10.0f, 10.0f, NULL);
    s.sh[0].x += 3.0f;
    s.sh[0].m += 3.0f;
    run_for(&s, 1.5f);
    printf("       pan after push %.2f\n", true_pan(&s));
    CHECK(fabsf(true_pan(&s) - 100.0f) < 0.5f, "pan %.2f", true_pan(&s));

    printf("[stall] pan shaft blocked -> fault, GOTO refused, CLEAR recovers\n");
    s.sh[0].blocked = true;
    cmd(&s, "GOTO 0 -10", out);
    run_for(&s, 3.0f);
    CHECK(s.t.mode == MODE_FAULT && (s.t.flags & FL_STALL_P), "mode %c flags %02X", s.t.mode, s.t.flags);
    CHECK(s.t.out.sleep, "driver not off in fault");
    cmd(&s, "GOTO 10 0", out);
    CHECK(!strncmp(out, "ERR FAULT", 9), "reply %s", out);
    s.sh[0].blocked = false;
    cmd(&s, "CLEAR", out);
    cmd(&s, "GOTO 10 0", out);
    CHECK(!strncmp(out, "OK", 2), "reply after CLEAR %s", out);
    m = run_move(&s, 10.0f, 0.0f, 10.0f, NULL);
    CHECK(m.end_err_pan < 0.35f, "after clear error %.3f", m.end_err_pan);

    printf("[runaway] pan motor wired backwards -> stops within a few degrees instead of spinning\n");
    {
        sim_t r;
        sim_init(&r, 0.0f, 0.0f);
        r.sh[0].reversed = true;
        cmd(&r, "GOTO 30 0", out);
        float worst = 0.0f;
        for (int k = 0; k < 3000; k++) {
            sim_tick(&r);
            worst = fmaxf(worst, fabsf(true_pan(&r)));
        }
        printf("       moved at most %.2f deg, mode %c flags %02X\n", worst, r.t.mode, r.t.flags);
        CHECK(r.t.mode == MODE_FAULT && worst < 12.0f, "runaway: moved %.2f, mode %c", worst, r.t.mode);
    }

    printf("[protocol]\n");
    cmd(&s, "PING*10", out);                          // 'P'^'I'^'N'^'G' = 0x10
    CHECK(!strncmp(out, "OK PONG", 7), "checksummed PING -> %s", out);
    cmd(&s, "PING*00", out);
    CHECK(!strncmp(out, "ERR CSUM", 8), "bad checksum -> %s", out);
    cmd(&s, "cfg? VMAX", out);
    CHECK(!strncmp(out, "OK CFG vmax 30", 14), "cfg? -> %s", out);
    cmd(&s, "CFG vmax 45", out);
    CHECK(s.t.cfg.vmax == 45.0f, "cfg set");
    cmd(&s, "FOO", out);
    CHECK(!strncmp(out, "ERR CMD", 7), "unknown -> %s", out);
    cmd(&s, "GOTO 1", out);
    CHECK(!strncmp(out, "ERR ARG", 7), "missing arg -> %s", out);
    cmd(&s, "STATE?", out);
    printf("       %s\n", out);
    CHECK(out[0] == 'S' && strchr(out, '*'), "state line %s", out);
    float tilt_before = ptz_tilt(&s.t);
    cmd(&s, "CAL PAN0", out);
    CHECK(fabsf(ptz_pan(&s.t)) < 0.05f && fabsf(ptz_tilt(&s.t) - tilt_before) < 0.05f, "CAL PAN0 pan %.3f tilt %.3f->%.3f",
          ptz_pan(&s.t), tilt_before, ptz_tilt(&s.t));
    cmd(&s, "CAL TILT0", out);
    CHECK(fabsf(ptz_tilt(&s.t)) < 0.05f, "CAL TILT0 tilt %.3f", ptz_tilt(&s.t));

    printf("\n%d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
