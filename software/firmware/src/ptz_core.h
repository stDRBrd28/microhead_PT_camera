// micro PTZ v6 - hardware independent control core (closed-loop shafts, profiles, protocol).
// Compiled into the RP2040 firmware and into the host test (test/host_test.c).
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PTZ_FW_VERSION "0.2.0"
#define PTZ_K (48.0f / 16.0f)           // tilt = (S - P) / K  (face gear 48T, pinion 16T)
// Range the mechanics (and the camera flex) allow. tmin / tmax can only be set inside it.
#define PTZ_TILT_MIN (-20.0f)
#define PTZ_TILT_MAX 75.0f
// S - P is only known modulo 360 deg at power-up, so it is decoded around the middle of the range:
// K * (75 + 20) / 2 = 142.5 deg to either side, which has to stay below 180.
#define PTZ_TILT_MID ((PTZ_TILT_MIN + PTZ_TILT_MAX) / 2.0f)

enum { SH_P = 0, SH_S = 1 };              // controlled shafts: pan axis P, inner shaft S
enum { AX_PAN = 0, AX_TILT = 1 };         // output axes

typedef enum { MODE_IDLE = 'I', MODE_MOVE = 'M', MODE_VEL = 'V', MODE_SLEEP = 'Z', MODE_FAULT = 'F' } ptz_mode_t;

#define FL_DRVFAULT 0x01
#define FL_STALL_P 0x02
#define FL_STALL_S 0x04
#define FL_SENS_P 0x08
#define FL_SENS_S 0x10
#define FL_LIMIT 0x20
#define FL_NOCAL 0x40
#define FL_FAULTS (FL_DRVFAULT | FL_STALL_P | FL_STALL_S | FL_SENS_P | FL_SENS_S)

#define PTZ_CFG_MAGIC 0x5A545032u          // "PTZ2"; settings saved for the 40/14 gear (PTZ1) are not used

typedef struct {
    uint32_t magic, size;
    float vmax, amax;                      // output axes, deg/s, deg/s^2
    float pmin, pmax, tmin, tmax;          // soft limits (deg)
    float kp[2], ki[2], kd[2];             // per shaft, duty/deg
    float kv[2];                           // velocity feedforward, duty per shaft deg/s
    float dmin[2], dmax;                   // duty to break static friction / duty ceiling
    float mdir[2], sdir[2];                // motor / sensor direction (+1 / -1)
    float hold;                            // 1: re-engage when pushed off target
    float sleep_ms;                        // idle -> driver sleep
    float off[2];                          // sensor zero offsets (deg, after sdir)
    uint32_t calibrated;
    uint32_t crc;
} ptz_cfg_t;

typedef struct {
    float x, v;                            // reference position / velocity
    float xt;                              // target
    float vmax, amax;                      // limits for the current move
} ptz_prof_t;

typedef struct {
    float duty[2];                         // signed duty per motor (after mdir), -1..1
    bool brake;                            // both bridge inputs high (holds silently)
    bool sleep;                            // DRV8833 nSLEEP low
} ptz_out_t;

typedef struct {
    ptz_cfg_t cfg;
    // sensors
    bool sens_init[2];
    float raw_last[2], cont[2], ang[2], prev[2], vmeas[2];
    int sens_err[2];
    // references
    ptz_prof_t prof[2];
    float vel_cmd[2];
    float vel_age_ms;
    // control
    float integ[2];
    float vref_prev[2];
    float kv_adj[2];                       // learned feedforward correction (cruise only)
    float u[2];
    float settle_ms, done_ms, idle_ms, stall_ms[2], over_i_ms[2], track_ms[2];
    float idle_err[2];                     // residual output error when we stopped driving
    float i_ma[2];
    ptz_mode_t mode;
    uint8_t flags;
    ptz_out_t out;
} ptz_t;

typedef struct {                          // side effects the protocol cannot do itself
    void (*save)(const ptz_cfg_t *cfg);
    void (*reboot)(bool bootsel);
    void (*stream)(int hz);
} ptz_hooks_t;

void ptz_cfg_default(ptz_cfg_t *c);
uint32_t ptz_crc32(const void *data, int len);
void ptz_init(ptz_t *t, const ptz_cfg_t *cfg);

// raw_deg: sensor reading 0..360 (any sign convention, sdir is applied here); ok = false on I2C error
void ptz_sensor(ptz_t *t, int shaft, float raw_deg, bool ok);
// one control period. drv_fault = DRV8833 nFAULT asserted; currents in mA (filtered here)
const ptz_out_t *ptz_step(ptz_t *t, float dt, bool drv_fault, float i_p_ma, float i_s_ma);

float ptz_pan(const ptz_t *t);
float ptz_tilt(const ptz_t *t);
bool ptz_ready(const ptz_t *t);           // both sensors initialised

int ptz_goto(ptz_t *t, float pan, float tilt, float speed);   // 0 ok, -1 limit, -2 fault, -3 not ready
int ptz_vel(ptz_t *t, float pan_rate, float tilt_rate);
void ptz_stop(ptz_t *t);
void ptz_sleep(ptz_t *t);
void ptz_clear(ptz_t *t);
void ptz_cal_pan0(ptz_t *t);
void ptz_cal_tilt0(ptz_t *t);

int ptz_format_state(const ptz_t *t, char *out, int n);
// handles one received line (without '\n'); writes the reply (with checksum, without '\n')
void ptz_proto_line(ptz_t *t, const char *line, char *out, int n, const ptz_hooks_t *hooks);
