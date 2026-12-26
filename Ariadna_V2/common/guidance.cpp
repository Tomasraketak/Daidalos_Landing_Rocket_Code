// =====================================================================
//  Daidalos landing guidance, version 2 — implementation
//
//  See guidance.h for the interface and the frames, and the LandSim_Light
//  README, "The flight algorithm, step by step", for the reasoning behind
//  every number. Section numbers below (S3, S4 ...) refer to that text.
//
//  RULES OF THIS FILE
//    * float only. The M33 has no double-precision hardware.
//    * no malloc, no recursion, every loop has a compile-time bound.
//    * everything that divides is clamped first (t_go, 1/T, 1/q, the axial
//      airspeed in the crossflow term). Each of them blows up somewhere in
//      a real flight.
// =====================================================================
#include "guidance.h"

#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------
//  small helpers
// ---------------------------------------------------------------------
static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static inline void cross3(const float a[3], const float b[3], float o[3])
{
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}
static const float DEG = 0.01745329252f;      // rad per degree
static const float RAD = 57.29577951f;        // degrees per rad

// ---------------------------------------------------------------------
//  parameters
// ---------------------------------------------------------------------
static dg_params_t P;

void dg_params_default(dg_params_t *p)
{
    p->mass_gross    = DG_M_GROSS;
    p->mass_prop     = DG_M_PROP;
    p->wn_tvc        = DG_WN_TVC;
    p->zeta_tvc      = DG_ZETA_TVC;
    p->sched_tvc     = DG_SCHED_TVC;
    p->att_ki        = 2.0f;
    p->att_i_lim     = 0.05f;
    p->wn_fin        = DG_WN_FIN;
    p->zeta_fin      = DG_ZETA_FIN;
    p->sched_fin     = DG_SCHED_FIN;
    p->roll_gain     = DG_ROLL_GAIN;
    p->roll_max_deg  = 2.0f;
    p->tilt_min_deg  = 1.5f;
    p->tilt_slope    = 1.5f;
    p->tilt_cap_deg  = 20.0f;
    p->alt_pad       = 1.0f;
    p->h_ign_bias    = 5.0f;             // fitted with DG_IGN_DELAY_PAD to the ESTIMATED V2 motor (whole-flight Monte Carlo)
    p->h_ign_override = 0.0f;
    p->plan_target   = -0.5f;
    p->plan_margin   = 0.03f;
    p->plan_hold     = 0.30f;
    p->onset_bump    = 4.0f;
    p->onset_timeout = 0.5f;
    p->onset_assumed = 0.15f;
    p->fin_enable    = 1.0f;
    p->fin_max_deg   = DG_FIN_MAX_DEG;
    p->fin_brake     = 1.0f;
    p->fin_min_airspeed = 8.0f;
    p->fin_drift_gain   = 1.5f;
    p->fin_drift_max_deg = 5.0f;
    p->fin_ctrl_lead = 40.0f;
    p->fin_ascent_mode = 2.0f;
    p->fin_adapt     = 1.0f;
    p->fin_gain0     = 1.0f;
    p->wind_obs      = 1.0f;
    p->apo_tilt_deg  = 85.0f;
    p->apo_vz        = 23.0f;
    p->boost_fin_max_deg = 19.0f;
    p->boost_wn      = 5.0f;
    p->boost_spin    = 6.0f;
    p->asc_roll_max_deg = 10.0f;
    p->asc_roll_gain = 6.0f;
    p->home_en       = 1.0f;
    p->home_tilt_deg = 8.0f;
    p->home_vmax     = 3.0f;
    p->cd_body       = DG_CD_BODY;
    p->thrust_scale  = 1.0f;
    p->ign_delay_pad = DG_IGN_DELAY_PAD;
    p->drag_adapt    = 1.0f;
    p->plan_ts_tau   = DG_THRUST_TAU;
    p->fin_dcd_zero  = DG_FIN_CD_ZERO;
    p->fin_dcd_brake = DG_FIN_CD_BRAKE;
    p->diameter      = DG_DIAMETER;
    p->gim_s_full    = DG_GIM_S_FULL;
    p->gim_s_empty   = DG_GIM_S_EMPTY;
    p->gim_j_full    = DG_GIM_J_FULL;
    p->gim_j_empty   = DG_GIM_J_EMPTY;
    p->twd_wf_ratio  = DG_TWD_WF_RATIO;
    p->twd_wf_max    = DG_TWD_WF_MAX;
    p->twd_comp      = 0.0f;
    p->twd_servo_wn  = DG_TWD_SERVO_WN;
    p->twd_lag       = DG_TWD_LAG;
    p->tbl_vz0       = DG_IGN_VZ0;
    p->tbl_dvz       = DG_IGN_DVZ;
    for (int i = 0; i < DG_IGN_N; i++) {
        p->tbl_hmin[i] = DG_IGN_HMIN[i];
        p->tbl_hmax[i] = DG_IGN_HMAX[i];
    }
}

// Derived from the parameters once, not per tick.
static float g_area = DG_AREA;

// The free-fall Cd the vehicle is flying NOW. The airbrake is "control first,
// brake with what is left": when the attitude loop needs travel the splay is
// squeezed and the drag drops towards the fins-neutral value. The fins' extra
// drag is mostly induced, i.e. ~ angle^2, so it is blended on frac^2. Without
// this a squeezed brake reads as a smaller Cd, and the drag scale learned from
// it is then applied to the full-brake fall it was never measured on.
static inline float cd_free_at(float frac)
{
    if (P.fin_enable < 0.5f) return P.cd_body;
    if (P.fin_brake < 0.5f)  return P.cd_body + P.fin_dcd_zero;
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
    return P.cd_body + P.fin_dcd_zero + (P.fin_dcd_brake - P.fin_dcd_zero) * frac * frac;
}

// ---------------------------------------------------------------------
//  state
//
//  Core 0 owns everything here except the three planner outputs, which
//  core 1 writes. Every cross-core field is one naturally aligned 32-bit
//  word: a torn read is impossible and a stale one is one planner period
//  old, which is what a 10 Hz plan is anyway.
// ---------------------------------------------------------------------
typedef struct {
    volatile dg_phase_t phase;
    volatile float t;            // s, this module's own clock (ticks * dt)
    float h_apogee, vh_apogee;
    float h_cmd;                 // commanded ignition altitude
    float t_cmd;                 // time of the ignition command
    volatile float t_burn0;      // time of thrust onset (valid in BURN)
    bool  onset_detected;        // false while the onset is only assumed
    bool  lidar_acquired;
    float a_base;                // axial specific force just before the command
    uint8_t bump_ticks;
    volatile float t_scale;      // estimated thrust / table
    float k_act;                 // modelled clamp position
    float k_cmd;
    bool  gate_open;             // clamp held open through the startup
    float ie[3];                 // attitude error integral
    float t_done;
    // planner outputs (core 1)
    volatile float k_level;
    volatile float plan_resid;
    volatile float t_td_abs;     // predicted touchdown, on this module's clock
    volatile float t_plan;       // when the plan was made
    volatile float t_nom_burn;   // DESCENT: predicted command-to-touchdown time
    float t_last_td;             // DESCENT: when t_nom_burn was last solved (core 1 only)
    volatile float t_ign_abs;    // DESCENT: predicted time of the ignition command
    volatile float band_lo, band_hi;
    float drag_scale;            // measured / modelled free-fall drag
    float brake_frac;            // splay the mixer really gave / requested, filtered
    // fin adaptation
    float kappa;
    float trim[3];               // rad: axis 1, axis 2, roll
    float w_prev[3];
    bool  w_prev_ok;
    float yf[3], rf[3];          // filtered measurements and regressors
    float ym[3], rm[3];          // their slow means
    float r_hist[4][3];          // regressor delay line
    uint8_t r_pos;
    float fin_last[4];
    // wind observer: estimate (world, horizontal), predicted transverse rate,
    // the altitude of the last update and the fin commands on their way out
    float wind[2];
    float w_pred[3];
    float h_wind;
    bool  wobs_run;
    float fin_hist[4][4];
    uint8_t fh_pos;
    // the swinging motor: nozzle pre-filter and servo model, nozzle rad and rad/s
    float pf[2], pfd[2];
    float sm[2], smd[2];
    float sm_hist[DG_TWD_HIST][4];
    uint8_t sm_pos;
    // the pitch-over
    float vz_max;                // fastest climb seen
    bool  pitch_on, pitch_done;
    float pitch_th;              // rad, nose off the vertical, reference
    float pitch_d[2];            // horizontal unit vector the nose goes to
    // the climb: what the fin mixer may use this tick (0 = the general limits)
    float mix_fin_max, mix_roll_max;    // deg
    float mix_q;                        // share of the dynamic pressure at the fins, 0 = all of it
    uint8_t td_ticks;            // touchdown spike
} dg_state_t;

static dg_state_t S;

void dg_set_params(const dg_params_t *p)
{
    P = *p;
    g_area = 0.785398163f * P.diameter * P.diameter;
}
const dg_params_t *dg_get_params(void)   { return &P; }

void dg_init(void)
{
    static bool have_params = false;
    if (!have_params) { dg_params_default(&P); have_params = true; }
    memset(&S, 0, sizeof(S));
    S.phase     = DG_PHASE_IDLE;
    S.t_scale   = 1.0f;
    S.k_act     = DG_CLAMP_MAX;
    S.k_cmd     = DG_CLAMP_MAX;
    S.k_level   = DG_CLAMP_MAX;
    S.gate_open = true;
    S.t_burn0   = -1.0f;
    S.t_td_abs  = -1.0f;
    S.t_nom_burn = -1.0f;
    S.t_last_td = -10.0f;
    S.kappa     = clampf(P.fin_gain0, 0.4f, 2.0f);
    S.drag_scale = 1.0f;
    S.brake_frac = 1.0f;
    S.t_ign_abs = -1.0f;
    g_area = 0.785398163f * P.diameter * P.diameter;
}

// The drag the BURN sees, scaled by what the free fall measured. The scale is
// held to a narrower range here: the burn has the fins stowed, and part of
// what was measured in the free fall was the airbrake.
static inline float cd_burn_now(void)
{
    return (P.cd_body + (P.fin_enable > 0.5f ? P.fin_dcd_zero : 0.0f)) *
           clampf(S.drag_scale, 0.6f, 1.6f);
}

// K = J_p + S L of the swinging motor, interpolated on the propellant burned
// (tb < 0: loaded). kg m2.
static float twd_k(float tb)
{
    float f = 0.0f;
    if (tb > 0.0f && P.mass_prop > 1e-3f) f = clampf(dg_burned(tb) / P.mass_prop, 0.0f, 1.0f);
    const float s = P.gim_s_full + (P.gim_s_empty - P.gim_s_full) * f;
    const float j = P.gim_j_full + (P.gim_j_empty - P.gim_j_full) * f;
    return j + s * DG_L_GIMBAL;
}

// =====================================================================
//  MOTOR TABLE (S11: thrust and cumulative impulse against time)
// =====================================================================
static inline uint8_t motor_seg(float t)
{
    // last index i with T[i] <= t; the table has 17 points, a scan is fine
    uint8_t i = 1;
    while (i + 1 < DG_MOTOR_N - 1 && DG_MOTOR_T[i + 1] <= t) i++;
    return i;
}

float dg_thrust_ref(float t)
{
    if (t < 0.0f || t > DG_BURN_T) return 0.0f;
    uint8_t i = motor_seg(t);
    float span = DG_MOTOR_T[i + 1] - DG_MOTOR_T[i];
    if (span < 1e-9f) return DG_MOTOR_F[i + 1] * P.thrust_scale;
    float f = (t - DG_MOTOR_T[i]) / span;
    return (DG_MOTOR_F[i] + f * (DG_MOTOR_F[i + 1] - DG_MOTOR_F[i])) * P.thrust_scale;
}

float dg_burned(float t)
{
    if (t <= 0.0f)       return 0.0f;
    if (t >= DG_BURN_T)  return P.mass_prop;
    uint8_t i = motor_seg(t);
    float span = DG_MOTOR_T[i + 1] - DG_MOTOR_T[i];
    float f = span < 1e-9f ? 1.0f : (t - DG_MOTOR_T[i]) / span;
    float cum = DG_MOTOR_CUM[i] + f * (DG_MOTOR_CUM[i + 1] - DG_MOTOR_CUM[i]);
    return P.mass_prop * cum / DG_I_TOTAL;
}

static inline float mass_at(float t_burn)
{
    return P.mass_gross - dg_burned(t_burn);
}

// =====================================================================
//  IGNITION ALTITUDE (S3)
//
//  LandSim_Light computes the ignition altitude ON THE GROUND, once per
//  release altitude, because its feasibility search is far too heavy for a
//  flight computer. It splits cleanly in two:
//
//   * which ignition altitudes still land, for a given fall speed there -
//     the BAND [h_min, h_max]. This needs the receding-horizon clamp
//     controller flown to the ground dozens of times: it stays on the PC and
//     arrives here as the tbl.* parameters.
//   * where THIS fall enters that band. That needs the real fall - the
//     altitude and speed the vehicle actually has, and the drag it actually
//     sees - and costs a few hundred steps of a 2-D drag integration. It is
//     done here, ten times a second, for the whole descent.
//
//  Then exactly as find_ignition():
//      pad   = |vz at h_min| * delay + g * delay^2 / 2
//      h_cmd = min(h_min + pad + g.h_ign_bias_m, h_max)
//  Igniting high is recoverable by throttling down, igniting low is not.
// =====================================================================
// h_min of one table entry. A table exported by landsim_export.py writes
// h_min = 0 where no altitude lands at all; read literally that would mean
// "fall to the ground before lighting". There the best effort is to light
// as if the band went on: the last positive h_min, extrapolated along the
// slope of the last two (the band climbs ~linearly with the fall speed).
static float hmin_at(int i)
{
    if (P.tbl_hmin[i] > 0.0f) return P.tbl_hmin[i];
    int j = i;
    while (j > 0 && P.tbl_hmin[j] <= 0.0f) j--;
    if (P.tbl_hmin[j] <= 0.0f) return 0.0f;        // empty table
    float slope = (j > 0 && P.tbl_hmin[j - 1] > 0.0f) ? P.tbl_hmin[j] - P.tbl_hmin[j - 1] : 0.0f;
    if (slope < 0.0f) slope = 0.0f;
    return P.tbl_hmin[j] + slope * (float)(i - j);
}

float dg_ign_band(float vz_abs, float *h_max)
{
    float f = (vz_abs - P.tbl_vz0) / (P.tbl_dvz > 0.1f ? P.tbl_dvz : 0.1f);
    f = clampf(f, 0.0f, (float)(DG_IGN_N - 1));
    int i = (int)f;
    if (i > DG_IGN_N - 2) i = DG_IGN_N - 2;
    float t = f - (float)i;
    float a = hmin_at(i), b = hmin_at(i + 1);
    float lo = a + t * (b - a);
    if (h_max) {
        // a neighbour with no band makes the whole interval "no band": the
        // upper edge is not something to interpolate towards zero
        *h_max = (P.tbl_hmax[i] <= 0.0f || P.tbl_hmax[i + 1] <= 0.0f)
               ? 0.0f : P.tbl_hmax[i] + t * (P.tbl_hmax[i + 1] - P.tbl_hmax[i]);
    }
    return lo;
}

float dg_ign_compute(float h0, float vz0, float vh0, float drag_scale,
                     float *t_to, float *vz_at, float *band_lo, float *band_hi)
{
    const float dt = 0.005f;
    // The rest of the fall is flown at the airbrake splay the vehicle has now
    // (1 = fully out, as LandSim plans it) and at the measured drag scale.
    const float kd = 0.5f * DG_RHO * g_area * cd_free_at(S.brake_frac) *
                     clampf(drag_scale, 0.4f, 2.5f) / P.mass_gross;
    float h = h0, vx = fabsf(vh0), vz = vz0, t = 0.0f;
    float h_lo = -1.0f, v_lo = 0.0f, t_lo = 0.0f, h_hi = -1.0f;
    bool  no_band = false;

    // Already inside the band's upper edge: the cap is "now" (find_ignition
    // caps at h_start - 1 for the same reason).
    float hmx;
    (void)dg_ign_band(fabsf(vz), &hmx);
    if (hmx > 0.0f && h <= hmx) h_hi = h;

    for (int n = 0; n < 8000 && h > 0.5f; n++) {
        float hmin = dg_ign_band(fabsf(vz), &hmx);
        if (h_hi < 0.0f && hmx > 0.0f && h <= hmx) h_hi = h;
        if (h <= hmin) {
            h_lo = h;  v_lo = vz;  t_lo = t;
            no_band = (hmx <= 0.0f);
            break;
        }
        // midpoint step of the coupled 2-D drag fall (freefall_to)
        float v  = sqrtf(vx * vx + vz * vz);
        float ax = -kd * v * vx, az = -kd * v * vz - DG_G;
        float vxm = vx + 0.5f * ax * dt, vzm = vz + 0.5f * az * dt;
        float vm = sqrtf(vxm * vxm + vzm * vzm);
        h  += vzm * dt;
        vx += -kd * vm * vxm * dt;
        vz += (-kd * vm * vzm - DG_G) * dt;
        t  += dt;
    }
    if (h_lo < 0.0f) {                 // never entered: the ground came first
        h_lo = h > 0.5f ? h : 0.5f;  v_lo = vz;  t_lo = t;
    }
    const float d   = P.ign_delay_pad;
    // The bias moves the command inside the band: at most down to its lower edge, and
    // up to its upper one (the cap below). It must act HERE. This is recomputed ten
    // times a second from where the vehicle is, and once it is under h_lo + pad the
    // answer is "now": a bias subtracted from "now" stayed ahead of the vehicle all
    // the way down and the motor lit at 5 m, and one added to it afterwards was not
    // in the countdown, so the cover went late (fw <= 3.41).
    float pad = fabsf(v_lo) * d + 0.5f * DG_G * d * d + P.h_ign_bias;
    if (pad < 0.0f) pad = 0.0f;
    float h_cmd = h_lo + pad;
    float cap = (no_band || h_hi < 0.0f) ? h0 - 1.0f : h_hi;
    if (cap < h_lo) cap = h_lo;
    if (h_cmd > cap) h_cmd = cap;
    if (h_cmd > h0 - 1.0f && !(h_hi >= 0.0f && h_hi >= h0 - 1e-3f)) h_cmd = h0 - 1.0f;

    if (band_lo) *band_lo = h_lo;
    if (band_hi) *band_hi = (no_band || h_hi < 0.0f) ? 0.0f : h_hi;
    if (vz_at || t_to) {
        // time and speed at h_cmd: run the fall again to that altitude
        float hh = h0, vvx = fabsf(vh0), vvz = vz0, tt = 0.0f;
        for (int n = 0; n < 8000 && hh > h_cmd; n++) {
            float v  = sqrtf(vvx * vvx + vvz * vvz);
            float ax = -kd * v * vvx, az = -kd * v * vvz - DG_G;
            float vxm = vvx + 0.5f * ax * dt, vzm = vvz + 0.5f * az * dt;
            float vm = sqrtf(vxm * vxm + vzm * vzm);
            hh  += vzm * dt;
            vvx += -kd * vm * vxm * dt;
            vvz += (-kd * vm * vzm - DG_G) * dt;
            tt  += dt;
        }
        if (vz_at) *vz_at = vvz;
        if (t_to)  *t_to  = tt;
    }
    (void)t_lo;
    return h_cmd;
}

static float ign_or_override(float h_cmd, float h_now)
{
    float h = (P.h_ign_override > 0.0f) ? P.h_ign_override : h_cmd;
    (void)h_now;
    if (h < 5.0f) h = 5.0f;
    return h;
}

float dg_h_ignite(void) { return S.h_cmd; }

void dg_begin_ascent(void)
{
    if (S.phase == DG_PHASE_IDLE) S.phase = DG_PHASE_ASCENT;
}

void dg_begin_descent(float h_apogee, float vh_apogee)
{
    if (S.phase != DG_PHASE_IDLE && S.phase != DG_PHASE_ASCENT) return;
    S.h_apogee  = h_apogee;
    S.vh_apogee = vh_apogee;
    // A first answer from the apogee itself, so there is an h_cmd before the
    // planner's first pass. The planner then replaces it from the real fall.
    float t_to = 0.0f, lo = 0.0f, hi = 0.0f;
    float h = dg_ign_compute(h_apogee, 0.0f, vh_apogee, S.drag_scale, &t_to, nullptr, &lo, &hi);
    S.h_cmd   = ign_or_override(h, h_apogee);
    S.band_lo = lo;
    S.band_hi = hi;
    S.t_ign_abs = S.t + t_to;
    S.phase = DG_PHASE_DESCENT;
}

// =====================================================================
//  GUIDANCE LAW (S4): commanded thrust direction
// =====================================================================
float dg_guidance_dir(float h, float vx, float vy, float vz, float mass,
                      float *ux, float *uy, float *uz)
{
    float svz = fabsf(vz) > 0.5f ? fabsf(vz) : 0.5f;
    float hh  = h > 0.1f ? h : 0.1f;
    float t_go = 2.0f * hh / svz;
    if (t_go < 0.25f) t_go = 0.25f;

    float k_h = 1.0f / t_go;
    float ax = -k_h * vx;
    float ay = -k_h * vy;
    float az = fabsf(vz) / t_go + DG_G;

    // credit the drag: the air is already decelerating the vehicle
    float v = sqrtf(vx * vx + vy * vy + vz * vz);
    if (v > 0.01f) {
        float df = 0.5f * DG_RHO * g_area * cd_burn_now() * v * v;
        float s  = df / (v * mass);
        ax += s * vx;
        ay += s * vy;
        az += s * vz;
    }
    if (az < 0.1f) az = 0.1f;

    // tilt cone: wide up high, tight near the pad, the same in every azimuth
    float max_tilt = clampf(h * P.tilt_slope + P.tilt_min_deg, 0.0f, P.tilt_cap_deg) * DEG;
    float tmax = tanf(max_tilt);
    float rh = sqrtf(ax * ax + ay * ay);
    if (rh > tmax * az && rh > 1e-12f) {
        float s = tmax * az / rh;
        ax *= s;
        ay *= s;
    }
    float n = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
    *ux = ax * n;  *uy = ay * n;  *uz = az * n;
    return t_go;
}

void dg_gimbal_basis(float bx, float by, float bz,
                     float gx, float gy, float gz,
                     float *u1x, float *u1y, float *u1z,
                     float *u2x, float *u2y, float *u2z)
{
    float d  = gx * bx + gy * by + gz * bz;
    float ax = gx - d * bx, ay = gy - d * by, az = gz - d * bz;
    float n  = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 1e-6f) {
        ax = 1.0f - bx * bx;  ay = -bx * by;  az = -bx * bz;
        n = sqrtf(ax * ax + ay * ay + az * az);
        if (n < 1e-6f) { ax = 0.0f; ay = 1.0f; az = 0.0f; n = 1.0f; }
    }
    ax /= n;  ay /= n;  az /= n;
    *u1x = ax;  *u1y = ay;  *u1z = az;
    *u2x = by * az - bz * ay;
    *u2y = bz * ax - bx * az;
    *u2z = bx * ay - by * ax;
}

// =====================================================================
//  CLAMP LAW (S8)
// =====================================================================
bool dg_terminal_active(float h, float vz, float thrust_avail, float mass)
{
    return h < DG_H_TERM && vz > -3.0f && thrust_avail > 1.6f * mass * DG_G;
}

float dg_terminal_throttle(float h, float vz, float mass, float thrust_avail)
{
    float hh = h > 0.05f ? h : 0.05f;
    float vz_ref = -clampf(sqrtf(2.0f * DG_A_TERM * hh), 0.8f, 2.5f);
    float a_cmd = DG_G + DG_KP_VZ * (vz_ref - vz);
    if (a_cmd > DG_A_TERM_MAX) a_cmd = DG_A_TERM_MAX;
    if (thrust_avail < 1.0f) return DG_CLAMP_MIN;
    return clampf(mass * a_cmd / thrust_avail, DG_CLAMP_MIN, DG_CLAMP_MAX);
}

static inline float k_from_plan(float k_level, bool hold_over, float h, float vz,
                                float mass, float thrust_avail)
{
    if (dg_terminal_active(h, vz, thrust_avail, mass))
        return dg_terminal_throttle(h, vz, mass, thrust_avail);
    if (hold_over) return DG_CLAMP_MAX;
    return k_level;
}

// Forward-integrate the vertical channel to the ground, ballistic fall
// after burnout included: a plan that over-brakes, stops in mid-air with a
// spent grain and falls back must be seen as the failure it is.
static float project_core(float h0, float vz0, float t0, float k_level, float t_scale,
                          int n_hold, float *t_td, float ts_inf, float ts_tau);

float dg_project_vz(float h0, float vz0, float t0, float k_level, float t_scale,
                    float *t_td, float ts_inf, float ts_tau)
{
    return project_core(h0, vz0, t0, k_level, t_scale,
                        (int)(P.plan_hold / DG_PLAN_DT + 0.5f), t_td, ts_inf, ts_tau);
}

// The thrust scale `dt_s` seconds ahead: today's deviation decays back to
// the table (LandSim_Light's forecast). tau = 0 holds it.
static inline float ts_forecast(float t_scale, float ts_inf, float ts_tau, float dt_s)
{
    if (ts_tau <= 0.0f) return t_scale;
    return ts_inf + (t_scale - ts_inf) * expf(-dt_s / ts_tau);
}

/**
 * When will it touch down? Neither of the plan's own projections answers it:
 * "level for 0.3 s, then full clamp" is the honest question for CHOOSING a
 * level but stops the vehicle early, and "level held to the ground" crashes
 * early, because the plan deliberately spends little at first and brakes
 * later. The vehicle flies neither: it replans every 100 ms. So the
 * countdown flies the replanning itself forward - LandSim_Light's
 * project_rh(), with a coarser step (it only has to be good to a tenth of a
 * second, and it runs on a core with nothing else to do).
 */
static float touchdown_time(float h0, float vz0, float t0, float k_level, float t_scale,
                            float pad, float k_act0, bool gate0)
{
    // `h0` is the BELIEVED altitude, without the planning margin. The
    // vehicle plans `pad` metres low until the lidar has the ground (about
    // 7 m), then flies the last metre on the terminal law - which is half
    // a second the countdown must not leave out.
    const float LIDAR_H = 7.0f;
    // Like the vehicle: PLAN on the margined thrust, FLY on the estimate -
    // both with the estimate decaying back towards the table.
    const float dt = 0.02f, replan = 0.3f;
    const float kd = 0.5f * DG_RHO * g_area * cd_burn_now();
    float h = h0, vz = vz0, t = t0, since = 0.0f, k = k_level;
    // the clamp as it really moves: rate limited, and held open through the
    // startup until the table makes 30 % of peak
    float k_act = k_act0;
    bool  gate  = gate0;
    for (int n = 0; n < DG_PLAN_NMAX && h > 0.0f; n++) {
        const float hp = (h > LIDAR_H) ? h - pad : h;
        if (since >= replan) {
            float r;
            // the plan made THEN sees the deviation already partly decayed
            const float ts_now = ts_forecast(t_scale, 1.0f, P.plan_ts_tau, t - t0);
            k = dg_solve_plan(hp, vz, t, ts_now * (1.0f - P.plan_margin), &r, nullptr,
                              1.0f - P.plan_margin, P.plan_ts_tau);
            since = 0.0f;
        }
        float tn   = dg_thrust_ref(t) * ts_forecast(t_scale, 1.0f, P.plan_ts_tau, t - t0);
        float mass = mass_at(t);
        float kk   = dg_terminal_active(hp, vz, tn, mass) ? dg_terminal_throttle(hp, vz, mass, tn) : k;
        if (gate && dg_thrust_ref(t) >= DG_THRUST_GATE * DG_PEAK_THRUST * P.thrust_scale) gate = false;
        if (gate) kk = DG_CLAMP_MAX;
        k_act += clampf(kk - k_act, -DG_CLAMP_RATE * dt, DG_CLAMP_RATE * dt);
        float a    = (tn * k_act - kd * vz * fabsf(vz)) / mass - DG_G;
        float vn   = vz + a * dt;
        h  += 0.5f * (vz + vn) * dt;
        vz  = vn;
        t  += dt;
        since += dt;
    }
    return t - t0;
}

static float project_core(float h0, float vz0, float t0, float k_level, float t_scale,
                          int n_hold, float *t_td, float ts_inf, float ts_tau)
{
    float h = h0, vz = vz0, t = t0;
    const float kd = 0.5f * DG_RHO * g_area * cd_burn_now();
    const float dt = DG_PLAN_DT;
    // The planned level is held for n_hold steps and the projection then
    // assumes FULL clamp. Counted in steps, not by comparing an accumulated
    // float time against the limit: that comparison is decided by rounding
    // (15 * 0.02 is or is not > 0.3) and one step of difference is 0.6 m/s.
    int n = 0;
    while (h > 0.0f && n < DG_PLAN_NMAX) {
        float tn   = dg_thrust_ref(t) * ts_forecast(t_scale, ts_inf, ts_tau, t - t0);
        float mass = mass_at(t);
        float k    = k_from_plan(k_level, n >= n_hold, h, vz, mass, tn);
        float a    = (tn * k - kd * vz * fabsf(vz)) / mass - DG_G;
        float vn   = vz + a * dt;
        h  += 0.5f * (vz + vn) * dt;
        vz  = vn;
        t  += dt;
        n++;
    }
    if (t_td) *t_td = t - t0;
    return vz;
}

// The touchdown speed is NOT monotone in the clamp level: too little
// crashes, enough lands, too much stops the vehicle in mid-air and drops
// it. So: scan, bracket the FIRST crossing from below, bisect only that;
// if nothing reaches the target, ternary-search the peak.
float dg_solve_plan(float h, float vz, float t, float t_scale,
                    float *resid, float *t_td, float ts_inf, float ts_tau)
{
    const int   n_scan = 10;
    const float kmin = DG_CLAMP_MIN, kmax = DG_CLAMP_MAX;
    const float target = P.plan_target;
    float best_k = kmin, best_f = -1.0e9f, best_t = 0.0f;
    float prev_k = kmin;
    float lo = -1.0f, hi = -1.0f, tt = 0.0f;

    for (int i = 0; i < n_scan; i++) {
        float k = kmin + (kmax - kmin) * (float)i / (float)(n_scan - 1);
        float f = dg_project_vz(h, vz, t, k, t_scale, &tt, ts_inf, ts_tau) - target;
        if (f > best_f) { best_f = f; best_k = k; best_t = tt; }
        if (f >= 0.0f) {
            if (i == 0) {
                if (resid) *resid = f;
                if (t_td)  *t_td  = tt;
                return kmin;
            }
            lo = prev_k;  hi = k;  best_t = tt;
            break;
        }
        prev_k = k;
    }

    if (lo < 0.0f) {
        float a = best_k - (kmax - kmin) / (float)(n_scan - 1);
        float c = best_k + (kmax - kmin) / (float)(n_scan - 1);
        if (a < kmin) a = kmin;
        if (c > kmax) c = kmax;
        for (int i = 0; i < 12; i++) {
            float m1 = a + (c - a) / 3.0f;
            float m2 = c - (c - a) / 3.0f;
            float t1, t2;
            float f1 = dg_project_vz(h, vz, t, m1, t_scale, &t1, ts_inf, ts_tau) - target;
            float f2 = dg_project_vz(h, vz, t, m2, t_scale, &t2, ts_inf, ts_tau) - target;
            if (f1 > best_f) { best_f = f1; best_k = m1; best_t = t1; }
            if (f2 > best_f) { best_f = f2; best_k = m2; best_t = t2; }
            if (f1 < f2) a = m1; else c = m2;
        }
        if (resid) *resid = best_f;
        if (t_td)  *t_td  = best_t;
        return best_k;
    }

    for (int i = 0; i < 10; i++) {
        float mid = 0.5f * (lo + hi);
        float f = dg_project_vz(h, vz, t, mid, t_scale, &tt, ts_inf, ts_tau) - target;
        if (f >= 0.0f) { hi = mid; best_t = tt; }
        else             lo = mid;
    }
    if (resid) *resid = 0.0f;
    if (t_td)  *t_td  = best_t;
    return hi;
}

// =====================================================================
//  FIN MIXER (S6)
//
//  delta_i = roll + A cos(phi_i) + B sin(phi_i) + crossflow_i + brake*(+,-,+,-)
//
//  `kappa` and `trim` are the on-line estimates: the fins are assumed to
//  deliver kappa times the modelled torque per radian, plus a constant
//  offset of `trim` radians of equivalent deflection per channel. With
//  kappa = 1 and trim = 0 this is the simulation's mixer exactly.
// =====================================================================
void dg_fin_mix(const float b[3], const float u1[3], const float u2[3],
                const float v[3], const float tau[3], float tau_roll,
                float brake, float kappa, const float trim[3],
                bool control, float out_deg[4])
{
    const float fin_max = S.mix_fin_max > 0.0f ? S.mix_fin_max : P.fin_max_deg;
    const float amax    = DG_FIN_STALL_DEG - DG_FIN_STALL_MARGIN;

    float v2 = dot3(v, v);
    float q  = 0.5f * DG_RHO * v2 * (S.mix_q > 0.0f ? S.mix_q : 1.0f);
    float k_t = 2.0f * DG_FIN_ARM * q * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT;
    float k_r = 4.0f * DG_FIN_ROLL_ARM * q * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT;
    // Below this airspeed the 1/q in the inversion runs away and the four
    // fins saturate asymmetrically, which is a roll torque.
    if (sqrtf(v2) < P.fin_min_airspeed) { k_t = 0.0f; k_r = 0.0f; }
    if (!control) k_t = 0.0f;

    float a_cmd = 0.0f, b_cmd = 0.0f, d_roll = 0.0f;
    if (k_t > 1e-6f) {
        // NOTE THE MINUS: the fins are aft of the CG, so for the same force
        // they make the opposite torque to the nozzle.
        a_cmd = (-dot3(tau, u1) / k_t - trim[0]) / kappa;
        b_cmd = (-dot3(tau, u2) / k_t - trim[1]) / kappa;
    }
    if (k_r > 1e-6f) {
        d_roll = (tau_roll / k_r - trim[2]) / kappa;
        const float roll_max = (S.mix_roll_max > 0.0f ? S.mix_roll_max : P.roll_max_deg) * DEG;
        d_roll = clampf(d_roll, -roll_max, roll_max);
    }
    a_cmd  = clampf(a_cmd * RAD, -fin_max, fin_max);
    b_cmd  = clampf(b_cmd * RAD, -fin_max, fin_max);
    d_roll = d_roll * RAD;

    float va = -dot3(v, b);                 // axial airspeed, nose to tail
    if (va < 3.0f) va = 3.0f;

    float ctrl[4];
    float room = fin_max;
    for (int i = 0; i < 4; i++) {
        // phi_i = i * 90 deg: cos/sin are 1,0 / 0,1 / -1,0 / 0,-1
        const float ca = (i == 0) ? 1.0f : (i == 2 ? -1.0f : 0.0f);
        const float sa = (i == 1) ? 1.0f : (i == 3 ? -1.0f : 0.0f);
        float r[3] = { ca * u1[0] + sa * u2[0], ca * u1[1] + sa * u2[1],
                       ca * u1[2] + sa * u2[2] };
        float n[3];
        cross3(b, r, n);
        float xflow = (dot3(v, n) / va) * RAD;
        // With the attitude loop not flying the fins, leave them to see the
        // crossflow: that is what makes a fin a fin. Cancelling it turns
        // them into weathervanes and leaves only the body's own margin.
        float xf_c = (k_t > 1e-6f) ? xflow : 0.0f;
        float c = d_roll + a_cmd * ca + b_cmd * sa + xf_c;
        // never command a fin past the stall: clip the ANGLE OF ATTACK
        float a_i = c - xflow;
        if (a_i > amax)       c = xflow + amax;
        else if (a_i < -amax) c = xflow - amax;
        c = clampf(c, -fin_max, fin_max);
        // Broadside: the flow is so far off the axis that no deflection can
        // unstall the fin. The rule above would then turn it edge-on to the wind
        // and give away the only thing that still rights the vehicle - it used to
        // hang there, 45 deg off, all the way to the ground (fw <= 3.39). A
        // stalled fin is a flat plate: present as much, or as little, of it as
        // the demanded side of the torque asks for.
        const float flow = atan2f(dot3(v, n), -dot3(v, b)) * RAD;
        if (fabsf(flow) > fin_max + DG_FIN_STALL_DEG && v2 > 9.0f) {
            const float sg = (flow > 0.0f ? 1.0f : -1.0f) * (fabsf(flow) > 90.0f ? -1.0f : 1.0f);
            c = (a_i * flow <= 0.0f) ? -sg * fin_max : sg * fin_max;
        }
        ctrl[i] = c;
        float r1 = fin_max - fabsf(c);
        if (r1 < room) room = r1;
        float r2 = amax - fabsf(c - xflow);
        if (r2 < room) room = r2;
    }
    if (room < 0.0f) room = 0.0f;
    // control first, brake with what is left, and THE SAME on all four
    if (brake > room) brake = room;
    for (int i = 0; i < 4; i++) {
        float alt = (i % 2 == 0) ? 1.0f : -1.0f;
        out_deg[i] = clampf(ctrl[i] + brake * alt, -fin_max, fin_max);
    }
}

// =====================================================================
//  FIN ADAPTATION
//
//  The simulation's fins are a CFD table. The real ones will not match it:
//  the lift slope, the hinge linkage ratio, a servo horn one spline off.
//  So the controller measures what the fins actually do.
//
//  Model, per transverse axis and for roll, in "equivalent deflection":
//
//      y = kappa * (delivered command) + trim
//
//  where y is the deflection the MODEL says would have produced the
//  angular acceleration the gyro just measured (after removing the torques
//  the controller models: body aero and the gyroscopic term). kappa = 1
//  and trim = 0 mean the model is right.
//
//  Estimation is a normalised gradient step, deliberately not a recursive
//  least squares: with no excitation an RLS covariance winds up, and the
//  free fall is mostly un-excited. The step for kappa is scaled by the
//  command energy, so it only moves when the fins are actually working;
//  the trims move slowly all the time. Measurement and regressor go
//  through the same first-order filter, and the regressor is delayed by
//  the servo and link latency, so the comparison is like for like.
//
//  It runs only with the motor OFF. During the burn the nozzle is the
//  dominant torque and the regression would learn the nozzle's errors as
//  fin errors; the estimates are frozen at ignition.
// =====================================================================
static const float ADAPT_TAU     = 0.06f;    // s, filter on both sides
static const float ADAPT_TAU_MEAN = 1.0f;    // s, the slow means
static const float ADAPT_MU_K    = 0.03f;    // per tick, kappa
static const float ADAPT_MU_C    = 0.004f;   // per tick, trims
static const float ADAPT_KMIN    = 0.4f;
static const float ADAPT_KMAX    = 2.0f;
static const float ADAPT_TRIM_MAX = 4.0f * 0.01745329252f;

static void fin_adapt_step(const dg_nav_t *nav, const float v[3], const float b[3],
                           const float u1[3], const float u2[3], const float tau_model[3],
                           float I_t, float I_a, float w_roll)
{
    const float w[3] = { nav->wx, nav->wy, nav->wz };
    if (!S.w_prev_ok) {
        memcpy(S.w_prev, w, sizeof(w));
        S.w_prev_ok = true;
        return;
    }
    float dw[3] = { (w[0] - S.w_prev[0]) * DG_CTRL_HZ, (w[1] - S.w_prev[1]) * DG_CTRL_HZ,
                    (w[2] - S.w_prev[2]) * DG_CTRL_HZ };
    memcpy(S.w_prev, w, sizeof(w));

    // v is the velocity through the AIR (ground velocity minus the wind estimate)
    float v2 = dot3(v, v);
    float q  = 0.5f * DG_RHO * v2;
    float k_t = 2.0f * DG_FIN_ARM * q * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT;
    float k_r = 4.0f * DG_FIN_ROLL_ARM * q * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT;
    if (sqrtf(v2) < P.fin_min_airspeed + 4.0f || k_t < 1e-3f) return;

    // What the fins were last told, as angles of attack per channel.
    float va = -dot3(v, b);
    if (va < 3.0f) va = 3.0f;
    float a[4];
    for (int i = 0; i < 4; i++) {
        const float ca = (i == 0) ? 1.0f : (i == 2 ? -1.0f : 0.0f);
        const float sa = (i == 1) ? 1.0f : (i == 3 ? -1.0f : 0.0f);
        float r[3] = { ca * u1[0] + sa * u2[0], ca * u1[1] + sa * u2[1],
                       ca * u1[2] + sa * u2[2] };
        float n[3];
        cross3(b, r, n);
        // angle of attack actually flown: deflection, minus the crossflow,
        // minus what the fin's own motion (w x p) adds. The last term is the
        // fins' aerodynamic damping; putting it in the regressor rather than
        // in the model means it scales with kappa, as it physically does.
        float p[3] = { DG_FIN_ARM * b[0] + DG_FIN_ROLL_ARM * r[0],
                       DG_FIN_ARM * b[1] + DG_FIN_ROLL_ARM * r[1],
                       DG_FIN_ARM * b[2] + DG_FIN_ROLL_ARM * r[2] };
        float wxp[3];
        cross3(w, p, wxp);
        a[i] = S.fin_last[i] * DEG - (dot3(v, n) + dot3(wxp, n)) / va;
    }
    float reg_now[3] = { 0.5f * (a[0] - a[2]), 0.5f * (a[1] - a[3]),
                         0.25f * (a[0] + a[1] + a[2] + a[3]) };

    // delay line: 3 ticks of servo + link latency
    float reg[3];
    memcpy(reg, S.r_hist[S.r_pos], sizeof(reg));
    memcpy(S.r_hist[S.r_pos], reg_now, sizeof(reg_now));
    S.r_pos = (uint8_t)((S.r_pos + 1) & 3);

    // The deflection the model says explains the measured acceleration.
    // tau_fin = I*dw - tau_model, and tau_fin.u1 = -k_t * (deflection).
    float tm[3] = { I_t * dw[0] - tau_model[0], I_t * dw[1] - tau_model[1],
                    I_t * dw[2] - tau_model[2] };
    float y[3] = { -dot3(tm, u1) / k_t, -dot3(tm, u2) / k_t,
                   I_a * dot3(dw, b) / k_r };
    (void)w_roll;

    float alpha = DG_CTRL_DT / (ADAPT_TAU + DG_CTRL_DT);
    for (int i = 0; i < 3; i++) {
        S.yf[i] += alpha * (y[i]   - S.yf[i]);
        S.rf[i] += alpha * (reg[i] - S.rf[i]);
    }

    // kappa is learned from the CHANGES only (signals with their slow means
    // removed), the trims from the means. A constant the model does not
    // know about - wind on the fins, a bent fin - is then a trim, and cannot
    // masquerade as a gain just because the command happens to be non-zero.
    float beta = DG_CTRL_DT / (ADAPT_TAU_MEAN + DG_CTRL_DT);
    float num = 0.0f, den = 2.5e-5f;          // (0.29 deg)^2 dead zone
    for (int i = 0; i < 3; i++) {
        S.ym[i] += beta * (S.yf[i] - S.ym[i]);
        S.rm[i] += beta * (S.rf[i] - S.rm[i]);
        float dy = S.yf[i] - S.ym[i];
        float dr = S.rf[i] - S.rm[i];
        num += dr * (dy - S.kappa * dr);
        den += dr * dr;
    }
    S.kappa = clampf(S.kappa + ADAPT_MU_K * num / den, ADAPT_KMIN, ADAPT_KMAX);
    // With the wind observer on, a constant on the steering axes is already
    // spoken for: wind and a bent fin look the same to the gyros, and two
    // integrators chasing one residual fight each other until the vehicle
    // tumbles (found in the closed-loop Monte Carlo). The roll trim is not
    // ambiguous and is always learned.
    for (int i = (P.wind_obs > 0.5f) ? 2 : 0; i < 3; i++) {
        float e = S.ym[i] - (S.kappa * S.rm[i] + S.trim[i]);
        S.trim[i] = clampf(S.trim[i] + ADAPT_MU_C * e, -ADAPT_TRIM_MAX, ADAPT_TRIM_MAX);
    }
}

// The clamp once the vehicle is down: SHUT, and it stays shut. Nearly every
// landing is flown with propellant left, and with the clamp open the rest of
// the grain makes up to four times the weight: the vehicle would lift off
// again, nozzle parked and nobody steering. It opens again only when the
// guidance is re-initialised on the ground (DISARM, power cycle).
static const float CLAMP_WHEN_DOWN = DG_CLAMP_MIN;

// Where to lean to drift the way we want: over the ground velocity minus the
// velocity that would carry the vehicle to the pad in t_left. The thrust axis
// leans INTO the unwanted drift, climbing and falling alike, and the body's own
// normal force pushes back. b_z = +1 falling, -1 climbing.
static void lean_dir(const dg_nav_t *nav, float t_left, float b_z, float u[3])
{
    float dx = nav->vx, dy = nav->vy;
    float cap = P.fin_drift_max_deg;
    if (P.home_en > 0.5f && nav->pos_ok) {
        const float k = -1.0f / (t_left > 2.0f ? t_left : 2.0f);
        float wx = k * nav->px, wy = k * nav->py;
        const float m = sqrtf(wx * wx + wy * wy);
        if (m > P.home_vmax) { wx *= P.home_vmax / m;  wy *= P.home_vmax / m; }
        dx -= wx;  dy -= wy;
        cap = P.home_tilt_deg;
    }
    u[0] = 0.0f;  u[1] = 0.0f;  u[2] = b_z;
    const float dv = sqrtf(dx * dx + dy * dy);
    if (P.fin_drift_gain <= 0.0f || dv < 0.2f || fabsf(nav->vz) < P.fin_min_airspeed) return;
    const float tl = tanf(clampf(dv * P.fin_drift_gain, 0.0f, cap) * DEG);
    const float n  = 1.0f / sqrtf(tl * tl + 1.0f);
    u[0] = tl * dx / dv * n;
    u[1] = tl * dy / dv * n;
    u[2] = b_z * n;
}

// The pitch-over: start it, move its reference, and return the direction the
// thrust axis should have. False when it is not running.
static bool pitch_step(const dg_nav_t *nav, const float b[3], float u[3], float w_ff[3])
{
    w_ff[0] = w_ff[1] = w_ff[2] = 0.0f;
    if (nav->vz > S.vz_max) S.vz_max = nav->vz;
    const bool boosting = nav->a_axial < -DG_BOOST_ACC;
    if (!S.pitch_on && !S.pitch_done && S.phase == DG_PHASE_ASCENT && !boosting &&
        P.apo_tilt_deg > 0.5f && P.fin_ascent_mode > 1.5f && P.fin_enable > 0.5f &&
        P.apo_vz > 1.0f && S.vz_max > P.apo_vz && nav->vz < P.apo_vz && nav->vz > 0.0f &&
        nav->h > DG_PITCH_H_MIN) {
        // INTO the air that is left at the top: with the climb speed gone, the
        // drift through the air (ground velocity minus the wind the observer
        // found on the way up) is what the fins feel, and they swing the nose
        // into it. Pitching the other way is pitching against the fins, and the
        // vehicle stops half way. The pad only gets a say when the air is quiet.
        float dx = -b[0] + (nav->vx - S.wind[0]), dy = -b[1] + (nav->vy - S.wind[1]);
        if (P.home_en > 0.5f && nav->pos_ok) {
            const float t_up = nav->vz / DG_G;
            const float t_left = t_up + sqrtf(2.0f * (nav->h + 0.5f * nav->vz * t_up) / DG_G);
            const float mx = nav->px + nav->vx * t_left, my = nav->py + nav->vy * t_left;
            const float m = sqrtf(mx * mx + my * my);
            if (m > DG_HOME_DEAD_M) { dx -= DG_PITCH_PAD_W * mx / m;  dy -= DG_PITCH_PAD_W * my / m; }
        }
        float n = sqrtf(dx * dx + dy * dy);
        if (n < 1e-3f) { dx = 1.0f;  dy = 0.0f;  n = 1.0f; }
        S.pitch_d[0] = dx / n;  S.pitch_d[1] = dy / n;
        S.pitch_th = acosf(clampf(-b[2], -1.0f, 1.0f));
        S.pitch_on = true;
    }
    if (!S.pitch_on) return false;
    if (nav->vz < -DG_PITCH_VZ_END || S.pitch_th > 170.0f * DEG) {
        S.pitch_on = false;
        S.pitch_done = true;
        return false;
    }
    const float rate = P.apo_tilt_deg * DEG * DG_G / P.apo_vz;
    float sn = sinf(S.pitch_th), cs = cosf(S.pitch_th);
    // hold the reference when the vehicle does not keep up
    const float bu = -b[0] * S.pitch_d[0] * sn - b[1] * S.pitch_d[1] * sn - b[2] * cs;
    if (bu > cosf(DG_PITCH_LAG_MAX * DEG)) {
        S.pitch_th += rate * DG_CTRL_DT;
        w_ff[0] = -S.pitch_d[1] * rate;
        w_ff[1] =  S.pitch_d[0] * rate;
    }
    u[0] = -S.pitch_d[0] * sn;  u[1] = -S.pitch_d[1] * sn;  u[2] = -cs;
    return true;
}

// =====================================================================
//  WIND OBSERVER (free fall, fins flying) - LandSim_Light, 2nd audit
//
//  There is no air data on board, so every aerodynamic term would be
//  computed from the GROUND velocity - and at 15 m/s of fall a 4 m/s wind is
//  15 deg of angle of attack the controller does not know about. The fins
//  are then feathered into the wrong crossflow, the body feedforward cancels
//  the wrong moment, and once the fin command clips the vehicle diverges to
//  30 deg and more before the motor is even lit.
//
//  But the vehicle is its own wind vane. The torque the model cannot explain
//      d_tau = (q/V) (Lcp A CNa + 2 arm S CLa K) (b x d_wind)
//  is seen by the gyros at once: a Luenberger observer predicts the
//  transverse rate from the torques the model believes in, and turns the
//  residual back into wind. Frozen at thrust onset, then carried down to the
//  ground on the 1/7 power law.
//
//  tau_known: body aero feedforward + damping + gyroscopic term, world axes.
// =====================================================================
static void wind_obs_step(const float va[3], const float b[3], const float u1[3],
                          const float u2[3], const float wt[3], const float tau_known[3],
                          float I_t, float h_est)
{
    const float v2 = dot3(va, va);
    const float vr = sqrtf(v2);
    if (vr < DG_WOBS_VMIN || vr < P.fin_min_airspeed) { S.wobs_run = false; return; }
    if (!S.wobs_run) { memcpy(S.w_pred, wt, sizeof(S.w_pred)); S.wobs_run = true; }

    const float q    = 0.5f * DG_RHO * v2;
    // The NOMINAL fin effectiveness, not the kappa being learned at the same
    // time: feeding one estimator with the other closes a loop between them.
    const float kap  = clampf(P.fin_gain0, 0.4f, 2.0f);
    const float k_fl = q * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT * kap;
    float ax = -dot3(va, b);
    if (ax < 3.0f) ax = 3.0f;

    // the fin torque from the deflections that have REACHED the fins, 15 ms old
    const float *d = S.fin_hist[(S.fh_pos + 1) & 3];
    float mt[3] = { tau_known[0], tau_known[1], tau_known[2] };
    for (int i = 0; i < 4; i++) {
        const float ca = (i == 0) ? 1.0f : (i == 2 ? -1.0f : 0.0f);
        const float sa = (i == 1) ? 1.0f : (i == 3 ? -1.0f : 0.0f);
        float r[3], n[3];
        for (int k = 0; k < 3; k++) r[k] = ca * u1[k] + sa * u2[k];
        cross3(b, r, n);
        const float al = clampf(d[i] - dot3(va, n) / ax * RAD, -DG_FIN_STALL_DEG, DG_FIN_STALL_DEG);
        const float lf = DG_FIN_ARM * k_fl * al * DEG;
        for (int k = 0; k < 3; k++) mt[k] -= lf * r[k];
    }
    // the fins' own damping
    const float c_fin = DG_RHO * vr * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT * kap *
                        DG_FIN_ARM * DG_FIN_ARM;
    float z[3];
    for (int k = 0; k < 3; k++) {
        z[k] = wt[k] - S.w_pred[k];
        S.w_pred[k] += ((mt[k] - c_fin * wt[k]) / I_t + DG_WOBS_L * z[k]) * DG_CTRL_DT;
    }
    const float dp = dot3(S.w_pred, b);
    for (int k = 0; k < 3; k++) S.w_pred[k] -= dp * b[k];

    const float k_wo = (q / vr) * (DG_L_CP * g_area * DG_CN_ALPHA +
                                   2.0f * DG_FIN_ARM * DG_FIN_AREA * DG_FIN_CL_ALPHA * DG_FIN_K_INT * kap);
    if (k_wo > 1e-3f) {
        const float g = DG_WOBS_G * DG_CTRL_DT * I_t * DG_WOBS_L / k_wo;
        S.wind[0] += g * (z[1] * b[2] - z[2] * b[1]);
        S.wind[1] += g * (z[2] * b[0] - z[0] * b[2]);
        const float m = sqrtf(S.wind[0] * S.wind[0] + S.wind[1] * S.wind[1]);
        if (m > DG_WOBS_MAX) { S.wind[0] *= DG_WOBS_MAX / m;  S.wind[1] *= DG_WOBS_MAX / m; }
        S.h_wind = h_est > 0.3f ? h_est : 0.3f;
    }
}

// =====================================================================
//  200 Hz CONTROL STEP
// =====================================================================
void dg_step_control(const dg_nav_t *nav, dg_out_t *out)
{
    S.t += DG_CTRL_DT;
    const float now = S.t;

    // ---- defaults: everything parked, clamp where it was ----
    out->servo1_deg = 0.0f;
    out->servo2_deg = 0.0f;
    out->clamp      = S.k_cmd;
    out->fins_live  = false;
    for (int i = 0; i < 4; i++) out->fin_deg[i] = 0.0f;
    out->ignite     = (S.phase == DG_PHASE_IGNITING || S.phase == DG_PHASE_BURN);
    out->thrust_on  = (S.phase == DG_PHASE_BURN) && S.onset_detected;
    out->phase      = S.phase;
    out->t_to_ignition  = -1.0f;
    out->t_to_touchdown = -1.0f;
    out->h_cmd      = S.h_cmd;
    out->tilt_cmd   = 0.0f;
    out->tilt_err   = 0.0f;
    out->roll_rate  = 0.0f;
    out->thrust_est = 0.0f;
    out->t_scale    = S.t_scale;
    out->k_plan     = S.k_level;
    out->plan_resid = S.plan_resid;
    out->fin_gain   = S.kappa;
    out->fin_trim[0] = S.trim[0] * RAD;
    out->fin_trim[1] = S.trim[1] * RAD;
    out->fin_trim[2] = S.trim[2] * RAD;
    out->t_burn     = (S.phase == DG_PHASE_BURN) ? now - S.t_burn0 : -1.0f;
    out->drag_scale = S.drag_scale;
    out->brake_frac = S.brake_frac;
    out->h_band_lo  = S.band_lo;
    out->h_band_hi  = S.band_hi;
    out->wind_x     = S.wind[0];
    out->wind_y     = S.wind[1];
    out->w_twd      = 0.0f;
    out->twd_wf     = 0.0f;

    if (S.phase == DG_PHASE_IDLE || S.phase == DG_PHASE_DONE) {
        S.k_cmd = (S.phase == DG_PHASE_DONE) ? CLAMP_WHEN_DOWN : DG_CLAMP_MAX;
        out->clamp = S.k_cmd;
        return;
    }

    // A lost navigation solution parks the nozzle and the fins and FREEZES
    // the clamp. Shutting it mid-burn guarantees a crash and the grain
    // finishes burning either way. The burn clock keeps running.
    if (!nav->valid) {
        S.w_prev_ok = false;
        S.wobs_run  = false;
        return;
    }

    float b[3] = { nav->bx, nav->by, nav->bz };
    {
        float n = sqrtf(dot3(b, b));
        if (n < 0.5f) return;
        b[0] /= n;  b[1] /= n;  b[2] /= n;
    }
    const float v[3] = { nav->vx, nav->vy, nav->vz };
    const float w[3] = { nav->wx, nav->wy, nav->wz };

    // ---- the altitude the guidance works from ----
    // Until the lidar has the ground, assume the vehicle may be alt_pad
    // LOWER than the altimeter says; drop the margin the moment it acquires.
    if (nav->lidar_ok) S.lidar_acquired = true;
    const float h_est = nav->h - (S.lidar_acquired ? 0.0f : P.alt_pad);

    // ---- phase logic ----------------------------------------------------
    if (S.phase == DG_PHASE_DESCENT) {
        // ---- the free-fall drag, measured ----
        // An accelerometer on the body axis reads drag / m in a free fall
        // and nothing else. Against the modelled drag that is one number,
        // and it carries everything the model does not know: the real Cd,
        // the air density on the day, an airbrake that did not open fully.
        // Taken only when the body is close to the flight path (then the
        // whole drag is axial) and the airspeed is high enough to read.
        {
            const float vv2 = dot3(v, v);
            const float vn  = sqrtf(vv2);
            if (P.drag_adapt > 0.5f && vn > 15.0f && nav->a_axial > 0.0f &&
                -dot3(v, b) / vn > 0.95f) {
                // the model at the splay the brake REALLY has right now
                const float k_nom = 0.5f * DG_RHO * g_area * cd_free_at(S.brake_frac) / P.mass_gross;
                const float raw = clampf(nav->a_axial / (vv2 * k_nom), 0.4f, 2.5f);
                S.drag_scale += (raw - S.drag_scale) * DG_CTRL_DT / 1.0f;
            }
        }

        // time until the ignition command, from the last fall propagation
        out->t_to_ignition = (S.t_ign_abs >= 0.0f) ? S.t_ign_abs - now : -1.0f;
        if (h_est <= S.h_cmd) out->t_to_ignition = 0.0f;
        if (out->t_to_ignition < 0.0f)  out->t_to_ignition = 0.0f;
        if (out->t_to_ignition > 99.0f) out->t_to_ignition = 99.0f;
        if (S.t_nom_burn > 0.0f)
            out->t_to_touchdown = out->t_to_ignition + S.t_nom_burn;

        // axial specific force just before the command: the baseline the
        // onset detector measures the bump against
        S.a_base += 0.05f * (nav->a_axial - S.a_base);

        // The command. Thrust axis must be in the upper hemisphere: a motor
        // lit while pointing down accelerates the vehicle into the ground.
        if (h_est <= S.h_cmd && nav->vz < -3.0f && b[2] > 0.0f) {
            S.phase      = DG_PHASE_IGNITING;
            S.t_cmd      = now;
            S.bump_ticks = 0;
            S.t_plan     = -1.0f;
        }
    } else if (S.phase == DG_PHASE_IGNITING) {
        // Thrust onset comes from the accelerometer, never from the command:
        // the igniter delay is the dominant uncertainty and everything
        // downstream is timed from the real onset.
        if (nav->a_axial - S.a_base > P.onset_bump) {
            if (++S.bump_ticks >= 2) {
                S.t_burn0 = now - 0.04f;      // ~11 N is 40 ms up the curve
                S.onset_detected = true;
                S.phase = DG_PHASE_BURN;
            }
        } else {
            S.bump_ticks = 0;
        }
        if (S.phase == DG_PHASE_IGNITING && now - S.t_cmd > P.onset_timeout) {
            // No bump seen. If the motor did light and the accelerometer
            // path is what failed, flying blind on an assumed onset beats
            // not flying. A later bump still re-synchronises the clock.
            S.t_burn0 = S.t_cmd + P.onset_assumed;
            S.onset_detected = false;
            S.phase = DG_PHASE_BURN;
        }
        if (S.phase == DG_PHASE_BURN) {
            S.ie[0] = S.ie[1] = S.ie[2] = 0.0f;       // the integral starts at ignition
            S.gate_open = true;
        }
    } else if (S.phase == DG_PHASE_BURN) {
        if (!S.onset_detected && now - S.t_burn0 < DG_BURN_T) {
            // Assumed onset: keep looking for the real one. The detector ran
            // every tick since the command, so a bump seen now IS the rising
            // edge (a late igniter, or the backup one) and the burn clock is
            // re-synchronised to it.
            if (nav->a_axial - S.a_base > P.onset_bump) {
                if (++S.bump_ticks >= 2) {
                    S.t_burn0 = now - 0.04f;
                    S.onset_detected = true;
                    S.gate_open = true;
                    S.t_scale = 1.0f;
                }
            } else {
                S.bump_ticks = 0;
            }
        }
        float tb = now - S.t_burn0;
        // down and stopped, or long after burnout
        // Legs on the ground: a push along b the motor cannot explain. Shut the
        // clamp in the same tick and stay down - no waiting for "still".
        const float push = dg_thrust_ref(tb) * S.t_scale * S.k_act / mass_at(tb);
        if (S.onset_detected && tb > 0.5f && S.lidar_acquired && h_est < DG_TD_H &&
            nav->a_axial > push + DG_TD_SPIKE) {
            if (++S.td_ticks >= 2) S.phase = DG_PHASE_DONE;
        } else {
            S.td_ticks = 0;
        }
        if ((h_est < 0.5f && fabsf(nav->vz) < 1.0f && tb > 0.5f) || tb > DG_BURN_T + 4.0f) {
            if (S.t_done <= 0.0f) S.t_done = now;
            if (now - S.t_done > 0.3f || tb > DG_BURN_T + 4.0f) S.phase = DG_PHASE_DONE;
        } else {
            S.t_done = 0.0f;
        }
    }

    const dg_phase_t phase = S.phase;
    const float tb = (phase == DG_PHASE_BURN) ? now - S.t_burn0 : -1.0f;
    const bool  engine_on = (tb >= 0.0f && tb <= DG_BURN_T);
    const float mass = (tb > 0.0f) ? mass_at(tb) : P.mass_gross;
    out->phase     = phase;
    out->ignite    = (phase == DG_PHASE_IGNITING || phase == DG_PHASE_BURN);
    out->thrust_on = (phase == DG_PHASE_BURN) && S.onset_detected;
    out->t_burn    = tb;
    if (phase == DG_PHASE_DONE) {
        S.k_cmd = CLAMP_WHEN_DOWN;
        out->clamp = S.k_cmd;
        return;
    }

    // ---- body-fixed gimbal / fin axes ----
    float u1[3], u2[3];
    dg_gimbal_basis(b[0], b[1], b[2], nav->gx, nav->gy, nav->gz,
                    &u1[0], &u1[1], &u1[2], &u2[0], &u2[1], &u2[2]);

    // ---- where to point (S4) ----
    float u[3];
    float w_ff[3];
    const bool pitching = (phase == DG_PHASE_ASCENT || phase == DG_PHASE_DESCENT) &&
                          pitch_step(nav, b, u, w_ff);
    if (pitching) {
        // u and w_ff are set
    } else if (phase == DG_PHASE_ASCENT) {
        u[0] = 0.0f;  u[1] = 0.0f;  u[2] = -1.0f;         // nose up
        // coasting: lean towards the pad. Under the ascent motor a lean would be
        // a side thrust far stronger than the loop is tuned for: straight up.
        if (P.home_en > 0.5f && nav->pos_ok && nav->vz > P.fin_min_airspeed &&
            nav->a_axial > -DG_BOOST_ACC)
            lean_dir(nav, nav->vz / DG_G + sqrtf(2.0f * (nav->h > 1.0f ? nav->h : 1.0f) / DG_G), -1.0f, u);
    } else if (phase == DG_PHASE_DESCENT && h_est > S.h_cmd + P.fin_ctrl_lead) {
        // Long free fall: hold the body axis vertical, optionally leaned
        // INTO the drift so the airframe's own normal force pushes back.
        // ... and towards the pad while there is height to do it.
        u[0] = 0.0f;  u[1] = 0.0f;  u[2] = 1.0f;
        if (nav->vz < -P.fin_min_airspeed)
            lean_dir(nav, (S.t_ign_abs > now ? S.t_ign_abs - now : 0.0f) + 1.5f, 1.0f, u);
    } else {
        (void)dg_guidance_dir(h_est, v[0], v[1], v[2], mass, &u[0], &u[1], &u[2]);
    }
    out->tilt_cmd = acosf(clampf(fabsf(u[2]), -1.0f, 1.0f));

    // ---- attitude error as a rotation vector (S5 step 1) ----
    float e[3];
    cross3(b, u, e);
    float cn = sqrtf(dot3(e, e));
    float bu = dot3(b, u);
    float ang = 0.0f;
    if (cn > 1e-9f) {
        ang = asinf(clampf(cn, -1.0f, 1.0f));
        if (bu < 0.0f) ang = 3.14159265f - ang;
        float sc = ang / cn;
        e[0] *= sc;  e[1] *= sc;  e[2] *= sc;
    } else {
        e[0] = e[1] = e[2] = 0.0f;
        if (bu < 0.0f) ang = 3.14159265f;
    }
    out->tilt_err = ang;

    // ---- split off the roll (S5 step 2) ----
    float w_roll = dot3(w, b);
    float wt[3] = { w[0] - w_roll * b[0], w[1] - w_roll * b[1], w[2] - w_roll * b[2] };
    out->roll_rate = w_roll;

    const float I_t = mass * DG_IT_PER_KG;
    const float I_a = mass * DG_IA_PER_KG;
    const bool  burn_roll = engine_on && DG_BURN_ROLL_GAIN > 0.0f;     // guidance.h

    // ---- the swinging motor: momentum-consistent feedback (optional) ----
    // The airframe's rate is w = w_H - (K/I)(b x s'), w_H being what the
    // THRUST alone turns it at. Feeding w_H (and e_H = e - (K/I)(b x s)) to the
    // loop removes the swinging mass's kick from what it sees. s comes from a
    // MODEL of the servo, never the raw command: fed the command, this term is
    // a loop of its own whose gain rises with frequency. Off by default -
    // twd_analysis.py shows it buys no robustness the pre-filter does not, and
    // costs some when K is over-estimated.
    const float k_twd = engine_on ? twd_k(tb) : 0.0f;
    if (P.twd_comp > 0.5f && engine_on && k_twd > 0.0f) {
        int lag = (int)(P.twd_lag * DG_CTRL_HZ + 0.5f);
        if (lag > DG_TWD_HIST - 1) lag = DG_TWD_HIST - 1;
        if (lag < 0) lag = 0;
        const float *hh = S.sm_hist[(S.sm_pos + DG_TWD_HIST - 1 - lag) % DG_TWD_HIST];
        const float kk = k_twd / I_t;
        const float h1 = sinf(hh[0]), h2 = sinf(hh[1]);
        float sv[3], sd[3], c[3];
        for (int i = 0; i < 3; i++) {
            sv[i] = h1 * u1[i] + h2 * u2[i];
            sd[i] = hh[2] * u1[i] + hh[3] * u2[i];
        }
        cross3(b, sd, c);
        for (int i = 0; i < 3; i++) wt[i] += kk * c[i];
        cross3(b, sv, c);
        for (int i = 0; i < 3; i++) e[i] -= kk * c[i];
    }

    // ---- the velocity through the AIR, as far as the vehicle knows it ----
    float va[3] = { v[0], v[1], v[2] };
    if (P.wind_obs > 0.5f && S.h_wind > 0.0f) {
        const float r  = (h_est > 0.3f ? h_est : 0.3f) / S.h_wind;
        const float wk = r < 1.0f ? powf(r, 1.0f / 7.0f) : 1.0f;
        va[0] -= wk * S.wind[0];
        va[1] -= wk * S.wind[1];
    }

    // ---- aero feedforward (S5 step 4): tau = q A CNa Lcp (b x a_hat) ----
    const float v2 = dot3(v, v);              // over the ground: drag, thrust estimate
    const float va2 = dot3(va, va);           // through the air: everything that steers
    float q  = 0.5f * DG_RHO * va2;
    float taf[3] = { 0.0f, 0.0f, 0.0f };
    if (va2 > 0.0025f) {
        float vr = sqrtf(va2);
        float ah[3] = { -va[0] / vr, -va[1] / vr, -va[2] / vr };
        float c[3];
        cross3(b, ah, c);
        float ffk = q * g_area * DG_CN_ALPHA * DG_L_CP;
        taf[0] = ffk * c[0];  taf[1] = ffk * c[1];  taf[2] = ffk * c[2];
    }

    // ---- clamp actuator model: where the clamp really is ----
    {
        float d = S.k_cmd - S.k_act;
        float step = DG_CLAMP_RATE * DG_CTRL_DT;
        S.k_act += clampf(d, -step, step);
        S.k_act = clampf(S.k_act, DG_CLAMP_MIN, DG_CLAMP_MAX);
    }

    // ---- thrust-scale estimator: the most valuable measurement on board ----
    // Only with a DETECTED onset. If the bump was never seen the axial
    // accelerometer path is not to be believed, and an estimator fed a dead
    // signal would talk the planner into a motor running 30 % weak.
    if (engine_on && tb > 0.05f && S.onset_detected) {
        float t_table = dg_thrust_ref(tb);
        float f_aero = 0.5f * DG_RHO * g_area * cd_burn_now() * v2 *
                       clampf(-dot3(v, b) / sqrtf(v2 + 1e-9f), -1.0f, 1.0f);
        float t_meas = nav->a_axial * mass - f_aero;
        float denom  = t_table * S.k_act;
        if (denom > 15.0f && t_meas > 0.0f) {
            float raw = clampf(t_meas / denom, 0.6f, 1.4f);
            float ts  = S.t_scale + (raw - S.t_scale) * clampf(DG_CTRL_DT / 0.25f, 0.0f, 1.0f);
            S.t_scale = clampf(ts, 0.7f, 1.3f);
        }
    }
    float t_est = engine_on ? dg_thrust_ref(tb) * S.t_scale * S.k_act : 0.0f;
    out->thrust_est = t_est;
    out->t_scale    = S.t_scale;
    if (t_est < 8.0f) t_est = 8.0f;            // floor for the inversion

    // ---- which loop is flying, and how hard (S7) ----
    float wn_a, zeta_a, fac;
    if (engine_on) {
        wn_a = P.wn_tvc;  zeta_a = P.zeta_tvc;
        fac = (P.sched_tvc != 0.0f) ? powf(t_est / DG_T_SCHED_REF, P.sched_tvc) : 1.0f;
    } else {
        wn_a = P.wn_fin;  zeta_a = P.zeta_fin;
        fac = (P.sched_fin != 0.0f && q > 1.0f) ? powf(q / DG_Q_SCHED_REF, P.sched_fin) : 1.0f;
    }
    wn_a *= clampf(fac, DG_SCHED_LO, DG_SCHED_HI);
    // The climb under thrust: more fin, a faster loop and a slow spin (guidance.h, boost_*).
    const bool climb = phase == DG_PHASE_ASCENT && !pitching;
    const bool boost = climb && nav->a_axial < -DG_BOOST_ACC;
    if (boost && P.boost_wn > 0.0f) wn_a = P.boost_wn;
    S.mix_fin_max  = boost ? P.boost_fin_max_deg : 0.0f;
    S.mix_roll_max = climb ? P.asc_roll_max_deg : (burn_roll ? DG_BURN_ROLL_MAX_DEG : 0.0f);
    S.mix_q        = burn_roll ? DG_BURN_FIN_Q : 0.0f;
    const float k_rate = 2.0f * zeta_a * wn_a;
    const float k_th   = wn_a / (2.0f * zeta_a);

    float oc[3] = { k_th * e[0], k_th * e[1], k_th * e[2] };
    if (pitching) for (int i = 0; i < 3; i++) oc[i] += w_ff[i];
    // Integral, nozzle only: a misaligned nozzle or a CG off the axis is a
    // CONSTANT torque, and a proportional loop answers it with a constant
    // attitude error. Kept perpendicular to b and clamped.
    if (P.att_ki > 0.0f && engine_on) {
        for (int i = 0; i < 3; i++) S.ie[i] += e[i] * DG_CTRL_DT;
        float dpi = dot3(S.ie, b);
        for (int i = 0; i < 3; i++) S.ie[i] -= dpi * b[i];
        float inn = sqrtf(dot3(S.ie, S.ie));
        if (inn > P.att_i_lim)
            for (int i = 0; i < 3; i++) S.ie[i] *= P.att_i_lim / inn;
        for (int i = 0; i < 3; i++) oc[i] += k_th * P.att_ki * S.ie[i];
    }
    float tr[3];
    for (int i = 0; i < 3; i++) tr[i] = I_t * k_rate * (oc[i] - wt[i]) - taf[i];
    // gyroscopic decoupling (S5 step 5)
    float bxw[3];
    cross3(b, wt, bxw);
    const float gyk = (I_t - I_a) * w_roll;
    for (int i = 0; i < 3; i++) tr[i] += gyk * bxw[i];

    // ---- dynamic inversion: torque -> nozzle angle (S5 step 6) ----
    float cmd1 = 0.0f, cmd2 = 0.0f;
    if (engine_on) {
        float sq[3];
        cross3(b, tr, sq);
        float inv = 1.0f / (t_est * DG_L_GIMBAL);
        float sd1 = clampf(dot3(sq, u1) * inv, -0.999f, 0.999f);
        float sd2 = clampf(dot3(sq, u2) * inv, -0.999f, 0.999f);
        cmd1 = asinf(sd1) * RAD * DG_TVC_RATIO;
        cmd2 = asinf(sd2) * RAD * DG_TVC_RATIO;
        dg_tvc_limit(&cmd1, &cmd2);

        // ---- the swinging motor: pre-filter on the nozzle command ----
        // Second order, bandwidth twd_wf_ratio * w_twd(thrust), capped: the
        // command keeps nothing at the frequencies where the kick of the
        // swinging mass beats the thrust's own torque, so the loop cannot
        // close on the wrong sign there. Two half steps of semi-implicit Euler
        // (150 rad/s x 2.5 ms = 0.375, inside its w dt < 2).
        const float nc[2] = { cmd1 / DG_TVC_RATIO * DEG, cmd2 / DG_TVC_RATIO * DEG };
        if (P.twd_wf_ratio > 0.0f && k_twd > 0.0f) {
            const float w_tw = sqrtf(t_est * DG_L_GIMBAL / k_twd);
            float wf = P.twd_wf_ratio * w_tw;
            if (wf > P.twd_wf_max) wf = P.twd_wf_max;
            if (wf > 300.0f) wf = 300.0f;              // keep w dt/2 < 0.75
            const float h = 0.5f * DG_CTRL_DT;
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < 2; i++) {
                    S.pfd[i] += h * (wf * wf * (nc[i] - S.pf[i]) - 2.0f * DG_TWD_ZETA_F * wf * S.pfd[i]);
                    S.pf[i]  += h * S.pfd[i];
                }
            cmd1 = S.pf[0] * RAD * DG_TVC_RATIO;
            cmd2 = S.pf[1] * RAD * DG_TVC_RATIO;
            dg_tvc_limit(&cmd1, &cmd2);
            out->w_twd = w_tw;
            out->twd_wf = wf;
        } else {
            for (int i = 0; i < 2; i++) {
                S.pfd[i] = (nc[i] - S.pf[i]) * DG_CTRL_HZ;
                S.pf[i]  = nc[i];
            }
        }
        cmd1 = floorf(cmd1 / DG_SERVO_QUANT + 0.5f) * DG_SERVO_QUANT;
        cmd2 = floorf(cmd2 / DG_SERVO_QUANT + 0.5f) * DG_SERVO_QUANT;
        // servo model on what actually goes out (the momentum feedback reads it)
        if (P.twd_comp > 0.5f && P.twd_servo_wn > 0.0f) {
            const float wm = P.twd_servo_wn < 300.0f ? P.twd_servo_wn : 300.0f;
            const float q[2] = { cmd1 / DG_TVC_RATIO * DEG, cmd2 / DG_TVC_RATIO * DEG };
            const float h = 0.5f * DG_CTRL_DT;
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < 2; i++) {
                    S.smd[i] += h * (wm * wm * (q[i] - S.sm[i]) - 2.0f * DG_TWD_ZETA_M * wm * S.smd[i]);
                    S.sm[i]  += h * S.smd[i];
                }
        }
    } else {
        // motor unlit: the nozzle is parked, the filter and the model restart at zero
        S.pf[0] = S.pf[1] = S.pfd[0] = S.pfd[1] = 0.0f;
        S.sm[0] = S.sm[1] = S.smd[0] = S.smd[1] = 0.0f;
    }
    {
        float *hh = S.sm_hist[S.sm_pos];
        hh[0] = S.sm[0];  hh[1] = S.sm[1];  hh[2] = S.smd[0];  hh[3] = S.smd[1];
        S.sm_pos = (uint8_t)((S.sm_pos + 1) % DG_TWD_HIST);
    }
    out->servo1_deg = cmd1;
    out->servo2_deg = cmd2;

    // ---- fins (S6) ----
    if (P.fin_enable > 0.5f) {
        // torque the nozzle will actually deliver; the fins get the rest
        float rf[3] = { tr[0], tr[1], tr[2] };
        if (engine_on) {
            float s1 = sinf(cmd1 / DG_TVC_RATIO * DEG);
            float s2 = sinf(cmd2 / DG_TVC_RATIO * DEG);
            float gs[3] = { s1 * u1[0] + s2 * u2[0], s1 * u1[1] + s2 * u2[1],
                            s1 * u1[2] + s2 * u2[2] };
            float tg[3];
            cross3(b, gs, tg);
            for (int i = 0; i < 3; i++) rf[i] -= -DG_L_GIMBAL * t_est * tg[i];
        }
        float roll_gain = P.roll_gain;
        if (climb && P.asc_roll_gain > 0.0f) roll_gain = P.asc_roll_gain;
        else if (burn_roll)                  roll_gain = DG_BURN_ROLL_GAIN;
        float tau_roll = (burn_roll ? mass * DG_BURN_IA_PER_KG : I_a) * roll_gain * ((boost ? P.boost_spin : 0.0f) - w_roll);

        // The attitude part only flies once the airframe is within reach of
        // its target: after apogee the vehicle turns over by itself, and a
        // loop demanding 180 degrees of correction from stalled fins at
        // walking pace only spins it up.
        bool control = (bu > 0.5f);
        float brake = 0.0f;
        if (phase == DG_PHASE_ASCENT) {
            if (P.fin_ascent_mode < 0.5f)      { control = false; tau_roll = 0.0f; }
            else if (P.fin_ascent_mode < 1.5f) { control = false; }
        } else if (!engine_on && P.fin_brake > 0.5f && !pitching) {
            brake = P.fin_max_deg;             // deployed while the motor is unlit
        }
        const float trim0[3] = { 0.0f, 0.0f, 0.0f };
        const bool  adapt = P.fin_adapt > 0.5f;
        dg_fin_mix(b, u1, u2, va, rf, tau_roll, brake,
                   adapt ? S.kappa : clampf(P.fin_gain0, 0.4f, 2.0f),
                   adapt ? S.trim : trim0, control, out->fin_deg);
        // How much of the requested airbrake the mixer could give. The
        // alternating sum of the four commands cancels the steering, the roll
        // and the crossflow terms (each is antisymmetric across a pair) and
        // leaves 4 x the splay. Filtered over ~0.5 s: it feeds the drag model.
        if (brake > 0.5f) {
            float splay = 0.25f * (out->fin_deg[0] - out->fin_deg[1] +
                                   out->fin_deg[2] - out->fin_deg[3]);
            float f = clampf(splay / brake, 0.0f, 1.0f);
            S.brake_frac += (f - S.brake_frac) * clampf(DG_CTRL_DT / 0.5f, 0.0f, 1.0f);
        }
        out->fins_live = !(phase == DG_PHASE_ASCENT && P.fin_ascent_mode < 0.5f);

        // learn from what the previous commands did
        const bool falling = !engine_on && control &&
                             (phase == DG_PHASE_DESCENT || phase == DG_PHASE_IGNITING);
        // the torques the controller models besides the fins: body
        // weathercock, body damping, gyroscopic coupling
        float tm[3];
        {
            float c_damp = 0.5f * DG_RHO * sqrtf(va2) * g_area * DG_CN_ALPHA * DG_L_CP * DG_L_CP;
            for (int i = 0; i < 3; i++) tm[i] = taf[i] - c_damp * wt[i] - gyk * bxw[i];
        }
        if (adapt && falling) fin_adapt_step(nav, va, b, u1, u2, tm, I_t, I_a, w_roll);
        else                  S.w_prev_ok = false;
        // The climb after the ascent motor is the same nose-first flight, only the
        // other way up: the wind is known before the turnover, when it matters.
        const bool coasting = phase == DG_PHASE_ASCENT && control && !pitching &&
                              nav->a_axial > -DG_BOOST_ACC && P.fin_ascent_mode > 1.5f;
        if (P.wind_obs > 0.5f && (falling || coasting) && !pitching) wind_obs_step(va, b, u1, u2, wt, tm, I_t, h_est);
        else                              S.wobs_run = false;
        memcpy(S.fin_hist[S.fh_pos], out->fin_deg, sizeof(S.fin_hist[0]));
        S.fh_pos = (uint8_t)((S.fh_pos + 1) & 3);
        memcpy(S.fin_last, out->fin_deg, sizeof(S.fin_last));
        out->fin_gain = S.kappa;
        out->fin_trim[0] = S.trim[0] * RAD;
        out->fin_trim[1] = S.trim[1] * RAD;
        out->fin_trim[2] = S.trim[2] * RAD;
    }

    // ---- clamp command (S8) ----
    if (phase == DG_PHASE_IGNITING || engine_on) {
        float t_nom = engine_on ? dg_thrust_ref(tb) * S.t_scale : 0.0f;
        float k = k_from_plan(S.k_level, false, h_est, nav->vz, mass, t_nom);
        // Startup gate: held wide open until the TABLE says the motor makes
        // 30 % of peak, latched, so tail-off is left to the planner.
        if (S.gate_open && engine_on &&
            dg_thrust_ref(tb) >= DG_THRUST_GATE * DG_PEAK_THRUST * P.thrust_scale)
            S.gate_open = false;
        if (S.gate_open) k = DG_CLAMP_MAX;
        // Standing on the legs for 0.1 s already (DONE follows at 0.3 s): stop
        // pushing. The descent law would otherwise hover the vehicle here.
        if (S.t_done > 0.0f && now - S.t_done > 0.1f) k = DG_CLAMP_MIN;
        S.k_cmd = k;
    } else {
        S.k_cmd = DG_CLAMP_MAX;
    }
    out->clamp  = S.k_cmd;
    out->k_plan = S.k_level;
    out->plan_resid = S.plan_resid;

    if (phase == DG_PHASE_IGNITING || phase == DG_PHASE_BURN) {
        float t_td = S.t_td_abs - now;
        if (S.t_td_abs > 0.0f) out->t_to_touchdown = t_td > 0.0f ? t_td : 0.0f;
    }
}

// =====================================================================
//  PLANNER — core 1
//
//  A full solve is at most 34 projections of ~200 steps each. On the M33
//  that is a few milliseconds, on a core that has nothing else to do, so
//  it simply runs to completion ten times a second.
// =====================================================================
void dg_step_planner(const dg_nav_t *nav)
{
    const dg_phase_t phase = S.phase;
    const float now = S.t;
    if (!nav->valid) return;
    const float h_est = nav->h - (S.lidar_acquired ? 0.0f : P.alt_pad);

    if (phase == DG_PHASE_IGNITING || phase == DG_PHASE_BURN) {
        if (S.t_plan >= 0.0f && now - S.t_plan < 1.0f / DG_PLAN_HZ) return;
        if (h_est <= 0.05f) return;
        float tb = (phase == DG_PHASE_BURN) ? now - S.t_burn0 : 0.0f;
        if (tb < 0.0f) tb = 0.0f;
        float resid = 0.0f, t_td = 0.0f;
        // Plan on the margined estimate, forecast to decay back to the
        // (margined) table over plan_ts_tau: the thrust scatter is a wander
        // with a ~0.7 s correlation, not a property of this motor. Holding a
        // strong first half second to burnout throws thrust away and then
        // arrives fast when the scatter swings back (LandSim 2nd audit).
        float k = dg_solve_plan(h_est, nav->vz, tb, S.t_scale * (1.0f - P.plan_margin),
                                &resid, &t_td, 1.0f - P.plan_margin, P.plan_ts_tau);
        S.k_level    = k;
        S.plan_resid = resid;
        (void)t_td;
        S.t_td_abs   = now + touchdown_time(nav->h, nav->vz, tb, k, S.t_scale,
                                          S.lidar_acquired ? 0.0f : P.alt_pad,
                                          S.k_act, S.gate_open);
        S.t_plan     = now;
        return;
    }

    if (phase == DG_PHASE_DESCENT) {
        // Ten times a second: where the REAL fall, with the MEASURED drag,
        // enters the ignition band. Several hundred steps of a 2-D drag
        // integration - nothing for a core that has nothing else to do.
        if (S.t_plan >= 0.0f && now - S.t_plan < 1.0f / DG_PLAN_HZ) return;
        S.t_plan = now;
        const float vh = sqrtf(nav->vx * nav->vx + nav->vy * nav->vy);
        float t_to = 0.0f, vz_cmd = 0.0f, lo = 0.0f, hi = 0.0f;
        float h = dg_ign_compute(h_est, nav->vz, vh, S.drag_scale, &t_to, &vz_cmd, &lo, &hi);
        S.band_lo   = lo;
        S.band_hi   = hi;
        S.h_cmd     = ign_or_override(h, h_est);
        S.t_ign_abs = now + (h_est > S.h_cmd ? t_to : 0.0f);

        // Once a second: how long from the command to touchdown, so the
        // vehicle has a landing countdown before the motor is lit.
        // (in the state, not a static: dg_init() rewinds the clock, and a second
        // flight - HIL, a repeated bench run - must not wait for the old time)
        if (now - S.t_last_td < 1.0f && S.t_nom_burn > 0.0f) return;
        S.t_last_td = now;
        float t_delay = 0.5f * P.ign_delay_pad;       // the mean igniter delay
        float h_on = S.h_cmd + vz_cmd * t_delay;
        if (h_on < 1.0f) h_on = 1.0f;
        float resid = 0.0f, t_td = 0.0f;
        float k = dg_solve_plan(h_on, vz_cmd, 0.0f, 1.0f - P.plan_margin, &resid, &t_td);
        S.t_nom_burn = t_delay + touchdown_time(h_on + P.alt_pad, vz_cmd, 0.0f, k, 1.0f, P.alt_pad,
                                                DG_CLAMP_MAX, true);
    }
}

// =====================================================================
//  BENCH POLARITY TEST — real IMU attitude, pyros OFF
//
//  Uses the exact same gimbal basis, TVC dynamic inversion (landing burn)
//  and fin mixer (ascent vertical hold + roll damping) as dg_step_control()
//  so tilting the rocket by hand immediately verifies every sign in the
//  chain (IMU -> attitude -> Navigation MCU -> Master MCU -> PCA9685).
// =====================================================================
// Average of time-weighted mean and median thrust of the reference thrust curve.
static float pol_ref_thrust(void)
{
    const float mean_t = (DG_BURN_T > 1e-6f)
        ? (DG_I_TOTAL / DG_BURN_T) * P.thrust_scale
        : DG_T_SCHED_REF;
    const int N = 64;
    float s[N];
    for (int i = 0; i < N; i++) {
        float t = ((float)i + 0.5f) * (DG_BURN_T / (float)N);
        s[i] = dg_thrust_ref(t);
    }
    for (int i = 1; i < N; i++) {
        float key = s[i];
        int j = i - 1;
        while (j >= 0 && s[j] > key) {
            s[j + 1] = s[j];
            j--;
        }
        s[j + 1] = key;
    }
    const float med_t = 0.5f * (s[N / 2 - 1] + s[N / 2]);
    const float t_ref = 0.5f * (mean_t + med_t);
    return t_ref > 8.0f ? t_ref : 8.0f;
}

void dg_step_polarity(const dg_nav_t *nav, dg_out_t *out,
                      float ref_thrust_n, float ref_speed_ms)
{
    memset(out, 0, sizeof(*out));
    out->clamp          = DG_CLAMP_MAX;
    out->phase          = DG_PHASE_IDLE;
    out->t_to_ignition  = -1.0f;
    out->t_to_touchdown = -1.0f;
    out->t_burn         = -1.0f;
    out->t_scale        = 1.0f;
    out->k_plan         = DG_CLAMP_MAX;
    out->fin_gain       = 1.0f;
    out->drag_scale     = 1.0f;
    if (!nav) return;

    float b[3] = { nav->bx, nav->by, nav->bz };
    {
        float n = sqrtf(dot3(b, b));
        if (n < 0.5f) return;
        b[0] /= n;  b[1] /= n;  b[2] /= n;
    }

    // Nearest vertical: u = (0,0,+1) when held nose-down (landing orientation),
    // u = (0,0,-1) when held nose-up (launch orientation), with hysteresis so
    // flipping the airframe through horizontal does not chatter.
    static float s_pol_uz = -1.0f;
    if (b[2] > 0.25f)       s_pol_uz =  1.0f;
    else if (b[2] < -0.25f) s_pol_uz = -1.0f;
    const float u[3] = { 0.0f, 0.0f, s_pol_uz };

    float u1[3], u2[3];
    dg_gimbal_basis(b[0], b[1], b[2], nav->gx, nav->gy, nav->gz,
                    &u1[0], &u1[1], &u1[2], &u2[0], &u2[1], &u2[2]);

    // Attitude error rotation vector b -> u (same as dg_step_control S5 step 1)
    float e[3];
    cross3(b, u, e);
    float cn = sqrtf(dot3(e, e));
    float bu = dot3(b, u);
    float ang = 0.0f;
    if (cn > 1e-9f) {
        ang = asinf(clampf(cn, -1.0f, 1.0f));
        if (bu < 0.0f) ang = 3.14159265f - ang;
        float sc = ang / cn;
        e[0] *= sc;  e[1] *= sc;  e[2] *= sc;
    } else {
        e[0] = e[1] = e[2] = 0.0f;
        if (bu < 0.0f) ang = 3.14159265f;
    }
    out->tilt_err = ang;

    const float w[3] = { nav->wx, nav->wy, nav->wz };
    const float w_roll = dot3(w, b);
    const float wt[3]  = { w[0] - w_roll * b[0], w[1] - w_roll * b[1], w[2] - w_roll * b[2] };
    out->roll_rate = w_roll;

    const float mass = P.mass_gross;
    const float I_t  = mass * DG_IT_PER_KG;
    const float I_a  = mass * DG_IA_PER_KG;

    // 1) TVC: landing-burn 0 deg attitude-hold at reference thrust (default: avg of mean & median)
    {
        const float t_est  = (ref_thrust_n > 0.0f)
            ? clampf(ref_thrust_n, 10.0f, 250.0f)
            : pol_ref_thrust();
        out->thrust_est    = t_est;
        const float fac    = (P.sched_tvc != 0.0f) ? powf(t_est / DG_T_SCHED_REF, P.sched_tvc) : 1.0f;
        const float wn_a   = P.wn_tvc * clampf(fac, DG_SCHED_LO, DG_SCHED_HI);
        const float k_rate = 2.0f * P.zeta_tvc * wn_a;
        const float k_th   = wn_a / (2.0f * P.zeta_tvc);
        float tr[3];
        for (int i = 0; i < 3; i++) tr[i] = I_t * k_rate * (k_th * e[i] - wt[i]);

        float sq[3];
        cross3(b, tr, sq);
        const float inv = 1.0f / (t_est * DG_L_GIMBAL);
        const float sd1 = clampf(dot3(sq, u1) * inv, -0.999f, 0.999f);
        const float sd2 = clampf(dot3(sq, u2) * inv, -0.999f, 0.999f);
        float cmd1 = asinf(sd1) * RAD * DG_TVC_RATIO;
        float cmd2 = asinf(sd2) * RAD * DG_TVC_RATIO;
        dg_tvc_limit(&cmd1, &cmd2);
        out->servo1_deg = floorf(cmd1 / DG_SERVO_QUANT + 0.5f) * DG_SERVO_QUANT;
        out->servo2_deg = floorf(cmd2 / DG_SERVO_QUANT + 0.5f) * DG_SERVO_QUANT;
    }

    // 2) Fins: ascent 0 deg attitude-hold + roll damping at axial airspeed (default 40 m/s, 5..70 m/s)
    if (P.fin_enable > 0.5f) {
        const float v_ref = (ref_speed_ms > 0.0f)
            ? clampf(ref_speed_ms, 5.0f, 70.0f)
            : 40.0f;                         // m/s axial airflow, nose (-b) to tail (+b)
        const float v[3]  = { -v_ref * b[0], -v_ref * b[1], -v_ref * b[2] };
        const float q     = 0.5f * DG_RHO * v_ref * v_ref;
        const float fac   = (P.sched_fin != 0.0f) ? powf(q / DG_Q_SCHED_REF, P.sched_fin) : 1.0f;
        const float wn_a  = P.wn_fin * clampf(fac, DG_SCHED_LO, DG_SCHED_HI);
        const float k_rate = 2.0f * P.zeta_fin * wn_a;
        const float k_th   = wn_a / (2.0f * P.zeta_fin);
        float tr[3];
        for (int i = 0; i < 3; i++) tr[i] = I_t * k_rate * (k_th * e[i] - wt[i]);
        const float tau_roll = I_a * P.roll_gain * (0.0f - w_roll);
        const float trim0[3] = { 0.0f, 0.0f, 0.0f };
        dg_fin_mix(b, u1, u2, v, tr, tau_roll, 0.0f, 1.0f, trim0, true, out->fin_deg);
        out->fins_live = true;
    }
}
