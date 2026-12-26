// =====================================================================
//  Daidalos landing guidance, version 2 — the LandSim_Light algorithm
//
//  A port of the flight algorithm of
//      https://github.com/Tomasraketak/LandSim_Light   (tvc_sim.py)
//  section "The flight algorithm, step by step" of its README. What the
//  vehicle decides, when, and with which numbers is the simulation's; the
//  tables in guidance_tables.h are GENERATED from it by
//  tools/gen_guidance_tables.py, and test/guid_test.cpp compares this file
//  against reference values computed by the simulation itself.
//
//  Pure algorithm: no Arduino headers, no dynamic allocation, no I/O. It
//  compiles unchanged for the RP2350 and for the host test.
//
//  Target: RP2350 (Cortex-M33, SINGLE-precision FPU). Everything is float.
//
//  ---------------------------------------------------------------------
//  WHAT IT DECIDES
//  ---------------------------------------------------------------------
//    200 Hz   where the thrust should point (ZEV law, drag credit, tilt cone)
//    200 Hz   two TVC servo angles (cascade attitude loop with an integral,
//             aero feedforward, gyroscopic decoupling, dynamic inversion)
//    200 Hz   four fin angles (steering the nozzle cannot do, roll damping,
//             crossflow cancellation, airbrake, stall limiter) with an
//             ON-LINE ESTIMATE of how strong the fins really are
//    10 Hz    the thrust-clamp level (receding-horizon forward simulation)
//    once     when to fire the igniter (table: apogee altitude x drift)
//
//  It also reports the two countdowns the rest of the vehicle sequences
//  on: time to the ignition command and time to touchdown.
//
//  ---------------------------------------------------------------------
//  FRAMES
//  ---------------------------------------------------------------------
//  World: z up, x and y horizontal, origin at the pad. vz is NEGATIVE while
//  descending. Attitude is two body-fixed unit vectors, never Euler angles:
//
//    b   the landing motor's thrust axis: the direction thrust pushes the
//        vehicle. Standing on the pad b = (0,0,-1); nose-first descent
//        b = (0,0,+1).
//    g   a transverse body axis marking the roll orientation: the axis TVC
//        servo 1 deflects the nozzle in, and the radial direction of fin 0.
//
//  Fin i sits at azimuth i*90 deg from g about b (r_i = cos*u1 + sin*u2,
//  u2 = b x u1). A POSITIVE deflection of fin i pushes the fin along
//  n_i = b x r_i. The fins are 0.50 m from the CG on the +b side (the tail).
// =====================================================================
#ifndef DAIDALOS_GUIDANCE_H
#define DAIDALOS_GUIDANCE_H

#include <stdint.h>
#include <stdbool.h>

#include "guidance_tables.h"

#define DG_VERSION        250          // 2.50 - pitch-over before apogee, homing to the pad, clamp stays shut after touchdown; 2.40 - on-board wind observer; 2.30 - swinging-motor ("tail wags dog") pre-filter on the nozzle

// ---------------------------------------------------------------------
//  Fixed constants (the simulation's)
// ---------------------------------------------------------------------
#define DG_G              9.80665f
#define DG_RHO            1.225f

#define DG_TVC_RATIO      2.0f          // servo deg per nozzle deg
#define DG_SERVO_QUANT    0.15f         // deg

// ---- TVC travel: where the gimbal is free of collisions, NOZZLE deg --
//  Read from the CAD collision map (both axes, clamp 0 and 44 deg, modified
//  X servo arm), with 0.5 deg of reserve wherever the free travel exceeds
//  5 deg. The free area is not a rectangle: Y is limited first, then the X
//  limits depend on Y. + is the direction of a positive command (x: towards
//  CAD +X, y: away from the Y servo). Diagnostics/hil_sim.py mirrors it.
//  Y+ touches at 4.6 deg with the trimmed X servo arm WITHOUT its screw head
//  (3.8 deg with an M3 head): the limit has to stay below the contact.
#define DG_TVC_Y_MIN_DEG  (-5.25f)
#define DG_TVC_Y_MAX_DEG  4.5f
#define DG_TVC_X_SAFE_DEG 7.75f         // |x| usable either way at y = 0

/** Clamp a nozzle command pair, in servo units (DG_TVC_RATIO x nozzle deg). */
static inline void dg_tvc_limit(float *s1, float *s2)
{
    float x = *s1 / DG_TVC_RATIO, y = *s2 / DG_TVC_RATIO;
    if (y < DG_TVC_Y_MIN_DEG) y = DG_TVC_Y_MIN_DEG;
    if (y > DG_TVC_Y_MAX_DEG) y = DG_TVC_Y_MAX_DEG;
    const float lo = y <= -0.25f ? -8.25f : y <= 0.25f ? -7.75f : y <= 0.75f ? -7.25f
                   : y <=  3.25f ? -6.75f : y <= 3.75f ? -5.75f : -4.75f;
    const float hi = y <= 4.25f ? 7.75f : 7.25f;
    if (x < lo) x = lo;
    if (x > hi) x = hi;
    *s1 = x * DG_TVC_RATIO;
    *s2 = y * DG_TVC_RATIO;
}
// The clamp ("klapky", December 2026: no gears, arm 12 mm, rod 11.8 mm). It closes
// to 2 deg per flap - only with the arm servo_paka_v3_12mm, the older one meets its
// bracket at about 2.75 deg - and there it lets 8 % of the thrust through (CFD at
// 247 N, +-3 points, NOT measured with a motor yet; no further, the gap is 2.7 mm).
// Between 17 deg (open) and 2 deg the thrust is linear in the
// servo angle: k = 1.017 - 0.044 psi, so the Master's linear map holds.
#define DG_CLAMP_MIN      0.08f
#define DG_CLAMP_MAX      1.00f
#define DG_CLAMP_RATE     12.84f        // clamp fraction per second
#define DG_THRUST_GATE    0.30f         // clamp held open below this fraction of peak

#define DG_H_TERM         3.0f          // terminal law below this altitude, m
#define DG_A_TERM         2.0f          // m/s^2, sets the terminal descent profile: ~1 m/s at 25 cm (8 aimed at 2.5 m/s until 40 cm)
#define DG_A_TERM_MAX     70.0f
#define DG_KP_VZ          12.0f         // 1/s, follow it tightly: the last metre takes ~0.5 s
#define DG_T_SCHED_REF    100.0f        // N
#define DG_Q_SCHED_REF    700.0f        // Pa
#define DG_SCHED_LO       0.35f
#define DG_SCHED_HI       2.0f
#define DG_FIN_STALL_MARGIN 1.5f        // deg
// Roll loop during the landing burn. The exhaust blows against the fall, wraps the
// vehicle and leaves the fins about 35-65 % of their force in an unsteady flow (CFD,
// docs/VYSLEDKY_2026-12.md), and the legs are out: they carry four fifths of the roll
// inertia, so the free-fall numbers (DG_IA_PER_KG, g.roll_gain, g.roll_max_deg) ask for
// seven times too little torque and the vehicle spins up.
// If the legs jam, the loop is far too fast and hunts at up to ~200-300 deg/s; the travel
// limit is what bounds it. DG_BURN_ROLL_GAIN 0 = the free-fall setting, inertia included.
#ifndef DG_BURN_ROLL_GAIN
#define DG_BURN_ROLL_GAIN    18.0f      // rad/s
#endif
#ifndef DG_BURN_ROLL_MAX_DEG
#define DG_BURN_ROLL_MAX_DEG 10.0f      // deg of fin travel
#endif
#ifndef DG_BURN_IA_PER_KG
#define DG_BURN_IA_PER_KG    0.0098f    // roll MMOI / mass, legs OUT (from the CAD, 0.0365 kg m2)
#endif
#ifndef DG_BURN_FIN_Q
#define DG_BURN_FIN_Q        0.5f       // share of the dynamic pressure the fins keep in the exhaust
#endif
#define DG_PLAN_DT        0.02f         // s, projection step in flight
#define DG_PLAN_NMAX      1500          // 30 s of projection, hard bound

// Touchdown: legs on the ground read as a push along b the motor cannot make.
#define DG_TD_SPIKE       15.0f         // m/s^2 above the estimated thrust / mass
#define DG_TD_H           0.40f         // m, only this close to the ground

// Pitch-over (fin.apo_tilt_deg) and homing (nav.home_*).
#define DG_PITCH_H_MIN    15.0f         // m, no pitch program below this
#define DG_PITCH_LAG_MAX  35.0f         // deg the reference may run ahead of the vehicle
#define DG_PITCH_VZ_END   10.0f         // m/s of fall at which the free-fall loop takes over
#define DG_PITCH_PAD_W    1.5f          // m/s the pull of the pad is worth when the pitch-over picks its direction
#define DG_BOOST_ACC      5.0f          // m/s^2 along the nose = the ascent motor is burning
#define DG_HOME_DEAD_M    3.0f          // m, a predicted miss smaller than this picks no direction

// On-board wind observer (LandSim_Light WIND_OBS_*, WIND_SHEAR).
#define DG_WOBS_L         20.0f         // 1/s, rate-observer gain
#define DG_WOBS_G         5.0f          // 1/s, how fast the wind follows the unexplained torque
#define DG_WOBS_MAX       8.0f          // m/s, clamp on the estimate
#define DG_WOBS_VMIN      15.0f         // m/s of airspeed below which it does not run. LandSim starts
                                        // at 8; there a crosswind is still 45 deg of angle of attack,
                                        // the fins are past the stall, the linear model is wrong and so
                                        // is the wind it yields (closed-loop Monte Carlo of this code)

// The swinging motor: defaults until the vehicle is measured, computed from the CAD
// and the mass table with the steel clamp flaps (docs/TVC_GIMBAL_REAKCE.md, chapter 2).
// The motor in the ring (axis X), whose K is the larger one; the outer ring (axis Y)
// comes out 7-10 % lower. The pre-filter is a critically-ish damped second order.
#define DG_GIM_S_FULL     0.0225f       // kg m
#define DG_GIM_S_EMPTY    0.0212f
#define DG_GIM_J_FULL     0.0073f       // kg m2
#define DG_GIM_J_EMPTY    0.0061f
#define DG_TWD_WF_RATIO   2.0f
#define DG_TWD_WF_MAX     150.0f        // rad/s
#define DG_TWD_ZETA_F     0.7f
#define DG_TWD_SERVO_WN   60.0f         // rad/s
#define DG_TWD_ZETA_M     0.7f
#define DG_TWD_LAG        0.010f        // s
#define DG_TWD_HIST       8             // ticks of nozzle-model history (40 ms)

#define DG_CTRL_HZ        200.0f
#define DG_CTRL_DT        (1.0f / DG_CTRL_HZ)
#define DG_PLAN_HZ        10.0f

// The Master reports "GUIDANCE" when the Navigation MCU says the ignition
// command has gone out. If it cannot hear the Navigation MCU it falls back
// on this altitude, so the Position MCU still stops trusting the barometer
// before the plume reaches it.
#define DG_H_HANDOVER_FALLBACK 60.0f

// ---------------------------------------------------------------------
//  Tunable parameters. Every one has the simulation's value as its default
//  (dg_params_default) and every one can be changed from the diagnostic
//  GUI before flight; see ariadna_params.h for names, units and limits.
// ---------------------------------------------------------------------
typedef struct {
    // vehicle
    float mass_gross;        // kg with propellant
    float mass_prop;         // kg
    // attitude loop, motor lit (nozzle)
    float wn_tvc, zeta_tvc, sched_tvc;
    float att_ki;            // 1/s, integral, nozzle only
    float att_i_lim;         // rad*s
    // attitude loop, motor unlit (fins)
    float wn_fin, zeta_fin, sched_fin;
    float roll_gain;         // rad/s
    float roll_max_deg;      // travel the roll channel may spend
    // guidance law
    float tilt_min_deg, tilt_slope, tilt_cap_deg;
    float alt_pad;           // m assumed LOWER than read until the lidar acquires
    float h_ign_bias;        // m added to the table's ignition altitude (kept inside the ignition band)
    float h_ign_override;    // > 0: ignite at this altitude instead of the table
    // clamp planner
    float plan_target;       // m/s, touchdown speed aimed for (negative)
    float plan_margin;       // fraction of estimated thrust not counted on
    float plan_hold;         // s
    // thrust onset detection
    float onset_bump;        // m/s^2 rise of axial specific force = "motor lit"
    float onset_timeout;     // s after the command before onset is assumed
    float onset_assumed;     // s, the delay assumed in that case
    // fins
    float fin_enable;        // 0 = fins parked at zero for the whole flight
    float fin_max_deg;
    float fin_brake;         // 0 = no airbrake splay
    float fin_min_airspeed;  // m/s below which fins are not used for control
    float fin_drift_gain;    // deg of tilt per m/s of drift in free fall (0 = hold vertical)
    float fin_drift_max_deg;
    float fin_ctrl_lead;     // m above ignition where the fins hand over to the ZEV law
    float fin_ascent_mode;   // 0 parked, 1 roll damper, 2 roll + hold vertical
    float fin_adapt;         // 0 = fixed model, 1 = adapt effectiveness and trim
    float fin_gain0;         // initial effectiveness (1 = the CFD model)
    float wind_obs;          // 1 = estimate the wind in the free fall and fly the fins on AIRspeed
    // The turnover. While the climb still has airspeed the fins pitch the nose
    // over, so that it is apo_tilt_deg off the vertical at the apogee and still
    // turning, instead of hanging tail-first with nothing to steer with.
    float apo_tilt_deg;      // deg off vertical planned AT the apogee (0 = off, climb straight up)
    float apo_vz;            // m/s of climb left when the pitch-over starts
    // The boost (ascent motor burning, nose not being pitched over). The ascent
    // motor's thrust line never passes exactly through the centre of mass and its
    // torque beats the fins while the vehicle is slow. A slow spin turns that
    // torque round the vehicle, so it averages out instead of tipping it over;
    // the spin is stopped after burnout, before the pitch-over needs the fins.
    // 0 in any of them = that part off, the vehicle behaves as before fw 3.42.
    float boost_fin_max_deg; // deg, fin travel while the ascent motor burns (0 = fin_max_deg)
    float boost_wn;          // rad/s, attitude bandwidth while it burns (0 = the scheduled wn_fin)
    float boost_spin;        // rad/s about the nose while it burns, + or - (0 = hold the roll at rest)
    float asc_roll_max_deg;  // deg, fin travel for the roll in the whole climb (0 = roll_max_deg)
    float asc_roll_gain;     // rad/s, roll loop in the whole climb: spin up and STOP (0 = roll_gain)
    // Homing: secondary to the soft landing. Only the fins do it, only by a small
    // lean, and never during the landing burn.
    float home_en;           // 1 = drift towards the pad, 0 = only cancel the drift
    float home_tilt_deg;     // largest lean it may use
    float home_vmax;         // m/s, fastest drift it may ask for
    // the vehicle as the ignition search and the planner see it
    float cd_body;           // bare-body drag coefficient (fins are added from the CFD)
    float thrust_scale;      // multiplies the tabulated motor curve
    float ign_delay_pad;     // s of igniter delay the ignition altitude pads for
    float drag_adapt;        // 1 = scale the drag by what is measured in the free fall
    float plan_ts_tau;       // s, how long the planner expects a thrust deviation to last
    float fin_dcd_zero;      // fins' drag, neutral, as an addition to the body Cd
    float fin_dcd_brake;     // ... splayed as the free-fall airbrake
    float diameter;          // m
    // The swinging motor ("tail wags dog"). The gimbal pivot is not at the
    // centre of mass of what it swings, so swinging it kicks the airframe the
    // other way: I theta'' = -T L delta - K delta'', K = J_p + S L. Above
    // w_twd = sqrt(T L / K) the kick beats the thrust's own torque and the
    // nozzle turns the vehicle the WRONG way. Measured on the ground, loaded
    // and empty, interpolated on the propellant burned. See
    // docs/TVC_GIMBAL_REAKCE.md and LandSim_Light/twd_analysis.py.
    float gim_s_full;        // kg m, static moment about the pivot, + = nozzle side
    float gim_s_empty;
    float gim_j_full;        // kg m2, MMOI about the pivot axis
    float gim_j_empty;
    float twd_wf_ratio;      // nozzle pre-filter bandwidth / w_twd (0 = no pre-filter)
    float twd_wf_max;        // rad/s, cap on that bandwidth
    float twd_comp;          // 1 = momentum-consistent feedback (off by default)
    float twd_servo_wn;      // rad/s, servo model the momentum feedback runs
    float twd_lag;           // s, sensor -> computer lag it lines the nozzle up with
    // the ignition band table, from LandSim_Light (tbl.* parameters)
    float tbl_vz0, tbl_dvz;
    float tbl_hmin[DG_IGN_N];
    float tbl_hmax[DG_IGN_N];  // 0 = no feasible band at that fall speed
} dg_params_t;

void dg_params_default(dg_params_t *p);

// ---------------------------------------------------------------------
//  Interfaces
// ---------------------------------------------------------------------
typedef enum {
    DG_PHASE_IDLE = 0,     // on the ground / not flying
    DG_PHASE_ASCENT,       // going up: fins per fin_ascent_mode, nothing else
    DG_PHASE_DESCENT,      // falling: fins fly the airframe, ignition is armed
    DG_PHASE_IGNITING,     // igniter commanded, waiting for thrust
    DG_PHASE_BURN,         // thrust detected: closed loop on the nozzle
    DG_PHASE_DONE          // down
} dg_phase_t;

typedef struct {
    float h;            // m above the pad, as the navigation filter believes it
    float vx, vy, vz;   // m/s, world, vz negative descending
    float bx, by, bz;   // thrust-axis unit vector, world
    float gx, gy, gz;   // body-fixed transverse reference axis, world
    float wx, wy, wz;   // rad/s, world, STRAIGHT FROM THE GYRO
    float a_axial;      // m/s^2, specific force along b (what an accelerometer
                        // on the thrust axis reads: ~0 in vacuum free fall,
                        // drag/m while falling, thrust/m while burning)
    bool  lidar_ok;     // the altitude is lidar-referenced: drop the altitude pad
    float px, py;       // m from the pad, world (homing only)
    bool  pos_ok;       // px, py are measured, not dead-reckoned: homing may use them
    bool  valid;        // false blocks ignition and parks the actuators
} dg_nav_t;

typedef struct {
    float servo1_deg;   // TVC servo, g channel, limited by dg_tvc_limit()
    float servo2_deg;   // TVC servo, b x g channel
    float clamp;        // thrust clamp command, DG_CLAMP_MIN..MAX
    float fin_deg[4];   // fin deflections, see FRAMES
    bool  fins_live;    // false: the Master leaves the fin outputs parked
    bool  ignite;       // level: true from the ignition command on
    bool  thrust_on;    // level: thrust onset has been DETECTED (not assumed)
    dg_phase_t phase;
    // countdowns, both < 0 while unknown
    float t_to_ignition;    // s until the ignition command (DESCENT only)
    float t_to_touchdown;   // s until the planned touchdown
    // telemetry
    float h_cmd;        // m, commanded ignition altitude
    float tilt_cmd;     // rad, commanded tilt from vertical
    float tilt_err;     // rad, angle between commanded and actual axis
    float roll_rate;    // rad/s about b
    float thrust_est;   // N, estimated real post-clamp thrust
    float t_scale;      // estimated thrust / tabulated thrust
    float k_plan;       // planned clamp level
    float plan_resid;   // m/s, < 0 when the plan cannot reach its target
    float fin_gain;     // estimated fin effectiveness, 1 = the model
    float fin_trim[3];  // deg, estimated trim offsets: axis 1, axis 2, roll
    float t_burn;       // s since thrust onset, < 0 before
    float drag_scale;   // measured / modelled drag in the free fall (1 = as modelled)
    float brake_frac;   // airbrake the mixer really splayed / requested (0..1)
    float h_band_lo, h_band_hi;   // m, where THIS fall enters / leaves the ignition band
    float wind_x, wind_y;   // m/s, world, wind estimated in the free fall (0 = observer off)
    float w_twd;        // rad/s, sqrt(T L / K) now (0 = motor unlit or K = 0)
    float twd_wf;       // rad/s, pre-filter bandwidth in use (0 = pass-through)
} dg_out_t;

// ---------------------------------------------------------------------
//  API
//
//    core 0 : dg_step_control() at 200 Hz — bounded work, never blocks
//    core 1 : dg_step_planner() — call it as often as you like; it solves
//             the clamp plan at most DG_PLAN_HZ times a second
// ---------------------------------------------------------------------
void dg_init(void);
void dg_set_params(const dg_params_t *p);
const dg_params_t *dg_get_params(void);

// Flight phase transitions the caller reports (it owns the mission state).
// dg_begin_descent() takes the apogee state; the ignition altitude is then
// recomputed ten times a second by dg_step_planner() from the real fall.
void dg_begin_ascent(void);                           // launch detected
void dg_begin_descent(float h_apogee, float vh_apogee);  // apogee passed

void dg_step_control(const dg_nav_t *nav, dg_out_t *out);
void dg_step_planner(const dg_nav_t *nav);

// ---- introspection: the host test and the self test ---------------------
float dg_thrust_ref(float t_burn);                 // tabulated thrust, N
float dg_burned(float t_burn);                     // propellant burned, kg
/**
 * The ignition altitude for a fall starting from (h, vz, vh) with the drag
 * scaled by `drag_scale`: LandSim_Light's find_ignition(), with the band
 * [h_min, h_max] read from the tbl.* table and the fall propagated here.
 * g.h_ign_bias_m is in it (kept inside the band), the override is not. Optional outputs: the time to reach it, the fall
 * speed there, and the two band edges along this trajectory.
 */
float dg_ign_compute(float h, float vz, float vh, float drag_scale,
                     float *t_to, float *vz_at, float *band_lo, float *band_hi);
float dg_ign_band(float vz_abs, float *h_max);     // table lookup: h_min (and h_max)
float dg_h_ignite(void);                           // what this flight will use now
float dg_guidance_dir(float h, float vx, float vy, float vz, float mass,
                      float *ux, float *uy, float *uz);   // returns t_go
void  dg_gimbal_basis(float bx, float by, float bz,
                      float gx, float gy, float gz,
                      float *u1x, float *u1y, float *u1z,
                      float *u2x, float *u2y, float *u2z);
bool  dg_terminal_active(float h, float vz, float thrust_avail, float mass);
float dg_terminal_throttle(float h, float vz, float mass, float thrust_avail);
// Projected touchdown speed under clamp level k; *t_td = time to the ground.
// Thrust forecast (LandSim_Light project_vz): with ts_tau > 0 the scale
// decays from t_scale towards ts_inf with that time constant - today's
// thrust deviation is a wander, not a property of the motor. ts_tau = 0
// holds t_scale to burnout.
float dg_project_vz(float h, float vz, float t_burn, float k, float t_scale,
                    float *t_td, float ts_inf = -1.0f, float ts_tau = 0.0f);
// The clamp level that reaches the plan target; *resid < 0 if none does.
float dg_solve_plan(float h, float vz, float t_burn, float t_scale,
                    float *resid, float *t_td, float ts_inf = -1.0f,
                    float ts_tau = 0.0f);

/**
 * The fin mixer on its own, for the host test and the bench.
 *
 * tau[3]   torque demanded of the fins, world axes, N.m
 * tau_roll torque demanded about b, N.m
 * brake    requested splay, deg (0 = stowed)
 * kappa, trim[3]  effectiveness and trim estimates (1, {0,0,0} = the model)
 */
void dg_fin_mix(const float b[3], const float u1[3], const float u2[3],
                const float v[3], const float tau[3], float tau_roll,
                float brake, float kappa, const float trim[3],
                bool control, float out_deg[4]);

/**
 * Bench polarity-check step on real IMU attitude (pyros strictly OFF).
 *
 * Drives TVC as in landing burn (0 deg vertical hold) and fins as in ascent
 * (0 deg vertical hold + roll damping) using the exact same coordinate frame,
 * gimbal basis, dynamic inversion, and fin mixer as dg_step_control(), without
 * touching flight state S.
 *
 * ref_thrust_n: reference thrust for TVC [N]; <= 0 uses the default
 *               avg(mean, median) of the reference thrust curve.
 * ref_speed_ms: axial airspeed for fins [m/s]; <= 0 uses the default 40 m/s
 *               (clamped to 5..70 m/s when > 0).
 */
void dg_step_polarity(const dg_nav_t *nav, dg_out_t *out,
                      float ref_thrust_n = 0.0f, float ref_speed_ms = 0.0f);

#endif // DAIDALOS_GUIDANCE_H
