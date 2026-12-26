// =====================================================================
//  The WHOLE flight, pad to touchdown, flown by the real guidance.cpp.
//
//  LandSim_Light starts at the apogee with the nose already down, and so do
//  the closed-loop cases of guid_test.cpp. This program adds what neither has:
//  the climb, the turnover at the top (aerodynamics for 0..180 deg of angle of
//  attack), the distance from the pad, and a mass / centre of gravity / inertia
//  that changes with the stage of the flight while the vehicle keeps flying on
//  its one built-in set of numbers.
//
//      flight_sim check                the fixed cases `make check` runs
//      flight_sim mc N seed [k=v ...]  Monte Carlo of N flights
//      flight_sim one [k=v ...]        one flight, printed 4 times a second
//      flight_sim draw SEED [k=v ...]  that flight of a Monte Carlo, printed
//      flight_sim stages               print the stage table
//
//  keys: list=1 (name the hard landings), nopos=1 (no GPS), wind (m/s at 10 m, drawn 50..100 % of it), windmin (fraction),
//        apo (m), dcp (m, body centre of pressure moved to the tail),
//        fincn (flat-plate fin normal force beyond the stall), stages (0/1),
//        gps (m, 1 sigma of the position error), rail (deg, 1 sigma of launch tilt),
//        any of: tilt apvz home htilt hvmax lead ascent brake  -> dg_params_t
//
//  WHAT IT DOES NOT KNOW: the fins past ~20 deg and the body past ~15 deg are
//  textbook flat-plate / crossflow numbers. docs/CFD_DOPORUCENI.md lists the
//  runs that would replace them. The ascent motor and the stage table are
//  ESTIMATES - see STAGES below.
// =====================================================================
#include "../Ariadna_V2/common/guidance.h"
#include "../Ariadna_V2/common/ariadna_linkage.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

// ---------------------------------------------------------------------
//  THE STAGES, from the December 2026 mass table (Google Sheets, "Pro simulaci":
//  parts weighed or computed from the CAD). EDIT ME once the whole vehicle is
//  weighed (CALIBRATION_MANUAL 8.3). DG_M_GROSS = the vehicle at the ignition.
//
//  mass  kg, everything on board at the START of the stage
//  cg    m from the reference CG (the one DG_FIN_ARM, DG_L_GIMBAL and DG_L_CP
//        are measured from: landing motor loaded, ascent motor burnt out),
//        + towards the FINS
//  cp    m, shift of the BODY's centre of pressure, + towards the fins
//  it    transverse MMOI / the reference one at the same mass
// ---------------------------------------------------------------------
struct Stage { const char *name; double mass, cg, cp, it; };
static const Stage STAGES[] = {
    { "on the pad, ascent motor loaded",    DG_M_GROSS + 0.380, +0.031, 0.000, 1.07 },
    { "ascent motor burnt out",             DG_M_GROSS + 0.104,  0.000, 0.000, 1.00 },
    { "nose cover gone",                    DG_M_GROSS,         +0.011, 0.000, 0.98 },
    { "legs out",                           DG_M_GROSS,         -0.031, 0.000, 1.20 },
    { "landing motor burnt out",            DG_M_GROSS - DG_M_PROP, -0.007, 0.000, 1.24 },
};

struct Flight {
    // the draw
    unsigned seed = 1;
    double apo = 150, wind = 0, waz = 0, dcp = 0, fincn = 1.2, gps = 1.5, rail_deg = 0, rail_az = 0;
    double ign_delay = 0.15, roll0 = 0, rho_k = 1, mis1 = 0, mis2 = 0, alt_bias = 0, boost_k = 1;
    double asc_mis = 0;                 // rad, the ascent motor's thrust line
    bool   noise = false, stages = true, trace = false, no_pos = false;
    // the result
    bool   landed = false;
    double vz = 0, vh = 0, tilt = 0, rate = 0, dist = 0, apo_h = 0, apo_tilt = 0, apo_vh = 0, apo_x = 0;
    double t_down = -1, drop = 0;       // nose within 20 deg of straight down for good: s after apogee, m below it
    double max_tilt_ign = 0, h_ign = 0, max_climb_tilt = 0;
    double t_end = 0;
    bool ok() const { return landed && -vz < 4 && vh < 0.5 && tilt < 4 && rate < 30; }
};

static void cross(const double a[3], const double b[3], double o[3])
{
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}
static double dot(const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static void unit(double a[3]) { const double n = std::sqrt(dot(a, a)); for (int i = 0; i < 3; i++) a[i] /= n; }

// Actuator speeds seen by the guidance: the servo's own through its linkage.
//  TVC  500 deg/s of servo; the command is DG_TVC_RATIO x the nozzle angle
//  fin  30 deg end stop to end stop is 59 deg of servo: 0.10 s loaded (tvc_sim.py FIN_TRAVEL_TIME)
static const double TVC_RATE[2] = { 500 * DG_TVC_RATIO / ariadna_link4_ratio(&ARIADNA_LINK_TVC_INNER),     // X: motor on the ring
                                    500 * DG_TVC_RATIO / ariadna_link4_ratio(&ARIADNA_LINK_TVC_OUTER) };   // Y: outer ring
static const double FIN_RATE = 300;

static const double G = 9.80665, RHO = 1.225, DEG = M_PI / 180, T_BOOST = 1.2, RAIL_M = 1.5;

// constant ascent thrust over T_BOOST that reaches `apo`, 1-D
static double boost_for(double apo)
{
    double lo = 60, hi = 900;
    for (int it = 0; it < 40; it++) {
        const double f = 0.5 * (lo + hi);
        double h = 0, v = 0, t = 0;
        while (t < T_BOOST || v > 0) {
            const double m = STAGES[0].mass + (STAGES[1].mass - STAGES[0].mass) * std::fmin(1.0, t / T_BOOST);
            v += ((t < T_BOOST ? f / m : 0) - G -
                  0.5 * RHO * DG_AREA * (DG_CD_BODY + DG_FIN_CD_ZERO) * v * std::fabs(v) / m) * 0.002;
            h += v * 0.002;
            t += 0.002;
        }
        if (h < apo) lo = f; else hi = f;
    }
    return 0.5 * (lo + hi);
}

static void fly(Flight &p, const dg_params_t &prm)
{
    const double DT = 0.001, stall = DG_FIN_STALL_DEG * DEG;
    static double f_apo = -1, f_boost = 0;
    if (f_apo != 150) { f_apo = 150; f_boost = boost_for(150); }
    // thrust for this apogee: close enough to linear in apogee around 150 m
    const double boost = (p.apo == 150 ? f_boost : boost_for(p.apo)) * p.boost_k;

    dg_init();
    dg_set_params(&prm);
    dg_init();

    double pos[3] = { 0, 0, 0 }, vel[3] = { 0, 0, 0 }, w[3] = { 0, 0, 0 };
    double b[3] = { -std::sin(p.rail_deg * DEG) * std::cos(p.rail_az),
                    -std::sin(p.rail_deg * DEG) * std::sin(p.rail_az), -std::cos(p.rail_deg * DEG) };
    double g[3] = { 1, 0.3, 0 };
    { const double d = dot(g, b); for (int i = 0; i < 3; i++) g[i] -= d * b[i]; unit(g); }
    double srv[2] = { 0, 0 }, srd[2] = { 0, 0 }, defl[4] = { 0, 0, 0, 0 }, k_act = 1, a_axial = -G;
    double hist[4][7] = {};
    for (auto &c : hist) c[6] = 1;
    int hp = 0;
    double t = 0, t_cmd = -1, t_burn0 = -1, t_cover = -1, t_legs = -1, h_max = 0, vh_apo = 0, t_apo = -1;
    bool acquired = false;
    dg_out_t out;  std::memset(&out, 0, sizeof out);
    dg_nav_t nav;  std::memset(&nav, 0, sizeof nav);

    std::mt19937 rng(p.seed + 777);
    std::normal_distribution<double> N(0, 1);
    const double on = p.noise ? 1 : 0;
    double gu[3], ae[3], ve[3], gb[3], pe[2], ts = N(rng);
    for (int i = 0; i < 3; i++) {
        gu[i] = 0.3 * N(rng) * on;  ae[i] = 0.3 * DEG * N(rng) * on;
        ve[i] = 0.1 * N(rng) * on;  gb[i] = 0.1 * DEG * N(rng) * on;
    }
    pe[0] = p.gps * N(rng) * on;  pe[1] = p.gps * N(rng) * on;
    auto ou = [&](double &x, double sig, double tau) { x += -x * DT / tau + sig * std::sqrt(2 * DT / tau) * N(rng); };

    dg_begin_ascent();
    for (long step = 0; step < 90000; step++) {
        double wnd[3] = { 0, 0, 0 }, tscale = 1;
        if (p.noise) {
            for (int i = 0; i < 3; i++) { ou(gu[i], i == 2 ? 0.15 : 0.3, 1.5); ou(ae[i], 0.3 * DEG, 3); ou(ve[i], 0.1, 1); }
            ou(ts, 1, 0.7);
            tscale = 1 + std::fmax(-0.15, std::fmin(0.15, ts * 0.075));
        }
        const double wm = p.wind * std::pow(std::fmax(pos[2], 0.3) / 10.0, 1.0 / 7);
        wnd[0] = wm * std::cos(p.waz) + gu[0];  wnd[1] = wm * std::sin(p.waz) + gu[1];  wnd[2] = gu[2];

        if (!acquired && t_apo > 0 && pos[2] <= 7.0) acquired = true;
        const double tb = t_burn0 >= 0 ? t - t_burn0 : -1;
        const bool boosting = t < T_BOOST, on_rail = boosting && pos[2] < RAIL_M;

        if (step % 5 == 0) {
            nav.h = (float)(pos[2] + (acquired ? 0 : p.alt_bias));
            nav.px = (float)(pos[0] + pe[0]);  nav.py = (float)(pos[1] + pe[1]);
            nav.pos_ok = !p.no_pos;
            nav.vx = (float)(vel[0] + ve[0]);  nav.vy = (float)(vel[1] + ve[1]);  nav.vz = (float)(vel[2] + ve[2]);
            double eb[3], eg[3];
            cross(ae, b, eb);  cross(ae, g, eg);
            nav.bx = (float)(b[0] + eb[0]);  nav.by = (float)(b[1] + eb[1]);  nav.bz = (float)(b[2] + eb[2]);
            nav.gx = (float)(g[0] + eg[0]);  nav.gy = (float)(g[1] + eg[1]);  nav.gz = (float)(g[2] + eg[2]);
            nav.wx = (float)(w[0] + gb[0] + on * 8.7e-4 * N(rng));
            nav.wy = (float)(w[1] + gb[1] + on * 8.7e-4 * N(rng));
            nav.wz = (float)(w[2] + gb[2] + on * 8.7e-4 * N(rng));
            nav.a_axial = (float)(a_axial + on * 0.05 * N(rng));
            nav.lidar_ok = acquired;
            nav.valid = true;
            // phase_logic() of the Navigation MCU
            h_max = std::fmax(h_max, nav.h);
            if (nav.vz > -0.5f) vh_apo = std::hypot(nav.vx, nav.vy);
            if (out.phase == DG_PHASE_ASCENT && nav.vz < -3.0f && nav.h < h_max - 1.5 && h_max >= 40)
                dg_begin_descent((float)h_max, (float)vh_apo);
            dg_step_control(&nav, &out);
            dg_step_planner(&nav);
            if (out.ignite && t_cmd < 0) { t_cmd = t; p.h_ign = pos[2]; }
            if (t_cover < 0 && out.phase == DG_PHASE_DESCENT && out.t_to_ignition >= 0 && out.t_to_ignition <= 0.6f) t_cover = t;
            if (t_legs < 0 && out.phase >= DG_PHASE_DESCENT && out.t_to_touchdown >= 0 && out.t_to_touchdown <= 1.7f) t_legs = t;
            hist[hp][0] = out.servo1_deg;  hist[hp][1] = out.servo2_deg;  hist[hp][6] = out.clamp;
            for (int i = 0; i < 4; i++) hist[hp][2 + i] = out.fins_live ? out.fin_deg[i] : 0;
            hp = (hp + 1) & 3;
        }
        const double *act = hist[(hp + 1) & 3];          // 15 ms old
        if (t_cmd >= 0 && t_burn0 < 0 && t - t_cmd >= p.ign_delay) t_burn0 = t;
        const bool lit = tb >= 0 && tb <= DG_BURN_T;

        double sacc[2];
        for (int i = 0; i < 2; i++) {
            const double d = act[i] - srv[i], s = TVC_RATE[i] * DT, m = d > s ? s : (d < -s ? -s : d);
            srv[i] += m;
            sacc[i] = (m / DT - srd[i]) / DT;
            srd[i] = m / DT;
        }
        for (int i = 0; i < 4; i++) { const double d = act[2 + i] - defl[i], s = FIN_RATE * DT; defl[i] += std::fmax(-s, std::fmin(s, d)); }
        { const double d = act[6] - k_act, s = 12.84 * DT; k_act += std::fmax(-s, std::fmin(s, d)); }

        // ---- the stage the vehicle is in ----
        double mass, cg = 0, dcp = p.dcp, itk = 1;
        const double fb = tb > 0 ? dg_burned((float)tb) / prm.mass_prop : 0;
        if (p.stages) {
            const int i0 = boosting ? 0 : (t_legs > 0 ? 3 : (t_cover > 0 ? 2 : 1));
            Stage s = STAGES[i0];
            auto mix = [&](const Stage &e, double k) {
                s.mass += (e.mass - s.mass) * k;  s.cg += (e.cg - s.cg) * k;
                s.cp += (e.cp - s.cp) * k;        s.it += (e.it - s.it) * k;
            };
            if (boosting) mix(STAGES[1], t / T_BOOST);
            else if (fb > 0) mix(STAGES[4], fb);
            mass = s.mass;  cg = s.cg;  dcp += s.cp;  itk = s.it;
        } else {
            mass = boosting ? STAGES[0].mass + (STAGES[1].mass - STAGES[0].mass) * t / T_BOOST : DG_M_GROSS - fb * prm.mass_prop;
        }
        const double fin_arm = DG_FIN_ARM - cg, l_gim = DG_L_GIMBAL + cg, lcp = DG_L_CP - cg + dcp;

        double u1[3], u2[3];
        { const double d = dot(g, b); for (int i = 0; i < 3; i++) u1[i] = g[i] - d * b[i]; unit(u1); cross(b, u1, u2); }

        // ---- aerodynamics ----
        double rv[3] = { vel[0] - wnd[0], vel[1] - wnd[1], vel[2] - wnd[2] };
        const double v2 = dot(rv, rv), vr = std::sqrt(v2), rho = RHO * p.rho_k, q = 0.5 * rho * v2;
        double F[3] = { 0, 0, 0 }, T[3] = { 0, 0, 0 };
        if (vr > 0.05) {
            const double ah[3] = { -rv[0] / vr, -rv[1] / vr, -rv[2] / vr };
            const double ca = dot(ah, b), sa = std::sqrt(std::fmax(0.0, 1 - ca * ca));
            double c[3];
            cross(b, ah, c);
            // slender-body lift only with the nose into the wind; crossflow drag always
            const double fn = q * DG_AREA * DG_CN_ALPHA * std::fmax(0.0, ca);
            const double fx = q * 0.8 * (1.4 * 0.105) * sa;
            const double damp = 0.5 * rho * vr * DG_AREA * DG_CN_ALPHA * lcp * lcp, wr = dot(w, b);
            for (int i = 0; i < 3; i++) {
                F[i] += q * DG_AREA * DG_CD_BODY * ca * b[i] + (fn + fx) * (ah[i] - ca * b[i]);
                T[i] += (lcp * fn - cg * fx) * c[i] - damp * (w[i] - wr * b[i]);
            }
        }
        for (int i = 0; i < 4; i++) {
            const double cs = (i == 0) - (i == 2), sn = (i == 1) - (i == 3), de = defl[i] * DEG;
            double r[3], n[3], pp[3], l[3], wxp[3], ff[3], tq[3];
            for (int k = 0; k < 3; k++) r[k] = cs * u1[k] + sn * u2[k];
            cross(b, r, n);
            for (int k = 0; k < 3; k++) pp[k] = fin_arm * b[k] + DG_FIN_ROLL_ARM * r[k];
            cross(w, pp, wxp);
            for (int k = 0; k < 3; k++) l[k] = rv[k] + wxp[k];
            const double l2 = dot(l, l), lv = std::sqrt(l2);
            if (l2 < 0.01) continue;
            double af = std::atan2(-dot(l, n), -dot(l, b)) + de;
            while (af > M_PI) af -= 2 * M_PI;
            while (af < -M_PI) af += 2 * M_PI;
            if (std::fabs(af) > stall) {                 // a flat plate, all the way round
                const double fn = p.fincn * std::sin(af) * 0.5 * rho * l2 * DG_FIN_AREA;
                for (int k = 0; k < 3; k++) ff[k] = fn * (std::cos(de) * n[k] + std::sin(de) * -b[k] * -1) - 0.01 * rho * l2 * DG_FIN_AREA * l[k] / lv;
            } else {
                const double cl = DG_FIN_CL_ALPHA * af, ln = dot(l, n) / l2;
                double pr[3];
                for (int k = 0; k < 3; k++) pr[k] = n[k] - ln * l[k];
                const double pn = std::fmax(1e-9, std::sqrt(dot(pr, pr)));
                const double lift = 0.5 * rho * l2 * DG_FIN_AREA * cl * DG_FIN_K_INT;
                const double drag = 0.5 * rho * l2 * DG_FIN_AREA * (0.048 + 0.45 * cl * cl);
                for (int k = 0; k < 3; k++) ff[k] = lift * pr[k] / pn - drag * l[k] / lv;
            }
            cross(pp, ff, tq);
            for (int k = 0; k < 3; k++) { F[k] += ff[k]; T[k] += tq[k]; }
        }

        // ---- thrust ----
        if (boosting) {                                  // pushes along the nose, from the tail
            double s[3], tq[3];
            for (int i = 0; i < 3; i++) s[i] = -b[i] + std::sin(p.asc_mis) * u1[i];
            for (int i = 0; i < 3; i++) F[i] += boost * s[i];
            double arm[3] = { 0.65 * b[0], 0.65 * b[1], 0.65 * b[2] }, side[3] = { boost * s[0], boost * s[1], boost * s[2] };
            cross(arm, side, tq);
            for (int i = 0; i < 3; i++) T[i] += tq[i];
        }
        if (lit) {
            const double th = dg_thrust_ref((float)tb) * tscale * k_act, kk = DEG / DG_TVC_RATIO;
            const double s1 = std::sin(srv[0] * kk) + p.mis1, s2 = std::sin(srv[1] * kk) + p.mis2;
            const double K = DG_GIM_J_FULL + DG_GIM_S_FULL * DG_L_GIMBAL;
            double sv[3], sc[3], bs[3], bc[3];
            for (int i = 0; i < 3; i++) { sv[i] = s1 * u1[i] + s2 * u2[i]; sc[i] = (sacc[0] * u1[i] + sacc[1] * u2[i]) * kk; }
            const double cn = std::sqrt(1 - dot(sv, sv));
            cross(b, sv, bs);  cross(b, sc, bc);
            for (int i = 0; i < 3; i++) { F[i] += th * (cn * b[i] + sv[i]); T[i] += -l_gim * th * bs[i] - K * bc[i]; }
        }
        a_axial = dot(F, b) / mass;

        // ---- rigid body ----
        const double It = mass * DG_IT_PER_KG * itk, Ia = mass * (t_legs > 0 ? DG_BURN_IA_PER_KG : DG_IA_PER_KG), wr = dot(w, b);
        double wt[3], bw[3], al[3];
        for (int i = 0; i < 3; i++) wt[i] = w[i] - wr * b[i];
        cross(b, wt, bw);
        for (int i = 0; i < 3; i++) T[i] -= (It - Ia) * wr * bw[i];
        const double Tr = dot(T, b);
        for (int i = 0; i < 3; i++) al[i] = (T[i] - Tr * b[i]) / It + Tr * b[i] / Ia;
        double acc[3] = { F[0] / mass, F[1] / mass, F[2] / mass - G };
        if (on_rail) {
            const double a = std::fmin(0.0, dot(acc, b));    // up the rail only
            for (int i = 0; i < 3; i++) { acc[i] = a * b[i]; al[i] = 0; w[i] = 0; }
        } else if (boosting && dot(w, w) == 0) {
            for (int i = 0; i < 3; i++) w[i] = p.roll0 * b[i];
        }

        const double up = std::acos(std::fmax(-1.0, std::fmin(1.0, -b[2]))) / DEG;     // nose off straight up
        if (t_apo < 0 && t > T_BOOST && vel[2] <= 0) {
            t_apo = t;  p.apo_h = pos[2];  p.apo_tilt = up;  p.apo_vh = std::hypot(vel[0], vel[1]);
            p.apo_x = std::hypot(pos[0], pos[1]);
        }
        if (t_apo < 0 && t > 0.3 && vel[2] > 20) p.max_climb_tilt = std::fmax(p.max_climb_tilt, up);
        if (t_apo > 0 && !lit) {
            if (180 - up > 20) p.t_down = -1;
            else if (p.t_down < 0) { p.t_down = t - t_apo; p.drop = p.apo_h - pos[2]; }
        }
        if (t_cmd >= 0 && t_burn0 < 0) p.max_tilt_ign = 180 - up;
        if (p.trace && step % 250 == 0)
            std::printf("%6.2f ph %d  h %6.1f vz %6.1f  x %6.1f y %6.1f vh %4.1f  nose %5.1f deg off up  w %5.0f dps  fins %4.0f %4.0f %4.0f %4.0f  clamp %.2f\n",
                        t, (int)out.phase, pos[2], vel[2], pos[0], pos[1], std::hypot(vel[0], vel[1]), up,
                        std::sqrt(dot(wt, wt)) / DEG, defl[0], defl[1], defl[2], defl[3], k_act);

        double dts = DT;
        const bool td = t_apo > 0 && pos[2] + vel[2] * DT <= 0;
        if (td && vel[2] < -1e-9) dts = std::fmin(DT, pos[2] / -vel[2]);
        double db[3], dg_[3];
        for (int i = 0; i < 3; i++) { vel[i] += acc[i] * dts; pos[i] += vel[i] * dts; w[i] += al[i] * dts; }
        cross(w, b, db);  cross(w, g, dg_);
        for (int i = 0; i < 3; i++) { b[i] += db[i] * dts; g[i] += dg_[i] * dts; }
        unit(b);
        { const double d = dot(g, b); for (int i = 0; i < 3; i++) g[i] -= d * b[i]; unit(g); }
        t += dts;
        if (td) {
            p.landed = true;
            p.vz = vel[2];  p.vh = std::hypot(vel[0], vel[1]);
            p.tilt = std::acos(std::fmax(-1.0, std::fmin(1.0, b[2]))) / DEG;
            const double w2 = dot(w, b);
            for (int i = 0; i < 3; i++) wt[i] = w[i] - w2 * b[i];
            p.rate = std::sqrt(dot(wt, wt)) / DEG;
            p.dist = std::hypot(pos[0], pos[1]);
            break;
        }
    }
    p.t_end = t;
}

static bool set_key(const std::string &k, double x, dg_params_t &g, Flight &f, double &wmin, double &rail)
{
    if (k == "wind") f.wind = x;            else if (k == "windmin") wmin = x;
    else if (k == "apo") f.apo = x;         else if (k == "dcp") f.dcp = x;
    else if (k == "fincn") f.fincn = x;     else if (k == "stages") f.stages = x > 0.5;
    else if (k == "gps") f.gps = x;         else if (k == "rail") rail = x;
    else if (k == "list") f.trace = x > 0.5;
    else if (k == "nopos") f.no_pos = x > 0.5;
    else if (k == "tilt") g.apo_tilt_deg = (float)x;   else if (k == "apvz") g.apo_vz = (float)x;
    else if (k == "home") g.home_en = (float)x;        else if (k == "htilt") g.home_tilt_deg = (float)x;
    else if (k == "hvmax") g.home_vmax = (float)x;     else if (k == "lead") g.fin_ctrl_lead = (float)x;
    else if (k == "ascent") g.fin_ascent_mode = (float)x;  else if (k == "brake") g.fin_brake = (float)x;
    else if (k == "gain") g.fin_drift_gain = (float)x;
    else return false;
    return true;
}

static double pct(std::vector<double> v, double q)
{
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, (size_t)(q * v.size()))];
}

// one dispersed flight
static Flight draw(const Flight &base, unsigned seed, double wmin, double rail)
{
    Flight p = base;
    p.seed = seed;
    p.noise = true;
    std::mt19937 r(p.seed);
    std::uniform_real_distribution<double> U(0, 1);
    std::normal_distribution<double> N(0, 1);
    p.boost_k = 1 + 0.03 * N(r);
    p.wind = base.wind * (wmin + (1 - wmin) * U(r));  p.waz = 2 * M_PI * U(r);
    p.rail_deg = std::fabs(rail * N(r));          p.rail_az = 2 * M_PI * U(r);
    p.ign_delay = 0.3 * U(r);
    p.roll0 = (2 * U(r) - 1) * 90 * DEG;
    p.rho_k = 1 + 0.03 * N(r);
    p.mis1 = 0.25 * DEG * N(r);  p.mis2 = 0.25 * DEG * N(r);  p.asc_mis = 0.2 * DEG * N(r);
    p.alt_bias = 2 * U(r) - 1;
    return p;
}

struct Summary { double ok = 0, apo45 = 0, dist50 = 0, dist95 = 0, turned = 0; };

static Summary monte_carlo(int n, unsigned seed, const dg_params_t &g, const Flight &base, double wmin, double rail, bool quiet)
{
    int ok = 0, fz = 0, fh = 0, ft = 0, fr = 0, a45 = 0, turned = 0;
    std::vector<double> dist, at, td, drop, vz, vh, ax;
    for (int i = 0; i < n; i++) {
        Flight p = draw(base, seed + (unsigned)i, wmin, rail);
        fly(p, g);
        ok += p.ok();
        fz += !(-p.vz < 4);  fh += !(p.vh < 0.5);  ft += !(p.tilt < 4);  fr += !(p.rate < 30);
        a45 += p.apo_tilt >= 45;
        if (p.t_down >= 0) { turned++; td.push_back(p.t_down); drop.push_back(p.drop); }
        if (base.trace && !p.ok()) std::printf("  hard: seed %u  vz %.1f vh %.1f tilt %.0f\n", p.seed, p.vz, p.vh, p.tilt);
        dist.push_back(p.dist);  at.push_back(p.apo_tilt);  vz.push_back(-p.vz);  vh.push_back(p.vh);  ax.push_back(p.apo_x);
    }
    Summary s;
    s.ok = 100.0 * ok / n;  s.apo45 = 100.0 * a45 / n;  s.dist50 = pct(dist, 0.5);  s.dist95 = pct(dist, 0.95);
    s.turned = 100.0 * turned / n;
    if (!quiet)
        std::printf("n %d soft %.1f%% [fail vz %d vh %d tilt %d rate %d] vz95 %.2f vh95 %.2f | pad dist med %.1f p95 %.1f max %.1f (at apogee med %.1f)"
                    " | nose at apogee p5 %.0f med %.0f, >=45: %.1f%% | nose down in med %.1f s / %.0f m, p95 %.1f s / %.0f m, never %d\n",
                    n, s.ok, fz, fh, ft, fr, pct(vz, .95), pct(vh, .95), s.dist50, s.dist95, pct(dist, 1), pct(ax, .5),
                    pct(at, .05), pct(at, .5), s.apo45, pct(td, .5), pct(drop, .5), pct(td, .95), pct(drop, .95), n - turned);
    return s;
}

static int check()
{
    int fail = 0, n = 0;
    auto CHECK = [&](bool c, const char *what, double v) { n++; if (!c) { fail++; std::printf("FAIL  %s (%g)\n", what, v); } };
    dg_params_t g, off;
    dg_params_default(&g);
    off = g;  off.apo_tilt_deg = 0;  off.home_en = 0;

    Flight a;  a.rail_deg = 1;  a.trace = false;
    fly(a, g);
    std::printf("  still air, 150 m: vz %.2f vh %.2f tilt %.1f rate %.1f, %.1f m from the pad, nose %.0f deg off up at apogee, nose down %.1f s / %.0f m after it\n",
                a.vz, a.vh, a.tilt, a.rate, a.dist, a.apo_tilt, a.t_down, a.drop);
    CHECK(a.ok(), "still air: soft landing", a.vz);
    CHECK(a.apo_tilt >= 45, "still air: nose at least 45 deg off vertical at the apogee", a.apo_tilt);
    CHECK(a.t_down > 0, "still air: turned nose down", a.t_down);
    CHECK(a.max_climb_tilt < 15, "still air: the climb stays near vertical", a.max_climb_tilt);

    Flight np = a;  np.no_pos = true;                 // no GPS: the old behaviour, still a soft landing
    fly(np, g);
    CHECK(np.ok() && np.apo_tilt >= 45, "no position: soft landing and the turnover still work", np.vz);

    Flight m;  m.wind = 3;
    const Summary s = monte_carlo(150, 1000, g, m, 0.0, 1.0, false);
    const Summary o = monte_carlo(150, 1000, off, m, 0.0, 1.0, false);
    CHECK(s.apo45 >= 95, "Monte Carlo: nose >= 45 deg at the apogee in 95 % of flights", s.apo45);
    CHECK(s.ok >= o.ok - 4, "Monte Carlo: homing and the pitch-over do not cost soft landings", s.ok - o.ok);
    CHECK(s.dist50 < o.dist50, "Monte Carlo: homing lands closer to the pad", s.dist50);

    // The control under boost (fw 3.42): the ascent motor's thrust line 0.75 deg off.
    dg_params_t nb = g;
    nb.boost_fin_max_deg = nb.boost_wn = nb.boost_spin = nb.asc_roll_max_deg = nb.asc_roll_gain = 0;
    Flight tl = a, to = a;
    tl.asc_mis = to.asc_mis = 0.75 * DEG;
    fly(tl, g);  fly(to, nb);
    std::printf("  thrust line 0.75 deg off: climb tilt %.1f deg, without the boost control %.1f\n", tl.max_climb_tilt, to.max_climb_tilt);
    CHECK(tl.ok(), "misaligned ascent motor: soft landing", tl.vz);
    CHECK(tl.max_climb_tilt < 0.7 * to.max_climb_tilt, "the spin and the faster loop keep the climb upright", tl.max_climb_tilt);
    std::printf("%d checks, %d failures\n", n, fail);
    return fail ? 1 : 0;
}

int main(int c, char **v)
{
    const std::string mode = c > 1 ? v[1] : "check";
    if (mode == "check") return check();
    if (mode == "stages") {
        for (const Stage &s : STAGES)
            std::printf("  %-34s %.3f kg  CG %+.3f m  fins %.3f m  gimbal %.3f m  body CP %+.3f m  It %.3f kg m2\n", s.name, s.mass,
                        s.cg, DG_FIN_ARM - s.cg, DG_L_GIMBAL + s.cg, DG_L_CP - s.cg + s.cp, s.mass * DG_IT_PER_KG * s.it);
        return 0;
    }
    dg_params_t g;
    dg_params_default(&g);
    Flight f;
    double wmin = 0, rail = 1;
    for (int i = mode == "mc" ? 4 : (mode == "draw" ? 3 : 2); i < c; i++) {
        const char *e = std::strchr(v[i], '=');
        if (!e || !set_key(std::string(v[i], (size_t)(e - v[i])), std::atof(e + 1), g, f, wmin, rail)) {
            std::printf("unknown key %s\n", v[i]);
            return 2;
        }
    }
    if (mode == "one") {
        f.trace = true;  f.rail_deg = rail;
        fly(f, g);
        std::printf("%s  vz %.2f vh %.2f tilt %.1f rate %.1f  dist %.1f\n", f.ok() ? "SOFT" : "HARD", f.vz, f.vh, f.tilt, f.rate, f.dist);
        return 0;
    }
    if (mode == "draw" && c > 2) {                       // the same draw a Monte Carlo makes for that seed
        f = draw(f, (unsigned)std::atoi(v[2]), wmin, rail);
        f.trace = true;
        fly(f, g);
        std::printf("%s  wind %.1f from %.0f deg  vz %.2f vh %.2f tilt %.1f rate %.1f  dist %.1f\n", f.ok() ? "SOFT" : "HARD",
                    f.wind, f.waz / DEG, f.vz, f.vh, f.tilt, f.rate, f.dist);
        return 0;
    }
    if (mode != "mc" || c < 4) return 2;
    monte_carlo(std::atoi(v[2]), (unsigned)std::atoi(v[3]), g, f, wmin, rail, false);
    return 0;
}
