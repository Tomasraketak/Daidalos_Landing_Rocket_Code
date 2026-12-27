// =====================================================================
//  Host test of the flight event sequencer (ariadna_seq.h) and of the
//  parameter table (ariadna_params.h).
//
//  The sequencer decides when the aerocover unlatches and when each of the
//  three pyro channels gets current. Its rules are few and each one is a
//  line in the user manual, so each one is a check here.
// =====================================================================
#include "../Ariadna_V2/common/ariadna_seq.h"
#include "../Ariadna_V2/common/ariadna_params.h"
#include "../Ariadna_V2/common/ariadna_linkage.h"
#include "../Ariadna_V2/common/guidance.h"

#include <cmath>
#include <cstdio>
#include <cstring>

static int g_checks = 0, g_fail = 0;
#define CHECK(cond, msg)                                              \
    do {                                                              \
        g_checks++;                                                   \
        if (!(cond)) { g_fail++; std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, msg); } \
    } while (0)

static ariadna_seq_cfg_t cfg_default()
{
    ariadna_params_t p;
    ariadna_params_default(&p);
    ariadna_seq_cfg_t c;
    c.cover_lead_s = p.v[ARIADNA_P_SEQ_COVER_LEAD];
    c.backup_win_s = p.v[ARIADNA_P_SEQ_BACKUP_WIN];
    c.legs_lead_s  = p.v[ARIADNA_P_SEQ_LEGS_LEAD];
    c.ign_pulse_s  = p.v[ARIADNA_P_SEQ_IGN_PULSE];
    c.legs_h_max_m = p.v[ARIADNA_P_SEQ_LEGS_H_MAX];
    c.cover_en = c.backup_en = c.legs_en = 1;
    return c;
}

struct Timeline {
    // result of one simulated flight, times in ms from the ignition command
    long cover = -99999, ign1 = -99999, ign2 = -99999, legs_on = -99999;
    bool pyro3 = false;                 // channel 3 went HIGH (it never may: spare)
    long ign1_off = -99999;
    uint8_t events = 0;
};

// A scripted descent: the command at t = 0, thrust felt `onset_ms` later
// (< 0: never), touchdown at `td_ms`. Sampled at 200 Hz like the firmware.
static Timeline run(const ariadna_seq_cfg_t &c, long onset_ms, long td_ms,
                    bool permit = true, long permit_lost_ms = -1, bool countdown_valid = true)
{
    ariadna_seq_t s;
    ariadna_seq_init(&s);
    Timeline r;
    uint8_t prev[3] = { 0, 0, 0 }, prev_cover = 0, prev_legs = 0;
    for (long t = -4000; t <= td_ms + 3000; t += 5) {
        ariadna_seq_in_t in;
        std::memset(&in, 0, sizeof(in));
        in.permit = permit && !(permit_lost_ms >= 0 && t >= permit_lost_ms);
        in.ignite = t >= 0;
        in.thrust_on = onset_ms >= 0 && t >= onset_ms;
        if (t < 0)            in.phase = DG_PHASE_DESCENT;
        else if (!in.thrust_on && t < 600) in.phase = DG_PHASE_IGNITING;
        else if (t < td_ms)   in.phase = DG_PHASE_BURN;
        else                  in.phase = DG_PHASE_DONE;
        in.t_to_ignition  = (t < 0 && countdown_valid) ? -t / 1000.0f : -1.0f;
        in.t_to_touchdown = (t < td_ms && countdown_valid) ? (td_ms - t) / 1000.0f : -1.0f;
        in.h = t < 0 ? 55.0f - 0.04f * t : std::fmax(0.0f, 55.0f * (1.0f - (float)t / td_ms));
        ariadna_seq_step(&s, &c, &in, (uint32_t)(t + 100000));
        if (s.cover_open && !prev_cover) r.cover = t;
        if (s.pyro[0] && !prev[0]) r.ign1 = t;
        if (!s.pyro[0] && prev[0]) r.ign1_off = t;
        if (s.pyro[1] && !prev[1]) r.ign2 = t;
        if (s.legs_open && !prev_legs) r.legs_on = t;
        if (s.legs_open < prev_legs) r.legs_on = -88888;      // a latch must never drop
        if (s.pyro[2]) r.pyro3 = true;
        prev_cover = s.cover_open;
        prev_legs  = s.legs_open;
        std::memcpy(prev, s.pyro, 3);
    }
    r.events = s.events;
    return r;
}

static void test_sequence()
{
    ariadna_seq_cfg_t c = cfg_default();

    // ---- nominal: thrust felt 80 ms after the command, 2.7 s to the ground
    Timeline r = run(c, 80, 2700);
    CHECK(r.cover >= -605 && r.cover <= -595, "aerocover 0.6 s before the ignition command");
    CHECK(r.ign1 == 0, "PYRO1 at the ignition command");
    CHECK(r.ign1_off >= 595 && r.ign1_off <= 605, "PYRO1 pulse length");
    CHECK(r.ign2 == -99999, "no backup when thrust is felt inside the window");
    CHECK(r.legs_on >= 2700 - 1705 && r.legs_on <= 2700 - 1695, "leg servo 1.7 s before touchdown");
    CHECK(!r.pyro3, "PYRO 3 is a spare: the sequencer never fires it");
    CHECK((r.events & (ARIADNA_EV_COVER | ARIADNA_EV_IGN1 | ARIADNA_EV_THRUST | ARIADNA_EV_LEGS |
                       ARIADNA_EV_TOUCHDOWN | ARIADNA_EV_APOGEE)) ==
          (ARIADNA_EV_COVER | ARIADNA_EV_IGN1 | ARIADNA_EV_THRUST | ARIADNA_EV_LEGS |
           ARIADNA_EV_TOUCHDOWN | ARIADNA_EV_APOGEE), "event bits, nominal");
    CHECK(!(r.events & ARIADNA_EV_IGN2), "no IGN2 event, nominal");

    // ---- thrust at the very moment of the command: still no backup
    r = run(c, 0, 2700);
    CHECK(r.ign2 == -99999, "no backup when thrust is felt at the command");

    // ---- thrust late (200 ms): the backup fires at 150 ms
    r = run(c, 200, 2700);
    CHECK(r.ign2 >= 150 && r.ign2 <= 155, "backup 150 ms after the command without thrust");
    CHECK(r.events & ARIADNA_EV_IGN2, "IGN2 event");

    // ---- thrust never: the backup fires once, and only once
    r = run(c, -1, 2700);
    CHECK(r.ign2 >= 150 && r.ign2 <= 155, "backup fires when the motor never lights");

    // ---- backup disabled
    c.backup_en = 0;
    r = run(c, -1, 2700);
    CHECK(r.ign2 == -99999, "backup disabled");
    c = cfg_default();

    // ---- not armed: the cover and the legs still go (servos), no channel fires
    r = run(c, 80, 2700, false);
    CHECK(r.cover >= -605 && r.cover <= -595, "cover is not behind the pyro permit");
    CHECK(r.legs_on >= 2700 - 1705 && r.legs_on <= 2700 - 1695, "legs are not behind the pyro permit");
    CHECK(r.ign1 == -99999 && r.ign2 == -99999 && !r.pyro3, "nothing fires unarmed");

    // ---- arming withdrawn mid-pulse cuts the current at once; legs still go
    r = run(c, 80, 2700, true, 300);
    CHECK(r.ign1 == 0 && r.ign1_off >= 300 && r.ign1_off <= 305, "permit loss cuts PYRO1");
    CHECK(r.legs_on >= 2700 - 1705 && r.legs_on <= 2700 - 1695, "legs deploy after the permit is lost");
    CHECK(!r.pyro3, "PYRO 3 never fires after the permit is lost");

    // ---- no valid countdown: the cover opens at the command, legs go late
    r = run(c, 80, 2700, true, -1, false);
    CHECK(r.cover == 0, "cover opens with the command when the countdown was never valid");
    CHECK(r.legs_on > 0 && r.legs_on < 2700, "legs deploy in the burn without a countdown");

    // ---- the leg release is refused high up, whatever the countdown says
    {
        ariadna_seq_t s;
        ariadna_seq_init(&s);
        ariadna_seq_in_t in;
        std::memset(&in, 0, sizeof(in));
        in.permit = 1; in.phase = DG_PHASE_DESCENT;
        in.t_to_ignition = 5.0f; in.t_to_touchdown = 1.0f; in.h = 150.0f;
        for (int i = 0; i < 100; i++) ariadna_seq_step(&s, &c, &in, 1000 + 5 * i);
        CHECK(!s.legs_open && !(s.events & ARIADNA_EV_LEGS), "legs refused above legs_h_max");
        // ... and nothing at all happens on the ground or going up
        ariadna_seq_init(&s);
        in.h = 2.0f; in.t_to_touchdown = 0.5f; in.t_to_ignition = 0.1f; in.ignite = 1;
        in.phase = DG_PHASE_IDLE;
        for (int i = 0; i < 100; i++) ariadna_seq_step(&s, &c, &in, 1000 + 5 * i);
        CHECK(!s.pyro[0] && !s.pyro[1] && !s.pyro[2] && !s.cover_open && !s.legs_open, "inert in IDLE");
        in.phase = DG_PHASE_ASCENT;
        for (int i = 0; i < 100; i++) ariadna_seq_step(&s, &c, &in, 1000 + 5 * i);
        CHECK(!s.pyro[0] && !s.pyro[1] && !s.pyro[2] && !s.cover_open && !s.legs_open, "inert in ASCENT");
    }

    // ---- legs disabled
    c.legs_en = 0;
    r = run(c, 80, 2700);
    CHECK(r.legs_on == -99999 && !(r.events & ARIADNA_EV_LEGS), "legs disabled");
    c = cfg_default();

    // ---- other timings are honoured
    c.cover_lead_s = 1.0f; c.legs_lead_s = 1.0f; c.backup_win_s = 0.3f;
    r = run(c, -1, 2700);
    CHECK(r.cover >= -1005 && r.cover <= -995, "configurable cover lead");
    CHECK(r.legs_on >= 1695 && r.legs_on <= 1705, "configurable legs lead");
    CHECK(r.ign2 >= 300 && r.ign2 <= 305, "configurable backup window");

    // phases are numerically the guidance module's
    CHECK(ARIADNA_SEQ_PH_DESCENT == DG_PHASE_DESCENT && ARIADNA_SEQ_PH_IGNITING == DG_PHASE_IGNITING &&
          ARIADNA_SEQ_PH_BURN == DG_PHASE_BURN && ARIADNA_SEQ_PH_DONE == DG_PHASE_DONE,
          "sequencer phase numbers match dg_phase_t");
}

// The servo angle must close the four-bar loop - checked with the linkage's own
// geometry (three pins in a plane), not with the formula that produced it.
static double link_gap(const ariadna_link4_t &k, double s_deg, double q_deg)
{
    const double D = M_PI / 180, s = s_deg * D, q = q_deg * D;
    // link along x; servo axis at (0, 0), arm up; output axis at (l, h + a), arm down
    const double bx = k.h * sin(s), by = k.h * cos(s);
    const double cx = k.l + k.a * sin(q), cy = k.h + k.a - k.a * cos(q);
    return hypot(cx - bx, cy - by) - k.l;
}
static void test_linkage()
{
    const ariadna_link4_t *L[3] = { &ARIADNA_LINK_FIN, &ARIADNA_LINK_TVC_OUTER, &ARIADNA_LINK_TVC_INNER };
    for (const ariadna_link4_t *k : L) {
        bool closes = true, rises = true, odd = true;
        double last = -1e9;
        for (double q = -k->q_max; q <= k->q_max + 1e-6; q += 0.25) {
            const double e = ariadna_link4_exact(k, (float)q), s = ariadna_link4_servo(k, (float)q);
            closes = closes && fabs(link_gap(*k, e, q)) < 2e-3;
            rises = rises && s > last;
            odd = odd && fabs(s + ariadna_link4_servo(k, (float)-q)) < 1e-4;
            last = s;
        }
        CHECK(closes, "the link keeps its length over the whole travel");
        CHECK(rises && odd, "servo angle rises with the output angle and is odd");
        CHECK(fabsf(ariadna_link4_servo(k, 0.0f)) < 1e-3f, "neutral stays neutral");
        CHECK(fabsf(ariadna_link4_servo(k, 0.5f) - 0.5f * ariadna_link4_ratio(k)) < 0.01f, "small angles: a / h");
        CHECK(ariadna_link4_servo(k, 500.0f) == ariadna_link4_servo(k, k->q_max), "limited, never locked up");
        CHECK(ariadna_link4_servo(k, NAN) == 0.0f, "NaN = neutral");
    }
    CHECK(fabsf(ariadna_link4_servo(L[0], 15.0f) - 29.4f) < 0.3f, "fin 15 deg = 29.4 deg of servo");
    CHECK(fabsf(ariadna_link4_servo(L[1], 5.0f) - 8.63f) < 0.05f, "outer ring 5 deg = 8.6 deg of servo");
    CHECK(fabsf(ariadna_link4_servo(L[2], 5.0f) - 9.35f) < 0.05f, "motor 5 deg = 9.35 deg of servo");
    CHECK(ariadna_link_migrate_fin(10.0f) == 10.0f && ariadna_link_migrate_tvc(10.0f) == 10.0f,
          "an uncalibrated us/deg stays the servo's own 10");
    CHECK(fabsf(ariadna_link_migrate_fin(19.0f) - 10.0f) < 0.05f, "19 us per fin degree = 10 us per servo degree");
    CHECK(fabsf(ariadna_link_migrate_tvc(8.95f) - 10.0f) < 0.05f, "calibrated TVC slope converted too");
}

static void test_params()
{
    ariadna_params_t p;
    ariadna_params_default(&p);

    // ids unique, inside the table, defaults inside their ranges
    bool seen[ARIADNA_PARAM_ID_MAX] = { false };
    for (uint8_t i = 0; i < ARIADNA_PARAM_COUNT; i++) {
        const ariadna_param_info_t &q = ARIADNA_PARAM_INFO[i];
        CHECK(q.id < ARIADNA_PARAM_ID_MAX, "param id inside the table");
        CHECK(!seen[q.id], "param id unique");
        seen[q.id] = true;
        CHECK(q.lo <= q.def && q.def <= q.hi, q.key);
        CHECK(q.owner == 'N' || q.owner == 'M' || q.owner == 'P', "param owner");
    }

    // The table's defaults ARE the guidance module's. A drift here means the
    // vehicle flies different gains from the ones the tests checked.
    dg_params_t d;
    dg_params_default(&d);
    const struct { uint8_t id; float v; const char *n; } map[] = {
        { ARIADNA_P_G_MASS_GROSS, d.mass_gross, "mass_gross" },
        { ARIADNA_P_G_MASS_PROP, d.mass_prop, "mass_prop" },
        { ARIADNA_P_G_WN_TVC, d.wn_tvc, "wn_tvc" }, { ARIADNA_P_G_ZETA_TVC, d.zeta_tvc, "zeta_tvc" },
        { ARIADNA_P_G_SCHED_TVC, d.sched_tvc, "sched_tvc" }, { ARIADNA_P_G_ATT_KI, d.att_ki, "att_ki" },
        { ARIADNA_P_G_ATT_I_LIM, d.att_i_lim, "att_i_lim" }, { ARIADNA_P_G_WN_FIN, d.wn_fin, "wn_fin" },
        { ARIADNA_P_G_ZETA_FIN, d.zeta_fin, "zeta_fin" }, { ARIADNA_P_G_SCHED_FIN, d.sched_fin, "sched_fin" },
        { ARIADNA_P_G_ROLL_GAIN, d.roll_gain, "roll_gain" }, { ARIADNA_P_G_ROLL_MAX, d.roll_max_deg, "roll_max" },
        { ARIADNA_P_G_TILT_MIN, d.tilt_min_deg, "tilt_min" }, { ARIADNA_P_G_TILT_SLOPE, d.tilt_slope, "tilt_slope" },
        { ARIADNA_P_G_TILT_CAP, d.tilt_cap_deg, "tilt_cap" }, { ARIADNA_P_G_ALT_PAD, d.alt_pad, "alt_pad" },
        { ARIADNA_P_G_H_IGN_BIAS, d.h_ign_bias, "h_ign_bias" },
        { ARIADNA_P_G_H_IGN_OVERRIDE, d.h_ign_override, "h_ign_override" },
        { ARIADNA_P_G_PLAN_TARGET, d.plan_target, "plan_target" },
        { ARIADNA_P_G_PLAN_MARGIN, d.plan_margin, "plan_margin" }, { ARIADNA_P_G_PLAN_HOLD, d.plan_hold, "plan_hold" },
        { ARIADNA_P_G_ONSET_BUMP, d.onset_bump, "onset_bump" },
        { ARIADNA_P_G_ONSET_TIMEOUT, d.onset_timeout, "onset_timeout" },
        { ARIADNA_P_G_ONSET_ASSUMED, d.onset_assumed, "onset_assumed" },
        { ARIADNA_P_G_FIN_ENABLE, d.fin_enable, "fin_enable" }, { ARIADNA_P_G_FIN_MAX, d.fin_max_deg, "fin_max" },
        { ARIADNA_P_G_FIN_BRAKE, d.fin_brake, "fin_brake" }, { ARIADNA_P_G_FIN_MIN_V, d.fin_min_airspeed, "fin_min_v" },
        { ARIADNA_P_G_FIN_DRIFT_GAIN, d.fin_drift_gain, "fin_drift_gain" },
        { ARIADNA_P_G_FIN_DRIFT_MAX, d.fin_drift_max_deg, "fin_drift_max" },
        { ARIADNA_P_G_FIN_CTRL_LEAD, d.fin_ctrl_lead, "fin_ctrl_lead" },
        { ARIADNA_P_G_FIN_ASCENT, d.fin_ascent_mode, "fin_ascent" },
        { ARIADNA_P_G_FIN_ADAPT, d.fin_adapt, "fin_adapt" }, { ARIADNA_P_G_FIN_GAIN0, d.fin_gain0, "fin_gain0" },
        { ARIADNA_P_G_WIND_OBS, d.wind_obs, "wind_obs" },
        { ARIADNA_P_FIN_APO_TILT, d.apo_tilt_deg, "apo_tilt_deg" }, { ARIADNA_P_FIN_APO_VZ, d.apo_vz, "apo_vz" },
        { ARIADNA_P_FIN_BOOST_MAX, d.boost_fin_max_deg, "boost_fin_max" }, { ARIADNA_P_FIN_BOOST_WN, d.boost_wn, "boost_wn" },
        { ARIADNA_P_FIN_BOOST_SPIN, d.boost_spin, "boost_spin" },
        { ARIADNA_P_FIN_ASC_ROLL_MAX, d.asc_roll_max_deg, "asc_roll_max" }, { ARIADNA_P_FIN_ASC_ROLL_GAIN, d.asc_roll_gain, "asc_roll_gain" },
        { ARIADNA_P_HOME_EN, d.home_en, "home_en" }, { ARIADNA_P_HOME_TILT, d.home_tilt_deg, "home_tilt_deg" },
        { ARIADNA_P_HOME_VMAX, d.home_vmax, "home_vmax" }, { ARIADNA_P_G_CD_BODY, d.cd_body, "cd_body" }, { ARIADNA_P_G_THRUST_SCALE, d.thrust_scale, "thrust_scale" },
        { ARIADNA_P_G_IGN_DELAY_PAD, d.ign_delay_pad, "ign_delay_pad" },
        { ARIADNA_P_G_DRAG_ADAPT, d.drag_adapt, "drag_adapt" }, { ARIADNA_P_G_DIAMETER, d.diameter, "diameter" },
        { ARIADNA_P_G_PLAN_TS_TAU, d.plan_ts_tau, "plan_ts_tau" },
        { ARIADNA_P_G_FIN_DCD_ZERO, d.fin_dcd_zero, "fin_dcd_zero" },
        { ARIADNA_P_G_FIN_DCD_BRAKE, d.fin_dcd_brake, "fin_dcd_brake" },
        { ARIADNA_P_TBL_VZ0, d.tbl_vz0, "tbl_vz0" }, { ARIADNA_P_TBL_DVZ, d.tbl_dvz, "tbl_dvz" },
        { ARIADNA_P_GIM_S_FULL, d.gim_s_full, "gim_s_full" },
        { ARIADNA_P_GIM_S_EMPTY, d.gim_s_empty, "gim_s_empty" },
        { ARIADNA_P_GIM_J_FULL, d.gim_j_full, "gim_j_full" },
        { ARIADNA_P_GIM_J_EMPTY, d.gim_j_empty, "gim_j_empty" },
        { ARIADNA_P_GIM_WF_RATIO, d.twd_wf_ratio, "twd_wf_ratio" },
        { ARIADNA_P_GIM_WF_MAX, d.twd_wf_max, "twd_wf_max" },
        { ARIADNA_P_GIM_COMP, d.twd_comp, "twd_comp" },
        { ARIADNA_P_GIM_SERVO_WN, d.twd_servo_wn, "twd_servo_wn" },
        { ARIADNA_P_GIM_LAG, d.twd_lag, "twd_lag" },
    };
    for (int i = 0; i < DG_IGN_N; i++) {
        CHECK(std::fabs(p.v[ARIADNA_P_TBL_HMIN_00 + i] - d.tbl_hmin[i]) < 1e-4f, "tbl.hmin default = guidance table");
        CHECK(std::fabs(p.v[ARIADNA_P_TBL_HMAX_00 + i] - d.tbl_hmax[i]) < 1e-4f, "tbl.hmax default = guidance table");
    }
    CHECK(ARIADNA_PARAM_COUNT < 255, "parameter count fits the packet");
    CHECK(p.v[ARIADNA_P_POS_LIDAR_DELAY] == 500.0f, "lidar waits 500 ms after the legs");
        for (const auto &m : map) {
        bool ok = std::fabs(p.v[m.id] - m.v) <= 1e-4f * (1.0f + std::fabs(m.v));
        if (!ok) std::printf("  %s: table %g, guidance %g\n", m.n, (double)p.v[m.id], (double)m.v);
        CHECK(ok, "parameter default equals the guidance module's");
    }

    // The timings the vehicle was specified with.
    CHECK(p.v[ARIADNA_P_SEQ_COVER_LEAD] == 0.60f, "aerocover lead default 0.6 s");
    CHECK(p.v[ARIADNA_P_SEQ_BACKUP_WIN] == 0.15f, "backup window default 150 ms");
    CHECK(p.v[ARIADNA_P_SEQ_LEGS_LEAD] == 1.70f, "legs lead default 1.7 s");
    CHECK(!ariadna_param_find(3), "id 3 (seq.legs_pulse_s) retired: the legs are a servo");
    CHECK(p.v[ARIADNA_P_SRV_CH_LEGS] == 11.0f, "leg servo on PCA9685 channel 11 (socket S13) by default");
    {
        // the default servo map: nine different channels
        uint16_t used = 0; bool distinct = true;
        const uint8_t ids[9] = { ARIADNA_P_SRV_CH_TVC_X, ARIADNA_P_SRV_CH_TVC_Y, ARIADNA_P_SRV_CH_CLAMP,
                                 ARIADNA_P_SRV_CH_COVER, ARIADNA_P_SRV_CH_FIN1, ARIADNA_P_SRV_CH_FIN2,
                                 ARIADNA_P_SRV_CH_FIN3, ARIADNA_P_SRV_CH_FIN4, ARIADNA_P_SRV_CH_LEGS };
        for (uint8_t id : ids) {
            const int ch = (int)p.v[id];
            if (used & (1u << ch)) distinct = false;
            used = (uint16_t)(used | (1u << ch));
        }
        CHECK(distinct, "default servo channels are all different");
    }
    CHECK(p.v[ARIADNA_P_SRV_LEGS_STOW] != p.v[ARIADNA_P_SRV_LEGS_DEPLOY], "leg stow and deploy differ");
    CHECK(ARIADNA_PARAM_ID_MAX_V7 == 229 && ARIADNA_P_SRV_CH_LEGS >= ARIADNA_PARAM_ID_MAX_V7,
          "a layout-7 image cannot carry the leg servo parameters");
    CHECK(ARIADNA_PARAM_ID_MAX_V8 == 232 && ARIADNA_P_GIM_S_FULL >= ARIADNA_PARAM_ID_MAX_V8 &&
          ARIADNA_P_GIM_LAG < ARIADNA_PARAM_ID_MAX && ARIADNA_PARAM_LAYOUT >= 9,
          "a layout-8 image cannot carry the swinging-motor parameters");
    CHECK(ARIADNA_PARAM_ID_MAX_V9 == ARIADNA_P_G_WIND_OBS && ARIADNA_PARAM_LAYOUT >= 10,
          "a layout-9 image holds a zero for the wind observer: it must not be trusted");
    CHECK(ARIADNA_PARAM_ID_MAX_V10 == ARIADNA_P_FIN_APO_TILT && ARIADNA_PARAM_LAYOUT >= 11,
          "a layout-10 image holds zeros for the turnover and homing: they must not be trusted");
    CHECK(ARIADNA_PARAM_ID_MAX_V11 == ARIADNA_P_SRV_TVC_OUTER && ARIADNA_PARAM_LAYOUT >= 12,
          "a layout-11 image does not know which servo turns the outer ring");
    CHECK(ARIADNA_PARAM_ID_MAX_V12 == ARIADNA_P_FIN_BOOST_MAX && ARIADNA_PARAM_LAYOUT >= 13,
          "a layout-12 image does not know the control under boost");
    CHECK(ariadna_param_is_vehicle_v13(ARIADNA_P_G_MASS_GROSS) && ariadna_param_is_vehicle_v13(ARIADNA_P_SRV_CLAMP_CLOSED) &&
          ariadna_param_is_vehicle_v13(ARIADNA_P_G_FIN_MAX) && !ariadna_param_is_vehicle_v13(ARIADNA_P_SRV_TVC_TRIM_X) &&
          !ariadna_param_is_vehicle_v13(ARIADNA_P_IMU_ACC_OFF_X),
          "an older table gets the new vehicle and clamp, and keeps its trims and calibration");
    CHECK(ARIADNA_PARAM_LAYOUT >= 14 && ariadna_param_is_clamp_v14(ARIADNA_P_SRV_CLAMP_CLOSED) &&
          ariadna_param_is_clamp_v14(ARIADNA_P_TBL_HMAX_00) && !ariadna_param_is_clamp_v14(ARIADNA_P_SRV_CLAMP_OPEN) &&
          !ariadna_param_is_clamp_v14(ARIADNA_P_G_THRUST_SCALE),
          "a layout-13 table keeps everything but the closed clamp pulse and the ignition band");
    {
        ariadna_params_t t;
        ariadna_params_default(&t);
        CHECK(t.v[ARIADNA_P_SRV_CH_FIN1] == 15.0f && t.v[ARIADNA_P_SRV_CH_LEGS] == 11.0f,
              "fins in sockets S9..S12, legs in S13");
        const float old[5] = { 9.0f, 10.0f, 11.0f, 12.0f, 13.0f };
        const uint8_t id[5] = { ARIADNA_P_SRV_CH_FIN1, ARIADNA_P_SRV_CH_FIN2, ARIADNA_P_SRV_CH_FIN3,
                                ARIADNA_P_SRV_CH_FIN4, ARIADNA_P_SRV_CH_LEGS };
        for (int i = 0; i < 5; i++) t.v[id[i]] = old[i];
        ariadna_params_migrate_sockets_v16(&t);
        CHECK(t.v[id[0]] == 15.0f && t.v[id[3]] == 12.0f && t.v[id[4]] == 11.0f, "old default map is moved");
        t.v[id[0]] = 1.0f;
        ariadna_params_migrate_sockets_v16(&t);
        CHECK(t.v[id[0]] == 1.0f && t.v[id[4]] == 11.0f, "a custom map is kept");
    }
    CHECK(ARIADNA_PARAM_LAYOUT >= 15 && ariadna_param_is_steel_v15(ARIADNA_P_G_MASS_GROSS) &&
          ariadna_param_is_steel_v15(ARIADNA_P_TBL_HMIN_00) && ariadna_param_is_steel_v15(ARIADNA_P_G_H_IGN_BIAS) && ariadna_param_is_steel_v15(ARIADNA_P_GIM_S_FULL) &&
          ariadna_param_is_steel_v15(ARIADNA_P_GIM_J_EMPTY) && !ariadna_param_is_steel_v15(ARIADNA_P_GIM_WF_RATIO) &&
          !ariadna_param_is_steel_v15(ARIADNA_P_SRV_CLAMP_CLOSED) && !ariadna_param_is_steel_v15(ARIADNA_P_IMU_ACC_OFF_X),
          "a table from before fw 3.44 takes the steel flaps' mass, band and gim.*, and keeps its pulses and calibration");
    CHECK(std::fabs(p.v[ARIADNA_P_SRV_CLAMP_OPEN] - p.v[ARIADNA_P_SRV_CLAMP_CLOSED]) <= 250.0f,
          "the clamp without gears travels 21 deg of servo: its end pulses are ~236 us apart");
    CHECK(DG_TVC_Y_MAX_DEG < 4.6f, "TVC Y+ stops before the contact at 4.6 deg");
    CHECK(p.v[ARIADNA_P_SRV_TVC_OUTER] == 1.0f, "as built: servo Y turns the outer ring, servo X the motor");
    test_linkage();
    CHECK(ariadna_params_motor_ok(&p, DG_I_TOTAL), "g.motor_ns default is the compiled motor's impulse");
    CHECK(!ariadna_params_motor_ok(&p, DG_I_TOTAL * 1.01f), "another motor is noticed");
    CHECK(ariadna_param_is_motor(ARIADNA_P_TBL_HMIN_00) && ariadna_param_is_motor(ARIADNA_P_G_WN_TVC) &&
          !ariadna_param_is_motor(ARIADNA_P_SRV_CH_LEGS) && !ariadna_param_is_motor(ARIADNA_P_G_CD_BODY),
          "only the motor's own numbers are reset with it");
    CHECK(p.v[ARIADNA_P_GIM_WF_RATIO] > 0.0f && p.v[ARIADNA_P_GIM_COMP] == 0.0f,
          "swinging motor: pre-filter on, momentum feedback off by default");
    CHECK(p.v[ARIADNA_P_POS_GPS_LATENCY] == 50.0f, "GPS latency default 50 ms");

    // set: clamped, NaN refused, unknown id refused
    CHECK(ariadna_param_set(&p, ARIADNA_P_SEQ_COVER_LEAD, 99.0f) && p.v[ARIADNA_P_SEQ_COVER_LEAD] == 5.0f,
          "set clamps to the maximum");
    CHECK(ariadna_param_set(&p, ARIADNA_P_SEQ_LEGS_LEAD, 0.1f) && p.v[ARIADNA_P_SEQ_LEGS_LEAD] == 0.3f,
          "set clamps to the minimum");
    CHECK(!ariadna_param_set(&p, ARIADNA_P_G_WN_TVC, NAN), "NaN refused");
    CHECK(!ariadna_param_set(&p, 92, 1.0f), "unknown id refused");
    CHECK(!ariadna_param_set(&p, ARIADNA_PARAM_ID_MAX, 1.0f), "id past the table refused");

    // the CRC sees a single changed value
    ariadna_params_t a, b;
    ariadna_params_default(&a);
    ariadna_params_default(&b);
    CHECK(ariadna_params_crc(&a) == ariadna_params_crc(&b), "crc deterministic");
    ariadna_param_set(&b, ARIADNA_P_G_ALT_PAD, 1.01f);
    CHECK(ariadna_params_crc(&a) != ariadna_params_crc(&b), "crc sees one changed parameter");
}

int main()
{
    std::printf("flight event sequencer and parameter table\n");
    test_sequence();
    test_params();
    std::printf("%d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
