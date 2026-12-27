// =====================================================================
//  Ariadna V2 — the parameter table
//
//  Every number a person may want to change without recompiling: the
//  timing of the flight events, the guidance gains, the fin options, the
//  servo calibration, the sensor options. One table, one set of ids, shared
//  by the three flight boards and listed to the diagnostic GUI.
//
//  HOW IT MOVES
//    * The MASTER owns the table. It keeps it in sectors 0 and 1 of its
//      W25Q128 flash (two copies, newest valid one wins) and loads it at boot
//      - defaults if neither copy passes its CRC and layout version. The
//      RP2350 has no EEPROM: arduino-pico's EEPROM.h emulates one in the
//      program flash, and writing that stalls BOTH cores.
//    * The diagnostic GUI edits it over USB: PARAM SET / SAVE / DEFAULTS.
//      Edits are accepted only on the ground (IDLE or TEST).
//    * The Master streams the whole table, one ARIADNA_PKT_PARAM at a
//      time, round-robin, to the Position and Navigation MCUs for as long
//      as the vehicle is on the ground. No acknowledgements: both boards
//      report the CRC of the table they hold in their status packets, and
//      the Master compares it with its own. A board that reset picks the
//      table up again within a few seconds on its own.
//    * In flight (ASCENT and later) the Master stops sending and the other
//      boards stop listening. A parameter cannot change under a burn.
//
//  This header has no Arduino dependency: test/seq_test.cpp checks that the
//  defaults here are the guidance module's own, and that the ranges hold.
//
//  ADDING A PARAMETER: append a line with the next free id. Never reuse or
//  renumber an id - the flash image and the GUI's saved profiles are keyed
//  on them. Bump ARIADNA_PARAM_LAYOUT only if a default must be forced.
//
//  Ids 96..163 are the IGNITION BAND TABLE (tbl.*), generated from
//  LandSim_Light into ariadna_params_tbl.h. The diagnostic GUI recomputes it
//  for the vehicle you enter and uploads it like any other parameter.
// =====================================================================
#ifndef ARIADNA_PARAMS_H
#define ARIADNA_PARAMS_H

#include "ariadna_params_tbl.h"

#include <stdint.h>
#include <stddef.h>

#define ARIADNA_PARAM_LAYOUT   16    // stored with the flash image (16: the ids of 13, fins in sockets S9..S12 and legs in S13; 15: the ids of 13, mass, band and gim.* with the steel flaps; 14: the ids of 13, the clamp closes to 2 deg; 13: control under boost, ids 249..253, and the weighed vehicle; 12: us/deg are per SERVO degree, id 248; 11: turnover, homing and motor id, ids 242..247; 10: wind observer, id 241; 9: 248 ids - swinging motor; 8: landing-leg servo; 7: 232 ids - battery learning; 6: battery model; 5: servo map and limits; 4: 200 ids)
// Layout 9 (fw 3.38) holds all 248 ids but knew only 0..240 and stored 0 above them: the wind
// observer (241) starts at its default, which is ON.
/** Layout 10 (fw 3.39) knew ids 0 .. 241. */
#define ARIADNA_PARAM_ID_MAX_V12 249   // layout 12 (fw 3.41) ended here
#define ARIADNA_PARAM_ID_MAX_V11 248   // layout 11 ended here
#define ARIADNA_PARAM_ID_MAX_V10 242
#define ARIADNA_PARAM_ID_MAX_V9 241
// Layouts 5..8 (fw 3.28..3.37) hold 232 ids; the swinging motor (232..240) starts at its defaults.
#define ARIADNA_PARAM_ID_MAX_V8 232
// Layout 5 and 6 images hold 232 ids too (the CRC covers all of them) but zeros above what they
// knew: only the first 224 (layout 5, fw 3.28) / 228 (layout 6, fw 3.29) are trusted, the rest
// start at their defaults.
#define ARIADNA_PARAM_ID_MAX_V5 224
#define ARIADNA_PARAM_ID_MAX_V6 228
// Layout 7 (fw 3.30..3.36) knew 229 ids; the landing-leg servo (229..231) starts at its defaults.
#define ARIADNA_PARAM_ID_MAX_V7 229
// Layout 4 images (fw 3.25-3.27, 200 ids) are still read: ids >= 200 keep their defaults.
#define ARIADNA_PARAM_ID_MAX_V4 200
// Ids 186..188 (gyro offset, fw 3.27) were added INSIDE layout 4: an image saved
// by fw 3.25/3.26 holds 0 there, which is exactly their default.
// Layout 3 images (164 ids) are still read: the ids they hold keep their
// stored values, the new ones start at their defaults. See the Master.
#define ARIADNA_PARAM_ID_MAX_V3 164

// X(id, NAME, key, default, min, max, unit, owner)
//   owner: 'N' Navigation MCU, 'M' Master, 'P' Position MCU
//   key  : the short name the GUI and the USB console use
#define ARIADNA_PARAM_LIST(X) \
    /* ---- flight event timing (Navigation MCU sequencer) ---- */ \
    X( 0, SEQ_COVER_LEAD,   "seq.cover_lead_s",   0.60f, 0.0f,  5.0f, "s",    'N') \
    X( 1, SEQ_BACKUP_WIN,   "seq.backup_win_s",   0.15f, 0.05f, 1.0f, "s",    'N') \
    X( 2, SEQ_LEGS_LEAD,    "seq.legs_lead_s",    1.70f, 0.3f, 10.0f, "s",    'N') \
    /* id 3 (seq.legs_pulse_s) retired in fw 3.37: the legs are a servo now */ \
    X( 4, SEQ_IGN_PULSE,    "seq.ign_pulse_s",    0.60f, 0.1f,  2.0f, "s",    'N') \
    X( 5, SEQ_COVER_EN,     "seq.cover_enable",   1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X( 6, SEQ_BACKUP_EN,    "seq.backup_enable",  1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X( 7, SEQ_LEGS_EN,      "seq.legs_enable",    1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X( 8, SEQ_LEGS_H_MAX,   "seq.legs_h_max_m",  60.0f,  5.0f, 200.0f, "m",   'N') \
    X( 9, SEQ_APOGEE_MIN,   "seq.apogee_min_m",  40.0f, 10.0f, 500.0f, "m",   'N') \
    /* ---- guidance: vehicle ---- */ \
    X(10, G_MASS_GROSS,     "g.mass_gross_kg",    3.876f, 1.0f, 10.0f, "kg",   'N') \
    X(11, G_MASS_PROP,      "g.mass_prop_kg",     0.32f, 0.05f, 2.0f, "kg",  'N') \
    /* ---- guidance: nozzle attitude loop ---- */ \
    X(12, G_WN_TVC,         "g.wn_tvc",           8.230423f, 1.0f, 20.0f, "rad/s", 'N') \
    X(13, G_ZETA_TVC,       "g.zeta_tvc",         1.039857f, 0.3f, 3.0f, "-",  'N') \
    X(14, G_SCHED_TVC,      "g.sched_tvc",        0.6f, -1.0f, 1.0f, "-",  'N') \
    X(15, G_ATT_KI,         "g.att_ki",           2.0f,  0.0f,  4.0f, "1/s",  'N') \
    X(16, G_ATT_I_LIM,      "g.att_i_lim",        0.05f, 0.0f,  0.2f, "rad*s", 'N') \
    /* ---- guidance: fin attitude loop ---- */ \
    X(17, G_WN_FIN,         "g.wn_fin",           2.0f, 1.0f, 20.0f, "rad/s", 'N') \
    X(18, G_ZETA_FIN,       "g.zeta_fin",         0.9941139f, 0.3f, 3.0f, "-",  'N') \
    X(19, G_SCHED_FIN,      "g.sched_fin",        -0.6f, -1.0f, 1.0f, "-", 'N') \
    X(20, G_ROLL_GAIN,      "g.roll_gain",        0.7485332f, 0.0f, 10.0f, "rad/s", 'N') \
    X(21, G_ROLL_MAX,       "g.roll_max_deg",     2.0f,  0.0f,  6.0f, "deg",  'N') \
    /* ---- guidance: where to point, when to light ---- */ \
    X(22, G_TILT_MIN,       "g.tilt_min_deg",     1.5f,  0.0f, 10.0f, "deg",  'N') \
    X(23, G_TILT_SLOPE,     "g.tilt_slope",       1.5f,  0.0f,  5.0f, "deg/m", 'N') \
    X(24, G_TILT_CAP,       "g.tilt_cap_deg",    20.0f,  2.0f, 45.0f, "deg",  'N') \
    X(25, G_ALT_PAD,        "g.alt_pad_m",        1.0f,  0.0f,  5.0f, "m",    'N') \
    X(26, G_H_IGN_BIAS,     "g.h_ign_bias_m",     3.5f, -20.0f, 30.0f, "m",   'N') \
    X(27, G_H_IGN_OVERRIDE, "g.h_ign_override_m", 0.0f,  0.0f, 300.0f, "m",   'N') \
    /* ---- guidance: clamp planner ---- */ \
    X(28, G_PLAN_TARGET,    "g.plan_target_mps", -0.5f, -3.0f,  0.0f, "m/s",  'N') \
    X(29, G_PLAN_MARGIN,    "g.plan_margin",      0.03f, 0.0f,  0.2f, "-",    'N') \
    X(30, G_PLAN_HOLD,      "g.plan_hold_s",      0.30f, 0.1f,  1.0f, "s",    'N') \
    /* ---- guidance: thrust onset ---- */ \
    X(31, G_ONSET_BUMP,     "g.onset_bump",       4.0f,  1.0f, 30.0f, "m/s2", 'N') \
    X(32, G_ONSET_TIMEOUT,  "g.onset_timeout_s",  0.5f,  0.2f,  3.0f, "s",    'N') \
    X(33, G_ONSET_ASSUMED,  "g.onset_assumed_s",  0.15f, 0.0f,  2.0f, "s",    'N') \
    /* ---- guidance: fins ---- */ \
    X(34, G_FIN_ENABLE,     "fin.enable",         1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X(35, G_FIN_MAX,        "fin.max_deg",       19.0f,  2.0f, 30.0f, "deg",  'N') \
    X(36, G_FIN_BRAKE,      "fin.brake",          1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X(37, G_FIN_MIN_V,      "fin.min_airspeed",   8.0f,  3.0f, 30.0f, "m/s",  'N') \
    X(38, G_FIN_DRIFT_GAIN, "fin.drift_gain",     1.5f,  0.0f,  4.0f, "deg/(m/s)", 'N') \
    X(39, G_FIN_DRIFT_MAX,  "fin.drift_max_deg",  5.0f,  0.0f, 10.0f, "deg",  'N') \
    X(40, G_FIN_CTRL_LEAD,  "fin.ctrl_lead_m",   40.0f,  0.0f, 200.0f, "m",   'N') \
    X(41, G_FIN_ASCENT,     "fin.ascent_mode",    2.0f,  0.0f,  2.0f, "0/1/2", 'N') \
    X(42, G_FIN_ADAPT,      "fin.adapt",          1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X(43, G_FIN_GAIN0,      "fin.gain0",          1.0f,  0.4f,  2.0f, "-",    'N') \
    /* ---- guidance: the vehicle as the ignition search sees it ---- */ \
    X(44, G_CD_BODY,        "g.cd_body",          0.7f, 0.1f,  1.5f, "-",    'N') \
    X(45, G_THRUST_SCALE,   "g.thrust_scale",     1.0f,  0.5f,  2.0f, "-",    'N') \
    X(46, G_IGN_DELAY_PAD,  "g.ign_delay_pad_s",  0.2f, 0.0f,  1.5f, "s",    'N') \
    X(47, G_DRAG_ADAPT,     "g.drag_adapt",       1.0f,  0.0f,  1.0f, "0/1",  'N') \
    X(48, G_DIAMETER,       "g.diameter_m",       0.105f, 0.03f, 0.3f, "m",   'N') \
    X(49, G_PLAN_TS_TAU,    "g.plan_ts_tau_s",    0.70f, 0.0f,  5.0f, "s",    'N') \
    /* ---- servo calibration (Master) ---- */ \
    X(50, SRV_TVC_TRIM_X,   "srv.tvc_x_trim_us", 1500.0f, 900.0f, 2100.0f, "us", 'M') \
    X(51, SRV_TVC_TRIM_Y,   "srv.tvc_y_trim_us", 1500.0f, 900.0f, 2100.0f, "us", 'M') \
    X(52, SRV_TVC_US_DEG,   "srv.tvc_us_per_deg", 10.0f,  2.0f,  30.0f, "us/deg", 'M') \
    X(53, SRV_TVC_SIGN_X,   "srv.tvc_x_sign",     1.0f, -1.0f,   1.0f, "+1/-1", 'M') \
    X(54, SRV_TVC_SIGN_Y,   "srv.tvc_y_sign",     1.0f, -1.0f,   1.0f, "+1/-1", 'M') \
    X(55, SRV_CLAMP_CLOSED, "srv.clamp_closed_us", 1664.0f, 500.0f, 2500.0f, "us", 'M') \
    X(56, SRV_CLAMP_OPEN,   "srv.clamp_open_us",  1900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(57, SRV_FIN_US_DEG,   "srv.fin_us_per_deg", 10.0f,  2.0f,  30.0f, "us/deg", 'M') \
    X(58, SRV_FIN1_TRIM,    "srv.fin1_trim_us",  1500.0f, 900.0f, 2100.0f, "us", 'M') \
    X(59, SRV_FIN2_TRIM,    "srv.fin2_trim_us",  1500.0f, 900.0f, 2100.0f, "us", 'M') \
    X(60, SRV_FIN3_TRIM,    "srv.fin3_trim_us",  1500.0f, 900.0f, 2100.0f, "us", 'M') \
    X(61, SRV_FIN4_TRIM,    "srv.fin4_trim_us",  1500.0f, 900.0f, 2100.0f, "us", 'M') \
    X(62, SRV_FIN1_SIGN,    "srv.fin1_sign",      1.0f, -1.0f,   1.0f, "+1/-1", 'M') \
    X(63, SRV_FIN2_SIGN,    "srv.fin2_sign",      1.0f, -1.0f,   1.0f, "+1/-1", 'M') \
    X(64, SRV_FIN3_SIGN,    "srv.fin3_sign",      1.0f, -1.0f,   1.0f, "+1/-1", 'M') \
    X(65, SRV_FIN4_SIGN,    "srv.fin4_sign",      1.0f, -1.0f,   1.0f, "+1/-1", 'M') \
    X(66, SRV_COVER_LOCK,   "srv.cover_lock_us", 1200.0f, 500.0f, 2500.0f, "us", 'M') \
    X(67, SRV_COVER_UNLOCK, "srv.cover_unlock_us", 1800.0f, 500.0f, 2500.0f, "us", 'M') \
    /* ---- mission state machine (Master) ---- */ \
    X(70, MST_LAUNCH_G,     "mst.launch_g",       3.0f,  1.5f,  20.0f, "g",   'M') \
    X(71, MST_AUTO_ARM,     "mst.auto_arm",       1.0f,  0.0f,   1.0f, "0/1", 'M') \
    /* ---- navigation (Position MCU) ---- */ \
    X(80, POS_GPS_LATENCY,  "pos.gps_latency_ms", 50.0f, 0.0f, 500.0f, "ms",  'P') \
    X(81, POS_LIDAR_EN,     "pos.lidar_enable",   1.0f,  0.0f,   1.0f, "0/1", 'P') \
    X(82, POS_LIDAR_OFFSET, "pos.lidar_offset_m", 0.0f, -2.0f,   2.0f, "m",   'P') \
    X(83, POS_LIDAR_MAX,    "pos.lidar_max_m",    7.5f,  1.0f,  12.0f, "m",   'P') \
    X(84, POS_ATT_FREEZE,   "pos.att_gyro_only",  1.0f,  0.0f,   1.0f, "0/1", 'P') \
    X(85, POS_UWB_EN,       "pos.uwb_enable",     1.0f,  0.0f,   1.0f, "0/1", 'P') \
    X(86, POS_LIDAR_DELAY,  "pos.lidar_delay_ms", 500.0f, 0.0f, 3000.0f, "ms", 'P') \
    X(87, POS_LIDAR_TILT_X, "pos.lidar_tilt_x_deg", 0.0f, -20.0f, 20.0f, "deg", 'P') \
    X(88, POS_LIDAR_TILT_Y, "pos.lidar_tilt_y_deg", 0.0f, -20.0f, 20.0f, "deg", 'P') \
    /* ---- guidance: fin drag (LandSim band.json fin_cd_* minus g.cd_body) ---- */ \
    X(89, G_FIN_DCD_ZERO,   "g.fin_dcd_zero",     0.1842718f, 0.0f, 1.5f, "-",   'N') \
    X(90, G_FIN_DCD_BRAKE,  "g.fin_dcd_brake",    0.8144855f, 0.0f, 3.0f, "-",   'N') \
    ARIADNA_PARAM_LIST_TBL(X) \
    /* ---- TriSense calibration (Position MCU), from the GUI's calibration tab ---- */ \
    /* accelerometer: a = (raw - off) * scale, in g, board axes                     */ \
    X(164, IMU_ACC_OFF_X,   "imu.acc_off_x",      0.0f, -0.5f,   0.5f, "g",   'P') \
    X(165, IMU_ACC_OFF_Y,   "imu.acc_off_y",      0.0f, -0.5f,   0.5f, "g",   'P') \
    X(166, IMU_ACC_OFF_Z,   "imu.acc_off_z",      0.0f, -0.5f,   0.5f, "g",   'P') \
    X(167, IMU_ACC_SCL_X,   "imu.acc_scale_x",    1.0f,  0.8f,   1.2f, "-",   'P') \
    X(168, IMU_ACC_SCL_Y,   "imu.acc_scale_y",    1.0f,  0.8f,   1.2f, "-",   'P') \
    X(169, IMU_ACC_SCL_Z,   "imu.acc_scale_z",    1.0f,  0.8f,   1.2f, "-",   'P') \
    /* magnetometer: m = SI * (raw - HI), uT, board axes (MotionCal convention)     */ \
    X(170, IMU_MAG_HI_X,    "imu.mag_hi_x",       0.0f, -500.0f, 500.0f, "uT", 'P') \
    X(171, IMU_MAG_HI_Y,    "imu.mag_hi_y",       0.0f, -500.0f, 500.0f, "uT", 'P') \
    X(172, IMU_MAG_HI_Z,    "imu.mag_hi_z",       0.0f, -500.0f, 500.0f, "uT", 'P') \
    X(173, IMU_MAG_SI_00,   "imu.mag_si_00",      1.0f, -3.0f,   3.0f, "-",   'P') \
    X(174, IMU_MAG_SI_01,   "imu.mag_si_01",      0.0f, -3.0f,   3.0f, "-",   'P') \
    X(175, IMU_MAG_SI_02,   "imu.mag_si_02",      0.0f, -3.0f,   3.0f, "-",   'P') \
    X(176, IMU_MAG_SI_10,   "imu.mag_si_10",      0.0f, -3.0f,   3.0f, "-",   'P') \
    X(177, IMU_MAG_SI_11,   "imu.mag_si_11",      1.0f, -3.0f,   3.0f, "-",   'P') \
    X(178, IMU_MAG_SI_12,   "imu.mag_si_12",      0.0f, -3.0f,   3.0f, "-",   'P') \
    X(179, IMU_MAG_SI_20,   "imu.mag_si_20",      0.0f, -3.0f,   3.0f, "-",   'P') \
    X(180, IMU_MAG_SI_21,   "imu.mag_si_21",      0.0f, -3.0f,   3.0f, "-",   'P') \
    X(181, IMU_MAG_SI_22,   "imu.mag_si_22",      1.0f, -3.0f,   3.0f, "-",   'P') \
    /* ---- the pad (Position MCU). 0 / 0 = not set: the origin is the GPS fix  */ \
    /*      at arming, as before. Set from the GUI ("Rampa = tady").            */ \
    X(182, POS_PAD_LAT,     "pos.pad_lat_deg",    0.0f, -90.0f,  90.0f, "deg", 'P') \
    X(183, POS_PAD_LON,     "pos.pad_lon_deg",    0.0f, -180.0f, 180.0f, "deg", 'P') \
    /* ---- servo connection check (Master) ---- */ \
    X(184, MST_SRV_CHECK_ARM, "mst.servo_check_on_rbf", 1.0f, 0.0f, 1.0f, "0/1", 'M') \
    X(185, MST_SRV_CHECK_MA,  "mst.servo_check_ma",    60.0f, 10.0f, 1000.0f, "mA", 'M') \
    /* ---- gyro zero offset, deg/s, the TriSense's own axes (fw 3.27). Saved by */ \
    /*      the GUI's "Kalibrovat gyro"; 0/0/0 = never saved. The Position MCU   */ \
    /*      still calibrates at every boot and falls back to these only when the */ \
    /*      boot result is far from them (the vehicle moved while it booted).    */ \
    X(186, IMU_GYR_OFF_X,   "imu.gyr_off_x",      0.0f, -10.0f,  10.0f, "deg/s", 'P') \
    X(187, IMU_GYR_OFF_Y,   "imu.gyr_off_y",      0.0f, -10.0f,  10.0f, "deg/s", 'P') \
    X(188, IMU_GYR_OFF_Z,   "imu.gyr_off_z",      0.0f, -10.0f,  10.0f, "deg/s", 'P') \
    /* ---- servo wiring and travel limits (Master, fw 3.28, layout 5) ------ */ \
    /*      PCA9685 channel of each flight servo. Must be eight DIFFERENT    */ \
    /*      channels 0..15, else the Master keeps the default map and flags  */ \
    /*      the servo bus (no arming).                                       */ \
    X(200, SRV_CH_TVC_X,    "srv.ch_tvc_x",        5.0f, 0.0f, 15.0f, "ch", 'M') \
    X(201, SRV_CH_TVC_Y,    "srv.ch_tvc_y",        6.0f, 0.0f, 15.0f, "ch", 'M') \
    X(202, SRV_CH_CLAMP,    "srv.ch_clamp",        7.0f, 0.0f, 15.0f, "ch", 'M') \
    X(203, SRV_CH_COVER,    "srv.ch_cover",        8.0f, 0.0f, 15.0f, "ch", 'M') \
    X(204, SRV_CH_FIN1,     "srv.ch_fin1",         15.0f, 0.0f, 15.0f, "ch", 'M') \
    X(205, SRV_CH_FIN2,     "srv.ch_fin2",        14.0f, 0.0f, 15.0f, "ch", 'M') \
    X(206, SRV_CH_FIN3,     "srv.ch_fin3",        13.0f, 0.0f, 15.0f, "ch", 'M') \
    X(207, SRV_CH_FIN4,     "srv.ch_fin4",        12.0f, 0.0f, 15.0f, "ch", 'M') \
    /*      Hard pulse limits per servo: no command, trim or end point ever  */ \
    /*      leaves [min, max]. min >= max = limit ignored (absolute guard).  */ \
    X(208, SRV_TVC_X_MIN,   "srv.tvc_x_min_us",   900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(209, SRV_TVC_X_MAX,   "srv.tvc_x_max_us",  2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(210, SRV_TVC_Y_MIN,   "srv.tvc_y_min_us",   900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(211, SRV_TVC_Y_MAX,   "srv.tvc_y_max_us",  2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(212, SRV_CLAMP_MIN,   "srv.clamp_min_us",   900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(213, SRV_CLAMP_MAX,   "srv.clamp_max_us",  2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(214, SRV_COVER_MIN,   "srv.cover_min_us",   900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(215, SRV_COVER_MAX,   "srv.cover_max_us",  2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(216, SRV_FIN1_MIN,    "srv.fin1_min_us",    900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(217, SRV_FIN1_MAX,    "srv.fin1_max_us",   2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(218, SRV_FIN2_MIN,    "srv.fin2_min_us",    900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(219, SRV_FIN2_MAX,    "srv.fin2_max_us",   2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(220, SRV_FIN3_MIN,    "srv.fin3_min_us",    900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(221, SRV_FIN3_MAX,    "srv.fin3_max_us",   2100.0f, 500.0f, 2500.0f, "us", 'M') \
    X(222, SRV_FIN4_MIN,    "srv.fin4_min_us",    900.0f, 500.0f, 2500.0f, "us", 'M') \
    X(223, SRV_FIN4_MAX,    "srv.fin4_max_us",   2100.0f, 500.0f, 2500.0f, "us", 'M') \
    /* ---- battery model for the "time to 20 %" estimate (Master, fw 3.29, layout 6). */ \
    /*      2S LiPo. See common/ariadna_batt.h for how they are used.                  */ \
    X(224, BATT_CAP_MAH,    "batt.cap_mah",      2200.0f, 100.0f, 20000.0f, "mAh", 'M') \
    X(225, BATT_HEALTH,     "batt.health",          0.90f,  0.50f,     1.00f, "-",   'M') \
    X(226, BATT_R25_MOHM,   "batt.r25_mohm",       60.0f,   5.0f,    500.0f, "mOhm", 'M') \
    X(227, BATT_CUTOFF_PCT, "batt.cutoff_pct",     20.0f,   0.0f,     90.0f, "%",   'M') \
    /* Written by the Master itself (fw 3.30): what the battery's run-time history taught it, a   */ \
    /* factor on batt.health. 1.00 = nothing learned. Set to 1.00 after changing the battery.    */ \
    X(228, BATT_LEARN,      "batt.learn",           1.00f,  0.60f,     1.00f, "-",   'M') \
    /* ---- landing-leg servo (Master, fw 3.37, layout 8). Until 3.36 the legs */ \
    /*      were released by PYRO 3. The servo holds the legs at stow and      */ \
    /*      turns to deploy when the Navigation MCU asks (seq.legs_lead_s      */ \
    /*      before touchdown). Must be a channel no other flight servo uses.   */ \
    /*      Its travel is limited to [stow, deploy] (+-60 us for the check).   */ \
    X(229, SRV_CH_LEGS,     "srv.ch_legs",         11.0f, 0.0f, 15.0f, "ch", 'M') \
    X(230, SRV_LEGS_STOW,   "srv.legs_stow_us",  1200.0f, 500.0f, 2500.0f, "us", 'M') \
    X(231, SRV_LEGS_DEPLOY, "srv.legs_deploy_us", 1800.0f, 500.0f, 2500.0f, "us", 'M') \
    /* ---- the swinging motor, "tail wags dog" (Navigation MCU, fw 3.38, layout 9). */ \
    /*      The gimbal pivot is not at the centre of mass of what it swings: moving */ \
    /*      the nozzle kicks the airframe back with K = J_p + S*L. MEASURE them -    */ \
    /*      docs/TVC_GIMBAL_REAKCE.md - loaded (or a mass dummy) and empty motor.    */ \
    /*      S = static moment of everything that swings, about the pivot, + when its */ \
    /*      centre of mass is on the NOZZLE side; J = its MMOI about the pivot axis. */ \
    X(232, GIM_S_FULL,      "gim.s_full_kgm",     0.0225f, -0.10f,  0.10f,  "kg*m",  'N') \
    X(233, GIM_S_EMPTY,     "gim.s_empty_kgm",    0.0212f, -0.10f,  0.10f,  "kg*m",  'N') \
    X(234, GIM_J_FULL,      "gim.j_full_kgm2",    0.0073f,  0.0f,   0.05f,  "kg*m2", 'N') \
    X(235, GIM_J_EMPTY,     "gim.j_empty_kgm2",   0.0061f,  0.0f,   0.05f,  "kg*m2", 'N') \
    /*      nozzle pre-filter bandwidth = ratio * sqrt(T L / K), capped; 0 = off */ \
    X(236, GIM_WF_RATIO,    "gim.wf_ratio",       2.0f,    0.0f,    6.0f,   "-",     'N') \
    X(237, GIM_WF_MAX,      "gim.wf_max_rads",  150.0f,   20.0f,  300.0f,   "rad/s", 'N') \
    /*      momentum-consistent feedback: off by default (see the doc)           */ \
    X(238, GIM_COMP,        "gim.comp",           0.0f,    0.0f,    1.0f,   "0/1",   'N') \
    X(239, GIM_SERVO_WN,    "gim.servo_wn_rads", 60.0f,   10.0f,  300.0f,   "rad/s", 'N') \
    X(240, GIM_LAG,         "gim.lag_s",          0.010f,  0.0f,    0.035f, "s",     'N') \
    /* ---- wind observer (Navigation MCU, fw 3.39, layout 10): the wind is estimated */ \
    /*      in the free fall from the torque the model cannot explain, and the fins   */ \
    /*      and the nozzle are flown on the AIRspeed. 0 = ground velocity, as before. */ \
    X(241, G_WIND_OBS,      "fin.wind_obs",       1.0f,    0.0f,    1.0f,   "0/1",   'N') \
    /* ---- the turnover and homing (Navigation MCU, fw 3.40, layout 11). The fins    */ \
    /*      pitch the nose over while the climb still has airspeed, so that it is     */ \
    /*      apo_tilt_deg off the vertical AT the apogee (0 = off). Homing leans the   */ \
    /*      vehicle towards the pad in the coast and the free fall, never in the burn. */ \
    X(242, FIN_APO_TILT,    "fin.apo_tilt_deg",  85.0f,    0.0f,  120.0f,   "deg",   'N') \
    X(243, FIN_APO_VZ,      "fin.apo_vz",        23.0f,   10.0f,   35.0f,   "m/s",   'N') \
    X(244, HOME_EN,         "nav.home_en",        1.0f,    0.0f,    1.0f,   "0/1",   'N') \
    X(245, HOME_TILT,       "nav.home_tilt_deg",  8.0f,    0.0f,   12.0f,   "deg",   'N') \
    X(246, HOME_VMAX,       "nav.home_vmax",      3.0f,    0.0f,    5.0f,   "m/s",   'N') \
    /*      Which motor this table (tbl.*, propellant, thrust scale, gains) was made  */ \
    /*      for: the total impulse of the firmware's own curve. Written by            */ \
    /*      tools/update_motor.py; do not edit by hand. See ariadna_params_motor_ok(). */ \
    X(247, G_MOTOR_NS,      "g.motor_ns",       294.4387f, 0.0f, 5000.0f,   "N*s",   'N') \
    /* ---- the gimbal linkages (Master, fw 3.41, layout 12). The two TVC axes have   */ \
    /*      different linkages (common/ariadna_linkage.h): which servo turns the      */ \
    /*      OUTER ring, 0 = TVC X, 1 = TVC Y (as built). The other sits on the ring.  */ \
    X(248, SRV_TVC_OUTER,   "srv.tvc_outer",      1.0f,    0.0f,    1.0f,   "0/1",   'M') \
    /* ---- the climb (Navigation MCU, fw 3.42, layout 13). While the ascent motor    */ \
    /*      burns, its thrust line misses the CG a little and tips the slow vehicle   */ \
    /*      over: a slow spin averages that out, with more fin and a faster loop.     */ \
    /*      After burnout the spin is stopped. 0 = that part off (as before 3.42).    */ \
    X(249, FIN_BOOST_MAX,   "fin.boost_max_deg", 19.0f,    0.0f,   21.0f,   "deg",   'N') \
    X(250, FIN_BOOST_WN,    "fin.boost_wn",       5.0f,    0.0f,   10.0f,   "rad/s", 'N') \
    X(251, FIN_BOOST_SPIN,  "fin.boost_spin",     6.0f,  -10.0f,   10.0f,   "rad/s", 'N') \
    X(252, FIN_ASC_ROLL_MAX, "fin.ascent_roll_max_deg", 10.0f, 0.0f, 15.0f, "deg",   'N') \
    X(253, FIN_ASC_ROLL_GAIN, "fin.ascent_roll_gain", 6.0f, 0.0f,  15.0f,   "rad/s", 'N')

// ---- ids --------------------------------------------------------------
enum {
#define X(id, NAME, key, def, lo, hi, unit, owner) ARIADNA_P_##NAME = id,
    ARIADNA_PARAM_LIST(X)
#undef X
    ARIADNA_PARAM_ID_MAX = 254         // ids are 0 .. ARIADNA_PARAM_ID_MAX-1 (uint8_t on the link)
};

typedef struct {
    uint8_t     id;
    char        owner;
    const char *key;
    const char *unit;
    float       def, lo, hi;
} ariadna_param_info_t;

static const ariadna_param_info_t ARIADNA_PARAM_INFO[] = {
#define X(id, NAME, key, def, lo, hi, unit, owner) { id, owner, key, unit, def, lo, hi },
    ARIADNA_PARAM_LIST(X)
#undef X
};
#define ARIADNA_PARAM_COUNT \
    ((uint8_t)(sizeof(ARIADNA_PARAM_INFO) / sizeof(ARIADNA_PARAM_INFO[0])))

/** The table itself: indexed by id, unused ids stay 0. */
typedef struct {
    float v[ARIADNA_PARAM_ID_MAX];
} ariadna_params_t;

static inline const ariadna_param_info_t *ariadna_param_find(uint8_t id)
{
    for (uint8_t i = 0; i < ARIADNA_PARAM_COUNT; i++)
        if (ARIADNA_PARAM_INFO[i].id == id) return &ARIADNA_PARAM_INFO[i];
    return NULL;
}

static inline void ariadna_params_default(ariadna_params_t *p)
{
    for (uint8_t i = 0; i < ARIADNA_PARAM_ID_MAX; i++) p->v[i] = 0.0f;
    for (uint8_t i = 0; i < ARIADNA_PARAM_COUNT; i++)
        p->v[ARIADNA_PARAM_INFO[i].id] = ARIADNA_PARAM_INFO[i].def;
}

/** Does the table belong to the motor this firmware was built for? */
static inline bool ariadna_params_motor_ok(const ariadna_params_t *p, float i_total)
{
    const float d = p->v[ARIADNA_P_G_MOTOR_NS] - i_total;
    return d < 0.002f * i_total && d > -0.002f * i_total;
}

/** Is this one of the numbers that only make sense with one particular motor? */
static inline bool ariadna_param_is_motor(uint8_t id)
{
    return id == ARIADNA_P_G_MOTOR_NS || id == ARIADNA_P_G_MASS_PROP ||
           id == ARIADNA_P_G_THRUST_SCALE ||
           (id >= ARIADNA_P_G_WN_TVC && id <= ARIADNA_P_G_SCHED_TVC) ||
           (id >= ARIADNA_P_TBL_VZ0 && id <= ARIADNA_P_TBL_HMAX_31);
}

/**
 * The numbers that came with fw 3.42: the weighed 4.19 kg vehicle, +-19 deg of fin and
 * the clamp without gears. A table saved by an older firmware holds the old vehicle's,
 * and the old clamp_closed_us (1150) would drive the new clamp into its bracket: they
 * go back to the defaults once, when that table is read. Trims, signs, sensor
 * calibration and everything else stay.
 */
static inline bool ariadna_param_is_vehicle_v13(uint8_t id)
{
    return id == ARIADNA_P_G_MASS_GROSS || id == ARIADNA_P_G_CD_BODY ||
           id == ARIADNA_P_G_FIN_DCD_ZERO || id == ARIADNA_P_G_FIN_DCD_BRAKE ||
           id == ARIADNA_P_G_FIN_MAX || id == ARIADNA_P_G_H_IGN_BIAS || id == ARIADNA_P_G_IGN_DELAY_PAD ||
           id == ARIADNA_P_SRV_CLAMP_CLOSED || id == ARIADNA_P_SRV_CLAMP_OPEN;
}

/**
 * fw 3.43: closed is 2 deg per flap (DG_CLAMP_MIN 0.08), not 3.5 deg (0.22). A table saved
 * by fw 3.42 holds the pulse of the old position and the ignition band that belongs to the
 * old minimum thrust, so those go back to the defaults once.
 */
static inline bool ariadna_param_is_clamp_v14(uint8_t id)
{
    return id == ARIADNA_P_SRV_CLAMP_CLOSED ||
           (id >= ARIADNA_P_TBL_VZ0 && id <= ARIADNA_P_TBL_HMAX_31);
}

/**
 * fw 3.44: the clamp flaps are steel and their bracket titanium, so the vehicle is 3.876 kg
 * at the ignition (4.257 on the pad), with its own ignition band and altitude bias, and what swings on the
 * gimbal is computed from the CAD instead of guessed. A table saved by an older firmware
 * takes these from the defaults once.
 */
static inline bool ariadna_param_is_steel_v15(uint8_t id)
{
    return id == ARIADNA_P_G_MASS_GROSS || id == ARIADNA_P_G_H_IGN_BIAS ||
           (id >= ARIADNA_P_GIM_S_FULL && id <= ARIADNA_P_GIM_J_EMPTY) ||
           (id >= ARIADNA_P_TBL_VZ0 && id <= ARIADNA_P_TBL_HMAX_31);
}

/**
 * Layout 16: the fins are plugged into sockets S9..S12 and the legs into S13, which are
 * channels 15..12 and 11 (S9..S15 run backwards). A table saved by an older firmware with
 * the old default map (fins 9..12, legs 13) is moved; any other map is somebody's choice.
 */
static inline void ariadna_params_migrate_sockets_v16(ariadna_params_t *p)
{
    float *v = p->v;
    if (v[ARIADNA_P_SRV_CH_FIN1] != 9.0f || v[ARIADNA_P_SRV_CH_FIN2] != 10.0f ||
        v[ARIADNA_P_SRV_CH_FIN3] != 11.0f || v[ARIADNA_P_SRV_CH_FIN4] != 12.0f ||
        v[ARIADNA_P_SRV_CH_LEGS] != 13.0f) return;
    v[ARIADNA_P_SRV_CH_FIN1] = 15.0f;
    v[ARIADNA_P_SRV_CH_FIN2] = 14.0f;
    v[ARIADNA_P_SRV_CH_FIN3] = 13.0f;
    v[ARIADNA_P_SRV_CH_FIN4] = 12.0f;
    v[ARIADNA_P_SRV_CH_LEGS] = 11.0f;
}

/**
 * Set one parameter, clamped to its range. Returns 0 for an unknown id or
 * a value that is not a number: a NaN in the table would propagate through
 * every control law that reads it.
 */
static inline int ariadna_param_set(ariadna_params_t *p, uint8_t id, float value)
{
    const ariadna_param_info_t *info = ariadna_param_find(id);
    if (!info) return 0;
    if (!(value == value)) return 0;                   // NaN
    if (value < info->lo) value = info->lo;
    if (value > info->hi) value = info->hi;
    p->v[id] = value;
    return 1;
}

/** CRC-16/CCITT-FALSE over the first n_ids values (a stored image's own size). */
static inline uint16_t ariadna_params_crc_n(const float *v, size_t n_ids)
{
    const uint8_t *b = (const uint8_t *)v;
    uint16_t crc = 0xFFFF;
    for (size_t n = 0; n < n_ids * sizeof(float); n++) {
        crc ^= (uint16_t)b[n] << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

/** CRC-16/CCITT-FALSE over the table bytes: what the boards compare. */
static inline uint16_t ariadna_params_crc(const ariadna_params_t *p)
{
    const uint8_t *b = (const uint8_t *)p->v;
    uint16_t crc = 0xFFFF;
    for (size_t n = 0; n < sizeof(p->v); n++) {
        crc ^= (uint16_t)b[n] << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

#endif // ARIADNA_PARAMS_H
