// =====================================================================
//  Ariadna V2 — POSITION MCU
//
//  Target: Seeed XIAO RP2350, arduino-pico core (earlephilhower).
//  Needs:  Voltino TriSense library
//          https://github.com/Tomasraketak/Voltino_TriSense_Library
//
//  Role: state estimation and sensor fusion. This board turns an IMU, a
//  barometer, a magnetometer and a GPS into ONE navigation solution, and
//  ships it to the Master, which routes it to the Navigation MCU.
//
//  It makes no control decisions. Its entire product is
//  ariadna_nav_state_t, emitted the moment each estimator step finishes.
//
//  ---------------------------------------------------------------------
//  WHY THE ESTIMATOR LIVES HERE AND NOT ON THE NAVIGATION MCU
//  ---------------------------------------------------------------------
//  The guidance loop must never wait on a sensor. Barometer reads block on
//  I2C for hundreds of microseconds and GPS sentences arrive in bursts;
//  putting either in the same core as a 200 Hz control loop means the loop
//  time is set by the slowest sensor. Splitting them means the Navigation
//  MCU's worst case is bounded by its own arithmetic, which is bounded by
//  construction.
//
//  ---------------------------------------------------------------------
//  CORE ALLOCATION
//  ---------------------------------------------------------------------
//    core 0   ALL sensor I/O — TriSense fusion, barometer, UWB tag — plus the
//             estimator AND every outgoing packet. Every I2C and SPI
//             transaction in the vehicle's sensor stack happens on this
//             core, so there is no bus arbitration to get wrong, and the
//             DMA transmit ring has exactly one producer.
//    core 1   GPS parsing and receiving from the Master. Both are UARTs,
//             so this core touches no shared bus and can be as bursty as
//             NMEA wants to be.
//
//  The GPS fix crosses from core 1 to core 0 through a seqlock. Neither
//  core ever blocks on the other.
//
//  ---------------------------------------------------------------------
//  EVENT-DRIVEN, NOT TIMED
//  ---------------------------------------------------------------------
//  The navigation state is transmitted at the end of each estimator step,
//  not by a separate timer. Two things were wrong with a timer:
//
//    * it samples the estimator at an unrelated rate, so the state sits
//      in a buffer for anything from zero to a full transmit period
//      before it goes out — latency that varies packet to packet, which
//      is worse for a control loop than latency that is merely large;
//    * two free-running timers beat against each other, so the age of the
//      state the Navigation MCU sees wanders.
//
//  Emitting on completion removes both. The state on the wire is always
//  the state that was just computed.
//
//  The rate is therefore the estimator's rate: 240 Hz, feeding a 200 Hz
//  control loop. Deliberately faster than the consumer — at equal rates
//  two crystals drift and a tick occasionally finds no new frame.
//
//  ---------------------------------------------------------------------
//  WHAT IS NOT VERIFIED
//  ---------------------------------------------------------------------
//  Everything in this file. Unlike guidance.cpp there are no golden
//  vectors here. The two things that most need a bench before they need a
//  sky are in section 6 (the body-to-pad rotation, where a convention
//  mismatch silently mirrors every attitude) and section 7 (the filter
//  tuning). Section 11 self-tests what can be self-tested, which now
//  includes the horizontal channel, the innovation gate, the UWB
//  multilateration, and the agreement between the rotation matrix and
//  the quaternion.
//
//  ---------------------------------------------------------------------
//  THE ESTIMATOR IS A KALMAN FILTER, NOT A COMPLEMENTARY FILTER
//  ---------------------------------------------------------------------
//  Section 7 holds three 3-state Kalman filters, one per pad-ENU axis,
//  each estimating position, velocity and accelerometer bias. It replaced
//  a third-order complementary filter on the vertical channel plus dead
//  reckoning with a fixed-gain GPS velocity nudge on the horizontal.
//
//  The short version of why is that the old horizontal channel had no
//  position state at all, so the local x/y this board now ships could not
//  have been produced by it, and its fixed gains could not weight a GPS
//  fix by how good that fix actually was. The long version, including
//  what was kept, is at the top of section 7.
//
//  Section 6 changed with it: world-frame acceleration is now obtained by
//  rotating BODY-frame linear acceleration with this file's own matrix,
//  rather than by taking the fusion library's world frame and relabelling
//  its axes. That relabelling was mirrored in East/West. See the note
//  above the call.
// =====================================================================

#include "ariadna_link.h"
#include "ariadna_hil.h"
#include "ariadna_uart_dma.h"
#include "ariadna_kf.h"
#include "ariadna_uwb.h"
#include "ariadna_uwb_link.h"
#include "ariadna_params.h"
#include "ariadna_seq.h"          // ARIADNA_EV_LEGS: the lidar is on a leg
#include "ariadna_vib.h"          // fw 3.35: in-flight vibration spectrum (core 1)
// Named here, not only inside ariadna_rgb.h: the Arduino builder adds a
// library's include path only when it sees a real #include of it, so the
// header's __has_include probe on its own always reads "absent" and the
// LED silently compiled to nothing. ARDUINO is undefined in the host
// `make syntax` build, which has no libraries.
#ifdef ARDUINO
#include <Adafruit_NeoPixel.h>
#endif
#include "ariadna_rgb.h"

#include <Arduino.h>
#include "hardware/watchdog.h"
#include <SPI.h>
#include <Wire.h>
#include <TriSense.h>
#include <TFLuna.h>        // TFLuna_I2C >= 1.1.0: github.com/Tomasraketak/TF-Luna-I2C-Library

// ---------------------------------------------------------------------
//  WHERE THE ATTITUDE COMES FROM
//
//  1 = TriSenseINSLIB (https://github.com/Tomasraketak/TriSenseINSLIB):
//      INSLIB's 15-state error-state Kalman INS, with its two AHRS filters
//      as the fallback while there is no GNSS. This is the default, for
//      two reasons that both matter on this vehicle:
//
//        * NON-1G FLIGHT. A complementary filter levels itself against the
//          accelerometer on the assumption that it is measuring gravity.
//          In free fall it measures drag, during the burn it measures
//          thrust. A strapdown INS aided by GNSS velocity does not need
//          that assumption: attitude errors show up as velocity errors
//          under acceleration and are corrected from there.
//        * NO EULER ANGLES. The rotation is taken as a matrix and turned
//          into the pad frame by a fixed permutation, so there is no
//          singularity anywhere in the flight.
//
//      It also takes each GNSS fix with its measured age, so a receiver
//      that reports 50 ms late is compared against where the vehicle WAS.
//
//      LICENCE: INSLIB is AGPL-3.0, so firmware built with this switch on
//      is AGPL-3.0 as well. See the library's README.
//
//  0 = the Voltino TriSense library's own AdvancedTriFusion, as before.
//      Accelerometer and magnetometer corrections are switched OFF in
//      flight (pos.att_gyro_only), for the reason given above.
//
//  Either way the position and velocity on the wire come from the
//  estimator in section 7 (barometer, GPS, UWB, lidar). The attitude source
//  supplies the rotation, the body rates and the world-frame acceleration
//  that estimator integrates.
// ---------------------------------------------------------------------
// fw 3.35: IMU output rate 2 kHz instead of INSLIB's default 1 kHz.
//
//  * The vibration spectrum (section 7c) is asked for up to 500 Hz, and
//    500 Hz is the Nyquist frequency of a 1 kHz stream - unusable.
//  * The attitude filter gains as well: the gyro's power-on anti-alias
//    filter (585 Hz) sat ABOVE the 500 Hz Nyquist at 1 kHz, so airframe
//    vibration could fold down into the band INSLIB integrates. At 2 kHz
//    it is well below Nyquist. INSLIB now averages ~8 samples per 240 Hz
//    epoch instead of ~4; its dt comes from the sample count, so nothing
//    else changes.
//  * Cost: the FIFO read doubles to 32 kB/s, ~26 ms/s of 10 MHz SPI on
//    core 0 (~2.6 %, was ~1.3 %). The 128-packet FIFO holds 64 ms (was
//    128 ms), against a worst blocking I2C transaction of 10 ms.
//
// Check on the bench after flashing: the raw IMU line in the console must
// show imu_hz ~240 and imu_overflow must not grow. 0 = back to 1 kHz; the
// vibration spectrum then stops at 450 Hz and says so (LOWRATE). Only the
// INSLIB path sets the rate; with ARIADNA_USE_INSLIB 0 the IMU stays at the
// driver's 1 kHz.
#ifndef ARIADNA_IMU_ODR_2K
#  define ARIADNA_IMU_ODR_2K 1
#endif
//
// 2 kHz NEEDS Voltino_TriSense >= 1.7.1. Up to 1.7.0 autoCalibrateGyro()
// read one sample per 1 ms: at 2 kHz the FIFO overflowed for the whole
// calibration, an overflow can leave the FIFO being read mid-packet, and
// the "offset" came out as shifted bytes - seen on the bench as
// -157 / -143 / -157 deg/s on a still board, a 3-D model spinning in the
// GUI and a "Kalibrovat gyro" that changed nothing. 1.7.1 drains the FIFO
// during calibration and resynchronises it on a bad packet header. With an
// older library imu_lib_fifo_safe() below is false and the IMU stays at
// 1 kHz, where the old calibration paced correctly (as up to fw 3.34).

#ifndef ARIADNA_USE_INSLIB
#  define ARIADNA_USE_INSLIB 1
#endif
#if ARIADNA_USE_INSLIB
#include <TriSenseINS.h>
// One INSLIB epoch needs 6.8 kB of stack. arduino-pico splits its 8 kB in
// two as soon as setup1()/loop1() exist; this gives each core its own 8 kB.
bool core1_separate_stack = true;
#endif

#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "ariadna_imu_compat.h"   // imu_lib_fifo_safe(), imu_fifo_resyncs()
#include "ariadna_gps_link.h"     // keeping the GPS receiver talking

// =====================================================================
//  1. HARDWARE CONFIGURATION
//
//  Pin names are the XIAO silkscreen aliases (D0..D12) that the
//  arduino-pico board variant defines, matching the pinout spreadsheet
//  directly.
// =====================================================================

// ---- Voltino TriSense (ICM42688P over SPI, BMP580 + AK09918C over I2C) --
static const uint8_t PIN_TRISENSE_CS   = D3;
static const uint8_t PIN_SPI_SCK       = D8;
static const uint8_t PIN_SPI_MISO      = D9;
static const uint8_t PIN_SPI_MOSI      = D10;
static const uint8_t PIN_I2C_SDA       = D4;   // BMP580, AK09918C, TF Luna
static const uint8_t PIN_I2C_SCL       = D5;

// The RP2350 pins out I2C0 SDA on GPIO 0/4/8/... and I2C1 SDA on GPIO
// 2/6/10/..., so bit 1 of the SDA pin number picks the block. D4 is GPIO6:
// Wire1. Derived rather than written down, so it stays right if the
// harness moves.
#define SENSOR_I2C  ((((PIN_I2C_SDA) >> 1) & 1) ? Wire1 : Wire)

// The ICM42688P will take 12 MHz. 10 MHz leaves margin for the flight
// harness, which is not a bench jumper.
static const uint32_t TRISENSE_SPI_HZ  = 10000000;

// ---- UWB tag: an I2C slave on the sensor bus ---------------------------
//
// The DWM1000 is no longer on this board. The TriSense module drives SCK
// and MOSI itself whenever its IMU is not selected, so nothing else can
// share the IMU's SPI bus. The tag now runs on an anchor PCB flashed with
// ../Uwb_Tag and plugged into the I2CP uSup connector (PSDA/PSCL = D4/D5),
// at ARIADNA_UWB_I2C_ADDR. D0, D1 and D2 are free.

// ---- link to the Master ------------------------------------------------
// The spreadsheet labels D6/D7 "UART1". On the arduino-pico core Serial1
// is UART0 and Serial2 is UART1, and which instance reaches D6/D7 depends
// on the XIAO RP2350 variant's GPIO mapping. If this port stays silent on
// the bench, change this one line to Serial2 first.
#define MASTER_PORT   Serial1
static const uint8_t PIN_MASTER_TX     = D6;
static const uint8_t PIN_MASTER_RX     = D7;

// ---- LK76 GPS ----------------------------------------------------------
//
// D11 and D12 are on the underside of the XIAO and are not guaranteed to
// land on a hardware UART. Rather than depend on that, the GPS runs on a
// PIO state machine, which the RP2350 will happily put on ANY pin. This is
// one of the places the chip's architecture actually saves a design
// compromise instead of just being fast.
//
// If the module is silent, swap these two: the labels describe the RP2350
// end, so PIN_GPS_TX goes to the module's RX.
static const uint8_t PIN_GPS_TX        = D11;
static const uint8_t PIN_GPS_RX        = D12;
static const uint32_t GPS_BAUD         = 9600;   // LK76 factory default
// The rate gps_configure() moves the module to. 5 Hz of GGA + RMC is
// roughly 750 byte/s, which does not fit inside 9600 baud with any margin
// once the receiver adds a leading talker ID and a checksum to each
// sentence — so the baud rate has to come up before the fix rate can.
static const uint32_t GPS_FAST_BAUD    = 115200;

SerialPIO GpsPort(PIN_GPS_TX, PIN_GPS_RX, 256);

// ---- rates -------------------------------------------------------------
//
// The estimator rate is the nav_state transmit rate; see "Event-driven,
// not timed" above. ARIADNA_NAV_STATE_HZ is the single definition, shared
// with the link budget check in ../../test/link_test.cpp.
static const uint32_t ESTIMATOR_HZ = ARIADNA_NAV_STATE_HZ;   // 240 Hz

// Barometer sampling. NOT the estimator rate, and deliberately far below
// it.
//
// The SENSOR runs at its maximum, 240 Hz (see sensors_begin()), with its
// IIR averaging the light oversampling that rate allows; the estimator
// takes one of those samples every 20 ms.
//
// Fusing all 240 would buy nothing but bus time. The vertical filter
// believes the barometer below about 0.3 Hz and the accelerometer above
// it, so 50 Hz is already more than a hundred times oversampled for the
// job the barometer is doing — and BARO_SIGMA is the atmosphere, which is
// correlated over seconds and does not average down with more samples.
static const uint32_t BARO_HZ = 50;

// The barometer is far from the motor on Daidalos: trust it in the burn too.
// See the call to set_baro_trust() in loop().
static const bool BARO_TRUST_IN_BURN = true;

// Diagnostics only. printf promotes float to double by language rule and
// the RP2350 emulates double in software, so the promotion is confined
// here to keep -Wdouble-promotion meaningful in the estimator.
#define POS_PRINT(...)                                            \
    do {                                                          \
        _Pragma("GCC diagnostic push")                            \
        _Pragma("GCC diagnostic ignored \"-Wdouble-promotion\"")  \
        if (Serial && Serial.availableForWrite() > 120)           \
            Serial.printf(__VA_ARGS__);                           \
        _Pragma("GCC diagnostic pop")                             \
    } while (0)

// =====================================================================
//  2. SENSORS
// =====================================================================
TriSense          sensor;
AdvancedTriFusion fusion(&sensor.imu, &sensor.mag);

// ---- per-board sensor calibration (CALIBRATION_MANUAL.md, chapter 3) ----
// Since fw 3.25 these are PARAMETERS (imu.acc_*, imu.mag_*), measured in
// the diagnostic GUI's "Kalibrace" tab, saved in the Master's flash and
// applied by imu_cal_apply() whenever they change. The arrays below are
// what is in force; identity = uncalibrated. All in the SENSOR's own axes.
//   accelerometer: accel_out = (raw - ACC_OFFSET) * ACC_SCALE   [g]
//   magnetometer:  mag_out   = MAG_SOFT_IRON * (raw - MAG_HARD_IRON) [uT]
// The gyro is calibrated at every boot (vehicle still) and again by the GUI's
// "Kalibrovat gyro" button, which then saves the result as imu.gyr_off_*
// (fw 3.27). The saved offset is a FALLBACK only: see gyro_saved_check().
static float       ACC_OFFSET[3]       = { 0.0f, 0.0f, 0.0f };
static float       ACC_SCALE[3]        = { 1.0f, 1.0f, 1.0f };
static float       MAG_HARD_IRON[3]    = { 0.0f, 0.0f, 0.0f };
static float       MAG_SOFT_IRON[3][3] = { { 1.0f, 0.0f, 0.0f },
                                           { 0.0f, 1.0f, 0.0f },
                                           { 0.0f, 0.0f, 1.0f } };
// Magnetic declination of the launch site [deg, east +]. INSLIB replaces it
// with the World Magnetic Model at the first GPS fix.
static const float MAG_DECLINATION_DEG = 5.6f;
#if ARIADNA_USE_INSLIB
TriSenseINS       ins(sensor);
#endif

// The parameter table, streamed by the Master on the ground. Written by
// core 1 (the link), read by core 0; every entry is one aligned float.
static ariadna_params_t s_params;
static const uint32_t   IMU_STALL_MS = 100;    // no INS epoch for this long = the IMU is dead
static uint8_t          s_param_seen[(ARIADNA_PARAM_ID_MAX + 7) / 8];
static volatile uint8_t s_params_seen_n = 0;
#define PRM(NAME)       (s_params.v[ARIADNA_P_##NAME])

static uint16_t s_sensor_ok  = 0;      // ARIADNA_SENS_* bits
static uint8_t  s_cal_state  = 0;
static bool     s_post_pass  = false;

// =====================================================================
//  3. RANGE AND UWB SENSORS
//
//  Two landing-phase sensors live here. Below about ten metres the
//  barometer is being disturbed by the vehicle's own plume and GPS is
//  worth very little, which is exactly where a lidar and a UWB
//  constellation are worth a great deal.
//
//    TF Luna lidar   IMPLEMENTED. Slant range to the ground, turned into
//                    height with the tilt and fused into the vertical
//                    channel below ~7 m; see the class.
//    DWM1000 UWB     IMPLEMENTED. A separate tag board ranges to four
//                    surveyed ground anchors and hands the ranges over
//                    I2C; this board multilaterates a position in the
//                    pad frame, which the estimator fuses alongside GPS.
// =====================================================================

// ---------------------------------------------------------------------
//  Is UWB flown at all?
//
//  The ranging library now lives on the tag board, so this board needs
//  nothing extra to build. ARIADNA_UWB_ENABLED 0 still rules UWB out
//  deliberately: the tag is never addressed and the board flies exactly
//  as it did before UWB existed — GPS, barometer, IMU.
// ---------------------------------------------------------------------
#ifndef ARIADNA_UWB_ENABLED
#  define ARIADNA_UWB_ENABLED 1
#endif

/** One range measurement, from whichever sensor produced it. */
struct RangeFix {
    float    range_m;      // metres
    float    sigma_m;      // 1-sigma uncertainty, drives the blend weight
    uint32_t t_ms;
    bool     valid;
};

/**
 * TF Luna lidar, I2C, on the sensor bus with the barometer, the
 * magnetometer and the UWB tag.
 *
 * Driven through https://github.com/Tomasraketak/TF-Luna-I2C-Library
 * (TFLuna_I2C >= 1.1.0, Arduino library manager / ZIP). Since 1.1.0 the
 * library takes the bus as a TwoWire&, so it runs on this board's sensor
 * bus (Wire1 on D4/D5) without touching its pins or its 400 kHz clock:
 * begin(TwoWire&) only calls wire.begin(), which arduino-pico ignores on a
 * bus that is already running. 1.1.0 also has the frame-rate register at
 * 0x26/0x27 (1.0.0 wrote 0x03 and had no effect), and begin() checks the
 * "LUNA" signature, so another device answering at 0x10 is not taken for
 * a lidar.
 *
 * What this wrapper adds on top of the library:
 *
 *   * FRESH-FRAME DETECTION from the sensor's timestamp (getTimestamp()).
 *     The TF-Luna answers every read with its LAST frame; re-fusing one
 *     range as new evidence would make the filter over-confident, the
 *     same mistake the barometer's baro_fresh flag exists to prevent.
 *     poll() returns true only on a new frame.
 *   * FRAME RATE 250 Hz at start-up (not saved to the sensor's flash), so
 *     the frame read at each 20 ms poll is at most 4 ms old.
 *   * The vehicle's own gates: plausible range, and a failure counter that
 *     probes a dead sensor once a second instead of fifty times.
 *
 * WHAT IT IS FOR. Near the ground the lidar sees the ground directly, and
 * the guidance drops its altitude margin the moment it does
 * (ARIADNA_NAV_LIDAR_OK).
 */
class LidarTFLuna {
public:
    static const uint16_t FPS = 250;

    bool begin(TwoWire &wire, uint8_t i2c_addr = TFLUNA_DEFAULT_ADDRESS)
    {
        _luna = TFLuna(i2c_addr);
        _fails = 0;
        _have_tick = false;
        _ok = _luna.begin(wire);                 // signature check
        if (_ok) _fps_set = configure();
        return _ok;
    }

    /** One read, ~0.3 ms at 400 kHz. Returns true only on a NEW frame. */
    bool poll(uint32_t now_ms)
    {
        // An absent or dead sensor is probed once a second, not fifty times.
        if (_fails >= 10 && (uint32_t)(now_ms - _last_try_ms) < 1000u) return false;
        _last_try_ms = now_ms;

        const uint16_t prev_tick = _luna.getTimestamp();
        const bool had_tick = _have_tick;
        if (!_luna.read()) { fail(); return false; }
        if (!_ok) _fps_set = configure();        // came back: set it up again
        _fails = 0;
        _ok    = true;
        _have_tick = true;

        // The same timestamp means the same frame: nothing new to fuse.
        // (A sensor whose clock stopped looks exactly like this too, and
        // is correctly treated as giving no information.)
        if (had_tick && _luna.getTimestamp() == prev_tick) {
            if (++_stale >= 25) _fix.valid = false;   // ~0.5 s of nothing
            return false;
        }
        _stale = 0;

        // TF Luna v1.1.0: 0.2..8 m; isValid() = strength >= TFLUNA_MIN_SIGNAL (100)
        // and strength != TFLUNA_SIGNAL_SATURATED (0xFFFF). Low-quality or
        // saturated readings set _fix.valid = false and are never fused.
        const uint16_t d = _luna.getDistance();
        _last_strength = _luna.getSignalStrength();
        const bool good = d >= 20 && d <= 800 && _luna.isValid();
        _fix.range_m = (float)d * 0.01f;
        // 2 cm repeatability near, about 1 % of range far, and a floor that
        // also covers grass and the pad not being a mirror.
        _fix.sigma_m = 0.05f + 0.01f * _fix.range_m;
        _fix.t_ms    = now_ms;
        _fix.valid   = good;
        return true;
    }

    const RangeFix &fix(void) const { return _fix; }
    bool     healthy(void)    const { return _ok && _fails < 10; }
    bool     quality_ok(void) const { return healthy() && _fix.valid; }
    bool     saturated(void)  const { return healthy() && _last_strength == TFLUNA_SIGNAL_SATURATED; }
    uint16_t strength(void)         { return _luna.getSignalStrength(); }
    float    range_m(void)          { return (float)_luna.getDistance() * 0.01f; }
    float    temp_c(void)           { return _luna.getTemperature(); }
    bool     fps_set(void)    const { return _fps_set; }

private:
    bool configure(void)
    {
        // Continuous mode and measuring, whatever a previous bench session
        // left in the sensor's RAM; then the frame rate, read back.
        (void)_luna.setTriggerMode(false);
        (void)_luna.enable();
        return _luna.setFrameRate(FPS) && _luna.getFrameRate() == FPS;
    }

    void fail(void)
    {
        if (_fails < 255) _fails++;
        if (_fails >= 10) _ok = false;
        _fix.valid = false;
        _last_strength = 0;
    }

    TFLuna   _luna;
    bool     _ok   = false;
    bool     _fps_set = false;
    bool     _have_tick = false;
    uint8_t  _fails = 0;
    uint8_t  _stale = 0;
    uint16_t _last_strength = 0;
    uint32_t _last_try_ms = 0;
    RangeFix _fix  = { 0.0f, 0.0f, 0, false };
};

// =====================================================================
//  THE UWB CONSTELLATION
//
//  Four DWM1000 anchors stand on the ground around the pad; this board
//  carries the tag. Each anchor answers a two-way ranging exchange, the
//  tag gets four distances, and ariadna_uwb.h turns those into a
//  position with an honest per-axis sigma which the Kalman filter treats
//  exactly like a GPS fix — only about twenty times more accurate.
//
//  ---------------------------------------------------------------------
//  WHY THIS IS WORTH THE TROUBLE
//  ---------------------------------------------------------------------
//  The vehicle is trying to land ON the pad, and the landing burn is
//  flown from an estimate of where it is relative to that pad. GPS gives
//  that to about 2.5 m in good conditions. Two and a half metres is the
//  difference between landing on the pad and landing next to it, and no
//  amount of guidance authority recovers a position error the estimator
//  does not know it has. UWB two-way ranging gives 10-30 cm. That is the
//  whole argument.
//
//  ---------------------------------------------------------------------
//  SURVEYING THE ANCHORS — READ THIS BEFORE FLYING
//  ---------------------------------------------------------------------
//  The anchor coordinates below are in the PAD FRAME: metres East, metres
//  North, metres up, measured from the point the vehicle lifts off from,
//  which is the same origin the estimator's px/py/pz use.
//
//  These numbers are an INPUT, not an output. The solver has no way to
//  discover that an anchor was moved two metres from where the table says
//  it is; it will simply produce a position that is confidently wrong by
//  about that much, and the filter will believe it in preference to the
//  GPS, because the sigma it comes with is small. Measure the square with
//  a tape, write the numbers here, and re-flash. The post-fit residual
//  reported in the status packet is the check on that work: a survey
//  error shows up as a residual that will not go below a few tens of
//  centimetres no matter how good the radio conditions are.
//
//  Height matters least and is easiest to get wrong. All four anchors
//  sitting on flat ground at the pad's own level means z = 0 for all of
//  them, and that is the default below. If the ground slopes, measure it.
//
//  ---------------------------------------------------------------------
//  THE SHORT ADDRESS, AND THE ONE ARGUMENT THAT MUST NOT BE DEFAULTED
//  ---------------------------------------------------------------------
//  The tag identifies which anchor a range came from by the anchor's
//  16-bit short address. In the arduino-dw1000 library that address is
//  RANDOMISED at startup unless startAsAnchor() is passed `false` as its
//  third argument — a default that is fine for a demo and fatal here,
//  because a random address matches no row in this table and every range
//  is discarded.
//
//  With `false`, the short address is the FIRST TWO BYTES of the anchor's
//  EUI, little-endian. So an anchor whose EUI begins "01:00:" answers to
//  0x0001. That is the convention the anchor sketch in ../Uwb_Anchor uses
//  and it is why the addresses below are 0x0001 to 0x0004.
// =====================================================================

/**
 * A range older than this is dropped rather than extrapolated.
 *
 * 200 ms lets an anchor miss one exchange at 10 Hz and still count,
 * which is what keeps a marginal link contributing instead of flapping
 * in and out of the solution.
 *
 * It is not longer because the ranges inside a set are NOT simultaneous,
 * and the difference is corrected by a velocity extrapolation — see
 * ariadna_uwb_derotate(). That correction is first order, so what it
 * leaves behind grows as the SQUARE of the age: at 4 g, 200 ms leaves
 * 0.8 m and 400 ms would leave 3.2 m. The residual gate would then start
 * throwing away good fixes at exactly the accelerations the landing burn
 * produces.
 *
 * Must stay at or below ariadna_uwb_cfg_t::max_age_s, which screens on
 * the same quantity inside the solver.
 */
static const uint32_t UWB_RANGE_MAX_AGE_MS = 200;

/** Rate the multilateration itself runs at. Ranges arrive far slower. */
static const uint32_t UWB_SOLVE_HZ = 25;

/**
 * Surveyed anchor positions, pad-ENU metres. THE DEFAULT IS A 40 m
 * SQUARE CENTRED ON THE PAD — replace it with your tape measure.
 *
 * A square is close to the best geometry available on flat ground: the
 * two horizontal axes are equally well observed and the solution is
 * insensitive to any one anchor. A line is the worst, and three anchors
 * in a rough line is a common accident when the fourth is placed in a
 * hurry. Spread them.
 */
static ariadna_uwb_anchor_t s_uwb_anchors[ARIADNA_UWB_MAX_ANCHORS] = {
    // addr,  enabled, pad,   x,      y,     z
    { 0x0001, 1, 0, -20.0f, -20.0f, 0.0f },
    { 0x0002, 1, 0,  20.0f, -20.0f, 0.0f },
    { 0x0003, 1, 0,  20.0f,  20.0f, 0.0f },
    { 0x0004, 1, 0, -20.0f,  20.0f, 0.0f },
    { 0x0000, 0, 0,   0.0f,   0.0f, 0.0f },
    { 0x0000, 0, 0,   0.0f,   0.0f, 0.0f },
    { 0x0000, 0, 0,   0.0f,   0.0f, 0.0f },
    { 0x0000, 0, 0,   0.0f,   0.0f, 0.0f },
};
static const uint8_t UWB_ANCHOR_COUNT = 4;

/**
 * Height of the UWB TAG ANTENNA above the pad ground level (the level the
 * anchors' z is measured from) while the vehicle STANDS ON THE PAD, metres.
 * Measure it with the rocket on the rampa, before the anchor survey
 * (CALIBRATION_MANUAL.md 5.1). It ties the UWB height to the barometer's
 * zero, which is captured with the vehicle in that same spot; 0 assumes
 * the tag at ground level and makes the barometer trim learn the tag's
 * height as an error (yellow 3x blink on the Position LED when it is
 * more than 1.5 m).
 */
static const float UWB_TAG_PAD_H_M = 0.0f;

/**
 * Client for the UWB tag board.
 *
 * The DWM1000 and its ranging stack run on a separate XIAO (../Uwb_Tag)
 * that answers on the sensor I2C bus at ARIADNA_UWB_I2C_ADDR with the
 * latest range to every anchor it hears, each with its age. This class
 * reads that frame, decides which ranges are new, and from there on is
 * the same driver it always was: per-anchor slots, the jump test, the
 * sigma model, the snapshot for the solver. Everything that judges a
 * range stays on this board, next to the anchor table and the speed
 * estimate it needs.
 *
 * ---------------------------------------------------------------------
 * ROBUSTNESS IS THE WHOLE DESIGN, NOT A FEATURE OF IT
 * ---------------------------------------------------------------------
 * This is the only sensor in the vehicle whose availability depends on
 * hardware that is not bolted to the vehicle. Anchors run off their own
 * batteries, sit in the grass, and are line-of-sight devices pointed at
 * something that is about to light a rocket motor between them. Assume
 * they will fail, individually and together, at the worst moment — and
 * now the tag board and its cable can fail too.
 *
 * So every layer here is written to degrade rather than break:
 *
 *   * Each anchor has its OWN slot with its own timestamp. One that stops
 *     answering ages out of the observation set on its own; nothing
 *     needs to detect it, and the other three carry on unchanged.
 *   * A range that is not finite, is negative, or jumps further than the
 *     vehicle could have moved is dropped at the slot, before it can
 *     reach the solver.
 *   * A frame that is short, fails its CRC or comes from a different
 *     protocol version is discarded whole. A tag that is unplugged,
 *     unpowered or rebooting is a NACK, which costs tens of
 *     microseconds; every slot then ages out and the solver is simply
 *     not run.
 *   * Nothing here allocates. The one blocking call is the frame read,
 *     about 1.7 ms at 400 kHz, bounded by the Wire timeout set in
 *     sensors_begin().
 *
 * ---------------------------------------------------------------------
 * SHARING THE SENSOR BUS
 * ---------------------------------------------------------------------
 * The tag sits on the same I2C wires as the BMP580 and the AK09918C, all
 * of them driven from CORE 0 ONLY, which is what makes the bus safe
 * without a lock. If you ever move a reader of any of them to core 1,
 * you must add one.
 */
class UwbTag {
public:
    /**
     * Remember the bus and try the tag once, so the POST can report it.
     * A tag that comes up later — it boots its radio for a few hundred
     * milliseconds — is picked up by poll(); nothing here is final.
     */
    bool begin(TwoWire &wire)
    {
        _wire = &wire;
        _fresh = 0;
        _gen = 0;
        _last_good_ms = 0;
        _flags = 0;
        _fast_selected = false;
        _last_sel_ms = 0;
        for (uint8_t i = 0; i < ARIADNA_UWB_MAX_ANCHORS; i++) slot_clear(i);
        for (uint8_t i = 0; i < ARIADNA_UWB_LINK_SLOTS; i++) {
            _seen_addr[i] = 0;
            _seen_count[i] = 0;
        }
#if ARIADNA_UWB_ENABLED
        select_fast_mode();
        read_frame();
#endif
        return present();
    }

    /**
     * Read the tag's frame and take in every range that is new since the
     * last read. Call it right before the solve, so the solver sees the
     * freshest ranges there are.
     */
    void poll(void)
    {
#if ARIADNA_UWB_ENABLED
        read_frame();
#endif
    }

    /**
     * Build the observation set for the solver.
     *
     * Returns how many anchors are fresh. Every slot is written, so the
     * caller never reads a stale observation for an anchor that has gone
     * quiet — the `valid` flag is cleared explicitly rather than left
     * over from last time.
     */
    uint8_t snapshot(ariadna_uwb_obs_t *obs, uint32_t now_ms) const
    {
        uint8_t n = 0;
        for (uint8_t i = 0; i < ARIADNA_UWB_MAX_ANCHORS; i++) {
            obs[i].range_m = 0.0f;
            obs[i].sigma_m = 0.0f;
            obs[i].age_s   = 0.0f;
            obs[i].valid   = 0;
            obs[i]._pad[0] = obs[i]._pad[1] = obs[i]._pad[2] = 0;

            const Slot &s = _slot[i];
            if (!s.have) continue;
            const uint32_t age_ms = (uint32_t)(now_ms - s.t_ms);
            if (age_ms > UWB_RANGE_MAX_AGE_MS) continue;

            obs[i].range_m = s.range_m;
            obs[i].sigma_m = s.sigma_m;
            // THE AGE IS THE POINT, not bookkeeping. The anchors answer
            // one at a time, so these ranges were taken from several
            // different places, and at 20 m/s those places are metres
            // apart. ariadna_uwb_derotate() uses this to bring them all
            // to one epoch before the solve.
            obs[i].age_s   = (float)age_ms * 1e-3f;
            obs[i].valid   = 1;
            n++;
        }
        return n;
    }

    /**
     * Tell the driver roughly how fast the vehicle is going.
     *
     * Used only by the jump test in accept(). Written and read on core 0
     * at the solve rate, so there is nothing to synchronise.
     */
    void set_speed_hint(float mps)
    {
        _speed_hint = (mps == mps && mps > 0.0f && mps < 200.0f) ? mps : 0.0f;
    }

    /** The tag answered a good frame within the last second and its
     *  radio is up. */
    bool present(void) const
    {
        return _last_good_ms != 0 &&
               (uint32_t)(millis() - _last_good_ms) < UWB_LINK_TIMEOUT_MS &&
               (_flags & ARIADNA_UWB_LF_RADIO_UP);
    }
    bool     healthy(void)     const { return present() && _fresh > 0; }
    uint32_t generation(void)  const { return _gen; }
    uint8_t  fresh(void)       const { return _fresh; }
    uint32_t rejected(void)    const { return _rejected; }
    uint32_t link_errors(void) const { return _link_errors; }

    /** Fill the 2 Hz per-anchor diagnostic packet for Master -> GUI. */
    void fill_diag(ariadna_uwb_diag_t *d, uint32_t now_ms, uint8_t used_mask) const
    {
        memset(d, 0, sizeof(*d));
        d->t_ms        = now_ms;
        d->link_errors = (uint16_t)(_link_errors > 65535u ? 65535u : _link_errors);
        d->rejected    = (uint16_t)(_rejected > 65535u ? 65535u : _rejected);
        d->tag_flags   = _flags;
        d->tag_present = present() ? 1u : 0u;
        const uint8_t na = UWB_ANCHOR_COUNT < 4u ? UWB_ANCHOR_COUNT : 4u;
        d->n_anchors   = na;
        for (uint8_t i = 0; i < 4u; i++) {
            ariadna_uwb_anchor_diag_t &a = d->anchor[i];
            if (i >= na) {
                a.range_cm = ARIADNA_UWB_RANGE_NONE;
                a.age_ms   = 0xFFFFu;
                continue;
            }
            a.addr = s_uwb_anchors[i].addr;
            const Slot &s = _slot[i];
            if (s.last_ms != 0) {
                const uint32_t age = (uint32_t)(now_ms - s.last_ms);
                a.age_ms   = (uint16_t)(age > 65534u ? 65534u : age);
                a.range_cm = ariadna_uwb_link_cm(s.last_range);
                a.rxp_dbm  = s.rxp_dbm;
                uint8_t fl = 0;
                if (s.have && (uint32_t)(now_ms - s.t_ms) <= UWB_RANGE_MAX_AGE_MS)
                    fl |= ARIADNA_UWBA_FRESH;
                if (used_mask & (uint8_t)(1u << i))
                    fl |= ARIADNA_UWBA_USED;
                if (s.rxp_dbm < -85)      fl |= (ARIADNA_UWBA_WEAK | ARIADNA_UWBA_VWEAK);
                else if (s.rxp_dbm < -80) fl |= ARIADNA_UWBA_WEAK;
                a.flags = fl;
            } else {
                a.range_cm = ARIADNA_UWB_RANGE_NONE;
                a.age_ms   = 0xFFFFu;
                a.rxp_dbm  = 0;
                a.flags    = 0;
            }
        }
    }

    /** Age out slots. Called once per solve, so `fresh` is never stale. */
    void age(uint32_t now_ms)
    {
        uint8_t n = 0;
        for (uint8_t i = 0; i < ARIADNA_UWB_MAX_ANCHORS; i++) {
            if (!_slot[i].have) continue;
            if ((uint32_t)(now_ms - _slot[i].t_ms) > UWB_RANGE_MAX_AGE_MS) {
                _slot[i].have = false;      // keep last_range: a returning
                continue;                   // anchor is not a new one
            }
            n++;
        }
        _fresh = n;
    }

private:
    // No good frame for this long and the tag counts as gone.
    static const uint32_t UWB_LINK_TIMEOUT_MS = 1000;

    // Ranging sigma. NOT the DWM1000 datasheet figure, which is about
    // 10 cm in a laboratory. This is what a range is worth on a launch
    // site with a metal airframe rotating between the antennas, and it is
    // deliberately pessimistic: the cost of an over-large sigma is that
    // the filter converges a little more slowly, while the cost of an
    // over-small one is that it believes a reflection.
    static constexpr float UWB_SIGMA_BASE_M = 0.25f;
    // Ranging error grows with distance as the link margin falls.
    static constexpr float UWB_SIGMA_PER_M  = 0.004f;

    // Jump test. A range that disagrees with the previous one from the
    // SAME anchor by more than the vehicle could possibly have moved in
    // between is a decode error or a reflection, not motion.
    //
    // THE THRESHOLD HAS TO SCALE WITH SPEED AND WITH THE GAP. A fixed
    // 15 m is a sound test on a bench and a broken one on a rocket: at
    // 50 m/s the range to an anchor legitimately changes by 5 m between
    // consecutive exchanges and by 25 m across a 500 ms gap. A fixed
    // threshold would start rejecting the fastest part of the descent —
    // that is, it would look most like a fault exactly when the data is
    // most real.
    //
    // So the allowance is a floor for ranging noise plus what the
    // vehicle could have covered: its own estimated speed, with wide
    // margin for that estimate being wrong.
    static constexpr float UWB_JUMP_BASE_M    = 3.0f;    // noise floor
    static constexpr float UWB_JUMP_MARGIN_MS = 25.0f;   // m/s of headroom

    struct Slot {
        float    range_m;
        float    sigma_m;
        float    last_range;     // survives a dropout, for the jump test
        uint32_t t_ms;
        uint32_t last_ms;
        int8_t   rxp_dbm;
        bool     have;
    };

    void slot_clear(uint8_t i)
    {
        _slot[i].range_m    = 0.0f;
        _slot[i].sigma_m    = 0.0f;
        _slot[i].last_range = 0.0f;
        _slot[i].t_ms       = 0;
        _slot[i].last_ms    = 0;
        _slot[i].rxp_dbm    = 0;
        _slot[i].have       = false;
    }

    /** Switch the tag into 34-byte fast frame mode (0.79 ms at 400 kHz). */
    bool select_fast_mode(void)
    {
        if (!_wire) return false;
        _wire->beginTransmission((uint8_t)ARIADNA_UWB_I2C_ADDR);
        _wire->write((uint8_t)ARIADNA_UWB_REG_FAST);
        _fast_selected = (_wire->endTransmission() == 0);
        _last_sel_ms = millis();
        return _fast_selected;
    }

    /**
     * One read of the tag's compact 34-byte fast frame (~0.79 ms at 400 kHz).
     * A range is new when its tag slot shows a different anchor or a
     * different count than the last read did; the same range read twice is
     * fed in once.
     *
     * The range's time is THIS board's clock at the end of the read,
     * minus the age the tag reported. The two boards share no clock, and
     * this is the only place the difference matters.
     */
    void read_frame(void)
    {
        if (!_wire) return;
        const uint32_t now = millis();
        if (!_fast_selected && (_last_sel_ms == 0 || (uint32_t)(now - _last_sel_ms) >= 1000u)) {
            select_fast_mode();
        }

        uint8_t buf[ARIADNA_UWB_FAST_FRAME_SIZE];
        const size_t want = sizeof(buf);
        const size_t got  = _wire->requestFrom((uint8_t)ARIADNA_UWB_I2C_ADDR, want);
        size_t n = 0;
        while (_wire->available()) {
            const int c = _wire->read();
            if (n < want) buf[n++] = (uint8_t)c;
        }
        const uint32_t t_done = millis();

        ariadna_uwb_link_frame_t f;
        const int rc = (got == want && n == want)
                           ? ariadna_uwb_fast_decode(buf, n, &f)
                           : ARIADNA_UWB_LINK_E_SHORT;
        if (rc != ARIADNA_UWB_LINK_OK) {
            // If the tag power-cycled, it boots back in full-frame mode (0xA7);
            // re-selecting fast mode recovers on the very next poll.
            if (got == want && buf[0] == ARIADNA_UWB_LINK_MAGIC) {
                select_fast_mode();
            } else if (got == 0) {
                _fast_selected = false;
            }
            // Nobody there is a NACK and got == 0. Counted only once the
            // tag has been seen, so an absent tag does not read as a
            // stream of errors.
            if (_last_good_ms != 0 || got != 0) _link_errors++;
            return;
        }
        _fast_selected = true;
        _last_good_ms = t_done ? t_done : 1;
        _flags = f.flags;

        for (uint8_t i = 0; i < ARIADNA_UWB_FAST_SLOTS; i++) {
            const ariadna_uwb_link_slot_t &s = f.slot[i];
            if (!s.valid) { _seen_addr[i] = 0; continue; }
            if (s.addr == _seen_addr[i] && s.count == _seen_count[i]) continue;
            _seen_addr[i]  = s.addr;
            _seen_count[i] = s.count;
            accept(s.addr, s.range_m, (float)s.rxp_dbm, t_done - s.age_ms);
        }
    }

    /**
     * Accept one range into an anchor's slot.
     *
     * This is where a bad measurement is stopped. Everything downstream
     * — the solver, the innovation gate, the filter — is cheaper and more
     * honest if nonsense never gets past here.
     */
    void accept(uint16_t addr, float range_m, float rx_power_dbm, uint32_t t_ms)
    {
        const int slot = ariadna_uwb_find(s_uwb_anchors, UWB_ANCHOR_COUNT, addr);
        if (slot < 0) { _rejected++; return; }     // not one of ours

        if (!(range_m == range_m)) { _rejected++; return; }          // NaN
        if (!(range_m > 0.05f && range_m < 300.0f)) { _rejected++; return; }

        Slot &s = _slot[slot];

        // Jump test, but only against a RECENT previous range. After a
        // dropout the vehicle really may be somewhere else, and refusing
        // to re-acquire an anchor that went quiet for a second would turn
        // a momentary outage into a permanent one.
        const float gap_s = (s.last_ms != 0)
                                ? (float)(uint32_t)(t_ms - s.last_ms) * 1e-3f
                                : 0.0f;
        const float allowed = UWB_JUMP_BASE_M +
                              (_speed_hint + UWB_JUMP_MARGIN_MS) * gap_s;

        if (s.last_ms != 0 && (uint32_t)(t_ms - s.last_ms) < 500u &&
            fabsf(range_m - s.last_range) > allowed) {
            _rejected++;
            s.last_range = range_m;    // but remember it: two agreeing
            s.last_ms    = t_ms;       // outliers are a real move
            return;
        }

        float sigma = UWB_SIGMA_BASE_M + UWB_SIGMA_PER_M * range_m;
        // A weak signal is a long or an obstructed path, and both make
        // the range read long. Widen the sigma rather than guess a
        // correction: the solver weights by it and the residual test
        // catches what is left.
        if (rx_power_dbm < -85.0f) sigma *= 2.0f;
        else if (rx_power_dbm < -80.0f) sigma *= 1.4f;

        s.range_m    = range_m;
        s.sigma_m    = sigma;
        s.t_ms       = t_ms;
        s.last_range = range_m;
        s.last_ms    = t_ms;
        s.rxp_dbm    = (int8_t)(rx_power_dbm < -128.0f ? -128.0f
                                : (rx_power_dbm > 127.0f ? 127.0f : rx_power_dbm));
        s.have       = true;
        _gen++;
    }

    TwoWire *_wire = nullptr;
    uint8_t  _flags = 0;
    uint8_t  _fresh = 0;
    bool     _fast_selected = false;
    uint32_t _last_sel_ms = 0;
    uint32_t _gen = 0;
    uint32_t _rejected = 0;
    uint32_t _link_errors = 0;
    uint32_t _last_good_ms = 0;
    float    _speed_hint = 0.0f;
    Slot     _slot[ARIADNA_UWB_MAX_ANCHORS];
    uint16_t _seen_addr[ARIADNA_UWB_LINK_SLOTS];
    uint8_t  _seen_count[ARIADNA_UWB_LINK_SLOTS];
};

static LidarTFLuna s_lidar;
// The TF-Luna's range is 0.2..8 m; a reading this close to the top is the
// sensor saturating on "no ground in range", not a measurement.
static const float LIDAR_CEILING_M = 7.8f;
static bool        s_lidar_leg_out = false;   // for the status packet
static UwbTag      s_uwb;

// The solver's limits, filled in at setup(). Held at file scope so the
// self test can check them against the anchor geometry.
static ariadna_uwb_cfg_t s_uwb_cfg;

// The most recent solve, kept for the status packet and the console.
static ariadna_uwb_fix_t s_uwb_fix;

// =====================================================================
//  4. GPS — LK76 NMEA parser
//
//  Field-splitting in place on a fixed buffer. No String, no malloc, no
//  unbounded loop: this runs on core 1 next to the link and must not
//  produce latency spikes.
//
//  Every valid checksummed NMEA sentence updates rx_ms/sentences so the
//  system can tell "GPS module connected, no fix yet" from "GPS silent /
//  disconnected". GGA carries fix quality, satellite count, HDOP and MSL
//  altitude; RMC carries position, ground speed and course.
// =====================================================================
struct GpsFix {
    int32_t  lat_1e7;
    int32_t  lon_1e7;
    float    alt_msl;      // m
    float    vel_e;        // m/s, East
    float    vel_n;        // m/s, North
    uint32_t utc_ms;       // UTC ms since midnight (0..86399999)
    uint32_t utc_t_ms;     // local millis() when utc_ms was parsed
    uint16_t utc_date;     // DD*100 + MM from RMC (0 if unknown)
    uint8_t  utc_valid;    // 1 if utc_ms is valid
    uint8_t  sats;
    uint8_t  fix;          // 0 none, 2 2D, 3 3D
    uint8_t  hdop_x10;
    uint32_t t_ms;         // local millis() at last valid fix parse
    uint32_t rx_ms;        // local millis() at last valid NMEA sentence (any type, 0 = never)
    uint32_t fix_ms;       // local millis() at last valid 2D/3D fix (0 = never)
    uint16_t sentences;    // valid NMEA sentences parsed (wrapping)
    bool     valid;
};

class NmeaParser {
public:
    void begin(void)
    {
        _n = 0;
        memset(&_fix, 0, sizeof(_fix));
    }

    /** Feed one byte. Returns true when any valid checksummed NMEA sentence was parsed. */
    bool feed(char c)
    {
        if (c == '$') { _n = 0; _buf[_n++] = c; return false; }
        if (_n == 0)  return false;

        if (c == '\r' || c == '\n') {
            _buf[_n] = '\0';
            bool updated = parse();
            _n = 0;
            return updated;
        }

        if (_n < sizeof(_buf) - 1) _buf[_n++] = c;
        else                        _n = 0;      // overlong: drop it
        return false;
    }

    const GpsFix &fix(void) const { return _fix; }

private:
    char    _buf[100];
    uint8_t _n = 0;
    GpsFix  _fix = {};

    static int hex_nibble(char c)
    {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    }

    // Verify NMEA-0183 framing "$XXXXX,...*HH" and XOR checksum so PIO UART
    // noise or truncated sentences can never corrupt coordinates or spoof a live GPS.
    bool verify_checksum(void) const
    {
        if (_n < 10 || _buf[0] != '$') return false;
        for (uint8_t i = 1; i <= 5; i++) {
            const char c = _buf[i];
            if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
        }
        if (_buf[6] != ',') return false;

        uint8_t cs = 0;
        uint8_t star = 0;
        for (uint8_t i = 1; i < _n; i++) {
            if (_buf[i] == '*') { star = i; break; }
            cs ^= (uint8_t)_buf[i];
        }
        if (star == 0 || (uint8_t)(star + 2u) >= _n) return false;
        const int hi = hex_nibble(_buf[star + 1]);
        const int lo = hex_nibble(_buf[star + 2]);
        if (hi < 0 || lo < 0) return false;
        return cs == (uint8_t)((hi << 4) | lo);
    }

    // Split on commas in place. Returns the field count.
    uint8_t split(char *fields[], uint8_t max)
    {
        uint8_t n = 0;
        char *p = _buf;
        fields[n++] = p;
        while (*p && n < max) {
            if (*p == ',') { *p = '\0'; fields[n++] = p + 1; }
            else if (*p == '*') { *p = '\0'; break; }   // drop the checksum
            p++;
        }
        return n;
    }

    // Parse NMEA UTC time field "hhmmss.sss" -> ms since midnight.
    static bool parse_utc_ms(const char *s, uint32_t *out_ms)
    {
        if (!s || strlen(s) < 6) return false;
        for (int i = 0; i < 6; i++)
            if (s[i] < '0' || s[i] > '9') return false;
        const uint32_t hh = (uint32_t)((s[0] - '0') * 10 + (s[1] - '0'));
        const uint32_t mm = (uint32_t)((s[2] - '0') * 10 + (s[3] - '0'));
        const uint32_t ss = (uint32_t)((s[4] - '0') * 10 + (s[5] - '0'));
        if (hh > 23u || mm > 59u || ss > 60u) return false;
        uint32_t ms = 0;
        if (s[6] == '.') {
            uint32_t mul = 100u;
            for (const char *p = s + 7; *p >= '0' && *p <= '9' && mul > 0u; p++) {
                ms += (uint32_t)(*p - '0') * mul;
                mul /= 10u;
            }
        }
        *out_ms = ((hh * 60u + mm) * 60u + (ss % 60u)) * 1000u + ms;
        return true;
    }

    // NMEA latitude is ddmm.mmmm and longitude dddmm.mmmm. Degrees and
    // minutes are separated by position, not by a delimiter, which is why
    // this cannot just be an atof.
    static int32_t parse_coord(const char *s, char hemi, uint8_t deg_digits)
    {
        if (!s || !*s) return 0;

        char degbuf[4] = { 0, 0, 0, 0 };
        for (uint8_t i = 0; i < deg_digits && s[i]; i++) degbuf[i] = s[i];

        float deg = (float)atoi(degbuf);
        float min = (float)atof(s + deg_digits);
        float val = deg + min * (1.0f / 60.0f);

        if (hemi == 'S' || hemi == 'W') val = -val;
        return (int32_t)(val * 1e7f);
    }

    bool parse(void)
    {
        // Accept any talker ID: the LK76 emits GP, GN and GA sentences
        // depending on which constellations it is tracking.
        if (!verify_checksum()) return false;

        const uint32_t now = millis();
        _fix.rx_ms = now ? now : 1u;
        _fix.sentences++;

        const char *type = _buf + 3;
        char *f[24];
        uint8_t nf;

        if (!strncmp(type, "GGA", 3)) {
            nf = split(f, 24);
            if (nf < 10) return true;
            uint32_t u_ms = 0;
            if (parse_utc_ms(f[1], &u_ms)) {
                _fix.utc_ms    = u_ms;
                _fix.utc_t_ms  = now;
                _fix.utc_valid = 1;
            }
            const uint8_t q   = (uint8_t)atoi(f[6]);
            _fix.sats         = (uint8_t)atoi(f[7]);
            float hd_x10      = (float)atof(f[8]) * 10.0f;
            if (hd_x10 < 0.0f)   hd_x10 = 0.0f;
            if (hd_x10 > 255.0f) hd_x10 = 255.0f;
            _fix.hdop_x10     = (uint8_t)hd_x10;
            const bool has_ll = (f[2][0] != '\0' && f[4][0] != '\0');
            if (q != 0 && has_ll) {
                _fix.lat_1e7 = parse_coord(f[2], f[3][0], 2);
                _fix.lon_1e7 = parse_coord(f[4], f[5][0], 3);
                _fix.alt_msl = (float)atof(f[9]);
                // GGA quality is 0 for no fix; it does not distinguish 2D from
                // 3D, so RMC's validity flag refines this below.
                if (_fix.fix < 2) _fix.fix = 2;
                _fix.valid  = true;
                _fix.t_ms   = now;
                _fix.fix_ms = now ? now : 1u;
            } else {
                // Keep last lat/lon/fix_ms intact so diagnostics can show how old
                // the previous fix was while reporting fix = 0 right now.
                _fix.fix   = 0;
                _fix.valid = false;
            }
            return true;
        }

        if (!strncmp(type, "RMC", 3)) {
            nf = split(f, 24);
            if (nf < 9) return true;
            uint32_t u_ms = 0;
            if (parse_utc_ms(f[1], &u_ms)) {
                _fix.utc_ms    = u_ms;
                _fix.utc_t_ms  = now;
                _fix.utc_valid = 1;
            }
            if (nf >= 10 && strlen(f[9]) >= 4 &&
                f[9][0] >= '0' && f[9][0] <= '9' && f[9][1] >= '0' && f[9][1] <= '9' &&
                f[9][2] >= '0' && f[9][2] <= '9' && f[9][3] >= '0' && f[9][3] <= '9') {
                const uint16_t dd = (uint16_t)((f[9][0] - '0') * 10 + (f[9][1] - '0'));
                const uint16_t mo = (uint16_t)((f[9][2] - '0') * 10 + (f[9][3] - '0'));
                _fix.utc_date = (uint16_t)(dd * 100u + mo);
            }
            const bool has_ll = (f[3][0] != '\0' && f[5][0] != '\0');
            if (f[2][0] != 'A' || !has_ll) {
                _fix.valid = false;
                _fix.fix   = 0;
                return true;
            }

            _fix.lat_1e7 = parse_coord(f[3], f[4][0], 2);
            _fix.lon_1e7 = parse_coord(f[5], f[6][0], 3);

            // Ground speed is in knots, course is degrees true (clockwise
            // from North). Resolve into the pad-ENU axes the rest of the
            // system uses: East is sin(course), North is cos(course).
            float knots  = (float)atof(f[7]);
            float course = (float)atof(f[8]) * (float)DEG_TO_RAD;
            float speed  = knots * 0.514444f;
            _fix.vel_e   = speed * sinf(course);
            _fix.vel_n   = speed * cosf(course);

            _fix.valid = true;
            if (_fix.fix < 3) _fix.fix = 3;
            _fix.t_ms   = now;
            _fix.fix_ms = now ? now : 1u;
            return true;
        }

        // Any other valid NMEA sentence (GSA, GSV, VTG, GLL, TXT, ...) still
        // proves the receiver is wired and alive.
        return true;
    }
};

static NmeaParser s_nmea;

// =====================================================================
//  5. CROSS-CORE HANDOVER
//
//  One seqlock, one direction: the GPS fix, from core 1 to core 0.
//
//  There used to be a second one carrying the navigation solution the
//  other way, back when core 1 did the transmitting. Emitting the state
//  from the core that computes it removed both the seqlock and the timer
//  that sampled it — the state now goes on the wire without ever being
//  buffered. Fewer moving parts and less latency for the same work.
//
//  A seqlock rather than a mutex because neither core may ever block: core
//  0 is running the estimator on a fixed tick and core 1 is servicing two
//  UARTs. The writer bumps an odd/even counter around the copy; the reader
//  retries if it saw a torn window. A stale read is harmless — the payload
//  is a snapshot, not a delta.
// =====================================================================

// core 1 -> core 0 : the GPS fix
static volatile uint32_t     s_gps_seq = 0;
static GpsFix                s_gps_shared;

static volatile bool         s_core0_ready = false;

static inline void gps_publish(const GpsFix *g)
{
    s_gps_seq++;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_gps_shared = *g;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_gps_seq++;
}

static inline bool gps_acquire(GpsFix *g)
{
    uint32_t a = s_gps_seq;
    if (a & 1u) return false;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    *g = s_gps_shared;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return s_gps_seq == a;
}

// =====================================================================
//  6. BODY TO PAD ROTATION
//
//  THE HIGHEST-RISK CODE IN THIS FILE. Every attitude and rate the
//  Navigation MCU sees passes through here, and a convention mismatch does
//  not produce a plausible-but-wrong number — it mirrors an axis, which
//  turns the TVC loop into positive feedback.
//
//  Three conventions have to agree, and only one of them is ours:
//
//   1. The Euler order the fusion library uses internally. This code
//      assumes the usual aerospace Z-Y-X: yaw about Z, then pitch about
//      the new Y, then roll about the new X.
//
//   2. Yaw versus heading. The library returns a COMPASS HEADING —
//      degrees clockwise from magnetic North. Pad-ENU azimuth is measured
//      counter-clockwise from East. The conversion is az = 90 - heading,
//      and it is a reflection, not a rotation: getting it wrong swaps East
//      and West without changing anything that looks obviously wrong on a
//      bench that is not pointed North.
//
//   3. Where the sensor is mounted. NOT handed to the library: the
//      attitude is kept in the TriSense's own axes and the mounting is
//      expressed by BODY_NOSE_AXIS / BODY_THRUST_AXIS below (board -Y = nose).
//
//  BENCH IT. Section 11 checks the arithmetic; only a board on a table
//  checks the conventions. Point the nose North, then East, then tip it
//  10 degrees each way, and confirm u moves where this comment says.
// =====================================================================

/**
 * HOW THE TRISENSE SITS IN DAIDALOS (fw 3.24, measured on the airframe):
 * its -Y axis points UP when the vehicle stands on the pad, i.e. -Y is the
 * NOSE and the long axis of the vehicle is the board's Y axis. Board X is
 * the radial reference axis (TVC servo 1 / fin 1, BODY_SERVO1_AXIS on the
 * Navigation MCU), board Z the other radial axis. Until fw 3.23 the code
 * assumed the board lay flat with +Z toward the nose - every attitude-
 * derived quantity (u, the lidar beam) was then 90 deg off on this vehicle.
 *
 * "Body" everywhere in this file means the TriSense's own axes, so these
 * three vectors are the ONLY place the mounting enters.
 */
static const float BODY_NOSE_AXIS[3]   = { 0.0f, -1.0f, 0.0f };

/**
 * The landing motor's thrust direction, in BODY axes.
 *
 * The landing motor sits in the nose and fires forward-out, so it pushes
 * the vehicle along its own tail-ward axis: body +Y.
 *
 * Standing on the pad, -Y is up, so +Y maps to pad -Z: u = (0, 0, -1).
 * The vehicle flips at apogee and descends nose-first, +Y on top, so +Y
 * maps to pad +Z: u = (0, 0, +1), thrust straight up - the attitude the
 * landing burn wants. self_test() checks both.
 */
static const float BODY_THRUST_AXIS[3] = { 0.0f, 1.0f, 0.0f };

/**
 * Build the body-to-pad rotation matrix from the fused Euler angles.
 *
 * Rows are the pad-frame components of each body axis, so
 * v_pad = R * v_body.
 */
static void build_rotation(float roll_deg, float pitch_deg, float heading_deg,
                           float R[3][3])
{
    // Compass heading to pad-ENU azimuth. See convention 2 above.
    const float yaw = (90.0f - heading_deg) * (float)DEG_TO_RAD;
    const float pit = pitch_deg * (float)DEG_TO_RAD;
    const float rol = roll_deg  * (float)DEG_TO_RAD;

    const float cy = cosf(yaw), sy = sinf(yaw);
    const float cp = cosf(pit), sp = sinf(pit);
    const float cr = cosf(rol), sr = sinf(rol);

    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    R[0][0] = cy * cp;
    R[0][1] = cy * sp * sr - sy * cr;
    R[0][2] = cy * sp * cr + sy * sr;

    R[1][0] = sy * cp;
    R[1][1] = sy * sp * sr + cy * cr;
    R[1][2] = sy * sp * cr - cy * sr;

    R[2][0] = -sp;
    R[2][1] = cp * sr;
    R[2][2] = cp * cr;
}

static inline void rotate(const float R[3][3], const float v[3], float out[3])
{
    out[0] = R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2];
    out[1] = R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2];
    out[2] = R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2];
}

/**
 * The SAME rotation as build_rotation(), expressed as a quaternion.
 *
 * The Navigation MCU and the ground station both want the attitude as a
 * quaternion — no wrap-around, no discontinuity, and interpolable. It is
 * built here from the same three angles that build the matrix, rather
 * than taken from the fusion library's own quaternion, for one reason:
 *
 *   THE LIBRARY'S WORLD FRAME IS NOT PAD-ENU. AdvancedTriFusion builds
 *   its world frame as Rz(+heading) with heading a CLOCKWISE compass
 *   bearing, while pad-ENU azimuth runs COUNTER-CLOCKWISE from East. The
 *   two agree along the body's +X axis and come out MIRRORED for +Y. A
 *   quaternion taken straight from the library would therefore disagree
 *   with the u vector sitting next to it in the same packet, in a way
 *   that looks fine on a bench pointed North and mirrors East/West
 *   everywhere else.
 *
 * Deriving both from one angle triple makes that class of mismatch
 * impossible, and self_test() asserts it every boot by rotating a test
 * vector through the matrix and the quaternion and comparing.
 *
 * KNOWN LIMITATION, and the reason this comment is long. Going through
 * Euler angles inherits their singularity: a Z-Y-X triple is degenerate
 * at pitch = +/-90 deg, where heading stops being observable. On this
 * vehicle that is passed through TRANSIENTLY during the nose-over, not
 * dwelt in — standing on the pad and descending nose-first are both
 * pitch ~ 0 with roll near 0 and 180 respectively, which is well away
 * from it. The landing burn, the only phase where attitude is in a
 * control loop, is entirely in the safe region.
 *
 * The real fix is to take the library's quaternion and apply a fixed
 * frame correction instead of round-tripping through angles. That needs
 * the library's internal convention pinned down on a bench first, which
 * is why it is not being guessed at here.
 */
static void build_quaternion(float roll_deg, float pitch_deg, float heading_deg,
                             float q[4])
{
    // Half angles of the same Z-Y-X sequence build_rotation() applies.
    const float hy = 0.5f * (90.0f - heading_deg) * (float)DEG_TO_RAD;
    const float hp = 0.5f * pitch_deg * (float)DEG_TO_RAD;
    const float hr = 0.5f * roll_deg  * (float)DEG_TO_RAD;

    const float cy = cosf(hy), sy = sinf(hy);
    const float cp = cosf(hp), sp = sinf(hp);
    const float cr = cosf(hr), sr = sinf(hr);

    q[0] = cy * cp * cr + sy * sp * sr;   // w
    q[1] = cy * cp * sr - sy * sp * cr;   // x
    q[2] = cy * sp * cr + sy * cp * sr;   // y
    q[3] = sy * cp * cr - cy * sp * sr;   // z

    // Normalise. The trig above is exact in theory and drifts in single
    // precision; the Navigation MCU range-checks the norm of what it
    // receives, so a drifting one would show up there as a rejected frame.
    float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (n2 > 1e-12f) {
        const float inv = 1.0f / sqrtf(n2);
        q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
    } else {
        q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f;
    }
}

/** Rotate a body vector into the pad frame with a quaternion. Self-test only. */
static void rotate_q(const float q[4], const float v[3], float out[3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float tx = 2.0f * (y * v[2] - z * v[1]);
    const float ty = 2.0f * (z * v[0] - x * v[2]);
    const float tz = 2.0f * (x * v[1] - y * v[0]);

    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

// =====================================================================
//  7. THE ESTIMATOR
//
//  Three independent 3-state Kalman filters, one per pad-ENU axis, each
//  holding
//
//      x = [ position, velocity, accelerometer bias ]
//
//  driven by world-frame acceleration and corrected by the barometer
//  (vertical), GPS position and velocity (horizontal), and zero-velocity
//  updates while the vehicle is still on the pad.
//
//  ---------------------------------------------------------------------
//  WHY THIS REPLACED THE COMPLEMENTARY FILTER
//  ---------------------------------------------------------------------
//  The previous estimator was a third-order complementary filter on the
//  vertical channel and, on the horizontal, dead reckoning with a fixed
//  0.15 gain toward GPS velocity and a 20 s leak toward zero. It was
//  sound for what it did. Four things it could not do:
//
//   1. IT HAD NO HORIZONTAL POSITION AT ALL. Not a tuning weakness — the
//      state simply did not exist, so the local x/y this packet now
//      carries could not have been filled in.
//
//   2. Fixed gains cannot weight a measurement by how good it is. GPS
//      horizontal accuracy swings by an order of magnitude with HDOP and
//      satellite count; one gain is right at one HDOP and wrong at every
//      other. A Kalman gain is computed from the measurement's variance
//      every time, which is the entire reason to pay for the covariance.
//
//   3. There was no outlier rejection, so one multipath fix went straight
//      into the state. There is now an innovation gate, with a
//      re-anchoring escape hatch for the case where the filter — not the
//      GPS — is the thing that is wrong.
//
//   4. The leak toward zero was a documented lie, and it biased velocity
//      low precisely during a long descent. With GPS position and
//      velocity both fused and a bias state per axis, the integrator has
//      a real anchor and the lie is not needed.
//
//  The vertical channel keeps everything that was RIGHT about the old
//  one: pad-referenced barometry (below), a bias state, and dropping
//  trust in the barometer during the burn.
//
//  ---------------------------------------------------------------------
//  WHY THREE 3-STATE FILTERS AND NOT ONE 9-STATE FILTER
//  ---------------------------------------------------------------------
//  Because attitude is supplied externally by the fusion library, the
//  9-state system matrix is exactly block diagonal per axis, the process
//  noise is diagonal, and every measurement touches exactly one axis. A
//  block-diagonal covariance therefore STAYS block diagonal forever, so
//  three 3x3 filters are mathematically identical to one 9x9 filter at
//  roughly a ninth of the arithmetic. An exact factorisation, not an
//  approximation.
//
//  The consequence worth stating: every measurement is scalar and
//  observes one state directly, so H is a unit row and the update
//  collapses to a handful of multiply-adds. THERE IS NO MATRIX INVERSION
//  ANYWHERE IN THIS FILE.
//
//  ---------------------------------------------------------------------
//  WHAT THE BIAS STATE ACTUALLY ABSORBS
//  ---------------------------------------------------------------------
//  More than its name suggests. It soaks up anything that looks like a
//  constant acceleration offset in the pad frame: true accelerometer
//  bias, an error in the local gravity constant, and — dominating both —
//  a small residual TILT error, which projects gravity onto the
//  horizontal axes. One degree of tilt error injects 0.17 m/s^2 of
//  phantom horizontal acceleration, far more than the ICM42688P's own
//  bias, which is why estimating this matters more than the datasheet
//  figure implies.
//
//  Vertically it is the same argument the old filter made: 0.05 m/s^2 of
//  bias integrates to 2.5 m/s of phantom velocity over a 10 s descent,
//  and the guidance law divides by vertical speed to get time-to-go.
//
//  ---------------------------------------------------------------------
//  THE PLUME, AND WHY IT IS AN R AND NOT A BANDWIDTH
//  ---------------------------------------------------------------------
//  The landing motor's plume disturbs static pressure around the
//  airframe, so the barometric altitude is wrong by metres exactly when
//  altitude matters most. The SIGN depends on where the static port sits
//  relative to the recirculation and is not worth asserting from a desk;
//  what is certain is the magnitude and that it is transient. The old
//  filter handled this by dropping its barometer bandwidth during the
//  burn. This one inflates the barometer's measurement variance instead.
//
//  Not knowing the sign is itself an argument for inflating R rather than
//  applying a correction: a variance says "this measurement is bad",
//  which is true either way, while a correction has to commit to a
//  direction and doubles the error if it commits wrongly.
//
//  Same intent, better mechanism. Inflating R says the thing that is
//  actually true — "this measurement is now bad" — and lets the filter
//  work out the consequences itself, including how much to trust the
//  altitude it already has and how fast to let the bias state drift.
//  Lowering a bandwidth asserts the answer instead of the evidence, and
//  it does nothing to stop a plume-corrupted sample from being gated in
//  as though it were good.
// =====================================================================

class Estimator {
public:
    void begin(void)
    {
        reset_states();
        _pad_pressure = 0.0f;
        _have_pad_ref = false;
        _have_origin  = false;
        _origin_lat   = 0;
        _origin_lon   = 0;
        _m_per_rad_lat = 6367000.0f;
        _m_per_rad_lon = 6367000.0f;
        _baro_var     = BARO_SIGMA * BARO_SIGMA;
        _gps_rejects  = 0;
        _baro_rejects = 0;
        _uwb_rejects  = 0;
        _last_gps_ms  = 0;
        _last_uwb_ms  = 0;
        _uwb_sigma_h  = 0.0f;
        _uwb_resid    = 0.0f;
        _zupt         = false;
    }

    /**
     * Capture the pad reference. Called on the ground, at arming.
     *
     * Everything downstream is measured FROM THE PAD, so this is what
     * makes the guidance module's 85 m entry altitude mean the right
     * thing. Without it the vehicle would be flying against sea level.
     *
     * `fix` sets the horizontal origin at the same instant. If there is
     * no GPS fix the vertical channel still works — that is the whole
     * point of referencing pressure rather than position — and the
     * horizontal origin is picked up later, on the first good fix.
     */
    void set_pad_reference(float pressure_pa, const GpsFix *fix, float temp_c = NAN,
                           uint32_t now_ms = 0)
    {
        if (!(pressure_pa > 30000.0f && pressure_pa < 110000.0f)) return;
        const bool retake = _have_pad_ref;
        _pad_pressure = pressure_pa;
        _baro_h_scale = baro_scale_for(temp_c);
        _have_pad_ref = true;

        // Only accept a fresh, non-zero 3D fix as the horizontal origin; an old
        // snapshot from an unplugged or lost GPS must not move the pad origin.
        const bool fix_fresh = fix && fix->valid && fix->fix >= 3 &&
                               fix->sats >= GPS_MIN_SATS &&
                               (fix->lat_1e7 != 0 || fix->lon_1e7 != 0) &&
                               (now_ms == 0u || (int32_t)(now_ms - fix->t_ms) < 5000);
        if (!_origin_fixed && fix_fresh)
            set_origin(fix->lat_1e7, fix->lon_1e7);

        // On the pad, velocity is ~0 (not +-2 m/s) and when the origin was just
        // captured at this spot the horizontal uncertainty is GPS-sized rather
        // than 100 m, so noisy GPS fixes cannot whip the estimate around. When
        // no origin exists yet (or the origin is fixed remotely) keep 100 m so
        // the first fix is never gated out.
        float sig_p_h = 100.0f;
        if (!_origin_fixed && fix_fresh) {
            sig_p_h = GPS_UERE_M * hdop_of(*fix);
            if (sig_p_h < 3.0f) sig_p_h = 3.0f;
        }
        reset_states(retake, sig_p_h, 0.3f);
    }

    bool  have_pad_reference(void) const { return _have_pad_ref; }
    bool  have_origin(void)       const { return _have_origin; }

    /**
     * The pad's surveyed position (pos.pad_lat_deg / _lon_deg, set from the
     * GUI with "Rampa = tady"). While set it IS the origin - the GPS fix at
     * arming no longer moves it, so the landing target and the UWB anchor
     * survey stay where the pad is. `set` false hands the origin back to the
     * old rule (fix at arming / first good fix).
     */
    void set_fixed_origin(bool set, int32_t lat_1e7, int32_t lon_1e7)
    {
        _origin_fixed = set;
        if (set) set_origin(lat_1e7, lon_1e7);
    }
    bool origin_fixed(void) const { return _origin_fixed; }
    float pad_pressure(void)      const { return _pad_pressure; }

    /**
     * Pressure to height above the pad.
     *
     * The barometric formula referenced to the pad rather than to sea
     * level: h = (T_pad / L) * (1 - (p / p_pad)^(R L / g M)), L = 6.5 K/km.
     * The ratio form makes a constant pressure offset of the sensor cancel.
     * The TEMPERATURE DOES NOT CANCEL (fw <= 3.35 said it did and used the
     * ISA 288.15 K / L = 44330 m for every day): the height per hPa scales
     * with the absolute temperature of the air column, 5 % per 15 K. On a
     * 0 C day the old code read 5.5 % HIGH - a 50 m ignition altitude came
     * 2.7 m low, on the side that cannot be recovered. The scale is now
     * taken from the air temperature at the pad reference (the BMP580 die,
     * read at the same instant); see baro_scale_for() for the limits.
     */
    float baro_altitude(float pressure_pa) const
    {
        if (!_have_pad_ref || pressure_pa < 1000.0f) return 0.0f;
        return _baro_h_scale * (1.0f - powf(pressure_pa / _pad_pressure, 0.1902949f));
    }

    /** T_pad / L in metres; ISA 15 C when the temperature is not plausible. */
    static float baro_scale_for(float temp_c)
    {
        if (!(temp_c > -40.0f && temp_c < 60.0f)) temp_c = 15.0f;
        return (temp_c + 273.15f) / 0.0065f;
    }
    float baro_pad_temp_c(void) const { return _baro_h_scale * 0.0065f - 273.15f; }

    /**
     * Barometer trust. `trusted` false means the burn is running and the
     * plume is corrupting static pressure — see the note above on why
     * this inflates a variance instead of moving a pole.
     */
    void set_baro_trust(bool trusted)
    {
        const float s = trusted ? BARO_SIGMA : BARO_SIGMA_BURN;
        _baro_var    = s * s;
        _baro_trusted = trusted;
    }

    /**
     * One prediction step. a_* is pad-ENU acceleration in m/s^2 with
     * gravity already removed, az positive up.
     */
    void predict(float dt, float ax, float ay, float az)
    {
        if (dt <= 0.0f || dt > 0.1f) return;    // a stalled tick, not a state

        ariadna_kf_predict(&_kx, ax, dt, ACC_PSD_HORZ, ACC_BIAS_RW);
        ariadna_kf_predict(&_ky, ay, dt, ACC_PSD_HORZ, ACC_BIAS_RW);
        ariadna_kf_predict(&_kz, az, dt, ACC_PSD_VERT, ACC_BIAS_RW);

        ariadna_kf_clamp_bias(&_kx, BIAS_LIMIT);
        ariadna_kf_clamp_bias(&_ky, BIAS_LIMIT);
        ariadna_kf_clamp_bias(&_kz, BIAS_LIMIT);
    }

    /**
     * Barometric altitude correction. Vertical position only.
     *
     * The re-anchor is not optional here, and it matters more than the
     * GPS one. The barometer is the ONLY absolute altitude reference this
     * vehicle has, and the guidance law flies altitude — so a vertical
     * channel that has drifted far enough to gate the barometer out is a
     * channel that will gate it out forever, dead reckoning on an
     * accelerometer all the way to the ground while reporting a
     * confident, wrong height.
     *
     * So a run of consecutive rejections is taken to mean the filter is
     * wrong rather than the sensor, exactly as on the GPS path. At the
     * barometer's 50 Hz, BARO_MAX_REJECTS is a little under a second of
     * disagreement before the filter gives way.
     *
     * The threshold is deliberately far longer than any real transient.
     * A gust, a door, or the vehicle's own wake moves the barometer for a
     * few samples, not for fifty, and those are what the gate is there to
     * absorb.
     */
    void fuse_baro(float h_baro_raw, uint32_t now_ms)
    {
        if (!_have_pad_ref) return;

        // Remember the RAW reading. fuse_uwb() compares it against the
        // UWB height to learn the trim below, and it must compare
        // against what the sensor actually said, not against a value
        // this filter has already corrected — otherwise the trim is
        // measuring its own output and converges to whatever it likes.
        //
        // The clock is a PARAMETER, not a millis() call, for the same
        // reason every other method here takes one: a filter that reads
        // the wall clock cannot be run against a synthetic descent on a
        // workstation, and this path decides the altitude the vehicle
        // lands on.
        _last_h_baro    = h_baro_raw;
        _last_h_baro_ms = now_ms ? now_ms : 1;

        const float h_baro = h_baro_raw - ariadna_baro_trim_value(&_trim);

        if (ariadna_kf_correct(&_kz, 0, h_baro, _baro_var, GATE_SIGMA)) {
            _baro_rejects = 0;
            return;
        }

        if (++_baro_rejects >= BARO_MAX_REJECTS) {
            // Re-anchor on the barometer, keeping velocity and re-opening
            // the covariance so the next samples can pull it the rest of
            // the way instead of being gated out in turn. The bias state
            // is deliberately reset with it: a divergence this large
            // means whatever it had learned was part of the problem.
            ariadna_kf_reset(&_kz, h_baro, _kz.x[1],
                             sqrtf(_baro_var) * 3.0f, 5.0f, BIAS_LIMIT);
            _baro_rejects = 0;
        }
    }

    /**
     * Fold in a GPS fix: horizontal position, then horizontal velocity.
     *
     * `age_s` is how old the fix is by the time it gets here — receiver
     * processing, time on the wire, and the wait for an estimator slot.
     * Both measurements are extrapolated forward over it, position by the
     * filter's velocity and velocity by the measured acceleration. An
     * uncompensated 150 ms lag at 40 m/s of descent is 6 m of position
     * error that the filter would otherwise have to interpret as real
     * motion.
     *
     * accel_g is the measured specific force, which de-weights the fix
     * when the vehicle is being thrown around — that is both when latency
     * hurts most and when the receiver's tracking loops are under the
     * most stress.
     */
    void fuse_gps(const GpsFix &fix, float age_s, float ax, float ay,
                  float accel_g, uint32_t now_ms)
    {
        if (!fix.valid || fix.fix < 3)              return;
        if (fix.sats < GPS_MIN_SATS)                return;
        if (fix.lat_1e7 == 0 && fix.lon_1e7 == 0)   return;

        const float hdop = hdop_of(fix);
        if (hdop > GPS_MAX_HDOP)                    return;

        if (!_have_origin) {
            set_origin(fix.lat_1e7, fix.lon_1e7);
            _last_gps_ms = now_ms;
            return;
        }

        if (age_s < 0.0f)  age_s = 0.0f;
        if (age_s > 1.0f)  age_s = 1.0f;

        const float mult = accel_trust(accel_g);

        // --- position ---------------------------------------------------
        // The lat/lon difference is taken in INTEGER 1e-7 degrees, which
        // is exact: an int32 subtraction cannot round. This is the one
        // place a geodetic filter normally has to reach for double —
        // at 50 deg latitude a float holds only ~4e-6 deg of absolute
        // longitude, about 0.4 m of quantisation — and carrying the fix
        // as scaled integers removes the need entirely. The RP2350
        // emulates double in software, so this is worth the arithmetic.
        const int32_t dlat = fix.lat_1e7 - _origin_lat;
        const int32_t dlon = fix.lon_1e7 - _origin_lon;

        float zy = (float)dlat * 1e-7f * (float)DEG_TO_RAD * _m_per_rad_lat;
        float zx = (float)dlon * 1e-7f * (float)DEG_TO_RAD * _m_per_rad_lon;

        zx += _kx.x[1] * age_s;
        zy += _ky.x[1] * age_s;

        const float sig_p = GPS_UERE_M * hdop * mult;
        const float R_pos = sig_p * sig_p;

        const bool ok_x = ariadna_kf_correct(&_kx, 0, zx, R_pos, GATE_SIGMA);
        const bool ok_y = ariadna_kf_correct(&_ky, 0, zy, R_pos, GATE_SIGMA);

        if (ok_x && ok_y) {
            _gps_rejects = 0;
        } else if (uwb_aided(now_ms)) {
            // UWB is the authoritative centimetre horizontal reference while active:
            // never let a disagreeing GPS fix re-anchor the filter away from UWB
            // (which would trigger an endless GPS <-> UWB ping-pong).
            _gps_rejects = 0;
        } else if (++_gps_rejects >= GPS_MAX_REJECTS) {
            // Repeated rejections mean the filter drifted away from
            // reality, not that the GPS started lying. Re-anchor on it
            // and re-open the covariance so the next fixes can pull it
            // back rather than being gated out in turn.
            ariadna_kf_reset_keep_bias(&_kx, zx, _kx.x[1], sig_p, 5.0f, 0.05f, BIAS_LIMIT, BIAS_LIMIT);
            ariadna_kf_reset_keep_bias(&_ky, zy, _ky.x[1], sig_p, 5.0f, 0.05f, BIAS_LIMIT, BIAS_LIMIT);
            _gps_rejects = 0;
        }

        // --- velocity ---------------------------------------------------
        // Doppler-derived, and independent of the inertial drift it is
        // correcting, which makes it the stronger of the two GPS
        // measurements even though its sigma looks small.
        const float sig_v = GPS_VEL_SIGMA * hdop * mult;
        const float R_vel = sig_v * sig_v;
        ariadna_kf_correct(&_kx, 1, fix.vel_e + (ax - _kx.x[2]) * age_s, R_vel, GATE_SIGMA);
        ariadna_kf_correct(&_ky, 1, fix.vel_n + (ay - _ky.x[2]) * age_s, R_vel, GATE_SIGMA);

        _last_gps_ms = now_ms;
    }

    /**
     * Zero-velocity update. PRE-LAUNCH ONLY — see the caller.
     *
     * Standing still is the only condition under which accelerometer bias
     * is directly observable, so a few seconds of this on the pad is worth
     * more to the bias states than the whole rest of the flight.
     *
     * Applied with no innovation gate, because a filter that has diverged
     * is exactly the case this exists to rescue.
     */
    void fuse_zupt(void)
    {
        const float R = ZUPT_VEL_SIGMA * ZUPT_VEL_SIGMA;
        ariadna_kf_correct(&_kx, 1, 0.0f, R, 0.0f);
        ariadna_kf_correct(&_ky, 1, 0.0f, R, 0.0f);
        ariadna_kf_correct(&_kz, 1, 0.0f, R, 0.0f);
        _zupt = true;
    }

    void clear_zupt(void) { _zupt = false; }
    bool zupt(void) const { return _zupt; }

    /**
     * Weak horizontal speed prior. Applied at about 1 Hz whenever GPS has
     * gone stale.
     *
     * WHY THIS EXISTS, AND WHY IT IS NOT THE OLD LEAK. The previous
     * estimator multiplied horizontal velocity by exp(-dt/20 s) on every
     * step, unconditionally. That bounded the dead-reckoning drift, and
     * it was described in its own comment as a deliberate lie — because
     * it also bled away REAL velocity, by about 40 % over a ten-second
     * descent, biasing the one horizontal quantity the guidance law
     * actually flies.
     *
     * This says something true instead: the vehicle cannot be travelling
     * horizontally at HORIZ_PRIOR_SIGMA. It is a genuine prior, not a
     * fudge, and because it goes in as a measurement the Kalman gain
     * decides how much notice to take of it:
     *
     *   * with the filter converged (P_vv ~ 1), K is about 1/2500 and a
     *     once-a-second application is worth nothing at all — real
     *     velocity is left alone, which is exactly what the old leak got
     *     wrong;
     *   * after a long outage, P_vv grows to the same order as R, K
     *     approaches a half, and the prior starts holding the estimate
     *     inside the envelope.
     *
     * So it is silent precisely when the filter knows what it is doing,
     * and firm precisely when it does not. The failure it prevents is not
     * a subtle one: an unbounded horizontal velocity eventually exceeds
     * the Navigation MCU's sanity limits, at which point that board
     * rejects the WHOLE nav_state — throwing away a perfectly good
     * altitude and attitude with it, and parking the TVC.
     */
    void fuse_horizontal_prior(void)
    {
        const float R = HORIZ_PRIOR_SIGMA * HORIZ_PRIOR_SIGMA;
        ariadna_kf_correct(&_kx, 1, 0.0f, R, 0.0f);
        ariadna_kf_correct(&_ky, 1, 0.0f, R, 0.0f);
    }

    /**
     * FUTURE: fold in a direct range-to-ground measurement.
     *
     * The hook the lidar will use. Deliberately written now, against the
     * RangeFix the future driver already returns, so that bringing it
     * online does not require touching the filter — with a Kalman filter
     * it really is one ariadna_kf_correct() call, because the sensor's own
     * sigma is already the R the update wants.
     *
     * A range sensor is a far better altimeter than a barometer below
     * about 10 m, and it does not care about the plume — so when this
     * goes live it should also relax the burn-time inflation that
     * set_baro_trust() currently applies.
     */
    /**
     * Fold in a lidar range: HEIGHT ABOVE THE GROUND, measured directly.
     *
     * `cos_tilt` is the vertical component of the thrust axis: the beam
     * looks along the body axis, so height = range * cos(tilt) + offset.
     *
     * The lidar has AUTHORITY over the vertical channel once it sees the
     * ground. Everything else that feeds the altitude down here is either
     * inside the plume (the barometer) or geometrically blind (UWB below
     * two metres), and the simulation is explicit that the correction is
     * best taken as a step: easing it in over a time constant measurably
     * costs landings, because the planner can use a corrected altitude at
     * once and cannot use one it knows to be stale. So a reading the gate
     * refuses three times running RE-ANCHORS the altitude instead of being
     * thrown away a fourth time.
     */
    void fuse_range(const RangeFix &r, float cos_tilt, float offset_m, uint32_t now_ms)
    {
        if (!r.valid || !_have_pad_ref) return;
        const float h = r.range_m * cos_tilt + offset_m;
        const float R = r.sigma_m * r.sigma_m;
        if (ariadna_kf_correct(&_kz, 0, h, R, GATE_SIGMA)) {
            _lidar_rejects = 0;
            _last_lidar_ms = now_ms;
            _lidar_seen    = true;
        } else if (++_lidar_rejects >= 3) {
            _kz.x[0]    = h;
            _kz.P[0][0] = R;
            _kz.P[0][1] = _kz.P[1][0] = 0.0f;
            _kz.P[0][2] = _kz.P[2][0] = 0.0f;
            _lidar_rejects = 0;
            _last_lidar_ms = now_ms;
            _lidar_seen    = true;
        }
    }

    /** The altitude is lidar referenced: an accepted range within 300 ms. */
    bool lidar_aided(uint32_t now_ms) const
    {
        return _lidar_seen && (uint32_t)(now_ms - _last_lidar_ms) < 300u;
    }

    /**
     * Fold in a UWB position fix.
     *
     * ------------------------------------------------------------------
     * WHY THIS IS ALMOST THE SAME CODE AS fuse_gps(), AND WHY THAT IS THE
     * POINT
     * ------------------------------------------------------------------
     * A UWB fix arrives here as a position with a per-axis sigma —
     * exactly the shape of a GPS fix, and exactly the shape
     * ariadna_kf_correct() consumes. Everything that makes UWB different
     * (four anchors, a Gauss-Newton solve, a constellation that loses
     * members) has already been dealt with in ariadna_uwb.h, and none of
     * it reaches the filter. The filter sees a measurement and a
     * variance, which is all a filter should ever see.
     *
     * That is what makes a partial constellation safe. A three-anchor
     * horizontal-only fix, a two-anchor stretched one and a single-anchor
     * line-of-sight hint all come through this same call; the difference
     * between them is entirely in `use_*` and in the sigmas. There is no
     * mode logic here to get wrong.
     *
     * ------------------------------------------------------------------
     * THE THREE THINGS THIS DOES BEYOND CALLING THE FILTER
     * ------------------------------------------------------------------
     *  1. AGE COMPENSATION. Like GPS, though the numbers are far smaller:
     *     a solve is at most a few tens of milliseconds old.
     *  2. A SIGMA FLOOR. The solver's covariance is the covariance of the
     *     RANGES it was given, and it does not know about a mis-surveyed
     *     anchor, an antenna delay calibration that is 20 cm out, or the
     *     tag's own mounting offset. UWB_SIGMA_FLOOR is the honest total
     *     of what the geometry cannot see, and without it the filter
     *     would trust UWB far past the point where UWB is right.
     *  3. RE-ANCHORING, on the same argument as GPS and the barometer: a
     *     run of consecutive rejections means the filter has drifted away
     *     from a sensor that is telling the truth, and a gate that never
     *     re-opens is a filter that has quietly stopped navigating.
     *     Deliberately SHORTER than the GPS one, because UWB is the more
     *     accurate of the two: if the two disagree persistently, the one
     *     to believe is UWB.
     */
    void fuse_uwb(const ariadna_uwb_fix_t &f, float age_s, uint32_t now_ms)
    {
        if (f.mode == ARIADNA_UWB_SOL_NONE)   return;
        if (!(f.use_x || f.use_y || f.use_z)) return;
        if (age_s < 0.0f) age_s = 0.0f;
        if (age_s > 0.5f) return;             // too old to be about now

        bool any = false, rejected = false;

        if (f.use_x) {
            const float s = inflate(f.sigma_x);
            const float z = f.x + _kx.x[1] * age_s;
            any = true;
            if (!ariadna_kf_correct(&_kx, 0, z, s * s, GATE_SIGMA)) rejected = true;
        }
        if (f.use_y) {
            const float s = inflate(f.sigma_y);
            const float z = f.y + _ky.x[1] * age_s;
            any = true;
            if (!ariadna_kf_correct(&_ky, 0, z, s * s, GATE_SIGMA)) rejected = true;
        }
        // --- the vertical -------------------------------------------------
        //
        // Offered only when the anchor geometry actually observed it,
        // and then only from FOUR anchors. Three coplanar anchors can
        // produce a height whose covariance looks acceptable while
        // resting on a single weak direction cosine; the horizontal is
        // worth having from three, the vertical is not.
        //
        // WHY IT IS FUSED AT ALL, GIVEN THE BAROMETER EXISTS. Two
        // reasons, and they are strongest exactly where it matters:
        //
        //   * during the landing burn the plume corrupts static pressure
        //     and set_baro_trust() inflates the barometer's variance to
        //     BARO_SIGMA_BURN — twenty-five metres, which is a formal
        //     way of saying "ignore this". UWB does not care about the
        //     plume. In that window it is the only absolute vertical
        //     reference the vehicle has;
        //   * the barometer can be biased — weather drift over a long
        //     countdown, ground effect near the pad — and a bias is
        //     invisible to a sensor that only ever compares against
        //     itself. UWB is an independent measurement of the same
        //     state, which is what makes the bias observable at all.
        //
        // WHY IT IS FUSED *LIGHTLY* BELOW UWB_Z_LIGHT_ALT. Because the
        // geometry is degrading fast down there: with a 40 m anchor
        // square, sigma_z is 0.37 m at 10 m, 0.72 m at 5 m and 1.77 m at
        // 2 m, and the vertical is the state the guidance law flies. The
        // scale factor buys margin against a marginal-geometry height
        // dragging the altitude around in the last seconds, while still
        // letting a persistent disagreement be corrected over about a
        // second. The barometer stays the fast, low-noise altimeter; UWB
        // supplies the slow truth.
        //
        // And the vertical is NEVER re-anchored from UWB — see below.
        if (f.use_z && f.n_used >= UWB_Z_MIN_ANCHORS) {
            float s = inflate(f.sigma_z);
            if (_kz.x[0] < UWB_Z_LIGHT_ALT) s *= UWB_Z_LIGHT_SCALE;
            // The anchors' z is surveyed from the pad GROUND level, so the
            // solve gives the TAG ANTENNA's height above it. The barometer's
            // zero is the vehicle standing on the pad, where the tag already
            // sits UWB_TAG_PAD_H_M up: without this the two disagreed by
            // that much on the pad, the barometer trim learned it as a
            // barometer error and carried it into the flight (fw 3.36).
            const float z = (f.z - UWB_TAG_PAD_H_M) + _kz.x[1] * age_s;
            any = true;
            if (!ariadna_kf_correct(&_kz, 0, z, s * s, GATE_SIGMA)) rejected = true;
            else                                    learn_baro_trim(f, z, now_ms);
        }
        if (!any) return;

        if (!rejected) {
            _uwb_rejects = 0;
            _last_uwb_ms = now_ms ? now_ms : 1;
            _uwb_sigma_h = 0.5f * (inflate(f.sigma_x) + inflate(f.sigma_y));
            _uwb_resid   = f.residual_rms;
            return;
        }

        if (++_uwb_rejects >= UWB_MAX_REJECTS) {
            if (f.use_x)
                ariadna_kf_reset(&_kx, f.x, _kx.x[1], inflate(f.sigma_x) * 3.0f,
                                 5.0f, BIAS_LIMIT);
            if (f.use_y)
                ariadna_kf_reset(&_ky, f.y, _ky.x[1], inflate(f.sigma_y) * 3.0f,
                                 5.0f, BIAS_LIMIT);
            // NOT the vertical. The barometer is the vertical channel's
            // absolute reference and it has its own re-anchor; letting a
            // weakly observed UWB height reset it as well would give two
            // sensors authority over one state, which is how a filter
            // ends up oscillating between two answers.
            _uwb_rejects = 0;
        }
    }

    /** True if a UWB fix was ACCEPTED recently, not merely produced. */
    bool uwb_aided(uint32_t now_ms) const
    {
        return _last_uwb_ms != 0 && (uint32_t)(now_ms - _last_uwb_ms) < 1000u;
    }

    /**
     * The learned barometer offset, metres, positive = reads high.
     *
     * Worth watching on the pad console. A value that settles at a few
     * tens of centimetres is a barometer being calibrated. A value
     * pinned at UWB_TRIM_LIMIT_M is the filter telling you the anchor
     * survey and the pad reference disagree about where the ground is.
     */
    float baro_trim(void) const { return ariadna_baro_trim_value(&_trim); }

    /**
     * True when the trim is sitting on its clamp.
     *
     * This is not a barometer being calibrated any more — it is the
     * anchor survey and the pad reference disagreeing about where the
     * ground is by more than a barometer plausibly drifts. It gets its
     * own annunciator code because it is fixable in the ten minutes
     * before launch and unfixable afterwards.
     */
    bool baro_trim_saturated(void) const
    {
        return ariadna_baro_trim_saturated(&_trim) != 0;
    }

    float uwb_sigma_h(void) const { return _uwb_sigma_h; }
    float uwb_resid(void)   const { return _uwb_resid; }
    uint8_t uwb_rejects(void) const { return _uwb_rejects; }

    // --- outputs -------------------------------------------------------
    float px(void) const { return _kx.x[0]; }
    float py(void) const { return _ky.x[0]; }
    float pz(void) const { return _kz.x[0]; }
    float vx(void) const { return _kx.x[1]; }
    float vy(void) const { return _ky.x[1]; }
    float vz(void) const { return _kz.x[1]; }
    float bias_x(void) const { return _kx.x[2]; }
    float bias_y(void) const { return _ky.x[2]; }
    float bias_z(void) const { return _kz.x[2]; }

    float sigma_pos_h(void) const
    {
        return 0.5f * (ariadna_kf_sigma(&_kx, 0) + ariadna_kf_sigma(&_ky, 0));
    }
    float sigma_vel_h(void) const
    {
        return 0.5f * (ariadna_kf_sigma(&_kx, 1) + ariadna_kf_sigma(&_ky, 1));
    }
    float sigma_pos_v(void) const { return ariadna_kf_sigma(&_kz, 0); }

    bool gps_aided(uint32_t now_ms) const
    {
        return _last_gps_ms != 0 && (uint32_t)(now_ms - _last_gps_ms) < 3000u;
    }

    /**
     * Estimator self-confidence, 0..255.
     *
     * Derived from the filter's own covariance rather than counted up
     * from boot. The old version incremented once per step until it hit
     * 255, which measured how long the board had been powered on and
     * nothing else — it read "full confidence" for a filter that had
     * never seen a measurement. This reads what the filter actually
     * believes: 255 at or below QUALITY_BEST_M of horizontal 1-sigma,
     * falling to 0 at QUALITY_WORST_M, and it drops on its own during a
     * GPS outage.
     */
    uint8_t quality(void) const
    {
        if (!_have_pad_ref) return 0;

        const float s = sigma_pos_h();
        if (s <= QUALITY_BEST_M)  return 255;
        if (s >= QUALITY_WORST_M) return 0;

        const float f = (QUALITY_WORST_M - s) / (QUALITY_WORST_M - QUALITY_BEST_M);
        return (uint8_t)(f * 255.0f);
    }

    // --- tuning, all exposed so the self test can reason about them ----
    //
    // ACC_PSD is the acceleration noise DENSITY driving velocity, in
    // m/s^2 per sqrt(Hz). The ICM42688P itself is around 0.0007. These
    // are nearly three orders larger ON PURPOSE, because what actually
    // perturbs the velocity estimate is residual attitude error and
    // airframe vibration, not sensor noise — and a solid motor on the
    // same frame produces a great deal of both. Raise them if the filter
    // lags real motion; lower them if the output is jittery between
    // fixes.
    static constexpr float ACC_PSD_HORZ   = 0.5f;    // m/s^2/sqrt(Hz)
    static constexpr float ACC_PSD_VERT   = 0.6f;    // also absorbs baro noise
    static constexpr float ACC_BIAS_RW    = 0.004f;  // m/s^2/sqrt(s)
    static constexpr float BIAS_LIMIT     = 1.5f;    // m/s^2, as before

    // BARO_SIGMA is set from the ATMOSPHERE, not from the BMP580's noise
    // figure. Per sample the sensor contributes centimetres even at 240 Hz.
    // What does not average down is the air — gusts, the vehicle's own
    // wake, ground effect near the pad — which is correlated over
    // seconds. Quoting the sensor's number here would make the filter
    // over-confident in altitude and slow to accept any correction.
    static constexpr float BARO_SIGMA      = 0.5f;   // m
    // During the burn, the plume. Twenty-five metres is not a
    // measurement, it is a formal way of saying "ignore this until the
    // motor is out", while still letting a truly enormous discrepancy
    // pull the filter back.
    static constexpr float BARO_SIGMA_BURN = 25.0f;  // m

    static constexpr float GPS_UERE_M     = 2.5f;    // m per unit HDOP
    static constexpr float GPS_VEL_SIGMA  = 0.3f;    // m/s at HDOP 1
    static constexpr float GPS_MAX_HDOP   = 6.0f;
    static constexpr uint8_t GPS_MIN_SATS = 4;
    // A rocket lives at high g by design, so the knee sits far above the
    // 2 g that suits a car. Below it the fix is taken at face value.
    static constexpr float GPS_ACCEL_KNEE_G = 4.0f;
    static constexpr float GPS_ACCEL_SLOPE  = 1.0f;
    static constexpr float GPS_ACCEL_MAX    = 8.0f;

    static constexpr float GATE_SIGMA      = 4.0f;
    static constexpr uint8_t GPS_MAX_REJECTS  = 12;
    static constexpr uint8_t BARO_MAX_REJECTS = 40;   // ~0.8 s at 50 Hz
    static constexpr float ZUPT_VEL_SIGMA  = 0.02f;  // m/s

    // The horizontal speed this vehicle is asserted not to exceed. Well
    // outside the 0-15 m/s design entry envelope, so it never argues with
    // a real trajectory — it only catches an estimate that has stopped
    // being one. See fuse_horizontal_prior().
    static constexpr float HORIZ_PRIOR_SIGMA = 50.0f;  // m/s

    static constexpr float QUALITY_BEST_M  = 1.0f;
    static constexpr float QUALITY_WORST_M = 25.0f;

    // --- UWB ------------------------------------------------------------
    // Everything the solver's covariance cannot know about, added in
    // quadrature: anchor survey error, antenna delay calibration, and the
    // offset between the tag's antenna and the vehicle's centre of mass.
    // Twelve centimetres is optimistic for a tape-measured square and
    // pessimistic for a properly surveyed one; measure yours.
    static constexpr float UWB_SIGMA_FLOOR = 0.12f;   // m
    // Four consecutive rejected fixes is under a second at the solve
    // rate. Shorter than GPS_MAX_REJECTS on purpose — see fuse_uwb().
    static constexpr uint8_t UWB_MAX_REJECTS = 4;

    // --- the vertical ---------------------------------------------------
    // A UWB height is accepted only from a full constellation. Three
    // coplanar anchors give a horizontal fix worth having and a vertical
    // one that is not.
    static constexpr uint8_t UWB_Z_MIN_ANCHORS = 4;
    // Below this the anchor geometry is visibly degrading, so the height
    // goes in with its sigma scaled up: enough to correct a standing
    // barometer error over about a second, not enough to move the
    // altitude the guidance law is flying in one step.
    static constexpr float UWB_Z_LIGHT_ALT   = 10.0f;   // m
    static constexpr float UWB_Z_LIGHT_SCALE = 2.0f;

    // --- the barometer trim ---------------------------------------------
    // See learn_baro_trim(). The time constant is deliberately long
    // compared with anything the vehicle does: this corrects a standing
    // offset, never a transient.
    static constexpr float UWB_TRIM_TAU_S      = 2.5f;   // s
    // A barometer can plausibly be a metre out over a long countdown.
    // More than that is a survey error, and the clamp makes it visible
    // rather than absorbing it.
    static constexpr float UWB_TRIM_LIMIT_M    = 1.5f;   // m
    static constexpr float UWB_TRIM_MAX_DISCREP = 3.0f;  // m
    static constexpr float UWB_TRIM_SIGMA_MAX  = 1.0f;   // m

private:
    void reset_states(bool keep_bias = false, float sig_p_h = 100.0f, float sig_v_h = 2.0f)
    {
        if (keep_bias) {
            ariadna_kf_reset_keep_bias(&_kx, 0.0f, 0.0f, sig_p_h, sig_v_h, 0.05f, 0.5f, BIAS_LIMIT);
            ariadna_kf_reset_keep_bias(&_ky, 0.0f, 0.0f, sig_p_h, sig_v_h, 0.05f, 0.5f, BIAS_LIMIT);
            ariadna_kf_reset_keep_bias(&_kz, 0.0f, 0.0f, 0.5f,    0.3f,    0.05f, 0.5f, BIAS_LIMIT);
        } else {
            // Horizontal starts wide open: with no GPS fix yet the position
            // is genuinely unknown, and saying so lets the first fix snap it
            // into place instead of being gated out as an outlier.
            ariadna_kf_reset(&_kx, 0.0f, 0.0f, sig_p_h, sig_v_h, 0.5f);
            ariadna_kf_reset(&_ky, 0.0f, 0.0f, sig_p_h, sig_v_h, 0.5f);
            // Vertical starts well known: the pad reference was just taken,
            // so the vehicle is at 0 m by definition and the barometer works
            // from that instant.
            ariadna_kf_reset(&_kz, 0.0f, 0.0f, 0.5f, 0.5f, 0.5f);
        }
        _gps_rejects  = 0;
        _baro_rejects = 0;
        _uwb_rejects  = 0;
        _zupt = false;

        // The barometer trim is cleared HERE and only here. It describes
        // the barometer relative to a particular pad reference, so it is
        // meaningless once a new one is taken — and reset_states() is
        // reached from exactly the two places that take one, begin() and
        // set_pad_reference(). It deliberately survives everything else,
        // including a filter re-anchor: a calibration learned during the
        // descent is most valuable in the last two metres, which is
        // exactly where UWB stops being able to see height.
        ariadna_baro_trim_reset(&_trim, UWB_TRIM_TAU_S, UWB_TRIM_LIMIT_M);
        _last_h_baro    = 0.0f;
        _last_h_baro_ms = 0;
        _baro_trusted   = true;
    }

    static float hdop_of(const GpsFix &f)
    {
        const float h = (float)f.hdop_x10 * 0.1f;
        return h < 0.8f ? 0.8f : h;      // no receiver is better than this
    }

    static float accel_trust(float accel_g)
    {
        if (accel_g <= GPS_ACCEL_KNEE_G) return 1.0f;
        const float m = 1.0f + GPS_ACCEL_SLOPE * (accel_g - GPS_ACCEL_KNEE_G);
        return (m > GPS_ACCEL_MAX) ? GPS_ACCEL_MAX : m;
    }

    /**
     * Fix the local tangent plane at the pad.
     *
     * The radii of curvature are computed ONCE, here, rather than a full
     * geodetic projection per fix. Over the few kilometres this vehicle
     * can reach, a tangent plane built from them is accurate to well
     * under a metre, and it costs two transcendental calls at arming
     * instead of several on every fix.
     */
    void set_origin(int32_t lat_1e7, int32_t lon_1e7)
    {
        _origin_lat = lat_1e7;
        _origin_lon = lon_1e7;

        const float lat = (float)lat_1e7 * 1e-7f * (float)DEG_TO_RAD;
        const float s   = sinf(lat);
        const float e2  = 6.69437999014e-3f;
        const float w   = 1.0f - e2 * s * s;
        const float a   = 6378137.0f;
        const float rw  = sqrtf(w);

        _m_per_rad_lon = (a / rw) * cosf(lat);          // prime vertical x cos
        _m_per_rad_lat = (a * (1.0f - e2)) / (w * rw);  // meridian
        _have_origin   = true;
    }

    ariadna_kf_t   _kx, _ky, _kz;          // East, North, Up

    float    _pad_pressure = 0.0f;
    float    _baro_h_scale = 288.15f / 0.0065f;   // T_pad / L, m (set with the pad reference)
    bool     _have_pad_ref = false;

    bool     _have_origin  = false;
    bool     _origin_fixed = false;
    int32_t  _origin_lat   = 0;
    int32_t  _origin_lon   = 0;
    float    _m_per_rad_lat = 6367000.0f;
    float    _m_per_rad_lon = 6367000.0f;

    float    _baro_var    = BARO_SIGMA * BARO_SIGMA;
    uint8_t  _gps_rejects  = 0;
    uint8_t  _baro_rejects = 0;
    uint32_t _last_gps_ms = 0;
    bool     _zupt        = false;

    uint8_t  _uwb_rejects = 0;
    uint32_t _last_uwb_ms = 0;
    float    _uwb_sigma_h = 0.0f;
    float    _uwb_resid   = 0.0f;

    bool     _baro_trusted   = true;
    bool     _lidar_seen     = false;
    uint8_t  _lidar_rejects  = 0;
    uint32_t _last_lidar_ms  = 0;
    ariadna_baro_trim_t _trim;         // how much the barometer reads HIGH
    float    _last_h_baro    = 0.0f;   // m, RAW, before the trim
    uint32_t _last_h_baro_ms = 0;

    /** Solver sigma, floored by what the solver cannot see. */
    static float inflate(float sigma)
    {
        return sqrtf(sigma * sigma + UWB_SIGMA_FLOOR * UWB_SIGMA_FLOOR);
    }

    /**
     * Learn the barometer's bias from UWB, slowly.
     *
     * ------------------------------------------------------------------
     * WHAT THIS IS FOR
     * ------------------------------------------------------------------
     * Fusing a UWB height and a barometric height together AVERAGES a
     * barometer bias; it does not remove it. With the barometer at 50 Hz
     * and sigma 0.5 m against UWB at 25 Hz and sigma 0.7 m, a one-metre
     * offset comes out as roughly 0.8 m of residual error — better, and
     * still wrong, and still wrong in the direction that matters.
     *
     * Removing it needs the bias to be estimated as its own quantity.
     * That is all this is: a slow, clamped, heavily gated first-order
     * observer of the difference between the two independent
     * measurements, subtracted from the barometer in fuse_baro().
     *
     * ------------------------------------------------------------------
     * THE THREE GATES, AND WHY EACH ONE IS LOAD-BEARING
     * ------------------------------------------------------------------
     *  1. ONLY WHILE THE BAROMETER IS TRUSTED. During the burn the
     *     difference between the two heights is mostly PLUME, not bias.
     *     Learning then would store the plume as a permanent offset and
     *     then apply it after burnout, when the plume is gone — turning
     *     a transient into a lasting altitude error. This is the gate
     *     that would hurt most if it were missing.
     *  2. ONLY ON GOOD GEOMETRY. sigma_z must be small; near the ground
     *     it is not, and a trim learned from a 2 m sigma is noise.
     *  3. ONLY SMALL DISCREPANCIES, AND CLAMPED. A metre-class offset is
     *     a barometer. A five-metre one is a mis-surveyed anchor plane,
     *     and absorbing that would silently move the vehicle's idea of
     *     the ground. The clamp means such a survey error shows up as a
     *     trim pinned at its limit — visible in the status packet and on
     *     the pad console — instead of being quietly accommodated.
     *
     * The time constant is seconds, so this cannot move the altitude
     * suddenly no matter what UWB does. If UWB drops out in the last two
     * metres, where the geometry gives up anyway, the trim FREEZES at
     * what it had learned: the vehicle lands on a barometer that has
     * been calibrated against UWB, which is the whole point.
     */
    void learn_baro_trim(const ariadna_uwb_fix_t &f, float z_uwb, uint32_t now)
    {
        if (!_baro_trusted)                     return;   // gate 1: the plume
        if (f.sigma_z > UWB_TRIM_SIGMA_MAX)     return;   // gate 2: geometry
        if (_last_h_baro_ms == 0 || now == 0)   return;

        if ((uint32_t)(now - _last_h_baro_ms) > 200u) return;  // stale baro

        // Positive means the barometer reads HIGH.
        const float d = _last_h_baro - z_uwb;
        if (!(d == d))                          return;
        if (fabsf(d) > UWB_TRIM_MAX_DISCREP)    return;   // gate 3: not a bias

        // The arithmetic itself is in ariadna_kf.h, where est_test.cpp can
        // reach it. What stays here is only the gating, which depends on
        // types that live in this sketch.
        (void)ariadna_baro_trim_update(&_trim, d, now);
    }
};

static Estimator s_est;

/**
 * How old a GPS fix is before this board ever sees it.
 *
 * The receiver computes a solution, then formats and clocks out an NMEA
 * sentence; only then does core 1 parse it. This constant covers the part
 * that happens before the timestamp is taken. The rest — the wait for an
 * estimator slot, and the cross-core handover — is measured from the
 * timestamp and added on top at the call site.
 *
 * 0.10 to 0.25 s is typical of a consumer receiver. Getting it roughly
 * right matters more than getting it exactly right: at a 40 m/s descent
 * an uncompensated 150 ms is 6 m of position error, and any value in the
 * right range removes most of it.
 */
// How late a GPS fix is when its sentence arrives: the receiver's own
// processing plus the UART. A PARAMETER (pos.gps_latency_ms, default
// 50 ms). The fix is compared against where the filter says the vehicle
// was that long ago - Estimator::fuse_gps() ages it forward with the
// filter's own velocity and acceleration - so a late fix is used at full
// weight instead of dragging the solution back along the flight path.
#define GPS_LATENCY_S  (PRM(POS_GPS_LATENCY) * 1e-3f)

/**
 * Measured specific force magnitude, in g. Includes gravity.
 *
 * Taken from the attitude source's own gravity-free acceleration, with
 * gravity added back: |a_pad + g·ẑ| = |f_body|, independent of the
 * rotation, so it does not matter how good the attitude is.
 *
 * FIXED IN fw 3.21 — TWO BUGS IN ONE LINE. This used to call
 * sensor.getSnapshot():
 *
 *   1. getSnapshot() DRAINS THE IMU FIFO (it keeps only the newest
 *      packet). INSLIB's update() reads the same FIFO, so every sample this
 *      function swallowed was a sample the attitude filter never saw: the
 *      INS ran at ~120 epochs/s instead of 200-240 and integrated a gyro
 *      with holes in it. That is the "attitude all over the place" on the
 *      bench.
 *   2. The ICM42688 driver reports acceleration in g, not m/s^2, and the
 *      result was divided by 9.81 once more: |a| read 0.10 g standing
 *      still, so the pad ZUPT (needs 1 g +- 0.04) never engaged and the
 *      Master's acceleration launch test could never trigger.
 */
static float accel_magnitude_g(void);   // defined after s_att, below

/**
 * Standstill detector for the zero-velocity update.
 *
 * Specific force within a small tolerance of 1 g AND a quiet gyro, held
 * for long enough that a momentary coincidence does not trigger it.
 *
 * Read the ZUPT gating note at the call site before reusing this: on its
 * own, "1 g and not rotating" does NOT mean stationary.
 */
static bool motion_is_quiet(float accel_g, float gsum, uint32_t now_ms)
{
    static const float    ZUPT_ACC_TOL_G    = 0.08f;
    static const float    ZUPT_GYRO_TOL_DPS = 2.0f;
    static const uint32_t ZUPT_HOLD_MS      = 300;

    static uint32_t quiet_since_ms = 0;

    if (fabsf(accel_g - 1.0f) < ZUPT_ACC_TOL_G && gsum < ZUPT_GYRO_TOL_DPS) {
        if (quiet_since_ms == 0) quiet_since_ms = now_ms ? now_ms : 1;
    } else {
        quiet_since_ms = 0;
    }

    return quiet_since_ms != 0 &&
           (uint32_t)(now_ms - quiet_since_ms) >= ZUPT_HOLD_MS;
}

// =====================================================================
//  7b. THE ATTITUDE SOURCE
//
//  One function, two implementations chosen at compile time by
//  ARIADNA_USE_INSLIB (see the top of this file). Whatever is behind it,
//  the rest of the sketch gets the same five things, all consistent with
//  ONE body-to-pad rotation: the matrix, the same rotation as a
//  quaternion, the gyro rates and the gravity-free acceleration in the pad
//  frame, and an Euler triple for the telemetry.
// =====================================================================
struct Attitude {
    float R[3][3];        // body (TriSense axes) -> pad-ENU
    float q[4];           // the same rotation, w first
    float w_pad[3];       // rad/s, measured rates rotated into the pad frame
    float w_abs;          // |rate| in deg/s, for the standstill detector
    float a_pad[3];       // m/s^2, gravity removed
    bool  a_valid;        // a_pad has been produced at least once
    float roll, pitch, heading;   // deg, telemetry only
    float hz;             // update rate actually achieved
    bool  fresh;
};

/** Rotation matrix -> quaternion (w, x, y, z), the numerically safe branch. */
static void quat_from_matrix(const float R[3][3], float q[4])
{
    const float tr = R[0][0] + R[1][1] + R[2][2];
    if (tr > 0.0f) {
        float s = sqrtf(tr + 1.0f) * 2.0f;
        q[0] = 0.25f * s;
        q[1] = (R[2][1] - R[1][2]) / s;
        q[2] = (R[0][2] - R[2][0]) / s;
        q[3] = (R[1][0] - R[0][1]) / s;
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
        float s = sqrtf(1.0f + R[0][0] - R[1][1] - R[2][2]) * 2.0f;
        q[0] = (R[2][1] - R[1][2]) / s;
        q[1] = 0.25f * s;
        q[2] = (R[0][1] + R[1][0]) / s;
        q[3] = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] > R[2][2]) {
        float s = sqrtf(1.0f + R[1][1] - R[0][0] - R[2][2]) * 2.0f;
        q[0] = (R[0][2] - R[2][0]) / s;
        q[1] = (R[0][1] + R[1][0]) / s;
        q[2] = 0.25f * s;
        q[3] = (R[1][2] + R[2][1]) / s;
    } else {
        float s = sqrtf(1.0f + R[2][2] - R[0][0] - R[1][1]) * 2.0f;
        q[0] = (R[1][0] - R[0][1]) / s;
        q[1] = (R[0][2] + R[2][0]) / s;
        q[2] = (R[1][2] + R[2][1]) / s;
        q[3] = 0.25f * s;
    }
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n > 1e-6f) { q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n; }
    else           { q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f; }
}

/**
 * INSLIB's rotation (body FRD -> NED) as this vehicle's (TriSense axes ->
 * pad-ENU). Two fixed changes of basis and no angles:
 *
 *   TriSense -> FRD   diag(+1, -1, -1)   (the library's ComponentsUp mount)
 *   NED -> ENU        East = N row 1, North = N row 0, Up = -(N row 2)
 *
 * Checked in self_test(): standing on the pad the thrust axis must come
 * out as (0, 0, -1), and pointing the board's X axis East must put body X
 * on pad +x.
 */
static void ins_to_pad(const float Rn[3][3], float R[3][3])
{
    for (uint8_t j = 0; j < 3; j++) {
        const float m = (j == 0) ? 1.0f : -1.0f;
        R[0][j] =  Rn[1][j] * m;
        R[1][j] =  Rn[0][j] * m;
        R[2][j] = -Rn[2][j] * m;
    }
}

static Attitude s_att;

/*
 * A gyro offset is a few deg/s at most on an ICM-42688-P (datasheet: ZRO
 * +-0.5 deg/s, plus a little over temperature). A calibration that ends
 * outside +-GYRO_OFF_MAX_DPS - the range of the imu.gyr_off_* parameters -
 * averaged something other than a still gyro: the vehicle moved, or the
 * driver handed out misaligned FIFO data (Voltino_TriSense <= 1.7.0 at
 * 2 kHz). Such an offset must not reach the filter, where it reads as a
 * steady 150 deg/s rotation. Returns false and says so on the console.
 */
static const float GYRO_OFF_MAX_DPS = 10.0f;

static bool gyro_cal_sane(const char *what)
{
    float o[3];
    sensor.imu.getGyroOffset(o[0], o[1], o[2]);
    for (uint8_t i = 0; i < 3; i++) {
        if (!isfinite(o[i]) || fabsf(o[i]) > GYRO_OFF_MAX_DPS) {
            POS_PRINT("# gyro: %s calibration REJECTED - offset %.2f %.2f %.2f deg/s is outside "
                      "+-%.0f deg/s (moved, or misaligned IMU FIFO; FIFO resyncs %lu)\n",
                      what, (double)o[0], (double)o[1], (double)o[2], (double)GYRO_OFF_MAX_DPS,
                      (unsigned long)imu_fifo_resyncs(sensor.imu, 0));
            return false;
        }
    }
    return true;
}

static void attitude_begin(void)
{
    memset(&s_att, 0, sizeof(s_att));
    s_att.R[0][0] = s_att.R[1][1] = s_att.R[2][2] = 1.0f;
    s_att.q[0] = 1.0f;
#if ARIADNA_USE_INSLIB
    TriSenseINSConfig cfg;
    // One epoch per nav_state: 240 Hz, the rate the estimator publishes at.
    // update() is called on every pass of loop() (see there), so the epoch
    // clock is met within a loop pass instead of aliasing against the tick.
    cfg.navRateHz     = (uint16_t)ESTIMATOR_HZ;
    cfg.gnssLatencyMs = 50;            // refined per fix from pos.gps_latency_ms
    cfg.autoZupt      = true;          // switched off at launch, see the loop
#if ARIADNA_IMU_ODR_2K
    if (imu_lib_fifo_safe(sensor.imu, 0)) {
        cfg.imuOdr    = ODR_2KHZ;      // fw 3.35, see ARIADNA_IMU_ODR_2K
    } else {
        POS_PRINT("# IMU: Voltino_TriSense < 1.7.1 cannot calibrate the gyro at 2 kHz - "
                  "staying at 1 kHz (update the library for the 0.5-500 Hz vibration spectrum)\n");
    }
#endif
    ins.setMounting(TriSenseINSMount::ComponentsUp);
    sensor.imu.setAccelOffset(ACC_OFFSET[0], ACC_OFFSET[1], ACC_OFFSET[2]);
    sensor.imu.setAccelScale(ACC_SCALE[0], ACC_SCALE[1], ACC_SCALE[2]);
    ins.setMagCalibration(MAG_HARD_IRON, MAG_SOFT_IRON);
    ins.setDeclination(MAG_DECLINATION_DEG);   // until the first fix sets the WMM position
    ins.begin(cfg);                    // calibrates the gyro: keep the vehicle still
    if (!gyro_cal_sane("boot")) {
        sensor.imu.setGyroOffset(0.0f, 0.0f, 0.0f);   // gyro_saved_check() brings the saved one
        ins.reset();
    }
    // INSLIB set the barometer up for itself (50 Hz, OSR x8, no IIR), which
    // is also what the estimator in section 7 samples at.
#else
    sensor.imu.setAccelOffset(ACC_OFFSET[0], ACC_OFFSET[1], ACC_OFFSET[2]);
    sensor.imu.setAccelScale(ACC_SCALE[0], ACC_SCALE[1], ACC_SCALE[2]);
    fusion.setMagCalibration(MAG_HARD_IRON, MAG_SOFT_IRON);
    sensor.autoCalibrateGyro(1000);
    if (!gyro_cal_sane("boot")) sensor.imu.setGyroOffset(0.0f, 0.0f, 0.0f);
    fusion.initOrientation(200);
#endif
}

// =====================================================================
//  7c. VIBRATION SPECTRUM (fw 3.35)
//
//  Which frequencies the vehicle shakes at, 0.5-500 Hz, logged by the
//  Master for the whole flight. The method and its cost are described in
//  ariadna_vib.h; the split of the work is what matters here:
//
//    core 0   vib_tap(): called by the Voltino driver for every IMU sample
//             INSLIB reads (2 kHz), copies 12 bytes into a ring. Nothing
//             else - no FFT, no bus, no wait.
//    core 1   vib_service() in loop1(): decimation, FFTs, the frame.
//             At most one set of six FFTs per call (~0.6 ms), so the GPS
//             parser beside it never waits long.
//    core 0   sends the frame (2 x 88 B, one per tick) when core 1 has one.
//
//  The tap needs Voltino_TriSense >= 1.7.0 (ICM42688P::setSampleTap()).
//  With an older library the firmware still builds and flies; the analyser just stays off and says
//  so on the console at boot.
// =====================================================================
static vib_t           s_vib;                  // ~33 kB
static volatile bool   s_vib_on    = false;    // set once, after vib_init()
static ariadna_vib_t   s_vib_frame[2];         // core 1 -> core 0
static volatile bool   s_vib_ready = false;
static volatile uint32_t s_vib_dropped = 0;    // frames core 0 had no time to send

static void vib_tap(const float acc_g[3], const float gyr_dps[3], void *ctx)
{
    (void)ctx;
    vib_push(&s_vib, acc_g, gyr_dps);
}

static void vib_begin(void)
{
    const int odr = sensor.imu.getODRHz();
    if (odr < 1000 || odr % 250 != 0) {
        POS_PRINT("# vibration: IMU at %d Hz, analyser off\n", odr);
        return;
    }
    vib_init(&s_vib, (uint16_t)odr);
    if (!vib_install_tap(sensor.imu, &vib_tap, 0)) {
        POS_PRINT("# vibration: Voltino_TriSense has no setSampleTap() - "
                  "update the library to >= 1.7.1; analyser off\n");
        return;
    }
    __atomic_store_n(&s_vib_on, true, __ATOMIC_RELEASE);
    POS_PRINT("# vibration: IMU %d Hz, spectrum 0.5-500 Hz every 0.51 s (core 1)\n", odr);
}

/** Core 1, every pass of loop1(). */
static void vib_core1(void)
{
    if (!__atomic_load_n(&s_vib_on, __ATOMIC_ACQUIRE)) return;
    ariadna_vib_t f[2];
    if (!vib_service(&s_vib, micros(), f)) return;
    if (__atomic_load_n(&s_vib_ready, __ATOMIC_ACQUIRE)) { s_vib_dropped = s_vib_dropped + 1u; return; }
    memcpy(s_vib_frame, f, sizeof(f));
    __atomic_store_n(&s_vib_ready, true, __ATOMIC_RELEASE);
}

/**
 * Put the calibration parameters into force. Core 0 only. The ICM driver
 * and INSLIB just store the numbers, so this costs no bus traffic and is
 * safe between two filter epochs.
 */
static void imu_cal_apply(void)
{
    ACC_OFFSET[0] = PRM(IMU_ACC_OFF_X); ACC_OFFSET[1] = PRM(IMU_ACC_OFF_Y); ACC_OFFSET[2] = PRM(IMU_ACC_OFF_Z);
    ACC_SCALE[0]  = PRM(IMU_ACC_SCL_X); ACC_SCALE[1]  = PRM(IMU_ACC_SCL_Y); ACC_SCALE[2]  = PRM(IMU_ACC_SCL_Z);
    MAG_HARD_IRON[0] = PRM(IMU_MAG_HI_X); MAG_HARD_IRON[1] = PRM(IMU_MAG_HI_Y); MAG_HARD_IRON[2] = PRM(IMU_MAG_HI_Z);
    for (uint8_t r = 0; r < 3; r++)
        for (uint8_t c = 0; c < 3; c++)
            MAG_SOFT_IRON[r][c] = s_params.v[ARIADNA_P_IMU_MAG_SI_00 + 3 * r + c];
    sensor.imu.setAccelOffset(ACC_OFFSET[0], ACC_OFFSET[1], ACC_OFFSET[2]);
    sensor.imu.setAccelScale(ACC_SCALE[0], ACC_SCALE[1], ACC_SCALE[2]);
#if ARIADNA_USE_INSLIB
    ins.setMagCalibration(MAG_HARD_IRON, MAG_SOFT_IRON);
#else
    fusion.setMagCalibration(MAG_HARD_IRON, MAG_SOFT_IRON);
#endif
}

/*
 * GYRO OFFSET: BOOT CALIBRATION VS THE SAVED ONE (fw 3.27)
 *
 * The boot calibration is the better number when the vehicle stood still:
 * a MEMS gyro's zero moves a little from one power-up to the next and with
 * temperature. But it averages whatever the gyro saw for one second, so a
 * vehicle carried, bumped or set down while it booted starts with a wrong
 * offset. Once the saved imu.gyr_off_* have arrived from the Master (a few
 * seconds after boot), they are compared ONCE with the boot result; if any
 * axis differs by more than GYRO_SAVED_TOL_DPS, the saved offset is used.
 * A "Kalibrovat gyro" from the GUI before that skips the check: that result
 * is fresh and the GUI saves it itself. 0/0/0 = never saved = no fallback.
 */
static const float GYRO_SAVED_TOL_DPS = 1.0f;
static bool        s_gyr_checked      = false;

static bool gyro_saved_params_seen(void)
{
    for (uint8_t id = ARIADNA_P_IMU_GYR_OFF_X; id <= ARIADNA_P_IMU_GYR_OFF_Z; id++)
        if (!(s_param_seen[id >> 3] & (uint8_t)(1u << (id & 7)))) return false;
    return true;
}

/** Core 0, on the ground. Returns true when it replaced the boot offset. */
static bool gyro_saved_check(void)
{
    const float sv[3] = { PRM(IMU_GYR_OFF_X), PRM(IMU_GYR_OFF_Y), PRM(IMU_GYR_OFF_Z) };
    if (sv[0] == 0.0f && sv[1] == 0.0f && sv[2] == 0.0f) return false;   // never saved
    // An offset AT the parameter limit was clipped there by the GUI (up to
    // fw 3.35 it clamped and saved whatever the board reported, including the
    // ~-150 deg/s of the misaligned-FIFO calibration). Not a usable fallback.
    for (uint8_t i = 0; i < 3; i++) {
        if (!(fabsf(sv[i]) < GYRO_OFF_MAX_DPS)) {
            POS_PRINT("# gyro: saved offset %.2f %.2f %.2f deg/s is at the +-%.0f limit (clipped bad "
                      "calibration) - ignored; press \"Kalibrovat gyro\" to save a good one\n",
                      (double)sv[0], (double)sv[1], (double)sv[2], (double)GYRO_OFF_MAX_DPS);
            return false;
        }
    }
    float bt[3];
    sensor.imu.getGyroOffset(bt[0], bt[1], bt[2]);
    bool off = false;
    for (uint8_t i = 0; i < 3; i++) off = off || fabsf(bt[i] - sv[i]) > GYRO_SAVED_TOL_DPS;
    if (!off) {
        POS_PRINT("# gyro: boot calibration %.2f %.2f %.2f deg/s agrees with the saved one\n",
                  (double)bt[0], (double)bt[1], (double)bt[2]);
        return false;
    }
    sensor.imu.setGyroOffset(sv[0], sv[1], sv[2]);
#if ARIADNA_USE_INSLIB
    ins.reset();                       // restart the filter on the corrected rates
#else
    fusion.initOrientation(200);
#endif
    POS_PRINT("# gyro: boot calibration %.2f %.2f %.2f deg/s is > %.1f deg/s from the saved "
              "%.2f %.2f %.2f (moved while booting?) - using the saved one\n",
              (double)bt[0], (double)bt[1], (double)bt[2], (double)GYRO_SAVED_TOL_DPS,
              (double)sv[0], (double)sv[1], (double)sv[2]);
    return true;
}

/** Returns false when the new calibration was rejected and the old offset kept. */
static bool attitude_recalibrate(void)
{
    float prev[3];
    sensor.imu.getGyroOffset(prev[0], prev[1], prev[2]);
    sensor.autoCalibrateGyro(1000);
    const bool ok = gyro_cal_sane("requested");
    if (!ok) sensor.imu.setGyroOffset(prev[0], prev[1], prev[2]);
#if ARIADNA_USE_INSLIB
    ins.reset();
#else
    fusion.initOrientation(200);
#endif
    return ok;
}

/**
 * `in_flight` is the Master's word that the vehicle has left the pad. From
 * then until it is down, nothing may level the attitude against the
 * accelerometer or pin the velocity to zero: a vehicle at terminal
 * velocity reads exactly 1 g with a quiet gyro.
 */
static void attitude_update(bool in_flight)
{
    static bool was_in_flight = false;
#if ARIADNA_USE_INSLIB
    if (in_flight != was_in_flight) ins.setAutoZupt(!in_flight);
    was_in_flight = in_flight;
    s_att.fresh = ins.update();
    // Called on every pass of loop(): only an epoch has anything new to read.
    if (!s_att.fresh) return;

    float Rn[3][3];
    if (ins.getRotationMatrix(Rn)) {
        ins_to_pad(Rn, s_att.R);
        quat_from_matrix(s_att.R, s_att.q);
    }
    float wr = 0.0f, wp = 0.0f, wy = 0.0f;
    if (ins.getAngularRate(wr, wp, wy)) {
        // FRD -> TriSense axes is the same diag(+1, -1, -1)
        const float wb[3] = { wr * (float)DEG_TO_RAD, -wp * (float)DEG_TO_RAD,
                              -wy * (float)DEG_TO_RAD };
        rotate(s_att.R, wb, s_att.w_pad);
        s_att.w_abs = fabsf(wr) + fabsf(wp) + fabsf(wy);
    }
    float an = 0.0f, ae = 0.0f, ad = 0.0f;
    if (ins.getAccelerationNED(an, ae, ad)) {
        s_att.a_pad[0] = ae;  s_att.a_pad[1] = an;  s_att.a_pad[2] = -ad;
        s_att.a_valid = true;
    }
    (void)ins.getRPY(s_att.roll, s_att.pitch, s_att.heading);
    s_att.hz = (float)ins.getEpochRateHz();
#else
    if (in_flight != was_in_flight) {
        // Gyro only in flight. The gyro was calibrated on the pad and the
        // whole flight is under a minute; what the accelerometer would
        // "correct" up there is not an error.
        if (in_flight && PRM(POS_ATT_FREEZE) > 0.5f) fusion.setMaxGains(0.0f, 0.0f);
        else                                         fusion.setMaxGains(0.1f, 0.05f);
    }
    s_att.fresh = fusion.update();
    was_in_flight = in_flight;
    if (!s_att.fresh) return;
    fusion.getOrientationDegrees(s_att.roll, s_att.pitch, s_att.heading);
    build_rotation(s_att.roll, s_att.pitch, s_att.heading, s_att.R);
    build_quaternion(s_att.roll, s_att.pitch, s_att.heading, s_att.q);
    // Gyro rates straight from the sensor, ROTATED, never differentiated.
    const float g_body[3] = { (float)fusion.lastGx * (float)DEG_TO_RAD,
                              (float)fusion.lastGy * (float)DEG_TO_RAD,
                              (float)fusion.lastGz * (float)DEG_TO_RAD };
    rotate(s_att.R, g_body, s_att.w_pad);
    s_att.w_abs = fabsf((float)fusion.lastGx) + fabsf((float)fusion.lastGy) +
                  fabsf((float)fusion.lastGz);
    // Body-frame linear acceleration (yaw independent by construction),
    // rotated by the SAME matrix that produces u and w.
    float ab[3];
    fusion.getLinearAcceleration(ab[0], ab[1], ab[2], ACCEL_UNIT_MS2);
    rotate(s_att.R, ab, s_att.a_pad);
    s_att.a_valid = s_att.fresh || s_att.a_valid;
    s_att.hz = fusion.getActualFusionHz();
#endif
    was_in_flight = in_flight;
}

static float accel_magnitude_g(void)
{
    if (!s_att.a_valid) return 1.0f;               // assume 1 g rather than 0
    const float fx = s_att.a_pad[0], fy = s_att.a_pad[1];
    const float fz = s_att.a_pad[2] + 9.80665f;   // gravity back in (up +)
    return sqrtf(fx * fx + fy * fy + fz * fz) * (1.0f / 9.80665f);
}

// =====================================================================
//  8. LINK
// =====================================================================
static ariadna_rx_t           s_rx;
static ariadna_master_state_t s_master;
static bool                   s_have_master = false;
static uint32_t               s_master_us   = 0;

// DMA-fed transmit. A 90-byte nav_state frame is nearly three times the
// UART's hardware FIFO, so a blocking write would spin for 1.26 ms every
// 10 ms — 12.6 % of this core. See ../common/ariadna_uart_dma.h.
static ariadna_uart_tx_t s_tx;

static void link_send(uint8_t type, const void *payload, uint8_t len)
{
    ariadna_uart_tx_send(&s_tx, MASTER_PORT, type, payload, len);
}

// Commands arrive from the Master. Anything that touches a sensor is
// deferred to core 0 through a flag rather than executed here — core 1
// must never touch the I2C or SPI bus.
static volatile bool s_req_pad_ref  = false;
static volatile bool s_req_cal_gyro = false;

static void handle_command(const ariadna_cmd_t *c)
{
    switch (c->cmd) {
    case ARIADNA_CMD_SET_PAD_REF: s_req_pad_ref  = true; break;
    case ARIADNA_CMD_CAL_GYRO:    s_req_cal_gyro = true; break;
    case ARIADNA_CMD_REBOOT:
        if ((c->arg == 0 || c->arg == 1) &&
            (!s_have_master || s_master.state < ARIADNA_STATE_ASCENT ||
             s_master.state > ARIADNA_STATE_GUIDANCE)) {
            delay(20);
            watchdog_enable(1, 1);
            while (1) { }
        }
        break;
    default: break;
    }
}

/** One parameter from the Master. Ground only; never under a flight. */
static volatile bool s_cal_dirty = false;    // an imu.* / pos.pad_* parameter changed

static void param_receive(const ariadna_param_pkt_t *p)
{
    if (s_have_master && s_master.state >= ARIADNA_STATE_ASCENT &&
        s_master.state <= ARIADNA_STATE_LANDED) return;
    if (p->count != ARIADNA_PARAM_COUNT || p->id >= ARIADNA_PARAM_ID_MAX) return;
    const float before = s_params.v[p->id];
    if (!ariadna_param_set(&s_params, p->id, p->value)) return;
    if (s_params.v[p->id] != before && p->id >= ARIADNA_P_IMU_ACC_OFF_X &&
        p->id <= ARIADNA_P_POS_PAD_LON)
        s_cal_dirty = true;       // applied by core 0, which owns the sensors
    const uint8_t bit = (uint8_t)(1u << (p->id & 7));
    if (!(s_param_seen[p->id >> 3] & bit)) {
        s_param_seen[p->id >> 3] |= bit;
        s_params_seen_n = (uint8_t)(s_params_seen_n + 1);
    }
}

static void link_poll(void)
{
    while (MASTER_PORT.available()) {
        const uint8_t *pl = nullptr;
        uint8_t len = 0;
        uint8_t type = ariadna_rx_byte(&s_rx, (uint8_t)MASTER_PORT.read(), &pl, &len);
        if (!type) continue;

        switch (type) {
        case ARIADNA_PKT_MASTER_STATE: {
            ariadna_master_state_t m;
            if (!ariadna_unpack(pl, len, &m, sizeof(m))) break;
            s_master      = m;
            s_master_us   = micros();
            s_have_master = true;
            break;
        }
        case ARIADNA_PKT_CMD: {
            ariadna_cmd_t c;
            if (!ariadna_unpack(pl, len, &c, sizeof(c))) break;
            handle_command(&c);
            break;
        }
        case ARIADNA_PKT_PARAM: {
            ariadna_param_pkt_t pp;
            if (ariadna_unpack(pl, len, &pp, sizeof(pp))) param_receive(&pp);
            break;
        }
        default: break;
        }
    }
}

// =====================================================================
//  8b. HIL (HARDWARE-IN-THE-LOOP) USB SENSOR INJECTION
//
//  When the diagnostic GUI connects to this board's USB CDC port and
//  streams ARIADNA_PKT_HIL_IN frames (ariadna_hil.h), the estimator runs
//  its real Kalman filter, UWB solver, lidar leg gate and ZUPT on the
//  synthetic measurements instead of physical I2C/SPI/UART sensors.
//
//  In a real flight no USB host is attached, so `if (!Serial)` returns in
//  one branch with zero overhead. Cannot be entered during a real flight,
//  and automatically exits back to physical sensors after
//  ARIADNA_HIL_TIMEOUT_MS without frames or when USB closes.
// =====================================================================
static ariadna_hil_rx_t s_hil_rx;
static ariadna_hil_in_t s_hil_pkt;
static bool             s_hil_active          = false;
static uint32_t         s_hil_last_ms         = 0;
static uint32_t         s_hil_pkt_count       = 0;
static uint32_t         s_hil_rate_ms         = 0;
static uint32_t         s_hil_rate_n          = 0;
static float            s_hil_hz              = 0.0f;
static bool             s_hil_baro_pending    = false;
static bool             s_hil_gps_pending     = false;
static bool             s_hil_uwb_pending     = false;
static bool             s_hil_pad_ref_pending = false;
static bool             s_hil_reset_pending   = false;
static GpsFix           s_hil_gps;
static bool             s_hil_have_gps        = false;
static RangeFix         s_hil_lidar_fix;
static uint16_t         s_hil_lidar_strength  = 0;
static bool             s_hil_lidar_fresh     = false;
static uint8_t          s_hil_uwb_fresh_n     = 0;
static uint32_t         s_hil_uwb_last_ms     = 0;
static float            s_hil_temp_c          = 20.0f;

static void hil_exit(void)
{
    if (!s_hil_active) return;
    s_hil_active          = false;
    s_hil_baro_pending    = false;
    s_hil_gps_pending     = false;
    s_hil_uwb_pending     = false;
    s_hil_pad_ref_pending = false;
    s_hil_reset_pending   = false;
    s_hil_have_gps        = false;
    s_hil_lidar_fresh     = false;
    s_hil_lidar_fix.valid = false;
    s_hil_uwb_fresh_n     = 0;
    s_hil_uwb_last_ms     = 0;
    s_hil_hz              = 0.0f;
    // Reset estimator and restore any surveyed fixed pad origin from params.
    s_est.begin();
    memset(&s_uwb_fix, 0, sizeof(s_uwb_fix));
    s_cal_dirty = true;
}

static void hil_usb_poll(bool in_flight_now)
{
    if (!Serial) {
        if (s_hil_active) hil_exit();
        return;
    }

    uint16_t budget = 256;
    while (budget-- && Serial.available()) {
        ariadna_hil_in_t pkt;
        const ariadna_hil_rx_event_t ev =
            ariadna_hil_rx_byte(&s_hil_rx, (uint8_t)Serial.read(), &pkt);
        if (ev == ARIADNA_HIL_RX_NONE) continue;

        if (ev == ARIADNA_HIL_RX_HELLO) {
            if (Serial.availableForWrite() > 64)
                Serial.printf("I DAIDALOS_POS %d HIL 1\n", ARIADNA_FW_VERSION);
            continue;
        }
        if (ev == ARIADNA_HIL_RX_STOP) {
            hil_exit();
            if (Serial.availableForWrite() > 32) Serial.print("OK HIL 0\n");
            continue;
        }
        if (ev == ARIADNA_HIL_RX_STATUS) {
            if (Serial.availableForWrite() > 64)
                Serial.printf("OK HIL STATUS %d %lu\n",
                              s_hil_active ? 1 : 0, (unsigned long)s_hil_pkt_count);
            continue;
        }
        if (ev == ARIADNA_HIL_RX_PKT) {
            // Never allow HIL to hijack an actual in-progress real flight.
            if (!s_hil_active && in_flight_now) continue;

            ariadna_hil_imu_out_t imu;
            if (!ariadna_hil_apply_imu(&pkt, &imu)) continue;

            s_hil_pkt = pkt;
            const uint32_t now_ms = millis();
            s_hil_last_ms = now_ms ? now_ms : 1u;
            if (!s_hil_active) {
                s_hil_active      = true;
                s_hil_pkt_count   = 0;
                s_hil_rate_ms     = now_ms;
                s_hil_rate_n      = 0;
                s_hil_hz          = 100.0f;
                s_hil_have_gps    = false;
                s_hil_uwb_fresh_n = 0;
                s_hil_uwb_last_ms = 0;
            }
            s_hil_pkt_count++;
            s_hil_rate_n++;
            if ((uint32_t)(now_ms - s_hil_rate_ms) >= 500u) {
                const float dt_s = (float)(uint32_t)(now_ms - s_hil_rate_ms) * 1e-3f;
                if (dt_s > 0.0f) s_hil_hz = (float)s_hil_rate_n / dt_s;
                s_hil_rate_ms = now_ms;
                s_hil_rate_n  = 0;
            }

            memcpy(s_att.R, imu.R, sizeof(s_att.R));
            memcpy(s_att.q, imu.q, sizeof(s_att.q));
            memcpy(s_att.w_pad, imu.w_pad, sizeof(s_att.w_pad));
            memcpy(s_att.a_pad, imu.a_pad, sizeof(s_att.a_pad));
            s_att.w_abs   = imu.w_abs;
            s_att.a_valid = true;
            s_att.roll    = imu.roll;
            s_att.pitch   = imu.pitch;
            s_att.heading = imu.heading;
            s_att.hz      = s_hil_hz;
            s_att.fresh   = true;
            s_sensor_ok  |= ARIADNA_SENS_IMU | ARIADNA_SENS_MAG;

            s_hil_temp_c = (float)pkt.temp_c_x10 * 0.1f;

            if (pkt.flags & ARIADNA_HIL_RESET_EST)   s_hil_reset_pending   = true;
            if (pkt.flags & ARIADNA_HIL_SET_PAD_REF) s_hil_pad_ref_pending = true;
            if (pkt.flags & ARIADNA_HIL_BARO_FRESH)  s_hil_baro_pending    = true;
            if (pkt.flags & ARIADNA_HIL_GPS_FRESH) {
                s_hil_gps.lat_1e7  = pkt.gps_lat_1e7;
                s_hil_gps.lon_1e7  = pkt.gps_lon_1e7;
                s_hil_gps.alt_msl  = pkt.gps_alt_msl;
                s_hil_gps.vel_e    = (float)pkt.gps_ve_cms * 0.01f;
                s_hil_gps.vel_n    = (float)pkt.gps_vn_cms * 0.01f;
                s_hil_gps.sats     = pkt.gps_sats;
                s_hil_gps.fix      = pkt.gps_fix;
                s_hil_gps.hdop_x10 = pkt.gps_hdop_x10;
                s_hil_gps.t_ms     = now_ms;
                s_hil_gps.rx_ms    = now_ms ? now_ms : 1u;
                s_hil_gps.sentences++;
                s_hil_gps.valid    = (pkt.gps_fix >= 2);
                if (s_hil_gps.valid) s_hil_gps.fix_ms = now_ms ? now_ms : 1u;
                s_hil_have_gps     = true;
                s_hil_gps_pending  = true;
            }
            {
                const float rm = (float)pkt.lidar_mm * 0.001f;
                const bool qual_ok = pkt.lidar_strength >= TFLUNA_MIN_SIGNAL &&
                                     pkt.lidar_strength != TFLUNA_SIGNAL_SATURATED;
                const bool ok = (pkt.flags & ARIADNA_HIL_LIDAR_VALID) != 0 &&
                                qual_ok &&
                                pkt.lidar_mm >= 200u && pkt.lidar_mm <= 8000u;
                s_hil_lidar_fix.range_m = rm;
                s_hil_lidar_fix.sigma_m = 0.05f + 0.01f * rm;
                s_hil_lidar_fix.t_ms    = now_ms;
                s_hil_lidar_fix.valid   = ok;
                s_hil_lidar_strength    = pkt.lidar_strength;
                s_hil_lidar_fresh       = true;
            }
            if (pkt.flags & ARIADNA_HIL_UWB_FRESH) {
                s_hil_uwb_pending = true;
            }
        }
    }

    if (s_hil_active && (uint32_t)(millis() - s_hil_last_ms) > ARIADNA_HIL_TIMEOUT_MS) {
        hil_exit();
    }
}

// =====================================================================
//  9. ANNUNCIATOR
//
//  One WS2812 on the XIAO, saying what this board thinks of itself.
//
//  The Master's LED reports the MISSION state. This one reports the
//  NAVIGATION state, and they are different questions: the mission can be
//  perfectly ready to arm while the estimator has no pad reference, and
//  nothing on the Master's LED would show it.
//
//  Read the colour, then count the flashes:
//
//    solid blue        booting
//    red, 1 flash      self test failed, or the IMU is not talking
//    red, 2 flashes    no barometer — the vertical channel has no
//                      absolute reference and the vehicle cannot fly
//    amber slow        alive, but no pad reference yet: the Master has
//                      not sent SET_PAD_REF, so px/py/pz mean nothing
//    yellow, 3 flashes the barometer trim has hit its clamp: UWB and the
//                      pad reference disagree about where the ground is
//                      by more than a barometer drifts. Re-measure the
//                      anchor survey BEFORE flying.
//    magenta slow      pad reference taken, still waiting for a GPS fix
//                      and with no UWB — dead reckoning only
//    cyan slow         navigating on GPS
//    green pulse       navigating on GPS, UWB constellation alive
//    green solid       UWB fixes are being ACCEPTED by the filter. This
//                      is the one to wait for before arming: it means
//                      the vehicle knows where the pad is to a decimetre.
//
//  The distinction between the last two is the one worth understanding
//  from behind the safety line. A pulsing green says the anchors are
//  powered; a solid green says they are powered, surveyed correctly, and
//  agreeing with the rest of the navigation solution.
// =====================================================================
static ariadna_rgb_t s_rgb;

// Dim on purpose. This LED is read from a few metres away in daylight,
// and full brightness on a WS2812 is both blinding at night and a
// noticeable current draw next to the sensors it sits beside.
static const uint8_t POS_RGB_BRIGHTNESS = 60;

/**
 * Choose the annunciator's message from the flags that were just built.
 *
 * Driven from the nav_state flags rather than from the estimator
 * directly, so that what the LED says and what the vehicle transmits
 * cannot disagree. If the LED is green, the packet said VALID.
 */
static void annunciate(uint16_t nav_flags, uint32_t now_ms)
{
    (void)now_ms;

    if ((!s_post_pass && !s_hil_active) || !(nav_flags & ARIADNA_NAV_IMU_OK)) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_RED, ARIADNA_PAT_BLINK_N, 1);
        return;
    }
    if (!(nav_flags & ARIADNA_NAV_BARO_OK)) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_RED, ARIADNA_PAT_BLINK_N, 2);
        return;
    }
    if (!(nav_flags & ARIADNA_NAV_PAD_REF)) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_AMBER, ARIADNA_PAT_SLOW, 0);
        return;
    }
    // Ranked ABOVE the healthy states on purpose. A saturated barometer
    // trim means UWB and the pad reference disagree about where the
    // ground is by more than a barometer drifts — a survey error, which
    // is fixable now and not fixable once the vehicle has left the rail.
    // It must not be hidden behind a reassuring green.
    if (s_est.baro_trim_saturated()) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_YELLOW, ARIADNA_PAT_BLINK_N, 3);
        return;
    }
    if (nav_flags & ARIADNA_NAV_UWB_AIDED) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_GREEN, ARIADNA_PAT_SOLID, 0);
        return;
    }
    if (nav_flags & ARIADNA_NAV_UWB_OK) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_GREEN, ARIADNA_PAT_PULSE, 0);
        return;
    }
    if (nav_flags & ARIADNA_NAV_GPS_AIDED) {
        ariadna_rgb_set(&s_rgb, ARIADNA_C_CYAN, ARIADNA_PAT_SLOW, 0);
        return;
    }
    ariadna_rgb_set(&s_rgb, ARIADNA_C_MAGENTA, ARIADNA_PAT_SLOW, 0);
}

// =====================================================================
//  10. SENSOR INITIALISATION
// =====================================================================
static bool sensors_begin(void)
{
    // Route both buses to the flight harness pins BEFORE begin(). The
    // arduino-pico core latches the pin mapping at begin(), and
    // TriSense::beginAll() calls wire.begin()/SPI.begin() internally with
    // no pin arguments — so it inherits whatever is configured here.
    //
    // SENSOR_I2C, not Wire: D4/D5 are GPIO6/7, which only the RP2350's
    // SECOND I2C block can reach. Wire is i2c0, refuses those pins, and
    // the barometer and magnetometer were never found.
    SENSOR_I2C.setSDA(PIN_I2C_SDA);
    SENSOR_I2C.setSCL(PIN_I2C_SCL);

    SPI.setSCK(PIN_SPI_SCK);
    SPI.setRX(PIN_SPI_MISO);
    SPI.setTX(PIN_SPI_MOSI);

    // Hybrid: the IMU on SPI at 10 MHz where the bandwidth matters, the
    // barometer and magnetometer on I2C where it does not.
    //
    // THE IMU'S SPI BUS IS ITS OWN. The module drives SCK and MOSI itself
    // whenever the IMU is not selected, so nothing else may sit on those
    // wires, and the MCU must not drive them between transfers either —
    // releasing SCK/MOSI between transfers is the TriSense library's job.
    // A library that keeps them driven leaves two drivers fighting (tens
    // of mA, and switching noise next to the barometer).
    bool ok = sensor.beginAll(MODE_HYBRID, PIN_TRISENSE_CS, TRISENSE_SPI_HZ, SENSOR_I2C);

    // 400 kHz, not the core's 100 kHz default, which beginAll() leaves in
    // place. The UWB tag's 74-byte frame shares this bus and takes 1.7 ms
    // at 400 kHz against 6.8 ms at 100 kHz — on the core that runs the
    // 240 Hz estimator. The BMP580, the AK09918C and the TF Luna are all
    // fast-mode parts.
    //
    // The timeout bounds every transaction on this bus: a tag that hangs
    // with SCL stretched, or a stuck slave, costs at most 10 ms and
    // resets the I2C block, instead of stalling core 0.
    SENSOR_I2C.setClock(400000);
    SENSOR_I2C.setTimeout(10, true);

    s_sensor_ok = 0;
    if (ok) s_sensor_ok |= ARIADNA_SENS_IMU | ARIADNA_SENS_BARO | ARIADNA_SENS_MAG;

    // ---- IMU ranges --------------------------------------------------
    // 16 g and 2000 dps. A landing motor pulls several g and a tumbling
    // recovery spins fast; a saturated sensor is a lost solution, and the
    // resolution given up is far cheaper than the clipping avoided.
    sensor.imu.setAccelFS(AFS_16G);
    sensor.imu.setGyroFS(GFS_2000DPS);
    sensor.imu.setFIFOMode(FIFO_16BIT);

    // ---- barometer ---------------------------------------------------
    // The highest output rate the BMP580 has, 240 Hz, and therefore the
    // oversampling that rate allows: OSR_P x2 with OSR_T x1. Not every pair
    // is possible. The datasheet's table 7 (BST-BMP580-DS004, "maximum
    // nominal ODR setting per OSR settings in NORMAL mode") caps 240 Hz at
    // OSR_P x2; the x16 this used to ask for is good for 80 Hz at most. An
    // impossible pair is NOT refused — the part keeps the ODR, quietly drops
    // BOTH oversampling rates to x1 and clears OSR_EFF.odr_is_valid — so the
    // old setting was in fact flying at x1/x1 while the comments here
    // described x16.
    //
    // The IIR stays mild: at 240 Hz IIR_3 averages over a few samples, which
    // buys back most of the oversampling, while the estimator in section 7
    // is already a filter, and filtering twice adds phase lag that the
    // vertical channel then has to fight. Anything past IIR_3 here shows up
    // as lag in vz.
    //
    // Voltino_TriSense 1.6: configure() writes OSR and ODR from STANDBY, the
    // order the datasheet asks for, and reports odr_is_valid - the bit the
    // part clears when it cannot meet the requested rate and silently runs
    // at something else. The IIR is likewise written from STANDBY by the
    // library now. With ARIADNA_USE_INSLIB the INS re-configures the
    // barometer for itself afterwards (50 Hz, x8, no IIR).
    sensor.bmp.setIIRFilter(BMP580_IIR_3, BMP580_IIR_OFF);
    if (!sensor.bmp.configure(BMP580_OSR_x2, BMP580_OSR_x1, BMP580_ODR_240Hz)) {
        POS_PRINT("# BMP580 refused 240 Hz at OSR x2/x1 - running at its effective rate\n");
    }

    // ---- fusion ------------------------------------------------------
    // No axis remap: the attitude stays in the TriSense's own axes and the
    // mounting (board -Y = nose) is expressed by BODY_NOSE_AXIS /
    // BODY_THRUST_AXIS in section 6, the same as on the INSLIB path.
    fusion.setMountOrientation(ORIENTATION_Z_UP);

    // Learn gyro drift continuously. The descent is long enough for a
    // fixed boot-time offset to go stale, and a rate offset feeds straight
    // into the Navigation MCU's inner loop.
    fusion.setDynamicGyroBias(true, 0.0001f);
    fusion.setMaxGyroBias(5.0f);

    // Magnetic declination for the pad. Update for your launch site — this
    // is the value for central Bohemia in 2026.
    fusion.setDeclination(MAG_DECLINATION_DEG);

    // A rocket under thrust is not in a 1 g field, so accelerometer-based
    // levelling must be OFF whenever the vehicle is accelerating. The
    // Gaussian gain does exactly that: full trust at 1 g, none away from
    // it. This is what keeps a 10 g boost from tipping the attitude
    // estimate over.
    fusion.setAccelGaussian(1.0f, 0.05f);
    fusion.setMaxGains(0.1f, 0.05f);

    return ok;
}

// =====================================================================
//  11. SELF TEST
//
//  What can honestly be checked without a bench: the arithmetic, and
//  whether the sensors answered. The conventions cannot be checked here —
//  see the warning in section 6.
// =====================================================================
static bool self_test(void)
{
    bool ok = true;

    // ---- INSLIB frame conversion (section 7b) ----
    // A sign error here mirrors an axis for the whole flight, so it is
    // checked whichever attitude source is compiled in.
    {
        // ON THE PAD: board -Y up, board X to the North. INSLIB's body is
        // FRD = (X, -Y, -Z) of the board, so FRD x = North, FRD y (= -Y,
        // the nose) = Up = NED (0,0,-1), FRD z = x cross y = East. The
        // columns of R_nb are those three. The thrust axis must point DOWN,
        // the nose UP, body X North.
        const float PAD[3][3] = { { 1, 0, 0 }, { 0, 0, 1 }, { 0, -1, 0 } };
        float R[3][3], v[3], q[4], vq[3], nz[3];
        ins_to_pad(PAD, R);
        rotate(R, BODY_THRUST_AXIS, v);
        rotate(R, BODY_NOSE_AXIS, nz);
        const float bx[3] = { 1.0f, 0.0f, 0.0f };
        float n[3];
        rotate(R, bx, n);
        if (fabsf(v[2] + 1.0f) > 1e-5f || fabsf(nz[2] - 1.0f) > 1e-5f ||
            fabsf(n[1] - 1.0f) > 1e-5f || fabsf(n[0]) > 1e-5f) {
            POS_PRINT("POST ins_to_pad pad: u=(%.2f %.2f %.2f) x=(%.2f %.2f %.2f)\n",
                      v[0], v[1], v[2], n[0], n[1], n[2]);
            ok = false;
        }
        // LANDING: flipped 180 deg about body X (board +Y up). u must point UP.
        const float LAND[3][3] = { { 1, 0, 0 }, { 0, 0, -1 }, { 0, 1, 0 } };
        ins_to_pad(LAND, R);
        rotate(R, BODY_THRUST_AXIS, v);
        if (fabsf(v[2] - 1.0f) > 1e-5f) {
            POS_PRINT("POST ins_to_pad landing: u=(%.2f %.2f %.2f) want (0 0 1)\n", v[0], v[1], v[2]);
            ok = false;
        }
        // Yawed 90 deg clockwise seen from above (heading East): body X is
        // East in NED, and must come out as pad +x.
        const float Y90[3][3] = { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, 1 } };
        ins_to_pad(Y90, R);
        rotate(R, bx, n);
        if (fabsf(n[0] - 1.0f) > 1e-5f || fabsf(n[1]) > 1e-5f) {
            POS_PRINT("POST ins_to_pad east: x=(%.2f %.2f %.2f)\n", n[0], n[1], n[2]);
            ok = false;
        }
        // The result must be a proper rotation, and the quaternion built
        // from it must be the same rotation.
        const float det = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
                        - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
                        + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
        quat_from_matrix(R, q);
        const float t[3] = { 0.3f, -0.5f, 0.8f };
        rotate(R, t, v);
        rotate_q(q, t, vq);
        if (fabsf(det - 1.0f) > 1e-4f || fabsf(v[0] - vq[0]) > 1e-4f ||
            fabsf(v[1] - vq[1]) > 1e-4f || fabsf(v[2] - vq[2]) > 1e-4f) {
            POS_PRINT("POST ins_to_pad: det %.4f, matrix and quaternion disagree\n", det);
            ok = false;
        }
    }

    // --- rotation matrix -----------------------------------------------
    float R[3][3], u[3];

    // On the pad: board rolled -90 deg about X (board -Y up), X to the
    // North. The thrust axis (board +Y) must map to pad -Z.
    build_rotation(-90.0f, 0.0f, 0.0f, R);
    rotate(R, BODY_THRUST_AXIS, u);
    if (fabsf(u[0]) > 1e-4f || fabsf(u[1]) > 1e-4f || fabsf(u[2] + 1.0f) > 1e-4f) {
        POS_PRINT("POST rot pad u=(%.3f %.3f %.3f) want (0 0 -1)\n", u[0], u[1], u[2]);
        ok = false;
    }

    // The matrix must stay orthonormal at an arbitrary attitude, or the
    // unit vector the Navigation MCU sanity-checks will drift out of range.
    build_rotation(23.0f, -17.0f, 200.0f, R);
    for (int i = 0; i < 3; i++) {
        float n2 = R[i][0] * R[i][0] + R[i][1] * R[i][1] + R[i][2] * R[i][2];
        if (fabsf(n2 - 1.0f) > 1e-4f) {
            POS_PRINT("POST rot row %d norm %.5f\n", i, n2);
            ok = false;
        }
    }
    rotate(R, BODY_THRUST_AXIS, u);
    {
        float n2 = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
        if (fabsf(n2 - 1.0f) > 1e-4f) {
            POS_PRINT("POST thrust axis norm %.5f\n", n2);
            ok = false;
        }
    }

    // --- quaternion agrees with the matrix -------------------------------
    // These two are built from the same angles by different arithmetic and
    // are shipped side by side in every packet. If they ever disagree, one
    // of the two things the Navigation MCU reads is a lie, so it is
    // checked rather than assumed. A test vector off every axis catches a
    // sign error that a symmetric one would hide.
    {
        const float v[3] = { 0.37f, -0.61f, 0.70f };
        const float angles[3][3] = {
            {  0.0f,   0.0f,   0.0f },
            { 23.0f, -17.0f, 200.0f },
            {-11.0f,  40.0f,  95.0f }
        };
        for (int i = 0; i < 3; i++) {
            float Rq[3][3], qq[4], a[3], b[3];
            build_rotation(angles[i][0], angles[i][1], angles[i][2], Rq);
            build_quaternion(angles[i][0], angles[i][1], angles[i][2], qq);
            rotate(Rq, v, a);
            rotate_q(qq, v, b);
            for (int k = 0; k < 3; k++) {
                if (fabsf(a[k] - b[k]) > 1e-3f) {
                    POS_PRINT("POST quat/matrix case %d axis %d: %.4f vs %.4f\n",
                              i, k, a[k], b[k]);
                    ok = false;
                }
            }
            float n2 = qq[0]*qq[0] + qq[1]*qq[1] + qq[2]*qq[2] + qq[3]*qq[3];
            if (fabsf(n2 - 1.0f) > 1e-4f) {
                POS_PRINT("POST quat norm %.5f\n", n2);
                ok = false;
            }
        }
    }

    // --- barometric conversion ------------------------------------------
    {
        Estimator e;
        e.begin();
        e.set_pad_reference(100000.0f, nullptr);
        if (fabsf(e.baro_altitude(100000.0f)) > 0.05f) {
            POS_PRINT("POST baro at pad %.3f m\n", e.baro_altitude(100000.0f));
            ok = false;
        }
        // Lower pressure must read HIGHER. A sign error here inverts the
        // entire flight.
        if (!(e.baro_altitude(99000.0f) > 5.0f)) {
            POS_PRINT("POST baro sign %.2f\n", e.baro_altitude(99000.0f));
            ok = false;
        }
        // Roughly 8.4 m per hPa near sea level.
        float d = e.baro_altitude(99000.0f);
        if (d < 75.0f || d > 95.0f) {
            POS_PRINT("POST baro scale %.2f m for 10 hPa\n", d);
            ok = false;
        }
    }

    // --- vertical filter learns the bias on the pad ----------------------
    //
    // The pad configuration exactly: sitting still at zero altitude, the
    // barometer agreeing, ZUPT running, and an accelerometer reading a
    // constant 0.4 m/s^2 that is not there. Twenty seconds later the
    // filter must have attributed all of it to bias and none of it to
    // motion.
    //
    // It is worth understanding why ZUPT is in this test rather than left
    // out for simplicity. With only the barometer, position is the sole
    // measurement, and a constant bias and a slowly growing velocity
    // explain a position error almost equally well — the two states are
    // barely separable, and the same run takes over two minutes to reach
    // this accuracy. A velocity measurement breaks the degeneracy
    // directly, which is what makes standstill the one condition where
    // accelerometer bias is genuinely observable. This test would pass
    // eventually without ZUPT; the vehicle would not wait.
    {
        Estimator e;
        e.begin();
        e.set_pad_reference(100000.0f, nullptr);
        const float dt    = 1.0f / (float)ESTIMATOR_HZ;
        const int   every = (int)(ESTIMATOR_HZ / BARO_HZ);
        for (int i = 0; i < (int)ESTIMATOR_HZ * 20; i++) {
            e.predict(dt, 0.0f, 0.0f, 0.4f);
            if ((i % every) == 0) {
                // on the pad, so the datum is 0; a synthetic clock, as
                // everywhere else the filter is driven off the board
                e.fuse_baro(0.0f, (uint32_t)(i * 1000 / (int)ESTIMATOR_HZ) + 1u);
                e.fuse_zupt();
            }
        }

        if (fabsf(e.pz()) > 0.5f) {
            POS_PRINT("POST filter pz %.2f want 0\n", e.pz());
            ok = false;
        }
        if (fabsf(e.vz()) > 0.05f) {
            POS_PRINT("POST filter vz %.3f want 0\n", e.vz());
            ok = false;
        }
        if (fabsf(e.bias_z() - 0.4f) > 0.1f) {
            POS_PRINT("POST filter bias %.3f want 0.4\n", e.bias_z());
            ok = false;
        }
    }

    // --- the barometer re-anchor breaks a gate lockout -------------------
    //
    // A vertical channel that has drifted far enough to gate the
    // barometer out would otherwise stay drifted forever, dead reckoning
    // to the ground on a confident wrong altitude. Force exactly that
    // and confirm the filter gives way to the sensor.
    {
        Estimator e;
        e.begin();
        e.set_pad_reference(100000.0f, nullptr);

        // 200 m of disagreement is far outside any gate.
        const int every = (int)(ESTIMATOR_HZ / BARO_HZ);
        for (int i = 0; i < (int)ESTIMATOR_HZ * 3; i++) {
            e.predict(1.0f / (float)ESTIMATOR_HZ, 0.0f, 0.0f, 0.0f);
            if ((i % every) == 0)
                e.fuse_baro(200.0f, (uint32_t)(i * 1000 / (int)ESTIMATOR_HZ) + 1u);
        }

        if (fabsf(e.pz() - 200.0f) > 5.0f) {
            POS_PRINT("POST baro re-anchor failed: pz %.2f want 200\n", e.pz());
            ok = false;
        }
    }

    // --- horizontal channel holds a GPS position -------------------------
    // The capability the old estimator did not have at all, so it is worth
    // checking that it exists rather than only that it is well tuned.
    // Origin at the pad, then a fix 50 m East and 20 m North held steady:
    // the filter must converge on it and stay there.
    {
        Estimator e;
        e.begin();

        GpsFix pad;
        memset(&pad, 0, sizeof(pad));
        pad.lat_1e7 = 500000000;      // 50 deg N, 14 deg E
        pad.lon_1e7 = 140000000;
        pad.sats = 9; pad.fix = 3; pad.hdop_x10 = 10; pad.valid = true;
        e.set_pad_reference(100000.0f, &pad);

        if (!e.have_origin()) {
            Serial.println("POST horizontal origin not captured");
            ok = false;
        }

        // 50 m East, 20 m North of the origin, in 1e-7 degree steps. At
        // 50 deg latitude a degree of longitude is ~71.7 km and a degree
        // of latitude ~111.2 km.
        GpsFix f = pad;
        f.lon_1e7 = pad.lon_1e7 + (int32_t)(50.0f / 71700.0f * 1e7f);
        f.lat_1e7 = pad.lat_1e7 + (int32_t)(20.0f / 111200.0f * 1e7f);

        const float dt = 1.0f / (float)ESTIMATOR_HZ;
        for (int i = 0; i < (int)ESTIMATOR_HZ * 10; i++) {
            e.predict(dt, 0.0f, 0.0f, 0.0f);
            if ((i % (int)(ESTIMATOR_HZ / 5)) == 0)      // 5 Hz of fixes
                e.fuse_gps(f, 0.0f, 0.0f, 0.0f, 1.0f, (uint32_t)(i * 1000 / ESTIMATOR_HZ));
        }

        // Two metres of tolerance on a GPS-derived position is generous by
        // design: this checks the sign, the axis assignment and the scale,
        // not the receiver.
        if (fabsf(e.px() - 50.0f) > 2.0f || fabsf(e.py() - 20.0f) > 2.0f) {
            POS_PRINT("POST horizontal px %.2f py %.2f want 50 20\n",
                      e.px(), e.py());
            ok = false;
        }
        // Stationary target: the velocity estimate must not run away.
        if (fabsf(e.vx()) > 1.0f || fabsf(e.vy()) > 1.0f) {
            POS_PRINT("POST horizontal vx %.2f vy %.2f want 0\n", e.vx(), e.vy());
            ok = false;
        }
        // And the filter must have become confident about it.
        if (!(e.sigma_pos_h() < 5.0f) || e.quality() == 0) {
            POS_PRINT("POST horizontal sigma %.2f quality %d\n",
                      e.sigma_pos_h(), (int)e.quality());
            ok = false;
        }
    }

    // --- the innovation gate actually rejects ----------------------------
    // A converged filter must not swallow a fix hundreds of metres away.
    // This is the multipath case, and it is the one that would otherwise
    // put a step into the position the guidance law flies to.
    {
        Estimator e;
        e.begin();

        GpsFix pad;
        memset(&pad, 0, sizeof(pad));
        pad.lat_1e7 = 500000000;
        pad.lon_1e7 = 140000000;
        pad.sats = 9; pad.fix = 3; pad.hdop_x10 = 10; pad.valid = true;
        e.set_pad_reference(100000.0f, &pad);

        const float dt = 1.0f / (float)ESTIMATOR_HZ;
        for (int i = 0; i < (int)ESTIMATOR_HZ * 10; i++) {
            e.predict(dt, 0.0f, 0.0f, 0.0f);
            if ((i % (int)(ESTIMATOR_HZ / 5)) == 0)
                e.fuse_gps(pad, 0.0f, 0.0f, 0.0f, 1.0f, (uint32_t)(i * 1000 / ESTIMATOR_HZ));
        }

        GpsFix bad = pad;
        bad.lon_1e7 += (int32_t)(300.0f / 71700.0f * 1e7f);   // 300 m jump
        e.fuse_gps(bad, 0.0f, 0.0f, 0.0f, 1.0f, 100000u);

        if (fabsf(e.px()) > 10.0f) {
            POS_PRINT("POST gate let a 300 m jump through: px %.2f\n", e.px());
            ok = false;
        }
    }

    // --- NMEA coordinate parsing, checksum & link heartbeat -------------
    {
        NmeaParser p;
        p.begin();
        const char *s = "$GPGGA,123519,4947.9150,N,01641.4770,E,1,12,0.9,545.4,M,46.9,M,,*4B\r\n";
        for (const char *c = s; *c; c++) p.feed(*c);

        // 49 deg 47.9150 min = 49.7985833 deg. Tolerance is a few 1e-7
        // degrees, i.e. centimetres — this checks the ddmm.mmmm split, not
        // the receiver.
        int32_t dlat = p.fix().lat_1e7 - 497985833;
        int32_t dlon = p.fix().lon_1e7 - 166912833;
        if (dlat < -200 || dlat > 200) {
            POS_PRINT("POST nmea lat %ld\n", (long)p.fix().lat_1e7);
            ok = false;
        }
        // 16 deg 41.4770 min = 16.6912833 deg
        if (dlon < -200 || dlon > 200) {
            POS_PRINT("POST nmea lon %ld\n", (long)p.fix().lon_1e7);
            ok = false;
        }
        if (p.fix().sats != 12 || !p.fix().valid || p.fix().rx_ms == 0u || p.fix().fix_ms == 0u) {
            POS_PRINT("POST nmea sats %d valid %d\n", (int)p.fix().sats, (int)p.fix().valid);
            ok = false;
        }

        // Corrupted checksum must be rejected without touching the fix.
        const char *bad = "$GPGGA,123519,0000.0000,N,00000.0000,E,1,00,9.9,0.0,M,0.0,M,,*4B\r\n";
        bool bad_ok = false;
        for (const char *c = bad; *c; c++) if (p.feed(*c)) bad_ok = true;
        if (bad_ok || p.fix().sats != 12) {
            POS_PRINT("POST nmea bad checksum accepted\n");
            ok = false;
        }

        // Valid GGA with q=0 (no fix) updates sats and rx_ms while clearing valid/fix
        // and keeping the previous fix_ms so the GUI sees how old the last fix is.
        const uint32_t prev_fix_ms = p.fix().fix_ms;
        const char *nofix = "$GPGGA,123520,,,,,0,03,99.9,,M,,M,,*75\r\n";
        bool nf_ok = false;
        for (const char *c = nofix; *c; c++) if (p.feed(*c)) nf_ok = true;
        if (!nf_ok || p.fix().valid || p.fix().fix != 0 || p.fix().sats != 3 ||
            p.fix().fix_ms != prev_fix_ms) {
            POS_PRINT("POST nmea no-fix state wrong\n");
            ok = false;
        }
    }

    // --- UWB anchor table and multilateration ---------------------------
    //
    // Two different things are checked here and only one of them is
    // arithmetic.
    //
    // The GEOMETRY check is the important one, and it is the only place
    // in the system where a mis-entered anchor coordinate can be caught
    // before flight. Two anchors at the same point, or an anchor left at
    // the origin because a row was half-edited, produce a constellation
    // that still ranges, still solves, and is confidently wrong. It costs
    // nothing to notice on the pad and it cannot be noticed in the air.
    //
    // The SOLVER check runs the real multilateration on synthetic ranges
    // from the real anchor table, so it fails if the table is degenerate
    // even in ways the pairwise test does not name.
    {
        uint8_t n_en = 0;
        for (uint8_t i = 0; i < ARIADNA_UWB_MAX_ANCHORS; i++) {
            if (!s_uwb_anchors[i].enabled) continue;
            n_en++;
            for (uint8_t j = i + 1; j < ARIADNA_UWB_MAX_ANCHORS; j++) {
                if (!s_uwb_anchors[j].enabled) continue;
                if (s_uwb_anchors[i].addr == s_uwb_anchors[j].addr) {
                    POS_PRINT("POST uwb duplicate address 0x%04X\n",
                              (unsigned)s_uwb_anchors[i].addr);
                    ok = false;
                }
                const float dx = s_uwb_anchors[i].x - s_uwb_anchors[j].x;
                const float dy = s_uwb_anchors[i].y - s_uwb_anchors[j].y;
                const float dz = s_uwb_anchors[i].z - s_uwb_anchors[j].z;
                if (dx * dx + dy * dy + dz * dz < 1.0f) {
                    POS_PRINT("POST uwb anchors %u and %u are within 1 m\n",
                              (unsigned)i, (unsigned)j);
                    ok = false;
                }
            }
        }
        if (n_en != UWB_ANCHOR_COUNT) {
            POS_PRINT("POST uwb %u enabled rows, UWB_ANCHOR_COUNT is %u\n",
                      (unsigned)n_en, (unsigned)UWB_ANCHOR_COUNT);
            ok = false;
        }

        // Synthetic ranges from a point 30 m above and 5 m east of the
        // pad. If the configured geometry cannot recover that, it cannot
        // recover the vehicle either.
        ariadna_uwb_cfg_t cfg;
        ariadna_uwb_cfg_default(&cfg);
        ariadna_uwb_obs_t obs[ARIADNA_UWB_MAX_ANCHORS];
        const float tx = 5.0f, ty = -3.0f, tz = 30.0f;
        memset(obs, 0, sizeof(obs));
        for (uint8_t i = 0; i < UWB_ANCHOR_COUNT; i++) {
            if (!s_uwb_anchors[i].enabled) continue;
            const float dx = tx - s_uwb_anchors[i].x;
            const float dy = ty - s_uwb_anchors[i].y;
            const float dz = tz - s_uwb_anchors[i].z;
            obs[i].range_m = sqrtf(dx * dx + dy * dy + dz * dz);
            obs[i].sigma_m = 0.2f;
            obs[i].valid   = 1;
        }
        const float prior[3] = { 0.0f, 0.0f, 20.0f };
        ariadna_uwb_fix_t f;
        if (!ariadna_uwb_solve(s_uwb_anchors, obs, UWB_ANCHOR_COUNT,
                               prior, &cfg, &f) ||
            fabsf(f.x - tx) > 0.5f || fabsf(f.y - ty) > 0.5f) {
            POS_PRINT("POST uwb solve (%.2f %.2f) want (%.2f %.2f) mode %u\n",
                      f.x, f.y, tx, ty, (unsigned)f.mode);
            ok = false;
        }

        // And the degraded case, because it is the one that will actually
        // happen: three anchors must still place the vehicle horizontally.
        obs[UWB_ANCHOR_COUNT - 1].valid = 0;
        if (!ariadna_uwb_solve(s_uwb_anchors, obs, UWB_ANCHOR_COUNT,
                               prior, &cfg, &f) ||
            fabsf(f.x - tx) > 1.0f || fabsf(f.y - ty) > 1.0f) {
            POS_PRINT("POST uwb 3-anchor solve (%.2f %.2f) mode %u\n",
                      f.x, f.y, (unsigned)f.mode);
            ok = false;
        }
    }

    return ok;
}

// =====================================================================
//  12. CORE 0 — sensors and the estimator
// =====================================================================
void setup()
{
    Serial.begin(ARIADNA_CONSOLE_BAUD);

    // The annunciator first: from here on every failure below has a
    // colour, and a board that dies in sensors_begin() still says so.
    ariadna_rgb_begin(&s_rgb, POS_RGB_BRIGHTNESS, ARIADNA_RGB_POWER_PIN);
    ariadna_rgb_set(&s_rgb, ARIADNA_C_BLUE, ARIADNA_PAT_SOLID, 0);
    ariadna_rgb_service(&s_rgb);

    ariadna_params_default(&s_params);
    memset(s_param_seen, 0, sizeof(s_param_seen));

    bool sensors = sensors_begin();
    s_est.begin();

    ariadna_uwb_cfg_default(&s_uwb_cfg);
    memset(&s_uwb_fix, 0, sizeof(s_uwb_fix));
    const bool uwb_ok = s_uwb.begin(SENSOR_I2C);
    const bool lidar_ok = s_lidar.begin(SENSOR_I2C);

    // Level the attitude estimate against gravity. The vehicle must be
    // still for this; it runs before the Master ever arms.
    if (sensors) {
        attitude_begin();
        s_cal_state = 1;
        vib_begin();               // after INSLIB set the IMU rate
    }

    s_post_pass = self_test() && sensors;
    // The tag is a separate board that may still be booting its radio, so
    // "not answering yet" is not a POST failure; the status packet's
    // ARIADNA_SENS_UWB bit says when it is actually ranging.
    POS_PRINT("\nAriadna V2 Position MCU fw %d — POST %s (sensors %s, UWB tag %s, lidar %s, attitude %s)\n",
              ARIADNA_FW_VERSION, s_post_pass ? "PASS" : "FAIL", sensors ? "ok" : "FAIL",
              uwb_ok ? "up" : (ARIADNA_UWB_ENABLED ? "not answering yet" : "not built"),
              lidar_ok ? "up" : "not answering",
              ARIADNA_USE_INSLIB ? "INSLIB" : "TriSense fusion");
    if (ARIADNA_UWB_ENABLED)
        POS_PRINT("# UWB: tag at I2C 0x%02X, %u anchors configured, read + solve at %lu Hz\n",
                  (unsigned)ARIADNA_UWB_I2C_ADDR, (unsigned)UWB_ANCHOR_COUNT,
                  (unsigned long)UWB_SOLVE_HZ);

    // The Master link belongs to core 0: it transmits, so it owns the DMA
    // ring. Core 1 only receives, which needs no state of its own.
    ariadna_uart_begin(MASTER_PORT, PIN_MASTER_TX, PIN_MASTER_RX);   // 2 kB RX buffer
    ariadna_uart_tx_begin(&s_tx, uart0);   // uart0 is Serial1 on this core
    ariadna_rx_init(&s_rx);
    ariadna_hil_rx_init(&s_hil_rx);
    memset(&s_master, 0, sizeof(s_master));

    memset(&s_gps_shared, 0, sizeof(s_gps_shared));
    s_core0_ready = true;
}

void loop()
{
    static uint32_t next_us     = 0;
    static uint32_t next_baro_us = 0;
    static float    h_baro      = 0.0f;
    static uint32_t last_step_us = 0;
    static uint32_t last_gps_ms  = 0;
    static uint32_t last_prior_ms = 0;
    static uint32_t next_status_ms = 0;
    static uint32_t last_uwb_solve_ms = 0;
    static uint32_t last_uwb_gen  = 0;
    static float    last_p_pa     = 0.0f;

    const uint32_t period = (uint32_t)(1000000UL / ESTIMATOR_HZ);

    uint32_t now = micros();
    if (next_us == 0) { next_us = now; last_step_us = now; }

    // ---- the idle path ---------------------------------------------------
    //
    // Only the annunciator lives here now. UWB ranging used to be polled
    // from this path; it runs on its own board since the tag moved off the
    // IMU's SPI bus, and is read once per solve instead. THE ORDER
    // MATTERS: the return below is what makes this the idle path, so
    // anything placed after it runs at 240 Hz instead.
    ariadna_rgb_service(&s_rgb);

    // ---- attitude, on EVERY pass (fw 3.26) ------------------------------
    // INSLIB runs an epoch when its own clock says one is due, and has to be
    // asked often to notice. Asked only once per 240 Hz tick (4.17 ms) with
    // a 200 Hz epoch clock (5 ms), every other ask was too early and the
    // filter ran at 120 Hz. Here it is asked on every pass, which is also
    // the only place the IMU FIFO is drained. `in_flight` comes from the
    // Master: between leaving the pad and standing on the ground again the
    // attitude source may neither level itself on the accelerometer nor
    // assume the vehicle is still.
    {
        const bool in_flight_now = s_have_master &&
                                   s_master.state >= ARIADNA_STATE_ASCENT &&
                                   s_master.state <= ARIADNA_STATE_GUIDANCE;
        hil_usb_poll(in_flight_now);
        if (!s_hil_active) {
            attitude_update(in_flight_now);
            // A dead IMU stops the INS epochs and leaves the LAST attitude and
            // acceleration standing in s_att. Without new epochs for
            // IMU_STALL_MS the flag goes, and NAV_VALID with it, so nothing
            // is ever flown (or lit) on a frozen attitude. Time this loop
            // itself was blocked (gyro calibration on the pad) does not count.
            static uint32_t imu_ms = 0, pass_ms = 0;
            const uint32_t t_pass = millis();
            if ((uint32_t)(t_pass - pass_ms) > 20u) imu_ms = t_pass;
            pass_ms = t_pass;
            if (s_att.fresh) {
                s_sensor_ok |= ARIADNA_SENS_IMU;
                imu_ms = t_pass;
            } else if ((uint32_t)(t_pass - imu_ms) > IMU_STALL_MS) {
                s_sensor_ok &= (uint16_t)~ARIADNA_SENS_IMU;
            }
        }
    }
    // The DMA ring is serviced on every pass, not once per tick. Serviced
    // only per tick, a nav_state queued behind the 20 Hz status frame
    // waited for the NEXT tick to start, and every later one inherited
    // that 4 ms: the stream ran one tick late for good after the first
    // status packet.
    ariadna_uart_tx_service(&s_tx);

    if ((int32_t)(now - next_us) < 0) return;
    next_us += period;
    if ((int32_t)(micros() - next_us) > 0) next_us = micros() + period;

    // ---- deferred commands from core 1 (and HIL reset/pad-ref) ----------
    // Executed here because they touch the sensor buses, which belong to
    // this core exclusively.
    if (s_hil_active && s_hil_reset_pending) {
        s_hil_reset_pending = false;
        s_est.begin();
        s_est.set_fixed_origin(false, 0, 0);
        memset(&s_uwb_fix, 0, sizeof(s_uwb_fix));
    }
    if (s_req_pad_ref || (s_hil_active && s_hil_pad_ref_pending)) {
        s_req_pad_ref = false;
        s_hil_pad_ref_pending = false;
        if (s_hil_active) {
            s_est.set_fixed_origin(false, 0, 0);
            const float p = s_hil_pkt.pressure_pa;
            s_est.set_pad_reference(p, (s_hil_have_gps && s_hil_gps.valid) ? &s_hil_gps : nullptr, s_hil_temp_c, millis());
            POS_PRINT("# HIL pad reference %.1f Pa, origin %s\n",
                      p, s_est.have_origin() ? "set" : "pending GPS");
        } else {
            float p = sensor.readPressure();
            // The horizontal origin is captured from the same command, so the
            // pad is the origin of BOTH channels and px/py mean "metres from
            // the pad" rather than "metres from wherever the first fix
            // happened to land". Without a fix yet, the vertical reference is
            // still taken and the origin is picked up on the first good one.
            GpsFix g;
            bool have = false;
            for (uint8_t tries = 0; tries < 4u && !have; tries++) have = gps_acquire(&g);
            s_est.set_pad_reference(p, have ? &g : nullptr, sensor.readTemperature(), millis());
            POS_PRINT("# pad reference %.1f Pa at %.1f C, origin %s\n",
                      p, s_est.baro_pad_temp_c(), s_est.have_origin() ? "set" : "pending GPS");
        }
    }
    if (s_cal_dirty && !s_hil_active) {
        s_cal_dirty = false;
        imu_cal_apply();
        const float plat = PRM(POS_PAD_LAT), plon = PRM(POS_PAD_LON);
        const bool  pset = plat != 0.0f || plon != 0.0f;
        s_est.set_fixed_origin(pset, (int32_t)llround((double)plat * 1e7), (int32_t)llround((double)plon * 1e7));
        POS_PRINT("# calibration parameters applied; pad %s\n", pset ? "fixed from parameters" : "from the GPS fix at arming");
    }
    if (s_req_cal_gyro) {
        s_req_cal_gyro = false;
        if (!s_hil_active) {
            // A rejected result keeps the previous offset; the boot-vs-saved
            // check then still has its say.
            if (attitude_recalibrate()) {
                s_cal_state = 2;
                s_gyr_checked = true;      // fresh on purpose: no fallback to the saved one
            }
        }
    }
    // Parameters only arrive on the ground (param_receive), so this never runs in flight.
    if (!s_hil_active && !s_gyr_checked && gyro_saved_params_seen()) {
        s_gyr_checked = true;
        (void)gyro_saved_check();
    }

    // ---- attitude: updated in the idle path above, read here ---------------
    const bool in_flight = s_have_master &&
                           s_master.state >= ARIADNA_STATE_ASCENT &&
                           s_master.state <= ARIADNA_STATE_GUIDANCE;
#if ARIADNA_USE_INSLIB
    s_sensor_ok |= ARIADNA_SENS_INS;
#endif

    // ---- barometer ------------------------------------------------------
    // baro_fresh is true for exactly ONE estimator step per sample.
    //
    // This still matters with a Kalman filter, for a sharper reason than
    // it did with the complementary one. The predictor runs at 240 Hz and
    // the barometer produces a sample at 50 Hz; correcting on every step
    // would feed the SAME measurement in five times, and the filter would
    // count each as independent evidence. It would not merely be
    // mistuned — it would end up roughly sqrt(5) times more confident in
    // its altitude than the sensor justifies, and quietly reject the GPS
    // corrections that disagree.
    // At most one I2C peripheral (Baro 50 Hz, Lidar 50 Hz, UWB 25 Hz) is
    // polled per 240 Hz tick so their bus transactions never stack inside
    // the same 4.17 ms budget. Any deferred sensor runs on the very next
    // tick (4.17 ms later), which is negligible for 25-50 Hz sensors and
    // cuts Core 0 worst-case tick time roughly in half.
    bool i2c_used = false;
    bool baro_fresh = false;
    if (s_hil_active) {
        if (s_hil_baro_pending) {
            s_hil_baro_pending = false;
            const float p = s_hil_pkt.pressure_pa;
            last_p_pa = p;
            if (!s_est.have_pad_reference() && p > 30000.0f && p < 110000.0f) {
                s_est.set_fixed_origin(false, 0, 0);
                s_est.set_pad_reference(p, (s_hil_have_gps && s_hil_gps.valid) ? &s_hil_gps : nullptr, s_hil_temp_c, millis());
            }
            if (p > 30000.0f && p < 110000.0f) {
                h_baro      = s_est.baro_altitude(p);
                baro_fresh  = s_est.have_pad_reference();
                s_sensor_ok |= ARIADNA_SENS_BARO;
            } else {
                s_sensor_ok &= (uint16_t)~ARIADNA_SENS_BARO;
            }
        }
    } else if ((int32_t)(micros() - next_baro_us) >= 0) {
        next_baro_us = micros() + 1000000UL / BARO_HZ;
        i2c_used = true;
        float p = sensor.readPressure();
        last_p_pa = p;
        // PROVISIONAL PAD REFERENCE (fw 3.21). Until fw 3.20 the reference
        // was taken only by ARIADNA_CMD_SET_PAD_REF, which the Master sends
        // AT ARMING — but arming needs NAV_VALID, and NAV_VALID needs a pad
        // reference. Without a manual PADREF from the GUI the vehicle could
        // not be armed, and until then the barometer was never fused: the
        // vertical channel dead-reckoned the accelerometer on its own and
        // ran off to -43 km on the bench. Now the first good sample, a
        // couple of seconds after boot (the BMP580 settles), becomes the
        // reference; arming still re-takes it, exactly as before, so the
        // weather between boot and launch still drops out.
        if (!s_est.have_pad_reference() && millis() > 2000u &&
            p > 30000.0f && p < 110000.0f) {
            GpsFix g0;
            const bool have0 = gps_acquire(&g0);
            s_est.set_pad_reference(p, have0 ? &g0 : nullptr, sensor.readTemperature(), millis());
            POS_PRINT("# provisional pad reference %.1f Pa at %.1f C (re-taken at arming)\n",
                      p, s_est.baro_pad_temp_c());
        }
        if (p > 30000.0f && p < 110000.0f) {
            h_baro      = s_est.baro_altitude(p);
            baro_fresh  = s_est.have_pad_reference();
            s_sensor_ok |= ARIADNA_SENS_BARO;
        } else {
            s_sensor_ok &= (uint16_t)~ARIADNA_SENS_BARO;
        }
    }

    // ---- attitude, rates, acceleration -----------------------------------
    // All from ONE rotation (section 7b), so u, q, w and a cannot disagree.
    const float roll = s_att.roll, pitch = s_att.pitch, heading = s_att.heading;
    float u[3];
    rotate(s_att.R, BODY_THRUST_AXIS, u);
    const float *q = s_att.q;
    const float *w = s_att.w_pad;
    const float *a_pad = s_att.a_pad;

    // ---- filter step ------------------------------------------------------
    // The mission clock is taken ONCE per tick and passed to everything
    // that needs it, so the barometer, the GPS, UWB and the status
    // packet all agree on when "now" was.
    const uint32_t now_ms = millis();

    uint32_t step_now = micros();
    float dt = (float)(step_now - last_step_us) * 1e-6f;
    last_step_us = step_now;

    // Barometer during the burn. On Daidalos the TriSense sits far enough
    // from the nozzle that the plume does not reach its static port, so
    // since fw 3.21 the barometer stays a full-weight altitude reference
    // through the landing burn as well (BARO_TRUST_IN_BURN). Set it to
    // false for an airframe where the static port IS near the motor: the
    // filter then inflates the barometer's variance to BARO_SIGMA_BURN for
    // the burn, as fw <= 3.20 did. Set BEFORE the correction, not after.
    s_est.set_baro_trust(BARO_TRUST_IN_BURN ||
                         !(s_have_master && s_master.state == ARIADNA_STATE_GUIDANCE));

    s_est.predict(dt, a_pad[0], a_pad[1], a_pad[2]);
    if (baro_fresh) s_est.fuse_baro(h_baro, now_ms);

    // ---- GPS -------------------------------------------------------------
    // Position and velocity both, with the fix aged forward to now. The
    // old estimator fused velocity only, at a fixed gain; there was no
    // horizontal position state for the position to correct.
    static GpsFix s_last_gps = {};
    static bool   s_have_last_gps = false;
    GpsFix gps;
    memset(&gps, 0, sizeof(gps));
    bool have_gps = false;
    if (s_hil_active) {
        have_gps = s_hil_have_gps;
        if (have_gps) gps = s_hil_gps;
    } else {
        if (gps_acquire(&gps)) {
            s_last_gps = gps;
            s_have_last_gps = true;
            have_gps = true;
        } else if (s_have_last_gps) {
            gps = s_last_gps;
            have_gps = true;
        }
    }
    const float amag_g = accel_magnitude_g();

    // Live link & fix ages, guarded against 1 ms cross-core clock skew so
    // (now_ms - gps.t_ms) can never underflow to 4294967295 ms.
    static const uint32_t GPS_LINK_TIMEOUT_MS = 3000u;
    uint32_t gps_rx_age_ms  = ARIADNA_GPS_AGE_NONE;
    uint32_t gps_fix_age_ms = ARIADNA_GPS_AGE_NONE;
    if (have_gps && gps.rx_ms != 0u) {
        const int32_t dr = (int32_t)(now_ms - gps.rx_ms);
        gps_rx_age_ms = dr > 0 ? (uint32_t)dr : 0u;
    }
    if (have_gps && gps.fix_ms != 0u) {
        const int32_t df = (int32_t)(now_ms - gps.fix_ms);
        gps_fix_age_ms = df > 0 ? (uint32_t)df : 0u;
    }
    const bool gps_connected = (gps_rx_age_ms != ARIADNA_GPS_AGE_NONE &&
                                gps_rx_age_ms < GPS_LINK_TIMEOUT_MS);
    const bool gps_fix_fresh = gps_connected && have_gps && gps.valid && gps.fix >= 2 &&
                               gps_fix_age_ms != ARIADNA_GPS_AGE_NONE &&
                               gps_fix_age_ms < GPS_LINK_TIMEOUT_MS;
    if (gps_connected) s_sensor_ok |= ARIADNA_SENS_GPS;
    else               s_sensor_ok &= (uint16_t)~ARIADNA_SENS_GPS;
    if (gps_fix_fresh) s_sensor_ok |= ARIADNA_SENS_GPS_FIX;
    else               s_sensor_ok &= (uint16_t)~ARIADNA_SENS_GPS_FIX;

    if (s_hil_active) {
        if (s_hil_gps_pending) {
            s_hil_gps_pending = false;
            if (s_hil_gps.valid) {
                s_est.fuse_gps(s_hil_gps, 0.0f, a_pad[0], a_pad[1], amag_g, now_ms);
            }
        }
    } else if (gps_fix_fresh && gps.t_ms != last_gps_ms) {
        last_gps_ms = gps.t_ms;
        const int32_t dt_gps = (int32_t)(now_ms - gps.t_ms);
        const uint32_t age_ms = dt_gps > 0 ? (uint32_t)dt_gps : 0u;
        const float age_s = (float)age_ms * 1e-3f + GPS_LATENCY_S;
        s_est.fuse_gps(gps, age_s, a_pad[0], a_pad[1], amag_g, now_ms);
#if ARIADNA_USE_INSLIB
        // The same fix to the INS, with its age: INSLIB compares it against
        // the state it had that long ago. This is what keeps the ATTITUDE
        // honest while the vehicle is accelerating.
        if (gps.fix >= 3) {
            TriSenseGnssFix f;
            f.latDeg   = (double)gps.lat_1e7 * 1e-7;
            f.lonDeg   = (double)gps.lon_1e7 * 1e-7;
            f.altMslM  = gps.alt_msl;
            f.hdop     = (float)gps.hdop_x10 * 0.1f;
            f.sats     = gps.sats;
            f.speedMps = sqrtf(gps.vel_e * gps.vel_e + gps.vel_n * gps.vel_n);
            float crs  = atan2f(gps.vel_e, gps.vel_n) * (float)RAD_TO_DEG;
            f.courseDeg = crs < 0.0f ? crs + 360.0f : crs;
            // on top of the 50 ms the INS was configured with
            float extra = PRM(POS_GPS_LATENCY) - 50.0f;
            if (extra < 0.0f) extra = 0.0f;
            f.ageMs    = age_ms + (uint32_t)extra;
            (void)ins.feedGnss(f);
        }
#endif
    }

    // ---- zero-velocity update, ON THE PAD ONLY ----------------------------
    //
    // Standing still is the only condition under which accelerometer bias
    // is directly observable, so the minutes spent on the pad are where
    // the bias states are actually learned. It is the cheapest and most
    // effective thing in this filter.
    //
    // IT IS ALSO THE MOST DANGEROUS, WHICH IS WHY IT IS GATED ON THE
    // MISSION STATE AND NOT ON THE MOTION TEST ALONE. A vehicle in
    // steady-state descent at terminal velocity — drag balancing weight —
    // reads exactly 1 g with a quiet gyro. That is indistinguishable from
    // sitting on the pad by any test this board can make from its own
    // sensors, and applying a ZUPT there would pin the velocity estimate
    // to zero during the descent: the guidance law divides by vertical
    // speed, so it would compute an infinite time-to-go and never light
    // the motor.
    //
    // So the motion test only ever runs while the Master says the vehicle
    // has not left the pad. Before the Master is heard from at all, the
    // state is unknown and the answer is no. ARIADNA_STATE_ERROR is strictly
    // a pre-flight ground state (Master never enters it in flight) and
    // Master_MCU::on_ground_state() allows PADREF there too.
    const bool on_pad = s_have_master &&
                        (s_master.state == ARIADNA_STATE_BOOT  ||
                         s_master.state == ARIADNA_STATE_IDLE  ||
                         s_master.state == ARIADNA_STATE_ARMED ||
                         s_master.state == ARIADNA_STATE_TEST  ||
                         s_master.state == ARIADNA_STATE_ERROR);

    if (on_pad && motion_is_quiet(amag_g, s_att.w_abs, now_ms)) s_est.fuse_zupt();
    else                                           s_est.clear_zupt();

    // ---- horizontal speed prior, ~1 Hz while GPS is stale ----------------
    // Keeps a dead-reckoned horizontal velocity inside the physical
    // envelope without touching it while the filter is still confident.
    // See Estimator::fuse_horizontal_prior() for why this is not the leak
    // it replaced.
    if (!s_est.gps_aided(now_ms) && (uint32_t)(now_ms - last_prior_ms) >= 1000u) {
        last_prior_ms = now_ms;
        s_est.fuse_horizontal_prior();
    }

    // ---- lidar ------------------------------------------------------------
    //
    // The TF-Luna sits on a FOLD-OUT LANDING LEG. Until the leg is open it
    // looks at the inside of the airframe or along it, and what it reads
    // means nothing. So the lidar is FUSED only when all of these hold:
    //
    //   * the Navigation MCU has asked for the legs (ARIADNA_EV_LEGS - the
    //     leg servo on the Master turns to deploy; forwarded by the Master
    //     the instant it happens) at least pos.lidar_delay_ms ago (500 ms):
    //     the servo has turned, the leg has swung out and settled;
    //   * the reading is not at the sensor's maximum: a TF-Luna that sees
    //     nothing reports its ceiling, which is "no ground", not "8 m";
    //   * the range is inside pos.lidar_max_m and the return strong enough;
    //   * the beam is within 25 deg of vertical, so it hits the ground below.
    //
    // Height = range * cos(beam angle) + pos.lidar_offset_m. The beam angle
    // is the vehicle's attitude AND the mounting error of the leg, which the
    // diagnostic GUI sets in two axes (pos.lidar_tilt_x_deg / _y_deg): the
    // beam is the nose axis, board -Y (down in the descent), tilted by
    // tilt_x about board X, then by tilt_y about board Z (fw 3.24: the
    // TriSense's long axis is Y; tilt_y used to be about Y).
    //
    // It is polled at 5 Hz before that (so the pad crew can see it alive)
    // and at 50 Hz once the leg is out.
    {
        static uint32_t next_lidar_ms = 0;
        static uint32_t legs_ms = 0;
        if (s_have_master && (s_master.nav_events & ARIADNA_EV_LEGS) && legs_ms == 0)
            legs_ms = now_ms ? now_ms : 1;
        if (s_have_master && s_master.state <= ARIADNA_STATE_ARMED) legs_ms = 0;   // next flight
        const bool leg_out = legs_ms != 0 &&
                             (uint32_t)(now_ms - legs_ms) >= (uint32_t)PRM(POS_LIDAR_DELAY);

        if (PRM(POS_LIDAR_EN) > 0.5f && (int32_t)(now_ms - next_lidar_ms) >= 0 &&
            (s_hil_active || !i2c_used)) {
            next_lidar_ms = now_ms + (legs_ms ? 20 : 200);
            if (!s_hil_active) i2c_used = true;
            const bool polled = s_hil_active ? s_hil_lidar_fresh : s_lidar.poll(now_ms);
            if (s_hil_active) s_hil_lidar_fresh = false;
            if (polled && leg_out) {
                const float tx = PRM(POS_LIDAR_TILT_X) * (float)DEG_TO_RAD;
                const float ty = PRM(POS_LIDAR_TILT_Y) * (float)DEG_TO_RAD;
                // The nose axis (board -Y) tilted by tilt_x about board X,
                // then by tilt_y about board Z.
                const float beam[3] = { cosf(tx) * sinf(ty), -cosf(tx) * cosf(ty), -sinf(tx) };
                float d[3];
                rotate(s_att.R, beam, d);
                const float cos_beam = -d[2];              // component pointing DOWN
                const RangeFix &f = s_hil_active ? s_hil_lidar_fix : s_lidar.fix();
                const float rm = s_hil_active ? s_hil_lidar_fix.range_m : s_lidar.range_m();
                const bool not_maxed = rm < LIDAR_CEILING_M;
                if (f.valid && not_maxed && cos_beam > 0.906f &&
                    f.range_m <= PRM(POS_LIDAR_MAX))
                    s_est.fuse_range(f, cos_beam, PRM(POS_LIDAR_OFFSET), now_ms);
            }
        }
        s_lidar_leg_out = leg_out;
        if (leg_out) s_sensor_ok |= ARIADNA_SENS_LIDAR_GATE;
        else         s_sensor_ok &= (uint16_t)~ARIADNA_SENS_LIDAR_GATE;
        const bool lidar_ok_now = s_hil_active ? s_hil_lidar_fix.valid : s_lidar.healthy();
        const bool lidar_qual_now = s_hil_active ? s_hil_lidar_fix.valid : s_lidar.quality_ok();
        const bool lidar_sat_now = s_hil_active
            ? (s_hil_lidar_strength == TFLUNA_SIGNAL_SATURATED)
            : s_lidar.saturated();
        if (lidar_ok_now)   s_sensor_ok |= ARIADNA_SENS_LIDAR;
        else                s_sensor_ok &= (uint16_t)~ARIADNA_SENS_LIDAR;
        if (lidar_qual_now) s_sensor_ok |= ARIADNA_SENS_LIDAR_VALID;
        else                s_sensor_ok &= (uint16_t)~ARIADNA_SENS_LIDAR_VALID;
        if (lidar_sat_now)  s_sensor_ok |= ARIADNA_SENS_LIDAR_SAT;
        else                s_sensor_ok &= (uint16_t)~ARIADNA_SENS_LIDAR_SAT;
    }

    // ---- UWB --------------------------------------------------------------
    //
    // The tag board ranges at roughly 10 Hz per anchor; this board reads
    // its frame once per solve, at UWB_SOLVE_HZ, right before solving, and
    // the multilateration runs only when something has actually changed. Solving faster than the
    // ranges arrive would re-fuse the same measurement repeatedly, which
    // is the same mistake the barometer's baro_fresh flag exists to
    // prevent, with the same consequence: a filter that believes it has
    // seen five independent fixes when it has seen one.
    //
    // The whole path is written so that ANY subset of the anchors works.
    // Nothing here counts anchors or branches on how many answered — the
    // solver reports what the geometry supported and the estimator
    // weights it. A dead anchor costs accuracy and nothing else.
    if (ARIADNA_UWB_ENABLED && PRM(POS_UWB_EN) > 0.5f) {
        if (s_hil_active) {
            if (s_hil_uwb_pending) {
                s_hil_uwb_pending = false;
                ariadna_uwb_obs_t obs[ARIADNA_UWB_MAX_ANCHORS];
                memset(obs, 0, sizeof(obs));
                uint8_t nf = 0;
                for (uint8_t i = 0; i < UWB_ANCHOR_COUNT && i < 4u; i++) {
                    if ((s_hil_pkt.uwb_mask & (uint8_t)(1u << i)) &&
                        s_hil_pkt.uwb_range_cm[i] > 0u) {
                        const float rm = (float)s_hil_pkt.uwb_range_cm[i] * 0.01f;
                        obs[i].range_m = rm;
                        obs[i].sigma_m = 0.25f + 0.004f * rm;
                        obs[i].age_s   = 0.0f;
                        obs[i].valid   = 1;
                        nf++;
                    }
                }
                s_hil_uwb_fresh_n = nf;
                if (nf > 0u) {
                    s_hil_uwb_last_ms = now_ms ? now_ms : 1u;
                    const float prior[3] = { s_est.px(), s_est.py(), s_est.pz() };
                    if (ariadna_uwb_solve(s_uwb_anchors, obs, UWB_ANCHOR_COUNT,
                                          prior, &s_uwb_cfg, &s_uwb_fix)) {
                        s_est.fuse_uwb(s_uwb_fix, 0.0f, now_ms);
                    }
                } else {
                    s_uwb_fix.mode   = ARIADNA_UWB_SOL_NONE;
                    s_uwb_fix.use_x  = s_uwb_fix.use_y = s_uwb_fix.use_z = 0;
                    s_uwb_fix.n_used = 0;
                    s_uwb_fix.mask   = 0;
                    s_uwb_fix.residual_rms = 0.0f;
                }
            } else if (s_hil_uwb_last_ms != 0u &&
                       (uint32_t)(now_ms - s_hil_uwb_last_ms) > UWB_RANGE_MAX_AGE_MS) {
                s_hil_uwb_fresh_n = 0;
                s_uwb_fix.mode   = ARIADNA_UWB_SOL_NONE;
                s_uwb_fix.use_x  = s_uwb_fix.use_y = s_uwb_fix.use_z = 0;
                s_uwb_fix.n_used = 0;
                s_uwb_fix.mask   = 0;
                s_uwb_fix.residual_rms = 0.0f;
            }
        } else if (!i2c_used && (uint32_t)(now_ms - last_uwb_solve_ms) >= (1000u / UWB_SOLVE_HZ)) {
            last_uwb_solve_ms = now_ms;
            i2c_used = true;
            s_uwb.poll();                    // ~0.79 ms of I2C at 400 kHz (34 B fast frame)
            s_uwb.age(now_ms);

            if (s_uwb.fresh() == 0) {
                // The constellation has gone quiet. Clear the published fix
                // rather than leave the last good one sitting in the status
                // packet, where it would read as a working constellation for
                // as long as nobody thought to power-cycle something.
                s_uwb_fix.mode   = ARIADNA_UWB_SOL_NONE;
                s_uwb_fix.use_x  = s_uwb_fix.use_y = s_uwb_fix.use_z = 0;
                s_uwb_fix.n_used = 0;
                s_uwb_fix.mask   = 0;
                s_uwb_fix.residual_rms = 0.0f;
            } else if (s_uwb.generation() != last_uwb_gen) {
                last_uwb_gen = s_uwb.generation();

                ariadna_uwb_obs_t obs[ARIADNA_UWB_MAX_ANCHORS];
                (void)s_uwb.snapshot(obs, now_ms);

                // The prior is the filter's own position. It is the
                // linearisation point, the held height in the degraded 2-D
                // modes, and the tie-breaker for the two-anchor ambiguity —
                // which is exactly why the vertical channel being
                // barometer-anchored matters to the HORIZONTAL accuracy of a
                // partial constellation.
                const float prior[3] = { s_est.px(), s_est.py(), s_est.pz() };
                const float vel[3]   = { s_est.vx(), s_est.vy(), s_est.vz() };

                // BRING THE RANGES TO ONE EPOCH BEFORE SOLVING THEM.
                //
                // The anchors answer one at a time, so this set was taken
                // from several different places. Standing still that is
                // free; descending it is not, and the failure is not a
                // graceful one. Measured on the host, on a 40 m square with
                // a 200 ms spread, an UNCOMPENSATED solve is out by 2.1 m at
                // 20 m/s and 11.6 m at 50 m/s — and the 20 m/s case sails
                // through the residual gate, because the error is a
                // consistent translation along the direction of travel
                // rather than a disagreement between the ranges.
                //
                // That is the worst kind of sensor error: confident, wrong,
                // and biased in the direction the vehicle is moving, at the
                // altitude where the guidance law has the least time to
                // recover. With the de-rotation the same cases come out at
                // 0.22 m and 0.13 m. See ../../test/uwb_test.cpp, which
                // walks the whole descent profile.
                ariadna_uwb_derotate(s_uwb_anchors, obs, UWB_ANCHOR_COUNT,
                                     prior, vel, &s_uwb_cfg);

                // The jump test in the driver has to know how fast the
                // vehicle is, for the same reason: at 50 m/s a range to one
                // anchor legitimately changes by metres between exchanges.
                s_uwb.set_speed_hint(sqrtf(vel[0] * vel[0] + vel[1] * vel[1] +
                                           vel[2] * vel[2]));

                if (ariadna_uwb_solve(s_uwb_anchors, obs, UWB_ANCHOR_COUNT,
                                      prior, &s_uwb_cfg, &s_uwb_fix)) {
                    // The ranges have been brought to now_ms, so what is left
                    // is only the gap between this solve and the estimator
                    // step that consumes it — sub-millisecond, since they are
                    // the same tick.
                    s_est.fuse_uwb(s_uwb_fix, 0.0f, now_ms);
                }
            }
        }
    }
    const bool uwb_healthy_now = s_hil_active
        ? (s_hil_uwb_fresh_n > 0u && s_hil_uwb_last_ms != 0u &&
           (uint32_t)(now_ms - s_hil_uwb_last_ms) <= UWB_RANGE_MAX_AGE_MS)
        : s_uwb.healthy();
    if (uwb_healthy_now) s_sensor_ok |= ARIADNA_SENS_UWB;
    else                 s_sensor_ok &= (uint16_t)~ARIADNA_SENS_UWB;

    // ---- publish -----------------------------------------------------------
    //
    // Built and transmitted right here, at the end of the step that
    // produced it. Nothing buffers it and no timer decides when it leaves;
    // see "Event-driven, not timed" at the top of this file.
    //
    // Only control-relevant fields. Attitude in degrees, position, GPS and
    // temperature go out in the status packet below at 20 Hz — see the
    // note on ariadna_nav_state_t.
    ariadna_nav_state_t st;
    memset(&st, 0, sizeof(st));
    st.t_ms  = millis();
    st.px    = s_est.px();  st.py = s_est.py();  st.pz = s_est.pz();
    st.vx    = s_est.vx();  st.vy = s_est.vy();  st.vz = s_est.vz();

    // Acceleration goes out with the filter's ESTIMATED BIAS REMOVED, not
    // as it came off the rotation. That is the number the vehicle is
    // actually being accelerated by, and it is what the Navigation MCU's
    // dead reckoner should integrate across a link gap — handing it the
    // biased version would make it reproduce the very error the bias
    // state exists to take out.
    st.ax    = a_pad[0] - s_est.bias_x();
    st.ay    = a_pad[1] - s_est.bias_y();
    st.az    = a_pad[2] - s_est.bias_z();

    st.qw    = q[0];  st.qx = q[1];  st.qy = q[2];  st.qz = q[3];
    st.ux    = u[0];  st.uy = u[1];  st.uz = u[2];
    st.wx    = w[0];  st.wy = w[1];  st.wz = w[2];
    st.accel_mag = amag_g;

    st.quality = s_est.quality();
    st.flags   = 0;
    if (s_sensor_ok & ARIADNA_SENS_BARO) st.flags |= ARIADNA_NAV_BARO_OK;
    if (s_sensor_ok & ARIADNA_SENS_IMU)  st.flags |= ARIADNA_NAV_IMU_OK;
    if (s_sensor_ok & ARIADNA_SENS_MAG)  st.flags |= ARIADNA_NAV_MAG_OK;
    if (gps_fix_fresh && gps.fix >= 3)   st.flags |= ARIADNA_NAV_GPS_FIX;
    if (s_est.have_pad_reference())      st.flags |= ARIADNA_NAV_PAD_REF;
    if (s_est.have_origin())             st.flags |= ARIADNA_NAV_POS_ORIGIN;
    if (s_est.gps_aided(now_ms))         st.flags |= ARIADNA_NAV_GPS_AIDED;
    if (s_est.zupt())                    st.flags |= ARIADNA_NAV_ZUPT;
    // Two separate facts, and the difference between them is diagnostic
    // gold on the pad: UWB_OK means the radio is ranging, UWB_AIDED means
    // the filter accepted what it produced.
    if (uwb_healthy_now)                 st.flags |= ARIADNA_NAV_UWB_OK;
    if (s_est.uwb_aided(now_ms))         st.flags |= ARIADNA_NAV_UWB_AIDED;
    if (s_est.lidar_aided(now_ms))       st.flags |= ARIADNA_NAV_LIDAR_OK;

    // VALID is what unlocks control on the Navigation MCU, so it demands
    // everything the guidance law actually depends on: an attitude, a
    // vertical channel, and an altitude that means height above the pad.
    // GPS is deliberately NOT required — the landing burn is flown on the
    // barometer and the IMU, and a lost fix must not disarm the vehicle.
    const bool core_ok = (s_sensor_ok & ARIADNA_SENS_IMU) &&
                         (s_sensor_ok & ARIADNA_SENS_BARO) &&
                         s_est.have_pad_reference() &&
                         (s_post_pass || s_hil_active);
    if (core_ok) st.flags |= ARIADNA_NAV_VALID;

    link_send(ARIADNA_PKT_NAV_STATE, &st, sizeof(st));

    // ---- status, 20 Hz -------------------------------------------------
    // Also sent from this core, so the DMA transmit ring has exactly one
    // producer and needs no lock.
    if (millis() >= next_status_ms) {
        next_status_ms = millis() + 1000 / ARIADNA_STATUS_HZ;

        ariadna_pos_status_t ps;
        memset(&ps, 0, sizeof(ps));
        ps.t_ms         = millis();
        ps.rx_ok        = s_rx.rx_ok;
        ps.rx_bad       = s_rx.rx_crc + s_rx.rx_len;
        ps.fusion_hz    = s_att.hz;
        ps.pad_pressure = s_est.pad_pressure();
        ps.pad_alt_msl  = gps_fix_fresh ? gps.alt_msl : 0.0f;
        ps.roll         = roll;
        ps.pitch        = pitch;
        ps.yaw          = heading;
        ps.temp_c       = s_hil_active ? s_hil_temp_c : sensor.readTemperature();
        ps.sigma_pos_h  = s_est.sigma_pos_h();
        ps.sigma_vel_h  = s_est.sigma_vel_h();
        ps.sensor_ok    = s_sensor_ok;
        ps.imu_overflow = s_hil_active ? 0u : (uint16_t)sensor.imu.getFIFOOverflowCount();
        ps.cal_state    = s_cal_state;
        ps.uwb_sigma_h  = s_est.uwb_sigma_h();
        ps.uwb_resid    = s_uwb_fix.residual_rms;
        ps.uwb_anchors  = s_hil_active ? s_hil_uwb_fresh_n : s_uwb.fresh();
        ps.uwb_mask     = s_uwb_fix.mask;
        ps.uwb_mode     = s_uwb_fix.mode;
        ps.uwb_rejects  = s_est.uwb_rejects();
        ps.baro_trim    = s_est.baro_trim();
        ps.lidar_m      = s_hil_active
                            ? (s_hil_lidar_fix.valid ? s_hil_lidar_fix.range_m : 0.0f)
                            : (s_lidar.healthy() ? s_lidar.range_m() : 0.0f);
        {
            const uint16_t lstr = s_hil_active ? s_hil_lidar_strength : s_lidar.strength();
            uint8_t s8 = (uint8_t)(lstr > 65279u ? 255u : (lstr >> 8));
            if (s8 == 0 && lstr >= TFLUNA_MIN_SIGNAL) s8 = 1;
            ps.lidar_strength = s8;
        }
        ps.fw_version   = ARIADNA_FW_VERSION;
        ps.param_crc    = ariadna_params_crc(&s_params);
        ps.params_seen  = s_params_seen_n;
        if (s_hil_active) {
            ps.ins_mode = 254;
            ps.att_src  = 2;
        } else {
#if ARIADNA_USE_INSLIB
            ps.ins_mode = (uint8_t)ins.getMode();
            ps.att_src  = 1;
#else
            ps.ins_mode = 255;
            ps.att_src  = 0;
#endif
        }

        if (have_gps) {
            if (gps.fix_ms != 0u) {
                ps.lat     = gps.lat_1e7;
                ps.lon     = gps.lon_1e7;
                ps.gps_alt = gps.alt_msl;
            }
            if (gps_connected) {
                ps.sats     = gps.sats;
                ps.hdop_x10 = gps.hdop_x10;
            }
            if (gps_fix_fresh) {
                ps.fix      = gps.fix;
            }
        }

        link_send(ARIADNA_PKT_POS_STATUS, &ps, sizeof(ps));
    }

    // ---- vibration spectrum, when core 1 has finished a frame (~2 Hz) -------
    // One part per tick, so a tick never queues more than one extra frame.
    {
        static uint8_t vib_part = 0;
        if (__atomic_load_n(&s_vib_ready, __ATOMIC_ACQUIRE)) {
            ariadna_vib_t &vf = s_vib_frame[vib_part];
            if (s_have_master && s_master.state >= ARIADNA_STATE_ASCENT &&
                s_master.state <= ARIADNA_STATE_LANDED)
                vf.stat |= ARIADNA_VIB_ST_FLIGHT;
            link_send(ARIADNA_PKT_VIB, &vf, sizeof(vf));
            if (++vib_part >= 2) {
                vib_part = 0;
                __atomic_store_n(&s_vib_ready, false, __ATOMIC_RELEASE);
            }
        }
    }

    // ---- UWB per-anchor diagnostics, 2 Hz ----------------------------------
    // Built from values already in memory (no I2C traffic) so the GUI can
    // display each anchor's status, distance, RSSI and age.
    {
        static uint32_t next_uwb_diag_ms = 0;
        if ((int32_t)(now_ms - next_uwb_diag_ms) >= 0) {
            next_uwb_diag_ms = now_ms + 1000u / ARIADNA_UWB_DIAG_HZ;
            ariadna_uwb_diag_t ud;
            if (s_hil_active) {
                memset(&ud, 0, sizeof(ud));
                ud.t_ms        = now_ms;
                ud.tag_present = 1;
                ud.tag_flags   = ARIADNA_UWB_LF_RADIO_UP |
                                 (s_hil_uwb_fresh_n > 0u ? ARIADNA_UWB_LF_RANGING : 0u);
                const uint8_t na = UWB_ANCHOR_COUNT < 4u ? UWB_ANCHOR_COUNT : 4u;
                ud.n_anchors   = na;
                const uint32_t age = (s_hil_uwb_last_ms != 0u)
                                         ? (uint32_t)(now_ms - s_hil_uwb_last_ms)
                                         : 0xFFFFu;
                for (uint8_t i = 0; i < 4u; i++) {
                    ariadna_uwb_anchor_diag_t &a = ud.anchor[i];
                    if (i >= na) {
                        a.range_cm = ARIADNA_UWB_RANGE_NONE;
                        a.age_ms   = 0xFFFFu;
                        continue;
                    }
                    a.addr = s_uwb_anchors[i].addr;
                    if ((s_hil_pkt.uwb_mask & (uint8_t)(1u << i)) &&
                        s_hil_pkt.uwb_range_cm[i] > 0u && s_hil_uwb_last_ms != 0u) {
                        a.range_cm = s_hil_pkt.uwb_range_cm[i];
                        a.age_ms   = (uint16_t)(age > 65534u ? 65534u : age);
                        a.rxp_dbm  = -68;
                        a.flags    = (age <= UWB_RANGE_MAX_AGE_MS ? ARIADNA_UWBA_FRESH : 0u) |
                                     ((s_uwb_fix.mask & (uint8_t)(1u << i)) ? ARIADNA_UWBA_USED : 0u);
                    } else {
                        a.range_cm = ARIADNA_UWB_RANGE_NONE;
                        a.age_ms   = 0xFFFFu;
                        a.rxp_dbm  = 0;
                        a.flags    = 0;
                    }
                }
            } else {
                s_uwb.fill_diag(&ud, now_ms, s_uwb_fix.mask);
            }
            link_send(ARIADNA_PKT_UWB_DIAG, &ud, sizeof(ud));
        }
    }

    // ---- GPS link diagnostics, 5 Hz ----------------------------------------
    // Separates "receiver disconnected / silent" from "connected, waiting for
    // a fix" and reports how old both the last NMEA sentence and the last
    // valid fix are.
    {
        static uint32_t next_gps_diag_ms = 0;
        if ((int32_t)(now_ms - next_gps_diag_ms) >= 0) {
            next_gps_diag_ms = now_ms + 1000u / ARIADNA_GPS_DIAG_HZ;
            ariadna_gps_diag_t gd;
            memset(&gd, 0, sizeof(gd));
            gd.t_ms       = now_ms;
            gd.rx_age_ms  = gps_rx_age_ms;
            gd.fix_age_ms = gps_fix_age_ms;
            gd.sentences  = have_gps ? gps.sentences : 0u;
            gd.connected  = gps_connected ? 1u : 0u;
            gd.fix_state  = gps_fix_fresh ? gps.fix : 0u;
            link_send(ARIADNA_PKT_GPS_DIAG, &gd, sizeof(gd));
        }
    }

    // ---- GPS UTC time sync, 1 Hz -------------------------------------------
    // Feeds Master MCU an accurate UTC time-of-day (compensated for NMEA age
    // and receiver latency) to align the 10-second LoRa uplink RX windows.
    {
        static uint32_t next_gps_time_ms = 0;
        if ((int32_t)(now_ms - next_gps_time_ms) >= 0) {
            next_gps_time_ms = now_ms + 1000u;
            ariadna_gps_time_t gt;
            memset(&gt, 0, sizeof(gt));
            gt.t_ms = now_ms;
            if (!s_hil_active && have_gps && gps.utc_valid) {
                const int32_t du = (int32_t)(now_ms - gps.utc_t_ms);
                const uint32_t utc_age_ms = du > 0 ? (uint32_t)du : 0u;
                if (utc_age_ms < 5000u) {
                    const uint32_t elapsed = utc_age_ms +
                                             (uint32_t)(PRM(POS_GPS_LATENCY) > 0.0f ? PRM(POS_GPS_LATENCY) : 0.0f);
                    gt.utc_ms   = (gps.utc_ms + elapsed) % 86400000u;
                    gt.utc_date = gps.utc_date;
                    gt.valid    = 1;
                }
            }
            link_send(ARIADNA_PKT_GPS_TIME, &gt, sizeof(gt));
        }
    }

    // ---- raw sensor data, on request ---------------------------------------
    // Only while the GUI's switch is on (ARIADNA_MST_RAW_IMU in the Master's
    // broadcast) and never in flight. Built from values already in memory:
    // no bus transaction, and above all no IMU FIFO read - that FIFO
    // belongs to the attitude filter alone (see accel_magnitude_g()).
    {
        static uint32_t next_raw_ms = 0;
        static float    mag_cal[3] = { 0.0f, 0.0f, 0.0f };
        static float    mag_last[3] = { 0.0f, 0.0f, 0.0f };
        const bool want = !s_hil_active && s_have_master &&
                          (s_master.flags & ARIADNA_MST_RAW_IMU) && !in_flight;
        if (want && (int32_t)(now_ms - next_raw_ms) >= 0) {
            next_raw_ms = now_ms + 1000u / ARIADNA_RAW_IMU_HZ;
            ariadna_raw_imu_t r;
            memset(&r, 0, sizeof(r));
            r.t_ms = now_ms;
#if ARIADNA_USE_INSLIB
            // INSLIB's epoch, in its FRD body = board (X, -Y, -Z) with the
            // ComponentsUp mount set in attitude_begin(); back to board axes.
            const ins_measurements_t &m = ins.lastMeasurements();
            const float k_a = 1.0f / 9.80665f, k_g = (float)RAD_TO_DEG;
            r.acc_g[0]   =  m.acc.data[0] * k_a;
            r.acc_g[1]   = -m.acc.data[1] * k_a;
            r.acc_g[2]   = -m.acc.data[2] * k_a;
            r.gyr_dps[0] =  m.gyr.data[0] * k_g;
            r.gyr_dps[1] = -m.gyr.data[1] * k_g;
            r.gyr_dps[2] = -m.gyr.data[2] * k_g;
            // m.gyr is the sensor reading BEFORE INSLIB's bias estimate, so it
            // never settles to zero however often the gyro is calibrated (the
            // GUI's |w| stayed high after "Kalibrovat gyro"). Report the rate the
            // filter actually uses - bias removed, deg/s - when it has one.
            {
                float wr = 0.0f, wp = 0.0f, wy = 0.0f;
                if (ins.getAngularRate(wr, wp, wy)) {
                    r.gyr_dps[0] =  wr;
                    r.gyr_dps[1] = -wp;
                    r.gyr_dps[2] = -wy;
                }
            }
            if (m.mag.is_valid) {
                mag_cal[0] = m.mag.data[0]; mag_cal[1] = -m.mag.data[1]; mag_cal[2] = -m.mag.data[2];
            }
            r.src = 1;
#else
            r.acc_g[0] = (float)fusion.lastAx; r.acc_g[1] = (float)fusion.lastAy; r.acc_g[2] = (float)fusion.lastAz;
            r.gyr_dps[0] = (float)fusion.lastGx; r.gyr_dps[1] = (float)fusion.lastGy; r.gyr_dps[2] = (float)fusion.lastGz;
            r.src = 0;
#endif
            for (uint8_t i = 0; i < 3; i++)       // a = (raw - off) * scale, inverted
                r.acc_raw_g[i] = r.acc_g[i] / (ACC_SCALE[i] != 0.0f ? ACC_SCALE[i] : 1.0f) + ACC_OFFSET[i];
            r.mag_ut[0] = sensor.mag.x; r.mag_ut[1] = sensor.mag.y; r.mag_ut[2] = sensor.mag.z;
            r.mag_fresh = (r.mag_ut[0] != mag_last[0] || r.mag_ut[1] != mag_last[1] ||
                           r.mag_ut[2] != mag_last[2]) ? 1 : 0;
            memcpy(mag_last, r.mag_ut, sizeof(mag_last));
#if ARIADNA_USE_INSLIB
            memcpy(r.mag_cal_ut, mag_cal, sizeof(mag_cal));
#else
            memcpy(r.mag_cal_ut, r.mag_ut, sizeof(mag_cal));   // fusion keeps its fit private
#endif
            r.pressure_pa = last_p_pa;
            r.temp_c      = sensor.readTemperature();
            r.imu_hz      = (uint16_t)(s_att.hz > 0.0f ? s_att.hz : 0.0f);
            sensor.imu.getGyroOffset(r.gyr_off_dps[0], r.gyr_off_dps[1], r.gyr_off_dps[2]);
            link_send(ARIADNA_PKT_RAW_IMU, &r, sizeof(r));
        }
    }

    // ---- annunciator ------------------------------------------------------
    // Last in the tick, after everything that matters. Choosing the colour
    // is arithmetic on values already computed; pushing it to the LED
    // happens in the idle path above and only when it changed.
    annunciate(st.flags, now_ms);
}

// =====================================================================
//  13. CORE 1 — GPS and receiving from the Master
//
//  No sensor bus is touched here, by design. GPS is a UART and the Master
//  link is a UART, so this core can be as bursty as NMEA wants to be
//  without ever delaying a filter step.
//
//  It does not TRANSMIT. Everything outbound goes from core 0, which is
//  what lets the DMA transmit ring be a single-producer structure with no
//  lock in it.
// =====================================================================
/**
 * Send a PCAS command as "$<body>*<checksum>\r\n".
 *
 * The checksum is computed here rather than written out in the constants,
 * so a new command can be added without hand-calculating one — which is
 * the kind of arithmetic that is easy to get wrong and impossible to
 * notice, because a bad checksum makes the receiver ignore the sentence
 * silently.
 */
static void gps_send(const char *body)
{
    uint8_t cs = 0;
    for (const char *p = body; *p; ++p) cs ^= (uint8_t)*p;
    char tail[6];
    snprintf(tail, sizeof(tail), "*%02X\r\n", cs);
    GpsPort.print('$');
    GpsPort.print(body);
    GpsPort.print(tail);
    GpsPort.flush();
}

/** True if plausible NMEA arrives at the currently open baud within `ms`. */
static bool gps_listening(uint32_t ms)
{
    NmeaParser probe;
    probe.begin();
    uint8_t sentences = 0;
    const uint32_t t0 = millis();
    while ((uint32_t)(millis() - t0) < ms) {
        while (GpsPort.available()) {
            if (probe.feed((char)GpsPort.read()) && ++sentences >= 2) return true;
        }
    }
    return false;
}

static void gps_open(uint32_t baud)
{
    GpsPort.end();
    GpsPort.begin(baud);
    delay(50);
}

// PCAS command bodies. Field order for PCAS03 is
// GGA,GLL,GSA,GSV,RMC,VTG,ZDA,ANT,DHV,LPS,res,res,UTC,GST,res,res,res,TIM
static const char *PCAS_BAUD_115200  = "PCAS01,5";
static const char *PCAS_RATE_1HZ     = "PCAS02,1000";
static const char *PCAS_RATE_5HZ     = "PCAS02,200";
static const char *PCAS_NMEA_MINIMAL = "PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0,,,,0";
static const char *PCAS_NMEA_DEFAULT = "PCAS03,1,1,1,1,1,1,0,0,0,0,,,0,0,,,,0";

/**
 * Bring the receiver up at a useful rate.
 *
 * WHY THIS EXISTS. The module boots at 9600 baud emitting 1 Hz. One fix
 * per second is close to worthless to this filter: the vehicle descends
 * at up to 45 m/s, so consecutive fixes are 45 m apart and the whole
 * descent from the guidance entry altitude is covered by about two of
 * them. At 5 Hz the same descent gets ten, which is the difference
 * between GPS anchoring the horizontal channel and merely decorating it.
 *
 * Three steps, each with a way back:
 *
 *   1. Try 115200 first — the module keeps its baud across an MCU reset,
 *      so after the first boot it is probably already there.
 *   2. Otherwise 9600, ask for 115200, reopen and confirm. If the switch
 *      does not take, stay at 9600 and drop to 1 Hz rather than saturate
 *      a link that cannot carry 5 Hz.
 *   3. Trim the sentence set to GGA and RMC, which is everything the
 *      parser reads. If the firmware does not accept that field layout
 *      and goes quiet, put the default set back rather than leave the
 *      receiver mute.
 *
 * Every branch ends with a talking receiver. A silent GPS is survivable
 * here — the landing burn is flown on the barometer and the IMU — but it
 * costs the horizontal channel its only absolute reference, so it is
 * worth this much care to avoid.
 */
static bool gps_configure(void)
{
    gps_open(GPS_FAST_BAUD);
    if (!gps_listening(1500)) {
        gps_open(GPS_BAUD);
        if (!gps_listening(1500)) {
            POS_PRINT("# GPS silent at %lu and %lu - check TX/RX and antenna\n",
                      (unsigned long)GPS_BAUD, (unsigned long)GPS_FAST_BAUD);
            return false;                // gps_keep_talking() carries on
        }
        gps_send(PCAS_BAUD_115200);
        delay(200);
        gps_open(GPS_FAST_BAUD);
        if (!gps_listening(1500)) {
            gps_open(GPS_BAUD);
            gps_send(PCAS_RATE_1HZ);
            POS_PRINT("# GPS stayed at %lu, 1 Hz\n", (unsigned long)GPS_BAUD);
            return false;
        }
    }

    gps_send(PCAS_RATE_5HZ);
    delay(100);
    gps_send(PCAS_NMEA_MINIMAL);
    delay(150);
    if (!gps_listening(2000)) {
        gps_send(PCAS_NMEA_DEFAULT);
        delay(150);
        POS_PRINT("# GPS rejected the trimmed sentence set, default restored\n");
    }

    POS_PRINT("# GPS at %lu baud, 5 Hz\n", (unsigned long)GPS_FAST_BAUD);
    return true;
}

// Afterwards: keep it talking (ariadna_gps_link.h). Nothing here waits.
static gps_link_t s_gps_link;

static void gps_keep_talking(bool heard)
{
    const gps_link_action_t a = gps_link_step(&s_gps_link, heard, millis());
    switch (a) {
    case GPS_DO_OPEN_SLOW:   GpsPort.end(); GpsPort.begin(GPS_BAUD);      break;
    case GPS_DO_OPEN_FAST:   GpsPort.end(); GpsPort.begin(GPS_FAST_BAUD); break;
    case GPS_DO_ASK_FAST:    gps_send(PCAS_BAUD_115200);                  break;
    case GPS_DO_SET_RATE:    gps_send(PCAS_RATE_5HZ); gps_send(PCAS_NMEA_MINIMAL); break;
    case GPS_DO_SET_SLOW:    gps_send(PCAS_RATE_1HZ);                     break;
    case GPS_DO_DEFAULT_SET: gps_send(PCAS_NMEA_DEFAULT);                 break;
    default: break;
    }
}

void setup1()
{
    // The Master port is opened by core 0, which also owns the transmit
    // ring. Wait for it rather than racing it.
    while (!s_core0_ready) tight_loop_contents();

    const bool fast = gps_configure();
    s_nmea.begin();
    gps_link_init(&s_gps_link, fast, fast, millis());
}

void loop1()
{
    // ---- GPS -------------------------------------------------------------
    // Bounded per pass so a burst of sentences cannot monopolise the core.
    // At 9600 baud the module cannot produce more than about one byte per
    // millisecond anyway; the bound is insurance, not throughput.
    bool heard = false;
    for (int i = 0; i < 64 && GpsPort.available(); i++) {
        if (s_nmea.feed((char)GpsPort.read())) {
            gps_publish(&s_nmea.fix());
            heard = true;
        }
    }
    gps_keep_talking(heard);

    // ---- inbound from the Master -------------------------------------------
    link_poll();

    // ---- vibration spectrum (section 7c) -------------------------------------
    vib_core1();
}
