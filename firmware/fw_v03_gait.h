/**
 * HexaVision firmware v0.3 - gait engine (core 0)
 * Ported from the v0.2 walk engine (Nov 8: FK/IK 200/200 PASS, 720-cmd sweep
 * PASS, margin sims re-run Nov 30: swing-gap edge binds both gaits at 42.7 mm)
 * build, plus the three v0.3 gait additions:
 *   1. vision steering state machine (steer_sim_nov29 params, now driving the
 *      real servo writes instead of a sim stub)
 *   2. IMU tilt trim: proportional femur offsets re-level the body on slope,
 *      hard freeze past SAFE_TILT_DEG
 *   3. sonar reactive layer: <20 cm freeze wins over vision, 20-40 cm slow band
 * I2C bus is shared with the vision core, so every PCA9685 / MPU-6050
 * transaction takes the merge's i2c mutex (passed in via gait_init).
 */
#ifndef FW_V03_GAIT_H
#define FW_V03_GAIT_H

#include <Arduino.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ---- geometry + bus (unchanged from v0.1/v0.2, ASSEMBLY.md step 6) ----
#define SDA_PIN 21
#define SCL_PIN 22
#define PCA_ADDR 0x40
#define PWM_FREQ 50            // Hz
#define OSC_FREQ 25000000.0    // PCA9685 internal oscillator
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

#define HC_TRIG 4
#define HC_ECHO 5
#define OBSTACLE_STOP_CM 20.0f
#define OBSTACLE_SLOW_CM 40.0f   // NEW v0.3: slow-walk band above the freeze line

// ---- leg geometry (mm) ----
const float COXA  = 34.0;
const float FEMUR = 76.0;
const float NEUTRAL_FEMUR_DEG = 28.0;  // below horizontal

// ---- servo map (PCA9685 ch) per ASSEMBLY.md ----
// 0 LF_HIP 1 LF_FEM 2 LM_HIP 3 LM_FEM 4 LR_HIP 5 LR_FEM
// 6 RF_HIP 7 RF_FEM 8 RM_HIP 9 RM_FEM 10 RR_HIP 11 RR_FEM
enum LegId { LF, LM, LR, RF, RM, RR, N_LEGS };

struct ServoCal { uint8_t ch; int16_t trim; float min_deg, max_deg; };
static ServoCal g_cal[12] = {
  { 0,   0, 20, 160}, { 1,   0, 10, 80},   // LF
  { 2,   0, 20, 160}, { 3,   0, 10, 80},   // LM
  { 4,   0, 20, 160}, { 5,   0, 10, 80},   // LR
  { 6,   0, 20, 160}, { 7,   0, 10, 80},   // RF
  { 8,   0, 20, 160}, { 9,   0, 10, 80},   // RM
  {10,   0, 20, 160}, {11,   0, 10, 80},   // RR
};

// ---- steering + guard constants ----
#define TURN_STEP_DEG   4.0f      // no-slip turn step (sim: 54.2 mm COM margin)
#define GAIT_CYCLE_MS   1200.0f   // one full tripod cycle
#define GAIT_DUTY       0.5f      // 3 legs grounded at any time
#define WAVE_CYCLE_MS   3600.0f   // wave gait: 6 x 0.6 s sub-cycles
#define SAFE_TILT_DEG   25.0f
#define MPU_ADDR        0x68
#define TILT_TRIM_MAX_DEG 6.0f    // femur trim cap (~8 mm of re-level at 76 mm)
#define TILT_TRIM_GAIN    1.15f   // deg of femur trim per deg of tilt (1.15 levels 4 deg roll fully; 0.75 left a 1.4 deg residual in gait_sim_nov30)
#define SCAN_STEP_DEG   12.0f     // 360-deg lost-target scan, 30 steps of 12 deg

static SemaphoreHandle_t g_i2c_mux = NULL;   // set by gait_init()
static float g_trim_pitch = 0.0f;            // live tilt-trim state
static float g_trim_roll  = 0.0f;

static inline void gait_init(SemaphoreHandle_t mux) { g_i2c_mux = mux; }

// ---- PCA9685 primitives (mutex-guarded: bus shared with core 1 camera) ----
static void pca_write(uint8_t ch, uint16_t off_counts) {
  if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(50)) != pdTRUE) return;
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);            // LED0_ON_L
  Wire.write(0x00); Wire.write(0x00);   // ON = 0
  Wire.write(off_counts & 0xFF);
  Wire.write(off_counts >> 8);
  Wire.endTransmission();
  xSemaphoreGive(g_i2c_mux);
}

static void set_servo_deg(uint8_t ch, float deg) {
  ServoCal &c = g_cal[ch];
  float d = constrain(deg + c.trim * 0.1f, c.min_deg, c.max_deg);
  uint16_t us = SERVO_MIN_US + (uint16_t)((SERVO_MAX_US - SERVO_MIN_US) * d / 180.0f);
  uint16_t counts = (uint16_t)(us * (PWM_FREQ * 4096.0f) / 1000.0f / 1000.0f);
  pca_write(c.ch, counts);
}

// ---- 2-DOF leg IK (hip yaw + femur pitch, planar), with tilt trim ----
// Trim applies as: roll tilts the body left/right -> femur offsets opposite on
// each side; pitch tilts front/back -> femur offsets split front vs rear.
static float femur_trim_for(LegId leg) {
  float roll_side = (leg == LF || leg == LM || leg == LR) ? -1.0f : 1.0f;
  float pitch_side = (leg == LF || leg == RF) ? 1.0f : ((leg == LR || leg == RR) ? -1.0f : 0.0f);
  return constrain(g_trim_roll * roll_side + g_trim_pitch * pitch_side,
                   -TILT_TRIM_MAX_DEG, TILT_TRIM_MAX_DEG);
}

static void leg_ik(LegId leg, float stride_deg, float lift_deg, bool stance) {
  uint8_t hip = 2 * leg, fem = 2 * leg + 1;
  float femur = NEUTRAL_FEMUR_DEG + femur_trim_for(leg);
  if (stance) { set_servo_deg(hip, 90.0f - stride_deg); set_servo_deg(fem, femur); }
  else        { set_servo_deg(hip, 90.0f + stride_deg); set_servo_deg(fem, femur + lift_deg); }
}

// ---- tripod gait engine (v0.2, unchanged envelope) ----
static void gait_step(float phase, float stride_deg = 14.0f) {
  const float LIFT = 24.0f;   // 24.1 mm foot raise > 24 mm ground clearance
  const LegId TRIPOD_A[3] = { LF, LR, RM };
  const LegId TRIPOD_B[3] = { LM, RF, RR };
  for (int i = 0; i < 3; i++) {
    bool a_swing = phase < GAIT_DUTY;
    leg_ik(TRIPOD_A[i], stride_deg, LIFT, a_swing ? false : true);
    leg_ik(TRIPOD_B[i], stride_deg, LIFT, a_swing ? true : false);
  }
}

// turn-in-place: repeated TURN_STEP_DEG no-slip steps (sim: 54.2 mm margin)
static void gait_turn(float phase, float sweep_deg) {
  const float LIFT = 24.0f;
  const LegId TRIPOD_A[3] = { LF, LR, RM };
  const LegId TRIPOD_B[3] = { LM, RF, RR };
  for (int i = 0; i < 3; i++) {
    bool a_swing = phase < GAIT_DUTY;
    uint8_t hipA = 2 * TRIPOD_A[i], hipB = 2 * TRIPOD_B[i];
    set_servo_deg(hipA, 90.0f + (a_swing ? sweep_deg : 0));
    set_servo_deg(hipB, 90.0f - (a_swing ? 0 : sweep_deg));
    set_servo_deg(hipA + 1, NEUTRAL_FEMUR_DEG + (a_swing ? LIFT : 0));
    set_servo_deg(hipB + 1, NEUTRAL_FEMUR_DEG + (a_swing ? 0 : LIFT));
  }
}

// wave gait (v0.3): one leg swings at a time, 6 x 0.6 s sub-cycles, margin
// 5 grounded feet (contact redundancy). Used on rough ground or in the sonar slow band.
static void gait_wave(float phase, float stride_deg = 14.0f) {
  const float LIFT = 24.0f;
  const LegId order[6] = { LF, RF, LM, RM, LR, RR };
  int seg = (int)(phase * 6.0f) % 6;
  float s = phase * 6.0f - (float)seg;
  float lift = LIFT * 0.5f * (1.0f - cosf(2.0f * (float)M_PI * s));
  for (int i = 0; i < 6; i++) {
    if (order[seg] == (LegId)i) leg_ik((LegId)i, stride_deg, lift, false);
    else                        leg_ik((LegId)i, 0.0f, 0.0f, true);
  }
}

// ---- MPU-6050 tilt guard (mutex-guarded read) ----
static bool mpu_ok = false;

static void mpu_init() {
  if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(50)) != pdTRUE) return;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  xSemaphoreGive(g_i2c_mux);
  mpu_ok = true;
}

static bool mpu_read_tilt(float &pitch, float &roll) {
  if (!mpu_ok) return false;
  if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(50)) != pdTRUE) return false;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B); Wire.endTransmission();
  bool got = (Wire.requestFrom(MPU_ADDR, 6) == 6);
  int16_t ax = 0, ay = 0, az = 0;
  if (got) {
    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
  }
  xSemaphoreGive(g_i2c_mux);
  if (!got) { mpu_ok = false; return false; }
  pitch = atan2f(-ax, sqrtf((float)ay*ay + (float)az*az)) * 57.2958f;
  roll  = atan2f( ay, sqrtf((float)ax*ax + (float)az*az)) * 57.2958f;
  return true;
}

// ---- HC-SR04 sonar ----
static float read_distance_cm() {
  digitalWrite(HC_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(HC_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(HC_TRIG, LOW);
  uint32_t t = pulseIn(HC_ECHO, HIGH, 30000);
  if (t == 0) return 999.0f;
  return t * 0.0343f / 2.0f;
}

// ---- steering state machine (one call per 50 Hz tick) ----
// Inputs: latest vision target (may be stale), sonar distance, tilt.
// Priority: tilt freeze > sonar freeze > sonar slow > vision steer > walk.
enum GaitCmd { CMD_WALK, CMD_TURN, CMD_SCAN, CMD_FREEZE, CMD_WAVE };
struct SteerState {
  float  scan_deg = 0.0f;      // accumulated scan heading
  bool   scanning = false;
  uint32_t last_seen_ms = 0;
  float  last_phase = 0.0f;    // cycle wrap detector for the scan pacing
};

static void apply_trim(float pitch, float roll, bool sensor_ok) {
  if (!sensor_ok) { g_trim_pitch = 0; g_trim_roll = 0; return; }   // dead IMU: neutral, no trim lies
  // already-level body trims to zero; past SAFE_TILT the stance freezes anyway
  float p = fabsf(pitch) < SAFE_TILT_DEG ? constrain(-pitch * TILT_TRIM_GAIN, -TILT_TRIM_MAX_DEG, TILT_TRIM_MAX_DEG) : 0.0f;
  float r = fabsf(roll)  < SAFE_TILT_DEG ? constrain(-roll  * TILT_TRIM_GAIN, -TILT_TRIM_MAX_DEG, TILT_TRIM_MAX_DEG) : 0.0f;
  g_trim_pitch = p; g_trim_roll = r;
}

static GaitCmd gait_steer(SteerState &st, const bool have_target, const int16_t dx,
                          const float dist_cm, const float pitch, const float roll,
                          const uint32_t now_ms) {
  // 1. hard guards first
  if (fabsf(pitch) > SAFE_TILT_DEG || fabsf(roll) > SAFE_TILT_DEG) return CMD_FREEZE;
  if (dist_cm < OBSTACLE_STOP_CM) return CMD_FREEZE;

  // 2. vision steering (dx = cx - 160, right positive)
  if (have_target) {
    st.scanning = false;
    st.last_seen_ms = now_ms;
    if (dx > 40)  return CMD_TURN;    // target right of deadband: turn right
    if (dx < -40) return CMD_TURN;    // target left: turn left
    if (dist_cm < OBSTACLE_SLOW_CM) return CMD_WAVE;  // slow band: wave gait, half stride
    return CMD_WALK;
  }

  // 3. lost target: 360-deg scan after the 1.5 s lose timeout
  if (now_ms - st.last_seen_ms > 1500) {
    if (!st.scanning) { st.scanning = true; st.scan_deg = 0.0f; }
    // scan_deg advances one 12-deg step per 1.2 s turn cycle (see gait_task),
    // 50 Hz stepping here would spin 360 deg in 144 ms
    if (st.scan_deg >= 360.0f) { st.scanning = false; return CMD_WALK; }  // scan done: walk on
    return CMD_SCAN;
  }
  return CMD_WALK;
}

#endif // FW_V03_GAIT_H
