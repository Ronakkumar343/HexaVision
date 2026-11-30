/**
 * HexaVision Firmware v0.1  —  Nov 8, 2026 demo build
 * ESP32-S3 DevKitC-1 + PCA9685 (ch0-11) + 12x DS3218MG servos
 * Hardware map from ASSEMBLY.md Step 6.
 */
#include <Wire.h>

// ---- I2C / PCA9685 ----
#define SDA_PIN 21
#define SCL_PIN 22
#define PCA_ADDR 0x40
#define PWM_FREQ 50          // Hz
#define OSC_FREQ 25000000.0  // internal osc
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// ---- Sensor pins ----
#define HC_TRIG 4
#define HC_ECHO 5
#define OBSTACLE_STOP_CM 20

// ---- Leg geometry (mm) ----
const float COXA  = 34.0;
const float FEMUR = 76.0;
const float NEUTRAL_FEMUR_DEG = 28.0;  // below horizontal

// ---- Servo map (PCA9685 ch) per ASSEMBLY.md ----
// 0 LF_HIP 1 LF_FEM 2 LM_HIP 3 LM_FEM 4 LR_HIP 5 LR_FEM
// 6 RF_HIP 7 RF_FEM 8 RM_HIP 9 RM_FEM 10 RR_HIP 11 RR_FEM
enum LegId { LF, LM, LR, RF, RM, RR, N_LEGS };

struct ServoCal { uint8_t ch; int16_t trim; float min_deg, max_deg; };
ServoCal g_cal[12] = {
  { 0,   0, 20, 160}, { 1,   0, 10, 80},   // LF
  { 2,   0, 20, 160}, { 3,   0, 10, 80},   // LM
  { 4,   0, 20, 160}, { 5,   0, 10, 80},   // LR
  { 6,   0, 20, 160}, { 7,   0, 10, 80},   // RF
  { 8,   0, 20, 160}, { 9,   0, 10, 80},   // RM
  {10,   0, 20, 160}, {11,   0, 10, 80},   // RR
};

// ---- gait ----
enum GaitMode { MODE_WALK, MODE_TURN };
GaitMode gait_mode = MODE_WALK;
const float CYCLE_MS = 1200.0;   // one full tripod cycle
const float DUTY     = 0.5;      // 3 legs grounded at any time
// tripod A swings: LF, LR, RM ; tripod B: LM, RF, RR
const LegId TRIPOD_A[3] = { LF, LR, RM };
const LegId TRIPOD_B[3] = { LM, RF, RR };

void pca_write(uint8_t ch, uint16_t off_counts) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);            // LED0_ON_L
  Wire.write(0x00); Wire.write(0x00);   // ON = 0
  Wire.write(off_counts & 0xFF);
  Wire.write(off_counts >> 8);
  Wire.endTransmission();
}

void set_servo_deg(uint8_t ch, float deg) {
  ServoCal &c = g_cal[ch];
  float d = constrain(deg + c.trim * 0.1f, c.min_deg, c.max_deg);
  uint16_t us = SERVO_MIN_US + (uint16_t)((SERVO_MAX_US - SERVO_MIN_US) * d / 180.0f);
  uint16_t counts = (uint16_t)(us * (PWM_FREQ * 4096.0f) / 1000.0f / 1000.0f);
  pca_write(c.ch, counts);
}

// ---- 2-DOF leg inverse kinematics (hip yaw + femur pitch, planar) ----
void leg_ik(LegId leg, float stride_deg, float lift_deg, bool stance) {
  uint8_t hip = 2 * leg, fem = 2 * leg + 1;
  if (stance) { set_servo_deg(hip, 90.0f - stride_deg); set_servo_deg(fem, NEUTRAL_FEMUR_DEG); }
  else        { set_servo_deg(hip, 90.0f + stride_deg); set_servo_deg(fem, NEUTRAL_FEMUR_DEG + lift_deg); }
}

// ---- tripod gait engine ----
void gait_step(float phase) {           // phase 0..1
  const float STRIDE = 14.0f, LIFT = 24.0f;  // 24.1 mm foot raise > 24 mm ground clearance (kinematics_tests.json)
  for (int i = 0; i < 3; i++) {
    bool a_swing = phase < DUTY;        // A swings first half
    leg_ik(TRIPOD_A[i], STRIDE, LIFT, a_swing ? false : true);
    leg_ik(TRIPOD_B[i], STRIDE, LIFT, a_swing ? true : false);
  }
}

// ---- HC-SR04 ----
float read_distance_cm() {
  digitalWrite(HC_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(HC_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(HC_TRIG, LOW);
  uint32_t t = pulseIn(HC_ECHO, HIGH, 30000);
  if (t == 0) return 999.0f;
  return t * 0.0343f / 2.0f;
}


// ---- v0.2 additions -------------------------------------------------------
// MPU-6050 tilt guard: abort gait if pitch/roll exceeds SAFE_TILT
#define MPU_ADDR 0x68
#define SAFE_TILT_DEG 25.0

bool mpu_ok = false;

void mpu_init() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // +/-500 dps
  mpu_ok = true;
}

bool mpu_read_tilt(float &pitch, float &roll) {
  if (!mpu_ok) return false;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B); Wire.endTransmission();
  if (Wire.requestFrom(MPU_ADDR, 6) != 6) { mpu_ok = false; return false; }
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  pitch = atan2(-ax, sqrt((float)ay*ay + (float)az*az)) * 57.2958f;
  roll  = atan2( ay, sqrt((float)ax*ax + (float)az*az)) * 57.2958f;
  return true;
}

// turn-in-place: repeated 4 deg no-slip steps rotate the body around COM (sim: stable 54.2 mm margin)
void gait_turn(float phase, float sweep_deg) {
  const float LIFT = 24.0f;
  for (int i = 0; i < 3; i++) {
    bool a_swing = phase < DUTY;
    float swing = a_swing ? -sweep_deg : sweep_deg;
    uint8_t hipA = 2 * TRIPOD_A[i], hipB = 2 * TRIPOD_B[i];
    set_servo_deg(hipA, 90.0f + (a_swing ? sweep_deg : 0));   // A legs sweep while swinging
    set_servo_deg(hipB, 90.0f - (a_swing ? 0 : sweep_deg));   // B legs sweep while swinging
    set_servo_deg(hipA + 1, NEUTRAL_FEMUR_DEG + (a_swing ? LIFT : 0));
    set_servo_deg(hipB + 1, NEUTRAL_FEMUR_DEG + (a_swing ? 0 : LIFT));
  }
}

// battery monitor: 2S LiPo through a 1:2 divider on GPIO1 (ADC)
float read_battery_v() {
  uint32_t raw = analogRead(1);
  return raw * (3.3f / 4095.0f) * 2.0f;
}

#define LOW_BATT_V 9.9   // 3S: 3.3 V/cell floor (11.1 V nominal, 12.6 V max)

void setup() {
  Serial.begin(115200);
  pinMode(HC_TRIG, OUTPUT); pinMode(HC_ECHO, INPUT);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  // PCA9685: sleep -> set prescale -> wake -> autoincrement
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.write(0x10); Wire.endTransmission();
  uint8_t prescale = (uint8_t)lroundf(OSC_FREQ / (4096.0f * PWM_FREQ)) - 1;
  Wire.beginTransmission(PCA_ADDR); Wire.write(0xFE); Wire.write(prescale); Wire.endTransmission();
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.write(0x20); Wire.endTransmission();
  for (uint8_t ch = 0; ch < 12; ch++) set_servo_deg(ch, 0);  // neutral (offsets add back)
  mpu_init();
  Serial.println("HexaVision v0.2 up, 12 servos neutral");
}

void loop() {
  float d = read_distance_cm();
  if (d < OBSTACLE_STOP_CM) {          // freeze in place
    Serial.printf("obstacle %.1f cm, holding\n", d);
    delay(200); return;
  }
  static uint32_t t0 = 0;
  if (t0 == 0) t0 = millis();
  float phase = fmodf((millis() - t0) / CYCLE_MS, 1.0f);

  float pitch = 0, roll = 0;
  if (mpu_read_tilt(pitch, roll) &&
      (fabsf(pitch) > SAFE_TILT_DEG || fabsf(roll) > SAFE_TILT_DEG)) {
    // fell or tipped: freeze stance, wait for recovery
    for (uint8_t ch = 0; ch < 12; ch++) set_servo_deg(ch, 0);
    Serial.printf("tilt %.1f/%.1f, frozen\n", pitch, roll);
    delay(500); return;
  }

  if (gait_mode == MODE_TURN) gait_turn(phase, 4.0f);  // no-slip limit per cycle: turn = repeated 4 deg steps
  else                        gait_step(phase);

  static uint32_t last_batt = 0;
  if (millis() - last_batt > 5000) {
    last_batt = millis();
    float v = read_battery_v();
    if (v > 0.5f && v < LOW_BATT_V) Serial.printf("LOW BATTERY %.2f V\n", v);
  }
  delay(20);  // 50 Hz refresh
}

// wave gait (v0.3): one leg swings at a time, 6 x 0.6 s sub-cycles.
// v0.2 figure; Nov 30 re-sim: both gaits bottom out at 42.7 mm, wave's edge is 5 grounded feet
// or when the battery monitor is in the warn band. Uses the leg_ik API
// (stride_deg on the hip, lift_deg on the femur) with the cycloid lift
// profile from the Nov 8 swing study: zero foot speed at touchdown.
void gait_wave(float phase /* 0..1 across the full 3.6 s cycle */) {
  const float STRIDE = 14.0f, LIFT = 24.0f;
  const LegId order[6] = {LF, RF, LM, RM, LR, RR};   // alternate left/right
  int seg = (int)(phase * 6.0f) % 6;
  float s = phase * 6.0f - (float)seg;                 // 0..1 in sub-cycle
  float lift = LIFT * 0.5f * (1.0f - cosf(2.0f * (float)M_PI * s));
  for (int i = 0; i < 6; i++) {
    if (order[seg] == (LegId)i) leg_ik((LegId)i, STRIDE, lift, false);
    else                        leg_ik((LegId)i, 0.0f, 0.0f, true);
  }
}
