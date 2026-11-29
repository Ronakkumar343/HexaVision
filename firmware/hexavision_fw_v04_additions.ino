/**
 * HexaVision Firmware v0.4 additions — Nov 8 evening block
 * Builds on v0.2 (tripod walk, turn-in-place, tilt guard, battery warn)
 * and the v0.3 wave gait. Adds: lateral crab walk, throttle ramp, and
 * a MODE_CRAB entry. Same leg_ik API, same servo map.
 */

// ---- v0.4: gait mode set gains crab + throttle ----
enum GaitMode { MODE_WALK, MODE_TURN, MODE_WAVE, MODE_CRAB };
GaitMode gait_mode = MODE_WALK;

// throttle: 0..1, scales stride and cycle. Ramped, never jumps, so the
// swing rate check (47 deg/s at full stride, DS3218MG does 375 deg/s)
// cannot be exceeded by a step change in commanded speed.
float g_throttle = 0.6f;          // walking default
const float THROTTLE_RAMP = 0.25f;  // per second, max change

float apply_throttle_ramp(float target, float dt_s) {
  float d = target - g_throttle;
  float lim = THROTTLE_RAMP * dt_s;
  if (d >  lim) d =  lim;
  if (d < -lim) d = -lim;
  g_throttle += d;
  if (g_throttle < 0.0f) g_throttle = 0.0f;
  if (g_throttle > 1.0f) g_throttle = 1.0f;
  return g_throttle;
}

// ---- v0.4: lateral crab walk --------------------------------------
// Pure sideways translation. The hip yaw is the axis that moves the foot
// laterally, so crab uses hip stride on BOTH leg pairs, sign-mirrored
// left/right, with the same tripod grouping (A: LF LR RM / B: LM RF RR).
// Femur holds the neutral carry angle, lift 24 deg on swing legs.
// Sign map: left legs push +y, right legs push -y, so the body slides
// toward its left while every grounded foot stays its contact point.
void leg_ik_crab(LegId leg, float stride_deg, float lift_deg, bool stance) {
  uint8_t hip = 2 * leg, fem = 2 * leg + 1;
  bool left_side = (leg == LF || leg == LM || leg == LR);
  float hip_cmd = 90.0f + (left_side ? -(stride_deg + CRAB_YAW_OFFSET_DEG)
                                      : (stride_deg + CRAB_YAW_OFFSET_DEG));
  if (stance) { set_servo_deg(hip, hip_cmd); set_servo_deg(fem, NEUTRAL_FEMUR_DEG); }
  else        { set_servo_deg(hip, hip_cmd + (left_side ? 2*stride_deg : -2*stride_deg));
                set_servo_deg(fem, NEUTRAL_FEMUR_DEG + lift_deg); }
}

// v0.4.1 margin fix: calibrated sweep (crab_margin_sweep_v04.json) showed the
// baseline crab pose rides at a 10.5 mm worst margin. Widening the stance by
// 20 mm at neutral lifts the worst margin to 30.5 mm at unchanged speed.
const float CRAB_STRIDE_MAX  = 12.0f;   // deg
const float CRAB_FOOT_OFFSET = 20.0f;   // mm, stance widening at neutral
// hip yaw that puts each foot 20 mm further out, effective lateral reach
// taken as the 95 mm hip offset (asin(20/95)). Sign verified on the bench
// with the servo map before the first crab run.
const float CRAB_YAW_OFFSET_DEG = 12.2f;

void gait_crab(float phase, float throttle) {
  const float LIFT = 24.0f;
  float stride = CRAB_STRIDE_MAX * throttle;
  for (int i = 0; i < 3; i++) {
    bool a_swing = phase < DUTY;
    leg_ik_crab(TRIPOD_A[i], stride, LIFT, a_swing ? false : true);
    leg_ik_crab(TRIPOD_B[i], stride, LIFT, a_swing ? true : false);
  }
}
