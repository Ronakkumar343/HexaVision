/**
 * HexaVision Firmware v0.5 sonar - Nov 12 evening block
 * Real HC-SR04 driver + the AVOID mode it feeds.
 * Builds on v0.2 (walk/turn/tilt/battery), v0.3 (wave, SCAN, deadband turn),
 * v0.4 (crab + throttle ramp) and the v0.5 additions (turn band, AVOID
 * resume helpers, tilt guard v2). Same leg_ik API, same servo map.
 *
 * Hardware (docs/PCB_PLAN.md, docs/PCB_REV_V2_CHECKLIST.md):
 *   HC-SR04 TRIG -> GPIO4 direct (5 V tolerant)
 *   HC-SR04 ECHO -> 10k/20k divider -> GPIO5 (5 V echo down to 3.3 V)
 *   HC-SR04 range 2 cm .. 400 cm, beam ~15 deg
 */

// --- pins + physical constants -------------------------------------
#define SONAR_TRIG_PIN   4
#define SONAR_ECHO_PIN   5
#define SONAR_TIMEOUT_US 25000UL   // 25 ms round trip ~= 4.3 m, past max range
#define SONAR_CM_PER_US  0.0171f   // 343 m/s / 2, at 24 C
#define SONAR_MIN_CM     2.0f
#define SONAR_MAX_CM     400.0f

// --- AVOID thresholds (FIRMWARE_CONSTANTS_V05.md) -------------------
const float SONAR_ENTER_CM = 20.0f;  // OBSTACLE_STOP_CM: enter AVOID below this
const float SONAR_CLEAR_CM = 25.0f;  // resume the preempted gait above this
// 5 cm hysteresis between enter and clear: a wall sitting at 22 cm with
// +/-1 cm echo noise must not chatter AVOID<->gait, same idea as the
// TURN 40/20 px band in the v0.5 additions.

// --- sonar reading pipeline -----------------------------------------
// Median-of-5 readings (each valid 60 ms apart, HC-SR04 re-trigger
// floor) so one glitch bounce never moves the FSM.
const uint8_t  SONAR_MEDIAN_N = 5;
const uint32_t SONAR_SAMPLE_MS = 60;   // >60 us trigger hold, plenty above it
float          g_sonar_cm = SONAR_MAX_CM;   // last valid median, cm
uint32_t       g_sonar_last_ms = 0;
bool           g_sonar_ok = false;

float sonar_read_once_cm(void) {
  digitalWrite(SONAR_TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(SONAR_TRIG_PIN, HIGH);
  delayMicroseconds(10);                 // HC-SR04 wants a 10 us trigger pulse
  digitalWrite(SONAR_TRIG_PIN, LOW);
  uint32_t echo_us = pulseIn(SONAR_ECHO_PIN, HIGH, SONAR_TIMEOUT_US);
  if (echo_us == 0) {                    // timeout: nothing in range this ping
    return -1.0f;
  }
  float cm = echo_us * SONAR_CM_PER_US;
  if (cm < SONAR_MIN_CM || cm > SONAR_MAX_CM) {
    return -1.0f;                        // inside the transducer's blind zone
  }
  return cm;
}

// one pipeline step per loop tick; returns a fresh median when 5 samples
// are in, otherwise keeps the last value and returns -1.0f for "no news".
// Invalid pings (-1) are dropped from the window, not averaged in.
float sonar_step_median(uint32_t now_ms) {
  static float window[SONAR_MEDIAN_N];
  static uint8_t filled = 0;
  if (now_ms - g_sonar_last_ms < SONAR_SAMPLE_MS) return -1.0f;
  g_sonar_last_ms = now_ms;

  float cm = sonar_read_once_cm();
  if (cm > 0.0f) {
    window[filled % SONAR_MEDIAN_N] = cm;
    filled++;
    if (filled >= SONAR_MEDIAN_N) {
      float sorted[SONAR_MEDIAN_N];
      for (uint8_t i = 0; i < SONAR_MEDIAN_N; i++) sorted[i] = window[i];
      for (uint8_t i = 1; i < SONAR_MEDIAN_N; i++) {        // tiny insert sort
        float v = sorted[i]; int8_t j = i - 1;
        while (j >= 0 && sorted[j] > v) { sorted[j+1] = sorted[j]; j--; }
        sorted[j+1] = v;
      }
      g_sonar_cm = sorted[SONAR_MEDIAN_N / 2];
      g_sonar_ok = true;
      return g_sonar_cm;
    }
  }
  return -1.0f;   // still filling the window, or this ping was invalid
}

// --- AVOID mode (docs/STATE_MACHINE.md, v0.5 resume rules) -----------
// AVOID preempts anything (WALK, TURN, CRAB, SCAN). It freezes the gait
// pose (servos hold their last command, no emergency tuck - that stays
// v0.6), remembers what was running in g_avoid_resume, and only
// releases once the median range has been above SONAR_CLEAR_CM for
// AVOID_CLEAR_DWELL_MS so a passing target at 26 cm doesn't drop us
// straight back into its beam.
const uint32_t AVOID_CLEAR_DWELL_MS = 300;
uint32_t g_avoid_clear_since_ms = 0;

void fsm_avoid_step(float sonar_cm, uint32_t now_ms) {
  if (gait_mode != MODE_AVOID && sonar_cm < SONAR_ENTER_CM) {
    fsm_avoid_enter();                    // v0.5 helper: remember the gait
    gait_mode = MODE_AVOID;
    g_avoid_clear_since_ms = 0;
  } else if (gait_mode == MODE_AVOID) {
    if (sonar_cm >= SONAR_CLEAR_CM) {
      if (g_avoid_clear_since_ms == 0) g_avoid_clear_since_ms = now_ms;
      if (now_ms - g_avoid_clear_since_ms >= AVOID_CLEAR_DWELL_MS) {
        fsm_avoid_clear();                // v0.5 helper: restore the gait
        g_avoid_clear_since_ms = 0;
      }
    } else {
      g_avoid_clear_since_ms = 0;         // dipped back inside: restart dwell
    }
  }
  // 20..25 cm with no mode change: hold AVOID or hold the gait, no chatter
}
