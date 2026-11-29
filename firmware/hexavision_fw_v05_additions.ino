/**
 * HexaVision Firmware v0.5 additions - Nov 9 evening block
 * FSM hardening from the edge-case harness (tests/fsm_edge_results_v05.json).
 * Builds on v0.2 (walk/turn/tilt/battery), v0.3 (wave, SCAN, deadband turn)
 * and v0.4 (crab + throttle ramp). Same leg_ik API, same servo map.
 */

// --- v0.5: TURN exit hysteresis ------------------------------------
// Edge test 7: with exit == enter (40 px), a target hovering at 41 px
// with +/-2 px sensor noise chatters WALK<->TURN 199 times in 120 cycles.
// Fix: enter TURN above 40 px, exit only below TURN_EXIT_PX (20 px,
// half band). A target inside the band holds the current gait.
const float TURN_ENTER_PX  = 40.0f;   // deadband from v0.3, unchanged
const float TURN_EXIT_PX   = 20.0f;   // half band, exit-only threshold

// in the WALK/TURN section of the control loop, replace the bare deadband
// check with the band version. g_target_offset_px is the vision x-error.
void fsm_turn_band(float target_offset_px) {
  if (gait_mode == MODE_WALK && fabsf(target_offset_px) > TURN_ENTER_PX) {
    gait_mode = MODE_TURN;            // start steering toward the target
  } else if (gait_mode == MODE_TURN &&
             fabsf(target_offset_px) < TURN_EXIT_PX) {
    gait_mode = MODE_WALK;            // well inside the band: release
  }
  // between 20 and 40 px: hold the current mode, no chatter
}

// --- v0.5: AVOID resume rule, made explicit -------------------------
// The doc said "resume" without naming what. Harness probes 1-2: AVOID
// must return to the gait it preempted (WALK resumes WALK, TURN resumes
// TURN), and holds between sonar_enter 20 and sonar_clear 25 cm.
GaitMode g_avoid_resume = MODE_WALK;  // set on entry, restored on clear

void fsm_avoid_enter(void) {
  g_avoid_resume = gait_mode;         // remember what was running
}
void fsm_avoid_clear(void) {
  gait_mode = g_avoid_resume;         // probes 1+2: both resume correctly
}

// --- v0.5: SCAN is preemptible and returns to WALK ------------------
// Probe 7: sonar < 20 cm preempts SCAN like any mode. After a full scan
// with no target found, return to WALK (not TURN) and hold heading.
void fsm_scan_complete(void) {
  gait_mode = MODE_WALK;
}

/*
 * Tilt guard v2 (tuned Nov 10, tests/imu_tilt_v05.json):
 * replace the single-sample SAFE_TILT check with a complementary
 * filter at 100 Hz plus a dwell counter before FALLEN.
 *   TILT_ALPHA 0.98f   (filter weight, tau ~0.49 s at 100 Hz)
 *   TILT_DWELL_MS 400  (est above 25 deg this long -> FALLEN)
 * Walk vibration peaks the estimate at ~4 deg; bumps to 30 deg held
 * 150-300 ms stay clear; tip-over trips ~0.55 s after the event.
 */
#define TILT_ALPHA       0.98f
#define TILT_DWELL_MS    400
