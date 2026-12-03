
// show_loop_v2.h - Maker Faire demo script for HexaVision, v2 (Dec 3)
// Adds on top of v0.3 show_loop.h:
//   - SCAN state: lost-target scan-lite. FOLLOW loses the target -> slow
//     4-deg scan turn for up to SCAN_TIMEOUT_MS; re-acquired -> FOLLOW,
//     timed out -> BOW (the demo bows out instead of hunting forever).
//   - OBSTACLE hysteresis, matching the gait layer's sonar numbers
//     (sonar_avoid_v05 probe3): enter < SONAR_ENTER_CM, resume only at
//     >= SONAR_RESUME_CM, so a 20-25 cm band holds OBSTACLE with zero
//     chatter instead of flip-flopping.
//   - Sonar always wins over SCAN (OBSTACLE preempts, like the gait FSM).
// States: WAKE (staggered servo enable), GREET (wave gait 1 cycle),
// FOLLOW (vision re-center), SCAN (lost-target scan-lite),
// OBSTACLE (sonar <20 cm, hop-beat on wave gait), BOW (end loop).
#ifndef SHOW_LOOP_V2_H
#define SHOW_LOOP_V2_H
enum ShowStateV2 { SW_WAKE, SW_GREET, SW_FOLLOW, SW_SCAN, SW_OBSTACLE, SW_BOW };

#define SONAR_ENTER_CM   20.0f   // same threshold as the gait sonar layer
#define SONAR_RESUME_CM  25.0f   // hysteresis: hold OBSTACLE until 25 cm
#define SCAN_STEP_DEG    4.0f
#define SCAN_TIMEOUT_MS  6000    // 6 s of scanning, then bow out

struct ShowCtxV2 { ShowStateV2 s; uint32_t scan_ms; };

ShowStateV2 show_step_v2(ShowCtxV2& c, bool target_ok, float sonar_cm) {
  switch (c.s) {
    case SW_WAKE:     c.s = SW_GREET; break;              // staggered enable done
    case SW_GREET:    c.s = SW_FOLLOW; break;             // one wave cycle done
    case SW_FOLLOW:
      if (sonar_cm < SONAR_ENTER_CM) { c.s = SW_OBSTACLE; }
      else if (!target_ok)           { c.s = SW_SCAN; c.scan_ms = 0; }
      break;
    case SW_SCAN:
      if (sonar_cm < SONAR_ENTER_CM)      { c.s = SW_OBSTACLE; }  // sonar wins
      else if (target_ok)                 { c.s = SW_FOLLOW; }
      else if (c.scan_ms >= SCAN_TIMEOUT_MS) { c.s = SW_BOW; }
      break;
    case SW_OBSTACLE:
      if (sonar_cm >= SONAR_RESUME_CM) c.s = SW_FOLLOW;         // hysteresis resume
      break;                                                    // else hop-beat holds
    case SW_BOW:      c.s = SW_WAKE; break;               // loop for the queue
  }
  return c.s;
}
#endif
