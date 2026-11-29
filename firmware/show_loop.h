
// show_loop.h - Maker Faire demo script for HexaVision (v0.3)
// States: WAKE (staggered servo enable), GREET (wave gait 1 cycle),
// FOLLOW (vision: re-center colored target, 4-deg turn steps),
// OBSTACLE (sonar <20 cm -> hop-beat on wave gait), BOW (end loop)
#ifndef SHOW_LOOP_H
#define SHOW_LOOP_H
enum ShowState { SHOW_WAKE, SHOW_GREET, SHOW_FOLLOW, SHOW_OBSTACLE, SHOW_BOW };

ShowState show_step(ShowState s, bool target_ok, float sonar_cm) {
  switch (s) {
    case SHOW_WAKE:     return SHOW_GREET;                     // boot done
    case SHOW_GREET:    return SHOW_FOLLOW;                    // one wave cycle
    case SHOW_FOLLOW:   if (sonar_cm < 20.0f) return SHOW_OBSTACLE;
                        if (!target_ok)      return SHOW_OBSTACLE; // scan-lite: hold
                        return SHOW_FOLLOW;
    case SHOW_OBSTACLE: return SHOW_FOLLOW;                    // after clear step
    case SHOW_BOW:      return SHOW_WAKE;                      // loop for queue
  }
  return s;
}
#endif
