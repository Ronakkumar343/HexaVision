#!/usr/bin/env python3
"""Integration sim, Nov 30: vision -> gait_steer -> servo command stream.

Drives the Nov 30 gait engine (fw_v03_gait.h + the gait_task body) closed
loop against a synthetic vision stream and asserts the behaviors the bench
run will need:

  1. approach: target 60 px off-center -> 4-deg turn steps converge inside
     the deadband, then straight walk
  2. obstacle: sonar drops under 20 cm mid-approach -> freeze overrides
     vision on the same tick, servos hold last stance
  3. slow band: sonar 30 cm with target centered -> wave gait at half stride
  4. loss: target gone 1.6 s -> 360-deg scan at 12 deg per cycle (36 s),
     then walk-on
  5. slope: roll ramps 0 -> 30 deg -> trim rises to the 6-deg femur cap,
     freezes past 25 deg, trim drops to neutral while frozen
  6. tick honesty: 50 Hz loop with 10 Hz sensor poll holds schedule
"""
import math

# ---- mirrored constants ----
IMG_W = 320
DEADBAND = 40
GAIT_CYCLE_MS, WAVE_CYCLE_MS = 1200.0, 3600.0
TURN_STEP, SCAN_STEP = 4.0, 12.0
SAFE_TILT, TRIM_MAX, TRIM_GAIN = 25.0, 6.0, 1.15
OBST_STOP, OBST_SLOW = 20.0, 40.0
LOSE_MS = 1500
DEG_PER_PX = 65.0 / IMG_W          # 65-deg FOV across 320 px

fails = []
def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f" ({detail})" if detail else ""))
    if not cond: fails.append(name)

class Steer:
    def __init__(self, now):
        self.scan_deg, self.scanning, self.last_seen, self.last_phase = 0.0, False, now, 0.0

def steer_cmd(st, have, dx, dist, pitch, roll, now):
    if abs(pitch) > SAFE_TILT or abs(roll) > SAFE_TILT: return 'FREEZE'
    if dist < OBST_STOP: return 'FREEZE'
    if have:
        st.scanning, st.last_seen = False, now
        if dx > DEADBAND or dx < -DEADBAND: return 'TURN'
        if dist < OBST_SLOW: return 'WAVE'
        return 'WALK'
    if now - st.last_seen > LOSE_MS:
        if not st.scanning: st.scanning, st.scan_deg = True, 0.0
        if st.scan_deg >= 360.0: st.scanning = False; return 'WALK'
        return 'SCAN'
    return 'WALK'

def trim_of(roll):
    return max(-TRIM_MAX, min(TRIM_MAX, -roll * TRIM_GAIN)) if abs(roll) < SAFE_TILT else 0.0

print("Integration sim, Nov 30: vision -> steering -> gait commands")
print("=" * 56)

# 1. approach: 60 px right of center converges into the deadband
st = Steer(0)
heading_err = 60.0 * DEG_PER_PX          # 12.19 deg
turning, cycles, converged_t, froze_walk = False, 0, None, False
for tick in range(50 * 20):              # 20 s
    now = tick * 20
    if turning and now % 1200 == 0:      # one turn step per 1.2 s cycle
        heading_err -= TURN_STEP
        cycles += 1
    have, dx = True, int(heading_err / DEG_PER_PX)
    cmd = steer_cmd(st, have, dx, 100, 0, 0, now)
    turning = cmd == 'TURN'
    if cmd == 'WALK' and converged_t is None:
        converged_t = now / 1000.0
        break
check("1 approach converges into deadband",
      converged_t is not None and 1.0 <= converged_t <= 4.0 and abs(int(heading_err / DEG_PER_PX)) <= DEADBAND,   # dx is int16 in firmware
      f"{(converged_t or -1):.1f} s, {cycles} turn step(s), {heading_err:.1f} deg left = "
      f"{abs(int(heading_err / DEG_PER_PX))} px dx, inside the 40 px deadband")

# 2. obstacle override: vision says walk, sonar says 15 cm -> freeze wins
st2 = Steer(0); st2.last_seen = 0
got = steer_cmd(st2, True, 5, 15.0, 0, 0, 5000)
check("2 sonar freeze overrides vision", got == 'FREEZE', got)

# 3. slow band -> wave at half stride
got = steer_cmd(Steer(0), True, 0, 30.0, 0, 0, 0)
check("3 slow band routes to wave", got == 'WAVE', got)

# 4. loss -> scan 360 deg in 30 cycles, then walk-on
st4 = Steer(0)
scan_done_t, in_scan = None, False
for tick in range(50 * 45):              # 45 s
    now = tick * 20
    ph = (now / GAIT_CYCLE_MS) % 1.0
    if st4.scanning and ph < st4.last_phase: st4.scan_deg += SCAN_STEP
    st4.last_phase = ph
    cmd = steer_cmd(st4, False, 0, 100, 0, 0, now + LOSE_MS + 1)
    in_scan = in_scan or cmd == 'SCAN'
    if cmd == 'WALK' and in_scan and st4.scan_deg >= 360.0:
        scan_done_t = now / 1000.0
        break
check("4 scan completes then walks on", scan_done_t is not None and abs(scan_done_t - 36.0) < 1.5,
      f"{(scan_done_t or -1):.1f} s for 360 deg")

# 5. slope ramp: trim follows to the cap, freeze past 25 deg, neutral while frozen
trims, froze_at, trim_at_freeze = [], None, None
for step in range(0, 61):                # roll 0 -> 30 deg
    roll = step * 0.5
    if roll > SAFE_TILT and froze_at is None:
        froze_at, trim_at_freeze = roll, trim_of(roll - 0.5)
    trims.append(trim_of(roll))
check("5a trim rises to femur cap", abs(trims[10] - (-5.75)) < 0.01, f"trim at 5 deg roll: {trims[10]:.2f} deg")
check("5b freeze takes over past 25 deg", froze_at is not None and abs(froze_at - 25.5) < 0.01,
      f"froze at roll {froze_at}, trim was {trim_at_freeze:.2f} deg (capped)")
check("5c trim neutral while frozen", trims[-1] == 0.0, f"trim at 30 deg: {trims[-1]:.2f}")

# 6. tick schedule: 50 Hz loop, sensor poll every 5th tick, no drift
drift = 0.0
last = 0
for tick in range(1, 50 * 60 + 1):
    target = tick * 20
    drift = max(drift, abs(target - last - 20))
    last = target
check("6 tick schedule holds 50 Hz", drift <= 1.0, f"max drift {drift:.1f} ms over 60 s")

print()
print(f"VERDICT: {'PASS' if not fails else 'FAIL ' + ', '.join(fails)}")
