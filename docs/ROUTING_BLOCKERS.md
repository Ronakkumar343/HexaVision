# HexaShield rev V3 routing blockers (written Nov 30, 03:05 PKT)

State: the committed board routes 36/39 nets (checker: 40/40 nets PASS,
ERC-clean capture). The A* router re-run on the committed board gets
35/39 with rip-up and cannot free the holdouts by rerouting alone.

## The holdouts
- CAM_D4, PWR_3V3, I2C_SCL: the standing holdouts (J5 pinout pins them
  into walled regions).
- Nov 30 router re-run also failed CAM_D3 and EN_RC from scratch; rip-up
  reverted all four attempts (wall counts: CAM_D2/D3 walled by PWR_5V +
  I2C_SDA + SONAR_ECHO, PWR_3V3 walled by CAM_HREF + SONAR_TRIG +
  CAM_VSYNC, I2C_SCL walled by PWR_5V + SONAR_ECHO + SERVO_SIG_5).

## The fix (redesign, not rerouting)
Redesign the J5 camera-header pinout so the camera data bus lands on
pad rows that leave one escape lane per side instead of two buses
crossing the power rails. That frees CAM_D3/D4, EN_RC and PWR_3V3 in
one pass; I2C_SCL follows once the camera cluster stops walling it.

## Evidence trail
- tools/check_rev3_nets.py: 40/40 PASS (Nov 30 re-run after the Nov 29
  file restore; paths fixed rev3_kicad -> pcb, commit 670ab6f).
- tools/route_astar.py re-run Nov 30: pass 1 35/39, rip-up 3 rounds,
  all holdout attempts reverted. PCB write reverted to keep the
  committed 36/39 state.
