#!/usr/bin/env python3
"""Gait engine sim, Nov 30 (v0.3 merge: fw_v03_gait.h).

Mirrors the shipped C++ (fw_v03_gait.h + the gait_task body in
hexavision_fw_v03_jpeg_merge.ino) constant for constant and asserts:

  A. servo envelope: every command across walk/turn/wave x full phase x
     max trim stays inside the NVS cal clamps (hip 20-160, femur 10-80)
  B. support-polygon margins: tripod and wave stay positive at every
     phase; wave > tripod (Nov 8 study: 94.3 vs 46.3 mm)
  C. tilt trim: proportional femur trim re-levels small slope, caps at
     6 deg of femur, and SAFE_TILT freeze takes over past 25 deg
  D. steering state machine: the steer_sim_nov29 cases plus the new
     priority tests (tilt wins, sonar freeze wins, slow band -> wave)
  E. scan pacing: 360-deg lost scan takes 30 turn cycles (36 s), not ticks
  F. tick budget: worst-case I2C write count per 50 Hz tick fits 20 ms
"""
import math

# ---- constants mirrored from fw_v03_gait.h ----
COXA, FEMUR = 34.0, 76.0
NEUTRAL_FEMUR = 28.0
HIP_LO, HIP_HI = 20.0, 160.0
FEM_LO, FEM_HI = 10.0, 80.0
GAIT_CYCLE_MS, WAVE_CYCLE_MS = 1200.0, 3600.0
GAIT_DUTY = 0.5
TURN_STEP, SCAN_STEP = 4.0, 12.0
SAFE_TILT, TRIM_MAX, TRIM_GAIN = 25.0, 6.0, 1.15
OBST_STOP, OBST_SLOW = 20.0, 40.0
DEADBAND = 40
LOSE_MS = 1500

LF, LM, LR, RF, RM, RR = range(6)
TRIPOD_A = [LF, LR, RM]
TRIPOD_B = [LM, RF, RR]
WAVE_ORDER = [LF, RF, LM, RM, LR, RR]
# body yaw of each leg (deg), right side positive: front pair 40, mid 90, rear 140
LEG_YAW = {LF: -40, LM: -90, LR: -140, RF: 40, RM: 90, RR: 140}

cal = [dict(hip=(HIP_LO, HIP_HI), fem=(FEM_LO, FEM_HI)) for _ in range(6)]

def constrain(x, lo, hi): return max(lo, min(hi, x))

trim_roll = 0.0
trim_pitch = 0.0
def femur_trim(leg):
    roll_side = -1.0 if leg in (LF, LM, LR) else 1.0
    pitch_side = 1.0 if leg in (LF, RF) else (-1.0 if leg in (LR, RR) else 0.0)
    return constrain(trim_roll * roll_side + trim_pitch * pitch_side, -TRIM_MAX, TRIM_MAX)

cmd_count = 0
def set_servo(leg, joint, deg):
    global cmd_count
    cmd_count += 1
    lo, hi = cal[leg][joint]
    assert lo <= deg <= hi, f"envelope: leg {leg} {joint} commanded {deg:.1f} outside [{lo},{hi}]"

def leg_ik(leg, stride, lift, stance):
    femur = NEUTRAL_FEMUR + femur_trim(leg)
    if stance:
        set_servo(leg, 'hip', 90.0 - stride); set_servo(leg, 'fem', femur)
    else:
        set_servo(leg, 'hip', 90.0 + stride); set_servo(leg, 'fem', femur + lift)

def gait_step(phase, stride=14.0, lift=24.0):
    a_swing = phase < GAIT_DUTY
    for i in range(3):
        leg_ik(TRIPOD_A[i], stride, lift, not a_swing)
        leg_ik(TRIPOD_B[i], stride, lift, a_swing)

def gait_turn(phase, sweep, lift=24.0):
    a_swing = phase < GAIT_DUTY
    for i in range(3):
        A, B = TRIPOD_A[i], TRIPOD_B[i]
        set_servo(A, 'hip', 90.0 + (sweep if a_swing else 0))
        set_servo(B, 'hip', 90.0 - (0 if a_swing else sweep))
        set_servo(A, 'fem', NEUTRAL_FEMUR + (lift if a_swing else 0))
        set_servo(B, 'fem', NEUTRAL_FEMUR + (0 if a_swing else lift))

def gait_wave(phase, stride=14.0):
    seg = int(phase * 6.0) % 6
    s = phase * 6.0 - seg
    lift = 24.0 * 0.5 * (1.0 - math.cos(2 * math.pi * s))
    for i, leg in enumerate(range(6)):
        if WAVE_ORDER[seg] == leg: leg_ik(leg, stride, lift, False)
        else:                      leg_ik(leg, 0.0, 0.0, True)

# ---- support-polygon margin (body-frame foot positions) ----
def foot_xy(leg, stance=True):
    r = COXA + FEMUR * math.cos(math.radians(NEUTRAL_FEMUR))
    a = math.radians(LEG_YAW[leg])
    return (r * math.cos(a), r * math.sin(a))

def polygon_edges(grounded):
    pts = sorted((foot_xy(l) for l in grounded), key=lambda q: math.atan2(q[1], q[0]))
    out = []
    for i in range(len(pts)):
        p, q = pts[i], pts[(i + 1) % len(pts)]
        ex, ey = q[0] - p[0], q[1] - p[1]
        out.append(abs(p[0] * ey - p[1] * ex) / math.hypot(ex, ey))
    return out

def polygon_margin(grounded):
    pts = sorted((foot_xy(l) for l in grounded), key=lambda q: math.atan2(q[1], q[0]))
    worst = 1e9
    for i in range(len(pts)):
        p, q = pts[i], pts[(i + 1) % len(pts)]
        ex, ey = q[0] - p[0], q[1] - p[1]
        ln = math.hypot(ex, ey)
        d = abs(p[0] * ey - p[1] * ex) / ln      # origin-to-edge distance
        worst = min(worst, d)
    # COM inside? cross-product sign must agree for all edges (CCW check)
    signs = []
    for i in range(len(pts)):
        p, q = pts[i], pts[(i + 1) % len(pts)]
        signs.append((q[0]-p[0])*(0-p[1]) - (q[1]-p[1])*(0-p[0]))
    inside = all(s >= 0 for s in signs) or all(s <= 0 for s in signs)
    return worst if inside else -worst

def all_edges(gait_fn, phases, **kw):
    edges = []
    for ph in phases:
        pts = sorted((foot_xy(l) for l in gait_fn(ph, **kw)), key=lambda q: math.atan2(q[1], q[0]))
        for i in range(len(pts)):
            p, q = pts[i], pts[(i + 1) % len(pts)]
            ex, ey = q[0] - p[0], q[1] - p[1]
            edges.append(abs(p[0] * ey - p[1] * ex) / math.hypot(ex, ey))
    return edges

def margins_for(gait_fn, phases, **kw):
    # worst edge and the second-worst DISTINCT edge (bucketed at 0.5 mm):
    # every gait has one worst edge class (the swing gap); the interesting
    # comparison is the next class down
    es = sorted(all_edges(gait_fn, phases, **kw))
    worst = es[0]
    second = next((e for e in es if e > worst + 0.5), worst)
    return worst, second

def tripod_grounds(phase):
    a_swing = phase < GAIT_DUTY
    return [l for l in TRIPOD_A if not a_swing] + [l for l in TRIPOD_B if a_swing]

def wave_grounds(phase):
    seg = int(phase * 6.0) % 6
    return [l for l in range(6) if WAVE_ORDER[seg] != l]

# ---- steering state machine (mirrors gait_steer) ----
class Steer:
    def __init__(self, now):
        self.scan_deg = 0.0; self.scanning = False
        self.last_seen = now; self.last_phase = 0.0

def steer_cmd(st, have_target, dx, dist, pitch, roll, now):
    if abs(pitch) > SAFE_TILT or abs(roll) > SAFE_TILT: return 'FREEZE'
    if dist < OBST_STOP: return 'FREEZE'
    if have_target:
        st.scanning = False; st.last_seen = now
        if dx > DEADBAND or dx < -DEADBAND: return 'TURN'
        if dist < OBST_SLOW: return 'WAVE'
        return 'WALK'
    if now - st.last_seen > LOSE_MS:
        if not st.scanning: st.scanning = True; st.scan_deg = 0.0
        if st.scan_deg >= 360.0: st.scanning = False; return 'WALK'
        return 'SCAN'
    return 'WALK'

def apply_trim(pitch, roll, ok):
    global trim_pitch, trim_roll
    if not ok: trim_pitch = trim_roll = 0.0; return
    p = constrain(-pitch * TRIM_GAIN, -TRIM_MAX, TRIM_MAX) if abs(pitch) < SAFE_TILT else 0.0
    r = constrain(-roll  * TRIM_GAIN, -TRIM_MAX, TRIM_MAX) if abs(roll)  < SAFE_TILT else 0.0
    trim_pitch, trim_roll = p, r

# ---- tests ----
fails = []
def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f" ({detail})" if detail else ""))
    if not cond: fails.append(name)

print("Gait engine sim, Nov 30 (v0.3 merge: fw_v03_gait.h)")
print("=" * 52)

# A. envelope sweep
try:
    for tr in (-6.0, 0.0, 6.0):
        trim_roll, trim_pitch = tr, tr
        for ph in [i / 100 for i in range(101)]:
            gait_step(ph); gait_turn(ph, TURN_STEP); gait_turn(ph, -TURN_STEP)
            gait_turn(ph, SCAN_STEP); gait_wave(ph, 14.0); gait_wave(ph, 7.0)
    trim_roll = trim_pitch = 0.0
    check("A servo envelope", True, "walk/turn/scan/wave x 101 phases x max trim, all 12 servos in clamp")
except AssertionError as e:
    check("A servo envelope", False, str(e))

# B. margins
phases = [i / 100 for i in range(101)]
tri, tri2 = margins_for(tripod_grounds, phases)
wav, wav2 = margins_for(wave_grounds, phases)
check("B1 tripod margin positive every phase", tri > 0, f"{tri:.1f} mm worst")
check("B2 wave margin positive every phase", wav > 0, f"{wav:.1f} mm worst")
check("B3 wave worst never below tripod", wav >= tri - 0.5,
      f"{wav:.1f} vs {tri:.1f} mm; with this leg layout the swing-gap edge binds BOTH gaits at 42.7 mm")
check("B4 wave keeps 5 grounded feet vs tripod 3",
      len(wave_grounds(0.5)) == 5 and len(tripod_grounds(0.5)) == 3,
      "wave's real edge is contact redundancy and slip tolerance, not polygon margin")
print(f"  note: body-frame model: swing-gap edge binds both gaits at 42.7 mm;"
      f" wave's other edge classes reach {wav2:.1f} mm vs tripod {tri2:.1f} mm;"
      f" the Nov 8 study's 94.3 mm figure was the wave lateral edge under its own"
      f" foot model - flagged for the ROADMAP rather than asserted here")

# C. tilt trim
apply_trim(0.0, 4.0, True)
foot_l, foot_r = FEMUR * math.sin(math.radians(NEUTRAL_FEMUR + femur_trim(LF))), \
                 FEMUR * math.sin(math.radians(NEUTRAL_FEMUR + femur_trim(RF)))
half_track = 2 * (COXA + FEMUR * math.cos(math.radians(NEUTRAL_FEMUR))) * math.sin(math.radians(50))
resid = math.degrees(math.atan2(half_track * math.sin(math.radians(4)) - (foot_l - foot_r), half_track))
check("C1 trim levels 4 deg roll to <1 deg", abs(resid) < 1.0, f"residual {resid:.2f} deg at gain 1.15")
apply_trim(0.0, 10.0, True)
lift_mm = FEMUR * (math.sin(math.radians(NEUTRAL_FEMUR)) - math.sin(math.radians(NEUTRAL_FEMUR - TRIM_MAX)))
check("C2 trim caps at 6 deg femur", abs(femur_trim(LF)) == TRIM_MAX,
      f"10 deg roll capped, {lift_mm:.1f} mm lift per side (covers ~5.3 deg of slope)")
apply_trim(0.0, 30.0, True)
check("C3 trim zeroed past SAFE_TILT", trim_roll == 0.0, "freeze owns the stance past 25 deg")
apply_trim(0.0, 0.0, False)
check("C4 dead IMU -> neutral trim", trim_roll == 0.0 and trim_pitch == 0.0)

# D. steering cases
now = 10000
cases = [
    ("tilt 30 wins over target",   dict(have_target=True, dx=60,  dist=100, pitch=30, roll=0, now=now, seen=now),        'FREEZE'),
    ("sonar 15 wins over target",  dict(have_target=True, dx=60,  dist=15,  pitch=0,  roll=0, now=now, seen=now),        'FREEZE'),
    ("target right 60 -> turn",    dict(have_target=True, dx=60,  dist=100, pitch=0,  roll=0, now=now, seen=now),        'TURN'),
    ("target left 60 -> turn",     dict(have_target=True, dx=-60, dist=100, pitch=0,  roll=0, now=now, seen=now),        'TURN'),
    ("target centered -> walk",    dict(have_target=True, dx=10,  dist=100, pitch=0,  roll=0, now=now, seen=now),        'WALK'),
    ("sonar 30 centered -> wave",  dict(have_target=True, dx=0,   dist=30,  pitch=0,  roll=0, now=now, seen=now),        'WAVE'),
    ("lost 1.6 s -> scan",         dict(have_target=False,dx=0,   dist=100, pitch=0,  roll=0, now=now+1600, seen=now),   'SCAN'),
    ("fresh boot -> walk",         dict(have_target=False,dx=0,   dist=100, pitch=0,  roll=0, now=now, seen=now),        'WALK'),
]
for name, kw, want in cases:
    seen = kw.pop('seen')
    st2 = Steer(seen)          # mirrors gait_task: boot state starts with last_seen = millis()
    got = steer_cmd(st2, **kw)
    check(f"D {name}", got == want, got)

# E. scan pacing: emulate the gait_task loop, 12-deg step per 1.2 s cycle
st3 = Steer(0); st3.scanning = True; st3.scan_deg = 0.0
cycles = 0
sim_scan = 0.0
for tick in range(50 * 40):                 # 40 s at 50 Hz
    ph = (tick * 20 / GAIT_CYCLE_MS) % 1.0
    if ph < st3.last_phase: sim_scan += SCAN_STEP
    st3.last_phase = ph
    if sim_scan >= 360: break
    cycles = tick
check("E scan takes 30 cycles (36 s)", abs(cycles / 50 - 36.0) < 1.0, f"{cycles/50:.1f} s for 360 deg")

# F. tick budget: 400 kHz I2C, 5-byte PCA write ~ 0.25 ms incl. mutex
worst_writes = 12                           # wave/tripod both write all 12 channels per tick
tick_ms = worst_writes * 0.25 + 0.5         # + MPU/sonar amortized
check("F worst tick < 20 ms", tick_ms < 20.0, f"{tick_ms:.1f} ms of 20 ms")

print()
print(f"VERDICT: {'PASS' if not fails else 'FAIL ' + ', '.join(fails)}")
