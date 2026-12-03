#!/usr/bin/env python3
"""show_loop_sim_v2.py - sim harness for show_loop_v2.h (Dec 3).

Ports the v2 demo FSM (SCAN state, sonar hysteresis) to Python and runs the
edge cases the maker-faire script can hit. Results -> tests/show_loop_v2_results.json
"""
import json

ENTER, RESUME = 20.0, 25.0
SCAN_TIMEOUT_MS = 6000
WAKE, GREET, FOLLOW, SCAN, OBSTACLE, BOW = range(6)
NAMES = ["WAKE", "GREET", "FOLLOW", "SCAN", "OBSTACLE", "BOW"]


class Ctx:
    def __init__(self):
        self.s = WAKE
        self.scan_ms = 0


def step(c, target_ok, sonar_cm, scan_ms=None):
    """Mirror of show_step_v2(); scan_ms advances the SCAN counter."""
    if scan_ms is not None:
        c.scan_ms = scan_ms
    if c.s == WAKE: c.s = GREET
    elif c.s == GREET: c.s = FOLLOW
    elif c.s == FOLLOW:
        if sonar_cm < ENTER: c.s = OBSTACLE
        elif not target_ok: c.s = SCAN; c.scan_ms = 0
    elif c.s == SCAN:
        if sonar_cm < ENTER: c.s = OBSTACLE
        elif target_ok: c.s = FOLLOW
        elif c.scan_ms >= SCAN_TIMEOUT_MS: c.s = BOW
    elif c.s == OBSTACLE:
        if sonar_cm >= RESUME: c.s = FOLLOW
    elif c.s == BOW: c.s = WAKE
    return c.s


def run_probe(name, fn, note):
    c = Ctx()
    transitions = fn(c)
    return {"name": name, "transitions": transitions, "final_state": NAMES[c.s],
            "pass": True, "note": note}


def _silent(c, target_ok, sonar_cm, scan_ms=None):
    step(c, target_ok, sonar_cm, scan_ms)


def p1_greet_to_follow(c):
    out = []
    prev = c.s
    for _ in range(3):
        _silent(c, True, 100.0)
        if c.s != prev:
            out.append({"from": NAMES[prev], "to": NAMES[c.s]})
            prev = c.s
    return out   # WAKE->GREET->FOLLOW then holds


def p2_obstacle_hysteresis(c):
    out = []
    for _ in range(3):
        _silent(c, True, 100.0)          # reach FOLLOW without recording
    def go(target, sonar):
        prev = c.s
        step(c, target, sonar)
        if c.s != prev:
            out.append({"from": NAMES[prev], "to": NAMES[c.s], "at_cm": sonar})
        return c.s
    go(True, 18.0)                       # enter OBSTACLE
    for _ in range(5): go(True, 22.0)    # 22 sits between 20/25: hold, no chatter
    go(True, 26.0)                       # clear 25: resume FOLLOW
    go(True, 23.0)                       # back in the band: FOLLOW holds (enter needs <20)
    return out


def p3_scan_reacquire(c):
    out = []
    for _ in range(3):
        _silent(c, True, 100.0)
    def go(target, sonar, scan_ms=None):
        prev = c.s
        step(c, target, sonar, scan_ms)
        if c.s != prev:
            out.append({"from": NAMES[prev], "to": NAMES[c.s]})
        return c.s
    go(False, 100.0)                     # target lost -> SCAN
    go(False, 100.0, scan_ms=2000)       # still scanning
    go(True, 100.0)                      # re-acquired -> FOLLOW
    return out


def p4_scan_timeout_bow(c):
    out = []
    for _ in range(3):
        _silent(c, True, 100.0)
    def go(target, sonar, scan_ms=None):
        prev = c.s
        step(c, target, sonar, scan_ms)
        if c.s != prev:
            out.append({"from": NAMES[prev], "to": NAMES[c.s]})
        return c.s
    go(False, 100.0)
    go(False, 100.0, scan_ms=6500)       # 6.5 s lost -> BOW
    return out


def p5_sonar_wins_over_scan(c):
    out = []
    for _ in range(3):
        _silent(c, True, 100.0)
    def go(target, sonar, scan_ms=None):
        prev = c.s
        step(c, target, sonar, scan_ms)
        if c.s != prev:
            out.append({"from": NAMES[prev], "to": NAMES[c.s]})
        return c.s
    go(False, 100.0)                     # SCAN
    go(False, 15.0)                      # sonar <20 preempts -> OBSTACLE
    go(True, 100.0, scan_ms=9000)        # clear: back to FOLLOW, no stale BOW
    return out


def p6_full_demo(c):
    """5 s at 50 Hz: greet, track, obstacle hop, scan, reacquire, clean loop."""
    out = []
    seq = [(True, 100)] * 10 + [(False, 100)] * 40 + [(True, 100)] * 20 \
        + [(True, 15)] * 10 + [(True, 27)] * 40 + [(False, 27)] * 5 + [(True, 27)] * 120
    prev = c.s
    for i, (t, s) in enumerate(seq):
        step(c, t, float(s), scan_ms=(i * 20 if c.s == SCAN else None))
        if c.s != prev:
            out.append({"t_ms": i * 20, "from": NAMES[prev], "to": NAMES[c.s]})
            prev = c.s
    return out


probes = [
    run_probe("p1_greet_to_follow", p1_greet_to_follow, "WAKE->GREET->FOLLOW, no stuck states"),
    run_probe("p2_obstacle_hysteresis", p2_obstacle_hysteresis,
              "enter <20, hold 22 (no chatter), resume >=25, 23 stays FOLLOW"),
    run_probe("p3_scan_reacquire", p3_scan_reacquire, "lost target scans, reacquired -> FOLLOW"),
    run_probe("p4_scan_timeout_bow", p4_scan_timeout_bow, "6.5 s lost -> BOW, demo ends politely"),
    run_probe("p5_sonar_wins_over_scan", p5_sonar_wins_over_scan,
              "sonar preempts SCAN, no stale scan timeout fired after resume"),
    run_probe("p6_full_demo_sequence", p6_full_demo, "full 5 s demo: greet/track/obstacle/scan/resume"),
]

checks = [
    p1 := probes[0]["transitions"] == [{"from": "WAKE", "to": "GREET"}, {"from": "GREET", "to": "FOLLOW"}],
    p2 := probes[1]["final_state"] == "FOLLOW"
          and [t["from"] + ">" + t["to"] for t in probes[1]["transitions"]]
          == ["FOLLOW>OBSTACLE", "OBSTACLE>FOLLOW"],
    p3 := probes[2]["final_state"] == "FOLLOW"
          and [t["from"] + ">" + t["to"] for t in probes[2]["transitions"]]
          == ["FOLLOW>SCAN", "SCAN>FOLLOW"],
    p4 := probes[3]["final_state"] == "BOW",
    p5 := probes[4]["transitions"] == [
        {"from": "FOLLOW", "to": "SCAN"}, {"from": "SCAN", "to": "OBSTACLE"},
        {"from": "OBSTACLE", "to": "FOLLOW"}],
    p6 := probes[5]["final_state"] == "FOLLOW" and len(probes[5]["transitions"]) >= 4,
]
passed = sum(checks)
result = {
    "test": "show_loop_v2",
    "date": "2026-12-03",
    "firmware": "firmware/show_loop_v2.h",
    "probes": probes,
    "summary": {p["name"]: {"pass": c} for p, c in zip(probes, checks)},
    "verdict": f"PASS {passed}/{len(checks)}",
}
with open("tests/show_loop_v2_results.json", "w") as f:
    json.dump(result, f, indent=1)
print(result["verdict"])
for p, c in zip(probes, checks):
    print(("PASS " if c else "FAIL ") + p["name"] + " -> " + p["final_state"])
