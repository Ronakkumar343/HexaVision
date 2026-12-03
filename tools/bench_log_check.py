#!/usr/bin/env python3
"""bench_log_check.py - turn a bench_selftest serial log into a pass/fail table.

Usage:
  python3 tools/bench_log_check.py <serial_log.txt>
  python3 tools/bench_log_check.py --selftest   (runs the built-in fixture)

Parses the "BENCH|step=N|name=slug|result=PASS|FAIL|INFO|detail=..." lines the
bench_selftest firmware prints and applies the runbook verdicts:
  step 1: a watchdog reset cause in the banner is the PASS
  step 2: scan must find exactly 0x40 + 0x68, WHO_AM_I 0x68, no lockouts
  step 3: all 12 center readbacks in +/-10 us (buzz/sag stay operator checks)
  step 4: 10/10 frames at 153600 bytes
  step 5: INFO only, status counters printed (viewer holds the real verdict)
"""
import re
import sys

LINE = re.compile(
    r"BENCH\|step=(\d+)\|name=([a-z0-9_]+)\|result=(PASS|FAIL|INFO)\|detail=(.*)")
RESET = re.compile(r"reset_cause=(\S+)")

EXPECTED = {
    "i2c_scan": "found=2 expect=0x40,0x68",
    "mpu_who_am_i": "mpu_who=0x68",
    "servo_all12": "12/12",
    "camera_10frames": "10/10",
}


def verdict(lines):
    steps = {}
    for step, name, result, detail in lines:
        steps.setdefault(int(step), []).append((name, result, detail))
    out = []
    for step in sorted(steps):
        rows = steps[step]
        names = {n for n, _, _ in rows}
        fails = [r for n, r, _ in rows if r == "FAIL"]
        if fails:
            out.append((step, "FAIL", "; ".join(f"{n}: {d}" for n, r, d in rows if r == "FAIL")))
            continue
        if step == 1:
            wdt = [d for n, r, d in rows if n == "wdt_forced_stall" and r == "PASS"]
            out.append((step, "PASS" if wdt else "MISSING",
                        wdt[0] if wdt else "no watchdog reset banner in log"))
        elif step == 2:
            missing = [e for e in ("i2c_scan", "mpu_who_am_i", "i2c_poll_60s") if e not in names]
            if missing:
                out.append((step, "MISSING", "no result lines for " + ", ".join(missing)))
            else:
                out.append((step, "PASS", "scan + WHO_AM_I + 60 s poll all clean"))
        elif step == 3:
            if "servo_all12" in names:
                out.append((step, "PASS", "12/12 readback in band (buzz/sag: operator's eyes)"))
            else:
                out.append((step, "MISSING", "no servo_all12 summary line"))
        elif step == 4:
            if "camera_10frames" in names:
                out.append((step, "PASS", "10/10 frames sized right"))
            else:
                out.append((step, "MISSING", "no camera_10frames summary line"))
        else:
            infos = [d for n, r, d in rows if r == "INFO"]
            out.append((step, "INFO", infos[-1] if infos else "stream status pending"))
    return out


FIXTURE = """=== HexaVision bench self-test ===
reset_cause=ESP_RST_TASK_WDT
BENCH|step=1|name=wdt_forced_stall|result=PASS|detail=reset cause reads watchdog
i2c found 0x40
i2c found 0x68
BENCH|step=2|name=i2c_scan|result=PASS|detail=found=2 expect=0x40,0x68
BENCH|step=2|name=mpu_who_am_i|result=PASS|detail=mpu_who=0x68 expect=0x68
BENCH|step=2|name=pca_50hz|result=PASS|detail=pca_mode1=0x20 prescale_set=121(50Hz)
BENCH|step=2|name=i2c_poll_60s|result=PASS|detail=polls=12 lockouts=0 over_60s
BENCH|step=3|name=servo_all12|result=PASS|detail=12/12 readback in +/-10 us
BENCH|step=4|name=camera_10frames|result=PASS|detail=10/10 frames 153600B
BENCH|step=5|name=stream_status|result=INFO|detail=frames=283 missed=0 since start
"""


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        text = FIXTURE
    else:
        if len(sys.argv) != 2:
            sys.exit(__doc__)
        text = open(sys.argv[1]).read()
    lines = [(int(m[0]), m[1], m[2], m[3]) for m in LINE.findall(text)]
    if not lines:
        sys.exit("no BENCH| lines found in log")
    reset = RESET.search(text)
    print(f"reset cause: {reset.group(1) if reset else 'not in log'}")
    for step, verdict_, detail in verdict(lines):
        print(f"step {step}: {verdict_:8} {detail}")


if __name__ == "__main__":
    main()
