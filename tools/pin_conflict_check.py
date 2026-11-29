#!/usr/bin/env python3
"""Static pin-conflict check across the HexaVision firmware sources.

Reads the #define SDA_PIN-style pin defines out of firmware/*.ino and *.h
and reports any GPIO claimed by two or more peripherals. Machine-checkable
companion to docs/KICAD_REV3_PINMAP.md (which stays PROPOSED until Ronak
signs off; nothing gets routed on this script's word alone).

Usage: python3 tools/pin_conflict_check.py [firmware_dir]
"""
import os, re, sys, collections

PIN_RE = re.compile(r"#define\s+([A-Z0-9_]*(?:PIN|VSYNC|XCLK|HREF|PCLK|TRIG|ECHO|SDA|SCL|SIOD|SIOC|GPIO)[A-Z0-9_]*)\s+(\d+)\b")

def scan(d):
    claims = collections.defaultdict(list)
    for fn in sorted(os.listdir(d)):
        if not fn.endswith((".ino", ".h")):
            continue
        src = open(os.path.join(d, fn)).read()
        # skip the rev3-proposed block: it is clearly marked
        for m in PIN_RE.finditer(src):
            name, pin = m.group(1), int(m.group(2))
            claims[pin].append(f"{name} ({fn})")
    return claims

def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "firmware"
    claims = scan(d)
    conflicts = {p: v for p, v in claims.items() if len(v) > 1}
    print(f"checked {d}: {sum(len(v) for v in claims.values())} pin claims, "
          f"{len(claims)} unique GPIO")
    if conflicts:
        print("CONFLICTS:")
        for p in sorted(conflicts):
            print(f"  GPIO {p}: " + " | ".join(conflicts[p]))
        return 1
    print("no conflicts in the defines as written")
    return 0

if __name__ == "__main__":
    sys.exit(main())
