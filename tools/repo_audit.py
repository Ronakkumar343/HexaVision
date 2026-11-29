#!/usr/bin/env python3
"""Checks the repo against the Fallen design-submission list (docs/submitting).
Run from the repo root: python3 tools/repo_audit.py"""
import os, zipfile
def has(p): return os.path.exists(p) and os.path.getsize(p) > 0
PARTS = ["chassis_tub","coxa_clevis_v24","femur_link_v24","tibia_v24",
         "hip_servo_DS3218MG","femur_servo_DS3218MG","tibia_servo_DS3218MG"]
checks = [
    ("STEP per modeled part", all(has(f"cad/{n}.step") for n in PARTS)),
    ("Source assembly .FCStd", has("cad/hexavision_v24d_assembly.FCStd")),
    ("Full assembly STEP", has("cad/hexavision_v24d_assembly.step")),
    ("KiCad .kicad_pro/.sch/.pcb/.prl", all(has(f"pcb/hexavision_rev3.{e}") for e in ["kicad_pro","kicad_sch","kicad_pcb","kicad_prl"])),
    ("gerbers.zip", has("pcb/gerbers.zip")),
    ("Firmware main + modules", has("firmware/hexavision_fw.ino") and all(has(f"firmware/{n}") for n in ["cam_stream_m1.ino","hsv_lut.h","low_power.h","servo_calibration.h","show_loop.h"])),
    ("BOM as .csv at root", has("bom.csv")),
    ("Libraries included", len([f for f in os.listdir("kicad_libs") if f.endswith(".kicad_sym")]) >= 5),
    ("README with screenshots", has("README.md") and len([f for f in os.listdir("images") if f.endswith(".png")]) >= 6),
    ("Test results logged", len([f for f in os.listdir("tests") if f.endswith(".json")]) >= 14),
    ("Pinmap + calibration docs", has("docs/PINMAP.md") and has("docs/CALIBRATION_PROCEDURE.md")),
]
ok = 0
for name, passed in checks:
    print(("PASS " if passed else "MISS ") + name); ok += passed
z = zipfile.ZipFile("pcb/gerbers.zip")
print(f"gerbers.zip: {len(z.namelist())} files")
print(f"{ok}/{len(checks)} checks pass")
