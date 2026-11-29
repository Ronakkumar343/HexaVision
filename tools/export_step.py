#!/usr/bin/env python3
"""Batch-export STEP files from a FreeCAD assembly.

Usage (inside FreeCAD's python, or freecadcmd):
    freecadcmd tools/export_step.py -- <assembly.FCStd> <out_dir>

Exports every Part::Feature solid as <label>.step into out_dir.
Skips sketches, spreadsheet-driven params and already-compound empties.
"""
import os
import sys

import FreeCAD
import Part


def export_all(asm_path, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    doc = FreeCAD.openDocument(asm_path)
    count = 0
    for obj in doc.Objects:
        if not obj.isDerivedFrom("Part::Feature"):
            continue
        if obj.TypeId in ("Sketcher::SketchObject", "Part::Compound2"):
            continue
        shape = getattr(obj, "Shape", None)
        if shape is None or shape.isNull() or not shape.Solids:
            continue
        name = "".join(c if c.isalnum() or c in "-_" else "_" for c in obj.Label)
        out = os.path.join(out_dir, f"{name}.step")
        Part.export([obj], out)
        print(f"exported {out}")
        count += 1
    print(f"done: {count} STEP files")
    return count


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    if len(args) < 2:
        print(__doc__)
        sys.exit(2)
    export_all(args[0], args[1])
