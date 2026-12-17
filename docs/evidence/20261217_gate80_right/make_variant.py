"""Raise only the optional upper-arm approach gate for the fifth-layer right carton.

Usage: python make_variant.py WORKBENCH_DIRECTORY
"""
import json
import sys
from pathlib import Path

OLD = "single_carton.field_obsR_20261217_j1_first"
NEW = "single_carton.field_obsR_20261217_gate80_right"
WHY = ("User request 2026-12-17 after field job 89134528: the fifth-layer right "
       "carton's two screened top grips need 77.086 degrees upper arm from vertical "
       "and were rejected by the 60 degree approach gate. Set the gate to 80 degrees; "
       "joint limits, collision checks and sent-path audits remain unchanged.")


def build(directory):
    directory = Path(directory)
    sources = [directory / f"{OLD}.json", directory / f"{OLD}_gemini335l.json"]
    sources += sorted(directory.glob(f"{OLD}_gemini335l.calib-*.json"))
    written = []
    for source in sources:
        if not source.is_file():
            raise FileNotFoundError(source)
        old = json.loads(source.read_text(encoding="utf-8"))
        new = json.loads(json.dumps(old))
        assert old["posture_preference"]["upper_arm_max_from_vertical_deg"] == 60.0
        new["posture_preference"]["upper_arm_max_from_vertical_deg"] = 80.0
        new["posture_preference"]["basis"] += "; " + WHY
        new["field_variant_basis"] += "; 2026-12-17 upper-arm gate 80 degrees after job 89134528"
        changed = {key for key in set(old) | set(new) if old.get(key) != new.get(key)}
        assert changed == {"posture_preference", "field_variant_basis"}
        target = directory / source.name.replace(OLD, NEW)
        if target.exists():
            raise FileExistsError(target)
        target.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding="utf-8")
        if ".calib-" in source.name:
            import os
            stat = source.stat()
            os.utime(target, (stat.st_atime, stat.st_mtime))
        written.append(target)
    return written


if __name__ == "__main__":
    for path in build(sys.argv[1]):
        print(path)
