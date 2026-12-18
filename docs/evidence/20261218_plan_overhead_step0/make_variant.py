#!/usr/bin/env python3
"""Step-0 configurations: the merged trunk's Gemini field configuration (base, unchanged) and its deterministic
twin (deterministic_search TEST_ONLY_ATTEMPT_COUNTS, for plan comparisons only). Written to outputs/workbench."""
import json, sys
from pathlib import Path
W = Path(__file__).resolve().parents[3]
SRC = W/'outputs/workbench/single_carton.field_obsR_20261218_merged_gemini335l.calib-20261216-144109-5bf5f7.json'
def main():
    base = json.loads(SRC.read_text())
    det = dict(base, deterministic_search=dict(mode='TEST_ONLY_ATTEMPT_COUNTS', basis='2026-12-18 plan overhead step 0: plan comparison runs only'))
    out = W/'outputs/workbench/single_carton.field_obsR_20261218_merged_gemini335l_det.calib-20261216-144109-5bf5f7.json'
    out.write_text(json.dumps(det, indent=1, ensure_ascii=False)); print(out)
if __name__ == '__main__':
    main()
