#!/usr/bin/env python3
"""Table of the stack-closer sweeps: per pull-in distance, frame and carton, outcome, segment times and the first failure.
Usage: summarize.py <sweep root> [<sweep root> ...] (each holding d<cm>/<frame>/batch/batch-feasibility.json)"""
import json
import re
import sys
from pathlib import Path


def short(err):
    if not err: return ''
    s = str(err)
    m = re.search(r'NO_COMPLETE_FEASIBLE_SINGLE_CARTON_PLAN: (.*?)；', s)
    head = m.group(1) if m else s[:120]
    pair = re.search(r'pair\\*": \[\\*"([^"\\]+)\\*", \\*"([^"\\]+)\\*"', s)
    reason = re.findall(r'(TRANSFER_LINE|LOADED_ENDPOINT|NO_IK_SOLUTION[A-Z_]*|CLEARANCE_INSUFFICIENT|NATIVE_[A-Z_]+|SINGLE_CARTON_[A-Z_]+|'
                        r'CARRIED_CARTON_[A-Z_]+|EMPTY_RETURN[A-Z_]*|LAYOUT_[A-Z_]+|HOLDING_[A-Z_]+|TOP_CONTACT_[A-Z_]+)', s)
    tail = ' '.join(dict.fromkeys(reason[:6]))
    return head[:90]+(' | '+tail if tail else '')+(f' | {pair.group(1)} vs {pair.group(2)}' if pair else '')


rows = []
for root in sys.argv[1:]:
    for f in sorted(Path(root).glob('d*/*/batch/batch-feasibility.json')):
        d = int(f.parts[-4][1:])/100; frame = f.parts[-3]; r = json.loads(f.read_text())
        for c in r['cartons']:
            rows.append((root.rstrip('/').split('/')[-1], d, frame, c['carton'], c.get('detection_index'), c['outcome'],
                         round(sum((c.get('segments_s') or {}).values()), 1) if c.get('segments_s') else '',
                         round(c.get('planning_s') or 0, 1), short(c.get('error'))))
for r in rows: print(*r, sep='\t')
