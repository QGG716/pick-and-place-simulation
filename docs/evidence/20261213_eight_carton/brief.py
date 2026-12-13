#!/usr/bin/env python3
"""Short digest of a batch-feasibility.json (per carton: target, outcome, failure head, plan profile, cups, release)."""
import json, sys, re, glob, os
for path in sys.argv[1:]:
    b = json.load(open(path))
    print('##', path, 'order', b.get('queue'))
    for c in b['cartons']:
        err = c.get('error') or ''
        try: err = json.loads(err)
        except Exception: pass
        err = re.sub(r'\\+', '', str(err))
        print(f" carton {c['carton']} {c['outcome']} {c.get('planning_s',0):.1f}s target={c.get('target')} remaining={c.get('remaining')}")
        if c['outcome'] != 'PLAN_READY': print('   ', err[:900])
        for k in ('detach_profile', 'release_point', 'segments_s', 'sealing_cups', 'contact'):
            if k in c: print('   ', k, json.dumps(c[k], ensure_ascii=False)[:300])
