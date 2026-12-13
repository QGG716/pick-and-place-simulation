#!/usr/bin/env python3
"""Count, per failed carton and detach profile, what each release point / belt point hit (from batch-feasibility.json)."""
import json, re, sys, collections
for path in sys.argv[1:]:
    b = json.load(open(path)); print('##', path)
    for c in b['cartons']:
        if c['outcome'] == 'PLAN_READY': print(' carton', c['carton'], c.get('target'), 'PLAN_READY'); continue
        err = re.sub(r'\\+', '', str(c.get('error')))
        print(' carton', c['carton'], 'NO_PLAN')
        for m in re.finditer(r'"profile": "([A-Z_0-9]+)", "reason": "(.*?)(?=\}, \{"profile"|\}\]|$)', err):
            prof, reason = m.group(1), m.group(2)
            pairs = collections.Counter(re.findall(r'"pair": \["([^"]+)", "([^"]+)"\]', reason))
            other = collections.Counter(re.findall(r'"reason": "([A-Z_]+)', reason))
            head = reason[:160]
            print(f'   {prof}: {head}')
            for (a, bb), n in pairs.most_common(6):
                a = a.replace('e0db8266-254b-4f31-a080-ca367601d988-', '').replace('dcbb19bc-d22e-427a-aa8a-826de387107e-', '')
                bb = bb.replace('e0db8266-254b-4f31-a080-ca367601d988-', '').replace('dcbb19bc-d22e-427a-aa8a-826de387107e-', '')
                print(f'      {n:3d} x {a} vs {bb}')
            belts = re.findall(r'"(layout_part_\d+)": \{([^}]*)\}', reason)
            for belt, body in belts: print('      belt', belt, body[:200])
