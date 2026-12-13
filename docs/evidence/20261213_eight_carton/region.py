#!/usr/bin/env python3
"""Count what every release / belt point of each detach profile hit (release-region-<profile>.json files)."""
import json, sys, glob, os, re, collections
SHORT = lambda s: re.sub(r'^[0-9a-f]{8}-[0-9a-f-]{27}-', '', s)
for d in sys.argv[1:]:
    files = [f for f in sorted(glob.glob(os.path.join(d, '**', 'release-region-*.json'), recursive=True))
             if not re.search(r'release-region-(ik|transfer-line|loaded|empty|endpoint)', f)]
    for f in files:
        r = json.load(open(f)); prof = os.path.basename(f)[len('release-region-'):-5]
        cnt = collections.Counter(); ex = {}
        for p in r.get('screened', []):
            reason = re.sub(r'\\+', '', str(p.get('reason') or p.get('result')))
            m = re.search(r'"pair": \["([^"]+)", "([^"]+)"\]', reason)
            key = (SHORT(m.group(1)) + ' vs ' + SHORT(m.group(2))) if m else reason[:80]
            fr = re.search(r'"fraction": ([0-9.]+)', reason); dist = re.search(r'"surface_distance_m": (-?[0-9.e-]+)', reason)
            stage = reason.split(':')[0]
            key = stage + ' ' + key
            cnt[key] += 1; ex.setdefault(key, (p.get('point'), fr.group(1)[:5] if fr else None, dist.group(1)[:7] if dist else None))
        print(f'{prof}: {r.get("points")} points, screened {len(r.get("screened", []))}, result {str(r.get("result"))[:80]}')
        for k, n in cnt.most_common(8): print(f'   {n:3d} {k[:110]}   e.g. point/fraction/dist {ex[k]}')
        if r.get('belt_summary'): print('   belts', json.dumps(r['belt_summary'], ensure_ascii=False)[:400])
