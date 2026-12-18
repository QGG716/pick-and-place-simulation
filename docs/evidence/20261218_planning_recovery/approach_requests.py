"""Task 4.1 accounting (read only): the endpoint screen's approach requests per candidate and what became of them.

usage: python approach_requests.py OUT.json RECORD_DIR [RECORD_DIR ...]
RECORD_DIR: a replay output (tools/batch_feasibility.py / replay_single_carton_record.py), searched for carton folders.

For every candidate folder of a target with a top-grip screening record: each native request record whose name starts
with ``approach-`` (endpoint IK, endpoint validate, approach joint line, via legs; the planning segments approach-pilz /
-sent / -native are counted separately as PLANNING) with its status and elapsed_s. A request is
* USED when its candidate went on to path planning (kept by the placement cap),
* UNUSED when its candidate was screened but not kept,
* CANCELLED when its record says so (status not REPLIED, or a cancelled reply).
Requests that never started leave no record; the screening record's NOT_SEARCHED / CANCELLED_IN_FLIGHT states count them.
Wall-time sums are per-request elapsed (concurrent requests overlap: not additive to the critical path)."""
import json
import re
import sys
from pathlib import Path

PLANNING = re.compile(r'^approach(-after-pilz-audit|-pilz|-sent|-native|-ompl|-probe)')


def kind(name):
    if PLANNING.match(name):
        return 'PLANNING'
    if name.startswith('approach-endpoint-ik'):
        return 'ENDPOINT_IK'
    if name.startswith('approach-endpoint'):
        return 'ENDPOINT_VALIDATE'
    if 'via' in name:
        return 'VIA_LEG'
    if name.startswith('approach-line'):
        return 'APPROACH_LINE'
    return 'OTHER_APPROACH'


def target_rows(carton):
    out = []
    for screening in sorted(carton.glob('*-top-grip-screening*.json')):
        target = screening.name.split('-top-grip-screening')[0]
        cap = carton/(target+'-top-placement-cap.json')
        kept = set(json.loads(cap.read_text())['kept']) if cap.exists() else set()
        record = json.loads(screening.read_text())
        out.append((target, record, kept, screening.name))
    return out


def main(out, dirs):
    rows = []
    for d in dirs:
        for carton in sorted(Path(d).rglob('carton-*')):
            if not carton.is_dir():
                continue
            for target, record, kept, name in target_rows(carton):
                states = {c['index']: c['state'] for c in record['candidates']}
                for folder in sorted(carton.glob(target+'-*')):
                    m = re.fullmatch(re.escape(target)+r'-(\d+)(-r\d+)?', folder.name)
                    if not m or not folder.is_dir():
                        continue
                    i = int(m.group(1))
                    for f in folder.glob('approach-*-native.json'):
                        try:
                            r = json.loads(f.read_text())
                        except (OSError, ValueError):
                            continue
                        reply = r.get('result') if isinstance(r.get('result'), dict) else {}
                        status = r.get('status')
                        cancelled = status != 'REPLIED' or 'CANCEL' in str(reply.get('status', '')).upper()
                        k = kind(f.name[:-len('-native.json')])
                        use = ('CANCELLED' if cancelled else 'USED' if i in kept else 'UNUSED')
                        rows.append(dict(record=str(carton), target=target, candidate=i, folder=folder.name, file=f.name,
                                         kind=k, use=use, state=states.get(i), status=status,
                                         elapsed_s=r.get('elapsed_s'), request_wall_s=reply.get('request_wall_s')))
    summary = {}
    for r in rows:
        if r['kind'] == 'PLANNING':
            continue
        s = summary.setdefault(r['kind'], {})
        u = s.setdefault(r['use'], dict(requests=0, elapsed_s=0.))
        u['requests'] += 1; u['elapsed_s'] += float(r['elapsed_s'] or 0.)
    per_record = {}
    for r in rows:
        p = per_record.setdefault(r['record'], dict(requests=0, used=0, unused=0, cancelled=0, unused_elapsed_s=0., used_elapsed_s=0.))
        if r['kind'] == 'PLANNING':
            continue
        p['requests'] += 1
        p[r['use'].lower()] += 1
        if r['use'] == 'UNUSED':
            p['unused_elapsed_s'] += float(r['elapsed_s'] or 0.)
        if r['use'] == 'USED':
            p['used_elapsed_s'] += float(r['elapsed_s'] or 0.)
    Path(out).write_text(json.dumps(dict(summary=summary, per_record=per_record, rows=rows), ensure_ascii=False, indent=1))
    print(json.dumps(dict(summary=summary, per_record=per_record), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
