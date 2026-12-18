"""Index of the 2026-12-18 field jobs (job.json / events.jsonl copied from the field trees' outputs/single_carton/jobs; task records with frames not copied)."""
import json, pathlib, datetime
here = pathlib.Path(__file__).parent
rows = []
for job in sorted(here.glob('*/*/job.json')):
    d = json.loads(job.read_text())
    ev = [json.loads(l) for l in (job.parent / 'events.jsonl').read_text().splitlines() if l.strip()]
    t = [e['host_utc_ns'] / 1e9 for e in ev if isinstance(e.get('host_utc_ns'), int)]
    start = datetime.datetime.fromtimestamp(min(t)).strftime('%H:%M:%S') if t else '?'
    span = f"{max(t) - min(t):.0f}" if t else '?'
    end = d.get('end') or {}
    reason = end.get('reason') if isinstance(end, dict) else end
    rows.append((start, job.parent.parent.name, d['job_id'][:8], d.get('completed'), len(d.get('rounds') or []), span, reason or d.get('state'), (d.get('detail') or '').replace('|', '/')[:90]))
rows.sort()
print('| start | tree | job | completed | rounds | span s | end | detail |')
print('|---|---|---|---|---|---|---|---|')
for r in rows:
    print('| ' + ' | '.join(str(x) for x in r) + ' |')
