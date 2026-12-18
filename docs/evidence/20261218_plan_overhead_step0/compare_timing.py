#!/usr/bin/env python3
"""Before / after timing of a switch (read only), from aggregate.py outputs: per carton (frame, carton) the mean
planning_s of the "before" rounds and of the "after" rounds, the front / top / failed groups' p50 / p95 over every
round, the request count, the wall-clock shares, and per request class the pooled request_wall_s distribution.

    python3 compare_timing.py AGGREGATE.json --before off-n1,off-n2 --after a1-n1,a1-n2 [--markdown OUT.md] [--json OUT.json]

Only cartons present in every listed round with the same outcome are paired; the others are listed apart.
"""
import argparse
import json
import math
from pathlib import Path


def quantile(values, q):
    v = sorted(x for x in values if x is not None and math.isfinite(x))
    if not v:
        return None
    k = (len(v)-1)*q; lo, hi = math.floor(k), math.ceil(k)
    return v[lo]+(v[hi]-v[lo])*(k-lo)


def f(x, d=1):
    return '' if x is None else f'{x:.{d}f}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('aggregate', type=Path, nargs='+')
    ap.add_argument('--before', required=True)
    ap.add_argument('--after', required=True)
    ap.add_argument('--markdown', type=Path)
    ap.add_argument('--json', type=Path)
    a = ap.parse_args()
    rows = [r for p in a.aggregate for r in json.loads(p.read_text())['rows']]
    sides = dict(before=a.before.split(','), after=a.after.split(','))
    by = {}
    for r in rows:
        for side, labels in sides.items():
            if r['label'] in labels:
                by.setdefault((r['frame'], r['carton']), {}).setdefault(side, []).append(r)
    out = []; lines = []
    lines.append(f"| 帧 | 箱 | 组 | 前 s（{'、'.join(sides['before'])}） | 后 s（{'、'.join(sides['after'])}） | 差 s | 前/后请求数 |")
    lines.append('|---|---|---|---|---|---|---|')
    paired = []; unpaired = []
    for key in sorted(by):
        d = by[key]
        b, af = d.get('before', []), d.get('after', [])
        ok = (len(b) == len(sides['before']) and len(af) == len(sides['after']) and
              len({r['outcome'] for r in b+af}) == 1 and len({r['group'] for r in b+af}) == 1)
        if not ok:
            unpaired.append(dict(frame=key[0], carton=key[1], before=[(r['label'], r['outcome'], round(r['planning_s'], 2)) for r in b],
                                 after=[(r['label'], r['outcome'], round(r['planning_s'], 2)) for r in af]))
            continue
        mb = sum(r['planning_s'] for r in b)/len(b); ma = sum(r['planning_s'] for r in af)/len(af)
        rb = sum(r['requests'] or 0 for r in b)/len(b); ra = sum(r['requests'] or 0 for r in af)/len(af)
        paired.append(dict(frame=key[0], carton=key[1], group=b[0]['group'], before_s=mb, after_s=ma, before_requests=rb, after_requests=ra))
        lines.append(f"| {key[0]} | {key[1]} | {b[0]['group']} | {mb:.1f} | {ma:.1f} | {ma-mb:+.1f} | {rb:.0f} / {ra:.0f} |")
    tb = sum(p['before_s'] for p in paired); ta = sum(p['after_s'] for p in paired)
    lines.append(f"| 合计 | {len(paired)} 箱 | | {tb:.1f} | {ta:.1f} | {ta-tb:+.1f} | |")
    lines.append('')
    lines.append('| 组 | 前 n | 前 p50 / p95 s | 后 n | 后 p50 / p95 s |')
    lines.append('|---|---|---|---|---|')
    groups = {}
    for side, labels in sides.items():
        for g in ('FRONT', 'TOP', 'FAILED'):
            v = [r['planning_s'] for r in rows if r['label'] in labels and r['group'] == g]
            groups.setdefault(g, {})[side] = dict(n=len(v), p50=quantile(v, .5), p95=quantile(v, .95))
    for g, d in groups.items():
        lines.append(f"| {g} | {d['before']['n']} | {f(d['before']['p50'])} / {f(d['before']['p95'])} | {d['after']['n']} | "
                     f"{f(d['after']['p50'])} / {f(d['after']['p95'])} |")
    lines.append('')
    shares = {}
    for side, labels in sides.items():
        tot = {}
        for r in rows:
            if r['label'] in labels:
                for k, v in (r.get('wall_share_s') or {}).items():
                    tot[k] = tot.get(k, 0.)+v/len(labels)
        shares[side] = tot
    lines.append('| 墙钟占比（每轮平均，s） | 前 | 后 |')
    lines.append('|---|---|---|')
    for k in ('fixed', 'collision', 'solve', 'transport', 'python_scheduling'):
        lines.append(f"| {k} | {f(shares['before'].get(k))} | {f(shares['after'].get(k))} |")
    lines.append('')
    classes = {}
    for side, labels in sides.items():
        for r in rows:
            if r['label'] in labels:
                for cls, v in (r.get('class_request_wall_s') or {}).items():
                    classes.setdefault(cls, {}).setdefault(side, []).extend(v)
    lines.append('| 请求类别 | 前 n | 前 request_wall_s p50 / p95 / 合计 | 后 n | 后 p50 / p95 / 合计 |')
    lines.append('|---|---|---|---|---|')
    cls_out = {}
    for cls, d in sorted(classes.items(), key=lambda x: -sum(x[1].get('before', []))):
        b, af = d.get('before', []), d.get('after', [])
        nb, na = len(sides['before']), len(sides['after'])
        cls_out[cls] = dict(before=dict(n=len(b)/nb, p50=quantile(b, .5), p95=quantile(b, .95), sum=sum(b)/nb),
                            after=dict(n=len(af)/na, p50=quantile(af, .5), p95=quantile(af, .95), sum=sum(af)/na))
        cb, ca = cls_out[cls]['before'], cls_out[cls]['after']
        lines.append(f"| {cls} | {cb['n']:.0f} | {f(cb['p50'], 3)} / {f(cb['p95'], 3)} / {f(cb['sum'])} | {ca['n']:.0f} | "
                     f"{f(ca['p50'], 3)} / {f(ca['p95'], 3)} / {f(ca['sum'])} |")
    if unpaired:
        lines.append('')
        lines.append('未配对（某一轮缺失或结果不同）：')
        for u in unpaired:
            lines.append(f"- {u['frame']} 箱 {u['carton']}：前 {u['before']}，后 {u['after']}")
    text = '\n'.join(lines)
    print(text)
    if a.markdown:
        a.markdown.write_text(text+'\n')
    if a.json:
        a.json.write_text(json.dumps(dict(schema='eco65_plan_overhead_compare_timing_v1', sides=sides, paired=paired, unpaired=unpaired,
                                          groups=groups, wall_share_s=shares, classes=cls_out), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
