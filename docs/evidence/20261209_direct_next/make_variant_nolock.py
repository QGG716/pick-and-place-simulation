#!/usr/bin/env python3
"""single_carton.field_obsR_20261209_direct_edge_nolock.json = direct_edge_press15 with
memory_guard.start_min_available_gib null (no start gate, recorded only) and lock_execution_memory false.

User decisions 2026-12-09 (field tree 20261209-a1fb97b, jobs 53cb7c36 / c0b78a6c / 1ccf5507: no motion):
"防护要求的 4 GiB，这个先取消"; and, asked whether the execution process memory lock goes too (job 1ccf5507: the
start gate passed at 7.07 GiB available, then the execution process failed MemoryError in pipe.recv of the
trajectory and in its realman-udp thread - mlockall(MCL_FUTURE) counts every new mapping against RLIMIT_MEMLOCK
3.87 GB once the real SDK is connected), "一起关掉". Kept: preplan_min_available_gib 2.0, planning_oom_score_adj 500.
Usage: make_variant_nolock.py <direct_edge_press15 variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
g = c['memory_guard']
assert g['mode'] == 'ENABLED' and g['lock_execution_memory'] is True and g['start_min_available_gib'] == 4.0
g['lock_execution_memory'] = False
g['start_min_available_gib'] = None
g['basis'] = ('User decisions 2026-12-09 on field tree 20261209-a1fb97b: "防护要求的 4 GiB，这个先取消" (three jobs refused '
              'MEMORY_AVAILABLE_LOW at 1.9-2.1 GiB) and "一起关掉" for the execution process memory lock (job 1ccf5507: the '
              'execution process died MemoryError after mlockall(MCL_FUTURE) with RLIMIT_MEMLOCK 3.87 GB, 7 GiB available). '
              'Kept: batch preplan cancelled below 2 GiB, planning oom_score_adj 500 | ' + g['basis'])
c['variant_basis_20261209_nolock'] = ('single_carton.field_obsR_20261209_direct_edge_press15.json with memory_guard '
                                      'start_min_available_gib null and lock_execution_memory false (user decisions 2026-12-09)')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['memory_guard', 'variant_basis_20261209_nolock'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed)
