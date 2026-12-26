"""Write a copy of a field configuration with the 2026-12-26 planning-speed options, and print its path.

usage: python tools/planning_speed_config.py CONFIG OUTPUT
- adaptive_near_pairs on (needs native ``adaptive_near_pairs_v1``);
- compact_check_context on (needs native ``compact_check_context_v1``: install/moveit-dev32);
- binding_track_reuse on (round 4 task 3.3, user decision D12 of 2026-12-06; the later field configurations lost it):
  a layout file whose device, inode, size, mtime and ctime are unchanged is not hashed again for every plan;
- resident_upkeep on: garbage collection, record-only audits and the first layout load stay outside the planning;
- transfer_line_coarse_check removed: its samples are a subset of the line check that follows, which with
  near pairs costs less than the subset. Same verdicts. Physical acceptance NOT_RUN."""
import json
import sys
from pathlib import Path

BASIS = 'user 2026-12-26 planning speed; docs/evidence/20261226_near_pairs, docs/evidence/20261226_compact_context, docs/evidence/20261226_job_planning'


def switched_on(config):
    config['adaptive_near_pairs'] = dict(within_m=.05, basis=BASIS)
    config['compact_check_context'] = dict(basis=BASIS)
    config.setdefault('binding_track_reuse', dict(mode='REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED', basis=BASIS))
    config['resident_upkeep'] = dict(mode='OUTSIDE_PLANNING', basis=BASIS)
    config.pop('transfer_line_coarse_check', None)
    return config


if __name__ == '__main__':
    source, out = Path(sys.argv[1]), Path(sys.argv[2])
    if out.resolve() == source.resolve():
        raise SystemExit('OUTPUT must be another file')
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(switched_on(json.loads(source.read_text(encoding='utf-8-sig'))), ensure_ascii=False, indent=1), encoding='utf-8')
    print(out)
