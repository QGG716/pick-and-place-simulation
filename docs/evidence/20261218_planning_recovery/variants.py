"""Offline copies only. Never edit the source or an active configuration."""
import argparse
import json
from pathlib import Path

BASIS = 'Offline feasibility and timing, 2026-12-18. No physical acceptance.'


def variant(base, mode):
    c = json.loads(base.read_text())
    if mode == 'cap2':
        c['contact_search']['top_contact']['placement'].update(max_placements=2, max_placements_basis=BASIS)
    elif mode != 'base':
        for flag in mode.split('+'):
            key, value = {
                'recover': ('top_placement_recovery', 'FRONT_PULL_THEN_RESUME'),
                'cancel': ('rejected_detach_audits', 'SKIP_QUEUED_CHUNKS'),
            }[flag]
            c[key] = dict(mode=value, basis=BASIS)
    return c


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('base', type=Path)
    p.add_argument('mode')
    p.add_argument('out', type=Path)
    a = p.parse_args()
    with a.out.open('x') as f:
        json.dump(variant(a.base, a.mode), f, ensure_ascii=False, indent=2)
