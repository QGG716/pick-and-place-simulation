"""Observe actual imports and the worker handshake in either checkout."""
import hashlib
import json
from pathlib import Path
import runpy
import sys

meta = Path(sys.argv[1])
sys.argv = sys.argv[2:]
sys.path.insert(0, str(Path(sys.argv[0]).resolve().parent))
from unloading_sim.workbench.single_carton import planner

source = Path(planner.__file__).resolve()
assert source.is_relative_to(Path.cwd() / 'src')
info = dict(planner=str(source), python=sys.executable, sha256=hashlib.sha256(source.read_bytes()).hexdigest())
original = planner.SinglePlanner.worker_ready


def ready(self, reply, *args, **kwargs):
    result = original(self, reply, *args, **kwargs)
    info['capabilities'] = reply.get('capabilities')
    info['workers'] = {k: self.site.get(k) for k in ('native_check_workers','lane_clients','pipelined_audit_workers')}
    return result


planner.SinglePlanner.worker_ready = ready
try:
    runpy.run_path(sys.argv[0], run_name='__main__')
finally:
    info['sources'] = {str(f.relative_to(Path.cwd())): hashlib.sha256(f.read_bytes()).hexdigest()
                       for mod in list(sys.modules.values()) if getattr(mod, '__file__', None)
                       and (f := Path(mod.__file__).resolve()).is_relative_to(Path.cwd()/'src') and f.is_file()}
    meta.write_text(json.dumps(info, indent=2))
