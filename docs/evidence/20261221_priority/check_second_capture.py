"""Replay the other real view of carton 4 as a successor. No robot or camera interfaces."""
from pathlib import Path
import json
import sys
from tempfile import TemporaryDirectory
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'20261221_layered_field'))
from check_pair import main


if __name__=='__main__':
    config, job_dir, out = map(Path,sys.argv[1:])
    third=json.loads((job_dir/'job.json').read_text())['rounds'][2]
    assert third['observation_id'].startswith('81db0e1e-')
    source=job_dir.parents[1]/third['task_id']
    with TemporaryDirectory() as tmp:
        # Alias the historical files for the offline-only reader. It builds
        # a fresh authority and new candidate and checks the actual handover.
        root=Path(tmp)
        for name in ('observation.json','observation.npz','segmentation.npz','geometry.json',
                     'site-scene.json','complete-plan-arrays','complete-plan.json'):
            alias='complete-plan-NOT-EXECUTABLE.json' if name=='complete-plan.json' else name
            (root/alias).symlink_to((source/name).resolve(strict=True))
        main(config,root,1,out)
