"""Extract non-executable, reviewable search preferences only from complete, audited plans."""
from pathlib import Path
import json
import sys
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton import detach_priority as priority
from unloading_sim.workbench.single_carton import layered


def reference(path, source):
    plan = plan_record.load(path)
    target = plan['target']
    assert target['grip_face']=='top' and target['layer_measurement']['frame']=='base_link'
    assert all(seg['package']['evidence']['sent_path_collision']=='PASS' for seg in plan['segments'])
    contact, loaded = plan['segments'][1:3]
    assert contact['stage']=='contact' and loaded['stage']=='detach_transfer'
    q = contact['package']['prepared']['points'][-1]['q']
    return dict(source=source, profile=loaded['package']['evidence']['detach_profile'],
                wait_for_landing=bool((plan.get('receiver_drop_assumption') or {}).get('conditional_detach')),
                **priority.features(target,q))


def references(job_dir, replays):
    job = json.loads((job_dir/'job.json').read_text())
    fourth = job['rounds'][3]
    assert fourth['observation_id'].startswith('9d0e08e9-')
    return [reference(job_dir.parents[1]/fourth['task_id']/'complete-plan.json','9d0e08e9 第四层右箱'),
            reference(replays/'head_final/complete-plan-NOT-EXECUTABLE.json','6efe0083 第五层中箱'),
            reference(replays/'pair20/complete-plan-NOT-EXECUTABLE.json','6efe0083 第五层右箱接续')]


if __name__=='__main__':
    job, replays, src, dest = map(Path,sys.argv[1:])
    config = json.loads(src.read_text())
    refs = references(job,replays)
    config['layered_pick'][priority.KEY] = refs
    from unloading_sim.workbench.single_carton.config import load
    layered.settings(dict(load(src),layered_pick=config["layered_pick"]))
    with dest.open('x') as f:
        json.dump(config,f,ensure_ascii=False,indent=2)
    print(json.dumps(refs,ensure_ascii=False,indent=2))
