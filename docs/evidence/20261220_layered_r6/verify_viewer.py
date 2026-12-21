"""Verify display timelines against the actual offline executor. No search, devices, or GUI."""
from collections import Counter
import json
from pathlib import Path
import sys
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.scene_motion import PlanTimeline
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA
from unloading_sim.workbench.coordinates import Installation, CoordinateModel

sys.path.insert(0, str(ROOT/'tools'))
import layered_review_records as review


def main(root):
    spec = load(ROOT/'outputs/workbench/layered-r6.json')
    ins = Installation.load(spec['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, ins.world_from_base, ins.tool)
    groups = review.groups(root, None)
    assert len(groups)>=13 and len(groups['第六轮单箱'])==len(groups['第五轮基线'])==22
    result = {}
    for name, paths in groups.items():
        counts = Counter()
        previous = None
        for file in paths:
            case = json.loads(file.read_text())
            notes = review.annotations(case, previous)
            if previous:
                assert any('清空' in line for line in notes)
            previous = None
            if case['status'] != 'PLAN_READY':
                if 'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION' in case.get('error',''):
                    import viewer_failure_paths as fp
                    folder=file.parent/'plan'
                    reports=folder.rglob('*-layered-search.json')
                    failures=[f for report in reports for f in review.support_failures(
                        report.parent,report.name.removesuffix('-layered-search.json'))]
                    assert failures
                    for hit in failures:
                        sub=folder/hit['search']
                        item=json.loads((sub/hit['file']).read_text())
                        detail=item['result']['path_failure']
                        assert '-end-precheck-' not in hit['file']
                        assert hit['support']==detail['support']
                        path=fp._until_failure(sub,item['request'],detail)
                        np.testing.assert_allclose(path[-1],hit['q_rad'],atol=1e-10,rtol=0)
                        assert 0 <= fp._progress(sub,item['request'],detail) <= 1
                    counts['rejected_support_paths'] += len(failures)
                counts['not_executed'] += 1
                continue
            raw = plan_record.load(file.parent/'plan/complete-plan-NOT-EXECUTABLE.json')
            plan = review.executed(raw, case)
            timeline = PlanTimeline(plan, model)
            assert timeline.error is None and timeline.release_t is not None, file
            assert timeline.carton_state(timeline.total) == 'released'
            np.testing.assert_allclose(timeline.q(timeline.total), case['simulation']['q_end'], atol=1e-7, rtol=0)
            stages = [entry['stage'] for entry in timeline.entries if entry['kind']=='move']
            link = case.get('link') or {}
            direct = link.get('executed', False) and link['route']=='DIRECT'
            assert ('return_empty' in stages) != direct
            assert ('withdraw' in stages) == any(s=='withdraw' for s,_ in case['stages'])
            if link.get('executed'):
                previous = link
            if link.get('approach_replan_s'):
                assert any('重新审计接近' in line for line in notes)
                counts['corrected'] += 1
            if direct:
                assert any('直达' in line for line in notes)
                counts['direct'] += 1
            if 'withdraw' in stages:
                assert any('退离' in line for line in notes)
                counts['withdraw'] += 1
            if case.get('recorded_refresh'):
                assert any('重观测' in line for line in notes)
                counts['observed_again'] += 1
            counts['complete'] += 1
        assert previous is None
        result[name] = counts
    assert result['第六轮单箱']['complete']==result['第五轮基线']['complete']==20
    assert result['滚动直达 三箱仿真']['direct']==2
    assert result['滚动直达 三箱初试 · 超时回退']['direct']==0
    for prefix in ('滚动直达','同配置空返'):
        assert sum(v['complete'] for k,v in result.items() if k.startswith(prefix) and '三箱' not in k) == 11
    if (root/'faults/summary.json').is_file():
        assert sum(row['corrected'] for row in result.values())==2
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main(Path(sys.argv[1]))
