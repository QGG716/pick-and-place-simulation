import json
from pathlib import Path
r=Path(__file__).resolve().parents[3]
c=json.loads((r/'outputs/workbench/layered-r2.json').read_text())
c['layered_pick']['direct_lazy_poses']=True
(r/'outputs/workbench/layered-r3.json').write_text(json.dumps(c,ensure_ascii=False,indent=2)+'\n')
