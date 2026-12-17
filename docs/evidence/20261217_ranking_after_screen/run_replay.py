"""Run tools/replay_single_carton_record.py; with OLD=1 the search_box of c3dac05a replaces the current one."""
import os,sys,ast,textwrap,runpy
from pathlib import Path
here=Path(__file__).parent
if os.environ.get('OLD')=='1':
    from unloading_sim.workbench.single_carton import planner as m
    src=(here/'planner_old.py').read_text(encoding='utf-8')
    tree=ast.parse(src)
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='SinglePlanner')
    fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='search_box')
    code=textwrap.dedent('\n'.join(src.splitlines()[fn.lineno-1:fn.end_lineno]))
    ns={};exec(compile(code,'old_search_box','exec'),m.__dict__,ns)
    m.SinglePlanner.search_box=ns['search_box'];print('OLD search_box from c3dac05a',flush=True)
sys.argv=[sys.argv[1]]+sys.argv[2:]
runpy.run_path(sys.argv[0],run_name='__main__')
