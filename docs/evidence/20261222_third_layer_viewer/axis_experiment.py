# Offline experiment only: the reserved second top pose uses the other tool axis than the first. All audits unchanged.
import sys,runpy,inspect
from unloading_sim.workbench.single_carton import layered_direct as m
src=inspect.getsource(m.choose); a="for axis_name in ('X','Y') if top else ('Y','Z'):"
assert src.count(a)==1
exec(compile(src.replace(a,"for axis_name in (_AX.get('force') or ('X','Y')) if top else ('Y','Z'):"),m.__file__,'exec'),m.__dict__)
m._AX={}; base=m.choose; first={}
def choose(box,search,args,start,q6,bounds,slot,*a,**k):
    top=box['grip_face']=='top'; m._AX['force']=None
    if top and slot==m.TOP_BACKUP_SLOT and box['id'] in first: m._AX['force']=('X',) if first[box['id']]=='Y' else ('Y',)
    try: r=base(box,search,args,start,q6,bounds,slot,*a,**k)
    finally: m._AX['force']=None
    if top and slot==0 and r is not None: first[box['id']]=r[3][-1]
    print('AXIS_EXPERIMENT',box['id'][-8:],'slot',slot,None if r is None else (r[3],r[5]),flush=True)
    return r
m.choose=choose
sys.argv=sys.argv[1:]; runpy.run_path(sys.argv[0],run_name='__main__')
