import sys, copy, time, types, json
sys.path.insert(0, '/home/jd/下载/code/eco65 pick and place/tests')
import pytest
from test_single_carton_planner import case  # noqa
from unloading_sim.workbench.single_carton.planner import PlanningBudgetExhausted
from unloading_sim.workbench.single_carton import budget, lifecycle

@pytest.mark.parametrize('rep', range(8))
def test_where(case, monkeypatch, rep):
    p,obs,box,folder,calls,opts=case
    found=[];original=type(p).search_box
    def capture(self,*a,**k):
        value=original(self,*a,**k);found.append(copy.deepcopy(value));return value
    monkeypatch.setattr(p,'search_box',types.MethodType(capture,p))
    p.plan_cycle(obs,[box],folder)
    monkeypatch.setattr(p,'search_box',lambda *a,**k:copy.deepcopy(found[0]))
    marks={}
    real_snapshot=budget.snapshot
    def snap(*a,**k):
        marks['snapshot_in']=time.monotonic(); v=real_snapshot(*a,**k); marks['snapshot_out']=time.monotonic(); return v
    monkeypatch.setattr(budget,'snapshot',snap)
    real_guard_err=PlanningBudgetExhausted.__init__
    def init(self,*a,**k):
        marks.setdefault('raised',time.monotonic()); marks.setdefault('threads',[t.name for t in __import__('threading').enumerate()]); real_guard_err(self,*a,**k)
    monkeypatch.setattr(PlanningBudgetExhausted,'__init__',init)
    import threading
    lat=[]; stop=threading.Event()
    def tick():
        last=time.monotonic()
        while not stop.is_set():
            time.sleep(.002); now=time.monotonic(); lat.append((now-started, now-last)); last=now
    th=threading.Thread(target=tick,daemon=True); 
    started=time.monotonic(); th.start()
    with pytest.raises(PlanningBudgetExhausted):
        p.plan_cycle(obs,[box],folder,deadline=started+.1,finalize=lambda *a:time.sleep(.25))
    end=time.monotonic(); stop.set()
    threads=marks.pop('threads',None)
    rel={k:round((v-started)*1e3,1) for k,v in marks.items()}
    rel['ticker_max_gap_ms_after_90ms']=round(max([g for t,g in lat if t>.09] or [0])*1e3,1)
    rel['threads']=threads
    rel['returned']=round((end-started)*1e3,1)
    print('MARKS',json.dumps(rel))
