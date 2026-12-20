"""Diagnostic only. Vertical swept SAT between the carried envelope and nominal inclined CAD boxes."""
from functools import lru_cache
from pathlib import Path
import numpy as np

from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.layered_lift import LiftHeight, simulated_config
from unloading_sim.workbench.ui import ROOT


@lru_cache(maxsize=32)
def inclined(h):
    height=LiftHeight(simulated_config(load(ROOT/'outputs/workbench/layered-r4.json')),ROOT)
    return [(item['id'],height.T_base_cad@item['pose'],item['size'])
            for item in height.mechanism.boxes(h) if item['role']=='BELT_INCLINED']


def interval(A,size_a,B,size_b):
    # For downward travel d, require |axis dot (ca - cb - d z)| <= ra + rb
    # simultaneously on all 15 separating axes. Rotation remains fixed.
    a,b=A[:3,:3],B[:3,:3]
    axes=np.vstack([a.T,b.T,np.cross(a.T[:,None],b.T).reshape(-1,3)])
    axes=axes[np.linalg.norm(axes,axis=1)>1.e-12]
    distance=axes@(A[:3,3]-B[:3,3])
    span=(abs(axes@a)@size_a+abs(axes@b)@size_b)*.5
    vertical=axes[:,2]
    move=abs(vertical)>1.e-12
    if np.any(abs(distance[~move])>span[~move]):return None
    x=(distance[move]-span[move])/vertical[move]
    y=(distance[move]+span[move])/vertical[move]
    first=max(0.,np.minimum(x,y).max())
    return float(first) if first<=np.maximum(x,y).min() else None


def diagnostic(plan,state):
    box=plan['target']
    T=np.asarray(plan['release']['pose'])
    hits=[]
    for identity,pose,size in inclined(state['h_m']):
        depth=interval(T,box['size_m'],pose,size)
        if depth is not None:hits.append((depth,identity))
    if not hits:return None
    distance,part=min(hits)
    return dict(envelope_to_inclined_cad_mm=1000*distance,part=part,
                scope='DIAGNOSTIC_ONLY_VERTICAL_FIRST_TOUCH_NO_ROTATION_NOT_RECEIVER_QUALIFICATION')
