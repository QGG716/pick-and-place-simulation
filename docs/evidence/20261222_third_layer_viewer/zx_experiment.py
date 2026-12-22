# Offline experiment only: offer the base-Z-then-base-X detach to a third-layer carton. All audits unchanged.
import os,sys,runpy
import numpy as np
from unloading_sim.workbench.single_carton import layered
old=layered.low_detach; RISE=float(os.environ['ZX_RISE'])
def low(setting,box):
    r=old(setting,box)
    if r is not None: return r
    m=box['layer_measurement']
    if m['layer']!='LOWER': return None
    e=float(np.abs(np.asarray(box['pose'],float)[0,:3])@np.asarray(box['size_m'],float))
    print('ZX_OFFERED',m['top_m'],RISE,e,flush=True)
    return dict(mode=layered.LOW_DETACH,frame='base_link',top_m=m['top_m'],rise_m=RISE,extent_x_m=e,outward_m=e+.06,basis='OFFLINE_EXPERIMENT_20261222')
layered.low_detach=low
sys.argv=sys.argv[1:]
runpy.run_path(sys.argv[0],run_name='__main__')
