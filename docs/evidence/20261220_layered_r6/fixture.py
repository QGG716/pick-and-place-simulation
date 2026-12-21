"""Only for the labelled synthetic three-box check. No future frame or plan is an input."""
from pathlib import Path
import shutil
import numpy as np
from replay import read, save
from unloading_sim.workbench.single_carton.geometry import corners

def synthetic(case, root, model='known_size'):
    original=Path(case['task'])
    dst=root/'synthetic-input'
    dst.mkdir()
    for name in ('observation.json','observation.npz','segmentation.npz','site-scene.json'):
        shutil.copyfile(original/name,dst/name)
    geometry=read(original/'geometry.json')
    box=next(b for b in geometry['boxes'] if b['detection_index']==0)
    # Model a carton of the same height as its two neighbours. Keep the measured
    # top plane, all support samples, original collision envelope and clutter.
    m=box['measured_box']
    T=np.array(m['pose'])
    old=m['size_m'][2]
    m['size_m'][2]=.130
    T[:3,3]-=T[:3,2]*(.130-old)/2
    m.update(pose=T.tolist(),corners_m=corners(T,m['size_m']).tolist())
    box['measured_size_m']=m['size_m']
    box.pop('grip_face_alternate',None) # derived again from this frame
    box['quality']['synthetic_height_m']=.130
    if model=='known_size':
        # Counterfactual rigid cuboid with a known bottom and side dimensions.
        # This replaces the object model in the new fixture only. None of the
        # measured scene returns, supports or adjacent cartons is removed.
        size=np.array([.224,.150,.139])
        outer=T.copy()
        outer[:3,3]-=T[:3,2]*((size[2]-m['size_m'][2])/2-.003)
        assert np.all(size>m['size_m'])
        envelope=dict(pose=outer.tolist(),size_m=size.tolist(),corners_m=corners(outer,size).tolist())
        box.update(envelope,collision_envelope=envelope)
        box['quality']['synthetic_envelope_m']=size.tolist()
    elif model!='height_only':
        raise ValueError(model)
    save(dst/'geometry.json',geometry)
    return dict(case,task=str(dst),synthetic=dict(model=model,source=str(original),old_height_m=old,assumed_m=.130))
