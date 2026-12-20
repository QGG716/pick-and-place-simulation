"""Small numerical kinematic estimate used only for geometry ranking, never an execution permit."""
import time
import numpy as np
from scipy.spatial.transform import Rotation

class Estimate:
    def __init__(self, model, q, bounds, cancelled=lambda:False):
        self.model=model
        self.q=np.asarray(q,float)
        self.lower,self.upper=map(np.asarray,bounds)
        self.cancelled=cancelled
        self.calls=0
        self.seconds=0.
        self.origins=[j.origin for j in model.robot.joints]
        self.axes=[j.axis for j in model.robot.joints]
        self.active=[j.name in model.robot.active_joint_names for j in model.robot.joints]
        self.base=model.world_from_base@model.robot.base_transform
        self.tool=model.tool.matrix
        self.seeds=[self.q]
        rng=np.random.default_rng(6518)
        self.seeds+=list(self.lower+rng.random((5,6))*(self.upper-self.lower))
        self.witness=None

    def fk_jac(self,q):
        T=self.base.copy();axes=[];origins=[];i=0
        for O,a,active in zip(self.origins,self.axes,self.active):
            T=T@O
            if active:
                axes.append(T[:3,:3]@a);origins.append(T[:3,3].copy())
                R=np.eye(4);R[:3,:3]=Rotation.from_rotvec(a*q[i]).as_matrix()
                T=T@R;i+=1
        T=T@self.tool
        axes=np.asarray(axes)
        J=np.r_[np.cross(axes,T[:3,3]-origins).T,axes.T]
        return T,J

    def solve(self,goal,seeds):
        for seed in seeds:
            q=np.clip(seed,self.lower+1e-5,self.upper-1e-5)
            for _ in range(45):
                if self.cancelled():raise ValueError('CANCELLED')
                T,J=self.fk_jac(q)
                e=np.r_[goal[:3,3]-T[:3,3],Rotation.from_matrix(goal[:3,:3]@T[:3,:3].T).as_rotvec()]
                if np.linalg.norm(e[:3])<.0007 and np.linalg.norm(e[3:])<.004:
                    return q, float(np.linalg.norm(e[:3]))
                scale=np.array([1,1,1,.25,.25,.25])
                A=J*scale[:,None];b=e*scale
                dq=A.T@np.linalg.solve(A@A.T+np.eye(6)*.0001,b)
                q=np.clip(q+dq*min(1.,.25/max(np.max(abs(dq)),1e-12)),self.lower+1e-5,self.upper-1e-5)
        return None,None

    def __call__(self,pose,pre):
        t=time.monotonic();self.calls+=1
        approach=np.array(pose);approach[:3,3]-=approach[:3,2]*pre
        seeds=([self.witness] if self.witness is not None else [])+self.seeds
        qa,error=self.solve(approach,seeds)
        qc,ce=(None,None) if qa is None else self.solve(np.asarray(pose),[qa])
        self.seconds+=time.monotonic()-t
        if qc is not None:self.witness=qa
        return dict(status='EXPECTED_REACHABLE' if qc is not None else 'INCONCLUSIVE',
                    method='URDF_DAMPED_JACOBIAN_NO_COLLISIONS',position_tolerance_m=.0007,
                    rotation_tolerance_rad=.004,approach_q=None if qa is None else qa.tolist(),
                    contact_q=None if qc is None else qc.tolist(),position_error_m=error,contact_error_m=ce,
                    estimates=self.calls,elapsed_s=self.seconds,not_an_execution_permit=True)
