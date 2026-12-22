"""Bounded deterministic local IK proposal; physical validation remains external."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from thesis.benchmarks.case2_cycle_v2 import CycleStop

VERSION='local_nominal_PLACE_refinement_v1'

def refine_nominal(q0, limits, target, fk, ledger, *, radius=.1, max_nfev=60, max_calls=512):
    q0=np.asarray(q0,dtype=float);target=np.asarray(target,dtype=float)
    limits=np.asarray(limits,dtype=float)
    if np.any(q0<limits[:,0]) or np.any(q0>limits[:,1]):
        raise CycleStop('PLACE_refinement_initial_limits','ik_not_found')
    low=np.maximum(limits[:,0],q0-radius);high=np.minimum(limits[:,1],q0+radius)
    calls=0;started=ledger.clock()
    def residual(q):
        nonlocal calls
        ledger.guard()
        if calls>=max_calls:raise CycleStop('PLACE_refinement_evaluation_quota','ik_not_found')
        ledger.charge('ik_trials');calls+=1
        t=np.asarray(fk(q))
        return np.r_[t[:3,3]-target[:3,3],Rotation.from_matrix(target[:3,:3].T@t[:3,:3]).as_rotvec()]
    before=residual(q0)
    fit=least_squares(residual,q0,bounds=(low,high),max_nfev=max_nfev,
        diff_step=1e-5,xtol=1e-14,ftol=1e-14,gtol=1e-14)
    after=residual(fit.x);ledger.guard()
    if not fit.success:raise CycleStop('PLACE_refinement_no_convergence','ik_not_found')
    return {'version':VERSION,'initial_joints_rad':q0.tolist(),'joints_rad':fit.x.tolist(),
        'nominal_target_world':target.tolist(),'local_limits_rad':np.array([low,high]).T.tolist(),
        'evaluations':calls,'max_evaluations':max_calls,'max_nfev':max_nfev,
        'before_residual_xyz_rotvec':before.tolist(),'after_residual_xyz_rotvec':after.tolist(),
        'wall_time_s':ledger.clock()-started,'validation':'proposal_only'}
