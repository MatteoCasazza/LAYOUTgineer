"""Opt-in P5 nominal PLACE refinement and checked suffix from archived pre-place."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_v2 import CycleBudget,CycleEngine,CycleStop,VARIANT
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from check_case2_p5_after_P3 import P5Session,load as validate_parent,POLICY,DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash

SOURCE=ROOT/'results/case2/cycle_v2/p5_after_P3_seed7.json'
SOURCE_SHA256='c3e9aecb5221ed2a7dd66e84596c2ccfb4380855b4c5345695b40c4a3383c00b'


def load():
    _,_,_,profile,cad_hashes=validate_parent()
    if digest(SOURCE)!=SOURCE_SHA256:raise ValueError('Recorded P5 report hash changed')
    source=json.loads(SOURCE.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected prefix changed')
    place=next(s for s in source['steps'] if s['kind']=='edge' and s['stage']=='place')
    prior=next(s for s in source['steps'] if s['kind']=='edge' and s['stage']=='pre_place')
    initial=copy.deepcopy(place['before'])
    if (source['status']!='contact_geometry_mismatch' or source['inventory_transitions']
        or place['status']!='pass' or prior['status']!='pass' or prior['after']!=initial
        or initial['robots']['Fanuc']['stage']!='pre_place'
        or initial['robots']['Fanuc']['holding']!='P5' or not initial['robots']['Fanuc']['tool_closed']
        or initial['parts']['P5']['phase']!='carried'
        or initial['parts']['P5']['attachment']!=source['state']['parts']['P5']['attachment']
        or not source['nominal_grasp_contact']['geometry']['qualified']):
        raise ValueError('Verified rigid-carried pre-place P5 required')
    return source,initial,place['selected_branch'],protected,profile,cad_hashes


def refine_nominal(q0,limits,target,fk,guard,*,max_wall_s=5.,max_nfev=60,clock=time.perf_counter):
    """Bounded local deterministic proposal; no frame, attachment or gate edits."""
    q0=np.array(q0,dtype=float);target=np.array(target,dtype=float)
    low,high=np.array(limits,dtype=float).T
    if np.any(q0<low) or np.any(q0>high):raise ValueError('Initial branch outside joint limits')
    # Stay in the local representation of the selected branch, without wraps.
    low=np.maximum(low,q0-.1);high=np.minimum(high,q0+.1)
    started=clock();calls=0
    def residual(q):
        nonlocal calls
        guard()
        if clock()-started>=max_wall_s:raise CycleStop('P5_PLACE_refinement_wall_budget')
        if np.any(q<low) or np.any(q>high):raise ValueError('Refinement outside local limits')
        calls+=1;t=np.array(fk(q))
        return np.r_[t[:3,3]-target[:3,3],Rotation.from_matrix(target[:3,:3].T@t[:3,:3]).as_rotvec()]
    before=residual(q0)
    fit=least_squares(residual,q0,bounds=(low,high),max_nfev=max_nfev,
        diff_step=1e-5,xtol=1e-14,ftol=1e-14,gtol=1e-14)
    after=residual(fit.x)
    if not fit.success:raise CycleStop('P5_PLACE_refinement_no_convergence','ik_not_found')
    return {'algorithm':'bounded_local_least_squares_nominal_PLACE_v1','initial_joints_rad':q0.tolist(),
        'joints_rad':fit.x.tolist(),'delta_joints_rad':(fit.x-q0).tolist(),'nominal_target_world':target.tolist(),
        'local_limits_rad':np.array([low,high]).T.tolist(),'max_nfev':max_nfev,'max_wall_time_s':max_wall_s,
        'evaluations':calls,'nfev':fit.nfev,'success':bool(fit.success),'before_residual_xyz_rotvec':before.tolist(),
        'after_residual_xyz_rotvec':after.tolist(),'wall_time_s':clock()-started}


def positive_intermediate(snapshot,phase):
    if phase=='PLACE_gate':return None
    return next((a for a in snapshot.get('CAD_part_pair_fallback',[]) if a['decision']=='collision'),None)


class RefinedP5Session(P5Session):
    def check(self,state,robot,task,phase,contact=False):
        row=super().check(state,robot,task,phase,contact)
        if positive_intermediate(row['snapshot'],phase) is not None:
            self.report['first_failure']=copy.deepcopy(row)
            raise CycleStop('positive_intermediate_CAD_stop_without_detour','collision')
        return row

    def refine(self,state,selected):
        import pybullet as p
        arm=self.robots['Fanuc'];target=self.tasks['P5']['waypoints']['place']['world_transform']
        def transform(position,quaternion):
            t=np.eye(4);t[:3,:3]=np.array(p.getMatrixFromQuaternion(quaternion)).reshape(3,3);t[:3,3]=position
            return t
        def fk(q):
            self.api.set_joints(arm,q)
            info=p.getLinkState(arm['body'],arm['tcp_link_index'],computeForwardKinematics=True)
            return transform(info[0],info[1])@np.linalg.inv(transform(info[2],info[3]))
        self.ledger.charge('ik_trials')
        try:
            result=refine_nominal(selected['joints_rad'],self.limits['Fanuc'],target,fk,self.ledger.guard)
            q=result['joints_rad'];double=fk(q);public=link_transform(arm['body'],arm['tcp_link_index'])
            result.update(before_FK_public=selected['FK_residual'],after_FK_double=self.api.pose_error(double,target),
                after_FK_public=self.api.pose_error(public,target),within_limits=self.api.in_limits(q,self.limits['Fanuc']),
                collision_validation='Proposal only; entire connecting edge must pass before use')
            if not result['within_limits'] or not self.api.fk_valid(result['after_FK_public']):
                raise CycleStop('refined_endpoint_failed_existing_FK_gate','ik_not_found')
            return result
        finally:
            if self.apply(copy.deepcopy(state))!=state:raise ValueError('Refinement failed to restore pre-place state')


def run(output):
    output=Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
        ['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:raise ValueError('Fresh ignored output required')
    source,initial,selected,protected,profile,cad_hashes=load()
    ledger=CycleBudget(MotionBudget(max_wall_time_s=30.,max_samples=2048,max_segments=128,max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=60.,max_samples=4096,max_segments=256,max_ik_trials=1,max_cad_verifications=128))
    report={'schema':'case2_P5_refined_PLACE_suffix_v1','variant':VARIANT,'diagnostic_variant':DIAGNOSTIC,
        'seed':7,'policy':POLICY,'candidate':source['candidate'],
        'checkpoint':{'path':str(SOURCE),'sha256':SOURCE_SHA256,'state_sha256':state_hash(initial),
            'selection':'Verified pre_place after-state / before archived PLACE edge'},
        'input_sha256':protected,'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'timing_profile':profile,'initial_state':initial,'queries':[],'steps':[],
        'budget':{'edge_and_following_event':asdict(ledger.task),'total':asdict(ledger.candidate),
            'refinement':{'max_wall_time_s':5.,'max_nfev':60,'local_radius_rad':.1},
            'planner':{'seed':7,'max_nodes':64,'max_proposals':256,'sampling_step_rad':.025}},
        'prefix_replayed':False,'P5_completed':False,'P6_started':False,'release_executed':False,
        'cycle_complete':False,'makespan_s':None,'HOME_search_executed':False}
    engine=backend=step=None
    print('P5 REFINED PLACE seed=7 budget='+str(report['budget']),flush=True)
    try:
        with RefinedP5Session(source['candidate'],ledger,initial,report,cad_hashes) as backend:
            backend.nominal_probe=copy.deepcopy(source['nominal_grasp_contact']['raw'])
            engine=CycleEngine(backend,initial,ledger,profile['profile'],7,lambda m:print(m,flush=True))
            ledger.begin('P5:refine_and_place')
            engine.state=engine.sample(engine.state,'Fanuc','P5','motion')['state']
            step={'name':'refine_PLACE','cost_before':ledger.report()};report['steps'].append(step)
            report['refinement']=backend.refine(engine.state,selected)
            step.update(status='pass',cost_after=ledger.report())
            engine.emit('P5 REFINED FK '+str(report['refinement']['after_FK_public']))
            step={'name':'pre_place_to_refined_PLACE','cost_before':ledger.report()};report['steps'].append(step)
            engine.connect('Fanuc','P5','place',report['refinement']['joints_rad'])
            step.update(status='pass',cost_after=ledger.report())
            report['pre_release_state']=copy.deepcopy(engine.state)
            report['terminal_carried_snapshot']=copy.deepcopy(report['queries'][-1]['snapshot']['pre_release_carried_snapshot'])
            step={'name':'terminal_CAD_and_contact','cost_before':ledger.report()};report['steps'].append(step)
            terminal=engine.state['parts']['P5']['world_transform']
            report['terminal_P5_P4_CAD']=backend.resolver.verify('P5','P4',terminal,engine.state['parts']['P4']['world_transform'])
            if report['terminal_P5_P4_CAD']['decision']=='unresolved':raise CycleStop('terminal_P5_P4_CAD_unresolved','unresolved')
            engine.emit('P5 TERMINAL CAD '+str(report['terminal_P5_P4_CAD']['CAD']))
            audit=backend.audit_contact(engine.state)
            engine.emit('P5 RELEASE CONTACT QUALIFIED '+str(audit['relative_TCP_pose_error']))
            step.update(status='pass',cost_after=ledger.report())
            step={'name':'exact_release','cost_before':ledger.report()};report['steps'].append(step)
            engine.event('P5','Fanuc','release');report['release_executed']=True
            report['post_release_state']=copy.deepcopy(engine.state)
            step.update(status='pass',cost_after=ledger.report())
            ledger.begin('P5:retreat_place')
            step={'name':'retreat_place','cost_before':ledger.report()};report['steps'].append(step)
            engine.connect('Fanuc','P5','retreat_place',initial['robots']['Fanuc']['joints_rad'],direct_only=True)
            if engine.state['parts']['P5']['release_contact_active']:raise CycleStop('P5_lip_not_separated','incomplete')
            step.update(status='pass',cost_after=ledger.report())
            engine.commit_task('P5','Fanuc');ledger.guard()
            report.update(status='pass_partial_diagnostic',P5_completed=True,stop='P5_retreat_complete_before_P6')
    except CycleStop as exc:
        report.update(status=exc.status,reason=str(exc),stop=step['name'] if step else 'checkpoint')
        # The shared planner preserves its exhaustion vocabulary. This bounded
        # diagnostic instead stops on the explicitly measured intermediate CAD
        # witness, retaining the planner evidence without implying impossibility.
        if 'first_failure' in report and str(exc)=='positive_intermediate_CAD_stop_without_detour':
            report['status']='collision'
        if step is not None:step.update(status=report['status'],cost_after=ledger.report())
        if engine is not None and hasattr(engine,'failure'):report['first_failure']=engine.failure
    except Exception as exc:
        report.update(status='incomplete',reason=type(exc).__name__+': '+str(exc))
    finally:
        report.update(computation=ledger.report(),state=copy.deepcopy(engine.state if engine else initial))
        if engine is not None:report.update(connections=engine.connections,events=engine.events,inventory_transitions=engine.commits)
        if backend is not None:report.update(CAD=backend.resolver.stats(),CAD_ambiguities=backend.resolver.ambiguities)
    report['first_rejected_query']=next((q for q in report['queries'] if q['status']!='pass'),None)
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']:raise RuntimeError('Protected input changed')
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n')
    print(json.dumps({'status':report['status'],'reason':report.get('reason'),'stop':report.get('stop'),
        'cost':report['computation'],'commits':[c['task'] for c in report.get('inventory_transitions',[])],
        'output':str(output)},indent=2),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/p5_refined_PLACE_seed7.json')
    run(parser.parse_args().output)
