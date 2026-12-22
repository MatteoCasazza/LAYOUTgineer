"""Revalidate P3 from post-P4 persistent state, stopping before P5."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))

import numpy as np
from thesis.benchmarks.case2_cycle_v2 import CycleBudget,CycleEngine,CycleStop,VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver,PartPairCADWorker
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget,measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_grasp_interfaces import link_transform
from thesis.benchmarks.case2_p3_timed_trace import validate_trace_source
from resume_case2_p4_exact_release import load as validate_parent,POLICY,DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash

SOURCE=ROOT/'results/case2/cycle_v2/p4_exact_release_retreat_seed7.json'
SOURCE_SHA256='11e8468d0cd1fa7fe77c99ab1b41a3c32c2958a817def3e113f602fb34f1b329'
BRANCHES=ROOT/'results/case2/single_task_adapter/p3_return_HOME_report.json'
BRANCHES_SHA256='96fc520569f3e72eb3752d9b8eda53a7412b5b08ea0688877326040f9454cd63'
STAGES=('pre_grasp','grasp','retreat_pick','pre_place','place','retreat_place')
INSTALLED=('P0','P1','P2','P4')


def load():
    *_,profile,cad_hashes=validate_parent()
    if digest(SOURCE)!=SOURCE_SHA256 or digest(BRANCHES)!=BRANCHES_SHA256:
        raise ValueError('Post-P4 checkpoint or P3 proposal report hash changed')
    source,known=(json.loads(path.read_text(encoding='utf-8')) for path in (SOURCE,BRANCHES))
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256,str(BRANCHES):BRANCHES_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()): raise ValueError('Protected prefix input or implementation changed')
    validate_trace_source(known)
    evidence=known['response']['tasks']['P3']['evidence']
    protected.update(evidence['resume']['checked_input_sha256'])
    protected[known['checkpoint_reference']['path']]=known['checkpoint_reference']['sha256']
    initial=copy.deepcopy(source['state'])
    if (source['status']!='pass_partial_diagnostic' or not source['P4_completed']
        or source['stop']!='P4_retreat_complete_before_P3' or not source['protected_inputs_unchanged']
        or source['timing_profile']!=profile or source['candidate']['schedule']['batches']!=[[t] for t in ('P1','P2','P4','P3','P5','P6','P7')]
        or initial['inventory']!={pid:'installed_goal' if pid in INSTALLED else 'source' for pid in initial['parts']}
        or initial['parts']['P3']['phase']!='source' or initial['parts']['P4']['release_contact_active']
        or initial['robots']['Fanuc']['stage']!='retreat_place'
        or any(arm['holding'] is not None or arm['tool_closed'] for arm in initial['robots'].values())
        or len(source['inventory_transitions'])!=1 or source['inventory_transitions'][0]['state']!=initial):
        raise ValueError('Verified post-P4 committed checkpoint required')
    proposals={stage:copy.deepcopy(next(edge['to_candidate'] for edge in evidence['whole_task_selected_segments'] if edge['to']==stage)) for stage in STAGES}
    return source,initial,proposals,evidence['selected_task'],protected,profile,cad_hashes


class P3AfterP4Session(PyBulletCycleSession):
    def __init__(self,candidate,ledger,initial,report,cad_hashes):
        super().__init__(candidate,ledger)
        self.initial,self.report=copy.deepcopy(initial),report
        self.mode,self.context='executed','checkpoint'
        self.worker=PartPairCADWorker(expected_input_sha256=cad_hashes)
        self.resolver=PartPairCADResolver(self.worker,ledger)
        self.cad_workers.append(self.worker)
        self.requested_state,self.carried_before_gate=None,None

    def guard_state(self,state):
        if state['robots']['Fanuc']!=self.initial['robots']['Fanuc']:
            raise CycleStop('Fanuc_changed_from_actual_P4_retreat','incomplete')
        if state['inventory']!=self.initial['inventory']:
            raise CycleStop('P3_inventory_changed_before_verified_retreat','incomplete')
        for pid,part in self.initial['parts'].items():
            if pid!='P3' and state['parts'][pid]!=part:
                raise CycleStop('fixed_piece_changed:'+pid,'incomplete')

    def _ensure_p3_cad(self):
        # Adapt only this private diagnostic session to the existing general
        # resolver. Neither the legacy P3 wrappers nor global policies change.
        if self.p3_cad is not None:return
        session=self
        def verify_goal(pid,moving,static):
            actual=self.requested_state['parts'][pid]['world_transform']
            if not np.array_equal(static,actual):raise ValueError('Goal CAD static pose differs from current installed state')
            return self.resolver.verify('P3',pid,moving,actual)['CAD']
        def apply_installed(snapshot,part,phase,attachment,goals,installed):
            statics={pid:item['world_transform'] for pid,item in session.requested_state['parts'].items()
                     if pid!='P3' and item['phase']!='carried'}
            resolved=self.resolver.apply(snapshot,moving_id=part,phase=phase,attachment=attachment,static_world=statics)
            session.carried_before_gate=copy.deepcopy(resolved)
            return resolved
        self.p3_cad=SimpleNamespace(verify_pair=verify_goal)
        self.p3_fallback=SimpleNamespace(apply_installed=apply_installed)
        self.p3_cad_stop=None

    def plan(self,*args,**kwargs):
        self.mode='search_probe'
        try:return super().plan(*args,**kwargs)
        finally:self.mode='executed'

    def check(self,state,robot,task,phase,contact=False):
        self.guard_state(state)
        self.requested_state=copy.deepcopy(state)
        self.carried_before_gate=None
        began=time.perf_counter()
        row=super().check(state,robot,task,phase,contact)
        snapshot=row['snapshot']
        if phase=='PLACE_gate':
            if self.carried_before_gate is None:raise CycleStop('P3_terminal_carried_evidence_missing','incomplete')
            snapshot['pre_release_carried_snapshot']=copy.deepcopy(self.carried_before_gate)
            snapshot['terminal_release_policy']=POLICY
        if row['state']['parts']['P3']['phase']=='released':
            piece=row['state']['parts']['P3']
            if piece['world_transform']!=self.goals['P3']:raise CycleStop('released_P3_moved_from_exact_goal','incomplete')
            independent=not snapshot['within_limits'] or (not snapshot['collision_free'] and not snapshot['collisions']['unexpected'])
            audits={}
            for pid in INSTALLED:
                e=self.resolver.verify('P3',pid,piece['world_transform'],row['state']['parts'][pid]['world_transform'])
                audits[pid]=e
                if e['decision']!='clear':
                    snapshot['collisions']['unexpected'].append({'pair':['P3',pid],
                        'classification':'CAD_volumetric_collision' if e['decision']=='collision' else 'unresolved_goal_CAD',
                        'intersection_volume_mm3':e['CAD'].get('intersection_volume_mm3'),'CAD_unresolved_reason':e['unresolved_reason']})
            snapshot['post_release_all_installed_CAD']=audits
            snapshot['collision_free']=snapshot['collisions']['collision_free']=not independent and not snapshot['collisions']['unexpected']
        hits=measured_issues(snapshot)
        row['status']='pass' if snapshot['collision_free'] else 'collision' if hits else 'unresolved'
        self.report['queries'].append({'index':len(self.report['queries']),'context':self.context,'mode':self.mode,
            'phase':phase,'status':row['status'],'snapshot':copy.deepcopy(snapshot),'state':copy.deepcopy(row['state']),
            'robot_readbacks':row['robot_readbacks'],'waiting_robot':row['waiting_robot'],
            'part_readbacks':row['part_readbacks'],'measured_collisions':hits,'wall_time_s':time.perf_counter()-began})
        return row

    def proposal(self,state,stage,known):
        self.ledger.guard()
        q=known['joint_solution']
        if not self.api.in_limits(q,self.limits['UR5e']):raise CycleStop('known_P3_proposal_outside_limits:'+stage,'ik_not_found')
        try:
            self.api.set_joints(self.robots['UR5e'],q)
            tcp=link_transform(self.robots['UR5e']['body'],self.robots['UR5e']['tcp_link_index'])
            residual=self.api.pose_error(tcp,self.tasks['P3']['waypoints'][stage]['world_transform'])
            valid=self.api.fk_valid(residual)
        finally:self.apply(copy.deepcopy(state))
        self.ledger.guard()
        if not valid:raise CycleStop('known_P3_proposal_FK_failed:'+stage,'ik_not_found')
        return {'reference':str(BRANCHES),'sha256':BRANCHES_SHA256,'candidate':known,
            'current_FK_residual':residual,'old_collision_proof_reused':False,'old_CAD_cache_reused':False}


def run(output):
    output=Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source,initial,proposals,known_task,protected,profile,cad_hashes=load()
    ledger=CycleBudget(MotionBudget(max_wall_time_s=30.,max_samples=2048,max_segments=128,max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=90.,max_samples=8000,max_segments=512,max_ik_trials=1,max_cad_verifications=256))
    report={'schema':'case2_P3_after_P4_diagnostic_v1','variant':VARIANT,'diagnostic_variant':DIAGNOSTIC,
        'seed':7,'policy':POLICY,'candidate':source['candidate'],
        'scope':'Only P3 from current UR5e pose through exact release/retreat/commit; stop before P5',
        'checkpoint':{'path':str(SOURCE),'sha256':SOURCE_SHA256,'state_sha256':state_hash(initial)},
        'known_branch_reference':{'path':str(BRANCHES),'sha256':BRANCHES_SHA256,'proposals_only':True},
        'input_sha256':protected,'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'timing_profile':profile,'budget':{'edge_and_following_event':asdict(ledger.task),'total':asdict(ledger.candidate),
            'planner':{'seed':7,'max_nodes':64,'max_proposals':256,'sampling_step_rad':.025}},
        'initial_state':initial,'steps':[],'queries':[],'prefix_replayed':False,'P3_completed':False,
        'P5_started':False,'HOME_search_executed':False,'cycle_complete':False,'makespan_s':None}
    engine,backend,step=None,None,None
    print(VARIANT+' P3 AFTER P4 seed=7 budget='+str(report['budget']),flush=True)
    try:
        with P3AfterP4Session(source['candidate'],ledger,initial,report,cad_hashes) as backend:
            if backend.tasks['P3']!=known_task:raise ValueError('Historical P3 task frames differ from current task')
            restored=backend.apply(copy.deepcopy(initial))
            if restored!=initial:raise ValueError('Post-P4 checkpoint restoration changed state')
            engine=CycleEngine(backend,restored,ledger,profile['profile'],seed=7,progress=lambda m:print(m,flush=True))
            engine.state=engine.sample(engine.state,'UR5e','P3','motion')['state']
            for stage in STAGES:
                ledger.begin('P3:'+stage)
                step={'stage':stage,'kind':'edge','before':copy.deepcopy(engine.state),'cost_before':ledger.report(),'query_start':len(report['queries'])}
                report['steps'].append(step);backend.context='P3:'+stage
                engine.emit('P3 PROPOSE '+stage+' branch='+str(proposals[stage].get('branch_index'))+' id='+str(proposals[stage].get('id')))
                step['proposal']=backend.proposal(engine.state,stage,proposals[stage])
                engine.connect('UR5e','P3',stage,proposals[stage]['joint_solution'])
                step.update(status='pass',after=copy.deepcopy(engine.state),cost_after=ledger.report(),query_end=len(report['queries']))
                engine.emit('P3 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage in ('grasp','place'):
                    event='grasp' if stage=='grasp' else 'release'
                    step={'stage':stage,'kind':event,'before':copy.deepcopy(engine.state),'cost_before':ledger.report(),'query_start':len(report['queries'])}
                    report['steps'].append(step);backend.context='P3:'+event+':dwell'
                    engine.emit('P3 EVENT '+event)
                    engine.event('P3','UR5e',event)
                    step.update(status='pass',after=copy.deepcopy(engine.state),cost_after=ledger.report(),query_end=len(report['queries']))
            engine.commit_task('P3','UR5e');ledger.guard()
            report.update(status='pass_partial_diagnostic',P3_completed=True,stop='P3_retreat_complete_before_P5')
    except CycleStop as exc:
        report.update(status=exc.status,reason=str(exc),stop='P3:'+str(step['stage'] if step else 'checkpoint'))
        if step is not None:step.update(status=exc.status,reason=str(exc),cost_after=ledger.report(),query_end=len(report['queries']))
        if engine is not None and hasattr(engine,'failure'):report['first_failure']=engine.failure
    except Exception as exc:
        report.update(status='incomplete',reason=type(exc).__name__+': '+str(exc))
    finally:
        report['computation']=ledger.report()
        report['state']=copy.deepcopy(engine.state if engine else initial)
        if engine is not None:report.update(connections=engine.connections,events=engine.events,inventory_transitions=engine.commits,
            partial_duration_s=engine.state['time_s']-initial['time_s'])
        if backend is not None:report.update(CAD=backend.resolver.stats(),CAD_ambiguities=backend.resolver.ambiguities)
    if report.get('status')=='pass_partial_diagnostic' and report['computation']['wall_time_s']>=ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted',reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query']=next((q for q in report['queries'] if q['status']!='pass'),None)
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']:raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'status':report['status'],'reason':report.get('reason'),'stop':report.get('stop'),
        'cost':report['computation'],'CAD':{k:v for k,v in report.get('CAD',{}).items() if k!='worker_metadata'},
        'commits':[c['task'] for c in report.get('inventory_transitions',[])],
        'steps':[(s['stage'],s['kind'],s.get('status')) for s in report['steps']],'output':str(output)},indent=2),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/p3_after_P4_seed7.json')
    run(parser.parse_args().output)
