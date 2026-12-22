"""Only P6 from committed post-P5 state; raised source v2 and no P7."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_candidate import parse_case2_candidate
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver, PartPairCADWorker
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from resume_case2_p5_refined_PLACE import load as validate_parent, DIAGNOSTIC, POLICY
from check_case2_cycle_v2_p2_suffix import state_hash

SOURCE=ROOT/'results/case2/cycle_v2/p5_refined_PLACE_seed7.json'
SOURCE_SHA256='fd2bcd1f032fb0900aeee581867e9b18e9fd73b517f11f47b129901e6c7f2c1f'
STAGES=('pre_grasp','grasp','retreat_pick','pre_place','place','retreat_place')
INSTALLED=('P0','P1','P2','P3','P4','P5')


def load():
    *_,profile,cad_hashes=validate_parent()
    if digest(SOURCE)!=SOURCE_SHA256:raise ValueError('Post-P5 checkpoint hash changed')
    source=json.loads(SOURCE.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected prefix changed')
    initial=copy.deepcopy(source['state'])
    if (source['status']!='pass_partial_diagnostic' or not source['P5_completed']
        or source['stop']!='P5_retreat_complete_before_P6' or not source['protected_inputs_unchanged']
        or source['timing_profile']!=profile or len(source['inventory_transitions'])!=1
        or source['inventory_transitions'][0]['state']!=initial
        or source['candidate']['schedule']['batches']!=[[t] for t in ('P1','P2','P4','P3','P5','P6','P7')]
        or initial['inventory']!={pid:'installed_goal' if pid in INSTALLED else 'source' for pid in initial['parts']}
        or initial['parts']['P6']['phase']!='source' or initial['parts']['P5']['release_contact_active']
        or any(a['stage']!='retreat_place' or a['holding'] is not None or a['tool_closed'] for a in initial['robots'].values())):
        raise ValueError('Verified committed post-P5 checkpoint required')
    return source,initial,protected,profile,cad_hashes


class P6Session(PyBulletCycleSession):
    def __init__(self,candidate,ledger,initial,report,cad_hashes):
        super().__init__(candidate,ledger)
        self.initial,self.report=copy.deepcopy(initial),report
        self.mode,self.context='executed','checkpoint'
        self.worker=PartPairCADWorker(expected_input_sha256=cad_hashes)
        self.resolver=PartPairCADResolver(self.worker,ledger)
        self.cad_workers.append(self.worker)

    def validate_source_frames(self):
        from thesis.benchmarks.case2_p6_source_fixture import integrated_design
        design=integrated_design();task=self.tasks['P6']
        expected=copy.deepcopy(design['nominal_task']);expected['variant']='nominal'
        if (self.scene['scene_version']!='v2' or task['robot']!='UR5e'
            or task!=expected
            or task['source_part_world_transform']!=self.initial['parts']['P6']['world_transform']):
            raise ValueError('P6 requires unchanged integrated raised-source v2 Hand-E task')
        self.report['P6_frames']={'scene_version':'v2','task':copy.deepcopy(task),
            'source_world':design['source_part_world'],'support_design':design['support_design'],
            'old_endpoint_collision_proofs_reused':False}

    def guard_state(self,state):
        if state['robots']['Fanuc']!=self.initial['robots']['Fanuc']:raise CycleStop('waiting_Fanuc_changed','incomplete')
        if state['inventory']!=self.initial['inventory']:raise CycleStop('P6_inventory_changed_before_retreat','incomplete')
        for pid,part in self.initial['parts'].items():
            if pid!='P6' and state['parts'][pid]!=part:raise CycleStop('fixed_piece_changed:'+pid,'incomplete')

    def plan(self,*args,**kwargs):
        self.mode='search_probe'
        try:return super().plan(*args,**kwargs)
        finally:self.mode='executed'

    def check(self,state,robot,task,phase,contact=False):
        self.guard_state(state);began=time.perf_counter()
        row=super().check(state,robot,task,'motion' if phase=='PLACE_gate' else phase,contact)
        snapshot=row['snapshot'];raw=copy.deepcopy(snapshot);part=row['state']['parts']['P6']
        if part['phase']=='carried':
            statics={pid:item['world_transform'] for pid,item in row['state']['parts'].items() if pid!='P6' and item['phase']!='carried'}
            snapshot=self.resolver.apply(snapshot,moving_id='P6',phase='carried',attachment=part['attachment'],static_world=statics)
        if phase=='PLACE_gate':
            carried=copy.deepcopy(snapshot)
            snapshot=self.release.robot_gate(snapshot,type('Gate',(),{'task':self.tasks['P6'],'api':self.api})())
            snapshot['pre_release_carried_snapshot']=carried;snapshot['terminal_release_policy']=POLICY
        if part['phase']=='released':
            if part['world_transform']!=self.goals['P6']:raise CycleStop('released_P6_moved_from_goal','incomplete')
            independent=not snapshot['within_limits'] or (not snapshot['collision_free'] and not snapshot['collisions']['unexpected'])
            audits={}
            for pid in INSTALLED:
                e=self.resolver.verify('P6',pid,part['world_transform'],row['state']['parts'][pid]['world_transform']);audits[pid]=e
                if e['decision']!='clear':snapshot['collisions']['unexpected'].append({'pair':['P6',pid],
                    'classification':'CAD_volumetric_collision' if e['decision']=='collision' else 'unresolved_goal_CAD',
                    'intersection_volume_mm3':e['CAD'].get('intersection_volume_mm3'),'CAD_unresolved_reason':e['unresolved_reason']})
            snapshot['post_release_all_installed_CAD']=audits
            snapshot['collision_free']=snapshot['collisions']['collision_free']=not independent and not snapshot['collisions']['unexpected']
        hits=measured_issues(snapshot)
        row.update(snapshot=snapshot,phase=phase,status='pass' if snapshot['collision_free'] else 'collision' if hits else 'unresolved')
        self.report['queries'].append({'index':len(self.report['queries']),'context':self.context,'mode':self.mode,'phase':phase,
            'status':row['status'],'state':copy.deepcopy(row['state']),'snapshot':copy.deepcopy(snapshot),'raw_snapshot':raw,
            'robot_readbacks':row['robot_readbacks'],'waiting_robot':row['waiting_robot'],'part_readbacks':row['part_readbacks'],
            'measured_collisions':hits,'wall_time_s':time.perf_counter()-began})
        return row

def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, protected, profile, cad_hashes = load()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=30., max_samples=2048, max_segments=128, max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=90., max_samples=8000, max_segments=512, max_ik_trials=156, max_cad_verifications=256))
    report = {'schema': 'case2_cycle_v2_P6_suffix_diagnostic_v1', 'variant': VARIANT,
        'diagnostic_variant': DIAGNOSTIC, 'seed': 7, 'candidate': source['candidate'],
        'scope': 'Only P6 from actual UR5e pose through grasp/release/retreat/commit; stop before P7',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'input_sha256': protected, 'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'scripts/case2/diagnostics/check_case2_p6_after_P5.py',
            'src/thesis/benchmarks/case2_part_pair_cad.py', 'scripts/case2/diagnostics/case2_part_pair_cad_worker.py',
            'src/thesis/benchmarks/case2_target_release_contact.py')},
        'timing_profile': profile, 'budget': {'edge_and_following_event': asdict(ledger.task),
            'diagnostic_total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'initial_state': initial, 'steps': [], 'queries': [], 'prefix_replayed': False,
        'policy': POLICY, 'P7_started': False, 'P6_completed': False, 'cycle_complete': False, 'makespan_s': None,
        'HOME_search_executed': False}
    engine, backend, step = None, None, None
    print(VARIANT+' P6 ONLY '+DIAGNOSTIC+' seed=7 budget='+str(report['budget']), flush=True)
    try:
        with P6Session(source['candidate'], ledger, initial, report, cad_hashes) as backend:
            backend.validate_source_frames()
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Post-P5 checkpoint restoration changed state')
            engine = CycleEngine(backend, restored, ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            engine.state = engine.sample(engine.state, 'UR5e', 'P6', 'motion')['state']
            pre_place = None
            for stage in STAGES:
                ledger.begin('P6:'+stage);backend.context='P6:'+stage
                step = {'stage': stage, 'kind': 'edge', 'before': copy.deepcopy(engine.state),
                        'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                report['steps'].append(step)
                engine.emit('P6 PROPOSE '+stage+' from actual joints')
                if stage == 'retreat_place' and backend.tasks['P6']['waypoints'][stage]['world_transform'] == backend.tasks['P6']['waypoints']['pre_place']['world_transform']:
                    options = [copy.deepcopy(pre_place)]
                    step['proposal_source'] = 'Verified P6 pre_place branch, identical target TCP'
                else:
                    options = backend.candidates(engine.state, 'UR5e', 'P6', stage, ledger)
                    step['proposal_source'] = 'Deterministic FK-valid IK, nearest actual joints then candidate ID'
                step['endpoint_candidates'] = options
                if not options: raise CycleStop('P6_no_IK:'+stage, 'ik_not_found')
                selected = options[0]
                step['selected_branch'] = copy.deepcopy(selected)
                engine.connect('UR5e', 'P6', stage, selected['joints_rad'], direct_only=stage == 'retreat_place')
                if stage == 'pre_place': pre_place = copy.deepcopy(selected)
                step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
                engine.emit('P6 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage in ('grasp', 'place'):
                    event = 'grasp' if stage == 'grasp' else 'release'
                    step = {'stage': stage, 'kind': event, 'before': copy.deepcopy(engine.state),
                            'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                    report['steps'].append(step)
                    backend.context='P6:'+event+':dwell'
                    engine.emit('P6 EVENT '+event)
                    engine.event('P6', 'UR5e', event)
                    step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
            engine.commit_task('P6', 'UR5e')
            ledger.guard()
            report.update(status='pass_partial_diagnostic', P6_completed=True, stop='P6_retreat_complete_before_P7')
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc), stop='P6:'+str(step['stage'] if step else 'checkpoint'))
        if step is not None: step.update(status=exc.status, reason=str(exc), cost_after=ledger.report(), query_end=len(report['queries']))
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason=type(exc).__name__+': '+str(exc))
    finally:
        if engine is not None:
            report.update(state=copy.deepcopy(engine.state), connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits, partial_duration_s=engine.state['time_s']-initial['time_s'])
        report['state']=copy.deepcopy(engine.state if engine else initial)
        report['computation'] = ledger.report()
        if backend is not None: report.update(CAD=backend.resolver.stats(), CAD_ambiguities=backend.resolver.ambiguities)
    if report.get('status') == 'pass_partial_diagnostic' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query'] = next((q for q in report['queries'] if q['status'] != 'pass'), None)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'stop': report.get('stop'),
        'cost': report['computation'], 'CAD': {k:v for k,v in report.get('CAD', {}).items() if k != 'worker_metadata'},
        'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'steps': [(s['stage'], s['kind'], s.get('status')) for s in report['steps']], 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p6_after_P5_seed7.json')
    run(parser.parse_args().output)
