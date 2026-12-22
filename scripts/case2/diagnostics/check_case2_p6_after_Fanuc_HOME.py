"""P6 only from verified explicit Fanuc parking; old branches are proposals."""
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

from check_case2_p6_after_P5 import P6Session,load as load_post_P5,STAGES
from thesis.benchmarks.case2_grasp_interfaces import link_transform

SOURCE=ROOT/'results/case2/cycle_v2/Fanuc_HOME_after_P5_checkpoint_seed7.json'
SOURCE_SHA256='91125d847a22c627e11f5baa0174137aea9c50d20a7323374a6670db7d341ecd'
PARKING=ROOT/'results/case2/cycle_v2/Fanuc_HOME_after_P5_seed7.json'
PARKING_SHA256='27942bbe652448413f5b78d56d9b37b641a5917f9ddaf77bc8b5d7ce2e33776b'
BRANCHES=ROOT/'results/case2/cycle_v2/p6_after_P5_seed7.json'
BRANCHES_SHA256='7d51d86cc0f2d66b1b54133e4f2f49fe03a7dd7ac703920674d44394ca67816b'


def load():
    _,post_P5,_,profile,cad_hashes=load_post_P5()
    for path,sha in ((SOURCE,SOURCE_SHA256),(PARKING,PARKING_SHA256),(BRANCHES,BRANCHES_SHA256)):
        if digest(path)!=sha:raise ValueError('Checkpoint/parking/proposal hash changed: '+str(path))
    checkpoint=json.loads(SOURCE.read_text());source=json.loads(PARKING.read_text());old=json.loads(BRANCHES.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],**old['input_sha256'],**old['implementation_sha256'],
        str(SOURCE):SOURCE_SHA256,str(PARKING):PARKING_SHA256,str(BRANCHES):BRANCHES_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected input or implementation changed')
    initial=copy.deepcopy(checkpoint['state'])
    if (checkpoint['status']!='verified_parking_suffix_only' or source['status']!='pass_parking_diagnostic'
        or checkpoint['report']!={'path':str(PARKING),'sha256':PARKING_SHA256}
        or checkpoint['state_sha256']!=state_hash(initial) or source['state']!=initial
        or source['initial_state']!=post_P5 or source['timing_profile']!=profile
        or source['candidate']!=checkpoint['candidate'] or source['candidate']!=old['candidate']
        or initial['parts']!=post_P5['parts'] or initial['inventory']!=post_P5['inventory']
        or initial['robots']['UR5e']!=post_P5['robots']['UR5e']
        or initial['robots']['Fanuc']!={'joints_rad':[0.]*6,'holding':None,'tool_closed':False,'stage':'HOME_after_P5'}
        or old['status']!='path_search_exhausted' or old['stop']!='P6:pre_place'):
        raise ValueError('Verified persistent post-parking checkpoint required')
    return source,initial,protected,profile,cad_hashes


class ParkedP6Session(P6Session):
    def proposal(self,state,stage,known):
        self.ledger.guard();q=known['joints_rad']
        if not self.api.in_limits(q,self.limits['UR5e']):raise CycleStop('recorded_proposal_limits:'+stage,'ik_not_found')
        try:
            self.api.set_joints(self.robots['UR5e'],q)
            residual=self.api.pose_error(link_transform(self.robots['UR5e']['body'],self.robots['UR5e']['tcp_link_index']),
                self.tasks['P6']['waypoints'][stage]['world_transform'])
        finally:
            if self.apply(copy.deepcopy(state))!=state:raise ValueError('Proposal failed to restore actual incoming state')
        self.ledger.guard()
        if not self.api.fk_valid(residual):raise CycleStop('recorded_proposal_FK:'+stage,'ik_not_found')
        return {**copy.deepcopy(known),'FK_residual':residual,'old_collision_proof_reused':False}


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, protected, profile, cad_hashes = load()
    old=json.loads(BRANCHES.read_text())
    proposals={s['stage']:s['selected_branch'] for s in old['steps'] if s['kind']=='edge'}
    ledger = CycleBudget(MotionBudget(max_wall_time_s=30., max_samples=2048, max_segments=128, max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=90., max_samples=8000, max_segments=512, max_ik_trials=156, max_cad_verifications=256))
    report = {'schema': 'case2_P6_after_Fanuc_HOME_diagnostic_v1', 'variant': VARIANT,
        'diagnostic_variant': DIAGNOSTIC, 'seed': 7, 'candidate': source['candidate'],
        'scope': 'Only P6 from actual UR5e pose through grasp/release/retreat/commit; stop before P7',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'input_sha256': protected, 'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'scripts/case2/diagnostics/check_case2_p6_after_Fanuc_HOME.py',
            'src/thesis/benchmarks/case2_part_pair_cad.py', 'scripts/case2/diagnostics/case2_part_pair_cad_worker.py',
            'src/thesis/benchmarks/case2_target_release_contact.py')},
        'known_branch_reference':{'path':str(BRANCHES),'sha256':BRANCHES_SHA256,'proposals_only':True},
        'timing_profile': profile, 'budget': {'edge_and_following_event': asdict(ledger.task),
            'diagnostic_total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'initial_state': initial, 'steps': [], 'queries': [], 'prefix_replayed': False,
        'policy': POLICY, 'P7_started': False, 'P6_completed': False, 'cycle_complete': False, 'makespan_s': None,
        'HOME_search_executed': False}
    engine, backend, step = None, None, None
    print(VARIANT+' P6 ONLY '+DIAGNOSTIC+' seed=7 budget='+str(report['budget']), flush=True)
    try:
        with ParkedP6Session(source['candidate'], ledger, initial, report, cad_hashes) as backend:
            backend.validate_source_frames()
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Verified parked checkpoint restoration changed state')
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
                elif stage in proposals:
                    options=[backend.proposal(engine.state,stage,proposals[stage])]
                    step['proposal_source']='Archived P6 branch only, FK checked now; no prior collision proof'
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
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p6_after_Fanuc_HOME_seed7.json')
    run(parser.parse_args().output)
