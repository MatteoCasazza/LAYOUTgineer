"""Only P7 from verified UR5e parking after P6; no failed carried-state reuse."""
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
from thesis.benchmarks.case2_target_release_contact import contact_geometry, compare_contacts, TargetReleaseLipRule
from check_case2_p6_after_Fanuc_HOME import load as validate_parent, DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash
from check_case2_p2_release_retreat_next import probe

from check_case2_p7_after_P6 import P7Session,load as load_post_P6,STAGES,INSTALLED,POLICY
from thesis.benchmarks.case2_part_pair_cad import decision as cad_decision

SOURCE=ROOT/'results/case2/cycle_v2/UR5e_HOME_after_P6_checkpoint_seed7.json'
SOURCE_SHA256='d2f232248a7dd7f2d10be31ef7d1491490de293d6fd50616f4468d6c0c6c1b89'
PARKING=ROOT/'results/case2/cycle_v2/UR5e_HOME_after_P6_seed7.json'
PARKING_SHA256='e2b31846fb27d5f5993e162d15610d5be1f2da496bcd531044467be5a06e85d4'


def load():
    _,post_P6,_,profile,cad_hashes=load_post_P6()
    if digest(SOURCE)!=SOURCE_SHA256 or digest(PARKING)!=PARKING_SHA256:raise ValueError('UR5e parking checkpoint/report changed')
    checkpoint=json.loads(SOURCE.read_text());source=json.loads(PARKING.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256,str(PARKING):PARKING_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected input changed')
    initial=copy.deepcopy(checkpoint['state'])
    if (source['status']!='pass_parking_diagnostic' or checkpoint['status']!='verified_parking_suffix_only'
        or checkpoint['report']!={'path':str(PARKING),'sha256':PARKING_SHA256}
        or checkpoint['state_sha256']!=state_hash(initial) or initial!=source['state']
        or source['initial_state']!=post_P6 or source['candidate']!=checkpoint['candidate']
        or source['timing_profile']!=profile or source['events'] or source['inventory_transitions']
        or initial['parts']!=post_P6['parts'] or initial['inventory']!=post_P6['inventory']
        or initial['parts']['P7']['phase']!='source'
        or initial['robots']['Fanuc']!=post_P6['robots']['Fanuc']
        or initial['robots']['UR5e']!={'joints_rad':[0.,-1.57,1.57,-1.57,-1.57,0.],
            'tool_closed':False,'holding':None,'stage':'HOME_after_P6'}):
        raise ValueError('Verified parked P6 state with P7 at source required')
    return source,initial,protected,profile,cad_hashes


def cad_summary(resolver):
    completed=0;timeouts=[];other_unresolved=[]
    for key,audit in resolver.cache.items():
        verdict,reason=cad_decision(audit)
        if verdict!='unresolved':completed+=1
        else:
            item={'pair':list(key[:2]),'reason':reason,'CAD':audit}
            (timeouts if 'TimeoutError' in str(reason) or 'deadline' in str(reason) else other_unresolved).append(item)
    return {'completed_two_order_checks':completed,'confirmed_Boolean_operations':completed*2,
        'timeout_attempts':timeouts,'other_unresolved_attempts':other_unresolved}

def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, protected, profile, cad_hashes = load()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=60., max_samples=2048, max_segments=128, max_cad_verifications=128),
        CandidateBudget(max_wall_time_s=180., max_samples=8000, max_segments=512, max_ik_trials=156, max_cad_verifications=384))
    report = {'schema': 'case2_P7_after_UR5e_HOME_diagnostic_v1', 'variant': VARIANT,
        'diagnostic_variant': DIAGNOSTIC, 'seed': 7, 'candidate': source['candidate'],
        'scope': 'Only P7 from verified UR5e_HOME_after_P6 checkpoint through release/retreat/commit; stop before final HOME returns',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'input_sha256': protected, 'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'scripts/case2/diagnostics/check_case2_p7_after_UR5e_HOME.py',
            'src/thesis/benchmarks/case2_part_pair_cad.py', 'scripts/case2/diagnostics/case2_part_pair_cad_worker.py',
            'src/thesis/benchmarks/case2_target_release_contact.py')},
        'timing_profile': profile, 'budget': {'edge_and_following_event': asdict(ledger.task),
            'diagnostic_total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'initial_state': initial, 'steps': [], 'queries': [], 'prefix_replayed': False,
        'policy': POLICY, 'final_HOME_started': False, 'P7_completed': False, 'cycle_complete': False, 'makespan_s': None,
        'HOME_search_executed': False}
    engine, backend, step = None, None, None
    print(VARIANT+' P7 ONLY '+DIAGNOSTIC+' seed=7 budget='+str(report['budget']), flush=True)
    try:
        with P7Session(source['candidate'], ledger, initial, report, cad_hashes) as backend:
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Post-P6 checkpoint restoration changed state')
            engine = CycleEngine(backend, restored, ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            engine.state = engine.sample(engine.state, 'Fanuc', 'P7', 'motion')['state']
            pre_place = None
            for stage in STAGES:
                ledger.begin('P7:'+stage);backend.context='P7:'+stage
                step = {'stage': stage, 'kind': 'edge', 'before': copy.deepcopy(engine.state),
                        'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                report['steps'].append(step)
                engine.emit('P7 PROPOSE '+stage+' from actual joints')
                if stage == 'retreat_place' and backend.tasks['P7']['waypoints'][stage]['world_transform'] == backend.tasks['P7']['waypoints']['pre_place']['world_transform']:
                    options = [copy.deepcopy(pre_place)]
                    step['proposal_source'] = 'Verified P7 pre_place branch, identical target TCP'
                else:
                    options = backend.candidates(engine.state, 'Fanuc', 'P7', stage, ledger)
                    step['proposal_source'] = 'Deterministic FK-valid IK, nearest actual joints then candidate ID'
                step['endpoint_candidates'] = options
                if not options: raise CycleStop('P7_no_IK:'+stage, 'ik_not_found')
                selected = options[0]
                step['selected_branch'] = copy.deepcopy(selected)
                engine.connect('Fanuc', 'P7', stage, selected['joints_rad'], direct_only=stage == 'retreat_place')
                if stage == 'pre_place': pre_place = copy.deepcopy(selected)
                step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
                engine.emit('P7 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage == 'place':
                    step = {'stage': stage, 'kind': 'release_contact_audit', 'cost_before': ledger.report()}
                    report['steps'].append(step)
                    audit = backend.audit_contact(engine.state)
                    step.update(status='pass', cost_after=ledger.report())
                    engine.emit('P7 RELEASE CONTACT MATCH '+str(audit['relative_TCP_pose_error']))
                if stage in ('grasp', 'place'):
                    event = 'grasp' if stage == 'grasp' else 'release'
                    step = {'stage': stage, 'kind': event, 'before': copy.deepcopy(engine.state),
                            'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                    report['steps'].append(step)
                    backend.context='P7:'+event+':dwell'
                    engine.emit('P7 EVENT '+event)
                    engine.event('P7', 'Fanuc', event)
                    step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
            if engine.state['parts']['P7']['release_contact_active']:
                raise CycleStop('P7_lip_not_separated_after_retreat', 'incomplete')
            engine.commit_task('P7', 'Fanuc')
            ledger.guard()
            report.update(status='pass_partial_diagnostic', P7_completed=True, stop='P7_retreat_complete_before_final_HOME')
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc), stop='P7:'+str(step['stage'] if step else 'checkpoint'))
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
        if backend is not None: report.update(CAD=backend.resolver.stats(), CAD_ambiguities=backend.resolver.ambiguities, CAD_completion=cad_summary(backend.resolver))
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
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p7_after_UR5e_HOME_seed7.json')
    run(parser.parse_args().output)
