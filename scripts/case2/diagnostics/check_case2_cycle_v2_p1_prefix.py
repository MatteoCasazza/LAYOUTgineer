"""Only archived P1 release/retreat and P1->P2, using the real v2 engine/backend."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_domain import validate_case2_candidate
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from diagnose_case2_base_variants import load_reference, REFERENCE

CAD_SOURCE = ROOT/'results/case2/joint_detour/p1_pre_place_P0_CAD.json'
LIP_SOURCE = ROOT/'results/case2/joint_detour/p1_release_retreat_HOME_contact_v1.json'


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    candidate, reference = load_reference()
    domain = validate_case2_candidate(candidate)
    if domain['in_domain'] is not True or not domain['validation_complete']:
        raise ValueError('Reference candidate invalid')
    cad, lip = (json.loads(path.read_text(encoding='utf-8')) for path in (CAD_SOURCE, LIP_SOURCE))
    if not lip['audit']['same_intentional_contact'] or not lip['suffix']['edges'][0]['segment_ok']:
        raise ValueError('Verified release contact and retreat checkpoint required')
    if not cad['placement_edge']['boundary_event']['robot_gate']['collision_free']:
        raise ValueError('Verified pre-release robot gate required')
    protected = {**cad['input_sha256'], **lip['input_sha256'], **domain['input_sha256'],
        str(CAD_SOURCE): digest(CAD_SOURCE), str(LIP_SOURCE): digest(LIP_SOURCE), str(REFERENCE): digest(REFERENCE)}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Protected input changed')
    profile = validate_timing_profile(load_timing_profile())
    ledger = CycleBudget(MotionBudget(max_wall_time_s=30., max_samples=2048, max_segments=128),
                         CandidateBudget(max_wall_time_s=60., max_samples=4096, max_segments=256))
    report = {'schema': 'case2_cycle_v2_prefix_diagnostic_v1', 'variant': VARIANT,
        'scope': 'Only recorded P1 final release, retreat, commit and transfer to P2 pre_grasp',
        'candidate': candidate, 'reference': reference, 'input_sha256': protected,
        'budget': {'scope': asdict(ledger.task), 'total': asdict(ledger.candidate)}, 'seed': 7,
        'all_seven_tasks_searched': False, 'P1_HOME_search_executed': False,
        'cycle_complete': False, 'makespan_s': None, 'timing_profile': profile,
        'checkpoint_restore': 'Explicit diagnostic restoration of verified archived carried PLACE prefix; not a task reset',
        'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'src/thesis/benchmarks/case2_cycle_v2.py', 'src/thesis/benchmarks/case2_cycle_v2_pybullet.py',
            'scripts/case2/diagnostics/check_case2_cycle_v2_p1_prefix.py')}}
    engine = None
    try:
        with PyBulletCycleSession(candidate, ledger) as backend:
            engine = CycleEngine(backend, backend.initial_state(), ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            for robot in ('UR5e', 'Fanuc'):
                engine.state = engine.sample(engine.state, robot, None, 'initial_HOME')['state']
            report['initial_both_HOME'] = copy.deepcopy(engine.state)
            # No search/replay of the four carried-prefix edges or the old HOME attempt.
            checkpoint = copy.deepcopy(engine.state)
            checkpoint['robots']['Fanuc'].update(joints_rad=cad['recorded_place']['joint_solution'],
                tool_closed=True, holding='P1', stage='place')
            checkpoint['parts']['P1'].update(phase='carried', holder='Fanuc', attachment=cad['T_TCP_P1'],
                world_transform=cad['placement_edge']['boundary_event']['pre_release_transported_world_m'])
            backend.nominal_lip_contact = copy.deepcopy(lip['audit']['nominal_grasp']['raw'])
            engine.state = backend.apply(checkpoint)
            ledger.begin('P1_recorded_release_retreat')
            engine.state = engine.sample(engine.state, 'Fanuc', 'P1', 'PLACE_gate')['state']
            engine.emit('P1 recorded checkpoint restored; release only')
            engine.event('P1', 'Fanuc', 'release')
            engine.connect('Fanuc', 'P1', 'retreat_place', cad['recorded_start']['joint_solution'], direct_only=True)
            engine.commit_task('P1', 'Fanuc')
            report['P1_commit_state'] = copy.deepcopy(engine.state)
            ledger.begin('P2_transfer_only')
            original = json.loads(REFERENCE.read_text(encoding='utf-8'))
            endpoint = next(e for e in original['layouts'][original['candidate_name']]['nominal_endpoints']
                if e['task'] == 'P2' and e['endpoint'] == 'pre_grasp' and e['variant'] == 'nominal')
            engine.connect('Fanuc', 'P2', 'pre_grasp', endpoint['selected_solution'])
            report['status'] = 'pass_partial_diagnostic'
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc))
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    finally:
        if engine is not None:
            report.update(state=engine.state, connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits, partial_duration_s=engine.state['time_s'])
        report['computation'] = ledger.report()
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']:
        raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'variant': VARIANT, 'cost': report['computation'],
        'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'edges': [(c['task'], c['from'], c['to'], c.get('status')) for c in report.get('connections', [])],
        'partial_duration_s': report.get('partial_duration_s'), 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p1_release_retreat_p2_pregrasp.json')
    args = parser.parse_args()
    run(args.output)
