"""Export explicit nominal proposals, then evaluate them through Case2Evaluator."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_candidate import from_v1, validate, fingerprint
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from replay_case2_verified_cycle import build

D = ROOT/'results/case2/cycle_v2'
REFERENCE_TIME = 81.6510289661087


def write_fresh(path, value):
    if path.exists() or not path.resolve().is_relative_to(D.resolve()):
        raise ValueError('Fresh diagnostic output required: '+str(path))
    path.write_text(json.dumps(value, separators=(',', ':'), allow_nan=False)+'\n')
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare():
    operations, initial, final, old, profile, audit = build()
    if audit['status'] != 'pass': raise ValueError('Archive preflight rejected')
    reference_path = D/'verified_chain_continuous_replay_seed7.json'
    reference = json.loads(reference_path.read_text())
    if reference['status'] != 'pass_continuous_replay' or reference['makespan_s'] != REFERENCE_TIME:
        raise ValueError('Continuous PASS reference required')
    actions, groups, offset, previous = [], {}, 0, None
    for task in ('P1','P2','P4','P3','P5','P6','P7'):
        actions.append({'id': task, 'kind': 'task', 'task': task, 'after': [previous] if previous else []})
        group = []
        while offset < len(operations):
            op = operations[offset]; group.append(op); offset += 1
            if op['kind'] == 'commit': break
        if not group or group[-1]['kind'] != 'commit' or any(op['task'] != task for op in group):
            raise ValueError('Reference task partition mismatch')
        groups[task] = group; previous = task
        if task in ('P5','P6','P7'):
            robot = 'UR5e' if task == 'P6' else 'Fanuc'
            previous = 'park_'+robot+'_after_'+task
            actions.append({'id': previous, 'kind': 'parking', 'robot': robot, 'target': 'HOME', 'after': [task]})
            op = operations[offset]; offset += 1
            if op['task'] is not None or op['robot'] != robot or op['kind'] != 'motion':
                raise ValueError('Reference parking partition mismatch')
            groups[previous] = [op]
    if offset != len(operations): raise ValueError('Unclaimed reference operations')
    candidate = from_v1(old, actions); validate(candidate)
    candidate_path = D/'nominal_explicit_actions_candidate_v2.json'
    write_fresh(candidate_path, candidate)
    inputs = dict(audit['archive_sha256'])
    inputs[str(reference_path)] = hashlib.sha256(reference_path.read_bytes()).hexdigest()
    bundle = {'schema': 'case2_cycle_proposals_v1', 'candidate_sha256': fingerprint(candidate),
        'timing_profile_sha256': profile['sha256'], 'seed': 7, 'input_sha256': inputs,
        'initial_state': initial, 'final_state': final, 'actions': groups,
        'reference_makespan_s': REFERENCE_TIME, 'P7_P0_numerical_discrepancy': reference['P7_P0_numerical_discrepancy']}
    path = D/'nominal_explicit_actions_proposals_v1.json'
    sha = write_fresh(path, bundle)
    descriptor = {'path': str(path.relative_to(ROOT)), 'sha256': sha}
    write_fresh(D/'nominal_explicit_actions_reference_v1.json', descriptor)
    print(json.dumps({'candidate': str(candidate_path), 'reference': descriptor, 'actions': len(actions)}), flush=True)
    return candidate, descriptor


def run(candidate, descriptor):
    result = Case2Evaluator(variant='case2_cycle_v2', trajectory_reference=descriptor, seed=7,
        task_budget=MotionBudget(max_wall_time_s=120., max_samples=4096, max_segments=128, max_cad_verifications=128),
        candidate_budget=CandidateBudget(max_wall_time_s=600., max_samples=20000, max_segments=512,
            max_ik_trials=128, max_cad_verifications=512)).evaluate(candidate)
    result['reference_comparison'] = {'makespan_s': REFERENCE_TIME,
        'delta_s': result['makespan_s']-REFERENCE_TIME if result['makespan_s'] is not None else None}
    bundle = json.loads((ROOT/descriptor['path']).read_text())
    result['P7_P0_numerical_discrepancy'] = bundle['P7_P0_numerical_discrepancy']
    paths = [Path(__file__), ROOT/'src/thesis/benchmarks/case2_evaluator.py',
        *[ROOT/'src/thesis/benchmarks'/name for name in ('case2_cycle_actions.py','case2_cycle_candidate.py','case2_cycle_general_pybullet.py')]]
    result['implementation_sha256'] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    result['protected_inputs_unchanged'] = all(hashlib.sha256((ROOT/p).read_bytes()).hexdigest() == sha for p,sha in bundle['input_sha256'].items())
    output = D/'general_evaluator_explicit_actions_DIRECT_seed7.json'
    write_fresh(output, result)
    summary = {k:v for k,v in result.items() if k not in ('queries','connections','events','state','initial_state','terminal_PLACE_witnesses','domain','CAD_ambiguities')}
    write_fresh(D/'general_evaluator_explicit_actions_DIRECT_seed7_summary.json', summary)
    print(json.dumps({k:result.get(k) for k in ('evaluation_status','failure_reasons','makespan_s','reference_comparison','computation','CAD','protected_inputs_unchanged')}, indent=2), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--prepared', action='store_true')
    args = parser.parse_args()
    if args.prepared:
        candidate = json.loads((D/'nominal_explicit_actions_candidate_v2.json').read_text())
        descriptor = json.loads((D/'nominal_explicit_actions_reference_v1.json').read_text())
    else: candidate, descriptor = prepare()
    if not args.prepare_only: run(candidate, descriptor)
