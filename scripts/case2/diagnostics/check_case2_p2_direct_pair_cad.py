"""Only the recorded carried P2 pre-place->place direct edge; never release."""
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

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleStop, VARIANT, motion_clock
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver, PartPairCADWorker
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from check_case2_cycle_v2_p2_suffix import load_checkpoint, state_hash
from case2_part_pair_cad_worker import cad_inputs

SOURCE = ROOT/'results/case2/cycle_v2/p2_from_verified_pregrasp_seed7.json'
SOURCE_SHA256 = '69f7d14ab7031de5915ebbe2f3a3692462daeb66b0c1cfc2fbc3c2e83958733e'


def checkpoint():
    # Verifies the full provenance chain without executing any prefix samples.
    parent, _, _, profile = load_checkpoint()
    if digest(SOURCE) != SOURCE_SHA256:
        raise ValueError('Verified P2 continuation report hash changed')
    source = json.loads(SOURCE.read_text(encoding='utf-8'))
    protected = {**source['input_sha256'], **source['implementation_sha256'], str(SOURCE): SOURCE_SHA256}
    if any(digest(ROOT/key) != sha for key, sha in protected.items()):
        raise ValueError('Prefix input or implementation changed')
    if source['candidate'] != parent['candidate'] or source['timing_profile'] != profile:
        raise ValueError('Prefix candidate or timing profile mismatch')
    edge = source['connections'][-1]
    step = source['steps'][-1]
    state = copy.deepcopy(source['state'])
    if (source['status'] != 'path_search_exhausted' or not source['protected_inputs_unchanged']
        or edge['from'] != 'pre_place' or edge['to'] != 'place' or edge['task'] != 'P2'
        or state != step['before'] or state['robots']['Fanuc']['stage'] != 'pre_place'
        or state['robots']['Fanuc']['holding'] != 'P2' or not state['robots']['Fanuc']['tool_closed']
        or state['parts']['P2']['phase'] != 'carried' or state['inventory']['P2'] != 'source'
        or state['inventory']['P1'] != 'installed_goal' or source['inventory_transitions']
        or state['parts']['P1'] != parent['state']['parts']['P1']
        or state['robots']['UR5e'] != parent['state']['robots']['UR5e']):
        raise ValueError('Verified carried pre-place checkpoint required')
    return source, state, edge, protected, profile


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, recorded, protected, profile = checkpoint()
    _, cad_hashes = cad_inputs()
    protected.update(cad_hashes)
    ledger = CycleBudget(MotionBudget(max_wall_time_s=60., max_samples=64, max_segments=1),
        CandidateBudget(max_wall_time_s=90., max_samples=64, max_segments=1, max_ik_trials=1, max_cad_verifications=32))
    worker = PartPairCADWorker(expected_input_sha256=cad_hashes)
    resolver = PartPairCADResolver(worker, ledger)
    report = {'schema': 'case2_P2_recorded_direct_pair_CAD_v1', 'variant': VARIANT,
        'scope': 'Only recorded carried P2 pre_place->place direct edge; stop BEFORE release',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial),
            'restore': 'Explicit verified diagnostic checkpoint import; zero prefix replay',
            'previous_1137_checks_replayed': False},
        'candidate': source['candidate'], 'input_sha256': protected, 'seed': 7,
        'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'src/thesis/benchmarks/case2_part_pair_cad.py',
            'scripts/case2/diagnostics/case2_part_pair_cad_worker.py',
            'scripts/case2/diagnostics/check_case2_p2_direct_pair_cad.py',
            'scripts/case2/diagnostics/audit_case2_p3_p0_cad_segment.py')},
        'budget': {'edge': asdict(ledger.task), 'total': asdict(ledger.candidate)},
        'initial_state': initial, 'samples': [], 'ambiguities': resolver.ambiguities,
        'release_executed': False, 'inventory_transitions': [], 'HOME_search_executed': False,
        'fallback_search_executed': False, 'prefix_replayed': False,
        'cycle_complete': False, 'makespan_s': None, 'cycle_time_s': None,
        'final_sample_scope': 'Actual rigid-carried pose checked too; no PLACE deferral, snap or release event',
        'timing_profile': profile}
    state = copy.deepcopy(initial)
    began = time.perf_counter()
    print(VARIANT+' DIRECT P2 pre_place->place seed=7 budget='+str(report['budget']), flush=True)
    try:
        with PyBulletCycleSession(source['candidate'], ledger) as backend:
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Checkpoint restore changed carried pose')
            ledger.begin('P2_recorded_direct_CAD')
            ledger.charge('segments')
            attempt = recorded['search']['evidence']['attempted_edges'][0]
            n = attempt['interval_count']
            a, b = recorded['from_joints_rad'], recorded['target_joints_rad']
            if a != initial['robots']['Fanuc']['joints_rad']:
                raise ValueError('Recorded direct edge does not start at checkpoint')
            metric, local_time = motion_clock(a, b, 'Fanuc', profile['profile'])
            report['direct'] = {'from_joints_rad': a, 'to_joints_rad': b, 'interval_count': n,
                'planned_sample_count': n+1, 'selected_branch': source['steps'][-1]['selected_branch'], **metric}
            for i in range(n+1):
                started = time.perf_counter()
                ledger.charge('samples')
                alpha = i/n
                q = [(1-alpha)*x+alpha*y for x, y in zip(a, b)]
                trial = copy.deepcopy(state)
                trial['robots']['Fanuc']['joints_rad'] = q
                trial['time_s'] = initial['time_s']+local_time(alpha)
                # All samples, including the last, stay physically carried. The
                # existing release policy is not invoked or modified by this test.
                raw = backend.check(trial, 'Fanuc', 'P2', 'motion')
                snapshot = raw['snapshot']
                snapshot.update(sample_index=i, alpha=alpha)
                if (raw['state']['parts']['P1'] != initial['parts']['P1']
                    or raw['state']['robots']['UR5e'] != initial['robots']['UR5e']
                    or raw['state']['inventory'] != initial['inventory']):
                    raise ValueError('Persistent installed piece/wait/inventory changed')
                baseline = attempt['samples'][i] if i < len(attempt['samples']) else None
                if baseline is not None:
                    if (q != baseline['joints_rad'] or snapshot['TCP_world'] != baseline['TCP_world']
                        or snapshot['piece_state']['part_world_transform'] != baseline['piece_state']['part_world_transform']
                        or snapshot['collisions']['unexpected'] != baseline['collisions']['unexpected']):
                        raise ValueError('Recorded raw sample did not reproduce exactly: '+str(i))
                statics = {pid: part['world_transform'] for pid, part in raw['state']['parts'].items()
                           if pid != 'P2' and part['phase'] != 'carried'}
                resolved = resolver.apply(snapshot, moving_id='P2', phase='carried',
                    attachment=raw['state']['parts']['P2']['attachment'], static_world=statics)
                hits = measured_issues(resolved)
                status = 'pass' if resolved['collision_free'] else 'collision' if hits else 'unresolved'
                row = {'sample_index': i, 'alpha': alpha, 'status': status, 'raw': snapshot,
                    'resolved': resolved, 'measured_collisions': hits, 'state': raw['state'],
                    'waiting_robot': raw['waiting_robot'], 'part_readbacks': raw['part_readbacks'],
                    'recorded_raw_sample_reproduced_exactly': baseline is not None,
                    'wall_time_s': time.perf_counter()-started}
                report['samples'].append(row)
                print('P2 DIRECT sample='+str(i)+'/'+str(n)+' '+status+' CAD='+str([
                    (e['pair'], e['decision'], e.get('CAD', {}).get('intersection_volume_mm3'), e.get('unresolved_reason'))
                    for e in resolved.get('CAD_part_pair_fallback', [])]), flush=True)
                if status != 'pass':
                    report.update(status=status, first_remaining_witness=row,
                        reason='remaining_measured_collision' if hits else 'unresolved_pair_or_collision_query')
                    break
                ledger.guard()
                state = raw['state']
            else:
                state['robots']['Fanuc']['stage'] = 'place'
                report.update(status='pass_direct_before_release', first_remaining_witness=None,
                              reason='all_rigid_carried_samples_passed; release_not_tested')
    except CycleStop as exc:
        report.update(status='unresolved', reason=str(exc))
    except Exception as exc:
        report.update(status='unresolved', reason=type(exc).__name__+': '+str(exc))
    finally:
        worker.close()
        report.update(state=state, CAD=resolver.stats(), computation=ledger.report())
    if report['status'] == 'pass_direct_before_release' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='unresolved', reason='candidate_wall_budget_including_cleanup')
    report['diagnostic_wall_time_s'] = time.perf_counter()-began
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report['reason'], 'cost': report['computation'],
        'CAD': report['CAD'], 'ambiguities': len(report['ambiguities']), 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p2_direct_general_pair_CAD_seed7.json')
    run(parser.parse_args().output)
