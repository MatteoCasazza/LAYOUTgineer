"""Strict pair-local CAD decisions, cache, current poses and shared budgets."""
import copy
from types import SimpleNamespace

import numpy as np
import pytest

from thesis.benchmarks.case2_cycle_v2 import CycleBudget
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_part_pair_cad import AMBIGUOUS, PartPairCADResolver


def answer(v=0.):
    order = dict(reliable=True, IsDone=True, common_valid=True, intersection_volume_mm3=v)
    return dict(reliable=True, intersection_volume_mm3=v, forward=dict(order), reverse=dict(order))


def setup(part='P2', obstacles=('P0',), result=None, ledger=None):
    calls = []
    def verify(*args, **kwargs):
        calls.append((args, kwargs))
        if isinstance(result, Exception): raise result
        return copy.deepcopy(answer() if result is None else result)
    worker = SimpleNamespace(metadata={'STEP': 'actual'}, verify_pair=verify)
    resolver = PartPairCADResolver(worker, ledger or CycleBudget())
    tcp, attachment = np.eye(4), np.eye(4)
    tcp[0, 3] = .1
    attachment[1, 3] = .02
    issues = [dict(pair=[part, pid], classification=AMBIGUOUS) for pid in obstacles]
    snapshot = dict(TCP_world=tcp.tolist(), within_limits=True, collision_free=False,
        piece_state=dict(holding_part=True, part_world_transform=(tcp@attachment).tolist()),
        collisions=dict(collision_free=False, unexpected=copy.deepcopy(issues),
                        part_environment=dict(unexpected=copy.deepcopy(issues))))
    poses = {pid: np.eye(4) for pid in obstacles}
    def apply(snap=snapshot, **kwargs):
        return resolver.apply(snap, moving_id=part, phase='carried', attachment=attachment,
                              static_world=kwargs.get('poses', poses))
    return resolver, calls, snapshot, poses, apply


@pytest.mark.parametrize('part,static', [('P1', 'P0'), ('P3', 'P1'), ('P3', 'P2'), ('P2', 'P0'), ('P2', 'P1')])
@pytest.mark.parametrize('v,decision', [(0., 'clear'), (1e-30, 'collision')])
def test_general_pair_valid_zero_and_positive(part, static, v, decision):
    resolver, calls, snap, poses, apply = setup(part, (static,), answer(v))
    poses[static][2, 3] = .778  # Actual static pose, not a manifest goal lookup.
    before = copy.deepcopy(snap)
    result = apply()
    assert result['CAD_part_pair_fallback'][0]['decision'] == decision
    assert result['collision_free'] is (decision == 'clear') and snap == before
    assert calls[0][0][:2] == (part, static)
    np.testing.assert_array_equal(calls[0][0][2], snap['piece_state']['part_world_transform'])
    np.testing.assert_array_equal(calls[0][0][3], poses[static])
    assert resolver.ledger.total['cad_verifications'] == 1


@pytest.mark.parametrize('mutate', ['missing', 'not_done', 'invalid', 'bool', 'negative', 'nan', 'disagree', 'aggregate'])
def test_both_boolean_orders_mandatory(mutate):
    result = answer()
    if mutate == 'missing': del result['reverse']
    if mutate == 'not_done': result['reverse']['IsDone'] = False
    if mutate == 'invalid': result['reverse']['common_valid'] = False
    if mutate == 'bool': result['reverse']['intersection_volume_mm3'] = False
    if mutate == 'negative': result['reverse']['intersection_volume_mm3'] = -1.
    if mutate == 'nan': result['reverse']['intersection_volume_mm3'] = float('nan')
    if mutate == 'disagree': result['reverse']['intersection_volume_mm3'] = 1.
    if mutate == 'aggregate': result['intersection_volume_mm3'] = 1.
    _, _, _, _, apply = setup(result=result)
    out = apply()
    assert not out['collision_free']
    assert out['CAD_part_pair_fallback'][0]['decision'] == 'unresolved'
    assert out['collisions']['unexpected'][0]['classification'] == AMBIGUOUS
    assert out['collisions']['unexpected'][0]['CAD_unresolved_reason']


def test_only_named_ambiguous_pairs_are_cleared_not_measured_tool_or_other_robot():
    _, calls, snap, _, apply = setup(obstacles=('P0', 'P1'))
    measured = dict(pair=['P2', 'P0'], classification='measured_penetration', distance_m=-.001)
    tool = dict(pair=['vacuum_lip', 'P1'], classification='unexpected_penetration', distance_m=-.001)
    snap['collisions']['unexpected'].extend([measured, tool])
    out = apply()
    assert len(calls) == 2
    assert out['collisions']['unexpected'] == [measured, tool]
    assert not out['collision_free']


def test_exact_cache_keys_both_ids_and_both_world_poses():
    resolver, calls, snap, poses, apply = setup()
    apply(); apply()
    changed = copy.deepcopy(snap)
    changed['TCP_world'][0][3] = np.nextafter(.1, 1.)
    changed['piece_state']['part_world_transform'][0][3] = changed['TCP_world'][0][3]
    apply(changed)
    poses['P0'][2, 3] = np.nextafter(0., 1.)
    apply()
    resolver.verify('P3', 'P0', np.eye(4), np.eye(4))
    resolver.verify('P3', 'P1', np.eye(4), np.eye(4))
    assert len(calls) == 5 and resolver.hits == 1


@pytest.mark.parametrize('error', [TimeoutError('CAD deadline'), RuntimeError('kernel failure')])
def test_error_keeps_unresolved_reason_and_is_cached(error):
    resolver, calls, _, _, apply = setup(result=error)
    out = apply(); apply()
    assert not out['collision_free'] and len(calls) == 1
    assert str(error) in out['collisions']['unexpected'][0]['CAD_unresolved_reason']
    assert resolver.hits == 1


def test_elapsed_cad_exhaustion_stays_unresolved_with_budget_reason():
    now = [0.]
    ledger = CycleBudget(MotionBudget(max_wall_time_s=1.), CandidateBudget(max_wall_time_s=2.), clock=lambda: now[0])
    resolver, calls, _, _, apply = setup(ledger=ledger)
    def late(*args, **kwargs):
        now[0] = 1.1
        return answer()
    resolver.worker.verify_pair = late
    out = apply()
    assert out['CAD_part_pair_fallback'][0]['decision'] == 'unresolved'
    assert 'task_max_wall_time_s' in out['collisions']['unexpected'][0]['CAD_unresolved_reason']
    assert ledger.total['cad_verifications'] == 1


def test_no_query_for_measured_only_released_or_bad_carried_transform():
    resolver, calls, snap, poses, apply = setup()
    snap['piece_state']['part_world_transform'] = np.eye(4).tolist()
    assert apply()['CAD_part_pair_fallback'][0]['decision'] == 'unresolved' and not calls
    assert resolver.apply(snap, moving_id='P2', phase='released', attachment=np.eye(4), static_world=poses) is snap
    snap['collisions']['part_environment']['unexpected'][0]['classification'] = 'unexpected_penetration'
    assert apply() is snap and not calls


def test_unknown_static_or_anonymous_failure_never_cleared():
    _, _, snap, _, apply = setup()
    assert apply(poses={})['CAD_part_pair_fallback'][0]['decision'] == 'unresolved'
    snap['collisions']['unexpected'] = []  # Independent failure with no detailed witness.
    assert not apply()['collision_free']


def test_P2_direct_provenance_and_actual_STEP_exports():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts/case2/diagnostics'))
    from check_case2_p2_direct_pair_cad import cad_inputs
    from thesis.experiments.case2_historical_fixtures import archived_pre_place_v1 as checkpoint
    source, state, edge, protected, _ = checkpoint()
    records, hashes = cad_inputs()
    assert state == source['steps'][-1]['before']
    assert edge['from'] == 'pre_place' and state['robots']['Fanuc']['holding'] == 'P2'
    assert {'P0', 'P1', 'P2', 'P3'} <= records.keys()
    assert len(hashes) == 10  # Eight actual STEP exports and manifest/validation.
