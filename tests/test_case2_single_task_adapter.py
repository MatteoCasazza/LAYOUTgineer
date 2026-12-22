"""Generic single-task request selection, transactional inventory and P3 DIRECT parity."""
import copy
import importlib.util
import json
from pathlib import Path
import re

import pytest

from thesis.benchmarks.case2_evaluator import build_case2_batch_requests, evaluate_case2_candidate
from thesis.benchmarks.case2_pybullet_batch_validator import (
    MotionBudget, PyBulletSingleTaskBatchValidator, PyBulletP1BatchValidator, single_task_scope)

ROOT = Path(__file__).resolve().parents[1]


def serial_candidate():
    text = (ROOT / 'docs/case2/evaluator_contract_v1.md').read_text(encoding='utf-8')
    candidate = json.loads(re.search(r'```json\s*\n(.*?)\n```', text, re.S).group(1))
    candidate['schedule']['batches'] = [[t] for b in candidate['schedule']['batches'] for t in b]
    return candidate


def pass_response(request):
    return {'tasks': {t['task_id']: {'status': 'pass'} for t in request['tasks']},
            'waits': {'status': 'pass'}, 'temporal': {'status': 'pass'}}


def test_P1_alias_has_no_separate_implementation():
    assert PyBulletP1BatchValidator is PyBulletSingleTaskBatchValidator


@pytest.mark.parametrize('index', range(7))
def test_task_robot_and_inventory_come_from_request(index):
    request = build_case2_batch_requests(serial_candidate())[index]
    assert single_task_scope(request)
    assert request['tasks'][0]['part'] == 'P' + str(index + 1)


@pytest.mark.parametrize('mutation', ['missing_predecessor', 'inventory_mismatch', 'already_installed', 'robot_descriptor', 'concurrent'])
def test_invalid_state_rejected_without_loading_bullet(monkeypatch, mutation):
    from thesis.benchmarks import case2_pybullet_batch_validator as module
    request = build_case2_batch_requests(serial_candidate())[2]
    if mutation == 'missing_predecessor':
        request['installed_before_batch'].remove('P2')
        request['inventory_before_batch']['P2'] = 'source'
    elif mutation == 'inventory_mismatch':
        request['inventory_before_batch']['P3'] = 'installed_goal'
    elif mutation == 'already_installed':
        request['installed_before_batch'].append('P3')
        request['inventory_before_batch']['P3'] = 'installed_goal'
    elif mutation == 'robot_descriptor':
        request['tasks'][0]['base_resource'] = 'Fanuc_base'
    else:
        request['tasks'].append(copy.deepcopy(request['tasks'][0]))
        request['execution_mode'] = 'concurrent'
    def forbidden(*args):
        raise AssertionError('No physical setup for an inconsistent request')
    monkeypatch.setattr(module, '_private', forbidden)
    response = PyBulletSingleTaskBatchValidator(progress=None).validate_batch(request)
    assert response['tasks']['P3']['status'] == 'not_run'
    evidence = response['tasks']['P3']['evidence']
    assert evidence['inventory_after'] == evidence['inventory_before']
    assert not evidence['inventory_committed']


@pytest.mark.parametrize('failure_scope', ['task', 'waits', 'temporal'])
@pytest.mark.parametrize('status', ['collision', 'path_search_exhausted', 'geometry_unresolved'])
def test_evaluator_commits_only_completed_batches_and_stops(failure_scope, status):
    calls = []
    class Fake:
        def validate_batch(self, request):
            calls.append(copy.deepcopy(request))
            response = pass_response(request)
            if request['batch_index'] == 2:
                check = response['tasks']['P3'] if failure_scope == 'task' else response[failure_scope]
                check.update(status=status, evidence={'test_witness': True})
            return response
    result = evaluate_case2_candidate(serial_candidate(), motion_validator=Fake())
    assert len(calls) == 3
    assert calls[-1]['installed_before_batch'] == ['P0', 'P1', 'P2']
    assert len(result['inventory_transitions']) == 2
    assert result['inventory'] == calls[-1]['inventory_before_batch']
    assert result['inventory']['P3'] == result['inventory']['P4'] == 'source'
    assert all(row['status'] == 'not_run' for row in result['task_results'] if row['task_id'] in ('P4', 'P5', 'P6', 'P7'))
    assert not result['motion_feasible']


def test_evaluator_commits_successful_task_before_next_request():
    class Fake:
        def validate_batch(self, request):
            return pass_response(request)
    result = evaluate_case2_candidate(serial_candidate(), motion_validator=Fake())
    assert len(result['inventory_transitions']) == 7
    assert set(result['inventory'].values()) == {'installed_goal'}
    assert not result['motion_feasible']  # Fake interfaces do not certify physics.


def test_P3_DIRECT_matches_recorded_diagnostics_and_does_not_commit_release_alone():
    p = pytest.importorskip('pybullet')
    adapter = PyBulletSingleTaskBatchValidator(budget=MotionBudget(
        max_ik_trials=48, max_trials_per_endpoint=8, max_segments=5,
        max_samples=512, max_wall_time_s=30., max_cad_verifications=16))
    if not adapter.source_urdf.exists() or not adapter.source_zip.exists() or not (Path.home() / 'miniconda3/envs/thesis-cad/python.exe').exists():
        pytest.skip('Audited Fanuc inputs and thesis-cad required')
    from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
    from thesis.benchmarks.case2_domain import load_case2_domain_definition
    paths = [*(ROOT / relative for relative, _ in load_case2_domain_definition().input_sha256),
             ROOT / 'src/thesis/evaluator/waypoint_motion_validator.py', adapter.source_urdf, adapter.source_zip]
    before = {path: digest(path) for path in paths}
    calls = []
    class PrefixTestDouble:
        def validate_batch(self, request):
            calls.append(copy.deepcopy(request))
            # Test setup only: no physical certification of the two prefix tasks.
            return adapter.validate_batch(request) if request['tasks'][0]['part'] == 'P3' else pass_response(request)
    result = evaluate_case2_candidate(serial_candidate(), motion_validator=PrefixTestDouble())
    json.dumps(result, allow_nan=False)
    assert len(calls) == 3 and len(adapter.requests) == 1
    task = result['batch_results'][-1]['response']['tasks']['P3']
    evidence = task['evidence']
    assert task['status'] == 'path_search_exhausted', evidence.get('error')
    assert evidence['budget_limit_reached'] == 'max_segments'
    assert evidence['selected_task']['robot'] == 'UR5e'
    assert evidence['installed_parts'] == ['P0', 'P1', 'P2']
    assert evidence['initial_HOME']['piece_state']['other_robot_HOME']['robot'] == 'Fanuc'
    assert evidence['computation']['segments'] == 5
    assert evidence['computation']['samples'] == 174
    assert evidence['computation']['cad_verifications'] == evidence['CAD']['CAD_verifications'] == 10
    assert evidence['CAD']['CAD_wall_time_s'] > 0
    assert all(edge['segment_ok'] for edge in evidence['segments'])
    event = evidence['segments'][-1]['boundary_event']
    assert event['executed'] and event['post_release_pass']
    assert event['snapshot']['piece_state']['part_world_transform'] == evidence['selected_task']['goal_part_world_transform']
    assert all(v['decision'] == 'clear' and v['CAD']['intersection_volume_mm3'] == 0 for v in event['snapshot']['post_release_named_CAD'].values())
    assert evidence['inventory_before'] == evidence['inventory_after'] == result['inventory']
    assert not evidence['inventory_committed']
    assert result['inventory']['P3'] == 'source'
    assert len(result['inventory_transitions']) == 2
    assert all(t['status'] == 'not_run' for t in result['task_results'] if t['task_id'] in ('P4', 'P5', 'P6', 'P7'))
    assert not result['motion_feasible'] and not p.isConnected(0)
    assert {path: digest(path) for path in paths} == before
    # Local historical reports are optional in a fresh checkout; DIRECT above always runs.
    archive = ROOT / 'results/case2/sampled_joint_path/p1_p3_candidate_report.json'
    release_path = ROOT / 'results/case2/sampled_joint_path/p3_exact_goal_release_edge_report.json'
    if archive.exists() and release_path.exists():
        spec = importlib.util.spec_from_file_location('_adapter_compare', ROOT / 'scripts/case2/diagnostics/check_case2_single_task_adapter.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        recorded = next(t for t in json.loads(archive.read_text())['tasks'] if t['part'] == 'P3')
        comparison = module.compare_recorded(evidence, recorded, json.loads(release_path.read_text()))
        assert all(row['same_joints_TCP_and_decisions'] for row in comparison['segments'][:4])
        assert comparison['segments'][-1]['same_release_policy_samples']
        assert comparison['release']['same_goal_and_decision']
        assert comparison['release']['same_CAD_decisions_and_volumes']


@pytest.mark.parametrize('mode,status', [('post_release_error', 'geometry_unresolved'),
                                        ('post_release_positive', 'path_search_exhausted'), ('complete', 'pass')])
def test_private_search_result_controls_inventory_and_retains_boundary_failure(monkeypatch, mode, status):
    pytest.importorskip('pybullet')
    from thesis.benchmarks import case2_pybullet_batch_validator as module
    adapter = PyBulletSingleTaskBatchValidator(progress=None, budget=MotionBudget(max_wall_time_s=20.))
    if not adapter.source_urdf.exists() or not adapter.source_zip.exists():
        pytest.skip('Audited external Fanuc inputs required')
    original = module._private
    def private(name, path):
        instance = original(name, path)
        if name == '_single_release':
            def fake_edge(*args, **kwargs):
                issue = {'pair': ['P1', 'P0'], 'classification': 'unresolved_concave_part_environment'}
                if mode == 'post_release_positive':
                    issue.update(classification='CAD_volumetric_collision', intersection_volume_mm3=1.)
                return {'segment_ok': False, 'first_failed_sample': {'collision_free': False,
                        'collisions': {'unexpected': [issue]}}}
            instance.validate_edge = fake_edge
        if name == '_single_sampler':
            def search(world):
                if mode == 'complete':
                    return {'status': instance.FOUND}
                endpoint = {'name': 'place', 'joint_solution': list(world.active['home_joints_rad'])}
                instance.validate_edge(world, {**endpoint, 'name': 'pre_place'}, endpoint, None, .025)
                return {'status': instance.NOT_FOUND}
            instance.search_task = search
        return instance
    monkeypatch.setattr(module, '_private', private)
    request = build_case2_batch_requests(serial_candidate())[0]
    before = copy.deepcopy(request)
    task = adapter.validate_batch(request)['tasks']['P1']
    assert request == before
    assert task['status'] == status, task['evidence'].get('error')
    e = task['evidence']
    assert e['inventory_committed'] == (mode == 'complete')
    assert e['inventory_after']['P1'] == ('installed_goal' if mode == 'complete' else 'source')
    if mode == 'post_release_positive':
        assert e['collision_witnesses'][0]['measured_issues'][0]['intersection_volume_mm3'] == 1.
    if mode == 'post_release_error':
        assert e['rejected_samples'] and not e['collision_witnesses']
