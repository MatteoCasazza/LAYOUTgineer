"""Case 2 candidate preflight: pure parsing, DAG/resource checks and known footprints."""
import copy
from dataclasses import FrozenInstanceError
import json
import math
from pathlib import Path
import re
import subprocess
import sys

import pytest

from thesis.benchmarks.case2_candidate import (
    BASES, RESOURCES, TASKS, CandidateValidationError, parse_case2_candidate,
)
from thesis.benchmarks import case2_domain as domain

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def nominal():
    document = (ROOT / 'docs/case2/evaluator_contract_v1.md').read_text(encoding='utf-8')
    return json.loads(re.search(r'```json\s*\n(.*?)\n```', document, re.S).group(1))


@pytest.fixture(scope='module')
def definition():
    return domain.load_case2_domain_definition()


def check(candidate, definition):
    result = domain.validate_case2_candidate(candidate, definition)
    json.dumps(result, allow_nan=False)
    assert result['physical_validation_status'] == 'not_run'
    return result


def test_nominal_document_has_complete_geometric_domain(nominal, definition):
    result = check(nominal, definition)
    assert result['candidate_valid']
    assert result['status'] == 'valid'
    assert result['failure_reasons'] == []
    assert result['in_domain'] is True
    assert result['validation_complete'] is True
    assert result['deferred_checks'] == []
    assert set(result['base_footprint_provenance']) == set(BASES)
    assert result['candidate']['layout'] == nominal['layout']
    assert result['input_sha256']
    assert all(row['physical_status'] == 'not_run' for row in result['assignment_proposals'])


def test_canonical_immutable_json_roundtrip_and_no_aliases(nominal):
    original = copy.deepcopy(nominal)
    parsed = parse_case2_candidate(nominal)
    nominal['layout']['source_P1']['x'] = 999
    assert parsed.to_dict() == original
    with pytest.raises(FrozenInstanceError):
        parsed.layout[0][1].x = 0
    exported = parsed.to_dict()
    exported['schedule']['batches'][0].append('P7')
    assert parsed.to_dict() == original
    assert parse_case2_candidate(parsed.to_json()).to_json() == parsed.to_json()
    reordered = {key: original[key] for key in reversed(original)}
    reordered = copy.deepcopy(reordered)
    reordered['schedule']['batches'][2].reverse()
    assert parse_case2_candidate(reordered).sha256 == parsed.sha256


def test_p6_fanuc_is_allowed_proposal_not_physical_pass(nominal, definition):
    nominal['allocation']['P6'] = {'robot':'Fanuc', 'grasp_variant':'P6_X_minus_candidate'}
    result = check(nominal, definition)
    assert result['candidate_valid']
    assert result['in_domain'] is True
    assert next(row for row in result['assignment_proposals'] if row['task']=='P6')['physical_status']=='not_run'
    assert 'motion_feasible' not in result


def test_document_outside_table_example(nominal, definition):
    nominal['layout']['source_P7']['x'] = 2.
    result = check(nominal, definition)
    assert not result['candidate_valid'] and result['in_domain'] is False
    assert result['failure_reasons'] == ['resource_footprint_outside_table']
    assert result['failure_details'][0]['resource'] == 'source_P7'


def test_document_precedence_example(nominal, definition):
    nominal['schedule']['batches'][0:2] = [['P2'],['P1']]
    result = check(nominal, definition)
    assert result['failure_reasons'] == ['dag_precedence_violated']
    assert result['failure_details'][0]['predecessor'] == 'P1'
    assert result['failure_details'][0]['task'] == 'P2'


@pytest.mark.parametrize('resource', RESOURCES)
def test_exact_resources_missing_and_extra(nominal, resource):
    del nominal['layout'][resource]
    nominal['layout']['unexpected'] = {'x':0,'y':0,'yaw':0}
    result = domain.validate_case2_candidate(nominal)
    assert result['failure_reasons']==['object_keys_mismatch']
    assert result['failure_details'][0]['missing']==[resource]
    assert result['failure_details'][0]['extra']==['unexpected']


@pytest.mark.parametrize('task', TASKS)
def test_exact_allocation_task_presence(nominal, task):
    del nominal['allocation'][task]
    result = domain.validate_case2_candidate(nominal)
    assert result['failure_reasons']==['object_keys_mismatch']
    assert result['failure_details'][0]['path']=='$.allocation'
    assert result['failure_details'][0]['missing']==[task]


def test_missing_and_duplicate_scheduled_task(nominal):
    nominal['schedule']['batches'][1] = ['P1']
    result = domain.validate_case2_candidate(nominal)
    assert result['failure_reasons']==['task_duplicated_in_batches','task_missing_from_batches']
    assert result['failure_details'][0]['task']=='P1'
    assert result['failure_details'][1]['task']=='P2'


def test_duplicate_inside_batch(nominal):
    nominal['schedule']['batches'][0] = ['P1','P1']
    result = domain.validate_case2_candidate(nominal)
    assert 'task_duplicated_in_batches' in result['failure_reasons']
    assert 'robot_resource_conflict' in result['failure_reasons']


def test_robot_occupied_twice(nominal):
    nominal['schedule']['batches'] = [['P1'],['P2','P4'],['P3'],['P5'],['P6'],['P7']]
    result = domain.validate_case2_candidate(nominal)
    assert result['failure_reasons']==['robot_resource_conflict']
    assert result['failure_details'][0]['robot']=='Fanuc'


def test_predecessor_in_same_batch_is_invalid(nominal, definition):
    nominal['schedule']['batches'] = [['P1'],['P2','P3'],['P4'],['P5'],['P6'],['P7']]
    result = check(nominal, definition)
    assert result['failure_reasons']==['dag_precedence_violated']


@pytest.mark.parametrize('batches', [[],[[]], [['P1','P2','P3']]])
def test_batch_size_and_empty_schedule(nominal, batches):
    nominal['schedule']['batches'] = batches
    result = domain.validate_case2_candidate(nominal)
    assert not result['candidate_valid']
    assert 'schedule_has_no_batches' in result['failure_reasons'] or 'invalid_batch_size' in result['failure_reasons']


@pytest.mark.parametrize('field', ['x','y','yaw'])
@pytest.mark.parametrize('value', [float('nan'),float('inf'),-float('inf'),10**400])
def test_nonfinite_coordinates_are_stable_serializable_rejections(nominal, field, value):
    nominal['layout']['UR5e_base'][field] = value
    result = domain.validate_case2_candidate(nominal)
    assert result['failure_reasons']==['pose_value_not_finite']
    assert result['failure_details'][0]['path']=='$.layout.UR5e_base.'+field
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize('value', [True,False,'0',None,[],{}])
def test_coordinates_require_numbers(nominal, value):
    nominal['layout']['source_P1']['x'] = value
    assert domain.validate_case2_candidate(nominal)['failure_reasons']==['pose_value_not_numeric']


@pytest.mark.parametrize('yaw', [math.pi, -math.pi-1, math.pi+1])
def test_yaw_outside_half_open_domain(nominal, yaw):
    nominal['layout']['Fanuc_base']['yaw'] = yaw
    result = domain.validate_case2_candidate(nominal)
    assert result['failure_reasons']==['resource_yaw_outside_domain']
    assert result['candidate']['layout']['Fanuc_base']['yaw']==yaw


def test_negative_pi_is_allowed_without_wrap(nominal, definition):
    nominal['layout']['Fanuc_base']['yaw'] = -math.pi
    assert check(nominal, definition)['candidate_valid']


@pytest.mark.parametrize('assignment', [{'robot':'Fanuc','grasp_variant':'nominal'}, {'robot':'UR5e','grasp_variant':'unknown'}])
def test_p6_rejects_unregistered_grasp_robot_combination(nominal, definition, assignment):
    nominal['allocation']['P6'] = assignment
    assert check(nominal, definition)['failure_reasons']==['unsupported_assignment_proposal']


def test_rotated_footprint_not_only_center(nominal, definition):
    nominal['layout']['source_P7'].update(x=1.07,y=0.,yaw=0.)
    assert 'resource_footprint_outside_table' in check(nominal, definition)['failure_reasons']
    nominal['layout']['source_P7']['yaw'] = math.pi/2
    assert check(nominal, definition)['candidate_valid']


def test_known_footprints_overlap(nominal, definition):
    nominal['layout']['source_P2'] = nominal['layout']['source_P1'].copy()
    result = check(nominal, definition)
    assert 'resource_footprints_overlap' in result['failure_reasons']
    assert any(row.get('resources')==['source_P1','source_P2'] for row in result['failure_details'])


def test_base_footprints_come_from_existing_mounting_models(nominal, definition):
    assert set(dict(definition.footprints)) == set(RESOURCES)
    nominal['layout']['UR5e_base']['x'] = 2.
    result = check(nominal, definition)
    assert 'resource_footprint_outside_table' in result['failure_reasons']
    assert not result['candidate_valid']


def test_dimensions_are_existing_scene_and_p6_config(definition):
    from thesis.benchmarks.case2_static_scene import build_case2_static_scene
    scene = build_case2_static_scene('v1')
    footprints = dict(definition.footprints)
    support = domain._literal_constant(ROOT/'src/thesis/benchmarks/case2_p6_source_fixture.py','BASE_DIMENSIONS_M')
    for task in TASKS:
        expected = scene['source_stations']['source_'+task]['footprint_dimensions_m']
        if task=='P6':
            expected = [max(a,b) for a,b in zip(expected,support[:2])]
        rectangle = footprints['source_'+task][0]
        assert [rectangle.length,rectangle.width]==expected
    fixture = next(o for o in scene['physical_objects'] if o['name']=='assembly_fixture')
    for actual, box in zip(footprints['assembly_fixture'],fixture['geometry']['boxes']):
        assert [actual.x,actual.y]==box['center_fixture_m'][:2]
        assert [actual.length,actual.width]==box['dimensions_m'][:2]


@pytest.mark.parametrize('text,code', [('{}','object_keys_mismatch'),('{','invalid_json'), ('{"schema":1,"schema":2}','duplicate_json_key'), ('NaN','non_finite_json_number')])
def test_strict_json(text, code):
    assert domain.validate_case2_candidate(text)['failure_reasons']==[code]


def test_invalid_candidate_never_loads_geometry(nominal, monkeypatch):
    def forbidden():
        pytest.fail('Invalid structure must not load geometry')
    monkeypatch.setattr(domain, 'load_case2_domain_definition', forbidden)
    nominal['schedule']['batches'].append(['P1'])
    assert not domain.validate_case2_candidate(nominal)['candidate_valid']


def test_input_configuration_error_is_not_domain_rejection(nominal, monkeypatch):
    def unavailable():
        raise domain.DomainDefinitionError('missing asset')
    monkeypatch.setattr(domain, 'load_case2_domain_definition', unavailable)
    result = domain.validate_case2_candidate(nominal)
    assert result['status']=='configuration_error'
    assert result['in_domain'] is None
    assert result['failure_reasons']==['domain_definition_unavailable']


def test_literal_bridge_does_not_execute_impure_config():
    from types import SimpleNamespace
    text = 'raise RuntimeError("must not execute")\nBASE_DIMENSIONS_M = [1,2,3]\n'
    path = SimpleNamespace(read_text=lambda **kwargs: text)
    assert domain._literal_constant(path,'BASE_DIMENSIONS_M')==[1,2,3]
    text = 'BASE_DIMENSIONS_M = compute_dimensions()\n'
    with pytest.raises(domain.DomainDefinitionError):
        domain._literal_constant(path,'BASE_DIMENSIONS_M')


def test_public_api_valid_and_invalid_do_not_even_import_pybullet(nominal):
    script = '''
import builtins, json, sys
original = builtins.__import__
def guarded(name,*args,**kwargs):
    if name.split('.')[0] in ('pybullet','cadquery','OCP'):
        raise AssertionError('Forbidden physics import: '+name)
    return original(name,*args,**kwargs)
builtins.__import__ = guarded
from thesis.benchmarks.case2_domain import validate_case2_candidate
candidate=json.loads(sys.stdin.read())
result=validate_case2_candidate(candidate)
assert result['candidate_valid'] and result['in_domain'] is True
candidate['layout']['source_P1']['x']=float('nan')
assert validate_case2_candidate(candidate)['in_domain'] is False
assert 'pybullet' not in sys.modules
print('pure preflight verified')
'''
    run=subprocess.run([sys.executable,'-B','-c',script],input=json.dumps(nominal),text=True,capture_output=True,cwd=ROOT)
    assert run.returncode==0,run.stderr
    assert 'pure preflight verified' in run.stdout


@pytest.mark.parametrize('path,value,code', [
    (('schema',), 'unknown', 'unsupported_candidate_schema'),
    (('schedule','mode'), 'arbitrary_times', 'unsupported_schedule_mode'),
    (('schedule','waiting_state'), 'arbitrary_parking', 'unsupported_waiting_state'),
    (('allocation','P6','robot'), 'OtherRobot', 'unknown_robot'),
    (('allocation','P6','grasp_variant'), 12, 'expected_string'),
])
def test_unsupported_structure_and_identifiers(nominal, path, value, code):
    location=nominal
    for key in path[:-1]:
        location=location[key]
    location[path[-1]]=value
    assert domain.validate_case2_candidate(nominal)['failure_reasons']==[code]


@pytest.mark.parametrize('unknown', ['P0','P8',12,None])
def test_unknown_task_in_batches(nominal, unknown):
    nominal['schedule']['batches'][0]=[unknown]
    assert domain.validate_case2_candidate(nominal)['failure_reasons']==['unknown_task']


def test_extra_root_pose_and_allocation_keys_rejected(nominal):
    for path in ((), ('layout','source_P1'), ('allocation','P1')):
        candidate=copy.deepcopy(nominal)
        location=candidate
        for key in path:
            location=location[key]
        location['unrequested']=0
        result=domain.validate_case2_candidate(candidate)
        assert result['failure_reasons']==['object_keys_mismatch']
        assert result['failure_details'][0]['extra']==['unrequested']


def test_known_footprint_exact_boundary_and_strict_overlap(nominal, definition):
    footprints=dict(definition.footprints)
    a,b='source_P3','source_P6'
    box_a,box_b=footprints[a][0],footprints[b][0]
    nominal['layout'][a]={'x':0.,'y':-.5,'yaw':0.}
    nominal['layout'][b]={'x':(box_a.length+box_b.length)/2,'y':-.5,'yaw':0.}
    result=check(nominal,definition)
    assert not any(row.get('resources')==[a,b] for row in result['failure_details'])
    nominal['layout'][b]['x']-=.001
    result=check(nominal,definition)
    assert any(row.get('resources')==[a,b] for row in result['failure_details'])


def test_partial_result_and_failure_order_repeat_exactly(nominal, definition):
    first=check(nominal,definition)
    second=check(json.dumps(nominal),definition)
    assert first==second
    nominal['layout']['source_P2']=nominal['layout']['source_P1'].copy()
    assert check(nominal,definition)==check(nominal,definition)


def test_missing_source_footprint_is_configuration_error(nominal, definition):
    from dataclasses import replace
    broken=replace(definition,footprints=tuple(pair for pair in definition.footprints if pair[0]!='source_P1'))
    result=domain.validate_case2_candidate(nominal,broken)
    assert result['status']=='configuration_error'
    assert result['in_domain'] is None
