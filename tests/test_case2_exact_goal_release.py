"""Explicit diagnostic release policy; unit tests never search IK branches."""
import copy
import json
from pathlib import Path
import runpy
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
D = runpy.run_path(str(ROOT / 'scripts/case2/diagnostics/case2_exact_goal_release.py'))


def cad_result(volume=0):
    order = {'reliable':True,'IsDone':True,'common_valid':True,'intersection_volume_mm3':volume}
    return {'reliable':True,'intersection_volume_mm3':volume,'forward':order.copy(),'reverse':order.copy()}


class CAD:
    metadata = {}
    def __init__(self, answers=None):
        self.answers = answers or {}
        self.calls = []
    def verify_pair(self,pid,moving,obstacle):
        self.calls.append((pid,moving.copy(),obstacle.copy()))
        answer = self.answers.get(pid,cad_result())
        if isinstance(answer,Exception):
            raise answer
        return copy.deepcopy(answer)


class World:
    def __init__(self, part='P3', failure=None, bad_fk=False):
        self.task = {'part':part,'waypoints':{'place':{'world_transform':np.eye(4).tolist()}}}
        self.goal = np.eye(4)
        self.goal[:3,3] = [.2,.3,.4]
        self.installed = ['P0','P1','P2']
        self.scene = {'goal_transforms':{pid:np.eye(4).tolist() for pid in self.installed}}
        self.api = SimpleNamespace(pose_error=lambda a,b:{'position_error_m':float(np.linalg.norm(np.array(a)[:3,3]-np.array(b)[:3,3])), 'orientation_error_rad':0.},
                                   fk_valid=lambda residual:not bad_fk)
        self.failure = failure
        self.calls = []
        self.active = {'body':0}
        self.loaded = {'object_ids':{},'object_types':{}}
    def reset(self,phase):
        self.calls.append(('reset',phase))
    def check(self,q,phase,allow_contact,attachment=None,closed=False):
        self.calls.append((phase,allow_contact,closed,list(q)))
        tcp = np.eye(4)
        pose = tcp@attachment if phase=='carried' else self.goal.copy()
        issues, env = [], []
        if phase=='carried' and q[0]==.1:
            env = [{'pair':[self.task['part'],'P2'],'classification':'CAD_volumetric_collision','intersection_volume_mm3':.0074}]
            issues = copy.deepcopy(env)
        if self.failure=='before' and phase=='carried' and .08<q[0]<.1:
            env = [{'pair':[self.task['part'],'P2'],'classification':'CAD_volumetric_collision','intersection_volume_mm3':.001}]
            issues = copy.deepcopy(env)
        if self.failure in ('robot','tool','passive') and phase=='carried' and q[0]==.1:
            issue = {'category':'robot_environment','object':'P2','links':['arm','P2']} if self.failure=='robot' else {'category':'robot_environment','object':self.task['part'],'links':['tool',self.task['part']]}
            if self.failure=='passive':
                issue = {'pair':['other_HOME/L6',self.task['part']],'classification':'other_robot_part_collision'}
                env.append(copy.deepcopy(issue))
            issues.append(issue)
        if self.failure=='post_robot' and phase=='released':
            issues.append({'category':'robot_environment','links':['tool','P2']})
        limits = not (self.failure=='limits' and q[0]==.1)
        return {'TCP_world':tcp.tolist(),'joints_rad':list(q),'within_limits':limits,'collision_free':not issues and limits,
            'piece_state':{'part_world_transform':pose.tolist(),'holding_part':phase=='carried','installed_parts':self.installed,
                'part_at_nominal_goal':phase=='released','tool_state':{'closed':closed},'allow_tool_part_contact':allow_contact},
            'collisions':{'collision_free':not issues and limits,'unexpected':issues,'contacts':[],
                'self_collision':{'unexpected_pairs':[],'pairs':[]},'part_environment':{'unexpected':env,
                'CAD_reference_contacts':[{'pair':['P3',pid],'classification':'nominal_part_seating_CAD_reference'} for pid in self.installed] if phase=='released' else []}}}


def edge(world=None,cad=None,end='place'):
    world = world or World()
    attachment = np.eye(4)
    attachment[2,3] = -1.44e-8
    start = {'name':'pre_place','joint_solution':[0.]*6}
    finish = {'name':end,'joint_solution':[.1]+[0.]*5}
    return D['validate_edge'](world,start,finish,attachment,cad=cad or CAD())


def test_nominal_release_exact_goal_open_tool_and_separate_carried_witness():
    world, cad = World(), CAD()
    result = edge(world,cad)
    assert result['segment_ok']
    assert len(result['samples'])==11
    event = result['boundary_event']
    assert event['event']=='deterministic_exact_goal_pose'
    assert event['executed'] and event['post_release_pass']
    assert not event['pre_release_carried_snapshot']['collision_free']
    assert event['pre_release_carried_snapshot']['collisions']['unexpected'][0]['intersection_volume_mm3']>0
    assert event['pre_release_transported_world_m']!=event['exact_manifest_goal_world_m']
    assert event['snapshot']['piece_state']['part_world_transform']==world.goal.tolist()
    assert event['snapshot']['piece_state']['tool_state']['closed'] is False
    assert event['snapshot']['piece_state']['allow_tool_part_contact'] is False
    assert event['snapshot']['collisions']['part_environment']['CAD_reference_contacts']==[]
    assert world.calls[-1][:3]==('released',False,False)
    assert all(s['object_phase']=='carried' for s in result['samples'][:-1])
    assert [call[0] for call in cad.calls]==['P0','P1','P2']
    for _,moving,_ in cad.calls:
        np.testing.assert_array_equal(moving,world.goal)


def test_positive_collision_before_event_never_releases():
    world, cad = World(failure='before'), CAD()
    result = edge(world,cad)
    assert not result['segment_ok']
    assert result['first_failed_sample']['alpha']<1
    assert result['boundary_failure_reason']=='collision_before_release_event'
    assert 'boundary_event' not in result
    assert not any(c[0]=='released' for c in world.calls)
    assert not cad.calls


@pytest.mark.parametrize('pid',['P0','P1','P2'])
def test_positive_volume_at_goal_is_fail_for_every_named_pair(pid):
    result = edge(cad=CAD({pid:cad_result(.000001)}))
    assert not result['segment_ok']
    event = result['boundary_event']
    assert event['executed']
    assert event['snapshot']['post_release_named_CAD'][pid]['decision']=='collision'
    assert result['first_failed_sample']['collisions']['unexpected'][0]['intersection_volume_mm3']>0


@pytest.mark.parametrize('pid',['P0','P1','P2'])
@pytest.mark.parametrize('failure',[RuntimeError('CAD unavailable'),{'reliable':False,'intersection_volume_mm3':None}])
def test_cad_error_or_indeterminate_at_goal_remains_unresolved(pid,failure):
    result = edge(cad=CAD({pid:failure}))
    assert not result['segment_ok']
    assert result['boundary_event']['snapshot']['post_release_named_CAD'][pid]['decision']=='unresolved'
    assert result['first_failed_sample']['collisions']['unexpected'][0]['classification']=='unresolved_concave_part_environment'


@pytest.mark.parametrize('failure',['robot','tool','passive','limits'])
def test_endpoint_robot_tool_passive_and_joint_gate_remains_blocking(failure):
    world,cad = World(failure=failure),CAD()
    result = edge(world,cad)
    assert not result['segment_ok']
    assert not result['boundary_event']['executed']
    assert result['boundary_failure_reason']=='PLACE_robot_joint_or_FK_gate_failed'
    assert not cad.calls
    assert not any(c[0]=='released' for c in world.calls)


def test_fk_failure_blocks_event():
    result = edge(World(bad_fk=True))
    assert not result['segment_ok']
    assert not result['boundary_event']['executed']
    assert result['first_failed_sample']['collisions']['unexpected'][0]['category']=='PLACE_FK'


def test_post_release_robot_collision_is_not_overridden_by_zero_cad():
    result = edge(World(failure='post_robot'))
    assert not result['segment_ok']
    assert result['boundary_event']['snapshot']['collisions']['unexpected']==[{'category':'robot_environment','links':['tool','P2']}]


def test_policy_general_for_other_parts_without_p3_pair_exemptions():
    cad=CAD()
    result=edge(World(part='P5'),cad)
    assert result['segment_ok']
    assert result['boundary_event']['snapshot']['post_release_named_CAD']=={}
    assert not cad.calls


def test_nonrelease_waypoint_uses_original_carried_collision_checks():
    world=World()
    result=edge(world,end='retreat_place')
    assert not result['segment_ok']
    assert 'boundary_event' not in result
    assert result['first_failed_sample']['collisions']['unexpected'][0]['intersection_volume_mm3']>0


def test_exact_cad_cache_separates_goal_and_transport_and_pair():
    worker=CAD()
    cache=D['NamedCADCache'](worker)
    actual=np.eye(4)
    actual[2,3]=-1.44e-8
    for _ in range(2):
        cache.verify_pair('P2',actual,np.eye(4))
    cache.verify_pair('P2',np.eye(4),np.eye(4))
    cache.verify_pair('P1',np.eye(4),np.eye(4))
    assert len(worker.calls)==3
    assert cache.stats()['cache_hits']==1


def test_false_boolean_validity_cannot_clear_goal():
    answer=cad_result()
    answer['reverse']['common_valid']=False
    result=edge(cad=CAD({'P2':answer}))
    assert not result['segment_ok']
    assert result['boundary_event']['snapshot']['post_release_named_CAD']['P2']['decision']=='unresolved'


def test_saved_recorded_edge_passes_only_after_explicit_release():
    path=ROOT / 'results/case2/sampled_joint_path/p3_exact_goal_release_edge_report.json'
    if not path.exists():
        pytest.skip('Run targeted release replay first')
    report=json.loads(path.read_text())
    result=report['fallback_edge']
    assert result['segment_ok'] and len(result['samples'])==11
    event=result['boundary_event']
    assert event['executed'] and event['post_release_pass']
    assert event['pre_release_carried_snapshot']['CAD_P3_P2_fallback']['decision']=='collision'
    assert event['pre_release_carried_snapshot']['CAD_P3_P2_fallback']['CAD']['intersection_volume_mm3']>0
    assert event['snapshot']['piece_state']['part_world_transform']==report['nominal_goal_P3_world_m']
    for pid in ('P0','P1','P2'):
        audit=event['snapshot']['post_release_named_CAD'][pid]
        assert audit['decision']=='clear'
        assert audit['CAD']['intersection_volume_mm3']==0
    for old,new in zip(report['samples'],result['samples']):
        assert old['joints_rad']==new['joints_rad']
        assert old['TCP_world_m']==new['TCP_world']
    assert report['all_carried_witnesses_collision_free'] is False
    assert report['pre_event_intermediate_samples_pass'] is True
    assert report['CAD_statistics']['CAD_verifications']==10
    assert report['CAD_statistics']['completed_boolean_operations']==20
    assert report['protected_inputs_unchanged']
    assert report['source_report_unchanged']
    assert report['temporary_directory_removed']
