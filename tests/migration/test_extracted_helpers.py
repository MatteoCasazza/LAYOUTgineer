"""Offline extraction contracts; real files plus fake queries, never native CAD/physics."""
import ast
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from thesis.simulation.loading import load_private
from thesis.simulation.case2 import home, release, cad_primitives, cad_worker
from thesis.resources import ResourceManager
ROOT = Path(__file__).resolve().parents[2]


def test_extracted_bodies_match_recorded_ast_and_explicit_exceptions():
    report=json.loads((ROOT/'docs/simulation/extraction_map.json').read_text())
    for row in report['symbols']:
        tree=ast.parse((ROOT/row['new']).read_text('utf8'))
        node=next(x for x in tree.body if isinstance(x,(ast.FunctionDef,ast.ClassDef)) and x.name==row['symbol'])
        digest=hashlib.sha256(ast.dump(node,include_attributes=False).encode()).hexdigest()
        assert digest==row['new_ast_sha256']
        if row.get('change','none')=='none':assert digest==row['ast_sha256']


def test_backend_private_home_globals_are_independent():
    path=ROOT/'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py'
    a,b=load_private('_home_a',path),load_private('_home_b',path)
    before=b.base_poses('opposite')
    a.base_poses=lambda name:'local override'
    assert a.load_home_robots.__globals__['base_poses']('opposite')=='local override'
    assert b.base_poses('opposite')==before
    assert home.base_poses('opposite')==before
    assert a.__file__.endswith('home.py')


@pytest.mark.parametrize('penetration,expected',[(0.,'nominal_touch'),(1e-7,'nominal_touch'),(1.00001e-7,'unexpected_penetration')])
def test_existing_contact_threshold_is_exact(penetration,expected):
    assert home.classify_contact('other','Fanuc','L2','P2',penetration)==expected


def test_parent_child_and_structural_pairs_preserve_existing_scope():
    assert home.classify_contact('self','Fanuc','L1','L2',.1,adjacent=True)=='structural_parent_child'
    assert home.classify_contact('self','UR5e','wrist_3_link','robotiq_hande_coupler',.1)=='documented_ur5e_tool_mount'
    assert home.classify_contact('other','UR5e','wrist_3_link','robotiq_hande_coupler',.1)=='unexpected_penetration'


def test_query_results_keep_measured_distances_and_nulls(monkeypatch):
    monkeypatch.setattr(home,'p',SimpleNamespace(getClosestPoints=lambda *a,**kw:[]))
    state={'body':2,'client':0}
    result=home.pair_row(state,state,('a',1),('b',2),'self','Fanuc')
    assert result['minimum_distance_m'] is None
    assert result['contact_count']==0
    assert result['classification']=='clear_within_query'


def test_boolean_audit_both_orders_without_loading_CAD(monkeypatch):
    calls=[]
    def common(a,b):
        calls.append((a,b));return {'reliable':True,'intersection_volume_mm3':0.,'common_valid':True,'IsDone':True}
    monkeypatch.setattr(cad_primitives,'boolean_common',common)
    monkeypatch.setattr(cad_primitives,'shape_bounds',lambda x:[0.,0.,0.])
    a,b=object(),object();r=cad_primitives.audit_pair(a,b)
    assert calls==[(a,b),(b,a)]
    assert r['reliable'] and r['intersection_volume_mm3']==0.
    assert release.cad_decision(r)=='clear'


def test_CAD_file_identity_and_private_compatibility_exports():
    records,hashes=cad_worker.cad_inputs()
    wrapper=load_private('_cad_inputs',ROOT/'scripts/case2/diagnostics/case2_part_pair_cad_worker.py')
    assert wrapper.cad_inputs()==(records,hashes)
    assert len(records)==8 and all(hashes.values())
    assert wrapper.__file__.endswith('cad_worker.py')


def test_compatibility_release_and_lip_are_library_functions():
    release_api=load_private('_release',ROOT/'scripts/case2/diagnostics/case2_exact_goal_release.py')
    lip=load_private('_lip',ROOT/'scripts/case2/diagnostics/check_case2_p1_release_contact.py')
    assert release_api.POLICY=='deterministic_exact_goal_pose'
    assert lip.ReleaseLipRule.__module__=='_lip'
    assert not any('diagnostics' in x for x in (release_api.__file__,lip.__file__))


def test_simulation_resource_boundaries_validate_external_bytes():
    from thesis.simulation.resources import fanuc_sources
    urdf,archive=fanuc_sources()
    manager=ResourceManager()
    assert urdf==manager.resource('fanuc/fanuc_crx_10ia_l.urdf').path
    assert archive==manager.resource('fanuc/visual.zip').path
    assert home.resolve_fanuc_inputs(urdf,archive)==(urdf,archive)



def test_robot_loader_changes_only_location_with_same_byte_model(tmp_path,monkeypatch):
    from thesis.simulation.case2 import robot_loading
    from thesis.benchmarks import industrial_kitting_pybullet as original
    captured=[]
    fake=SimpleNamespace(URDF_USE_SELF_COLLISION_EXCLUDE_PARENT=7,
        loadURDF=lambda path,**kw:captured.append((path,kw)) or 42)
    monkeypatch.setattr(original,'p',fake)
    monkeypatch.chdir(tmp_path)
    robot={'model':'UR5e_HandE','world_transform':np.eye(4).tolist()}
    assert original.load_robot(robot)==42
    assert robot_loading.load_robot(robot)==42
    assert captured[0][1]==captured[1][1]
    assert not Path(captured[0][0]).is_absolute()
    assert Path(captured[1][0]).is_absolute()
    expected=ResourceManager().resource('src/thesis/models/robots/ur5e_hande/urdf/ur5e_hande_kitting.urdf')
    assert Path(captured[1][0])==expected.path


def test_VLM_RCP_block_uses_explicit_context_without_calling_provider():
    from thesis.experiments import case2_vlm_rcp_block_v2 as block
    from thesis.proposers.rcp_resources import build_profile
    assert block.build_profile is build_profile
