"""Structural contracts and frozen-body characterization; offline only."""
import ast
import hashlib
import importlib
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from thesis.core.interfaces import OptimizationProblem
from thesis.core import results
from thesis.optimization import registry

ROOT=Path(__file__).resolve().parents[2]
BASELINE=json.loads((ROOT/'tests/fixtures/architecture/phase4d_baseline.json').read_text('utf-8'))


def definition_hashes(path):
    tree=ast.parse(path.read_text('utf-8-sig'))
    return {n.name:hashlib.sha256(ast.dump(n,include_attributes=False).encode()).hexdigest()
            for n in tree.body if isinstance(n,(ast.ClassDef,ast.FunctionDef))}


def test_common_result_validator_is_original_body_and_export():
    expected=BASELINE['modules']['src/thesis/optimization/registry.py']['definitions']['validate_optimization_result']
    assert definition_hashes(ROOT/'src/thesis/core/results.py')['validate_optimization_result']==expected
    assert registry.validate_optimization_result is results.validate_optimization_result
    assert registry.REQUIRED_RESULT_KEYS is results.REQUIRED_RESULT_KEYS


def test_common_protocol_does_not_require_a_candidate_schema_or_sampler():
    class VLMOnly:
        def evaluate(self,candidate):return {'objective':None}
        def objective_value(self,evaluation):return evaluation['objective']
    assert isinstance(VLMOnly(),OptimizationProblem)
    assert not isinstance(object(),OptimizationProblem)


@pytest.mark.parametrize('bad',['type','missing','method','seed','budget','records'])
def test_result_validation_retains_existing_rejections(bad):
    value=dict(method='random',seed=7,budget=2,records=[{},{}],best_candidate=None,
               best_evaluation=None,best_objective=None,best_evaluation_index=None)
    if bad=='type':value=[]
    elif bad=='missing':value.pop('records')
    elif bad=='records':value['records'].pop()
    else:value[bad]='wrong'
    with pytest.raises((TypeError,RuntimeError)):results.validate_optimization_result(value,method='random',seed=7,budget=2)


def test_all_infeasible_result_keeps_nulls_and_budget():
    value=dict(method='random',seed=7,budget=2,records=[{},{}],best_candidate=None,
               best_evaluation=None,best_objective=None,best_evaluation_index=None)
    assert results.validate_optimization_result(value,method='random',seed=7,budget=2) is None
    assert value['best_objective'] is None and len(value['records'])==2


def test_case2_serializer_contract_is_identical_without_case1_dependency():
    from thesis.benchmarks import case2_candidate
    from thesis.persistence.serialization import canonical_json_bytes
    value={'z':None,'text':'café','a':[-0.0,1.2345678901234567]}
    assert case2_candidate.canonical_json_bytes is canonical_json_bytes
    assert canonical_json_bytes(value)==json.dumps(value,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode('utf-8')
    tree=ast.parse((ROOT/'src/thesis/benchmarks/case2_candidate.py').read_text('utf-8-sig'))
    assert not any(isinstance(n,ast.ImportFrom) and n.module=='thesis.experiments.industrial_kitting_visual_input' for n in ast.walk(tree))


MODULE_MAP=json.loads((ROOT/'docs/architecture/phase4d/module_map.json').read_text('utf-8'))


def module_name(path):
    return path.removeprefix('src/').removesuffix('.py').replace('/','.')


@pytest.mark.parametrize('row',[r for r in MODULE_MAP if r['kind']!='partial_extraction'],ids=lambda row:row['new'])
def test_compatibility_paths_share_module_objects_and_patches(row,monkeypatch):
    old=importlib.import_module(module_name(row['old']));new=importlib.import_module(module_name(row['new']))
    assert old is new
    marker=object();monkeypatch.setattr(old,'_phase4d_alias_probe',marker,raising=False)
    assert new._phase4d_alias_probe is marker


@pytest.mark.parametrize('row',[row for row in MODULE_MAP if row['kind']=='relocated'],ids=lambda row:row['new'])
def test_relocated_algorithm_and_benchmark_bodies_are_frozen(row):
    observed=definition_hashes(ROOT/row['new'])
    for name,path in row.get('extracted_definitions',{}).items():observed[name]=definition_hashes(ROOT/path)[name]
    assert observed==BASELINE['modules'][row['old']]['definitions']


@pytest.mark.parametrize('row',[r for r in MODULE_MAP if r['kind']=='partial_extraction'])
def test_transform_extraction_preserves_fk_and_each_original_body(row):
    combined=definition_hashes(ROOT/row['old']);moved=definition_hashes(ROOT/row['new'])
    combined.update(moved)
    assert combined==BASELINE['modules'][row['old']]['definitions']


@pytest.mark.parametrize('joints',[[0.]*6,[.1,-.2,.3,-.4,.5,-.6],[3.141592653589793,-1.57,0.,.75,-.25,2.]])
def test_fk_outputs_identical_to_frozen_source_bit_for_bit(joints):
    from thesis.kinematics import ur5e_kinematics as current
    scope={};exec(BASELINE['modules']['src/thesis/kinematics/ur5e_kinematics.py']['source'],scope)
    for name in ['forward_kinematics_tool0','forward_kinematics_tcp','forward_kinematics_ee_link']:
        before=scope[name](joints);after=getattr(current,name)(joints)
        assert before.dtype==after.dtype and before.shape==after.shape and before.tobytes()==after.tobytes()


def test_case2_geometry_does_not_import_case1_domain():
    tree=ast.parse((ROOT/'src/thesis/benchmarks/case2_domain.py').read_text('utf-8-sig'))
    assert not any(isinstance(n,ast.ImportFrom) and n.module=='thesis.benchmarks.industrial_kitting_domain' for n in ast.walk(tree))
