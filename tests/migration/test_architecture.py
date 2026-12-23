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


def implementation_path(path):
    tree=ast.parse(path.read_text('utf-8-sig'))
    for node in tree.body:
        if isinstance(node,ast.Assign) and isinstance(node.value,ast.Call):
            call=node.value
            if isinstance(call.func,ast.Attribute) and call.func.attr=='import_module' and call.args and isinstance(call.args[0],ast.Constant):
                return Path(importlib.import_module(call.args[0].value).__file__)
    return path


def definition_hashes(path):
    tree=ast.parse(implementation_path(path).read_text('utf-8-sig'))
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


@pytest.mark.parametrize('row',[r for r in MODULE_MAP if r['kind'] in ('relocated','preserved_owner_alias')],ids=lambda row:row['new'])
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


@pytest.mark.parametrize('row',[r for r in MODULE_MAP if r['kind']=='pinned_definition_exports'])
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


@pytest.mark.parametrize('method,oldpath,newmodule,function,config',[
    ('random','src/thesis/optimization/random_search.py','thesis.optimization.strategies.random','run_random_search',{}),
    ('ga','src/thesis/optimization/genetic_search.py','thesis.optimization.strategies.genetic','run_genetic_search',
     dict(population_size=3,tournament_size=2,mutation_probability=.5,mutation_fraction=.1)),
    ('vlm','src/thesis/optimization/vlm_search.py','thesis.optimization.strategies.vlm','run_vlm_search',
     dict(batch_size=3,top_k=2,max_failed=2)),
])
def test_exact_search_records_callbacks_and_rng_draws_against_baseline(method,oldpath,newmodule,function,config):
    import copy
    import random
    class Problem:
        def __init__(self):self.trace=[];self.search_space=self
        def sample_candidate(self,rng):
            value=rng.random();self.trace.append(('sample',value));return {'x':value}
        def evaluate(self,candidate):
            self.trace.append(('evaluate',copy.deepcopy(candidate)))
            return {'objective':candidate['x']**2 if candidate['x']>.2 else None,'fixture_only':True}
        def objective_value(self,evaluation):return evaluation['objective']
        def crossover(self,a,b,rng):
            draw=rng.random();self.trace.append(('crossover',draw));return {'x':draw*a['x']+(1-draw)*b['x']}
        def mutate(self,candidate,rng,*,mutation_probability,mutation_fraction):
            draw=rng.random();self.trace.append(('mutation',draw));child=copy.deepcopy(candidate)
            if draw<mutation_probability:
                delta=rng.gauss(0,mutation_fraction);self.trace.append(('delta',delta));child['x']+=delta
            return child
    class Proposer:
        def __init__(self):self.calls=[]
        def proposals(self,count,seed):
            rng=random.Random(seed)
            return [{'candidate':{'x':rng.random()},'metadata':{'fixture_only':True}} for _ in range(count)]
        def propose_initial(self,*,problem,count,seed):
            self.calls.append(('initial',count,seed));return self.proposals(count,seed)
        def propose_refined(self,*,problem,parents,failed,generation,count,seed):
            self.calls.append(('refined',copy.deepcopy(parents),copy.deepcopy(failed),generation,count,seed))
            return self.proposals(count,seed+generation)
    scope={};exec(BASELINE['modules'][oldpath]['source'],scope)
    snapshots=[]
    for run in [scope[function],getattr(importlib.import_module(newmodule),function)]:
        problem=Problem();proposer=Proposer();evaluations=[];checkpoints=[];kwargs=dict(config)
        if method=='vlm':kwargs['proposer']=proposer
        if method=='random':kwargs['on_checkpoint']=checkpoints.append
        result=run(problem,budget=8,seed=7,on_evaluation=evaluations.append,**kwargs)
        assert len(result['records'])==8
        snapshots.append((result,problem.trace,proposer.calls,evaluations,checkpoints))
    assert snapshots[0]==snapshots[1]


def test_provider_transport_has_no_benchmark_or_proposer_dependency():
    tree=ast.parse(implementation_path(ROOT/'src/thesis/providers/gemini.py').read_text('utf-8-sig'))
    assert not any(isinstance(n,ast.ImportFrom) and n.module and n.module.startswith(('thesis.benchmarks','thesis.proposers','thesis.evaluator')) for n in ast.walk(tree))


def test_current_identity_includes_canonical_implementation_files():
    from thesis.benchmarks import case2_cycle_checkpoint as store
    class FixtureBackend:pass
    ledger=SimpleNamespace(task=SimpleNamespace(limit=7),candidate=SimpleNamespace(limit=9))
    value=store.identity({},dict(input_sha256='fixture'),dict(sha256='fixture'),7,{},ledger,FixtureBackend)
    for package in ['core','geometry','kinematics','planning','optimization/strategies','providers',
                    'benchmarks/industrial_kitting','benchmarks/dual_robot_assembly']:
        paths=list((ROOT/'src/thesis'/package).rglob('*.py'));assert paths
        for path in paths:assert value['runtime_sha256'][str(path)]==hashlib.sha256(path.read_bytes()).hexdigest()



def test_transform_api_preserves_pinned_owner_bytes_and_callable_identity():
    from thesis.geometry import transforms
    from thesis.kinematics import ur5e_kinematics as owner
    expected=BASELINE['modules']['src/thesis/kinematics/ur5e_kinematics.py']['file_sha256']
    assert hashlib.sha256(Path(owner.__file__).read_bytes()).hexdigest()==expected
    for name in transforms.__all__:assert getattr(transforms,name) is getattr(owner,name)
