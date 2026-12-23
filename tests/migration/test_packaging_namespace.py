"""Current/legacy import contracts and safe base CLI; no native/API work."""
import importlib
import json
import pickle
import pytest
from layoutgineer.cli import main


@pytest.mark.parametrize('name',[
    'core.interfaces','core.results','optimization.registry','persistence.serialization',
    'benchmarks.dual_robot_assembly.candidate','geometry.transforms','providers.images',
])
@pytest.mark.parametrize('order',['legacy_first','current_first'])
def test_namespaces_share_module_and_patch_identity(name,order,monkeypatch):
    names=['thesis.'+name,'layoutgineer.'+name]
    if order=='current_first':names.reverse()
    first,second=[importlib.import_module(n) for n in names]
    assert first is second
    sentinel=object();monkeypatch.setattr(first,'_phase4e_probe',sentinel,raising=False)
    assert second._phase4e_probe is sentinel


def test_candidate_pickle_class_identity_is_preserved():
    from layoutgineer.benchmarks.dual_robot_assembly.candidate import PlanarPose
    from thesis.benchmarks.case2_candidate import PlanarPose as old
    value=PlanarPose(.1,.2,-.3)
    assert old is PlanarPose and type(pickle.loads(pickle.dumps(value))) is old


def test_cli_benchmarks_reports_limits(capsys):
    assert main(['benchmarks'])==0
    rows=json.loads(capsys.readouterr().out)['benchmarks']
    assert {row['id'] for row in rows}=={'industrial-kitting','dual-robot-assembly'}
    assert 'complete cycle unqualified' in rows[1]['qualification']


def test_cli_version(capsys):
    with pytest.raises(SystemExit) as exc:main(['--version'])
    assert exc.value.code==0 and capsys.readouterr().out.strip()=='0.1.0.dev0'


def test_unknown_campaign_command_is_not_exposed():
    with pytest.raises(SystemExit) as exc:main(['resume'])
    assert exc.value.code==2



def test_trusted_legacy_pickle_fixture_remains_readable():
    import hashlib
    from pathlib import Path
    fixture=Path(__file__).resolve().parents[1]/'fixtures/packaging/legacy_pose.json'
    row=json.loads(fixture.read_text('utf-8'));raw=bytes.fromhex(row['payload_hex'])
    assert hashlib.sha256(raw).hexdigest()==row['sha256']
    # Only this repository-created synthetic fixture is unpickled, never input data.
    value=pickle.loads(raw)
    from layoutgineer.benchmarks.dual_robot_assembly.candidate import PlanarPose
    assert type(value) is PlanarPose and [value.x,value.y,value.yaw]==row['expected']


def test_current_owned_classes_have_current_namespace():
    from layoutgineer.benchmarks.dual_robot_assembly.candidate import PlanarPose
    from layoutgineer.core.results import validate_optimization_result
    assert PlanarPose.__module__.startswith('layoutgineer.')
    assert validate_optimization_result.__module__.startswith('layoutgineer.')


def test_pinned_numerical_owner_remains_historical():
    from layoutgineer.kinematics import ur5e_kinematics as current
    from thesis.kinematics import ur5e_kinematics as old
    assert current is old and current.__name__=='thesis.kinematics.ur5e_kinematics'



def test_configuration_precedence_and_file_relative_paths(tmp_path):
    from layoutgineer.configuration import load_configuration
    path=tmp_path/'run.json';path.write_text(json.dumps(dict(schema='layoutgineer_run_config_v1',seed=1,budget=2,protocol='draft-v1',output='result.json')),encoding='utf-8')
    config=load_configuration(path,environ={'LAYOUTGINEER_SEED':'7'},overrides={'budget':3},require_experiment=True)
    assert config['values']['seed']==7 and config['origins']['seed']=='environment'
    assert config['values']['budget']==3 and config['origins']['budget']=='cli'
    assert config['values']['output']==str((tmp_path/'result.json').resolve())
    assert config['values']['method']=='random' and config['origins']['method']=='default'


@pytest.mark.parametrize('bad',[{'seed':True},{'budget':0},{'budget':False},{'provider':{'api_key':'not-a-real-secret'}},{'provider':{'temperature':float('nan')}}])
def test_current_configuration_rejects_bad_types_and_credentials(bad):
    from layoutgineer.configuration import load_configuration
    with pytest.raises(ValueError) as exc:load_configuration(environ={},overrides=bad)
    assert 'not-a-real-secret' not in str(exc.value)


def test_plan_requires_explicit_experiment_inputs():
    from layoutgineer.configuration import load_configuration
    with pytest.raises(ValueError,match='explicit seed'):load_configuration(environ={},require_experiment=True)


def test_duplicate_configuration_is_rejected(tmp_path):
    from layoutgineer.configuration import load_configuration
    path=tmp_path/'bad.json';path.write_text('{"schema":"layoutgineer_run_config_v1","seed":1,"seed":2}',encoding='utf-8')
    with pytest.raises(ValueError,match='Duplicate'):load_configuration(path,environ={})


def test_new_contract_is_draft_and_locator_changes_do_not_change_identity(tmp_path):
    from layoutgineer.configuration import load_configuration
    from layoutgineer.contracts import plan_contract
    from layoutgineer.cli import resource_manifest
    first=load_configuration(environ={},overrides=dict(seed=7,budget=3,protocol='layoutgineer-preview-v1',output=str(tmp_path/'a.json')),require_experiment=True)
    second=load_configuration(environ={},overrides=dict(seed=7,budget=3,protocol='layoutgineer-preview-v1',output=str(tmp_path/'b.json')),require_experiment=True)
    a=plan_contract(first,resource_manifest());b=plan_contract(second,resource_manifest())
    assert a['identity_sha256']==b['identity_sha256'] and a['locators']!=b['locators']
    assert a['execution_qualified'] is False and a['historical_resume_compatible'] is False
    assert any(k.startswith('layoutgineer/') for k in a['identity']['source_sha256'])
    assert any(k.startswith('thesis/') for k in a['identity']['source_sha256'])


def test_installed_offline_example_preserves_nulls_and_protects_output(tmp_path):
    from layoutgineer.examples import offline_checkpoint
    output=tmp_path/'example';receipt=offline_checkpoint(output)
    assert receipt['next_draws_equal'] and receipt['completed_evaluations']==0 and receipt['budget']==3
    state=json.loads((output/'checkpoint.json').read_text('utf-8'));assert all(state[k] is None for k in ('M','A','J'))
    with pytest.raises(FileExistsError):offline_checkpoint(output)


def test_cli_plan_is_exclusive_and_never_qualified(tmp_path,capsys,monkeypatch):
    for key in ('LAYOUTGINEER_SEED','LAYOUTGINEER_BUDGET','LAYOUTGINEER_OUTPUT','LAYOUTGINEER_PROTOCOL'):monkeypatch.delenv(key,raising=False)
    output=tmp_path/'plan.json'
    arguments=['plan','--seed','7','--budget','3','--protocol','layoutgineer-preview-v1','--output',str(output)]
    assert main(arguments)==0
    assert json.loads(output.read_text('utf-8'))['execution_qualified'] is False
    before=output.read_bytes()
    with pytest.raises(SystemExit) as exc:main(arguments)
    assert exc.value.code==2 and output.read_bytes()==before


def test_cli_candidate_is_deterministic_without_feasibility_claim(capsys):
    from pathlib import Path
    import tempfile
    with tempfile.TemporaryDirectory() as name:
        a=Path(name)/'a.json';b=Path(name)/'b.json'
        args=['candidate','sample','--benchmark','industrial-kitting','--seed','7']
        assert main(args+['--output',str(a)])==0 and main(args+['--output',str(b)])==0
        first=json.loads(a.read_text('utf-8'));second=json.loads(b.read_text('utf-8'))
        assert first==second and first['fixture_only'] is True
        assert 'objective' not in first and 'scope' in first
        status=main(['validate-layout',str(a),'--benchmark','industrial-kitting'])
        assert status in (0,1)
        assert 'no IK' in json.loads(capsys.readouterr().out)['scope']


def test_cli_result_inspection_only_emits_allowed_fields(tmp_path,capsys):
    path=tmp_path/'fixture.json';path.write_text(json.dumps(dict(fixture_only=True,J=None,provider_private='must-not-be-emitted')),encoding='utf-8')
    assert main(['inspect-result',str(path)])==0
    row=json.loads(capsys.readouterr().out)
    assert row['fields']=={'J':None,'fixture_only':True} and 'provider_private' not in str(row)



def test_runtime_preparation_refuses_original_base_environment(tmp_path,monkeypatch):
    import sys
    from layoutgineer.installation import prepare_runtime,InstallationError
    monkeypatch.setattr(sys,'prefix',sys.base_prefix)
    with pytest.raises(InstallationError,match='dedicated venv'):prepare_runtime(tmp_path)
    assert list(tmp_path.iterdir())==[]


def test_runtime_exact_write_never_overwrites(tmp_path):
    from layoutgineer.installation import _write_exact,InstallationError
    path=tmp_path/'owned';_write_exact(path,b'first');before=path.stat().st_mtime_ns
    _write_exact(path,b'first');assert path.stat().st_mtime_ns==before
    with pytest.raises(InstallationError):_write_exact(path,b'different')
    assert path.read_bytes()==b'first'



def test_case2_cli_never_uses_implicit_downloads(tmp_path,monkeypatch,capsys):
    monkeypatch.delenv('LAYOUTGINEER_RCP_CONTRACT',raising=False)
    with pytest.raises(SystemExit) as exc:main(['validate-layout',str(tmp_path/'not-read.json'),'--benchmark','dual-robot-assembly'])
    assert exc.value.code==2 and 'no Downloads fallback' in capsys.readouterr().err



def test_cli_optional_dependency_error_is_explicit(monkeypatch,capsys,tmp_path):
    import layoutgineer.cli as cli
    def missing():raise ModuleNotFoundError("Missing numerical extra",name='numpy')
    monkeypatch.setattr(cli,'_problem',missing)
    with pytest.raises(SystemExit) as exc:cli.main(['candidate','sample','--benchmark','industrial-kitting','--seed','7','--output',str(tmp_path/'not-created.json')])
    assert exc.value.code==2 and 'Missing optional dependency numpy' in capsys.readouterr().err
    assert not (tmp_path/'not-created.json').exists()
