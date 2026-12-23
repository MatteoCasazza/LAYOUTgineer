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
