import sys,copy,math
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import offline_world_inverse_v1 as r

@pytest.fixture(autouse=True)
def no_external(monkeypatch):
 from google import genai
 import pybullet
 def no(*a,**kw):pytest.fail('real API/IK/physics forbidden')
 monkeypatch.setattr(genai,'Client',no)
 for n in ('connect','loadURDF','calculateInverseKinematics','stepSimulation'):monkeypatch.setattr(pybullet,n,no)


def region():
 # Two disconnected unit rectangles, same y; nontrivial area-CDF prefix.
 pieces=[dict(left=0.,right=1.,low=('line',0.,0.),high=('line',0.,1.),area=1.),dict(left=2.,right=3.,low=('line',0.,0.),high=('line',0.,1.),area=1.)]
 return dict(pieces=pieces,area=2.,trace={'components':[[0],[1]]})

@pytest.mark.parametrize('point',[(.25,.4),(2.75,.1),(2.,.7)])
def test_area_inverse_disconnected_roundtrip(point):
 reg=region();uv,trace=r.inverse_point(reg,point);actual,selection=r.D.curved.choose(reg,*uv)
 assert math.dist(actual,point)<1e-10 and trace[-1]['roundtrip_XY_m']<1e-10
 assert selection['component']==(0 if point[0]<1 else 1)

@pytest.mark.parametrize('point',[(1.5,.4),(.25,1.),(-.1,.5)])
def test_no_snap_outside_or_halfopen_boundary(point):
 with pytest.raises(ValueError):r.inverse_point(region(),point)


def test_four_categories_and_measured_collateral():
 m=dict(target_XY_m=.0005,target_yaw_rad=.0005,other_max_XY_m=0.,other_max_yaw_rad=0.)
 assert r.classify(False,m,True).startswith('1_')
 assert r.classify(True,None,True).startswith('2_')
 assert r.classify(True,m,False).startswith('2_')
 assert r.classify(True,m,True).startswith('4_')
 m['other_max_XY_m']=.87
 assert r.classify(True,m,True).startswith('3_')


def test_metrics_wrap_and_missing():
 base={n:dict(x=0.,y=0.,yaw=math.pi-.001) for n in r.D.SOURCES};new=copy.deepcopy(base)
 new['source_P7']['y']=.87;new['source_P1']['yaw']=-math.pi+.001
 m=r.metric(new,base,'source_P1');assert m['other_max_XY_m']==.87 and m['target_yaw_rad']==pytest.approx(.002)
 assert r.metric({},base,'source_P1') is None


def test_real_decoder_inverse_own_layout_and_local_target():
 path=ROOT/'results/case2/sv2/base/generation_002/proposal_003'
 rec=r.read(path/'proposal.json');raw=rec['genotype'];desired=copy.deepcopy(rec['candidate']['layout'])
 for dx in (0.,.01):
  target=copy.deepcopy(desired);target['source_P7']['x']+=dx
  if not r.D.old.pilot.preflight(dict(rec['candidate'],layout=target),r.D.old.inputs()[0])['in_domain']:continue
  inverse,construction,trace=r.inverse_layout(raw,target)
  unpatched=r.D.decode(inverse,'random','test_ordinary_final_decode')
  m=r.metric(unpatched['candidate']['layout'],target,'source_P7')
  assert r.classify(True,m,unpatched['admitted'])=='4_encoded_correctly'
  assert m['max_XY_m']<1e-8 and len(trace)==7
  assert inverse['order_id']==raw['order_id']
  for n in r.D.FIXED:assert unpatched['candidate']['layout'][n]==desired[n]
  second,_,_=r.inverse_layout(raw,target);assert second==inverse


def test_targets_outside_domain_and_hashes_before_decode(tmp_path,monkeypatch):
 path=ROOT/'results/case2/sv2/base/generation_002/proposal_003';rec=r.read(path/'proposal.json')
 desired=copy.deepcopy(rec['candidate']['layout']);desired['source_P1']['x']=100.
 target=dict(id='outside',method='base',resource='source_P1',axis='x',delta=100.,desired=desired,desired_sha256=r.fingerprint(desired))
 anchor=dict(genotype=rec['genotype'],candidate=rec['candidate'],candidate_sha256=rec['candidate_sha256'],slot='base/g2/s3')
 def forbidden(*a,**kw):pytest.fail('out-of-domain must be classified before inverse/decode')
 monkeypatch.setattr(r.D,'decode',forbidden)
 result=r.attempt(tmp_path,target,anchor)
 assert result['classification']=='1_target_out_of_domain' and result['decoder_calls']==0
 assert result['desired_sha256']==r.fingerprint(desired) and result['direct'] is None


def test_preregistered_tolerances_and_finite_inverse_caps():
 assert r.XY_TOL==.001 and r.YAW_TOL==.001 and r.JUMP==.1
 assert r.D.curved.CAPS['inversion_iterations']==64


def test_frozen_cohort_exact_targets_and_own_order():
 c=r.read(r.DEFAULT/'preregistration.json');anchors={a['method']:a for a in r.read(r.DEFAULT/'anchors.json')}
 assert c['target_count']==336 and c['max_total_decoder_calls']==1011
 assert len({t['id'] for t in c['targets']})==336
 for t in c['targets']:
  a=anchors[t['method']];baseline=a['candidate']['layout'];desired=t['desired']
  assert r.fingerprint(desired)==t['desired_sha256']
  assert all(desired[n]==baseline[n] for n in r.D.FIXED)
  assert all(desired[n]==baseline[n] for n in r.D.SOURCES if n!=t['resource'])
  if t['axis']!='yaw':assert abs(desired[t['resource']][t['axis']]-baseline[t['resource']][t['axis']])==pytest.approx(abs(t['delta']))
  else:assert r.yawdiff(desired[t['resource']]['yaw'],baseline[t['resource']]['yaw'])==pytest.approx(t['delta'])


def test_original_decoder_files_still_pinned():
 c=r.read(r.DEFAULT/'preregistration.json')
 for p,h in c['code_sha256'].items():assert r.sha(ROOT/p)==h


def test_completed_result_bindings_and_measured_errors():
 files=list((r.DEFAULT/'targets').glob('*.json'))
 if len(files)!=336:pytest.skip('cohort still running')
 c=r.read(r.DEFAULT/'preregistration.json');targets={t['id']:t for t in c['targets']}
 total=0
 for p in files:
  value=r.read(p);target=targets[value['id']];total+=value['decoder_calls']
  assert value['desired']==target['desired'] and value['desired_sha256']==r.fingerprint(target['desired'])
  for kind in ('direct','compensated'):
   result=value[kind]
   if result is None:continue
   assert r.fingerprint(result['genotype'])==result['genotype_sha256']
   assert result['desired_error']==r.metric(result['obtained'],value['desired'],value['resource'])
   assert result['classification']==r.classify(value['target_domain']['in_domain'],result['desired_error'],result['admitted'])
   if result['candidate_sha256']:
    candidate=r.D.old.world.decode(dict(layout=result['obtained'],order_id=result['genotype']['order_id']))
    assert r.fingerprint(candidate)==result['candidate_sha256']
 assert total+3<=c['max_total_decoder_calls']
 plan=r.read(r.DEFAULT/'execution_plan.json')
 assert plan['worker_sha256']==r.sha(ROOT/'scripts/case2/world_inverse_offline_worker_v1.py')
 assert plan['preregistration_sha256']==r.sha(r.DEFAULT/'preregistration.json')
