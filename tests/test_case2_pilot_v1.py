"""Offline exhaustive schedules, yaw materialization and resumable runner."""
import copy,json,math,sys
from pathlib import Path
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts/case2'))
from thesis.experiments import case2_pilot_v1 as m
import pilot_v1 as runner
from compact_export_v2 import reconstruct,CheckpointObserver
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
from thesis.benchmarks.case2_cycle_candidate import validate,fingerprint
from thesis.benchmarks.case2_static_scene import build_case2_static_scene
from thesis.benchmarks.case2_cycle_general_pybullet import relocate_scene
from thesis.benchmarks.case2_endpoint_ik import endpoint_tasks
from thesis.benchmarks.case2_domain import _world_corners
from thesis.benchmarks.case2_candidate import PlanarPose
from test_case2_cycle_portfolio_resume import evaluate,InterruptedFake

@pytest.fixture(autouse=True)
def no_physics(monkeypatch):
 import pybullet
 monkeypatch.setattr(pybullet,'connect',lambda *a,**k:pytest.fail('No physical evaluation'))
 InterruptedFake.stop_at=None
 yield
 InterruptedFake.stop_at=None

def canonical_nominal():
 c=m.nominal();c['schedule']['actions']=m.actions([r['id'] for r in c['schedule']['actions']]);return c

def test_all_serial_orders_obey_DAG_inventory_and_parking():
 choices=m.orders();assert len(choices)>1 and len(set(choices))==len(choices)
 assert any(o[:2]==('P4','P1') for o in choices)
 for order in choices:
  c=m.nominal();c['schedule']['actions']=m.actions(order)
  validate(c);trace=m.inventory_trace(c)
  assert trace[-1]['parked']==['Fanuc','UR5e']
  assert set(trace[-1]['inventory'].values())=={'installed_goal'}
  installed={'P0'}
  for row,t in zip(c['schedule']['actions'],trace):
   assert t['installed_before']==sorted(installed)
   if row['kind']=='task':installed.add(row['task'])
  pos={x:i for i,x in enumerate(order)}
  assert max(pos[x] for x in ('P1','P2','P4','P5'))<pos['park_Fanuc_after_P5']<pos['P6']
  assert max(pos[x] for x in ('P3','P6'))<pos['park_UR5e_after_P6']<pos['P7']<pos['park_Fanuc_after_P7']

@pytest.mark.parametrize('mutation',['missing_park','wrong_robot','parallel','allocation','precedence'])
def test_rejects_mutated_serial_contract(mutation):
 c=canonical_nominal()
 if mutation=='missing_park':c['schedule']['actions'].pop(5)
 elif mutation=='wrong_robot':c['schedule']['actions'][5]['robot']='UR5e'
 elif mutation=='parallel':c['schedule']['mode']='parallel'
 elif mutation=='allocation':c['allocation']['P1']['robot']='UR5e'
 else:c['schedule']['actions'][0],c['schedule']['actions'][1]=c['schedule']['actions'][1],c['schedule']['actions'][0]
 with pytest.raises(ValueError):m.inventory_trace(c)

@pytest.mark.parametrize('resource',[f'source_P{i}' for i in range(1,8)]+['assembly_fixture'])
def test_yaw_updates_objects_frames_tasks_footprints_hash(resource):
 c=canonical_nominal();oldhash=fingerprint(c);scene=build_case2_static_scene('v2');original=copy.deepcopy(scene)
 tasks,_=endpoint_tasks(original);c['layout'][resource]['yaw']=.12
 changes=relocate_scene(scene,c['layout']);newtasks,_=endpoint_tasks(scene);delta=changes[resource]
 assert fingerprint(c)!=oldhash
 names={'P0','assembly_fixture'} if resource=='assembly_fixture' else {resource.removeprefix('source_')}
 if resource=='source_P6':names|={'candidate_P6_base','candidate_P6_neck'}
 for old,new in zip(original['physical_objects'],scene['physical_objects']):
  np.testing.assert_allclose(new['world_transform'],delta@old['world_transform'] if old['name'] in names else old['world_transform'],atol=3e-16,rtol=0)
 for old,new in zip(tasks,newtasks):
  if old['variant']!='nominal':continue
  for stage,w in old['waypoints'].items():
   source=stage in ('pre_grasp','grasp','retreat_pick')
   changed=resource=='source_'+old['part'] if source else resource=='assembly_fixture'
   np.testing.assert_allclose(new['waypoints'][stage]['world_transform'],delta@w['world_transform'] if changed else w['world_transform'],atol=3e-16,rtol=0)
  if resource=='assembly_fixture':np.testing.assert_allclose(new['goal_part_world_transform'],delta@old['goal_part_world_transform'],atol=3e-16,rtol=0)
  if resource=='source_'+old['part']:np.testing.assert_allclose(new['source_part_world_transform'],delta@old['source_part_world_transform'],atol=3e-16,rtol=0)
 d=m.load_case2_domain_definition();boxes=dict(d.footprints)[resource];pose=PlanarPose(**c['layout'][resource]);nompose=PlanarPose(**canonical_nominal()['layout'][resource])
 assert any(_world_corners(pose,b)!=_world_corners(nompose,b) for b in boxes)
 m.preflight(c)

def test_sampler_seed_index_count_and_all_30_variables():
 samples=[m.sample(7,i) for i in range(12)];assert len({fingerprint(c) for c in samples})==12
 assert samples==[m.sample(7,i) for i in range(12)]
 assert [samples[i] for i in (5,0,11)]==[m.sample(7,i) for i in (5,0,11)]
 assert fingerprint(samples[0])!=fingerprint(m.sample(8,0))
 for c in samples:
  m.inventory_trace(c)
  assert all(c['layout'][r][a]!=m.nominal()['layout'][r][a] for r in c['layout'] for a in ('x','y','yaw'))
  assert all(-math.pi<=v['yaw']<math.pi for v in c['layout'].values())

def test_objective_fixed_references_no_clamping_complete_only():
 c=canonical_nominal()
 result={'candidate':c,'actions':[{**r,'status':'pass'} for r in c['schedule']['actions']],'checkpoint':{'next_action_index':10},'state':{'robots':{r:{'holding':None,'tool_closed':False} for r in ('UR5e','Fanuc')}},'evaluation_status':'pass','simulation_complete':True,'validation_complete':True,'inventory':{f'P{i}':'installed_goal' for i in range(8)},'makespan_s':m.M0}
 assert m.objective(result,m.A0)==1
 assert m.objective({**result,'makespan_s':3*m.M0},3*m.A0)==3
 for status in ('timeout','collision','execution_interrupted','out_of_domain'):
  assert m.objective({**result,'evaluation_status':status},m.A0) is None
 with pytest.raises(ValueError):m.objective({**result,'inventory':{}},m.A0)
 with pytest.raises(ValueError):m.objective({**result,'makespan_s':float('nan')},m.A0)

def test_count_and_manifest_integrity(tmp_path):
 with pytest.raises(ValueError):runner.prepare(tmp_path/'bad',0)
 root=tmp_path/'prepared';reg=runner.prepare(root,4,91);assert reg['count']==4 and fingerprint(runner.verified(root))==fingerprint(reg)
 assert not (root/'execution_started.json').exists()
 p=root/reg['candidates'][1]['path'];p.write_bytes(p.read_bytes()+b' ')
 with pytest.raises(ValueError,match='candidate_integrity'):runner.verified(root)

@pytest.fixture
def valid_sampler(monkeypatch):
 def sampler(seed,index,definition=None):
  c=canonical_nominal();c['layout']['source_P1']['x']+=.001*(index+1);return c
 monkeypatch.setattr(m,'sample',sampler)

def fake_eval(candidate,cp,resume,journal,stop):
 observer=CheckpointObserver(store.write)
 from unittest.mock import patch
 with patch.object(store,'write',observer):value=evaluate(cp,resume=resume,value=candidate,checkpoint_format='v2',seed=7)
 return value,observer.runtime_counts

def test_complete_runner_count_output_hash_and_completed_resume(tmp_path,valid_sampler):
 root=tmp_path/'pilot';runner.prepare(root,3,7);calls=[]
 def counted(*a):calls.append(fingerprint(a[0]));return fake_eval(*a)
 state=runner.run(root,evaluate=counted)
 assert state['finished'] and state['consumed']==3 and len(calls)==3
 assert len(runner.read(root/'results.json')['rows'])==3
 outputs=list(root.glob('????_*/compact_000.json'));assert len(outputs)==3
 assert len({reconstruct(p)['pilot_candidate_index'] for p in outputs})==3
 assert all(reconstruct(p)['pilot_J'] is not None for p in outputs)
 runner.run(root,resume=True,evaluate=lambda *a:pytest.fail('Completed proposal reevaluated'))
 with pytest.raises(ValueError,match='resume_required'):runner.run(root,evaluate=counted)

def test_out_of_domain_is_consumed_without_scene_or_replacement(tmp_path):
 root=tmp_path/'pilot';runner.prepare(root,5,7)
 def fake(*a):return {'candidate':a[0],'evaluation_status':'timeout','simulation_complete':False,'validation_complete':False},dict.fromkeys(store.RUNTIME_FIELDS,0)
 state=runner.run(root,evaluate=fake);assert state['consumed']==5
 summaries=[json.loads(p.read_bytes()) for p in root.glob('????_*/summary_000.json')]
 assert len(summaries)==5 and any(s['outcome']=='out_of_domain' for s in summaries)
 assert all(s['J'] is None for s in summaries)

def test_cooperative_checkpoint_resume_uses_lazy_history_and_same_budget(tmp_path,valid_sampler):
 root=tmp_path/'pilot';runner.prepare(root,1,7);InterruptedFake.stop_at=('P2','pre_grasp')
 first=runner.run(root,evaluate=fake_eval);assert first['consumed']==0 and first['active']
 cp=next(root.glob('????_*/checkpoint_v2/manifest.json'));old=store.file_sha(cp);objects={p:store.file_sha(p) for p in cp.parent.glob('objects/*.json')}
 InterruptedFake.stop_at=None
 second=runner.run(root,resume=True,evaluate=fake_eval);assert second['consumed']==1 and second['finished']
 folder=cp.parent.parent;full=reconstruct(folder/'compact_001.json')
 assert not any(task=='P1' for _,_,task,_ in InterruptedFake.instances[-1].plans)
 assert full['archived_evidence']['history_materialized'] and full['resumed_from_action_index']==1
 assert len(full['inventory_transitions'])==7 and full['pilot_J'] is not None
 assert all(store.file_sha(p)==sha for p,sha in objects.items())
 assert reconstruct(folder/'compact_000.json')['evaluation_status']=='execution_interrupted'

def test_unsealed_crash_is_consumed_never_repeated(tmp_path,valid_sampler):
 root=tmp_path/'pilot';runner.prepare(root,1,7)
 def interrupted(*a):raise KeyboardInterrupt()
 with pytest.raises(KeyboardInterrupt):runner.run(root,evaluate=interrupted)
 state=runner.run(root,resume=True,evaluate=lambda *a:pytest.fail('Hard-crashed proposal cannot auto-retry'))
 assert state['consumed']==1 and next(root.glob('????_*/abandoned.json')).exists()

def test_validator_budgets_are_fixed():
 from run_base_region_six_v1 import budgets
 edge,task,total,policy=budgets()
 assert (edge.max_wall_time_s,task.max_wall_time_s,total.max_wall_time_s)==(120,600,1800)
 assert policy.version=='case2_task_frontier_v2' and policy.refine_place_contact


@pytest.mark.parametrize('status,expected', [('timeout','timeout/incomplete'),('collision','measured_collision')])
def test_physical_terminal_outcomes_each_consume_one_slot(tmp_path,valid_sampler,status,expected):
 root=tmp_path/'pilot';runner.prepare(root,2,7);calls=[]
 def fake(c,*args):
  calls.append(fingerprint(c))
  return {'candidate':c,'evaluation_status':status,'simulation_complete':False,'validation_complete':False,
   'first_failure':{'snapshot':{'distance_m':-.001}} if status=='collision' else None},dict.fromkeys(store.RUNTIME_FIELDS,0)
 state=runner.run(root,evaluate=fake)
 assert state['consumed']==2 and len(calls)==2
 assert all(json.loads(p.read_bytes())['outcome']==expected for p in root.glob('????_*/summary_000.json'))


def test_crash_after_sealed_result_never_repeats_evaluation(tmp_path,valid_sampler,monkeypatch):
 root=tmp_path/'pilot';runner.prepare(root,2,7);calls=[];original=runner.atomic_json;failed=[False]
 def fail_once(path,data,*a,**kw):
  if Path(path)==root/'state.json' and data.get('next_index')==1 and not failed[0]:
   failed[0]=True;raise KeyboardInterrupt()
  return original(path,data,*a,**kw)
 def counted(*a):calls.append(fingerprint(a[0]));return fake_eval(*a)
 with monkeypatch.context() as guard:
  guard.setattr(runner,'atomic_json',fail_once)
  with pytest.raises(KeyboardInterrupt):runner.run(root,evaluate=counted)
 state=runner.run(root,resume=True,evaluate=counted)
 assert state['consumed']==2 and len(calls)==2 and len(set(calls))==2
 assert len(runner.read(root/'results.json')['rows'])==2


def test_output_corruption_blocks_resume_before_dispatch(tmp_path,valid_sampler):
 root=tmp_path/'pilot';runner.prepare(root,1,7);runner.run(root,evaluate=fake_eval)
 source=next(root.glob('????_*/summary_000.json'));source.write_bytes(source.read_bytes()+b' ')
 with pytest.raises(ValueError,match='artifact_integrity'):
  runner.run(root,resume=True,evaluate=lambda *a:pytest.fail('Corrupt outputs must not resume'))


def test_injected_error_is_distinct_consumed_and_stops_then_resume_skips(tmp_path,valid_sampler):
 root=tmp_path/'pilot';runner.prepare(root,2,7);calls=[]
 def broken(c,cp,resume,journal,stop):
  calls.append(fingerprint(c));journal.write('injected_before_crash');raise OSError('injected infrastructure failure')
 first=runner.run(root,evaluate=broken)
 assert first['consumed']==1 and not first['finished'] and first['halt_reason']['outcome']=='infrastructure_error'
 row=runner.read(root/'results.json')['rows'][0]
 assert row['outcome']=='infrastructure_error' and row['J'] is None
 assert row['budget_accounting']['reserved_candidate_wall_s']==1800
 assert not row['budget_accounting']['exact_consumption_known']
 folder=next(root.glob('0000_*'));before=(folder/'session_000/progress.jsonl').read_bytes()
 def continued(*a):calls.append(fingerprint(a[0]));return fake_eval(*a)
 second=runner.run(root,resume=True,evaluate=continued)
 assert second['finished'] and second['consumed']==2 and len(set(calls))==len(calls)==2
 assert (folder/'session_000/progress.jsonl').read_bytes()==before
 assert len(runner.read(root/'results.json')['rows'])==2


def test_injected_post_checkpoint_crash_preserves_checkpoint(tmp_path,valid_sampler):
 root=tmp_path/'pilot';runner.prepare(root,1,7);saved={}
 def broken(*a):
  fake_eval(*a)
  cp=a[1];saved.update({p:store.file_sha(p) for p in cp.parent.rglob('*.json')})
  raise RuntimeError('injected after checkpoint')
 state=runner.run(root,evaluate=broken)
 assert state['consumed']==1 and state['halt_reason']['outcome']=='infrastructure_error'
 assert saved and all(store.file_sha(p)==sha for p,sha in saved.items())
 runner.run(root,resume=True,evaluate=lambda *a:pytest.fail('No duplicated evaluation'))
 assert all(store.file_sha(p)==sha for p,sha in saved.items())
