"""Bounded real native qualification. Never optimize, resume or contact a provider."""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import numpy as np
import pybullet as p
from thesis.resources import ResourceManager
ROOT=Path(__file__).resolve().parents[2]
OUT=Path(os.environ['LAYOUTGINEER_NATIVE_OUTPUT'])


def emit(name,value):
 with (OUT/name).open('x',encoding='utf8') as stream:json.dump(value,stream,indent=2,allow_nan=False)


def test_case1_native_asset_readback():
 from test_industrial_kitting_pybullet import make_candidate
 from thesis.benchmarks.industrial_kitting_pybullet import connect_pybullet,disconnect_pybullet,load_industrial_kitting_scene
 from thesis.benchmarks.industrial_kitting_scene import build_industrial_kitting_scene
 from thesis.benchmarks.industrial_kitting_task import build_industrial_kitting_benchmark_definition
 from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG as cfg
 candidate=make_candidate();scene=build_industrial_kitting_scene(build_industrial_kitting_benchmark_definition(),candidate)
 client=connect_pybullet(gui=False)
 try:
  loaded=load_industrial_kitting_scene(scene);robot=loaded['robot_id']
  links=[p.getJointInfo(robot,i)[12].decode() for i in range(p.getNumJoints(robot))]
  assert links[cfg.ee_link_index]=='robotiq_hande_end'
  assert len(cfg.gripper_joint_indices)==2
  shapes={name:[x[2] for x in p.getCollisionShapeData(body,-1)] for name,body in loaded['object_ids'].items()}
  assert all(p.GEOM_MESH in shapes['component_'+x] for x in 'ABC')
  emit('case1_scene.json',{'candidate':candidate,'robot_links':links,'HandE_joint_indices':cfg.gripper_joint_indices,'collision_shape_types':shapes,'body_count':p.getNumBodies(),'api':p.getAPIVersion()})
 finally:disconnect_pybullet(client)
 assert not p.isConnected(0)


def test_case2_endpoint_smoke_from_resolver(monkeypatch):
 from thesis.simulation.resources import fanuc_sources
 from thesis.benchmarks import case2_endpoint_ik as ik
 from test_case2_endpoint_ik import test_smoke_direct_mapping_fk_limits_and_cleanup
 actual=ik.run_diagnostic
 def recorded(*args,**kwargs):
  result=actual(*args,**kwargs);emit('case2_smoke.json',result);return result
 monkeypatch.setattr(ik,'run_diagnostic',recorded)
 test_smoke_direct_mapping_fk_limits_and_cleanup(fanuc_sources(),monkeypatch)


def test_CAD_worker_real_IPC_and_nominal_pair():
 from thesis.simulation.case2.cad_worker import cad_inputs
 from thesis.benchmarks.case2_part_pair_cad import PartPairCADWorker,decision
 from thesis.benchmarks.case2_static_scene import build_case2_static_scene
 records,hashes=cad_inputs();scene=build_case2_static_scene('v2')
 worker=PartPairCADWorker(expected_input_sha256=hashes,python=ResourceManager().cad_interpreter())
 try:
  a=np.asarray(scene['goal_transforms']['P1']);b=np.asarray(scene['goal_transforms']['P0'])
  result=worker.verify_pair('P1','P0',a,b,timeout_s=240.)
  repeat=worker.verify_pair('P1','P0',a,b,timeout_s=240.)
  invalid=worker.verify_pair('P1','P1',a,a,timeout_s=240.)
  emit('cad_IPC.json',{'ready':worker.metadata,'nominal':result,'repeated':repeat,'invalid_identity':invalid,'nominal_decision':decision(result),'invalid_decision':decision(invalid)})
  assert worker.metadata['input_sha256']==hashes
  assert result['reliable'] is True
  assert result['forward']['IsDone'] and result['reverse']['IsDone']
  assert result['intersection_volume_mm3']==repeat['intersection_volume_mm3']
  assert decision(invalid)[0]=='unresolved'
  assert 'Distinct part identities' in invalid['unresolved_reason']
 finally:
  process=worker.process;worker.close()
 assert worker.process is None and (process is None or process.poll() is not None)


def test_case1_one_frozen_best_layout():
 from thesis.benchmarks.industrial_kitting_task import build_industrial_kitting_benchmark_definition
 from thesis.benchmarks.industrial_kitting_benchmark import evaluate_industrial_kitting_candidate
 from thesis.benchmarks.industrial_kitting_objective import compute_industrial_kitting_objective
 from thesis.benchmarks.industrial_kitting_references import INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES
 path=ROOT/'results/industrial_kitting/final_v1_ga_seed7_budget100.json'
 frozen=json.loads(path.read_text('utf8'))['optimization_result'];candidate=copy.deepcopy(frozen['best_candidate']);ref=frozen['best_evaluation']
 actual=evaluate_industrial_kitting_candidate(build_industrial_kitting_benchmark_definition(),candidate,gui=False,verbose_progress=False)
 comparisons={}
 for key in ('in_domain','motion_feasible','cycle_time_s','workcell_area_m2','objective','T_hat','A_hat','task_count'):
  a,b=ref.get(key),actual.get(key);row={'reference':a,'actual':b,'exact_equal':a==b}
  if type(a) in (float,int) and type(b) in (float,int):row['difference']=b-a
  comparisons[key]=row
 emit('case1_evaluation.json',{'fixture_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'candidate':candidate,'comparison':comparisons,'actual':actual,'reference_scope':'One frozen candidate, no optimizer or campaign replay; producing revision not proven solely by this JSON'})
 assert actual['in_domain'] is True
 assert actual['motion_feasible']==ref['motion_feasible']
 check=compute_industrial_kitting_objective(motion_feasible=actual['motion_feasible'],cycle_time_s=actual['cycle_time_s'],workcell_area_m2=actual['workcell_area_m2'],references=INDUSTRIAL_KITTING_OBJECTIVE_REFERENCES)
 assert all(actual[k]==check[k] for k in ('objective','T_hat','A_hat'))
 assert not p.isConnected(0)


def test_case2_persistent_initial_state_native():
 from thesis.benchmarks.case2_cycle_v2 import CycleBudget
 from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
 candidate=json.loads((ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json').read_text('utf8'))
 ledger=CycleBudget()
 with PyBulletCycleSession(candidate,ledger) as backend:
  state=backend.initial_state();before=copy.deepcopy(state)
  assert backend.apply(copy.deepcopy(state))==state
  snapshots={robot:backend.check(state,robot,None,'qualification_initial_HOME') for robot in ('UR5e','Fanuc')}
  assert state==before
  assert all(x['snapshot']['within_limits'] for x in snapshots.values())
  assert all(x['state']==state for x in snapshots.values())
  assert state['inventory']['P0']=='installed_goal'
  assert all(state['inventory'][f'P{i}']=='source' for i in range(1,8))
  emit('case2_initial_state.json',{'state':state,'snapshots':snapshots,'ledger':ledger.report(),'scope':'Initial state apply/query only; no task, inventory transition or cycle completion'})
 assert not p.isConnected(0)



def test_case1_scene_matches_authoritative_physical_objects():
 from test_industrial_kitting_pybullet import make_candidate
 from thesis.benchmarks.industrial_kitting_pybullet import connect_pybullet,disconnect_pybullet,load_industrial_kitting_scene
 from thesis.benchmarks.industrial_kitting_scene import build_industrial_kitting_scene
 from thesis.benchmarks.industrial_kitting_task import build_industrial_kitting_benchmark_definition
 scene=build_industrial_kitting_scene(build_industrial_kitting_benchmark_definition(),make_candidate())
 client=connect_pybullet(gui=False)
 try:
  loaded=load_industrial_kitting_scene(scene)
  expected={obj['name'] for obj in scene['physical_objects']}
  positions={}
  for obj in scene['physical_objects']:
   target=tuple(row[3] for row in obj['world_transform'][:3]) if 'world_transform' in obj else tuple(obj['position'])
   actual=p.getBasePositionAndOrientation(loaded['object_ids'][obj['name']])[0]
   positions[obj['name']]={'expected':target,'actual':actual,'exact_equal':actual==target}
  emit('case1_current_scene_contract.json',{'expected_object_ids':sorted(expected),'actual_object_ids':sorted(loaded['object_ids']),'body_count':p.getNumBodies(),'positions':positions,'scope':'Authoritative current scene; the three historical nine-body/station assertions remain unchanged and failed'})
  assert set(loaded['object_ids'])==expected
  assert p.getNumBodies()==len(expected)+1
  assert all(name not in loaded['object_ids'] for name in ('station_A','station_B','station_C'))
  assert all(row['exact_equal'] for row in positions.values())
 finally:disconnect_pybullet(client)
 assert not p.isConnected(0)



def test_case2_one_P1_operation_with_unchanged_defaults():
 from dataclasses import asdict
 from thesis.benchmarks.case2_cycle_candidate import validate
 from thesis.benchmarks.case2_cycle_v2 import CycleBudget,CycleEngine,CycleStop
 from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
 from thesis.benchmarks.case2_timing_profile import load_timing_profile,validate_timing_profile
 candidate=json.loads((ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json').read_text('utf8'))
 candidate,projected,domain=validate(candidate)
 assert domain['in_domain'] is True and domain['validation_complete']
 profile=validate_timing_profile(load_timing_profile());assert profile['validation_complete']
 ledger=CycleBudget();budgets={'task':asdict(ledger.task),'candidate':asdict(ledger.candidate)}
 diagnostics={'queries':[],'active_operation':'qualification_P1_only','terminal_PLACE_witnesses':[],'release_contact_audits':[]}
 engine=None;outcome='not_started';reason=None
 try:
  with GeneralCycleSession(candidate,ledger,diagnostics) as backend:
   engine=CycleEngine(backend,backend.initial_state(),ledger,profile['profile'],seed=7)
   for robot in ('UR5e','Fanuc'):
    engine.state=engine.sample(engine.state,robot,None,'initial_HOME')['state']
   engine.task('P1',candidate['allocation']['P1'])
   outcome='P1_committed_by_native_engine'
 except CycleStop as exc:
  outcome=exc.status;reason=str(exc)
 finally:
  if engine is not None:
   result={'operation_completed':outcome=='P1_committed_by_native_engine','outcome':outcome,'reason':reason,'budgets':budgets,'ledger':ledger.report(),'state':engine.state,'inventory_commits':engine.commits,'connections':[{'task':x.get('task'),'from':x.get('from'),'to':x.get('to'),'status':x.get('status'),'search_status':x.get('search',{}).get('status'),'search_reason':x.get('search',{}).get('reason')} for x in engine.connections],'events':[{'task':x.get('task'),'event':x.get('event'),'status':x.get('status')} for x in engine.events],'query_count':len(diagnostics['queries']),'CAD':backend.resolver.stats(),'M':None,'A':None,'J':None,'scope':'One fresh P1 attempt, not a campaign/full cycle/resume. Compact diagnostic; no independently replayable trajectory artifact asserted.'}
   emit('case2_P1_operation.json',result)
 if engine is not None:
  assert all(engine.state['inventory'][f'P{i}']=='source' for i in range(2,8))
  assert len(engine.commits) in (0,1)
  if outcome=='P1_committed_by_native_engine':
   assert len(engine.commits)==1 and engine.state['inventory']['P1']=='installed_goal'
   assert engine.state['robots']['Fanuc']['holding'] is None
   assert engine.state['robots']['Fanuc']['tool_closed'] is False
 assert not p.isConnected(0)
