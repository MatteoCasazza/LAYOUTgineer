"""No real API/IK/physics. Tiny source-format fixtures with meaningful final proofs."""
import copy,json,sys
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
from thesis.experiments import wf20_compact_schema_v2 as s
from thesis.experiments import wf20_compact_projection_v2 as p
from thesis.experiments import wf20_compact_retention_v2 as r
from thesis.experiments.wf20_compact_verify_v2 import verify_record,verify_pack
from test_wf20_compact_storage_v1 import synthetic


def replace(path,value):path.write_bytes(s.encode(dict(payload=value,sha256=s.digest(value))))


def field(path,key,rows):
 v=s.sealed(path);obj=dict(field=key,offset=0,rows=rows);h=s.digest(obj);target=path.parent/'objects'/(h+'.json');target.parent.mkdir(exist_ok=True);target.write_bytes(s.encode(obj));v['fields'][key]=dict(prefix_count=0,total_count=len(rows),tail=[dict(sha256=h,bytes=target.stat().st_size)]);replace(path,v)


def refresh(root,slot):
 row=s.sealed(slot/'summary.json');row['artifacts']={f.relative_to(slot).as_posix():s.sha(f) for f in slot.rglob('*') if f.is_file() and f.name!='summary.json'};replace(slot/'summary.json',row)
 from journal_windows_v2 import Journal
 Journal(root/'journal').write('slot_sealed',method=row['method'],generation=0,index=0,summary_sha256=s.sha(slot/'summary.json'))


def fixture(tmp_path,complete=True):
 root,slot,proof=synthetic(tmp_path,complete);m=s.sealed(root/'manifest.json');m['version']=s.RUN_VERSION;replace(root/'manifest.json',m)
 native=next(slot.glob('evaluation/0000_*/compact_000.json'));replay=native.parent/'continuous_replay/compact.json'
 snap=dict(within_limits=True,collision_free=True,collisions=dict(unexpected=[]));sample=dict(status='pass',snapshot=snap)
 conn=dict(task='P1',robot='Fanuc',status='pass',search=dict(status='pass',reason='fake',nodes=[{'large':'discard'}],evidence={'queries':[sample]},legs=[]),replay=[dict(start_time_s=0.,end_time_s=1.,leg_index=0,estimated_motion_time_s=1.,samples=[sample,sample])])
 field(native,'connections',[conn]);field(replay,'connections',[conn])
 field(native,'branch_portfolios',[dict(task='P1',robot='Fanuc',stage='task',search=dict(status='pass',cost=dict(samples=2,ik_trials=1,cad_verifications=1),nodes=[{'large':'discard'}]*10,visits=[{'raw':'discard'}]*20,selected_node_ids=[1]))])
 events=[dict(event='release',task=f'P{i}',robot='UR5e',status='pass',duration_s=.1,before={},after=dict(parts={f'P{i}':dict(phase='released',holder=None,attachment=None)},robots=dict(UR5e=dict(holding=None,tool_closed=False)))) for i in range(1,8)]
 field(replay,'queries',[dict(task=f'P{i}',phase='release',robot='UR5e',status='pass',snapshot=dict(**snap,piece_state=dict(part_at_nominal_goal=True),post_release_CAD={})) for i in range(1,8)])
 field(replay,'events',events);field(replay,'terminal_PLACE_witnesses',[dict(task=f'P{i}',snapshot=snap) for i in range(1,8)])
 field(replay,'operations',[dict(index=i-1,action=f'P{i}',kind='commit',status='pass',clock_s=10*i/7) for i in range(1,8)])
 # An independent raw contact geometry, using exactly the source model bounds.
 from thesis.benchmarks.case2_target_release_contact import contact_geometry
 I=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];T=[[1,0,0,0],[0,-1,0,0],[0,0,-1,0],[0,0,0,1]]
 raw=dict(TCP_world=T,part_world=I,existing_mapping_angle_tolerance_rad=.001,links=['vacuum_lip','P1'],points=[dict(point_a_world_m=[0,0,0],point_b_world_m=[0,0,0],normal_on_B_world=[0,0,1],distance_m=0.)])
 g=contact_geometry(raw,dict(cup_diameter_m=.04),[-50,50,-50,50,0],dict(bullet_collision_margin_m=.005,penetration_tolerance_m=1e-7),target='P1')
 audit=dict(task='P1',target='P1',same_intentional_contact=True,nominal_grasp=dict(raw=raw,geometry=g),post_release=dict(raw=raw,geometry=g),relative_TCP_pose_error=dict(position_error_m=0.,orientation_error_rad=0.))
 field(replay,'release_contact_audits',[audit])
 v=s.sealed(native);rp=s.sealed(replay);rp['metadata']={k:x for k,x in v['metadata']['continuous_replay'].items() if k!='compact_sha256'};replace(replay,rp);v['metadata']['continuous_replay']['compact_sha256']=s.sha(replay);replace(native,v);refresh(root,slot)
 return root,slot,proof,native,replay


@pytest.mark.parametrize('complete',[True,False])
def test_projection_semantics_and_prune(tmp_path,complete):
 root,slot,proof,native,replay=fixture(tmp_path,complete);record=r.build(root,slot,proof=proof)
 assert len(s.encode(record))<32*2**20
 assert 'nodes' not in record['evidence']['portfolio_summaries'][0]['search']
 assert record['evidence']['portfolio_summaries'][0]['omitted_counts']['nodes']==10
 assert 'evidence' not in record['evidence']['connections_summary'][0]['search']
 r.prune(root,slot,enabled=True);assert not list(slot.rglob('objects/*.json'));verify_pack(root,slot)
 assert r.prune(root,slot,enabled=True)==r.prune(root,slot,enabled=True)


@pytest.mark.parametrize('stage',['before_commit','after_commit','before_unlink','after_unlink','after_pruned'])
def test_transaction_crash_and_resume(tmp_path,stage):
 root,slot,proof,*_=fixture(tmp_path)
 def crash(k):
  if k==stage:raise InterruptedError(k)
 with pytest.raises(InterruptedError):r.build(root,slot,proof=proof,fault=crash);r.prune(root,slot,enabled=True,fault=crash)
 r.build(root,slot,proof=proof);r.prune(root,slot,enabled=True);verify_pack(root,slot)


@pytest.mark.parametrize('error',['native_replay_status','missing_terminal','raw_release_geometry','object_reference','hash','active','uncertain'])
def test_fail_closed_substantive_verification(tmp_path,error):
 root,slot,proof,native,replay=fixture(tmp_path)
 if error=='native_replay_status':v=s.sealed(native);v['metadata']['continuous_replay']['status']='fail';replace(native,v)
 elif error=='missing_terminal':field(replay,'terminal_PLACE_witnesses',[])
 elif error=='raw_release_geometry':
  it=p.extract(replay)[1];a=copy.deepcopy(it.evidence['release_contact_audits']);a[0]['post_release']['raw']['points'][0]['distance_m']=-.02;field(replay,'release_contact_audits',a)
 elif error=='object_reference':v=s.sealed(native);v['metadata']['state']={'required':'objects/deleted.json'};replace(native,v)
 elif error=='hash':next(slot.rglob('objects/*.json')).write_text('corrupt')
 elif error=='active':(slot/'evaluation/state.json').write_text(json.dumps(dict(active=0,finished=False)))
 elif error=='uncertain':row=s.sealed(slot/'summary.json');row['category']='infrastructure_error';replace(slot/'summary.json',row)
 if error not in ('hash','active'):
  v=s.sealed(native);rp=s.sealed(replay);rp['metadata']={k:x for k,x in v['metadata']['continuous_replay'].items() if k!='compact_sha256'};replace(replay,rp);v['metadata']['continuous_replay']['compact_sha256']=s.sha(replay);replace(native,v);refresh(root,slot)
 with pytest.raises((ValueError,FileNotFoundError)):r.build(root,slot,proof=proof)
 assert list(slot.rglob('objects/*.json')) and not (root/'compact_storage'/slot.relative_to(root)/'commit.json').exists()


def test_allowlist_and_reference_closure():
 with pytest.raises(ValueError,match='essential_removed'):p.closed({'needed':'C:/some/objects/dead.json'})
 c=dict(task='P1',search=dict(status='pass',nodes=[1]*30,visits=[2]*40,unknown='not retained'))
 assert 'unknown' not in p.portfolio(c)['search']


def test_disk_guard_and_private_hardlink(tmp_path):
 import os
 root,slot,proof,*_=fixture(tmp_path);obj=next(slot.rglob('objects/*.json'));external=tmp_path/'external_test_alias';os.link(obj,external)
 r.build(root,slot,proof=proof);r.prune(root,slot,enabled=True);assert external.exists()
 with pytest.raises(s.StoragePause):s.Guard(tmp_path,s.Policy(),free=lambda p:0).check('evaluation')


@pytest.mark.parametrize('which',['HOME','inventory','clock'])
def test_final_semantics_not_only_hashes(tmp_path,which):
 root,slot,proof,*_=fixture(tmp_path);record=r.build(root,slot,proof=proof)
 if which=='HOME':record['native']['metadata']['initial_state']['robots']['Fanuc']['joints_rad'][0]=.2
 elif which=='inventory':record['native']['metadata']['continuous_replay']['state']['inventory']['P7']='source'
 else:record['native']['metadata']['continuous_replay']['state']['time_s']=11.
 with pytest.raises(ValueError):verify_record(record)


def test_goal_CAD_semantics_after_self_consistent_hashes(tmp_path):
 root,slot,proof,*_=fixture(tmp_path);record=r.build(root,slot,proof=proof)
 observed=next(iter(record['projection']['replay_query_observations']['last'].values()))
 observed['snapshot']['piece_state']['part_at_nominal_goal']=False
 with pytest.raises(ValueError,match='exact_goal'):verify_record(record)
