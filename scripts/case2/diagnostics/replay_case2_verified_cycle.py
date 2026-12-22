"""Strict archive preflight followed by one continuous DIRECT recorded-path replay."""
import argparse,copy,hashlib,json,subprocess,sys,time
from pathlib import Path
from types import SimpleNamespace
from dataclasses import asdict
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_cycle_v2 import CycleBudget,CycleEngine,CycleStop,VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget,measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver,PartPairCADWorker,decision
from thesis.benchmarks.case2_target_release_contact import compare_contacts,TargetReleaseLipRule
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from check_case2_p2_release_retreat_next import probe
from check_case2_Fanuc_HOME_after_P7 import load_post_P7
from case2_part_pair_cad_worker import cad_inputs

D=ROOT/'results/case2/cycle_v2'


def physical(state):
    return {'robots':{r:{k:a[k] for k in ('joints_rad','holding','tool_closed')} for r,a in state['robots'].items()},
        'parts':{p:{k:a[k] for k in ('phase','holder','attachment','world_transform')} for p,a in state['parts'].items()},
        'inventory':state['inventory']}


def differences(a,b,path=''):
    if isinstance(a,dict) and isinstance(b,dict):
        return sum((differences(a.get(k),b.get(k),path+'/'+k) for k in sorted(set(a)|set(b))),[])
    if a!=b:return [{'path':path,'left':a,'right':b}]
    return []


def build():
    load_post_P7() # Validate the established protected provenance chain only.
    names=['p1_release_retreat_p2_pregrasp_verified.json','p2_from_verified_pregrasp_seed7.json',
        'p2_direct_general_pair_CAD_seed7.json','p2_release_retreat_P3_pregrasp_seed7.json',
        'schedule_P4_before_P3_transition_seed7.json','p4_from_verified_pregrasp_seed7.json',
        'p4_exact_release_retreat_seed7.json','p3_after_P4_seed7.json','p5_after_P3_seed7.json',
        'p5_refined_PLACE_seed7.json','Fanuc_HOME_after_P5_seed7.json','p6_after_Fanuc_HOME_seed7.json',
        'UR5e_HOME_after_P6_seed7.json','p7_after_UR5e_HOME_seed7.json','Fanuc_HOME_after_P7_seed7.json']
    reports=[json.loads((D/n).read_text()) for n in names]
    a,b,c,d,e,f,g,h,i,j,k,l,m,n,o=reports
    final_cp=json.loads((D/'Fanuc_HOME_after_P7_checkpoint_seed7.json').read_text())
    if final_cp['report']['sha256']!=digest(D/names[-1]):raise ValueError('Final return report hash mismatch')
    expected={}
    for r in reports:
        for key,value in {**r['input_sha256'],**r['implementation_sha256']}.items():
            key=str((ROOT/key).resolve())
            if key in expected and expected[key]!=value:raise ValueError('Conflicting provenance '+key)
            expected[key]=value
    for key,value in expected.items():
        if digest(key)!=value:raise ValueError('Protected SHA256 mismatch '+key)
    # Pin all selected reports in addition to transitive protected inputs.
    expected.update({str(D/name):digest(D/name) for name in names})
    expected[str(D/'Fanuc_HOME_after_P7_checkpoint_seed7.json')]=digest(D/'Fanuc_HOME_after_P7_checkpoint_seed7.json')
    profile=a['timing_profile']
    if any(r.get('timing_profile',profile)!=profile for r in reports):raise ValueError('Timing profile mismatch')
    bounds=[('P1/P2',a['state'],b['initial_state']),('P2 pre-place',b['state'],c['initial_state']),
        ('P2 release',c['state'],d['initial_state']),('P2/P4 schedule',d['P2_commit_state'],e['initial_state']),
        ('P4 pre-grasp',e['state'],f['initial_state']),('P4/P3',g['state'],h['initial_state']),
        ('P3/P5',h['state'],i['initial_state']),('P5 refined splice',next(s['after'] for s in i['steps'] if s['kind']=='edge' and s['stage']=='pre_place'),j['initial_state'])]
    for label,left,right in zip(names[9:],reports[9:],reports[10:]):bounds.append((label,left['state'],right['initial_state']))
    boundary_report=[]
    for label,left,right in bounds:
        diff=differences(left,right)
        boundary_report.append({'boundary':label,'equal':not diff,'differences':diff})
    actions=[]
    def motion(task,robot,stage,legs,label,anchor=None):
        normalized=[]
        for leg in legs:
            samples=leg['samples'];qs=[s['state']['robots'][robot]['joints_rad'] if 'state' in s else s['joints_rad'] for s in samples]
            normalized.append({'segment_ok':True,'samples':[{'joints_rad':q,'alpha':idx/(len(qs)-1),'collision_free':True} for idx,q in enumerate(qs)]})
        actions.append({'kind':'motion','task':task,'robot':robot,'stage':stage,'legs':normalized,'source':label,'anchor':anchor})
    def conn(row,label,anchor=None):motion(row['task'],row['robot'],row['to'],row['replay'],label,anchor)
    def event(task,robot,kind,label,expected_after=None):actions.append({'kind':kind,'task':task,'robot':robot,'source':label,'anchor':expected_after})
    def commit(task,robot,anchor=None):actions.append({'kind':'commit','task':task,'robot':robot,'anchor':anchor})
    def standard(r,label,stop=None):
        for s in r['steps']:
            if s['kind']=='edge':
                if s.get('status')!='pass' or s['stage']==stop:break
                conn(next(x for x in r['connections'] if x['to']==s['stage']),label,s['after'])
            elif s['kind'] in ('grasp','release'):
                event(s.get('before',{}).get('robots',{}) and next(x['task'] for x in r['events'] if x['event']==s['kind']),
                    next(x['robot'] for x in r['events'] if x['event']==s['kind']),s['kind'],label,s['after'])
        if stop is None and r.get('inventory_transitions'):
            t=r['inventory_transitions'][0];commit(t['task'],r['connections'][0]['robot'],t['state'])
    legacy_path=ROOT/'results/case2/joint_detour/p1_complete_seed7_budget120.json'
    cad_path=ROOT/'results/case2/joint_detour/p1_pre_place_P0_CAD.json'
    legacy=json.loads(legacy_path.read_text())['response']['tasks']['P1']['evidence'];cad=json.loads(cad_path.read_text())
    def join(label,left,right):
        diff=differences(left,right);boundary_report.append({'boundary':label,'equal':not diff,'differences':diff})
    if any(r['candidate']['layout']!=n['candidate']['layout'] or r['candidate']['allocation']!=n['candidate']['allocation'] for r in reports):
        raise ValueError('Layout/allocation differs across chain')
    if not all(row['satisfied'] for row in e['DAG']):raise ValueError('Schedule DAG invalid')
    join('P1 captured attachment',legacy['segments'][2]['T_TCP_part'],cad['T_TCP_P1'])
    join('P1 pre-place carried pose',legacy['segments'][3]['samples'][-1]['piece_state']['part_world_transform'],cad['placement_edge']['samples'][0]['piece_state']['part_world_transform'])
    join('P1 PLACE before release',cad['placement_edge']['boundary_event']['pre_release_transported_world_m'],a['events'][0]['before']['parts']['P1']['world_transform'])
    join('P1 source',legacy['segments'][0]['samples'][0]['piece_state']['part_world_transform'],a['initial_both_HOME']['parts']['P1']['world_transform'])
    for seg in legacy['segments'][:4]:
        if not seg['segment_ok']:raise ValueError('Incomplete P1 prefix')
        motion('P1','Fanuc',seg['to'],seg.get('motion_segments',[seg]),str(legacy_path))
        if seg['to']=='grasp':event('P1','Fanuc','grasp',str(legacy_path))
    motion('P1','Fanuc','place',[cad['placement_edge']],str(cad_path),a['events'][0]['before'])
    event('P1','Fanuc','release',names[0],a['events'][0]['after'])
    conn(a['connections'][0],names[0]);commit('P1','Fanuc',a['P1_commit_state']);conn(a['connections'][1],names[0],a['state'])
    standard(b,names[1],stop='place')
    motion('P2','Fanuc','place',[{'samples':c['samples']}],names[2],c['state'])
    event('P2','Fanuc','release',names[3],d['events'][0]['after']);conn(d['connections'][0],names[3]);commit('P2','Fanuc',d['P2_commit_state'])
    conn(e['connections'][0],names[4],e['state']);standard(f,names[5],stop='place')
    direct=f['connections'][-1]['search']['evidence']['attempted_edges'][0]
    if len(direct['samples'])!=direct['interval_count']+1:raise ValueError('Missing P4 direct samples')
    terminal_query=next(q for q in f['queries'] if q['snapshot']['joints_rad']==direct['samples'][-1]['joints_rad']
        and q['snapshot']['piece_state']['part_world_transform']==direct['samples'][-1]['piece_state']['part_world_transform'])
    join('P4 terminal physical checkpoint',physical(terminal_query['state']),physical(g['initial_state']))
    join('P4 direct start carried pose',f['state']['parts']['P4']['world_transform'],direct['samples'][0]['piece_state']['part_world_transform'])
    motion('P4','Fanuc','place',[direct],names[5],g['initial_state'])
    event('P4','Fanuc','release',names[6],g['events'][0]['after']);conn(g['connections'][0],names[6]);commit('P4','Fanuc',g['state'])
    standard(h,names[7]);standard(i,names[8],stop='place')
    conn(j['connections'][0],names[9],j['pre_release_state'])
    event('P5','Fanuc','release',names[9],j['events'][0]['after'])
    conn(j['connections'][1],names[9]);commit('P5','Fanuc',j['state'])
    conn(k['connections'][0],names[10],k['state']);standard(l,names[11]);conn(m['connections'][0],names[12],m['state'])
    standard(n,names[13]);conn(o['connections'][0],names[14],o['state'])
    # Exact recorded joint continuity, tool protocol and inventory automaton.
    state=copy.deepcopy(a['initial_both_HOME']);q={r:row['joints_rad'] for r,row in state['robots'].items()}
    joints=[];protocol=[]
    for idx,op in enumerate(actions):
        robot,task=op['robot'],op['task']
        if op['kind']=='motion':
            for legidx,leg in enumerate(op['legs']):
                samples=leg['samples'];diff=differences(q[robot],samples[0]['joints_rad'])
                if diff:joints.append({'operation':idx,'leg':legidx,'differences':diff})
                for x,y in zip(samples,samples[1:]):
                    if max(abs(a-b) for a,b in zip(x['joints_rad'],y['joints_rad']))>.025+1e-14:
                        joints.append({'operation':idx,'leg':legidx,'reason':'joint_step_above_existing_0.025_rad'})
                q[robot]=samples[-1]['joints_rad']
        elif op['kind']=='grasp':
            if state['robots'][robot]['holding'] is not None or state['inventory'][task]!='source':protocol.append(idx)
            state['robots'][robot].update(holding=task,tool_closed=True)
        elif op['kind']=='release':
            if state['robots'][robot]['holding']!=task:protocol.append(idx)
            state['robots'][robot].update(holding=None,tool_closed=False)
        else:
            if state['robots'][robot]['holding'] is not None or state['inventory'][task]!='source':protocol.append(idx)
            state['inventory'][task]='installed_goal'
    result={'boundaries':boundary_report,'joint_discontinuities':joints,'protocol_discontinuities':protocol,
        'status':'pass' if all(r['equal'] for r in boundary_report) and not joints and not protocol else 'rejected',
        'operation_count':len(actions),'timing':'Recompute every leg and dwell from timing profile v1; archive times are diagnostic local clocks, P1 release originally time zero',
        'excluded':'Failed P3/P6/P7 branches, old P5 PLACE, obsolete P2-to-P3 approach and original task HOME returns',
        'archive_sha256':expected}
    return actions,a['initial_both_HOME'],o['state'],n['candidate'],profile,result


class ReplaySession(PyBulletCycleSession):
    def __init__(self,candidate,ledger,report,cad_hashes):
        super().__init__(candidate,ledger);self.report=report;self.actual_task=None;self.probes={}
        self.worker=PartPairCADWorker(expected_input_sha256=cad_hashes);self.resolver=PartPairCADResolver(self.worker,ledger)
        self.cad_workers.append(self.worker)
    def candidates(self,*a,**kw):raise AssertionError('IK forbidden in recorded replay')
    def _task_context(self,state,robot,task):return super()._task_context(state,robot,self.actual_task)
    def plan(self,state,robot,task,stage,target,ledger,**kw):
        legs=self.operation['legs']
        if legs[0]['samples'][0]['joints_rad']!=state['robots'][robot]['joints_rad'] or legs[-1]['samples'][-1]['joints_rad']!=target:
            raise CycleStop('recorded_path_discontinuity','incomplete')
        return {'status':'pass','reason':'recorded_path_only_no_search','legs':legs}
    def check(self,state,robot,task,phase,contact=False):
        self.actual_task=task;before=time.perf_counter()
        row=super().check(state,robot,None,'motion' if phase=='PLACE_gate' else phase,contact)
        snap=row['snapshot'];part=row['state']['parts'].get(task)
        if task and part['phase']=='carried':
            statics={pid:item['world_transform'] for pid,item in row['state']['parts'].items() if pid!=task and item['phase']!='carried'}
            snap=self.resolver.apply(snap,moving_id=task,phase='carried',attachment=part['attachment'],static_world=statics)
        if phase=='PLACE_gate':
            carried=copy.deepcopy(snap)
            snap=self.release.robot_gate(snap,SimpleNamespace(task=self.tasks[task],api=self.api))
            snap['pre_release_carried_snapshot']=carried
            self.report['terminal_PLACE_witnesses'].append({'task':task,'time_s':state['time_s'],'snapshot':carried})
        if task and part['phase']=='released':
            audits={}
            for pid,item in row['state']['parts'].items():
                if pid==task or item['phase']!='released':continue
                e=self.resolver.verify(task,pid,part['world_transform'],item['world_transform']);audits[pid]=e
                if e['decision']!='clear':snap['collisions']['unexpected'].append({'pair':[task,pid],
                    'classification':'CAD_volumetric_collision' if e['decision']=='collision' else 'unresolved_goal_CAD',
                    'intersection_volume_mm3':e['CAD'].get('intersection_volume_mm3'),'CAD_unresolved_reason':e['unresolved_reason']})
            snap['post_release_CAD']=audits
        if robot=='Fanuc' and task:
            if phase=='grasp' and task not in self.probes:self.probes[task]=probe(self,row['state'],target=task)
            if phase in ('release','initial_retreat'):
                raw=probe(self,row['state'],target=task)
                rule=TargetReleaseLipRule(task,self.tool,self.records[task]['natural_flat_region_local_mm'],self.proxy,
                    active=part.get('release_contact_active',False),previous_height=part.get('release_contact_height'))
                snap=rule.apply(snap,raw,phase=phase,sample_index=len(self.report['queries']))
                part.update(release_contact_active=rule.active,release_contact_height=rule.previous_height)
                snap['release_contact_events']=rule.events
        independent=not snap['within_limits'] or (not snap['collision_free'] and not snap['collisions']['unexpected'])
        snap['collision_free']=snap['collisions']['collision_free']=not independent and not snap['collisions']['unexpected']
        row.update(snapshot=snap,phase=phase,status='pass' if snap['collision_free'] else 'collision' if measured_issues(snap) else 'unresolved')
        self.report['queries'].append({'operation':self.report['active_operation'],'task':task,'robot':robot,
            **copy.deepcopy(row),'wall_time_s':time.perf_counter()-before})
        return row
    def tool_event(self,state,task,robot,event):
        trial=super().tool_event(state,task,robot,event)
        if event=='release' and robot=='Fanuc':
            self.apply(trial);raw=probe(self,trial,target=task)
            audit=compare_contacts(self.probes[task],raw,self.tool,self.records[task]['natural_flat_region_local_mm'],self.proxy,self.api.pose_error,target=task)
            self.report['release_contact_audits'].append({'task':task,**audit})
            if not audit['same_intentional_contact']:
                self.report['rejected_event_state']=trial
                raise CycleStop('release_target_contact_mismatch:'+task,'contact_geometry_mismatch')
            trial['parts'][task].update(release_contact_target=task,release_contact_active=True,release_contact_height=None)
        return trial


def run(output,preflight_only=False):
    output=Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:
        raise ValueError('Fresh ignored output required')
    actions,initial,expected_final,candidate,profile,preflight=build()
    report={'schema':'case2_verified_chain_continuous_replay_v1','variant':VARIANT,'seed':7,'preflight':preflight,
        'timing_profile':profile,'candidate':candidate,'initial_state':initial,'operations':[],
        'queries':[],'terminal_PLACE_witnesses':[],'release_contact_audits':[],'makespan_s':None,
        'cycle_complete':False,'replay_started':False,'active_operation':None}
    report['implementation_sha256']={str(Path(__file__).relative_to(ROOT)):digest(__file__)}
    geometry_path=D/'p7_terminal_witness_topology_v1.json'
    geometry=json.loads(geometry_path.read_text())
    for key,sha in geometry['input_sha256'].items():
        if digest(ROOT/key)!=sha:raise ValueError('P7 geometric analysis input changed')
    report['P7_P0_numerical_discrepancy']={'source':str(geometry_path),'sha256':digest(geometry_path),
        'raw_compound_volume_mm3':geometry['actual_P7_P0']['forward']['common']['reported_common_Volume_mm3'],
        'sum_closed_solid_volumes_mm3':geometry['actual_P7_P0']['forward']['common']['sum_solid_volume_mm3'],
        'OnlyClosed_volume_mm3':geometry['actual_P7_P0']['forward']['common']['OnlyClosed_volume_mm3'],
        'interpretation':'Aggregate mass-property inconsistency; both quantities positive; original decision and exact-release policy unchanged'}
    if preflight['status']!='pass' or preflight_only:
        report['status']='preflight_rejected' if preflight['status']!='pass' else 'preflight_pass_only'
        output.write_text(json.dumps(report,separators=(',',':'))+'\n');print(json.dumps({'status':report['status'],'preflight':{k:v for k,v in preflight.items() if k!='archive_sha256'}},indent=2));return report
    ledger=CycleBudget(MotionBudget(max_wall_time_s=120.,max_samples=4096,max_segments=128,max_cad_verifications=128),
        CandidateBudget(max_wall_time_s=600.,max_samples=20000,max_segments=512,max_ik_trials=1,max_cad_verifications=512))
    report['budget']={'operation':asdict(ledger.task),'total':asdict(ledger.candidate),'IK_search':False,'fallback_search':False}
    _,cad_hashes=cad_inputs();engine=backend=None
    try:
        with ReplaySession(candidate,ledger,report,cad_hashes) as backend:
            restored=backend.initial_state()
            if physical(restored)!=physical(initial):raise CycleStop('initial_state_discontinuity','incomplete')
            engine=CycleEngine(backend,restored,ledger,profile['profile'],7,lambda m:print(m,flush=True));report['replay_started']=True
            for r in ('UR5e','Fanuc'):engine.state=engine.sample(engine.state,r,None,'initial_HOME')['state']
            for idx,op in enumerate(actions):
                report['active_operation']=idx;backend.operation=op;ledger.begin(str(idx)+':'+op['kind'])
                cost=ledger.report();print('REPLAY '+str(idx)+' '+str(op['task'])+' '+op['kind']+' '+str(op.get('stage','')),flush=True)
                if op['kind']=='motion':engine.connect(op['robot'],op['task'],op['stage'],op['legs'][-1]['samples'][-1]['joints_rad'])
                elif op['kind']=='commit':engine.commit_task(op['task'],op['robot'])
                else:engine.event(op['task'],op['robot'],op['kind'])
                if op.get('anchor') is not None:
                    diff=differences(physical(engine.state),physical(op['anchor']))
                    if diff:
                        report['boundary_failure']={'operation':idx,'differences':diff};raise CycleStop('runtime_checkpoint_discontinuity','incomplete')
                report['operations'].append({'index':idx,'kind':op['kind'],'task':op['task'],'stage':op.get('stage'),
                    'status':'pass','time_s':engine.state['time_s'],'cost':{k:ledger.report()[k]-cost[k] for k in cost}})
            if physical(engine.state)!=physical(expected_final):raise CycleStop('final_state_discontinuity','incomplete')
            if [c['task'] for c in engine.commits]!=['P1','P2','P4','P3','P5','P6','P7']:raise CycleStop('inventory_commit_order','incomplete')
            ledger.guard();report.update(status='pass_continuous_replay',cycle_complete=True,makespan_s=engine.state['time_s'])
    except CycleStop as exc:
        report.update(status=exc.status,reason=str(exc))
        if engine is not None and hasattr(engine,'failure'):report['first_failure']=engine.failure
    except Exception as exc:report.update(status='incomplete',reason=type(exc).__name__+': '+str(exc))
    finally:
        report['computation']=ledger.report()
        if engine is not None:report.update(state=engine.state,connections=engine.connections,events=engine.events,inventory_transitions=engine.commits)
        if backend is not None:
            report.update(CAD=backend.resolver.stats(),CAD_ambiguities=backend.resolver.ambiguities)
            report['CAD_timeouts']=[{'pair':list(k[:2]),'CAD':v} for k,v in backend.resolver.cache.items() if 'TimeoutError' in str(v.get('unresolved_reason'))]
    report['protected_inputs_unchanged']=all(digest(k)==v for k,v in preflight['archive_sha256'].items())
    if not report['protected_inputs_unchanged']:raise RuntimeError('Protected input changed')
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n')
    print(json.dumps({'status':report['status'],'reason':report.get('reason'),'makespan_s':report['makespan_s'],
        'cost':report['computation'],'operation':report['active_operation'],'output':str(output)},indent=2),flush=True)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--preflight-only',action='store_true')
    p.add_argument('--output',type=Path,default=D/'verified_chain_continuous_replay_seed7.json')
    args=p.parse_args();run(args.output,args.preflight_only)
