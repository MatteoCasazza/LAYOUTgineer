"""Offline frozen N5 audit and one isolated cold nominal system control."""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import exploratory_five_v1 as campaign
from compact_export_v2 import HISTORY
from thesis.benchmarks import case2_cycle_checkpoint_v2 as store
read,sha,sealed,unsealed=campaign.read,campaign.sha,campaign.sealed,campaign.unsealed
fingerprint=campaign.legacy.fingerprint
VERSION='case2_n5_frozen_audit_positive_control_v1'
N5=ROOT/'results/case2/n5'


def verified_json(path,ref):
    if sha(path)!=ref['sha256']:raise ValueError('evidence_object_integrity')
    return read(path)


def summarize_bundle(path):
    """Read one immutable operation at a time, without assembling all CAD queries."""
    path=Path(path).resolve();env=read(path);p=env['payload']
    if fingerprint(p)!=env['sha256']:raise ValueError('compact_integrity')
    out={'metadata':p['metadata'],'actions':[],'events':[],'connections':[],'audits':[],
         'measured_collision_samples':0,'collisions_by_task':{},'first_collisions_by_task':{},'first_global_collision':None,'query_count':0}
    from measured_feedback_report_v3 import first_collision,fixed
    def process(field,rows,digest):
        if field=='joint_target_generation':out['audits'].extend(rows)
        elif field=='actions':out['actions'].extend(rows)
        elif field=='events':out['events'].extend(rows)
        elif field=='connections':
            out['connections'].extend({k:q.get(k) for k in ('task','robot','from','to','stage','status','duration_s','start_time_s','end_time_s','sampling','samples','replay','duration')} for q in rows)
        elif field=='queries':
            for q in rows:
                out['query_count']+=1;w=first_collision([q],digest)
                if not w:continue
                measured=fixed.measured_collision(w,'rejected_sample_not_whole_layout')
                if not measured:continue
                out['measured_collision_samples']+=1;task=measured.get('task') or 'not_recorded'
                out['collisions_by_task'][task]=out['collisions_by_task'].get(task,0)+1
                out['first_collisions_by_task'].setdefault(task,measured)
                if out['first_global_collision'] is None:out['first_global_collision']=measured
    cp=p.get('checkpoint')
    if cp:
        ce=cp['envelope'];boundary=ce['payload']
        if fingerprint(boundary)!=ce['sha256']:raise ValueError('checkpoint_integrity')
        store._validate(boundary,boundary['identity'],p['metadata']['candidate']['schedule']['actions'])
        objroot=(path.parent/cp['objects']).resolve()
        if not objroot.is_relative_to(path.parent):raise ValueError('checkpoint_path')
        out['checkpoint']={k:boundary[k] for k in ('completed_action_ids','next_action_index','state','consumed')}
        for ref in boundary['evidence']:
            op=verified_json(objroot/(ref['sha256']+'.json'),ref)
            if op['action_id']!=ref['action_id']:raise ValueError('operation_identity')
            for field in ('actions','events','connections'):
                process(field,[v['value'] for v in sorted(op['history'].get(HISTORY[field],[]),key=lambda x:x['index'])],ref['sha256'])
            for field in ('joint_target_generation','queries'):process(field,op.get('runtime_evidence',{}).get(field,[]),ref['sha256'])
            del op
    else:out['checkpoint']=None
    for field in ('actions','events','connections','joint_target_generation','queries'):
        for ref in p['fields'].get(field,{}).get('tail',[]):
            chunk=verified_json(path.parent/'objects'/(ref['sha256']+'.json'),ref)
            if chunk['field']!=field:raise ValueError('tail_field')
            process(field,chunk['rows'],ref['sha256'])
    return out


def offline_frames(candidate):
    """Same frame materialization as session entry; no scene connection or IK."""
    from thesis.benchmarks.case2_static_scene import build_case2_static_scene
    from thesis.benchmarks.case2_cycle_general_pybullet import relocate_scene
    from thesis.benchmarks.case2_endpoint_ik import endpoint_tasks
    from base_pose_audit_v1 import world_frames
    scene=build_case2_static_scene('v2');changes=relocate_scene(scene,candidate['layout']);rows,_=endpoint_tasks(scene)
    if changes:
        import numpy as np
        for task in rows:
            if task['variant']=='P6_X_minus_candidate':
                for name,waypoint in task['waypoints'].items():
                    key='source_P6' if name in ('pre_grasp','grasp','retreat_pick') else 'assembly_fixture'
                    if key in changes:waypoint['world_transform']=(changes[key]@waypoint['world_transform']).tolist()
    tasks={pid:next(t for t in rows if t['part']==pid and t['robot']==a['robot'] and t['variant']==a['grasp_variant']) for pid,a in candidate['allocation'].items()}
    return world_frames(scene,tasks)


def freeze(root):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_audit_root_required')
    before=campaign.history.inventory(N5);campaign.verify(N5)
    journals=0
    for log in N5.rglob('progress.jsonl'):
        if (log.parent/'journal_pending.json').exists():raise ValueError('pending_journal')
        _,_,last=campaign.engine.Journal._prefix(None,log.read_bytes())
        if last!=read(log.parent/'status.json')['last_progress']:raise ValueError('journal_status')
        events=[json.loads(x) for x in log.read_bytes().splitlines()];keys=[e['event_key'] for e in events if 'event_key'in e]
        if len(keys)!=len(set(keys)):raise ValueError('duplicate_journal_event')
        journals+=1
    rows={m:campaign.legacy.rows(N5,m) for m in campaign.METHODS}
    expected={'random':5,'ga':50,'base':30,'rcp':30}
    if {m:len(rr) for m,rr in rows.items()}!=expected:raise ValueError('slot_counts')
    if [sum(bool(r.get('physics_executed')) for r in rows[m]) for m in ('base','rcp')]!=[14,30]:raise ValueError('physical_counts')
    if sum(len(list((N5/m).glob('*/proposal_*/proposal.json'))) for m in rows)!=115:raise ValueError('bound_counts')
    if any(not p.with_name('summary.json').exists() for p in N5.glob('*/*/proposal_*/proposal.json')):raise ValueError('pending_slot')
    if before!=campaign.history.inventory(N5):raise ValueError('source_changed_during_freeze')
    root.mkdir(parents=True)
    value={'schema':VERSION,'status':'FROZEN_READ_ONLY','root':str(N5),'manifest_sha256':sha(N5/'manifest.json'),
        'files':before,'inventory_sha256':fingerprint(before),'journals_verified':journals,'counts':expected,
        'physical_entries':44,'protected_historical':campaign.snapshot(),'case1_sha256':unsealed(N5/'manifest.json')['case1_sha256'],
        'freeze_semantics':'external immutable inventory; no attribute, manifest or result changes inside n5; do not resume this run'}
    sealed(root/'freeze.json',value);return value


def verify_frozen(root):
    f=unsealed(Path(root)/'freeze.json')
    if campaign.history.inventory(N5)!=f['files']:raise ValueError('n5_changed_after_freeze')
    if campaign.snapshot()!=f['protected_historical']:raise ValueError('historical_changed')
    if {str(p.relative_to(ROOT)):sha(p) for p in campaign.legacy.offline_plan.CASE1_FILES}!=f['case1_sha256']:raise ValueError('Case1_changed')
    return f


def audit(root):
    root=Path(root).resolve();f=verify_frozen(root);records=[];feedback_status=[];groups=[]
    for method in ('base','rcp'):
        arm=N5/method
        for g in range(5):
            if g<4:
                d=arm/f'generation_{g+1:03d}';fb=read(d/'feedback.json')
                if fb['best'] is not None or len(fb['outcomes'])!=6 or any(not x['source_slot'].startswith(f'{method}/g{g}/') for x in fb['outcomes']):raise ValueError('feedback_history')
                prompt=(d/'prompt.txt').read_text(encoding='utf-8')
                for payload in d.glob('attempt_*_payload.json'):
                    if [x['text'] for x in read(payload)['contents'] if 'text'in x]!=[prompt]:raise ValueError('sent_prompt')
                feedback_status.append({'method':method,'source_generation':g,'sent_generation':g+1,'best':None,'feedback_sha256':sha(d/'feedback.json'),'prompt_sha256':sha(d/'prompt.txt'),'outcomes':[{k:o.get(k) for k in ('source_slot','category','first_stop','endpoint_generation','reachability_certificate')} for o in fb['outcomes']]})
            else:feedback_status.append({'method':method,'source_generation':g,'sent_generation':None,'reason':'N=5 terminal; no sixth API batch or feedback sent'})
            current=[]
            for path in sorted((arm/f'generation_{g:03d}').glob('proposal_*/summary.json')):
                row=read(path)
                if not row.get('physics_executed'):continue
                compact=next((arm/row['evaluation_root']).glob('0000_*/compact_*.json'));bundle=summarize_bundle(compact)
                with campaign.scoped(),campaign.legacy.bound(method,arm):outcome=campaign.engine.model.feedback([row],2)['outcomes'][0]
                stop=outcome['first_stop'];task=stop.get('task');stopaudits=[a for a in bundle['audits'] if a['task']==task]
                rec={'slot':row['pilot_slot'],'candidate_sha256':row['candidate_sha256'],'method':method,'generation':g,
                     'category':row['category'],'first_stop':stop,'endpoint_checks':outcome.get('endpoint_checks'),
                     'all_task_FK_audits':bundle['audits'],'stop_task_FK_audits':stopaudits,
                     'measured_collision_samples':bundle['measured_collision_samples'],'collisions_by_task':bundle['collisions_by_task'],
                     'first_global_collision':bundle['first_global_collision'],'first_stop_task_collision':bundle['first_collisions_by_task'].get(task),
                     'computation':row.get('computation'),'wall_evaluation_s':row['evaluation_wall_s'],'edge_costs':bundle['metadata'].get('edge_costs'),
                     'budget_stops':bundle['metadata'].get('budget_stops'),'checkpoint':bundle['checkpoint'],
                     'compact_path':str(compact.relative_to(N5)),'compact_sha256':sha(compact),'initial_state':bundle['metadata'].get('initial_state'),
                     'feedback_sent_to_generation':g+1 if g<4 else None,'order':read(path.parent/'proposal.json')['candidate']['schedule']['actions']}
                if method=='rcp':
                    candidate=read(path.parent/'proposal.json')['candidate'];layout=candidate['layout'];world=offline_frames(candidate)
                    actual=bundle['metadata']['pilot_scene']['task_frame_sha256']
                    if fingerprint(world)!=actual:raise ValueError('actual_world_frame_hash_mismatch:'+row['pilot_slot'])
                    from thesis.benchmarks.case2_capability_frames_v1 import planar_frame,base_z
                    import numpy as np
                    tcp=world['task_TCP_world']['P1']['pre_grasp'];base=planar_frame(layout['Fanuc_base'],base_z())
                    rec.update(Fanuc_base=layout['Fanuc_base'],source_P1=layout['source_P1'],
                        distance_XY_m=math.hypot(layout['Fanuc_base']['x']-layout['source_P1']['x'],layout['Fanuc_base']['y']-layout['source_P1']['y']),
                        P1_pre_grasp_world=tcp,P1_pre_grasp_Fanuc=(np.linalg.inv(base)@tcp).tolist(),
                        scene_task_frame_sha256=actual,frame_hash_matches_actual_scene=True)
                records.append(rec);current.append(rec)
                print(json.dumps({'event':'offline_audit_slot','slot':rec['slot'],'stop':stop,'completed':(bundle['checkpoint'] or {}).get('completed_action_ids',[])}),flush=True)
                del bundle
            groups.append({'method':method,'generation':g,'physical_entries':len(current),'stops':[x['first_stop'] for x in current],
                'qualified_FK_all_tasks':sum(a['accepted'] for x in current for a in x['all_task_FK_audits']),
                'qualified_FK_stop_task':sum(a['accepted'] for x in current for a in x['stop_task_FK_audits']),
                'measured_collision_samples':sum(x['measured_collision_samples'] for x in current),
                'IK_trials':sum((x['computation'] or {}).get('ik_trials',0) for x in current),
                'samples':sum((x['computation'] or {}).get('samples',0) for x in current),'CAD':sum((x['computation'] or {}).get('cad_verifications',0) for x in current),
                'active_wall_s':sum((x['computation'] or {}).get('wall_time_s',0) for x in current),
                'evaluation_wall_s':sum(x['wall_evaluation_s'] for x in current),
                'distance_XY_range_m':[min(x['distance_XY_m'] for x in current),max(x['distance_XY_m'] for x in current)] if method=='rcp' else None})
    data={'schema':VERSION,'freeze_sha256':sha(root/'freeze.json'),'records':records,'groups':groups,'feedback':feedback_status,
          'interpretation':'A rejected measured sample is a branch witness; FK/work exhaustion is inconclusive, not an impossibility proof. Last generation has no subsequent feedback.'}
    sealed(root/'audit.json',data);verify_frozen(root);return data


def nominal_control_input():
    source=campaign.engine.pilot.model.nominal()
    if fingerprint(source)!='5740d39ed59814c6f584ed72b28d3ee27e1688635ace2fe5537ebff9d7d8a19b':raise ValueError('nominal_identity')
    selector=campaign.model.old.previous.legacy.selector
    ids=[a['id'] for a in source['schedule']['actions']]
    record=next(r for r in selector.catalog()['records'] if r['order']==ids)
    candidate=selector.decode({'layout':source['layout'],'order_id':record['order_id']})
    if candidate['layout']!=source['layout'] or candidate['allocation']!=source['allocation']:raise ValueError('nominal_semantics')
    ancestors={};changes=[]
    for original,new in zip(source['schedule']['actions'],candidate['schedule']['actions']):
        ancestors[original['id']]=set(original['after'])
        for parent in original['after']:ancestors[original['id']].update(ancestors[parent])
        if {k:v for k,v in original.items() if k!='after'}!={k:v for k,v in new.items() if k!='after'} or not set(new['after'])<=ancestors[original['id']]:raise ValueError('nominal_schedule_changed')
        if original!=new:changes.append({'action':original['id'],'old_after':original['after'],'canonical_after':new['after']})
    return source,candidate,record['order_id'],changes


def prepare_control(root,audit_root,*,technical=False):
    root=Path(root).resolve();audit_root=Path(audit_root).resolve();verify_frozen(audit_root)
    if root.exists():raise ValueError('fresh_control_root_required')
    source,candidate,order_id,changes=nominal_control_input()
    root.mkdir(parents=True);evaluation=root/'evaluation';evaluation.mkdir();(evaluation/'candidates').mkdir()
    campaign.legacy.atomic_json(evaluation/'candidates/0000.json',candidate)
    em={'schema':VERSION+'_single_evaluation','count':1,'planning_seed':7,
        'candidates':[{'index':0,'path':'candidates/0000.json','sha256':fingerprint(candidate),'file_sha256':sha(evaluation/'candidates/0000.json')}],
        'validator':campaign.engine.pilot.validator_contract(),'reachability_preflight':campaign.engine.pilot.preflight_contract()}
    campaign.legacy.atomic_json(evaluation/'manifest.json',em)
    campaign.legacy.atomic_json(evaluation/'results.json',{'schema':'case2_pilot_results_v1','rows':[],'sha256':fingerprint([])})
    campaign.legacy.atomic_json(evaluation/'state.json',{'schema':'case2_pilot_state_v1','next_index':0,'consumed':0,'active':None,'finished':False})
    world=offline_frames(candidate)
    m={'schema':VERSION+'_positive_control','technical_fake_only':technical,'candidate_sha256':fingerprint(candidate),
       'nominal_source_candidate_sha256':fingerprint(source),'order_id':order_id,'explicit_redundant_precedence_encoding':changes,
       'nominal_file_sha256':sha(campaign.engine.pilot.model.NOMINAL),'source_n5_manifest_sha256':sha(N5/'manifest.json'),
       'freeze_sha256':sha(audit_root/'freeze.json'),'audit_root':str(audit_root),'evaluator_code_sha256':campaign.hashes(),
       'driver_sha256':sha(Path(__file__)),'evaluation_manifest_sha256':sha(evaluation/'manifest.json'),
       'world_frames':world,'world_frame_sha256':fingerprint(world),'validator':em['validator'],'planning_seed':7,
       'initialization':'cold start, no checkpoint restore, no trajectory_reference; exactly one evaluation',
       'scope':'system control only; excluded from n5 slots, GA, prompts and algorithm best',
       'retry':'forbidden; never call native again after execution_started'}
    sealed(root/'manifest.json',m);return m


def verify_control(root):
    root=Path(root).resolve();m=unsealed(root/'manifest.json');verify_frozen(m['audit_root'])
    if sha(Path(m['audit_root'])/'freeze.json')!=m['freeze_sha256'] or sha(campaign.engine.pilot.model.NOMINAL)!=m['nominal_file_sha256']:raise ValueError('control_input_provenance')
    if m['driver_sha256']!=sha(Path(__file__)) or m['evaluator_code_sha256']!=campaign.hashes():raise ValueError('control_code_integrity')
    if fingerprint(m['validator'])!=fingerprint(campaign.engine.pilot.validator_contract()) or m['validator']!=unsealed(N5/'manifest.json')['validator']:raise ValueError('control_validator_identity')
    e=root/'evaluation';em=read(e/'manifest.json');c=read(e/'candidates/0000.json')
    if sha(e/'manifest.json')!=m['evaluation_manifest_sha256'] or fingerprint(c)!=m['candidate_sha256'] or sha(e/'candidates/0000.json')!=em['candidates'][0]['file_sha256']:raise ValueError('control_candidate_integrity')
    if c!=nominal_control_input()[1]:raise ValueError('control_nominal_changed')
    if fingerprint(offline_frames(c))!=m['world_frame_sha256']:raise ValueError('control_frames_changed')
    return m


def run_control(root,*,execute=False,evaluate=None):
    root=Path(root).resolve();m=verify_control(root);e=root/'evaluation'
    if not execute:raise ValueError('explicit_control_execution_required')
    if m['technical_fake_only']!=(evaluate is not None):raise ValueError('control_fake_real_mixing')
    if (root/'execution_started.json').exists() or (e/'execution_started.json').exists():raise ValueError('single_control_already_started_no_retry')
    sealed(root/'execution_started.json',{'manifest_sha256':sha(root/'manifest.json'),'started_unix_s':time.time(),'resume':False})
    started=time.perf_counter();pilot=campaign.engine.pilot
    def verifier(path):
        if Path(path).resolve()!=e:raise ValueError('wrong_evaluation_root')
        verify_control(root);return read(e/'manifest.json')
    with patch.object(pilot,'verified',verifier):state=pilot.run(e,resume=False,evaluate=evaluate or pilot.native)
    sealed(root/'execution_receipt.json',{'wall_s':time.perf_counter()-started,'state':state,'native_calls_authorized':1,'resume':False})
    verify_frozen(m['audit_root']);return state


def report_control(root):
    root=Path(root).resolve();m=verify_control(root);rr=read(root/'evaluation/results.json')['rows']
    if not rr:return {'status':'no_sealed_result','no_retry':True}
    row=rr[0];directory=(root/'evaluation'/row['source']).parent;compacts=sorted(directory.glob('compact_*.json'))
    if not compacts:
        data={'scope':m['scope'],'result':row,'infrastructure_error':read(root/'evaluation'/row['source'])}
    else:
        bundle=summarize_bundle(compacts[-1]);meta=bundle['metadata']
        data={'scope':m['scope'],'result':row,'evaluation_status':meta['evaluation_status'],'failure_reasons':meta.get('failure_reasons'),
            'actions':bundle['actions'],'connections':bundle['connections'],'events':bundle['events'],'FK_audits':bundle['audits'],
            'computation':meta.get('computation'),'edge_costs':meta.get('edge_costs'),'budget_stops':meta.get('budget_stops'),
            'first_global_collision':bundle['first_global_collision'],'collisions_by_task':bundle['collisions_by_task'],
            'initial_state':meta.get('initial_state'),'final_state':meta.get('state'),'checkpoint':bundle['checkpoint'],
            'scene':meta.get('pilot_scene'),'frame_hash_matches_preregistered':(meta.get('pilot_scene') or {}).get('task_frame_sha256')==m['world_frame_sha256'],
            'compact':str(compacts[-1].relative_to(root)),'compact_sha256':sha(compacts[-1]),'wall':unsealed(root/'execution_receipt.json')}
    sealed(root/'report.json',data);sealed(root/'artifact_inventory.json',campaign.history.inventory(root));verify_frozen(m['audit_root']);return data


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('freeze','audit','prepare-control','run-control','report-control'))
    p.add_argument('--root',type=Path,required=True);p.add_argument('--audit-root',type=Path);p.add_argument('--execute',action='store_true');a=p.parse_args()
    if a.mode=='freeze':v=freeze(a.root);out={k:v[k] for k in ('status','manifest_sha256','inventory_sha256','journals_verified','counts','physical_entries')}
    elif a.mode=='audit':v=audit(a.root);out={'groups':v['groups'],'records':len(v['records'])}
    elif a.mode=='prepare-control':v=prepare_control(a.root,a.audit_root);out={k:v[k] for k in ('schema','candidate_sha256','world_frame_sha256','validator')}
    elif a.mode=='run-control':out=run_control(a.root,execute=a.execute)
    else:v=report_control(a.root);out={k:v.get(k) for k in ('evaluation_status','failure_reasons','result','frame_hash_matches_preregistered')}
    print(json.dumps(out,indent=2))


if __name__=='__main__':main()
