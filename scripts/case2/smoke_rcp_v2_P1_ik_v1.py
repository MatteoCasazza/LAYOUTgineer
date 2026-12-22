"""One RCP-v2 batch and only P1/pre_grasp IK; explicit opt-in, no task/path engine."""
import argparse
import base64
import copy
import json
import os
from pathlib import Path
import sys
import time
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import diagnose_reduced_batch_six_v1 as api
import n5_system_control_v1 as frozen
from journal_windows_v2 import Journal, atomic_json
from thesis.proposers import fanuc_rcp_context_v2 as context
from thesis.experiments import reduced_batch_v1 as batch
from thesis.experiments import case2_vlm_rcp_block_v2 as old
VERSION='case2_rcp_v2_P1_IK_batch6_smoke_v1'
APPROVED=ROOT/'results/case2/offline/rcp_v2_capability_review_20261022'
SOURCE=ROOT/'results/case2/n5/rcp/generation_000/attempt_000_payload.json'
FREEZE=ROOT/'results/case2/offline/n5_frozen_audit_20261022'


def code_hashes():
    values=frozen.campaign.hashes()
    for p in (Path(__file__),Path(api.__file__),Path(context.__file__)):
        values[str(p.relative_to(ROOT))]=frozen.sha(p)
    return values


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    if frozen.campaign.legacy.common.base.check_branch() is False:raise ValueError('branch')
    frozen.verify_frozen(FREEZE)
    approved=frozen.unsealed(APPROVED/'manifest.json')
    for file,digest in approved['new_code_sha256'].items():
        if frozen.sha(ROOT/file)!=digest:raise ValueError('approved_proposal_code_changed')
    prompt=(APPROVED/'initial_prompt_RCP_v2_proposed.txt').read_text()
    original=(ROOT/'results/case2/n5/rcp/initial_prompt.txt').read_text()
    if prompt!=context.replace_block(original) or old.strip_block(prompt)!=old.strip_block(original):raise ValueError('exact_RCP_delta')
    if 'nominal_selector_example' in prompt:raise ValueError('nominal_example_forbidden')
    payload=api.read(SOURCE);payload['contents'][0]['text']=prompt
    if payload['config'].get('seed')!=7 or payload['config']['responseSchema']!=batch.schema():raise ValueError('source_seed_schema')
    root.mkdir(parents=True);(root/'journal').mkdir();(root/'slots').mkdir();(root/'invocations').mkdir()
    api.create(root/'api',{'B':payload},technical=technical,provenance={'source_sha256':{str(SOURCE.relative_to(ROOT)):frozen.sha(SOURCE)}})
    api.save(root/'prompt.txt',{'text':prompt})
    api.seal(root/'numeric_provenance.json',{'model':context.model(),'approved_provenance_sha256':frozen.sha(APPROVED/'numeric_provenance.json')})
    blob=next(p['inline_data'] for p in payload['contents'] if 'inline_data'in p)
    m={'version':VERSION,'technical_fake_only':technical,'proposal_slots':6,'logical_requests':1,'generation_seed':7,'planning_seed':7,
       'model':payload['model'],'temperature':payload['config']['temperature'],'PNG_sha256':api.digest(base64.b64decode(blob['data_base64'])),
       'schema_sha256':batch.sha(payload['config']['responseSchema']),'code_sha256':code_hashes(),
       'source_n5_manifest_sha256':frozen.sha(ROOT/'results/case2/n5/manifest.json'),
       'approved_proposal_manifest_sha256':frozen.sha(APPROVED/'manifest.json'),
       'inputs':{str(p.relative_to(root)):frozen.sha(p) for p in (root/'api/manifest.json',root/'prompt.txt',root/'numeric_provenance.json')},
       'request_sha256':frozen.sha(root/'api/requests/B.json'),
       'scope':'Only Fanuc P1/pre_grasp candidate generation/FK; no collision certification, paths, task execution, refinement or M/J',
       'seed_semantics':'Gemini generation seed 7; planning reference 7 (no paths); unchanged native Fanuc seed portfolio SEARCH.fanuc_rng_seed=1701, HOME/midpoint plus 24 random starts',
       'IK_policy':'unchanged GeneralCycleSession.candidates; fresh scene each decoded selector, full 26 trials unless original work/time cap stops it; equivalent in-limit joint representations and original FK tolerances',
       'diagnostics_not_gates':'Domain, existing UR5e preflight and new Fanuc bound are recorded only. Every decoded finite selector attempts P1 IK, including out-of-domain and bound-violating layouts. Malformed selectors cannot define an IK target.',
       'budgets':{'IK_trials_max':26,'edge_wall_s':120,'task_wall_s':600,'candidate_wall_s':1800,'hard_global_wall_cap':False},
       'retry':'503 once; never 400; API ambiguous send never automatically repeated; IK started without sealed result becomes infrastructure_error, never automatically rerun',
       'stop':'six slots only; infrastructure failure seals affected slot and halts, resume continues pending slots; no replacement or cache',
       'accounting':'six reserved proposal slots close even on terminal API error; model entries/responses and API attempts remain separate; duplicates consume their own slots',
       'M':None,'J':None}
    api.seal(root/'manifest.json',m);j=Journal(root/'journal');j.write('prepared',event_key='prepared',slots=6,API_calls=0,IK_calls=0)
    return verify(root)


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['code_sha256']!=code_hashes():raise ValueError('smoke_code_integrity')
    if m['proposal_slots']!=6 or m['generation_seed']!=7 or m['planning_seed']!=7:raise ValueError('slot_seed_integrity')
    for path,digest in m['inputs'].items():
        if frozen.sha(root/path)!=digest:raise ValueError('smoke_input_integrity')
    if frozen.sha(APPROVED/'manifest.json')!=m['approved_proposal_manifest_sha256']:raise ValueError('approved_provenance_integrity')
    if frozen.sha(root/'api/requests/B.json')!=m['request_sha256']:raise ValueError('payload_integrity')
    api.verify(root/'api');frozen.verify_frozen(FREEZE)
    log=root/'journal/progress.jsonl'
    if log.exists() and not (root/'journal/journal_pending.json').exists():
        unused,unused,last=Journal._prefix(None,log.read_bytes())
        if last!=api.read(root/'journal/status.json')['last_progress']:raise ValueError('journal_status_integrity')
    if (root/'api/B/result.json').exists():
        receipt_sha=frozen.sha(root/'api/B/result.json')
        for p in (root/'slots').glob('*/result.json'):
            row=api.unseal(p);intent=api.unseal(p.with_name('started.json'))
            if row['basis']!=intent or intent['API_result_sha256']!=receipt_sha:raise ValueError('slot_receipt_binding')
    if (root/'report.json').exists():
        report=api.unseal(root/'report.json')
        for index,digest in report['slot_result_sha256'].items():
            if frozen.sha(root/'slots'/index/'result.json')!=digest:raise ValueError('report_slot_integrity')
    return m


def native_IK(candidate, expected_frames, progress):
    # All physical imports are lazy; prepare/verify/tests never open a scene.
    import numpy as np
    import pybullet as p
    from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
    from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
    from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
    from thesis.benchmarks.case2_cycle_v2 import CycleStop
    from run_base_region_six_v1 import budgets
    from base_pose_audit_v1 import check_bases,world_frames
    edge,task,total,unused=budgets();report={'joint_target_generation':[]};checks=[]
    ledger=EdgeCycleBudget(task,total,edge=edge,heartbeat=lambda l:progress('IK_heartbeat',cost=l.report()))
    class OnlyIK(GeneralCycleSession):
        def __init__(self,candidate,ledger,report):
            # Reuse actual scene/frame/robot initialization but start no CAD worker.
            PyBulletCycleSession.__init__(self,candidate,ledger)
            self.report=report;self.actual_task=None;self.probes={}
        def plan(self,*a,**k):raise RuntimeError('paths_forbidden')
        def check(self,*a,**k):raise RuntimeError('collision_certification_out_of_scope')
        def tool_event(self,*a,**k):raise RuntimeError('tool_events_forbidden')
    started=time.perf_counter();load_s=None;options=[];reason=None;status='search_inconclusive'
    ledger.begin('P1')
    with OnlyIK(candidate,ledger,report) as session:
        initial=session.initial_state();session.apply(copy.deepcopy(initial));roots=check_bases(session)
        world=np.asarray(session.tasks['P1']['waypoints']['pre_grasp']['world_transform'])
        if not np.allclose(world,expected_frames['T_world_TCP'],atol=1e-12,rtol=0):raise ValueError('P1_target_frame_mismatch')
        target_base=np.linalg.inv(roots['Fanuc']['T_world_root'])@world
        if not np.allclose(target_base,expected_frames['T_base_TCP'],atol=2e-6,rtol=0):raise ValueError('P1_base_frame_mismatch')
        record={'initial_state':initial,'roots':roots,'mapping':session.mapping,'target_TCP_world':world.tolist(),
                'target_TCP_base':target_base.tolist(),'all_task_frame_sha256':context.fingerprint(world_frames(session.scene,session.tasks)),
                'IK_search_config':copy.deepcopy(session.api.SEARCH)}
        valid=session.api.fk_valid
        def observed(residual):
            accepted=valid(residual)
            joints=[p.getJointState(session.robots['Fanuc']['body'],j)[0] for j in session.robots['Fanuc']['arm_joint_indices']]
            checks.append({'FK_residual':copy.deepcopy(residual),'accepted':accepted,
               'joints_rad':joints,'within_joint_limits':session.api.in_limits(joints,session.limits['Fanuc'])})
            return accepted
        session.api.fk_valid=observed
        load_s=time.perf_counter()-started;ledger.begin_edge('P1:pre_grasp');ik_start=time.perf_counter()
        try:
            options=session.candidates(copy.deepcopy(initial),'Fanuc','P1','pre_grasp',ledger)
            status='FK_qualified' if options else 'search_inconclusive';reason=None if options else 'zero_FK_qualified_in_recorded_trials'
        except CycleStop as exc:
            status='search_inconclusive';reason=str(exc)
        finally:
            ik_s=time.perf_counter()-ik_start;ledger.close_edge()
        final=session.initial_state()
        actual={name:[p.getJointState(arm['body'],j)[0] for j in arm['arm_joint_indices']] for name,arm in session.robots.items()}
        if final!=initial or any(actual[n]!=initial['robots'][n]['joints_rad'] for n in actual):raise ValueError('IK_probe_state_not_restored')
        record.update(final_state=final,restored_joints_rad=actual)
    audit=report['joint_target_generation']
    if len(audit)!=1 or audit[0]['task']!='P1' or audit[0]['stage']!='pre_grasp' or audit[0]['IK_trials']>26:raise ValueError('IK_scope_or_quota')
    return {'status':status,'reason':reason,'IK_trials':audit[0]['IK_trials'],'FK_qualified':audit[0]['accepted'],
       'generation_audit':audit,'FK_checks':checks,'options':options,'state_and_frames':record,
       'computation':ledger.report(),'budget_stops':ledger.exhaustions,'edge_costs':ledger.edge_rows(),
       'wall_s':time.perf_counter()-started,'loading_s':load_s,'IK_wall_s':ik_s,
       'collision_certified':False,'paths':0,'tasks_executed':0,'M':None,'J':None}


def basis_for(index, entry, receipt_sha):
    b={'index':index,'API_result_sha256':receipt_sha,'response_entry':copy.deepcopy(entry),
       'candidate_sha256':entry.get('candidate_sha256'),'duplicate_of':entry.get('duplicate_of'),
       'domain':(entry.get('gate') or {}).get('domain'),'existing_reachability':(entry.get('gate') or {}).get('reachability'),
       'necessary_certificate':None,'frames':None,'M':None,'J':None,'slot_consumed':True}
    candidate=entry.get('candidate')
    if candidate:
        f=context.frames(candidate);b.update(frames=f,necessary_certificate=context.certificate(f['T_base_TCP']))
    return b


def emit(journal,key,event,**details):
    log=journal.directory/'progress.jsonl'
    if log.exists() and any(json.loads(line).get('event_key')==key for line in log.read_bytes().splitlines()):return
    journal.write(event,event_key=key,**details);print(json.dumps({'event':event,**details},sort_keys=True),flush=True)


def status(root):
    root=Path(root);rows=[api.unseal(p) for p in sorted((root/'slots').glob('*/result.json'))]
    receipt=api.unseal(root/'api/B/result.json') if (root/'api/B/result.json').exists() else None
    attempts=[api.unseal(p) for p in sorted((root/'api/B').glob('attempt_*_receipt.json'))]
    ended=[api.unseal(p) for p in (root/'invocations').glob('*_ended.json')]
    return {'version':VERSION,'slots_reserved':6,'slots_consumed':len(rows),'pending':[i for i in range(6) if i not in {r['basis']['index'] for r in rows}],
       'model_entries_received':(receipt or {}).get('batch_response',{}).get('model_entries_received'),
       'HTTP_status':(receipt or {}).get('status'),'API_attempts':len(attempts),'API_wall_s':sum(a.get('wall_s',0) for a in attempts),
       'decoded_slots':sum(bool(r['basis']['response_entry'].get('candidate')) for r in rows),
       'domain_valid':sum((r['basis']['domain'] or {}).get('in_domain') is True for r in rows),
       'necessary_bound_respected':sum(r['basis']['necessary_certificate'] is not None and not r['basis']['necessary_certificate']['necessary_condition_violated'] for r in rows),
       'IK_executed':sum(r['IK'].get('executed') is True for r in rows),
       'FK_qualified_slots':sum((r['IK'].get('FK_qualified') or 0)>0 for r in rows),
       'duplicates':sum(r['basis']['duplicate_of'] is not None for r in rows),
       'IK_wall_s':sum(r['IK'].get('wall_s',0) for r in rows),'completed_invocation_wall_s':sum(r['wall_s'] for r in ended),
       'uncertain_invocations':len(list((root/'invocations').glob('*_started.json')))-len(ended),
       'rows':rows,'slot_result_sha256':{p.parent.name:frozen.sha(p) for p in (root/'slots').glob('*/result.json')},'M':None,'J':None}


def run(root,*,technical=False,sender=None,ik=None,after_send=None,after_IK=None):
    root=Path(root).resolve();m=verify(root)
    if m['technical_fake_only']!=technical or technical!=(ik is not None):raise ValueError('fake_live_separation')
    if not technical and sender is None and not (root/'api/B/result.json').exists() and 'GEMINI_API' not in os.environ:
        raise ValueError('credential_absent_before_send_intent')
    with api.lock(root):
        journal=Journal(root/'journal');journal.recover()
        if (root/'report.json').exists():return api.unseal(root/'report.json')
        invocation=len(list((root/'invocations').glob('*_started.json')));prefix=root/'invocations'/f'{invocation:03d}'
        api.seal(Path(str(prefix)+'_started.json'),{'started_unix_s':time.time()});started=time.perf_counter()
        try:
            def send(payload):
                if sender is not None:return sender(payload)
                secret=os.environ.get('GEMINI_API')
                if not secret:raise RuntimeError('credential_absent_no_call')
                return api.sdk_call(payload,secret=secret)
            outcome=api.run(root/'api',send,technical=technical,after_send=after_send,sleep=(lambda _:None) if technical else time.sleep)
            if not (root/'api/B/result.json').exists():
                emit(journal,'API_indeterminate','API_indeterminate',reason=outcome['state'])
                return {**status(root),'state':outcome['state']}
            result=api.unseal(root/'api/B/result.json');receipt_sha=frozen.sha(root/'api/B/result.json')
            emit(journal,'API_closed','API_closed',HTTP_status=result.get('status'),slots_reserved=6)
            entries=result['batch_response']['slots']
            if len(entries)!=6:raise ValueError('six_slots_required')
            for index,entry in enumerate(entries):
                directory=root/'slots'/f'{index:03d}';target=directory/'result.json';intent=directory/'started.json'
                if target.exists():continue
                if intent.exists():
                    basis=api.unseal(intent);checked={'status':'infrastructure_error','reason':'interrupted_IK_uncertain_no_automatic_repeat','executed':None,'FK_qualified':None}
                else:
                    basis=basis_for(index,entry,receipt_sha);api.seal(intent,basis)
                    emit(journal,f'slot_{index}_start','slot_started',slot=index,domain_category=entry.get('category'))
                    if entry.get('candidate'):
                        try:
                            checked=(ik or native_IK)(entry['candidate'],basis['frames'],lambda kind,**kw:journal.write(kind,slot=index,**kw))
                            checked['executed']=True
                            if checked.get('IK_trials',0)>26:raise ValueError('IK_trial_quota_violated')
                            if after_IK:after_IK(index)
                        except Exception as exc:
                            from thesis.benchmarks.case2_cycle_v2 import CycleStop
                            checked={'status':'search_inconclusive' if isinstance(exc,CycleStop) else 'infrastructure_error',
                                     'reason':str(exc) if isinstance(exc,CycleStop) else type(exc).__name__,
                                     'executed':True,'FK_qualified':None,'counts_absent':True}
                    else:checked={'status':'not_run_invalid_selector' if entry.get('category')!='infrastructure_error' else 'infrastructure_error','reason':entry.get('reason') or entry.get('error_type'),'executed':False,'FK_qualified':None}
                api.seal(target,{'basis':basis,'IK':checked})
                emit(journal,f'slot_{index}_closed','slot_closed',slot=index,IK_status=checked['status'],FK_qualified=checked.get('FK_qualified'))
                # Terminal provider errors account for all six reservations; physical errors stop remaining work.
                if checked['status']=='infrastructure_error' and entry.get('candidate'):break
        finally:
            api.seal(Path(str(prefix)+'_ended.json'),{'wall_s':time.perf_counter()-started})
            report=status(root);atomic_json(root/'progress.json',report)
        report=status(root)
        if not report['pending']:
            api.seal(root/'report.json',report);emit(journal,'finished','finished',slots_consumed=6,FK_qualified_slots=report['FK_qualified_slots'],necessary_bound_respected=report['necessary_bound_respected'])
        return report


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('mode',choices=('prepare','verify','resume'));parser.add_argument('--root',type=Path,required=True);parser.add_argument('--execute',action='store_true');args=parser.parse_args()
    try:
        if args.mode=='prepare':value=prepare(args.root)
        elif args.mode=='verify':verify(args.root);value=status(args.root)
        else:
            if not args.execute:raise ValueError('explicit_execute_required')
            value=run(args.root)
        print(json.dumps({k:v for k,v in value.items() if k not in ('rows','code_sha256')},sort_keys=True))
    except Exception as exc:
        print(json.dumps({'state':'stopped','error_type':type(exc).__name__}));raise SystemExit(1)


if __name__=='__main__':main()
