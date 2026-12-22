"""One preregistered slot4 cold HandoffCase2Evaluator run; no Gemini."""
import argparse
import copy
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import smoke_rcp_card_v4_batch6 as batch
import evaluate_seed9_admitted_four_v1 as shared
from journal_windows_v2 import Journal,atomic_json
from compact_export_v2 import CheckpointObserver,save_compact
from thesis.benchmarks.handoff_evaluator_v1 import HandoffCase2Evaluator
from thesis.benchmarks.handoff_home_v1 import HandoffHomePolicy
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from phase_timing import Timings
api,pilot=shared.api,shared.pilot
SOURCE=batch.DEFAULT_ROOT
SELECTED=(4,)
VERSION='case2_RCP_card_v4_slot4_handoff_cold_v1'
DEFAULT_ROOT=ROOT/'results/case2/diagnostic/rcp_card_v4_slot4_handoff_cold_seed7_20261023'
_original_extract=shared.saved.extract


def source_audit():
    batch.verify(SOURCE)
    receipt=api.unseal(SOURCE/'api/B/result.json')
    if receipt['status']!=200:raise ValueError('HTTP_200_required')
    text=receipt['raw_response_text_redacted'];decoded=receipt['batch_response']
    if api.digest(text.encode())!=decoded['response_text_sha256']:raise ValueError('raw_response_hash')
    with batch.base.protocol.binding():
        if batch.base.batch.consume(text)!=decoded:raise ValueError('raw_decoder_gate_binding')
    rows=[]
    for row in decoded['slots']:
        i=row['index'];path=SOURCE/'slots'/f'{i:03d}'/'result.json'
        saved=api.unseal(path)
        if saved!=batch.slot_payload(SOURCE,row):raise ValueError('source_slot_binding')
        rows.append({'source_slot':i,'candidate':row.get('candidate'),
            'candidate_sha256':row.get('candidate_sha256'),'raw_entry_sha256':row.get('entry_sha256'),
            'category':row['category'],'gate':row.get('gate'),'duplicate_of':row.get('duplicate_of'),
            'slot_result_sha256':batch.base.sha(path),'observational_margins':saved['audit_P3_P6_margins']})
    if [x['source_slot'] for x in rows if (x['gate'] or {}).get('admitted')]!=list(SELECTED):
        raise ValueError('only_slot4_no_substitution')
    return rows


def hashes():
    result={**batch.hashes(),**shared.hashes()}
    for name in ('handoff_home_v1.py','handoff_evaluator_v1.py','handoff_replay_v1.py'):
        path=ROOT/'src/thesis/benchmarks'/name;result[str(path)]=batch.base.sha(path)
    result[str(Path(__file__).resolve())]=batch.base.sha(__file__)
    return result


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists() or root==SOURCE or SOURCE in root.parents:raise ValueError('fresh_root_required')
    shared.frozen.campaign.legacy.common.base.check_branch()
    rows=source_audit();candidate=rows[4]['candidate'];contract=pilot.validator_contract()
    if [contract[k]['max_wall_time_s'] for k in ('edge','task','candidate')]!=[120,600,1800]:raise ValueError('budgets_changed')
    canonical,decisions,inserted=HandoffHomePolicy().compile(candidate)
    root.mkdir(parents=True);(root/'journal').mkdir();(root/'slots').mkdir()
    api.seal(root/'source_inventory.json',batch.source.previous.inventory(SOURCE))
    api.seal(root/'six_slot_audit.json',rows)
    api.seal(root/'handoff_plan.json',{'input_sha256':fingerprint(candidate),'execution_sha256':fingerprint(canonical),
        'decisions':decisions,'inserted_actions':sorted(inserted),'schedule':canonical['schedule'],
        'scope':'compiled plan only; no parking motion assumed valid or imported'})
    child=root/'e4';(child/'candidates').mkdir(parents=True);cp=child/'candidates/0000.json';atomic_json(cp,candidate)
    cm={'schema':VERSION+'_single','count':1,'planning_seed':7,
        'candidates':[{'index':0,'path':'candidates/0000.json','sha256':fingerprint(candidate),'file_sha256':batch.base.sha(cp)}],
        'validator':contract,'reachability_preflight':batch.base.reach.contract()}
    atomic_json(child/'manifest.json',cm)
    atomic_json(child/'results.json',{'schema':'case2_pilot_results_v1','rows':[],'sha256':fingerprint([])})
    atomic_json(child/'state.json',{'schema':'case2_pilot_state_v1','next_index':0,'consumed':0,'active':None,'finished':False})
    m={'version':VERSION,'technical_fake_only':technical,'source_root':str(SOURCE),
        'source_manifest_sha256':batch.base.sha(SOURCE/'manifest.json'),
        'source_receipt_sha256':batch.base.sha(SOURCE/'api/B/result.json'),
        'selected_slots':[4],'execution_order':[4],'planning_seed':7,'validator':contract,
        'preflight':batch.base.reach.contract(),'evaluator':'HandoffCase2Evaluator',
        'handoff_policy':HandoffHomePolicy().descriptor(),'code_sha256':hashes(),
        'records':[{'source_slot':4,'child':'e4','candidate_sha256':fingerprint(candidate),
            'manifest_sha256':batch.base.sha(child/'manifest.json'),'candidate_file_sha256':batch.base.sha(cp)}],
        'artifact_sha256':{n:batch.base.sha(root/n) for n in ('source_inventory.json','six_slot_audit.json','handoff_plan.json')},
        'initialization':'cold start, state/clock zero; resume=False, trajectory_reference=None; no imported checkpoint or path',
        'one_shot':'one native evaluation; failure/crash consumes it; sealed results never rerun; no substitutions',
        'budget':'120/600/1800 cooperative search seconds; continuous replay debits the same candidate budget; export overhead separate, not a hard wall cap',
        'stop':'first block or full cycle plus continuous replay; no Gemini',
        'objective':{'M0':pilot.model.M0,'A0':pilot.model.A0,'weights':[.5,.5],'clamping':False,
            'requires':'complete cycle and continuous replay PASS; otherwise M/A/J null'},'Gemini_calls':0}
    api.seal(root/'manifest.json',m)
    Journal(root/'journal').write('preregistered',event_key='prepared',source_slots=[4])
    atomic_json(root/'progress.json',status(root));verify(root);return m


def status(root):
    root=Path(root);path=root/'slots/4/result.json';rows=[api.unseal(path)] if path.exists() else []
    return {'version':VERSION,'consumed':len(rows),'pending':[] if rows else [4],
        'physical_entries':int((root/'slots/4/native_started.json').exists()),
        'complete_cycles':sum(x.get('complete_cycle_PASS',False) for x in rows),'rows':rows,'Gemini_calls':0}


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['code_sha256']!=hashes() or m['selected_slots']!=[4]:raise ValueError('protocol_code_integrity')
    if m['preflight']!=batch.base.reach.contract() or fingerprint(m['validator'])!=fingerprint(pilot.validator_contract()):raise ValueError('validator_integrity')
    if batch.source.previous.inventory(SOURCE)!=api.unseal(root/'source_inventory.json'):raise ValueError('source_changed')
    for name,digest in m['artifact_sha256'].items():
        if batch.base.sha(root/name)!=digest:raise ValueError('audit_integrity')
    rec=m['records'][0];child=root/'e4';candidate=api.read(child/'candidates/0000.json')
    if batch.base.sha(child/'manifest.json')!=rec['manifest_sha256'] or batch.base.sha(child/'candidates/0000.json')!=rec['candidate_file_sha256'] or fingerprint(candidate)!=rec['candidate_sha256']:raise ValueError('candidate_integrity')
    if candidate!=api.unseal(root/'six_slot_audit.json')[4]['candidate']:raise ValueError('source_candidate_binding')
    path=root/'slots/4/result.json'
    if path.exists():
        value=api.unseal(path)
        if value['candidate_sha256']!=rec['candidate_sha256']:raise ValueError('result_candidate_integrity')
        for name,digest in value['artifact_sha256'].items():
            if batch.base.sha(root/name)!=digest:raise ValueError('evaluation_evidence_changed')
    if (root/'report.json').exists() and api.unseal(root/'report.json')!=status(root):raise ValueError('report_integrity')
    journal=root/'journal'
    if not (journal/'journal_pending.json').exists():
        _,_,last=Journal._prefix(None,(journal/'progress.jsonl').read_bytes())
        if last!=api.read(journal/'status.json')['last_progress']:raise ValueError('journal_integrity')
    return m


def checkpoint_info(child):
    paths=sorted(Path(child).glob('0000_*/checkpoint_v2/manifest.json'))
    if not paths:return None
    path=paths[-1];p=api.read(path)['payload']
    canonical,_,_=HandoffHomePolicy().compile(api.read(Path(child)/'candidates/0000.json'))
    pilot.store.read(path,p['identity'],canonical['schedule']['actions'])
    return {'path':str(path),'sha256':batch.base.sha(path),
        **{key:p[key] for key in ('completed_action_ids','next_action_index','state','consumed')}}


def extract(child):
    value=_original_extract(child)
    paths=sorted(Path(child).glob('0000_*/compact_*.json'))
    if not paths:return value
    result=api.unseal(paths[-1])['metadata'];replay=result.get('continuous_replay') or {}
    complete=result.get('evaluation_status')=='pass' and result.get('simulation_complete') is True and replay.get('status')=='pass'
    if value.get('complete_cycle_PASS') and not complete:raise ValueError('continuous_replay_PASS_required')
    value['complete_cycle_PASS']=complete
    value['actual_parking_actions']=[a for a in value.get('action_costs',[]) if a.get('kind')=='parking']
    value['handoff_decisions']=result.get('handoff_decisions')
    value['phase_timings']=result.get('diagnostic_phase_timings')
    value['checkpoint_write_wall_s']=result.get('diagnostic_checkpoint_write_wall_s')
    if result.get('evaluation_status')=='search_inconclusive':value['category']='search_inconclusive'
    value['continuous_replay']={k:replay.get(k) for k in ('status','reason','scene_count','new_computation','computation')}
    if complete:value.update(M=result['M'],A=result['A'],J=result['J'])
    else:value.update(M=None,A=None,J=None)
    return value


def score(result,area_m2):
    # Runner adapter: the original pilot objective requires exactly ten actions.
    # Handoff has additional explicit actions; never weaken the physical evaluator.
    if result.get('evaluation_status')!='pass' or not result.get('simulation_complete') or not result.get('validation_complete'):return None
    replay=result.get('continuous_replay') or {}
    if replay.get('status')!='pass' or replay.get('scene_count')!=1:raise ValueError('continuous_replay_PASS_required')
    original=result['input_candidate'];canonical,_,_=HandoffHomePolicy().compile(original)
    expected=[a['id'] for a in canonical['schedule']['actions']]
    if [a['id'] for a in result.get('actions',[])]!=expected or any(a['status']!='pass' for a in result['actions']):raise ValueError('handoff_actions_incomplete')
    state=replay['state']
    if any(state.get('inventory',{}).get(p)!='installed_goal' for p in ('P0','P1','P2','P3','P4','P5','P6','P7')):raise ValueError('handoff_inventory_incomplete')
    if set(state['robots'])!={'Fanuc','UR5e'} or any(r['holding'] is not None or r['tool_closed'] for r in state['robots'].values()):raise ValueError('final_tools_not_empty')
    if result.get('checkpoint',{}).get('next_action_index')!=len(expected):raise ValueError('handoff_checkpoint_incomplete')
    M=state['time_s'];J=.5*M/pilot.model.M0+.5*area_m2/pilot.model.A0
    if result.get('M')!=M or abs(result.get('A',-1)-area_m2)>1e-12 or abs(result.get('J',-1)-J)>1e-12:raise ValueError('handoff_metrics_inconsistent')
    return J


def native(candidate,checkpoint,resume,journal,stop):
    if resume or checkpoint.exists():raise ValueError('cold_start_only')
    from run_base_region_six_v1 import budgets
    from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
    from thesis.benchmarks.case2_cycle_v2 import CycleEngine
    from base_pose_audit_v1 import check_bases,world_frames
    edge,task,total,policy=budgets();observer=CheckpointObserver(pilot.store.write);book=Timings()
    class Observed(GeneralCycleSession):
        def __init__(self,*a,**kw):
            super().__init__(*a,**kw);journal.ledger=self.ledger;self.ledger.heartbeat=lambda _:journal.write('heartbeat')
        def __enter__(self):
            with book.span('load.scene'):v=super().__enter__()
            self.report['scene_identity']={'base_checks':check_bases(self),'task_frames_sha256':fingerprint(world_frames(self.scene,self.tasks))};return v
        def initial_state(self):
            state=super().initial_state();journal.last_state=copy.deepcopy(state);return state
        def plan(self,*a,**kw):
            with book.span('search'):return super().plan(*a,**kw)
    def boundary(cp,action,row):
        with book.span('save.boundary'):
            p=api.read(cp)['payload'];dest=cp.parent.parent/'boundaries'/f'{p["next_action_index"]:02d}_{action["id"]}'/'manifest.json';dest.parent.mkdir(parents=True,exist_ok=True)
            for ref in p['evidence']+([p['metadata']] if p.get('metadata') else []):
                src=pilot.store._verify(cp,ref);out=pilot.store._object_path(dest,ref);out.parent.mkdir(exist_ok=True)
                if not out.exists():os.link(src,out)
            dest.write_bytes(cp.read_bytes());journal.last_state=p['state'];journal.write('checkpoint_pass',action=action['id'],duration_s=row['duration_s'])
    original=CycleEngine.connect
    def connect(*a,**kw):
        with book.span('replay.timed_connections'):return original(*a,**kw)
    with patch('thesis.benchmarks.case2_cycle_general_pybullet.GeneralCycleSession',Observed),patch.object(CycleEngine,'connect',connect):
        result=HandoffCase2Evaluator(planning_policy=policy,task_budget=task,candidate_budget=total,seed=7,
            checkpoint_path=checkpoint,checkpoint_format='v2',resume=False,trajectory_reference=None,
            progress=journal.progress,stop_requested=stop,checkpoint_writer=observer,boundary_callback=boundary).evaluate(candidate)
    if result.get('evaluation_status')=='pass' and (result.get('continuous_replay') or {}).get('status')!='pass':raise ValueError('continuous_replay_PASS_required')
    replay=result.get('continuous_replay')
    if replay:
        folder=checkpoint.parent.parent/'continuous_replay';folder.mkdir(exist_ok=True)
        with book.span('save.continuous_compact'):
            save_compact(replay,None,folder/'compact.json')
        result['continuous_replay']={k:replay.get(k) for k in ('status','reason','error','scene_count','initial_state_calls','IK_calls','search_calls','state','computation','new_computation')}
        result['continuous_replay'].update(compact_path=str(folder/'compact.json'),compact_sha256=batch.base.sha(folder/'compact.json'))
    result['diagnostic_phase_timings']=book.report()
    result['diagnostic_checkpoint_write_wall_s']=observer.wall_s
    return result,observer.runtime_counts


def run(root,*,technical=False,evaluate=None,after_native=None,after_seal=None):
    with batch.base.protocol.binding(),patch.object(shared,'verify',verify),patch.object(shared,'SELECTED',SELECTED),patch.object(shared,'VERSION',VERSION),patch.object(shared.saved,'extract',extract),patch.object(shared.saved,'last_checkpoint',checkpoint_info),patch.object(pilot,'native',native),patch.object(pilot.model,'objective',score):
        return shared.run(root,technical=technical,evaluate=evaluate,after_native=after_native,after_seal=after_seal)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('mode',choices=('prepare','verify','resume'));parser.add_argument('--root',type=Path,default=DEFAULT_ROOT);parser.add_argument('--execute',action='store_true');a=parser.parse_args()
    if a.mode=='prepare':prepare(a.root);v=status(a.root)
    elif a.mode=='verify':verify(a.root);v=status(a.root)
    else:
        if not a.execute:parser.error('--execute required')
        v=run(a.root)
    print(json.dumps({k:x for k,x in v.items() if k!='rows'},sort_keys=True))
