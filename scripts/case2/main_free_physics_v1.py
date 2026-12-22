"""Main campaign adapter: same Handoff evaluator/planning; checkpoint resume supported."""
import copy,os
from pathlib import Path
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from unittest.mock import patch
import evaluate_rcp_card_v4_slot4_v1 as previous
from evaluate_rcp_card_v4_slot4_v1 import CheckpointObserver,save_compact,Timings,HandoffCase2Evaluator
api,pilot,batch=previous.api,previous.pilot,previous.batch
VERSION="main_free_physics_adapter_v1"
score=previous.score

def native(candidate,checkpoint,resume,journal,stop):
    if checkpoint.exists() and not resume:raise ValueError('checkpoint_requires_explicit_resume')
    if resume and not checkpoint.exists():raise ValueError('resume_checkpoint_missing')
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
            checkpoint_path=checkpoint,checkpoint_format='v2',resume=resume,trajectory_reference=None,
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
