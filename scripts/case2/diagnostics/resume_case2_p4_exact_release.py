"""Apply the existing terminal exact-goal policy to recorded P4; no planner."""
import argparse
import copy
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))

import numpy as np
from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT, motion_clock
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_part_pair_cad import decision
from thesis.benchmarks.case2_sampled_joint_path import sample_intervals
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from check_case2_cycle_v2_p4_suffix import P4Session, load as validate_prefix, DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash
from analyze_case2_p4_terminal_sample import load as terminal_record, SOURCE, SOURCE_SHA256

ANALYSIS = ROOT/'results/case2/cycle_v2/p4_terminal_sample_analysis_v1.json'
ANALYSIS_SHA256 = 'f952c670327294d004cdebb36e925b66ebfdd98fd52cf87f5cbacf63c452b29c'
POLICY = 'deterministic_exact_goal_pose'


def validate_samples(direct, attachment):
    if len(direct['samples']) != direct['interval_count']+1:
        raise ValueError('Incomplete recorded direct samples')
    for i, sample in enumerate(direct['samples']):
        if sample['sample_index'] != i or sample['alpha'] != i/direct['interval_count']:
            raise ValueError('Recorded sample parameterization changed')
        if not np.array_equal(np.asarray(sample['TCP_world'])@np.asarray(attachment), sample['piece_state']['part_world_transform']):
            raise ValueError('Recorded rigid attachment mismatch')
        if i < direct['interval_count']:
            if not sample['collision_free'] or sample['collisions']['unexpected']:
                raise ValueError('Intermediate carried sample not clear')
            for evidence in sample.get('CAD_part_pair_fallback', []):
                if decision(evidence['CAD'])[0] != 'clear':
                    raise ValueError('Intermediate recorded CAD not clear')
    terminal = direct['samples'][-1]
    issues = terminal['collisions']['unexpected']
    if (len(issues) != 1 or issues[0]['pair'] != ['P4','P0']
        or issues[0]['classification'] != 'CAD_volumetric_collision'
        or issues[0]['intersection_volume_mm3'] != 0.07965946916373799):
        raise ValueError('Expected preserved terminal P4/P0 witness')


def load():
    _, _, _, profile, cad_hashes = validate_prefix()
    source, direct, sample, query, moving, protected = terminal_record()
    if digest(ANALYSIS) != ANALYSIS_SHA256:
        raise ValueError('Verified terminal analysis hash changed')
    analysis = json.loads(ANALYSIS.read_text(encoding='utf-8'))
    if (analysis['recommendation'] != 'apply_existing_deterministic_exact_goal_pose_policy_in_a_separate_continuation'
        or not analysis['protected_inputs_unchanged']):
        raise ValueError('Verified existing-policy recommendation required')
    protected.update(analysis['input_sha256'])
    protected.update(analysis['implementation_sha256'])
    protected[str(ANALYSIS)] = ANALYSIS_SHA256
    if any(digest(ROOT/k) != v for k,v in protected.items()):
        raise ValueError('Protected input changed')
    validate_samples(direct, query['state']['parts']['P4']['attachment'])
    initial = copy.deepcopy(query['state'])
    edge = source['connections'][-1]
    metric, _ = motion_clock(edge['from_joints_rad'],edge['target_joints_rad'],'Fanuc',profile['profile'])
    # The old search probes did not advance the execution clock. Import the
    # physical terminal state explicitly, with the recorded direct leg clock.
    initial['time_s'] = source['state']['time_s']+metric['estimated_motion_time_s']
    initial['robots']['Fanuc']['stage'] = 'place'
    if initial['parts']['P4']['world_transform'] != moving.tolist():
        raise ValueError('Terminal checkpoint is not the rigid-carried pose')
    retreat = next(s['selected_branch'] for s in source['steps'] if s['stage']=='pre_place' and s['kind']=='edge')
    return source, direct, sample, initial, retreat, protected, profile, cad_hashes


class ExactReleaseSession(P4Session):
    def __init__(self, candidate, ledger, initial, report, cad_hashes):
        super().__init__(candidate, ledger, initial, report, cad_hashes)
        self.terminal_state_hash = state_hash(initial)

    def plan(self, *args, **kwargs):
        raise AssertionError('Planner forbidden in this recorded release continuation')

    def check(self, state, robot, task, phase, contact=False):
        row = super().check(state,robot,task,phase,contact)
        snapshot = row['snapshot']
        if phase == 'PLACE_gate':
            if (task != 'P4' or robot != 'Fanuc' or state_hash(state) != self.terminal_state_hash
                or state['parts']['P4']['phase'] != 'carried'):
                raise CycleStop('exact_goal_policy_outside_recorded_terminal_PLACE','incomplete')
            carried = copy.deepcopy(snapshot)
            gate = self.release.robot_gate(snapshot,type('Gate',(),{'task':self.tasks['P4'],'api':self.api})())
            gate['pre_release_carried_snapshot'] = carried
            gate['terminal_release_policy'] = POLICY
            row['snapshot'] = snapshot = gate
        if row['state']['parts']['P4']['phase'] == 'released':
            piece = row['state']['parts']['P4']
            if piece['world_transform'] != self.goals['P4']:
                raise CycleStop('P4_moved_from_exact_goal','incomplete')
            independent = not snapshot['within_limits'] or (not snapshot['collision_free'] and not snapshot['collisions']['unexpected'])
            audits = {}
            for pid in ('P0','P1','P2'):
                evidence = self.resolver.verify('P4',pid,piece['world_transform'],row['state']['parts'][pid]['world_transform'])
                audits[pid] = evidence
                if evidence['decision'] != 'clear':
                    snapshot['collisions']['unexpected'].append({'pair':['P4',pid],
                        'classification':'CAD_volumetric_collision' if evidence['decision']=='collision' else 'unresolved_goal_CAD',
                        'intersection_volume_mm3':evidence['CAD'].get('intersection_volume_mm3'),
                        'CAD_unresolved_reason':evidence['unresolved_reason']})
            snapshot['post_release_CAD'] = audits
            snapshot['collision_free'] = snapshot['collisions']['collision_free'] = not independent and not snapshot['collisions']['unexpected']
        hits = measured_issues(snapshot)
        row['status'] = 'pass' if snapshot['collision_free'] else 'collision' if hits else 'unresolved'
        # Replace the diagnostic row with the final policy decision; raw and
        # pre-release carried evidence remain intact and explicitly separate.
        self.report['queries'][-1].update(status=row['status'],snapshot=copy.deepcopy(snapshot),measured_collisions=hits)
        return row


def replay_retreat(engine, target):
    backend, ledger = engine.backend, engine.ledger
    if backend.tasks['P4']['waypoints']['retreat_place']['world_transform'] != backend.tasks['P4']['waypoints']['pre_place']['world_transform']:
        raise ValueError('Recorded pre_place branch is not the retreat target')
    a, b = list(engine.state['robots']['Fanuc']['joints_rad']),list(target)
    n = sample_intervals(a,b,.025)
    ledger.charge('segments')
    metric, clock = motion_clock(a,b,'Fanuc',engine.profile)
    t0 = engine.state['time_s']
    entry = {'robot':'Fanuc','task':'P4','from':'place','to':'retreat_place',
        'from_joints_rad':a,'target_joints_rad':b,'search_executed':False,
        'algorithm':'recorded_branch_direct_sampled_replay','replay':[]}
    engine.connections.append(entry)
    leg = {'leg_index':0,'start_time_s':t0,**metric,'samples':[]}
    entry['replay'].append(leg)
    for i in range(n+1):
        alpha = i/n
        trial = copy.deepcopy(engine.state)
        trial['robots']['Fanuc']['joints_rad'] = [(1-alpha)*x+alpha*y for x,y in zip(a,b)]
        trial['time_s'] = t0+clock(alpha)
        row = engine.sample(trial,'Fanuc','P4','initial_retreat')
        row.update(sample_index=i,alpha=alpha)
        leg['samples'].append(row)
        engine.state = row['state']
        engine.emit('P4 RETREAT sample='+str(i)+'/'+str(n)+' pass lip_active='+str(engine.state['parts']['P4']['release_contact_active']))
    engine.state['robots']['Fanuc']['stage']='retreat_place'
    leg['end_time_s']=engine.state['time_s']
    entry.update(status='pass',interval_count=n)
    return entry


def run(output):
    output=Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source,direct,witness,initial,retreat,protected,profile,cad_hashes=load()
    ledger=CycleBudget(MotionBudget(max_wall_time_s=20.,max_samples=256,max_segments=2,max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=45.,max_samples=512,max_segments=4,max_ik_trials=1,max_cad_verifications=96))
    report={'schema':'case2_P4_terminal_exact_release_continuation_v1','variant':VARIANT,
        'diagnostic_variant':DIAGNOSTIC,'policy':POLICY,'seed':7,'candidate':source['candidate'],
        'scope':'Recorded terminal PLACE only, exact release, direct recorded retreat and P4 commit; stop before P3',
        'checkpoint':{'path':str(SOURCE),'sha256':SOURCE_SHA256,'state_sha256':state_hash(initial),
            'restore':'Explicit archived physical terminal trial; stage PLACE and timestamp from recorded direct leg, no prefix motion replay'},
        'input_sha256':protected,'implementation_sha256':{str(Path(__file__).relative_to(ROOT)):digest(__file__)},
        'timing_profile':profile,'budget':{'scope':asdict(ledger.task),'total':asdict(ledger.candidate)},
        'initial_state':initial,'pre_release_transported_pose':initial['parts']['P4']['world_transform'],
        'pre_release_carried_witness':witness,'prefix_CAD':[],'queries':[],'scopes':[],
        'search_executed':False,'prefix_replayed':False,'P3_started':False,'HOME_search_executed':False,
        'P4_completed':False,'cycle_complete':False,'makespan_s':None}
    engine,backend,scope=None,None,'preceding_recorded_CAD'
    cost=ledger.report()
    print(VARIANT+' P4 exact release only seed=7 budget='+str(report['budget']),flush=True)
    try:
        with ExactReleaseSession(source['candidate'],ledger,initial,report,cad_hashes) as backend:
            ledger.begin(scope);cost=ledger.report()
            # Audit archived poses numerically; never set the scene to preceding
            # joints and never call a path planner or replay the prefix.
            for sample in direct['samples'][:-1]:
                audits=[]
                for pid in ('P0','P1','P2'):
                    e=backend.resolver.verify('P4',pid,sample['piece_state']['part_world_transform'],initial['parts'][pid]['world_transform'])
                    audits.append(e)
                    if e['decision']!='clear':
                        report['prefix_CAD'].append({'sample_index':sample['sample_index'],'alpha':sample['alpha'],'pairs':audits})
                        raise CycleStop('preceding_CAD_not_clear:'+str(sample['sample_index'])+':'+pid,
                                        'collision' if e['decision']=='collision' else 'unresolved')
                report['prefix_CAD'].append({'sample_index':sample['sample_index'],'alpha':sample['alpha'],'pairs':audits})
                print('P4 archived sample='+str(sample['sample_index'])+'/'+str(direct['interval_count'])+' CAD P0/P1/P2 clear',flush=True)
            report['scopes'].append({'name':scope,'cost_before':cost,'cost_after':ledger.report()})
            scope='terminal_gate_release';ledger.begin(scope);cost=ledger.report()
            restored=backend.apply(copy.deepcopy(initial))
            if restored!=initial: raise ValueError('Terminal checkpoint restore changed rigid pose')
            backend.nominal_probe=copy.deepcopy(source['nominal_grasp_contact']['raw'])
            engine=CycleEngine(backend,restored,ledger,profile['profile'],seed=7,
                               progress=lambda message:print(message,flush=True))
            gate=engine.sample(engine.state,'Fanuc','P4','PLACE_gate')
            engine.state=gate['state'];report['terminal_gate']=gate
            engine.emit('P4 terminal robot/tool gate pass; carried P4/P0 witness preserved')
            audit=backend.audit_contact(engine.state)
            engine.emit('P4 release target contact match='+str(audit['same_intentional_contact']))
            engine.event('P4','Fanuc','release')
            report['post_release_state']=copy.deepcopy(engine.state)
            report['scopes'].append({'name':scope,'cost_before':cost,'cost_after':ledger.report()})
            scope='P4_retreat';ledger.begin(scope);cost=ledger.report()
            replay_retreat(engine,retreat['joints_rad'])
            if engine.state['parts']['P4']['release_contact_active']:
                raise CycleStop('P4_lip_not_separated_at_retreat','incomplete')
            engine.commit_task('P4','Fanuc')
            ledger.guard()
            report['scopes'].append({'name':scope,'cost_before':cost,'cost_after':ledger.report()})
            report.update(status='pass_partial_diagnostic',P4_completed=True,stop='P4_retreat_complete_before_P3')
    except CycleStop as exc:
        report.update(status=exc.status,reason=str(exc),stop=scope)
        report['scopes'].append({'name':scope,'cost_before':cost,'cost_after':ledger.report(),'interrupted':True})
        if engine is not None and hasattr(engine,'failure'): report['first_failure']=engine.failure
    except Exception as exc:
        report.update(status='incomplete',reason=type(exc).__name__+': '+str(exc),stop=scope)
    finally:
        report['computation']=ledger.report()
        report['state']=copy.deepcopy(engine.state if engine else initial)
        if backend is not None: report['CAD']=backend.resolver.stats()
        if engine is not None:
            report.update(connections=engine.connections,events=engine.events,inventory_transitions=engine.commits,
                continuation_simulated_duration_s=engine.state['time_s']-initial['time_s'])
    if report.get('status')=='pass_partial_diagnostic' and report['computation']['wall_time_s']>=ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted',reason='candidate_wall_budget_including_cleanup')
    report['protected_inputs_unchanged']=all(digest(ROOT/k)==v for k,v in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,separators=(',',':'),allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'status':report['status'],'reason':report.get('reason'),'stop':report.get('stop'),
        'cost':report['computation'],'CAD':{k:v for k,v in report.get('CAD',{}).items() if k!='worker_metadata'},
        'commits':[c['task'] for c in report.get('inventory_transitions',[])],'output':str(output)},indent=2),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'results/case2/cycle_v2/p4_exact_release_retreat_seed7.json')
    run(parser.parse_args().output)
