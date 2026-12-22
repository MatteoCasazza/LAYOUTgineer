"""Deterministic bounded Case 2 base-pose diagnosis, not an algorithm benchmark."""
import argparse
from collections import Counter
import copy
from dataclasses import asdict, replace
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
from thesis.benchmarks.case2_candidate import parse_case2_candidate
from thesis.benchmarks.case2_domain import validate_case2_candidate
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile, validate_timing_profile

REFERENCE = ROOT/'results/case2/endpoint_ik/opposite_ur5e_shift20mm_comparison.json'


class LimitReached(Exception):
    def __init__(self, reason, scope='endpoint'):
        self.reason, self.scope = reason, scope
        super().__init__(reason)


def sha_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')
    os.replace(temporary, path)


def load_reference(path=REFERENCE):
    """Bind the unchanged 42/42 poses to an explicit singleton diagnostic schedule."""
    path = Path(path)
    source = json.loads(path.read_text(encoding='utf-8'))
    old = source['layouts'][source['candidate_name']]
    if (source['scene_version'] != 'v2' or source['task_frame_version'] != 'v2'
        or old['nominal_summary']['collision_free_solution_found'] != 42):
        raise ValueError('Expected the recorded v2 42/42 reference')
    text = (ROOT/'docs/case2/evaluator_contract_v1.md').read_text(encoding='utf-8')
    candidate = json.loads(re.search(r'```json\s*\n(.*?)\n```', text, re.S).group(1))
    original_schedule = copy.deepcopy(candidate['schedule'])
    candidate['schedule']['batches'] = [[p] for batch in candidate['schedule']['batches'] for p in batch]
    if candidate['schedule']['batches'] != [['P'+str(i)] for i in range(1,8)]:
        raise ValueError('Expected explicit nominal singleton P1..P7 order')
    if any(a['grasp_variant'] != 'nominal' for a in candidate['allocation'].values()):
        raise ValueError('Nominal allocation required')
    for robot, pose in old['exact_base_poses'].items():
        expected = {'x':pose['position_m'][0], 'y':pose['position_m'][1], 'yaw':pose['rpy_rad'][2]}
        if candidate['layout'][robot+'_base'] != expected:
            raise ValueError('Contract/reference base mismatch: '+robot)
    return candidate, {'path':str(path.resolve()), 'sha256':sha_file(path), 'recorded_coverage':42,
        'exact_base_poses':old['exact_base_poses'], 'original_schedule':original_schedule,
        'diagnostic_schedule':copy.deepcopy(candidate['schedule']),
        'schedule_policy':'Explicit singleton schedule for this diagnosis only; source report unchanged'}


def generate_candidates(reference, max_candidates=5):
    if type(max_candidates) is not int or not 1 <= max_candidates <= 5:
        raise ValueError('max_candidates must be between 1 and 5')
    angle = math.radians(5.)
    # Order is frozen; no RNG, adaptive perturbations, rounding or hidden repair.
    stencil = [
        ('reference', (0.,0.,0.), (0.,0.,0.)),
        ('x_out_yaw', (-.02,0.,angle), (.02,0.,-angle)),
        ('y_out_yaw', (0.,-.02,-angle), (0.,.02,angle)),
        ('x_in_yaw', (.02,0.,angle), (-.02,0.,-angle)),
        ('y_in_yaw', (0.,.02,-angle), (0.,-.02,angle)),
    ]
    rows = []
    for i,(name,ur,fanuc) in enumerate(stencil[:max_candidates]):
        candidate = copy.deepcopy(reference)
        delta = {}
        for robot, offset in (('UR5e',ur),('Fanuc',fanuc)):
            delta[robot] = dict(zip(('dx_m','dy_m','dyaw_rad'),offset))
            for key, amount in zip(('x','y','yaw'),offset):
                candidate['layout'][robot+'_base'][key] += amount
        canonical = parse_case2_candidate(candidate)
        rows.append({'index':i, 'name':name, 'delta':delta, 'candidate':canonical.to_dict(),
            'candidate_sha256':canonical.sha256, 'status':'not_run', 'first_blocking_task':None,
            'domain':None, 'endpoints':{'status':'not_run','expected':42,'checked':0,'passed':0,'rows':[]},
            'sequential':{'status':'not_run'}})
    return rows


def endpoint_filter(candidate, *, deadline, max_wall_time_s, max_ik_trials, progress, checkpoint):
    """Existing nominal endpoint audit with private pose lookup and bounded seeds."""
    from thesis.benchmarks import case2_endpoint_ik
    from thesis.benchmarks.case2_pybullet_batch_validator import _private, LAYOUT_KEY
    from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative
    from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
    started = time.perf_counter()
    local_deadline = min(deadline, started+max_wall_time_s)
    result = {'status':'incomplete','expected':42,'checked':0,'passed':0,'rows':[],
        'ik_trials':0,'inventory_policy':'Existing nominal endpoint reset states; full sequential inventory checked later',
        'first_blocking_task':None, 'first_blocking_endpoint':None}
    context = {}

    def guard():
        if time.perf_counter() >= deadline: raise LimitReached('total_wall_time_s','total')
        if time.perf_counter() >= local_deadline: raise LimitReached('endpoint_wall_time_s')

    try:
        guard()
        helper = _private('_base_variants_home',ROOT/'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py')
        api = _private('_base_variants_endpoints',case2_endpoint_ik.__file__)
        lookup = helper.base_poses
        nominal = lookup('opposite')
        poses = tuple(((candidate['layout'][r+'_base']['x'],candidate['layout'][r+'_base']['y'],nominal[i][0][2]),
                       (0.,0.,candidate['layout'][r+'_base']['yaw'])) for i,r in enumerate(('UR5e','Fanuc')))
        helper.base_poses = lambda name:poses if name==LAYOUT_KEY else lookup(name)
        api.home_helpers = lambda:helper
        scene = api.build_case2_static_scene('v2')
        tasks,frames = api.endpoint_tasks(scene)
        tasks = [next(t for t in tasks if t['part']==pid and t['variant']=='nominal'
                      and t['robot']==candidate['allocation'][pid]['robot'])
                 for batch in candidate['schedule']['batches'] for pid in batch]
        records = {r['id']:r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
        tool_path = ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
        tool = json.loads(tool_path.read_text());assert tool['cup_diameter_m']==.012
        sources = helper.resolve_fanuc_inputs(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf',Path.home()/'Downloads/visual.zip')
        original = api.candidate_solutions
        def bounded(*args,**kwargs):
            trials = iter(original(*args,**kwargs))
            while True:
                guard()
                if result['ik_trials'] >= max_ik_trials:raise LimitReached('endpoint_ik_trials')
                try:trial = next(trials)
                except StopIteration:return
                result['ik_trials'] += 1
                yield trial
                guard()
        api.candidate_solutions = bounded
        result['search_parameters'] = copy.deepcopy(api.SEARCH)
        with temporary_derivative(*sources,tool_config_path=tool_path) as (path,_):
            with direct_connection() as client:
                loaded = load_case2_static_scene(scene)
                robots = helper.load_home_robots(LAYOUT_KEY,path,client)
                result['mapping'] = api.validate_mapping(LAYOUT_KEY,robots,tool)
                for task in tasks:
                    for endpoint in api.WAYPOINTS:
                        context = {'task':task['part'],'endpoint':endpoint}
                        guard()
                        raw = api.evaluate_endpoint(LAYOUT_KEY,scene,loaded,robots,task,endpoint,records)
                        keys = ('robot','task','variant','endpoint','status','target_TCP_world','selected_solution',
                            'selected_solution_residual','FK_valid_solution_count','collision_free_solution_count',
                            'first_rejected_solution_collision','search_exhausted','error')
                        row = {k:raw[k] for k in keys if k in raw}
                        row['attempt_count'] = len(raw['attempts'])
                        result['rows'].append(row);result['checked'] += 1
                        result['passed'] += int(raw['status']==api.FOUND)
                        if raw['status']!=api.FOUND and result['first_blocking_task'] is None:
                            result['first_blocking_task'] = task['part'];result['first_blocking_endpoint'] = row
                        if result['checked']%6==0:
                            progress('ENDPOINTS '+json.dumps({'checked':result['checked'],'passed':result['passed'],
                                'ik_trials':result['ik_trials'],'wall_time_s':time.perf_counter()-started}))
                            checkpoint(copy.deepcopy(result))
                        guard()
        result['status'] = ('pass' if result['passed']==42 else 'unresolved'
                            if any(r['status']==api.ERROR for r in result['rows']) else 'path_search_exhausted')
        result['conclusion'] = 'Endpoint proposals only; rejected IK branches do not establish physical impossibility'
    except LimitReached as exc:
        result.update(status='incomplete',budget_stop=exc.reason,budget_scope=exc.scope,last_context=context)
    except Exception as exc:
        result.update(status='unresolved',error={'type':type(exc).__name__,'message':str(exc)},last_context=context)
    result['wall_time_s'] = time.perf_counter()-started
    return result


def run_diagnostic(reference, reference_metadata, output, *, max_candidates=5, max_wall_time_s=240.,
        endpoint_wall_time_s=45., endpoint_ik_trials=1092, candidate_wall_time_s=60.,
        task_budget=None, total_budget=None, timing_profile=None, progress=print,
        domain_checker=validate_case2_candidate, endpoint_runner=endpoint_filter, evaluator_factory=None):
    if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0
           for v in (max_wall_time_s,endpoint_wall_time_s,candidate_wall_time_s)):
        raise ValueError('All wall budgets must be positive and finite')
    if type(endpoint_ik_trials) is not int or endpoint_ik_trials<=0:raise ValueError('Positive endpoint IK budget required')
    output = Path(output)
    if output.resolve()==Path(reference_metadata['path']).resolve():raise ValueError('Output must not overwrite reference')
    task_budget = task_budget or MotionBudget(max_segments=512,max_samples=2000,max_wall_time_s=30.)
    total_budget = total_budget or CandidateBudget(max_wall_time_s=candidate_wall_time_s)
    profile = validate_timing_profile(load_timing_profile() if timing_profile is None else timing_profile)
    started = time.perf_counter();deadline = started+max_wall_time_s
    emit = (lambda msg:print(msg,flush=True)) if progress is print else progress or (lambda msg:None)
    rows = generate_candidates(reference,max_candidates)
    report = {'schema':'case2_base_variants_diagnostic_v1','purpose':'Find a sampled feasible reference; no algorithm comparison',
        'reference':reference_metadata,'generation':'fixed_stencil_v1_no_RNG; 20mm and 5deg, no adaptation',
        'versions':{'scene':'v2','frames':'v2'},'timing_profile':profile,
        'budget':{'max_candidates':max_candidates,'max_wall_time_s':max_wall_time_s,'endpoint_wall_time_s':endpoint_wall_time_s,
                  'endpoint_ik_trials':endpoint_ik_trials,'per_task':asdict(task_budget),'per_candidate':asdict(total_budget)},
        'candidates':rows,'status':'running','budget_stop':None,'motion_feasible':False,'J':None}

    def save():
        report['wall_time_s'] = time.perf_counter()-started
        report['status_distribution'] = dict(Counter(r['status'] for r in rows))
        report['blocking_distribution'] = dict(Counter((r.get('first_blocking_task') or 'no_task')+'/'+r['status']
                                                      for r in rows if r['status']!='not_run'))
        write_json(output,report)

    emit('BASE_VARIANTS START '+json.dumps(report['budget'],sort_keys=True));save()
    if not profile['validation_complete']:
        report.update(status='incomplete',reason='invalid_timing_profile');save();return report
    for row in rows:
        if time.perf_counter() >= deadline:
            report['budget_stop']='total_wall_time_s';break
        case_started = time.perf_counter()
        row['status']='running_domain'
        emit('BASE_VARIANTS CANDIDATE '+json.dumps({'index':row['index'],'name':row['name'],'sha256':row['candidate_sha256'],'delta':row['delta']}))
        try:
            domain = domain_checker(copy.deepcopy(row['candidate']))
            row['domain'] = domain
            if domain.get('candidate_sha256') and domain['candidate_sha256']!=row['candidate_sha256']:
                raise ValueError('Candidate canonical hash mismatch')
            if domain['in_domain'] is not True or not domain['validation_complete']:
                row['status'] = 'domain_rejected' if domain['in_domain'] is False else 'incomplete'
                row['sequential']['reason']='domain_filter_not_passed';save();continue
            if time.perf_counter() >= deadline:
                row.update(status='incomplete',reason='total_wall_time_s');report['budget_stop']='total_wall_time_s';save();break
            row['status']='running_endpoint_filter';save()
            def endpoint_checkpoint(partial):
                row['endpoints']=partial;save()
            row['endpoints'] = endpoint_runner(copy.deepcopy(row['candidate']),deadline=deadline,
                max_wall_time_s=endpoint_wall_time_s,max_ik_trials=endpoint_ik_trials,
                progress=lambda msg:emit('VARIANT '+str(row['index'])+' '+msg),checkpoint=endpoint_checkpoint)
            endpoints = row['endpoints']
            if endpoints['status']!='pass' or endpoints['passed']!=42 or endpoints['checked']!=42:
                row.update(status=endpoints['status'] if endpoints['status']!='pass' else 'incomplete',
                           first_blocking_task=endpoints.get('first_blocking_task'),blocking_stage='endpoint_filter')
                row['sequential']['reason']='endpoint_filter_not_passed'
                if endpoints.get('budget_scope')=='total':report['budget_stop']='total_wall_time_s'
                save()
                if report['budget_stop']:break
                continue
            left = deadline-time.perf_counter()
            if left<=0:
                row.update(status='incomplete',reason='total_wall_time_s');report['budget_stop']='total_wall_time_s';save();break
            budget = replace(total_budget,max_wall_time_s=min(total_budget.max_wall_time_s,candidate_wall_time_s,left))
            evaluator = (evaluator_factory(task_budget,budget) if evaluator_factory is not None else
                         Case2Evaluator(task_budget=task_budget,candidate_budget=budget,timing_profile=profile['profile'],
                             progress=lambda msg:emit('VARIANT '+str(row['index'])+' '+msg)))
            row['status']='running_sequential';save()
            result = evaluator.evaluate(copy.deepcopy(row['candidate']))
            artifact = output.parent/'evaluations'/('candidate_'+str(row['index']).zfill(2)+'.json')
            write_json(artifact,result)
            blocking = next((t for t in result['task_results'] if t['status'] not in ('pass','not_run')),None)
            if blocking is None and result['evaluation_status']!='pass':
                blocking=next((t for t in result['task_results'] if t['status']=='not_run'),None)
            row.update(status=result['evaluation_status'],first_blocking_task=blocking['task_id'] if blocking else None,
                       blocking_stage='sequential')
            row['sequential'] = {'status':result['evaluation_status'],'path':str(artifact.resolve()),'sha256':sha_file(artifact),
                'first_blocking_task':row['first_blocking_task'],'failure_reasons':result['failure_reasons'],
                'task_results':[{k:t[k] for k in ('task_id','status','duration_s','wall_time_s') if k in t} for t in result['task_results']],
                'computation':result['computation'],'inventory':result['inventory'],'cycle_time_s':result['cycle_time_s'],'J':result['J']}
            if result['evaluation_status']=='pass':
                verified = (result['simulation_complete'] is True and result['validation_complete'] is True
                    and len(result['task_results'])==7 and all(t['status']=='pass' for t in result['task_results'])
                    and set(result['inventory'])=={'P'+str(i) for i in range(8)}
                    and set(result['inventory'].values())=={'installed_goal'} and len(result['inventory_transitions'])==7
                    and result['cycle_time_s'] is not None and math.isfinite(result['cycle_time_s']) and result['cycle_time_s']>0
                    and result['cycle_time_s']==sum(result['task_durations_s'].values()) and result['J'] is None)
                row['sequential']['seven_of_seven_audit_passed']=verified
                if not verified:row['status']='incomplete';row['sequential']['status']='incomplete'
            emit('BASE_VARIANTS RESULT '+json.dumps({'index':row['index'],'coverage':endpoints['passed'],'status':row['status'],
                                                    'first_blocking_task':row['first_blocking_task']}))
        except Exception as exc:
            row.update(status='unresolved',error={'type':type(exc).__name__,'message':str(exc)})
        finally:
            row['wall_time_s']=time.perf_counter()-case_started;save()
        if time.perf_counter()>=deadline:report['budget_stop']='total_wall_time_s';break
    report['status']='budget_exhausted' if report['budget_stop'] else 'completed'
    for row in rows:
        if row['status']=='not_run':row['reason']=report['budget_stop'] or 'not_dispatched'
    report['seven_of_seven_candidates']=[r['index'] for r in rows if r.get('sequential',{}).get('seven_of_seven_audit_passed')]
    save();emit('BASE_VARIANTS DONE '+json.dumps({'status':report['status'],'wall_time_s':report['wall_time_s'],
        'distribution':report['blocking_distribution'],'seven_of_seven_candidates':report['seven_of_seven_candidates']}))
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference-report',type=Path,default=REFERENCE)
    p.add_argument('--output',type=Path,default=ROOT/'results/case2/base_variants/diagnostic_v1_report.json')
    p.add_argument('--max-candidates',type=int,choices=range(1,6),default=5)
    p.add_argument('--max-wall-time-s',type=float,default=240.)
    p.add_argument('--endpoint-wall-time-s',type=float,default=45.)
    p.add_argument('--endpoint-ik-trials',type=int,default=1092)
    p.add_argument('--candidate-wall-time-s',type=float,default=60.)
    p.add_argument('--task-wall-time-s',type=float,default=30.)
    args=p.parse_args();output=args.output.resolve();reference_path=args.reference_report.resolve()
    if (not output.is_relative_to(ROOT/'results') or output==reference_path
        or subprocess.run(['git','check-ignore','-q',str(output)],cwd=ROOT).returncode):
        p.error('Output must be git-ignored inside results/ and different from the reference')
    if reference_path.is_relative_to(output.parent):
        p.error('Use an output directory separate from the protected reference')
    candidate,metadata=load_reference(reference_path)
    paths=subprocess.check_output(['git','ls-files','--cached','--others','--exclude-standard','--','assets','src','scripts','tests','docs'],cwd=ROOT,text=True).splitlines()
    hashes={s:sha_file(ROOT/s) for s in sorted(set(paths)) if (ROOT/s).is_file()}
    task=MotionBudget(max_segments=512,max_samples=2000,max_wall_time_s=args.task_wall_time_s)
    report=run_diagnostic(candidate,metadata,output,max_candidates=args.max_candidates,max_wall_time_s=args.max_wall_time_s,
        endpoint_wall_time_s=args.endpoint_wall_time_s,endpoint_ik_trials=args.endpoint_ik_trials,
        candidate_wall_time_s=args.candidate_wall_time_s,task_budget=task)
    changed=[s for s,h in hashes.items() if sha_file(ROOT/s)!=h]
    report['protected_inputs_audit']={'file_count':len(hashes),'sha256_before':hashes,'changed_paths':changed,
                                    'unchanged':not changed,'reference_unchanged':sha_file(reference_path)==metadata['sha256']}
    write_json(output,report)
    if changed or not report['protected_inputs_audit']['reference_unchanged']:raise RuntimeError('Protected input mutation')
    print('REPORT '+str(output),flush=True)


if __name__=='__main__':main()
