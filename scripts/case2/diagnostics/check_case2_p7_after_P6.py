"""Only P7 from verified post-P6 state; stop before final HOME returns."""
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

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleEngine, CycleStop, VARIANT
from thesis.benchmarks.case2_cycle_v2_pybullet import PyBulletCycleSession
from thesis.benchmarks.case2_fanuc_proxy_pybullet import digest
from thesis.benchmarks.case2_candidate import parse_case2_candidate
from thesis.benchmarks.case2_part_pair_cad import PartPairCADResolver, PartPairCADWorker
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget, measured_issues
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_target_release_contact import contact_geometry, compare_contacts, TargetReleaseLipRule
from check_case2_p6_after_Fanuc_HOME import load as validate_parent, DIAGNOSTIC
from check_case2_cycle_v2_p2_suffix import state_hash
from check_case2_p2_release_retreat_next import probe

SOURCE=ROOT/'results/case2/cycle_v2/p6_after_Fanuc_HOME_seed7.json'
SOURCE_SHA256='6edebd668bbe65116951f0596bc8508defd730042fe950b579e34960b1e72b84'
STAGES=('pre_grasp','grasp','retreat_pick','pre_place','place','retreat_place')
POLICY='deterministic_exact_goal_pose'
INSTALLED=('P0','P1','P2','P3','P4','P5','P6')


def load():
    _,_,_,profile,cad_hashes=validate_parent()
    if digest(SOURCE)!=SOURCE_SHA256:raise ValueError('Post-P6 report hash changed')
    source=json.loads(SOURCE.read_text())
    protected={**source['input_sha256'],**source['implementation_sha256'],str(SOURCE):SOURCE_SHA256}
    if any(digest(ROOT/k)!=v for k,v in protected.items()):raise ValueError('Protected prefix changed')
    initial=copy.deepcopy(source['state'])
    if (source['status']!='pass_partial_diagnostic' or not source['P6_completed']
        or source['stop']!='P6_retreat_complete_before_P7' or not source['protected_inputs_unchanged']
        or source['timing_profile']!=profile or len(source['inventory_transitions'])!=1
        or source['inventory_transitions'][0]['state']!=initial
        or source['candidate']['schedule']['batches']!=[[t] for t in ('P1','P2','P4','P3','P5','P6','P7')]
        or initial['inventory']!={pid:'installed_goal' if pid in INSTALLED else 'source' for pid in initial['parts']}
        or initial['parts']['P7']['phase']!='source' or initial['robots']['UR5e']['stage']!='retreat_place'
        or initial['robots']['Fanuc']!={'joints_rad':[0.]*6,'holding':None,'tool_closed':False,'stage':'HOME_after_P5'}
        or any(a['holding'] is not None or a['tool_closed'] for a in initial['robots'].values())):
        raise ValueError('Verified committed post-P6 state required')
    return source,initial,protected,profile,cad_hashes



class P7Session(PyBulletCycleSession):
    def __init__(self, candidate, ledger, initial, report, cad_hashes):
        super().__init__(candidate, ledger)
        self.initial, self.report = copy.deepcopy(initial), report
        self.mode, self.nominal_probe, self.release_audit = 'executed', None, None
        self.context='checkpoint'
        self.worker = PartPairCADWorker(expected_input_sha256=cad_hashes)
        self.resolver = PartPairCADResolver(self.worker, ledger)
        self.cad_workers.append(self.worker)

    def plan(self, *args, **kwargs):
        self.mode = 'search_probe'
        try: return super().plan(*args, **kwargs)
        finally: self.mode = 'executed'

    def guard_state(self, state):
        if state['robots']['UR5e'] != self.initial['robots']['UR5e']:
            raise CycleStop('waiting_UR5e_changed', 'incomplete')
        for pid, original in self.initial['parts'].items():
            if pid != 'P7' and state['parts'][pid] != original:
                raise CycleStop('fixed_piece_changed:'+pid, 'incomplete')
        if state['inventory'] != self.initial['inventory']:
            raise CycleStop('P7_inventory_changed_before_verified_retreat', 'incomplete')

    def tool_event(self, state, task, robot, event):
        if event == 'release':
            if (task != 'P7' or self.release_audit is None
                or not self.release_audit['same_intentional_contact']
                or self.release_audit['pre_event_state_sha256'] != state_hash(state)):
                raise CycleStop('P7_release_contact_not_qualified_for_current_state', 'contact_geometry_mismatch')
        result = super().tool_event(state, task, robot, event)
        if event == 'release':
            result['parts']['P7'].update(release_contact_target='P7', release_contact_active=True,
                                       release_contact_height=None)
        return result

    def check(self, state, robot, task, phase, contact=False):
        self.guard_state(state)
        began = time.perf_counter()
        # Resolve only carried concave ambiguities before the terminal exact-release gate.
        row = super().check(state, robot, task, 'motion' if phase == 'PLACE_gate' else phase, contact)
        raw = copy.deepcopy(row['snapshot'])
        snapshot = row['snapshot']
        part = row['state']['parts']['P7']
        if part['phase'] == 'carried':
            statics = {pid: item['world_transform'] for pid, item in row['state']['parts'].items()
                       if pid != 'P7' and item['phase'] != 'carried'}
            snapshot = self.resolver.apply(snapshot, moving_id='P7', phase='carried',
                                           attachment=part['attachment'], static_world=statics)
        if phase == 'PLACE_gate':
            carried=copy.deepcopy(snapshot)
            snapshot=self.release.robot_gate(snapshot,type('Gate',(),{'task':self.tasks['P7'],'api':self.api})())
            snapshot['pre_release_carried_snapshot']=carried
            snapshot['terminal_release_policy']=POLICY
        if part['phase']=='released':
            if part['world_transform']!=self.goals['P7']:raise CycleStop('released_P7_moved','incomplete')
            independent=not snapshot['within_limits'] or (not snapshot['collision_free'] and not snapshot['collisions']['unexpected'])
            audits={}
            for pid in INSTALLED:
                e=self.resolver.verify('P7',pid,part['world_transform'],row['state']['parts'][pid]['world_transform'])
                audits[pid]=e
                if e['decision']!='clear':
                    snapshot['collisions']['unexpected'].append({'pair':['P7',pid],
                        'classification':'CAD_volumetric_collision' if e['decision']=='collision' else 'unresolved_goal_CAD',
                        'intersection_volume_mm3':e['CAD'].get('intersection_volume_mm3'),'CAD_unresolved_reason':e['unresolved_reason']})
            snapshot['post_release_all_installed_CAD']=audits
            snapshot['collision_free']=snapshot['collisions']['collision_free']=not independent and not snapshot['collisions']['unexpected']
        lip_probe = None
        if phase == 'grasp' and self.mode == 'executed':
            lip_probe = probe(self, row['state'], target='P7')
            if self.nominal_probe is None:
                self.nominal_probe = copy.deepcopy(lip_probe)
                self.report['nominal_grasp_contact'] = {'raw': self.nominal_probe,
                    'geometry': contact_geometry(lip_probe, self.tool, self.records['P7']['natural_flat_region_local_mm'],
                                                 self.proxy, target='P7')}
        if phase in ('release', 'initial_retreat'):
            if part.get('release_contact_target') != 'P7':
                raise CycleStop('P7_release_rule_target_not_verified', 'incomplete')
            lip_probe = probe(self, row['state'], target='P7')
            rule = TargetReleaseLipRule('P7', self.tool, self.records['P7']['natural_flat_region_local_mm'], self.proxy,
                active=part['release_contact_active'], previous_height=part.get('release_contact_height'))
            snapshot = rule.apply(snapshot, lip_probe, phase=phase, sample_index=len(self.report['queries']))
            part.update(release_contact_active=rule.active, release_contact_height=rule.previous_height)
            snapshot['release_contact_events'] = rule.events
        hits = measured_issues(snapshot)
        row.update(snapshot=snapshot, phase=phase, status='pass' if snapshot['collision_free'] else 'collision' if hits else 'unresolved')
        self.report['queries'].append({'index': len(self.report['queries']), 'context':self.context, 'mode': self.mode,
            'phase': phase, 'status': row['status'], 'state': copy.deepcopy(row['state']),
            'raw_snapshot': raw, 'snapshot': copy.deepcopy(snapshot), 'measured_collisions': hits,
            'waiting_robot': row['waiting_robot'], 'robot_readbacks': row['robot_readbacks'],
            'part_readbacks': row['part_readbacks'], 'lip_probe': lip_probe,
            'wall_time_s': time.perf_counter()-began})
        return row

    def audit_contact(self, state):
        """Speculative exact-release event on a state copy, restored explicitly.

        No executed event, inventory or trajectory advances. This uses the same
        bodies and full collision checks; it never swaps geometry or turns off
        contacts. Only the real event may arm the rule, after qualification.
        """
        if self.nominal_probe is None:
            raise CycleStop('P7_nominal_grasp_contact_missing', 'contact_geometry_mismatch')
        before = copy.deepcopy(state)
        self.ledger.charge('samples')
        began = time.perf_counter()
        try:
            trial = super().tool_event(copy.deepcopy(before), 'P7', 'Fanuc', 'release')
            row = super().check(trial, 'Fanuc', 'P7', 'release')
            released_probe = probe(self, row['state'], target='P7')
            audit = compare_contacts(self.nominal_probe, released_probe, self.tool,
                self.records['P7']['natural_flat_region_local_mm'], self.proxy, self.api.pose_error, target='P7')
            audit.update(pre_event_state_sha256=state_hash(before), raw_post_release_check=row,
                pre_release_transported_world_m=before['parts']['P7']['world_transform'],
                post_release_goal_world_m=self.goals['P7'],
                scope='Speculative exact-release event on state copy, no execution/inventory advancement',
                wall_time_s=time.perf_counter()-began)
            self.report['release_contact_audit'] = audit
            self.ledger.guard()
        finally:
            restored = self.apply(copy.deepcopy(before))
            if restored != before: raise ValueError('Release audit failed to restore exact incoming carried state')
        if not audit['same_intentional_contact']:
            raise CycleStop('P7_contact_geometry_differs_from_nominal_grasp', 'contact_geometry_mismatch')
        self.release_audit = audit
        return audit


def run(output):
    output = Path(output).resolve()
    if output.exists() or not output.is_relative_to(ROOT/'results') or subprocess.run(
            ['git', 'check-ignore', '-q', str(output)], cwd=ROOT).returncode:
        raise ValueError('Choose a fresh ignored output')
    source, initial, protected, profile, cad_hashes = load()
    ledger = CycleBudget(MotionBudget(max_wall_time_s=30., max_samples=2048, max_segments=128, max_cad_verifications=64),
        CandidateBudget(max_wall_time_s=90., max_samples=8000, max_segments=512, max_ik_trials=156, max_cad_verifications=256))
    report = {'schema': 'case2_cycle_v2_P7_suffix_diagnostic_v1', 'variant': VARIANT,
        'diagnostic_variant': DIAGNOSTIC, 'seed': 7, 'candidate': source['candidate'],
        'scope': 'Only P7 from post-P6 checkpoint through release/retreat/commit; stop before final HOME returns',
        'checkpoint': {'path': str(SOURCE), 'sha256': SOURCE_SHA256, 'state_sha256': state_hash(initial)},
        'input_sha256': protected, 'implementation_sha256': {relative: digest(ROOT/relative) for relative in (
            'scripts/case2/diagnostics/check_case2_p7_after_P6.py',
            'src/thesis/benchmarks/case2_part_pair_cad.py', 'scripts/case2/diagnostics/case2_part_pair_cad_worker.py',
            'src/thesis/benchmarks/case2_target_release_contact.py')},
        'timing_profile': profile, 'budget': {'edge_and_following_event': asdict(ledger.task),
            'diagnostic_total': asdict(ledger.candidate),
            'planner': {'seed': 7, 'max_nodes': 64, 'max_proposals': 256, 'sampling_step_rad': .025}},
        'initial_state': initial, 'steps': [], 'queries': [], 'prefix_replayed': False,
        'policy': POLICY, 'final_HOME_started': False, 'P7_completed': False, 'cycle_complete': False, 'makespan_s': None,
        'HOME_search_executed': False}
    engine, backend, step = None, None, None
    print(VARIANT+' P7 ONLY '+DIAGNOSTIC+' seed=7 budget='+str(report['budget']), flush=True)
    try:
        with P7Session(source['candidate'], ledger, initial, report, cad_hashes) as backend:
            restored = backend.apply(copy.deepcopy(initial))
            if restored != initial: raise ValueError('Post-P6 checkpoint restoration changed state')
            engine = CycleEngine(backend, restored, ledger, profile['profile'], seed=7,
                                 progress=lambda message: print(message, flush=True))
            engine.state = engine.sample(engine.state, 'Fanuc', 'P7', 'motion')['state']
            pre_place = None
            for stage in STAGES:
                ledger.begin('P7:'+stage);backend.context='P7:'+stage
                step = {'stage': stage, 'kind': 'edge', 'before': copy.deepcopy(engine.state),
                        'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                report['steps'].append(step)
                engine.emit('P7 PROPOSE '+stage+' from actual joints')
                if stage == 'retreat_place' and backend.tasks['P7']['waypoints'][stage]['world_transform'] == backend.tasks['P7']['waypoints']['pre_place']['world_transform']:
                    options = [copy.deepcopy(pre_place)]
                    step['proposal_source'] = 'Verified P7 pre_place branch, identical target TCP'
                else:
                    options = backend.candidates(engine.state, 'Fanuc', 'P7', stage, ledger)
                    step['proposal_source'] = 'Deterministic FK-valid IK, nearest actual joints then candidate ID'
                step['endpoint_candidates'] = options
                if not options: raise CycleStop('P7_no_IK:'+stage, 'ik_not_found')
                selected = options[0]
                step['selected_branch'] = copy.deepcopy(selected)
                engine.connect('Fanuc', 'P7', stage, selected['joints_rad'], direct_only=stage == 'retreat_place')
                if stage == 'pre_place': pre_place = copy.deepcopy(selected)
                step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
                engine.emit('P7 EDGE PASS '+stage+' cost='+str(ledger.local))
                if stage == 'place':
                    step = {'stage': stage, 'kind': 'release_contact_audit', 'cost_before': ledger.report()}
                    report['steps'].append(step)
                    audit = backend.audit_contact(engine.state)
                    step.update(status='pass', cost_after=ledger.report())
                    engine.emit('P7 RELEASE CONTACT MATCH '+str(audit['relative_TCP_pose_error']))
                if stage in ('grasp', 'place'):
                    event = 'grasp' if stage == 'grasp' else 'release'
                    step = {'stage': stage, 'kind': event, 'before': copy.deepcopy(engine.state),
                            'cost_before': ledger.report(), 'query_start': len(report['queries'])}
                    report['steps'].append(step)
                    backend.context='P7:'+event+':dwell'
                    engine.emit('P7 EVENT '+event)
                    engine.event('P7', 'Fanuc', event)
                    step.update(status='pass', after=copy.deepcopy(engine.state), cost_after=ledger.report(), query_end=len(report['queries']))
            if engine.state['parts']['P7']['release_contact_active']:
                raise CycleStop('P7_lip_not_separated_after_retreat', 'incomplete')
            engine.commit_task('P7', 'Fanuc')
            ledger.guard()
            report.update(status='pass_partial_diagnostic', P7_completed=True, stop='P7_retreat_complete_before_final_HOME')
    except CycleStop as exc:
        report.update(status=exc.status, reason=str(exc), stop='P7:'+str(step['stage'] if step else 'checkpoint'))
        if step is not None: step.update(status=exc.status, reason=str(exc), cost_after=ledger.report(), query_end=len(report['queries']))
        if engine is not None and hasattr(engine, 'failure'): report['first_failure'] = engine.failure
    except Exception as exc:
        report.update(status='incomplete', reason=type(exc).__name__+': '+str(exc))
    finally:
        if engine is not None:
            report.update(state=copy.deepcopy(engine.state), connections=engine.connections, events=engine.events,
                inventory_transitions=engine.commits, partial_duration_s=engine.state['time_s']-initial['time_s'])
        report['state']=copy.deepcopy(engine.state if engine else initial)
        report['computation'] = ledger.report()
        if backend is not None: report.update(CAD=backend.resolver.stats(), CAD_ambiguities=backend.resolver.ambiguities)
    if report.get('status') == 'pass_partial_diagnostic' and report['computation']['wall_time_s'] >= ledger.candidate.max_wall_time_s:
        report.update(status='path_search_exhausted', reason='candidate_wall_budget_including_cleanup')
    report['first_rejected_query'] = next((q for q in report['queries'] if q['status'] != 'pass'), None)
    report['protected_inputs_unchanged'] = all(digest(ROOT/key) == sha for key, sha in protected.items())
    if not report['protected_inputs_unchanged']: raise RuntimeError('Protected input changed')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'), 'stop': report.get('stop'),
        'cost': report['computation'], 'CAD': {k:v for k,v in report.get('CAD', {}).items() if k != 'worker_metadata'},
        'commits': [c['task'] for c in report.get('inventory_transitions', [])],
        'steps': [(s['stage'], s['kind'], s.get('status')) for s in report['steps']], 'output': str(output)}, indent=2), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'results/case2/cycle_v2/p7_after_P6_seed7.json')
    run(parser.parse_args().output)
