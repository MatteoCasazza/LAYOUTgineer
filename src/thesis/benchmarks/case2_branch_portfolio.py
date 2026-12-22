"""Opt-in deterministic IK branch portfolio over the unchanged collision planner.

Each visit restarts the seeded RRT; no unverified tree or archived path is reused.
Wall limits are cooperative, as in the underlying planner. Computational limits
give repeatability unless wall time intervenes. This is not an on-disk resume API.
"""
import copy
from dataclasses import asdict, dataclass
import math
import time

from thesis.benchmarks.case2_cycle_v2 import CycleStop


@dataclass(frozen=True)
class PortfolioBudget:
    visit_wall_s: tuple = (3., 12., 24.)
    visit_samples: tuple = (128, 768, 1536)
    replay_reserve_s: float = 18.
    replay_reserve_samples: int = 600

    def __post_init__(self):
        if (not self.visit_wall_s or len(self.visit_wall_s) != len(self.visit_samples)
            or any(not math.isfinite(x) or x <= 0 for x in self.visit_wall_s)
            or any(type(x) is not int or x <= 0 for x in self.visit_samples)
            or not math.isfinite(self.replay_reserve_s) or self.replay_reserve_s < 0
            or type(self.replay_reserve_samples) is not int or self.replay_reserve_samples < 0):
            raise ValueError('Positive visit caps and nonnegative replay reserves required')


class VisitLedger:
    """A view charging the parent ledger; never resets task/edge/candidate totals."""
    def __init__(self, parent, wall_s, samples, clock=time.perf_counter):
        self.parent, self.clock = parent, clock
        self.started, self.before = clock(), parent.total['samples']
        self.wall_s, self.samples = wall_s, samples

    def __getattr__(self, name):
        return getattr(self.parent, name)

    def guard(self):
        self.parent.guard()
        if self.clock()-self.started >= self.wall_s:
            raise CycleStop('branch_slice_max_wall_time_s')

    def charge(self, name):
        self.guard()
        if name == 'samples' and self.parent.total['samples']-self.before >= self.samples:
            raise CycleStop('branch_slice_max_samples')
        self.parent.charge(name)

    def residual(self):
        self.guard()
        row = self.parent.residual()
        row['max_wall_time_s'] = min(row['max_wall_time_s'], self.wall_s-(self.clock()-self.started))
        row['max_samples'] = min(row['max_samples'], self.samples-(self.parent.total['samples']-self.before))
        return row


def progress_score(plan, start, goal):
    """Closest checked free sample, normalized by initial goal distance (lower wins).

    Only prefixes before the first rejection in an attempted edge are eligible;
    the RRT only launches edges from vertices reached by checked free paths.
    This is a scheduling heuristic, never a collision clearance certificate.
    """
    distance = lambda a, b: math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))
    initial = distance(start, goal)
    best = initial
    for leg in plan.get('evidence', {}).get('attempted_edges', []):
        for sample in leg.get('samples', []):
            if not sample.get('collision_free', False):
                break
            best = min(best, distance(sample['joints_rad'], goal))
    return best/initial if initial else 0.


def search_branches(candidates, start, attempt, ledger, *, seed=7, budget=None,
                    clock=time.perf_counter, progress=None, report_sink=None):
    """Try every fresh IK alternative before revisiting any; deepen by measured progress.

    ``attempt(candidate, visit_ledger, seed)`` must call the live planner, restore
    the incoming scene on return and provide fully checked replayable legs.
    A successful plan still needs ordinary CycleEngine replay with the parent.
    """
    budget = budget or PortfolioBudget()
    begun = clock()
    report = {'schema': 'case2_branch_portfolio_v1', 'seed': seed,
        'budget': asdict(budget), 'status': 'path_search_exhausted',
        'reason': 'branch_rounds_exhausted', 'branches': copy.deepcopy(candidates),
        'visits': [], 'selected_branch_rank': None, 'selected_plan': None,
        'restart_semantics': 'same_seed_restart_with_larger_caps; repeated checks charged',
        'persisted_in_edge_resume': False}
    if report_sink: report_sink(report)
    scores = {i: 1. for i in range(len(candidates))}
    retired = set()
    try:
        for round_index, (wall, samples) in enumerate(zip(budget.visit_wall_s, budget.visit_samples)):
            order = [i for i in range(len(candidates)) if i not in retired]
            if round_index:
                order.sort(key=lambda i: (scores[i], i))
            for position, rank in enumerate(order):
                remaining = ledger.residual()
                available_wall = remaining['max_wall_time_s']-budget.replay_reserve_s
                available_samples = remaining['max_samples']-budget.replay_reserve_samples
                if available_wall <= 0 or available_samples <= 0:
                    report['reason'] = ('search_wall_reserve_reached' if available_wall <= 0
                                        else 'search_sample_reserve_reached')
                    return report
                # First-round fair sharing still covers alternatives if setup was costly.
                divisor = len(order)-position if round_index == 0 else 1
                quota_wall = min(wall, available_wall/divisor)
                quota_samples = min(samples, max(1, available_samples//divisor))
                candidate = candidates[rank]
                visit = {'branch_rank': rank+1, 'branch_id': candidate['id'],
                    'IK_seed': candidate.get('seed'), 'search_seed': seed, 'round': round_index+1,
                    'quota_wall_s': quota_wall, 'quota_samples': quota_samples}
                report['visits'].append(visit)
                if progress: progress('branch_visit_start', **visit)
                before, started = copy.deepcopy(ledger.total), clock()
                view = VisitLedger(ledger, quota_wall, quota_samples, clock)
                stopped = None
                try:
                    plan = attempt(candidate, view, seed)
                except CycleStop as exc:
                    stopped = exc
                    plan = {'status': exc.status, 'reason': str(exc), 'legs': []}
                visit.update(status=plan['status'], reason=plan.get('reason'), plan=plan,
                    wall_time_s=clock()-started,
                    cost={k: ledger.total[k]-v for k, v in before.items()})
                scores[rank] = min(scores[rank], progress_score(plan, start, candidate['joints_rad']))
                visit['progress_score'] = scores[rank]
                if progress:
                    progress('branch_visit_done', **{k:v for k,v in visit.items() if k != 'plan'})
                if stopped is not None and stopped.status != 'path_search_exhausted':
                    raise stopped
                # A slice stop never hides exhaustion of the shared parent budget.
                ledger.guard()
                if plan['status'] == 'pass':
                    report.update(status='pass', reason='branch_path_found',
                                  selected_branch_rank=rank+1, selected_plan=plan)
                    return report
                if plan.get('reason') in ('fixed_endpoint_outside_joint_limits', 'max_nodes', 'max_proposals'):
                    retired.add(rank)
    except CycleStop as exc:
        if exc.status != 'path_search_exhausted':
            report.update(status=exc.status, reason=str(exc))
            raise
        report['reason'] = str(exc)
    finally:
        report['wall_time_s'] = clock()-begun
        report['branches_tried'] = len({v['branch_rank'] for v in report['visits']})
        report['visit_count'] = len(report['visits'])
    return report
