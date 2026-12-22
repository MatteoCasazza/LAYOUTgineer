"""Opt-in branch portfolio for every explicit-cycle task edge and parking edge."""
import copy
from dataclasses import asdict, dataclass, field

from thesis.benchmarks.case2_branch_portfolio import PortfolioBudget, search_branches
from thesis.benchmarks.case2_cycle_v2 import CycleEngine, CycleStop, STAGES
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_work_portfolio import WorkPortfolioBudget, search_work_branches, wall_stop, VERSION as WORK_VERSION
from thesis.benchmarks.case2_grasp_frontier import search_grasp_frontier, VERSION as FRONTIER_VERSION
from thesis.benchmarks.case2_task_frontier import run_task_frontier, VERSION as TASK_FRONTIER_VERSION, LEGACY_VERSION as TASK_FRONTIER_LEGACY_VERSION

POLICY_VERSION = 'case2_branch_portfolio_v1'


@dataclass(frozen=True)
class BranchPortfolioPolicy:
    edge: MotionBudget = field(default_factory=MotionBudget)
    portfolio: PortfolioBudget = field(default_factory=PortfolioBudget)
    version: str = POLICY_VERSION

    def __post_init__(self):
        if self.version != POLICY_VERSION or not isinstance(self.edge, MotionBudget) or not isinstance(self.portfolio, PortfolioBudget):
            raise ValueError('Unsupported branch portfolio policy')

    def descriptor(self):
        return {'version': self.version, 'edge': asdict(self.edge), 'portfolio': asdict(self.portfolio)}


@dataclass(frozen=True)
class WorkPortfolioPolicy:
    edge: MotionBudget = field(default_factory=lambda: MotionBudget(
        max_samples=4096,max_segments=512,max_cad_verifications=128))
    portfolio: WorkPortfolioBudget = field(default_factory=WorkPortfolioBudget)
    version: str = WORK_VERSION

    def __post_init__(self):
        if self.version!=WORK_VERSION or not isinstance(self.edge,MotionBudget) or not isinstance(self.portfolio,WorkPortfolioBudget):
            raise ValueError('Unsupported work portfolio policy')

    def descriptor(self):
        return {'version':self.version,'edge':asdict(self.edge),'portfolio':asdict(self.portfolio)}


@dataclass(frozen=True)
class GraspFrontierPolicy(WorkPortfolioPolicy):
    version: str = FRONTIER_VERSION
    frontier: WorkPortfolioBudget = field(default_factory=lambda: WorkPortfolioBudget(
        replay_reserve_s=36., replay_reserve_samples=1200))

    def __post_init__(self):
        if (self.version!=FRONTIER_VERSION or not isinstance(self.edge,MotionBudget)
            or not isinstance(self.portfolio,WorkPortfolioBudget) or not isinstance(self.frontier,WorkPortfolioBudget)):
            raise ValueError('Unsupported grasp frontier policy')

    def descriptor(self):
        return {**super().descriptor(),'frontier':asdict(self.frontier),
                'chain_scope':'task starting at actual HOME, open and empty; pre_grasp + grasp'}


@dataclass(frozen=True)
class TaskFrontierPolicy(WorkPortfolioPolicy):
    refine_place_contact: bool = False
    version: str = TASK_FRONTIER_VERSION
    max_states: int = 128
    direct_burst_visits: int = 4
    direct_burst_checks: int = 256

    def __post_init__(self):
        if (self.version not in (TASK_FRONTIER_VERSION,TASK_FRONTIER_LEGACY_VERSION) or not isinstance(self.edge,MotionBudget)
                or not isinstance(self.portfolio,WorkPortfolioBudget)
                or type(self.max_states) is not int or self.max_states<2
                or any(type(x) is not int or x<=0 for x in (self.direct_burst_visits,self.direct_burst_checks))):
            raise ValueError('Unsupported task frontier policy')

    def descriptor(self):
        extra=({'PLACE_refinement':'local_nominal_PLACE_refinement_v1'} if self.refine_place_contact else {})
        return {**super().descriptor(),**extra,'max_states':self.max_states,
                'direct_burst_visits':self.direct_burst_visits,'direct_burst_checks':self.direct_burst_checks,
                'RRT_reserved_checks':self.portfolio.checks[0],
                'edge_cache':'task-local exact full state, target, auxiliary grasp, collision context, seed and work caps; fresh replay',
                'scope':'all task waypoints from actual incoming state; verified replay prefixes',
                'phase_budget':'shared cumulative work and active wall per waypoint across all alternatives',
                'checkpoint':'completed task/parking boundaries only; no initial or partial-task write'}


class PortfolioCycleEngine(CycleEngine):
    def __init__(self, *a, policy, stop_after_edge=None, **kw):
        super().__init__(*a, **kw)
        self.policy, self.stop_after_edge = policy, stop_after_edge
        self.portfolios = []

    def _options(self, robot, task, stage, candidates, direct_only=False):
        before = copy.deepcopy(self.state)
        options = [{**c, 'id': c.get('id', i)} for i,c in enumerate(candidates)]
        original = self.backend.plan
        def attempt(candidate, view, seed):
            # CAD uses the same visit deadline; its resolver still charges the
            # shared parent ledger through this view. Collision rules unchanged.
            holders = [h for h in (self.backend, getattr(self.backend, 'resolver', None))
                       if h is not None and hasattr(h, 'ledger')]
            previous = [(h, h.ledger) for h in holders]
            for h in holders: h.ledger = view
            try:
                return original(before, robot, task, stage, candidate['joints_rad'], view,
                                seed=seed, direct_only=direct_only)
            finally:
                for h, prior in previous: h.ledger = prior
                self.backend.apply(copy.deepcopy(before))
        def retain(report):
            self.portfolios.append({'robot':robot, 'task':task, 'stage':stage, 'search':report})
        search = search_work_branches if isinstance(self.policy, WorkPortfolioPolicy) else search_branches
        report = search(options, before['robots'][robot]['joints_rad'], attempt,
            self.ledger, seed=self.seed, budget=self.policy.portfolio, clock=self.ledger.clock,
            progress=lambda kind, **row: self.emit(kind+' '+str(row)), report_sink=retain)
        if report['status'] != 'pass': raise CycleStop(report['reason'],report['status'])
        target = options[report['selected_branch_rank']-1]['joints_rad']
        self.backend.plan = lambda *a, **kw: report['selected_plan']
        try:
            result = super().connect(robot, task, stage, target, direct_only=direct_only)
        finally:
            self.backend.plan = original
        if self.stop_after_edge == (task, stage):
            raise CycleStop('diagnostic_edge_complete', 'diagnostic_edge_pass')
        return result

    def connect(self, robot, task, stage, target, *, direct_only=False):
        # Parking has a fixed canonical HOME endpoint; it still gets visit caps,
        # direct-first RRT attempts and the shared replay reserve.
        self.ledger.begin_edge(str(task)+':'+stage)
        return self._options(robot, task, stage, [{'id':0,'joints_rad':list(target)}], direct_only)

    def task(self, task, assignment):
        if getattr(self.policy, 'waiting_policy_version', None) is not None:
            from thesis.benchmarks.case2_inactive_wait import run_wait_task
            return run_wait_task(self, task, assignment['robot'])
        robot = assignment['robot']
        self.ledger.begin(task)
        if isinstance(self.policy,TaskFrontierPolicy):
            return run_task_frontier(self,task,robot)
        stages=STAGES
        arm=self.state['robots'][robot]
        if (isinstance(self.policy,GraspFrontierPolicy) and arm['joints_rad']==self.backend.homes[robot]
                and not arm['tool_closed'] and arm['holding'] is None):
            self._grasp_chain(robot,task)
            self.event(task,robot,'grasp')
            stages=STAGES[2:]
        for stage in stages:
            self.ledger.begin_edge(task+':'+stage)
            options = self.backend.candidates(self.state, robot, task, stage, self.ledger)
            self._options(robot, task, stage, options,
                direct_only=stage == 'retreat_place' and self.state['parts'][task].get('release_contact_active', False))
            if stage in ('grasp', 'place'):
                self.event(task, robot, 'grasp' if stage == 'grasp' else 'release')
        self.commit_task(task, robot)

    def _grasp_chain(self,robot,task):
        self.ledger.begin_edge(task+':HOME_pre_grasp_grasp')
        before=copy.deepcopy(self.state);original=self.backend.plan
        def speculative(parent):
            state=copy.deepcopy(before)
            state['robots'][robot].update(joints_rad=list(parent['joints_rad']),stage='pre_grasp')
            return state
        def outgoing(parent):
            try:return self.backend.candidates(speculative(parent),robot,task,'grasp',self.ledger)
            finally:self.backend.apply(copy.deepcopy(before))
        def attempt(parent,stage,target,view,seed):
            state=before if stage=='pre_grasp' else speculative(parent)
            holders=[h for h in (self.backend,getattr(self.backend,'resolver',None))
                     if h is not None and hasattr(h,'ledger')]
            previous=[(h,h.ledger) for h in holders]
            for h in holders:h.ledger=view
            try:return original(state,robot,task,stage,target['joints_rad'],view,seed=seed)
            finally:
                for h,prior in previous:h.ledger=prior
                self.backend.apply(copy.deepcopy(before))
        def retain(report):self.portfolios.append({'robot':robot,'task':task,'stage':'pre_grasp_grasp','search':report})
        parents=self.backend.candidates(before,robot,task,'pre_grasp',self.ledger)
        parents=[{**c,'id':c.get('id',i)} for i,c in enumerate(parents)]
        def normalized_outgoing(parent):
            return [{**c,'id':c.get('id',i)} for i,c in enumerate(outgoing(parent))]
        report=search_grasp_frontier(parents,before['robots'][robot]['joints_rad'],normalized_outgoing,
            attempt,self.ledger,budget=self.policy.frontier,seed=self.seed,clock=self.ledger.clock,
            progress=lambda kind,**row:self.emit(kind+' '+str(row)),report_sink=retain)
        if report['search_status']!='pass':raise CycleStop(report['reason'],report['status'])
        t=self.ledger.clock();cost=dict(self.ledger.total)
        try:
            for stage,plan in zip(('pre_grasp','grasp'),report['selected_plans']):
                self.backend.plan=lambda *a,_plan=plan,**kw:_plan
                target=plan['legs'][-1]['samples'][-1]['joints_rad']
                entry=CycleEngine.connect(self,robot,task,stage,target)
                report['replay'].append({'stage':stage,'status':entry['status'],
                    'checks':sum(len(l['samples']) for l in entry['replay']),
                    'duration_s':sum(l['estimated_motion_time_s'] for l in entry['replay'])})
            self.ledger.guard()
            report.update(status='pass',reason='two_edges_and_replay_passed',completion='complete')
        except CycleStop as exc:
            timeout=exc.status=='timeout' or wall_stop(exc)
            report.update(status='timeout' if timeout else exc.status,reason=str(exc),completion='incomplete')
            raise
        finally:
            self.backend.plan=original
            report['replay_wall_time_s']=self.ledger.clock()-t
            report['replay_cost']={k:self.ledger.total[k]-v for k,v in cost.items()}
        if self.stop_after_edge == (task,'grasp'):
            raise CycleStop('diagnostic_chain_complete_before_tool_close','diagnostic_chain_pass')
