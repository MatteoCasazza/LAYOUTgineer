"""Opt-in nested edge scopes; historical task/candidate defaults stay unchanged."""
import copy
import time

from thesis.benchmarks.case2_cycle_v2 import CycleBudget, CycleStop
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget


class EdgeCycleBudget(CycleBudget):
    def __init__(self, task=None, candidate=None, clock=time.perf_counter, *, edge,
                 stop_requested=None, heartbeat=None):
        if not isinstance(edge, MotionBudget): raise TypeError('MotionBudget edge required')
        self.edge, self.current_edge = edge, None
        self.edges, self.exhaustions = [], []
        self.stop_requested, self.heartbeat = stop_requested, heartbeat
        self.last_heartbeat = float('-inf')
        super().__init__(task, candidate, clock)

    def edge_cost(self):
        if self.current_edge is None: return None
        row = self.current_edge
        return {**{k:self.total[k]-row['before'][k] for k in self.total},
                'wall_time_s': self.clock()-row['started']}

    def edge_rows(self):
        rows = copy.deepcopy(self.edges)
        if self.current_edge is not None: rows[-1]['cost'] = self.edge_cost()
        return rows

    def close_edge(self):
        if self.current_edge is not None:
            self.current_edge['cost'] = self.edge_cost()
            self.current_edge['scope_closed'] = True
            self.current_edge = None

    def begin(self, name):
        self.close_edge()
        super().begin(name)

    def begin_edge(self, name):
        self.guard()
        self.close_edge()
        row = {'name':name, 'task_scope':self.name, 'started':self.clock(),
               'before':dict(self.total), 'scope_closed':False}
        self.edges.append(row); self.current_edge = row

    def record_stop(self, reason, status='path_search_exhausted'):
        row = {'reason':str(reason), 'status':status, 'task_scope':self.name,
               'edge':self.current_edge['name'] if self.current_edge else None}
        if row not in self.exhaustions: self.exhaustions.append(row)

    def guard(self):
        if self.stop_requested and self.stop_requested():
            self.record_stop('requested_interruption','execution_interrupted')
            raise CycleStop('requested_interruption','execution_interrupted')
        try:
            super().guard()
            if self.current_edge is not None and self.edge_cost()['wall_time_s'] >= self.edge.max_wall_time_s:
                raise CycleStop('edge_max_wall_time_s')
        except CycleStop as exc:
            self.record_stop(exc,exc.status)
            raise
        now = self.clock()
        if self.heartbeat and now-self.last_heartbeat >= 5.:
            self.last_heartbeat = now
            self.heartbeat(self)

    def charge(self, name):
        self.guard()
        if self.current_edge is not None and self.edge_cost()[name] >= getattr(self.edge,'max_'+name):
            reason = 'edge_max_'+name
            self.record_stop(reason)
            raise CycleStop(reason)
        try: super().charge(name)
        except CycleStop as exc:
            self.record_stop(exc,exc.status)
            raise

    def residual(self):
        residual = super().residual()
        cost = self.edge_cost()
        if cost is not None:
            for name in (*self.total,'wall_time_s'):
                key = 'max_'+name
                residual[key] = min(residual[key], max(0,getattr(self.edge,key)-cost[name]))
        return residual
