"""Versioned opt-in self-collision short circuit. No import-time installation.

Same original self report and collision criteria. Only already measured,
classified, finite negative self contacts may reject an endpoint early.
No geometry, sampler, RNG, budget or checkpoint semantics are changed.
"""
import ast
import contextlib
import copy
import inspect
import math
import textwrap
from unittest.mock import patch

VERSION="case2_measured_self_collision_early_exit_v1"

def early(label,report,compact):
    if label!="UR5e" or not report.get("unexpected_pairs"):
        return None
    for pair in report["unexpected_pairs"]:
        if not any(row.get("links",row.get("pair"))==pair
                   and row.get("classification")=="unexpected_penetration"
                   and isinstance(row.get("minimum_distance_m"),(int,float))
                   and math.isfinite(row["minimum_distance_m"]) and row["minimum_distance_m"]<0
                   for row in report["pairs"]):
            return None
    return dict(collision_free=False,
        unexpected=[dict(category="self",pair=copy.deepcopy(pair)) for pair in report["unexpected_pairs"]],
        contacts=[],self_collision=dict(copy.deepcopy(report),queried_pair_count=len(report["pairs"]),
            pairs=[compact(copy.deepcopy(row)) for row in report["pairs"] if row["classification"] not in ("clear","clear_within_query")]),
        part_environment=dict(unexpected=[],not_evaluated=True,reason="already_measured_self_collision"),
        collision_check_short_circuit=dict(version=VERSION,decision="reject_endpoint_only",
            self_queries_complete=True,environment_queries="not_evaluated",robot_robot_queries="not_evaluated",
            part_environment_queries="not_evaluated",all_pair_witnesses_complete=False,
            saved_native_calls=None,saved_wall_s=None))

def make(original,observer=None):
    original=getattr(original,"_self_exit_original",original)
    tree=ast.parse(textwrap.dedent(inspect.getsource(original)))
    positions=[i for i,node in enumerate(tree.body[0].body) if isinstance(node,ast.Assign)
        and any(isinstance(t,ast.Name) and t.id=="unexpected" for t in node.targets)]
    if len(positions)!=1:
        raise ValueError("original_collision_function_changed")
    def guard(label,report,compact):
        row=early(label,report,compact)
        if row is not None and observer:
            observer(copy.deepcopy(row))
        return row
    guard_code=ast.parse("_early = _qualified_self_exit(label, report, compact_contacts)\nif _early is not None:\n    return _early\n").body
    i=positions[0]+1;tree.body[0].body[i:i]=guard_code
    namespace=dict(original.__globals__,_qualified_self_exit=guard)
    exec(compile(ast.fix_missing_locations(tree),original.__code__.co_filename+"["+VERSION+"]","exec"),namespace)
    result=namespace[original.__name__]
    result._self_exit_original=original
    return result

class Collector:
    def __init__(self):
        self.sessions=0;self.events=0;self.groups={}
    def observe(self,backend,row):
        self.events+=1
        operation=copy.deepcopy(getattr(backend,"report",{}).get("active_operation"))
        task=getattr(backend,"actual_task",None)
        key=str(task)
        value=dict(task=task,operation=operation,self_collision=row["self_collision"],
            unexpected=row["unexpected"],partial=row["collision_check_short_circuit"])
        group=self.groups.setdefault(key,dict(count=0,first=value,last=value))
        group["count"]+=1;group["last"]=value
    def receipt(self):
        return dict(version=VERSION,sessions=self.sessions,short_circuited_queries=self.events,groups=copy.deepcopy(self.groups),
            feasible_or_completed_claim=False,decision_equivalence="already classified self collision remains rejected",
            global_search_equivalence=False,witnesses="Full self evidence; other pairs explicitly unqueried",
            observed_costs="Original measured ledger/native/invocation receipts; no counterfactual savings invented",
            saved_native_calls=None,saved_wall_s=None)

@contextlib.contextmanager
def scope(collector=None):
    """Reversible install for fresh main AND continuous-replay General sessions."""
    from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
    collector=collector or Collector()
    original=GeneralCycleSession.__enter__;installed=[]
    def enter(backend):
        result=original(backend)
        previous=backend.api.collision_check
        backend.api.collision_check=make(previous,lambda row:collector.observe(backend,row))
        installed.append((backend.api,previous))
        collector.sessions+=1
        return result
    try:
        with patch.object(GeneralCycleSession,"__enter__",enter):
            yield collector
    finally:
        for api,previous in reversed(installed):
            api.collision_check=previous

def validate_receipt(value,candidate_sha256):
    if value.get("version")!=VERSION or value.get("candidate_sha256")!=candidate_sha256:
        raise ValueError("collision_receipt_identity")
    count=value.get("short_circuited_queries");sessions=value.get("sessions")
    if type(count) is not int or count<0 or type(sessions) is not int or sessions<0:
        raise ValueError("collision_receipt_counts")
    total=0
    for group in value["groups"].values():
        n=group["count"]
        if type(n) is not int or n<1:raise ValueError("collision_receipt_group")
        total+=n
        for witness in (group["first"],group["last"]):
            if early("UR5e",witness["self_collision"],lambda row:row) is None:
                raise ValueError("collision_receipt_unmeasured")
            partial=witness["partial"]
            if partial["version"]!=VERSION or partial["all_pair_witnesses_complete"] is not False:
                raise ValueError("collision_receipt_partial_scope")
    if total!=count or (count>0 and sessions==0):
        raise ValueError("collision_receipt_counts")
    if value.get("global_search_equivalence") is not False or value.get("saved_wall_s") is not None or value.get("saved_native_calls") is not None:
        raise ValueError("collision_receipt_counterfactual_claim")
    return value
