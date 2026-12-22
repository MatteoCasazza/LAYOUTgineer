"""WF20 post-fault revision: censored infrastructure slot, no third retry.

prepare is explicit and new-root-only; it is never run by plan/check/run.
Original roots, old manifests and both failed attempts remain immutable.
"""
import argparse,ast,contextlib,hashlib,inspect,json,math,os,shutil,sys,textwrap,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
import recover_wf20_native_crash_v1 as native
import wf20_second_native_fault_plan_v1 as administrative
import case2_self_collision_early_exit_v1 as correction
from thesis.experiments import wf20_closed_history_maintenance_v3 as maintenance
from thesis.experiments import wf20_readonly_hash_epoch_v1 as audit
base=native.base;old=native.old;s=native.s;campaign=native.campaign;independent=native.independent
VERSION="WF20_post_native_fault_censored_selfexit_v1"
FENCE=b"WF20 post-native-fault revision required; use wf20_post_native_fault_v1.py\n"
REL=native.REL;SLOT=native.SLOT;METHODS=native.METHODS
Log=native.Log;lock=native.lock;put=native.put;read=native.read;compact_state=native.compact_state;LOG_CAP=native.LOG_CAP
DEFAULT_SOURCE=ROOT/"results/case2/wf20p2r3_native_random_g3s0_v1"
DEFAULT_EVENT=ROOT/"logs/case2/wf20_light_v3_qualification_20261106/measurement_v2/second_fault_event.json"

def control(root):return Path(root)/"p4"
def mapped(name):
    path=Path(name)
    if path.is_relative_to(REL):
        tail=path.relative_to(REL)
        if tail.parts[0] in ("evaluation","evaluation_started.json","physical_started.json"):
            return Path("p4/attempt2")/tail
    return path
def code_hashes():
    return {str(Path(p).resolve()):s.sha(p) for p in (__file__,correction.__file__,maintenance.__file__,audit.__file__,administrative.__file__)}
@contextlib.contextmanager
def readonly():
    with audit.epoch((s.sha,old.sha,old.physical.sha)):
        yield

def plan(source,event):
    value=administrative.proposal(source,event)
    return dict(value,revision=VERSION,choice="censor_infrastructure_no_retry",
                physical_attempts=2,maximum_additional_physical_attempts_for_s0=0,
                administrative_seal_is_not_scientific_result=True,
                target_root=str(ROOT/"results/case2/wf20p2r4_sc_v1"),
                correction_version=correction.VERSION,maintenance_version=maintenance.VERSION_OPT)

def validate_second_attempt(source):
    source=Path(source)
    encoding=s.sealed(source/REL/"encoding.json")
    child=source/REL/"evaluation"
    checkpoint=next(child.glob("0000_*/checkpoint_v2/manifest.json"))
    first=next((source/"ncr1/original_attempt/evaluation").glob("0000_*/checkpoint_v2/manifest.json"))
    header=native.data(checkpoint);first_header=native.data(first)
    if header["identity"]!=first_header["identity"] or header["identity"]["input_candidate_sha256"]!=encoding["candidate_sha256"]:
        raise ValueError("second_checkpoint_identity")
    manifest=native.data(child/"manifest.json");entry=manifest["candidates"][0]
    marker=s.sealed(source/REL/"evaluation_started.json")
    physical=s.sealed(source/REL/"physical_started.json")
    if (marker["candidate_manifest_sha256"]!=s.sha(child/"manifest.json")
        or native.data(child/"candidates/0000.json")!=encoding["candidate"]
        or entry["sha256"]!=encoding["candidate_sha256"]
        or entry["file_sha256"]!=s.sha(child/"candidates/0000.json")
        or manifest["planning_seed"]!=7 or manifest["count"]!=1
        or physical["candidate_sha256"]!=encoding["candidate_sha256"]
        or physical["resume"] is not False or physical["trajectory_reference"] is not None):
        raise ValueError("second_physical_input_binding")
    native_dir=checkpoint.parent.parent
    last=native.data(native_dir/"session_000/status.json")["last_progress"]["cost"]
    if any(last[k]<value for k,value in header["consumed"].items()):
        raise ValueError("second_checkpoint_accounting")
    canonical,_,_=old.physical.engine.HandoffHomePolicy().compile(encoding["candidate"])
    return old.pilot.store.read(checkpoint,header["identity"],canonical["schedule"]["actions"])

def prepare(source,root,event,*,execute=False,acknowledge=False):
    source=Path(source).resolve();root=Path(root).resolve()
    if not execute or not acknowledge:raise ValueError("explicit_prepare_and_censoring_acknowledgement_required")
    if root==source or root in source.parents or source in root.parents:raise ValueError("separate_root_required")
    if (control(root)/"manifest.json").exists():
        verify(root);return status(root)
    if root.exists():raise ValueError("fresh_destination_required_partial_copy_requires_review")
    with readonly():
        inherited=native.verify(source);before=base.status(source)
    if before["consumed"]!=before["sealed"]+1 or before["halt"] or before["storage_pause"]:
        raise ValueError("source_not_single_known_native_fault")
    unknown=[p.parent.name for p in source.glob("invocations/*/start.json") if not p.with_name("finish.json").exists()]
    if unknown!=[administrative.INVOCATION]:raise ValueError("exactly_second_fault_invocation_required")
    validate_second_attempt(source)
    p=plan(source,event)
    inv=native.inventory(source)
    if os.name=="nt" and any(len(str(root/mapped(n)))>=260 for n in inv):raise ValueError("Windows_path_limit")
    if shutil.disk_usage(root.parent).free<8*s.GIB+sum(f.stat().st_size for f in source.rglob("*") if f.is_file()):
        raise ValueError("copy_disk_margin")
    shutil.copytree(source,root,copy_function=shutil.copy2)  # PRIVATE COPY, no shared source hardlinks.
    if native.inventory(root)!=inv or native.inventory(source)!=inv:raise ValueError("copy_or_source_changed")
    c=control(root);c.mkdir()
    s.publish(c/"source_inventory.json",inv);s.publish(c/"administrative_plan.json",p)
    (root/"CANCEL").write_bytes(FENCE)  # Fence private copy before any administrative mutation.
    for name in ("evaluation","evaluation_started.json","physical_started.json"):
        src=root/REL/name;dest=c/"attempt2"/name
        if not src.resolve().is_relative_to(root) or not dest.resolve().is_relative_to(root):raise ValueError("archive_escape")
        dest.parent.mkdir(parents=True,exist_ok=True);os.replace(src,dest)
    s.publish(root/"invocations"/administrative.INVOCATION/"finish.json",p["proposed_finish"])
    adjustment=p["first_fault_supplement_proposal"]["receipt"]
    d=root/"invocations/admin_first_fault_prefix_247999"
    s.publish(d/"start.json",dict(method="random",record_kind="administrative_accounting_adjustment",
                                started_unix_s=time.time(),new_proposals=0,physical_result=None))
    s.publish(d/"finish.json",adjustment)
    enc=s.sealed(root/REL/"encoding.json")
    closure=dict(version=VERSION,slot_id=SLOT,record_kind="administrative_closure",
        category="infrastructure_error",physical_outcome="unknown",M=None,A=None,J=None,
        physical_attempts=2,retry_exhausted=True,new_proposals=0,
        first_attempt="ncr1/original_attempt",second_attempt="p4/attempt2",
        administrative_plan_sha256=s.sha(c/"administrative_plan.json"))
    s.publish(root/REL/"administrative_closure.json",closure)
    original_put=campaign.api._BASE_PUT
    def admin_put(path,value):
        if Path(path)==root/REL/"summary.json":
            value=dict(value,record_kind="administrative_closure",censored_infrastructure=True,
                physics_executed=True,physical_outcome="unknown",physical_attempts=2,
                algorithmic_proposal_consumed_once=True,retry_exhausted=True,native_wall_s_unavailable=True,
                execution_revision=VERSION,wall_scope="Administrative sealing only; lost attempts debited separately.")
            value.pop("native_wall_s",None)  # No invented measured physical duration.
        return original_put(path,value)
    with base.scope(),campaign.identity(),campaign.compact_access(root),campaign.api.scope(),patch.object(campaign.api,"_BASE_PUT",admin_put):
        old.seal_slot(root,"random",3,0,enc,dict(category="infrastructure_error",
            evaluation_status="infrastructure_exception_no_terminal_physics",
            complete_cycle_PASS=False,reason="Two native faults; one retry exhausted; physical outcome censored",
            M=None,A=None,J=None),time.perf_counter())
    claim=Path(inherited["global_retry_claim_path"])
    if not claim.exists():raise ValueError("original_retry_claim_required")
    m=dict(version=VERSION,source_root=str(source),source_inventory_sha256=s.sha(c/"source_inventory.json"),
        source_sealed=before["sealed"],source_consumed=before["consumed"],
        admin_summary_sha256=s.sha(root/REL/"summary.json"),
        admin_closure_sha256=s.sha(root/REL/"administrative_closure.json"),
        plan_sha256=s.sha(c/"administrative_plan.json"),code_sha256=code_hashes(),
        global_retry_claim_path=str(claim),global_retry_claim_sha256=s.sha(claim),
        planned=320,wall_limit_s=432000,maximum_further_attempts_for_s0=0,
        selected_policy="censored_infrastructure_no_retry",acknowledged_censoring=True,
        physical_caps_unchanged=[120,600,1800],seed_unchanged=7,old_manifest_sha256=s.sha(source/"manifest.json"))
    s.publish(c/"manifest.json",m)
    (root/"CANCEL").write_bytes(FENCE)
    old.Journal(root/"journal").write("post_native_fault_revision_prepared",version=VERSION,
        original_scientific_seals=before["sealed"],administrative_seals=1,new_proposals=0,
        maximum_further_attempts_for_s0=0,summary_sha256=m["admin_summary_sha256"],correction=correction.VERSION)
    verify(root);state=status(root);old.atomic_json(root/"progress.json",state)
    if native.inventory(source)!=inv:raise ValueError("original_source_changed")
    return state

def is_admin(root,row):
    return row.get("slot_id")==SLOT and row.get("summary_sha256")==s.sealed(control(root)/"manifest.json")["admin_summary_sha256"]

def verify(root):
    root=Path(root).resolve();c=control(root);m=s.sealed(c/"manifest.json")
    if m["version"]!=VERSION or m["code_sha256"]!=code_hashes() or m["maximum_further_attempts_for_s0"]!=0:
        raise ValueError("post_fault_revision_identity")
    if m["planned"]!=320 or m["wall_limit_s"]!=432000 or not m["acknowledged_censoring"]:raise ValueError("budget_or_policy")
    if s.sha(c/"source_inventory.json")!=m["source_inventory_sha256"] or s.sha(c/"administrative_plan.json")!=m["plan_sha256"]:
        raise ValueError("post_fault_inventory_or_plan")
    inv=s.sealed(c/"source_inventory.json");source=Path(m["source_root"])
    if native.inventory(source)!=inv:raise ValueError("original_incident_root_changed")
    mutable={"progress.json","journal/progress.jsonl","journal/status.json","CANCEL"}
    for name,h in inv.items():
        if name not in mutable and s.sha(root/mapped(name))!=h:raise ValueError("imported_history_changed:"+name)
    if s.sha(root/"manifest.json")!=m["old_manifest_sha256"] or not (root/"journal/progress.jsonl").read_bytes().startswith((source/"journal/progress.jsonl").read_bytes()):
        raise ValueError("manifest_or_journal_prefix")
    if s.sha(Path(m["global_retry_claim_path"]))!=m["global_retry_claim_sha256"]:raise ValueError("retry_claim_changed")
    for filename,key in (("summary.json","admin_summary_sha256"),("administrative_closure.json","admin_closure_sha256")):
        if s.sha(root/REL/filename)!=m[key]:raise ValueError("administrative_closure_changed")
    row=s.sealed(root/REL/"summary.json")
    if row["category"]!="infrastructure_error" or not row["censored_infrastructure"] or row["complete"] or any(row.get(k) is not None for k in ("M","A","J")):
        raise ValueError("invented_physical_result")
    if any((root/REL/name).exists() for name in ("evaluation","evaluation_started.json","physical_started.json","physical_receipt.json")):
        raise ValueError("forbidden_third_attempt")
    p=s.sealed(c/"administrative_plan.json")
    if s.sealed(root/"invocations"/administrative.INVOCATION/"finish.json")!=p["proposed_finish"]:
        raise ValueError("second_fault_accounting")
    if s.sealed(root/"invocations/admin_first_fault_prefix_247999/finish.json")!=p["first_fault_supplement_proposal"]["receipt"]:
        raise ValueError("first_fault_accounting")
    base.verify(root)
    for path in root.glob("*/generation_*/slot_*/summary.json"):
        value=s.sealed(path)
        if path.relative_to(root).as_posix() not in inv and value["slot_id"]!=SLOT:
            if value.get("execution_revision")!=VERSION or value.get("collision_check_revision")!=correction.VERSION:
                raise ValueError("missing_execution_revision")
            if value.get("physics_executed"):
                receipt=s.sealed(path.parent/"collision_revision_receipt.json")
                correction.validate_receipt(receipt,value["candidate_sha256"])
                if receipt["execution_revision"]!=VERSION:
                    raise ValueError("revision_receipt_binding")
    return m

def status(root):
    root=Path(root).resolve();v=base.status(root);m=s.sealed(control(root)/"manifest.json")
    method=v["methods"]["random"];den=method["consumed"]
    infrastructure=sum(item["category_counts"].get("infrastructure_error",0) for item in v["methods"].values())
    random_infrastructure=method["category_counts"].get("infrastructure_error",0)
    known=method["sealed"]-random_infrastructure
    ready=not any(v[k] for k in ("halt","storage_pause","unknown_invocations")) and v["consumed"]==v["sealed"] and infrastructure==1
    v["post_fault_revision"]=dict(version=VERSION,state="ready_with_one_censored_infrastructure_slot" if ready else "blocked_requires_review",
        censored_slots=[SLOT],administrative_seals=1,scientific_terminal_seals=v["sealed"]-infrastructure,
        historical_seals=m["source_sealed"],maximum_further_attempts_for_s0=0,
        random_known_outcomes=known,random_observed_feasible_fraction_known=method["complete"]/known if known else None,
        random_observed_feasible_fraction_bounds=[method["complete"]/den,(method["complete"]+random_infrastructure+method["pending"])/den] if den else None,
        archived_failed_physical_attempts=2,physical_attempts_including_archive=method["physical_entries"]+2,
        unknown_archived_native_wall=True,global_wall_upper_bounds_not_exact=True)
    return v

@contextlib.contextmanager
def execution(root):
    root=Path(root).resolve()
    original_physical=old.physical_once;original_put=campaign.api._BASE_PUT
    def put_revision(path,value):
        if Path(path).name=="summary.json" and root in Path(path).parents:
            value=dict(value,execution_revision=VERSION,collision_check_revision=correction.VERSION)
        if Path(path).name=="start.json" and Path(path).parent.parent==root/"invocations":
            value=dict(value,execution_revision=VERSION,collision_check_revision=correction.VERSION)
        return original_put(path,value)
    def physical(*args,**kwargs):
        if args[1:4]==("random",3,0):raise ValueError("third_attempt_forbidden")
        slot=old.directory(args[0],*args[1:4])
        collector=correction.Collector()
        try:
            with correction.scope(collector):
                return original_physical(*args,**kwargs)
        finally:
            if (slot/"physical_started.json").exists() and not (slot/"collision_revision_receipt.json").exists():
                encoding=s.sealed(slot/"encoding.json")
                value=dict(collector.receipt(),candidate_sha256=encoding["candidate_sha256"],execution_revision=VERSION)
                correction.validate_receipt(value,encoding["candidate_sha256"])
                s.Guard(root,campaign.policy(root)).check("volumetric_write",len(s.encode(value)))
                s.publish(slot/"collision_revision_receipt.json",value)
    with base.scope(),patch.object(base.prior,"FENCE",FENCE),base.prior.execution(root),patch.object(campaign.api,"_BASE_PUT",put_revision),patch.object(old,"physical_once",physical),patch.object(independent,"maintain",maintenance.maintain):
        yield

def blocked(driver,state):
    if state.get("post_fault_revision",{}).get("state")!="ready_with_one_censored_infrastructure_slot":
        return "post_fault_requires_review"
    return independent.blocked(driver,state)

def resume(root,method,*,through,execute=False,technical=False,**kwargs):
    root=Path(root).resolve()
    if not execute or method not in METHODS:raise ValueError("explicit_execution_required")
    if technical!=s.sealed(root/"manifest.json")["technical_fake_only"]:raise ValueError("execution_mode")
    with readonly():verify(root);state=status(root)
    driver=Driver(root,method)
    reason=blocked(driver,state)
    if reason:raise ValueError(reason)
    _generation(root,method,through,technical=technical,**kwargs)
    with readonly():verify(root);return status(root)

def _generation(root,method,through,*,technical=False,**kwargs):
    # The loop already performs a full admission audit and a mandatory full
    # audit after every generation. Do not duplicate those imported-root scans.
    # Keep fast revision checks under the writer lock; the original compact/core
    # verifiers still run before evaluation.
    before=independent.paused_inventory(root)
    with old.api.lock(root):
        m=s.sealed(control(root)/"manifest.json")
        if m["version"]!=VERSION or m["code_sha256"]!=code_hashes():
            raise ValueError("post_fault_revision_identity")
        if s.sha(root/REL/"summary.json")!=m["admin_summary_sha256"]:
            raise ValueError("administrative_closure_changed")
        if s.sha(Path(m["global_retry_claim_path"]))!=m["global_retry_claim_sha256"]:
            raise ValueError("retry_claim_changed")
        with execution(root),patch.object(old.api,"lock",lambda p:contextlib.nullcontext()):
            independent.compact_resume(root,method,through=through,execute=True,technical=technical,**kwargs)
    if independent.paused_inventory(root)!=before:raise ValueError("RCP_pause_changed")

class Driver(native.Driver):
    def verify(self):
        with readonly():return verify(self.root)
    def status(self):
        with readonly():return status(self.root)
    def hazards(self):
        from types import SimpleNamespace
        previous=self.runner;self.runner=SimpleNamespace(FENCE=FENCE)
        try:return native.overnight.Driver.hazards(self)
        finally:self.runner=previous
    def retained_rows(self,rows):
        for method in METHODS+("rcp",):
            for row in rows[method]:
                if is_admin(self.root,row):continue
                pack=self.root/"compact_storage"/method/f"generation_{row['generation']:03d}"/f"slot_{row['index']:03d}"
                if not all((pack/name).exists() for name in ("commit.json","pruned.json")):return False
        return True
    def retained(self,method,g):
        rows=self.rows()
        return len([r for r in rows[method] if r["generation"]==g])==4 and self.retained_rows(rows)
    def resume(self,method,g):return _generation(self.root,method,g)

def unreviewed(rows,root):
    return any(row.get("category")=="infrastructure_error" and not is_admin(root,row) for row in rows)

def build_run():
    # Reuse the tested original loop, including partial g3 +3, per-generation
    # verification, wall caps and all stop paths. Only the two infrastructure
    # predicates exempt the ONE hash-pinned reviewed administrative row.
    tree=ast.parse(textwrap.dedent(inspect.getsource(native.run)))
    changes=0
    for node in ast.walk(tree):
        if isinstance(node,ast.If) and isinstance(node.test,ast.Call) and isinstance(node.test.func,ast.Name) and node.test.func.id=="any":
            source=ast.unparse(node.test)
            if "infrastructure_error" in source:
                iterable=node.test.args[0].generators[0].iter
                node.test=ast.Call(func=ast.Name(id="unreviewed",ctx=ast.Load()),args=[iterable,ast.Name(id="root",ctx=ast.Load())],keywords=[])
                changes+=1
    if changes!=2:raise ValueError("original_loop_changed")
    namespace=dict(native.__dict__,__file__=__file__,VERSION=VERSION,Driver=Driver,blocked=blocked,unreviewed=unreviewed)
    exec(compile(ast.fix_missing_locations(tree),__file__,"exec"),namespace)
    return namespace["run"]
run=build_run()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode",choices=("plan","prepare","check","verify","run"))
    p.add_argument("--root",type=Path);p.add_argument("--source",type=Path,default=DEFAULT_SOURCE)
    p.add_argument("--event",type=Path,default=DEFAULT_EVENT);p.add_argument("--execute",action="store_true")
    p.add_argument("--acknowledge-infrastructure-censoring",action="store_true")
    p.add_argument("--method",choices=METHODS,default="random");p.add_argument("--through",type=int,choices=range(20),default=19)
    p.add_argument("--max-hours",type=float,default=10);p.add_argument("--logs",type=Path,default=ROOT/"logs/case2/wf20_post_native_fault_v1")
    a=p.parse_args()
    if a.mode=="plan":value=plan(a.source,administrative.load(a.event))
    elif a.mode=="prepare":
        if a.root is None:p.error("--root required")
        value=prepare(a.source,a.root,administrative.load(a.event),execute=a.execute,acknowledge=a.acknowledge_infrastructure_censoring)
    else:
        if a.root is None or not (control(a.root)/"manifest.json").exists():p.error("prepared post-fault root required; active incident root forbidden")
        if a.mode=="run":
            if not a.execute:p.error("--execute required")
            value=run(a.root,a.method,a.through,a.logs,max_hours=a.max_hours)
            print(json.dumps(value,indent=2));raise SystemExit(value["exit_code"])
        with readonly():verify(a.root);value=status(a.root)
        if a.mode=="check":value=dict(verification="PASS",stop_reason=blocked(Driver(a.root.resolve(),a.method),value),
            next_generation=native.next_generation(Driver(a.root.resolve(),a.method).rows()[a.method],a.through),campaign=value)
    print(json.dumps(value,indent=2))
if __name__=="__main__":main()
