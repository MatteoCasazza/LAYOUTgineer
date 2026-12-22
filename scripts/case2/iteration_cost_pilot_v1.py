"""Preregister/resume ONLY the N=2 cost pilot; four global physical allocations."""
import argparse
from contextlib import contextmanager
import copy
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
import final_campaign_v3 as common
import plan_iterations_v1 as offline_plan
import feedback_endpoint_v4 as feedback
from thesis.experiments import pilot_iteration_protocol_v1 as model
engine=common.engine
read,sha,fingerprint,atomic_json=common.read,common.sha,common.fingerprint,common.atomic_json
save,sealed,unsealed=common.save,common.sealed,common.unsealed
VERSION="case2_iteration_cost_pilot_runner_v1"
METHODS=("random","ga","base","rcp")
_original_hashes=common.code_hashes


def code_hashes():
    result=_original_hashes()
    for p in (Path(__file__),Path(model.__file__),Path(feedback.__file__),Path(offline_plan.__file__),Path(offline_plan.model.__file__)):
        result[p.relative_to(ROOT).as_posix()]=sha(p)
    for p in offline_plan.CASE1_FILES:result[p.relative_to(ROOT).as_posix()]=sha(p)
    return result


def extract(arm,row):
    return feedback.enrich(arm,row,common.extract_feedback(arm,row),engine)


@contextmanager
def bound(method,arm):
    protocol=model.Protocol(method,lambda row:extract(arm,row))
    with patch.object(engine,"model",protocol),patch.object(engine,"code_hashes",code_hashes),patch.object(engine.v2,"RecordingClient",common.CapturedClient),patch.object(engine,"generate",common.generate_batch):
        yield protocol


def slot_dir(root,method,g,index):
    name=f"draw_{g:03d}" if method=="random" else f"generation_{g:03d}"
    return Path(root)/method/name/f"proposal_{index:03d}"


def slot_key(method,g,index):return f"{method}/{'i' if method=='random' else 'g'}{g}/s{index}"


def initial_slots():return [("random",i,0) for i in range(2)]+[(m,0,i) for m in METHODS[1:] for i in range(model.BATCHES[m])]


def phase_slots(phase):
    return initial_slots() if phase=="initial" else [(m,1,i) for m in METHODS[1:] for i in range(model.BATCHES[m])]


def rows(root,method):
    return [read(p) for p in sorted((Path(root)/method).glob("*/proposal_*/summary.json"))]


def allocations(root):
    paths=sorted((Path(root)/"allocations").glob("a*.json"));result=[unsealed(p) for p in paths]
    if len(result)>4 or len({a["slot"] for a in result})!=len(result):raise ValueError("physical_allocation_cap_or_duplicate")
    for i,a in enumerate(result):
        if a["index"]!=i or a["allocated_s"]!=1800:raise ValueError("physical_allocation_sequence")
    return result


def emit(root,event_key,kind,**details):
    journal=engine.Journal(Path(root)/"journal");journal.recover()
    log=journal.directory/"progress.jsonl"
    events=[json.loads(x) for x in log.read_bytes().splitlines()] if log.exists() else []
    existing=next((x for x in events if x.get("event_key")==event_key),None)
    if existing:
        if existing["kind"]!=kind or any(existing.get(k)!=v for k,v in details.items()):raise ValueError("pilot_event_conflict")
    else:journal.write(kind,event_key=event_key,**details)


def prepare(root,*,technical=False):
    common.base.check_branch();root=Path(root).resolve()
    if root.exists():raise ValueError("fresh_pilot_root_required")
    root.mkdir(parents=True);arms={}
    for method in METHODS:
        with bound(method,root/method) as protocol:
            arm=engine.prepare(root/method,common.base.IMAGE/"scene.png",common.base.IMAGE/"manifest.json",batch_size=model.BATCHES[method],generations=2,seed=7)
            text=protocol.prompt(read(root/method/"context/manifest.json"),model.BATCHES[method],0,None)
            (root/method/"initial_prompt.txt").write_bytes(text.encode())
        arms[method]={"N":2,"slots":2*model.BATCHES[method],"batch_size":model.BATCHES[method],"manifest_sha256":sha(root/method/"manifest.json"),"initial_prompt_sha256":sha(root/method/"initial_prompt.txt")}
    m={"schema":VERSION,"N":2,"purpose":"separate cost pilot, not final campaign","technical_fake_only":technical,
        "arms":arms,"seed":7,"planning_seed":7,"VLM_generation_seeds":[7,8],"physical_budget_s":[120,600,1800],
        "maximum_physical_entries":4,"maximum_physical_allocated_s":7200,"allocation_refunds":False,
        "two_hours_scope":"sum of four full physical candidate allocations; excludes API latency, loading/export overhead; not an end-to-end wall deadline",
        "initial_proposal_order":[slot_key(*s) for s in initial_slots()],
        "refinement_proposal_order":[slot_key(*s) for s in phase_slots("refinement")],
        "initial_physical_queue_order":[slot_key(*s) for s in sorted(initial_slots(),key=lambda s:((s[1] if s[0]=="random" else s[2]),METHODS.index(s[0])))],
        "binding_order_initial":"Random draws 0 and 1, GA g0 ten, Base g0 six, RCP g0 six; then physical queue",
        "binding_order_refinement":"GA g1 ten, Base g1 six, RCP g1 six; no repeated Random draws",
        "physical_queue_order":"slot round ascending, then random/ga/base/rcp; Random draw index is its round; existing allocations retain order",
        "stop":"four allocations globally, unrecoverable infrastructure/integrity error, first-iteration technical barrier, or 46 sealed slots",
        "review":"initial cohort = two independent Random draws and g0 of GA/Base/RCP; all 24 results required; no feasibility thresholds; no refinement while pending",
        "pending":"bound proposal already consumed but evaluation pending; never timeout, rejected, replaced or passed to refinement as a result",
        "maximum_logical_API_requests":4,"maximum_API_attempts":4*arm["model_settings"]["api_max_attempts"],
        "model_settings":arm["model_settings"],"validator":engine.pilot.validator_contract(),"objective":arm["objective"],
        "GA":model.GA,"operators":"Case1; tournament3; arithmetic XY/circular yaw crossover only >=2 valid objectives; resource mutation .30/.10; no elitism; logs invocation and actual changes",
        "feedback_version":feedback.VERSION,"no_final3_results_imported":True,"cache":"disabled, duplicates consume slots and admitted duplicates need their own allocation",
        "no_silent_resampling":True,"case1_sha256":{str(p.relative_to(ROOT)):sha(p) for p in offline_plan.CASE1_FILES}}
    atomic_json(root/"manifest.json",m);(root/"manifest.sha256").write_text(sha(root/"manifest.json")+"\n",encoding="ascii")
    (root/"journal").mkdir();(root/"allocations").mkdir();verify(root);publish(root)
    return m


def verify(root):
    root=Path(root).resolve();common.base.check_branch();m=read(root/"manifest.json")
    if m["schema"]!=VERSION or sha(root/"manifest.json")!=(root/"manifest.sha256").read_text().strip():raise ValueError("pilot_manifest_integrity")
    if m["N"]!=2 or m["maximum_physical_entries"]!=4 or m["maximum_physical_allocated_s"]!=7200:raise ValueError("pilot_fixed_caps")
    if m["case1_sha256"]!={str(p.relative_to(ROOT)):sha(p) for p in offline_plan.CASE1_FILES}:raise ValueError("Case1_changed")
    for method,a in m["arms"].items():
        arm=root/method
        if sha(arm/"manifest.json")!=a["manifest_sha256"] or sha(arm/"initial_prompt.txt")!=a["initial_prompt_sha256"]:raise ValueError("pilot_arm_integrity")
        with bound(method,arm):engine.verified(arm)
        for p in arm.glob("*/proposal_*/summary.json"):engine.verify_seal(p.parent,read(p),arm)
        for p in arm.glob("*/proposal_*/proposal.json"):
            record=read(p)
            if record.get("outcome")=="parsed":
                if fingerprint(record["candidate"])!=record["candidate_sha256"] or model.old.previous.legacy.selector.decode(record["selector"])!=record["candidate"]:raise ValueError("pending_candidate_integrity")
                if record.get("raw_artifact_sha256"):
                    raw_path=p.parent/"raw.json";raw=unsealed(raw_path)
                    if sha(raw_path)!=record["raw_artifact_sha256"] or raw["selector"]!=record["selector"]:raise ValueError("pending_raw_integrity")
            if record.get("batch_accounting_sha256") and sha(p.parent.parent/"batch_accounting_v3.json")!=record["batch_accounting_sha256"]:raise ValueError("pending_batch_integrity")
            if record.get("raw_response") and sha(p.parent.parent/record["raw_response"])!=record["raw_response_sha256"]:raise ValueError("pending_response_integrity")
    for a in allocations(root):
        method,g,i=a["method"],a["iteration"],a["proposal_index"]
        record=read(slot_dir(root,method,g,i)/"proposal.json")
        if a["candidate_sha256"]!=record["candidate_sha256"]:raise ValueError("allocation_candidate_integrity")
    journal_path=root/"journal/progress.jsonl"
    if journal_path.exists() and not (root/"journal/journal_pending.json").exists():
        _,_,last=engine.Journal._prefix(None,journal_path.read_bytes())
        if last!=read(root/"journal/status.json")["last_progress"]:raise ValueError("pilot_journal_status_integrity")
        for line in journal_path.read_bytes().splitlines():
            event=json.loads(line)
            if event["kind"] in ("proposal_bound","evaluation_sealed"):
                method,iteration,slot=event["slot"].split("/")
                d=slot_dir(root,method,int(iteration[1:]),int(slot[1:]))
                name,key=("proposal.json","proposal_sha256") if event["kind"]=="proposal_bound" else ("summary.json","summary_sha256")
                if sha(d/name)!=event[key]:raise ValueError("pilot_journal_artifact_integrity")
            if event["kind"]=="physical_allocation":
                allocated=next((a for a in allocations(root) if a["slot"]==event["slot"]),None)
                if allocated is None or sha(root/"allocations"/f'a{allocated["index"]:03d}.json')!=event["allocation_sha256"]:
                    raise ValueError("lost_or_changed_physical_allocation")
            if event["kind"]=="batch_received":
                d=root/event["method"]/f'generation_{event["iteration"]:03d}'
                if sha(d/"api.json")!=event["receipt_sha256"] or sha(d/"batch_accounting_v3.json")!=event["ledger_sha256"]:raise ValueError("pilot_batch_journal_integrity")
    return m


def bind_algorithm(root,method,g,index):
    arm=Path(root)/method;d=slot_dir(root,method,g,index);d.mkdir(parents=True,exist_ok=True)
    if (d/"proposal.json").exists():return read(d/"proposal.json")
    parents=[]
    if method=="ga" and g:
        for p in sorted((arm/"generation_000").glob("proposal_*/summary.json")):
            raw=unsealed(p.parent/"raw.json");parents.append({**raw,"result":read(p)})
    definition=model.old.previous.legacy.selector.model.load_case2_domain_definition()
    raw_id=g if method=="random" else 10*g+index
    raw=model.propose(method,7,g,index,raw_id,parents,definition)
    if (d/"raw.json").exists():
        if unsealed(d/"raw.json")!=raw:raise ValueError("raw_proposal_resume_integrity")
    else:sealed(d/"raw.json",raw)
    candidate=model.old.previous.legacy.selector.decode(raw["selector"])
    record={"outcome":"parsed","selector":raw["selector"],"candidate":candidate,"candidate_sha256":fingerprint(candidate),"raw_id":raw_id,"raw_artifact_sha256":sha(d/"raw.json")}
    save(d/"candidate_decoded.json",candidate);save(d/"selector.json",raw["selector"]);save(d/"proposal.json",record)
    return record


def bind_phase(root,phase,clients,sleep_fn,fault):
    requested=phase_slots(phase)
    for method in METHODS:
        selected=[s for s in requested if s[0]==method]
        if not selected:continue
        arm=Path(root)/method
        with bound(method,arm):
            if method in ("base","rcp"):
                g=0 if phase=="initial" else 1
                if read(Path(root)/"manifest.json")["technical_fake_only"] and clients.get(method) is None and not (arm/f"generation_{g:03d}/api.json").exists():
                    raise ValueError("fake_client_required_for_unfinished_request")
                previous=[r for r in rows(root,method) if r.get("generation")==0] if g else []
                if g:
                    expected=unsealed(Path(root)/f"review_feedback_{method}.json")
                    if fingerprint(engine.model.feedback(previous,2))!=fingerprint(expected):raise ValueError("review_feedback_changed")
                d,context=engine.generation_context(arm,g,read(arm/"manifest.json"),previous)
                batch=engine.generate(arm,d,context,read(arm/"manifest.json"),clients.get(method),sleep_fn)
                emit(root,f"batch:{method}:{g}","batch_received",method=method,iteration=g,receipt_sha256=sha(d/"api.json"),ledger_sha256=sha(d/"batch_accounting_v3.json"))
            for _,g,i in selected:
                output=slot_dir(root,method,g,i)
                if method in ("random","ga"):record=bind_algorithm(root,method,g,i)
                else:output,record=common.proposal_batch(output.parent,i,batch)
                emit(root,"bind:"+slot_key(method,g,i),"proposal_bound",slot=slot_key(method,g,i),proposal_sha256=sha(output/"proposal.json"))
                if fault:fault("after_binding",slot_key(method,g,i))
                gate=model.gate(record["selector"]) if record["outcome"]=="parsed" else {"admitted":False,"category":record["outcome"]}
                gate_path=output/"gate.json"
                if gate_path.exists():
                    if unsealed(gate_path)!=gate:raise ValueError("bound_gate_changed")
                else:sealed(gate_path,gate)
                if not gate["admitted"] and not (output/"summary.json").exists():seal_result(root,method,g,i,record,None,None)
                if (output/"summary.json").exists():
                    emit(root,"seal:"+slot_key(method,g,i),"evaluation_sealed",slot=slot_key(method,g,i),summary_sha256=sha(output/"summary.json"))
            if method in ("base","rcp") and batch["API_terminal_error"]:
                sealed(Path(root)/"halt.json",{"reason":"API_infrastructure_error","method":method,"iteration":g,"receipt_sha256":sha(d/"api.json")})
                return False
    return True


def seal_result(root,method,g,i,record,evaluate,stop,fault=None):
    arm=Path(root)/method;output=slot_dir(root,method,g,i)
    def buffered_write(path,value):
        if Path(path)!=output/"summary.json":atomic_json(path,value)
    with bound(method,arm),patch.object(common,"atomic_json",buffered_write):
        row=common.evaluate_slot(arm,output.parent,g,i,record,output,evaluate,stop,
            fault=(lambda event:fault(event,slot_key(method,g,i))) if fault else None)
    if row is None:return None
    earlier=[x for m in METHODS for x in rows(root,m) if x.get("pilot_slot") and x.get("pilot_slot")!=slot_key(method,g,i)]
    duplicate=next((r for r in earlier if record.get("candidate_sha256") and r.get("candidate_sha256")==record["candidate_sha256"]),None)
    row["physics_rerun"]=bool(duplicate and row.get("physics_executed"))
    row.update(pilot_slot=slot_key(method,g,i),duplicate_of=duplicate.get("pilot_slot") if duplicate else None,
        proposal_consumed=True,iteration_index=g,method=method,slot_id=slot_key(method,g,i))
    if method=="ga":row["GA_operator_trace"]=unsealed(output/"raw.json")["operator_trace"]
    if method=="random":row.pop("generation",None);row["random_draw_index"]=g
    atomic_json(output/"summary.json",row)
    if fault:fault("after_summary_commit",slot_key(method,g,i))
    emit(root,"seal:"+slot_key(method,g,i),"evaluation_sealed",slot=slot_key(method,g,i),summary_sha256=sha(output/"summary.json"))
    return row


def reserve(root,method,g,i,record):
    key=slot_key(method,g,i);items=allocations(root)
    found=next((a for a in items if a["slot"]==key),None)
    if found:return found
    if len(items)>=4:return None
    a={"index":len(items),"slot":key,"method":method,"iteration":g,"proposal_index":i,"candidate_sha256":record["candidate_sha256"],"allocated_s":1800}
    sealed(Path(root)/"allocations"/f"a{len(items):03d}.json",a)
    return a


def publish(root):
    root=Path(root);m=read(root/"manifest.json");methods={}
    for method in METHODS:
        arm=root/method;rr=rows(root,method);bound_paths=sorted(arm.glob("*/proposal_*/proposal.json"))
        ranked=model.old.previous.legacy.ranked(rr)
        api=engine.api_accounting(arm)
        pending=[]
        for p in bound_paths:
            if p.with_name("summary.json").exists():continue
            g=int(p.parent.parent.name.rsplit("_",1)[1]);i=int(p.parent.name.rsplit("_",1)[1]);rec=read(p)
            pending.append({"slot":slot_key(method,g,i),"candidate_sha256":rec.get("candidate_sha256"),"status":"pending_evaluation","proposal_sha256":sha(p)})
        methods[method]={"proposal_slots_total":m["arms"][method]["slots"],"proposals_consumed":len(bound_paths),"sealed_results":len(rr),
            "pending_evaluations":len(bound_paths)-len(rr),"unbound_proposals":m["arms"][method]["slots"]-len(bound_paths),"physical_entries":len(list(arm.glob("*/proposal_*/physical_entry.json"))),
            "complete_cycles":len(ranked),"best":ranked[0] if ranked else None,"API":api,
            "API_logical_requests":len(api["batches"]),"API_attempts":api["attempts"],"API_wall_s":api["generation_wall_s"],
            "model_entries_received":sum(b.get("returned_count") or 0 for b in api["batches"]),
            "API_error_reserved_slots":sum(b.get("reserved_slots") or 0 for b in api["batches"] if b.get("outcome")=="infrastructure_error"),
            "raw_algorithm_draws":len(list(arm.glob("*/proposal_*/raw.json"))),"pending_slots":pending,
            "physical_evaluation_wall_s":sum(r.get("evaluation_wall_s") or 0 for r in rr),"GA_operator_traces":[unsealed(p)["operator_trace"] for p in sorted(arm.glob("*/proposal_*/raw.json"))] if method=="ga" else [],"rows":rr}
    aa=allocations(root)
    result={"schema":VERSION,"methods":methods,"physical_allocations_used":len(aa),"physical_allocated_s":1800*len(aa),
        "maximum_physical_allocated_s":7200,"physical_cap_reached":len(aa)==4,"pending_evaluations":sum(x["pending_evaluations"] for x in methods.values()),
        "review_status":unsealed(root/"review.json")["status"] if (root/"review.json").exists() else "NOT_RUN",
        "halt":unsealed(root/"halt.json") if (root/"halt.json").exists() else None,
        "runner_wall_s":sum(unsealed(p)["wall_s"] for p in (root/"invocations").glob("*.json"))}
    atomic_json(root/"progress.json",{"payload":result,"sha256":fingerprint(result)})
    return result


def initial_evidence(root):
    result={};missing=[]
    for method,g,i in initial_slots():
        d=slot_dir(root,method,g,i);key=slot_key(method,g,i)
        if not (d/"summary.json").exists():missing.append(key)
        else:result[key]=sha(d/"summary.json")
    return result,missing


def review_ready(root):
    path=Path(root)/"review.json"
    if not path.exists():return False
    data=unsealed(path);evidence,missing=initial_evidence(root)
    if data["status"]!="PASS":return False
    if missing or evidence!=data["evidence"] or sha(Path(root)/"manifest.json")!=data["manifest_sha256"]:raise ValueError("review_evidence_changed")
    for method,digest in data["feedback_sha256"].items():
        if sha(Path(root)/f"review_feedback_{method}.json")!=digest:raise ValueError("review_feedback_integrity")
    return True


def _review(root):
    root=Path(root).resolve();verify(root);evidence,missing=initial_evidence(root)
    if (root/"review.json").exists():
        if review_ready(root):return unsealed(root/"review.json")
        return unsealed(root/"review.json")
    if missing:return {"status":"PENDING","missing":missing,"reason":"pending evaluations are not results; refinement blocked","new_API_calls":0,"new_physical_entries":0}
    failures=[];hashes={}
    if (root/"halt.json").exists():failures.append("infrastructure_halt")
    for method in ("base","rcp"):
        arm=root/method;rr=rows(root,method)
        with bound(method,arm):f=engine.model.feedback(rr,2)
        if any(not x["source_slot"].startswith(method+"/") for x in f["outcomes"]):raise ValueError("cross_method_feedback")
        if not any(r.get("complete") for r in rr) and f["best"] is not None:raise ValueError("invalid_best")
        sealed(root/f"review_feedback_{method}.json",f);hashes[method]=sha(root/f"review_feedback_{method}.json")
    for path in root.rglob("progress.jsonl"):
        if (path.parent/"journal_pending.json").exists():raise ValueError("pending_journal_at_review")
        _,_,last=engine.Journal._prefix(None,path.read_bytes())
        if last!=read(path.parent/"status.json")["last_progress"]:raise ValueError("journal_status_at_review")
    decision={"status":"FAIL" if failures else "PASS","failures":failures,"evidence":evidence,"manifest_sha256":sha(root/"manifest.json"),"feedback_sha256":hashes,
        "criteria":"integrity, accounting, own feedback and best semantics only; no feasibility/J threshold","new_API_calls":0,"new_physical_entries":0}
    sealed(root/"review.json",decision);emit(root,"technical_review","technical_review",decision_sha256=sha(root/"review.json"));publish(root)
    return decision


def review(root):
    root=Path(root).resolve();verify(root)
    lock=root/"manager";lock.mkdir(exist_ok=True)
    with engine.Journal(lock)._writer():
        engine.Journal(root/"journal").recover()
        return _review(root)


def _resume(root,phase,*,execute=False,clients=None,evaluate=None,stop=None,sleep_fn=time.sleep,fault=None):
    root=Path(root).resolve();m=verify(root)
    if not execute:raise ValueError("explicit_execute_pilot_required")
    if m["technical_fake_only"]!=(clients is not None or evaluate is not None):raise ValueError("fake_real_mixing")
    if m["technical_fake_only"] and evaluate is None:raise ValueError("fake_physical_backend_required")
    if phase not in ("initial","refinement"):raise ValueError("phase")
    lock=root/"manager";lock.mkdir(exist_ok=True);started=time.perf_counter()
    with engine.Journal(lock)._writer():
        engine.Journal(root/"journal").recover()
        try:
            if (root/"halt.json").exists():return publish(root)
            if phase=="refinement":
                if not review_ready(root):return publish(root)
                if len(allocations(root))>=4 and not any(slot_dir(root,method,g,i).joinpath("proposal.json").exists() for method,g,i in phase_slots(phase)):return publish(root)
            if stop and stop():return publish(root)
            if not bind_phase(root,phase,clients or {},sleep_fn,fault):return publish(root)
            work=phase_slots(phase)
            work.sort(key=lambda s:((s[1] if s[0]=="random" else s[2]),METHODS.index(s[0])))
            for method,g,i in work:
                d=slot_dir(root,method,g,i)
                if (d/"summary.json").exists():continue
                if stop and stop():return publish(root)
                record=read(d/"proposal.json");a=reserve(root,method,g,i,record)
                if a is None:
                    emit(root,"cap:"+phase,"physical_cap_stop",phase=phase,physical_allocations=4)
                    return publish(root)
                if fault:fault("after_allocation",slot_key(method,g,i))
                emit(root,"allocate:"+a["slot"],"physical_allocation",allocation_sha256=sha(root/"allocations"/f'a{a["index"]:03d}.json'),slot=a["slot"])
                row=seal_result(root,method,g,i,record,evaluate,stop,fault)
                if row is None:return publish(root)
                if row["category"]=="infrastructure_error":
                    sealed(root/"halt.json",{"reason":"physical_infrastructure_error","slot":a["slot"]});return publish(root)
            if phase=="initial":emit(root,"first_iteration_barrier","first_iteration_barrier",review_required=True)
            return publish(root)
        finally:
            out=root/"invocations";out.mkdir(exist_ok=True)
            sealed(out/f"{time.time_ns()}.json",{"phase":phase,"wall_s":time.perf_counter()-started})
            publish(root)


def resume(root,phase,**kwargs):
    _resume(root,phase,**kwargs)
    return unsealed(Path(root)/"progress.json")


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("mode",choices=("prepare","verify","status","resume","review-first-iteration"))
    p.add_argument("--root",type=Path,required=True);p.add_argument("--phase",choices=("initial","refinement"));p.add_argument("--execute-pilot",action="store_true")
    a=p.parse_args()
    if a.mode=="prepare":result=prepare(a.root)
    elif a.mode=="verify":result={"integrity":"PASS","N":verify(a.root)["N"]}
    elif a.mode=="status":verify(a.root);result=publish(a.root)
    elif a.mode=="review-first-iteration":result=review(a.root)
    else:
        if not a.execute_pilot or not a.phase:p.error("--execute-pilot and --phase required")
        result=resume(a.root,a.phase,execute=True)
    print(json.dumps(result,indent=2))


if __name__=="__main__":main()
