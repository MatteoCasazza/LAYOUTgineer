"""Secondary N5 protocol: shared constructive genes, no implicit repairs or seeds."""
import copy,json,math,random,hashlib
from types import SimpleNamespace
from thesis.experiments import main_free_protocol_v1 as primary
from thesis.experiments import fixed_reach_layout_v1 as decoder
from thesis.experiments import fixed_reach_feedback_v2 as evidence
from thesis.experiments import case2_vlm_prompt_v4 as scene_prompt
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.industrial_kitting_search_space import circular_yaw_blend
VERSION="case2_fixed_sources_N5_v1"
FEEDBACK_VERSION=evidence.VERSION+":"+evidence.SELECTION_VERSION+":campaign_slots_v1"
METHODS,BATCHES=primary.METHODS,primary.BATCHES
GA=dict(primary.GA, selection_version=evidence.SELECTION_VERSION, selection="tournament 3; complete J else necessary checks/completed tasks/attempted phase", crossover="two selected parents, allowed without J", resources=7, elitism=False)
old=primary.old
START,END=decoder.START,decoder.END
rcp_block=primary.rcp_block
strip_rcp=decoder.strip_rcp
LAST=math.nextafter(1.,0.)

def schema():
    # Compact server schema; local parse enforces version, 21 finite [0,1) genes, 22 IDs.
    item={"type":"object","properties":{"version":{"type":"string"},"genes":{"type":"array","items":{"type":"number"}},"order_id":{"type":"string"}},"required":["version","genes","order_id"]}
    return {"type":"object","properties":{"candidates":{"type":"array","items":item}},"required":["candidates"]}

def scientific(value):
    return {k:copy.deepcopy(v) for k,v in value.items() if k!="wall_s"}

def world_selector(decoded):
    return dict(layout=decoded["candidate"]["layout"],order_id=decoded["raw"]["order_id"])

def consume(text):
    # Keep the existing six-slot/API ledger contract, replace only local selector decoding.
    ledger=primary.reduced.consume('{"candidates":[]}')
    ledger.update(version=VERSION,response_text_sha256=hashlib.sha256(text.encode()).hexdigest(),
                  JSON_parsing="failed",envelope="not_checked",six_selectors="not_checked",
                  model_entries_received=None,extra_count=0,extra_entries=[])
    entries=[]
    try:
        value=decoder.old.world.json_value(text);ledger["JSON_parsing"]="pass"
        if isinstance(value,dict) and type(value.get("candidates")) is list:
            entries=value["candidates"];ledger.update(model_entries_received=len(entries),extra_count=max(0,len(entries)-6),extra_entries=copy.deepcopy(entries[6:]))
        decoder.old.world.v1.exact(value,("candidates",),"batch")
        if type(value["candidates"]) is not list:raise ValueError("candidates_array")
        ledger.update(envelope="pass",six_selectors="pass" if len(entries)==6 else "failed")
    except (ValueError,TypeError):
        ledger["envelope"]="failed" if ledger["JSON_parsing"]=="pass" else "not_checked"
        ledger["slots"]=[dict(index=i,category="invalid_proposal",reason="invalid_batch_JSON_or_envelope",local_decode="failed") for i in range(6)]
    else:
        rows=[];seen={};raw_seen={}
        for i in range(6):
            if i>=len(entries):
                rows.append(dict(index=i,category="invalid_proposal",reason="missing_output_not_replaced",local_decode="failed"));continue
            raw=entries[i];decoded=decoder.decode(raw,raw_id=i)
            row=dict(index=i,raw_entry=copy.deepcopy(raw),entry_sha256=fingerprint(raw),genotype=copy.deepcopy(raw),
                     constructive_decode=decoded,local_decode="pass" if decoded["category"]=="constructed" else "failed",
                     category=decoded["category"],reason=decoded.get("failure"),duplicate_of=None)
            raw_key=fingerprint(raw);row["duplicate_genotype_of"]=raw_seen.get(raw_key);raw_seen.setdefault(raw_key,i)
            key=decoded.get("candidate_sha256")
            if key:
                row["duplicate_of"]=seen.get(key);seen.setdefault(key,i)
            if decoded["category"]=="constructed":
                row.update(selector=world_selector(decoded),candidate=decoded["candidate"],candidate_sha256=key)
            rows.append(row)
        ledger["slots"]=rows
    ledger.update(invalid_slot_count=sum(x["category"] in ("input_invalid","invalid_proposal") for x in ledger["slots"]),
        local_infrastructure_error_count=0,locally_decoded_count=sum(x.get("local_decode")=="pass" for x in ledger["slots"]),
        genotype_duplicate_count=sum(x.get("duplicate_genotype_of") is not None for x in ledger["slots"]),
        preflight_admitted_count=None,duplicate_count=sum(x.get("duplicate_of") is not None for x in ledger["slots"]),
        slot_categories={k:sum(x["category"]==k for x in ledger["slots"]) for k in {x["category"] for x in ledger["slots"]}},
        batch_protocol_valid=ledger["envelope"]=="pass" and ledger["six_selectors"]=="pass")
    return ledger

reduced=SimpleNamespace(__file__=__file__,single=primary.reduced.single,schema=schema,consume=consume,http_error=primary.reduced.http_error)
gate=primary.gate


def campaign_evidence(row):
    out=evidence.canonical(row)
    r=out.get("result",out)
    r["complete_cycle_PASS"]=(r.get("complete") is True and r.get("continuous_replay_PASS") is True)
    out["raw_id"]=out.get("raw_id",r.get("slot_id"))
    if "raw" not in out and "genotype" in out:out["raw"]=copy.deepcopy(out["genotype"])
    return out


def propose(method,seed,g,slot,raw_id,parents,definition=None):
    if g and method=="ga" and (len(parents)!=10 or any(p.get("generation")!=g-1 for p in parents)):
        raise ValueError("GA_previous_ten_required")
    value=evidence.propose(method,seed,raw_id,g,[campaign_evidence(p) for p in parents])
    genotype=value.pop("raw")
    value.update(seed=seed,target_slot=slot,genotype=genotype,genotype_sha256=fingerprint(genotype),
        parents=value["operator_trace"]["parents"],backtracking=0)
    if method=="random":value.pop("generation",None);value["iteration_index_0_based"]=raw_id
    return value


class Protocol(primary.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None):
        super().__init__(method,extract);self.VERSION=VERSION+"_"+method
    def schema(self,count):
        if self.method in ("base","rcp") and count!=6:raise ValueError("six_slots")
        return schema()
    def prompt(self,image_manifest,count,generation,prior=None):
        if self.method not in ("base","rcp"):return "ALGORITHM_ONLY_NO_API: "+self.method
        if count!=6:raise ValueError("six_slots")
        text=evidence.prompt(self.method,generation,prior)
        text+=("\nCAMPAIGN_FIXED_SOURCES_N5_V1\nExactly one batch of six per generation. "
            "The same attached PNG is the reference scene, not a supplied source layout. "
            "Planning seed 7; 120 s/edge, 600 s/task, 1800 s/candidate. "
            "HandoffCase2Evaluator plans/replays HOME at robot changes and preserves explicit parking without duplication. "
            "A/M/J only after complete continuous replay PASS; J=0.5*M/88.982300522+0.5*A/1.286034758, no clamping. "
            "No historical candidate, trajectory, checkpoint or best is supplied. "
            "Every invalid, duplicate, missing output or API error consumes its slot; never replace or repair. "
            "A measured colliding branch is not proof that the whole layout is impossible.\n")
        return text
    def feedback(self,rows,top_k):
        # Existing fixed-reach rank and native evidence normalization; no new objective.
        canonical=[campaign_evidence(r) for r in rows]
        value=evidence.feedback(self.method,canonical)
        detail=primary.Protocol.feedback(self,rows,top_k)
        for item,rich,row in zip(value["outcomes"],detail["outcomes"],rows):
            item.update(source_slot=rich["source_slot"],candidate_sha256=rich["candidate_sha256"],
                decoded_world_selector=copy.deepcopy(row.get("selector")),
                endpoint_generation=rich["endpoint_generation"],
                necessary_certificate=rich.get("necessary_certificate"),
                first_measured_branch_collision=rich["first_measured_branch_collision"],
                absent_fields=rich["absent_fields"],
                construction_category=row.get("construction_category"),construction_failure=row.get("construction_failure"),
                physics_executed=row.get("physics_executed",False),
                A=row.get("A") if row.get("complete") and row.get("continuous_replay_PASS") else None)
            if rich.get("necessary_certificate"):item["first_stop"]=rich["first_stop"]
        if value["best"]:
            best=value["best"]
            value["best"]={k:copy.deepcopy(best.get(k)) for k in ("slot_id","generation","index","M","A","J")}
            value["best"]["selector"]=copy.deepcopy(best.get("genotype"))
        value.update(schema=FEEDBACK_VERSION,source="own_immediately_previous_generation_only",
            category_counts=detail["category_counts"])
        return value
