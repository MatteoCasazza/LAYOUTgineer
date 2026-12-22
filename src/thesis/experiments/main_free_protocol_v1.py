"""Main N=5: independent world XY/yaw, same gates and own feedback. Opt-in."""
import copy,hashlib,json,random
from collections import Counter
from thesis.experiments import exploratory_five_v1 as previous
from thesis.experiments import pilot_iteration_protocol_v1 as operators
from thesis.experiments import case2_layout_sampling_v2 as sampling
from thesis.experiments import case2_vlm_rcp_block_v2 as capability
from thesis.proposers import fanuc_rcp_context_v2 as fanuc
from thesis.proposers import seven_pregrasp_card_v1 as card
from thesis.benchmarks import seven_pregrasp_preflight_v3 as reach
VERSION="case2_main_free_N5_v1"
FEEDBACK_VERSION=VERSION+":own_feedback"
METHODS=operators.METHODS
BATCHES=operators.BATCHES
GA=operators.GA
old,reduced=operators.old,operators.reduced
START="\n\nMAIN_FREE_RCP_BEGIN\n"
END="\nMAIN_FREE_RCP_END\n"

def propose(method,seed,g,slot,raw_id,parents,definition):
    if method=="ga" and g:return operators.propose(method,seed,g,slot,raw_id,parents,definition)
    if method not in ("random","ga"):raise ValueError("algorithm_method")
    rng=random.Random(int(hashlib.sha256(f"{VERSION}:{method}:{seed}:{raw_id}".encode()).hexdigest(),16))
    genes=[rng.random() for _ in range(30)];registry=old.previous.legacy.selector.catalog()["records"];record=rng.choice(registry)
    candidate=sampling.decode(genes,record["order"],definition);selector=dict(layout=candidate["layout"],order_id=record["order_id"])
    raw=dict(raw_id=raw_id,method=method,seed=seed,target_slot=slot,genes=genes,selector=selector,candidate_sha256=old.previous.legacy.selector.fingerprint(candidate),repairs=0,boundary_adjustments=[],parents=[],crossover=False,operator_trace=dict(selection_invoked=False,selection_reason="independent_draw" if method=="random" else "initial_population",crossover_invoked=False,crossover_skip_reason="independent_draw" if method=="random" else "initial_population",mutation_invoked=False,mutation_applied_resources=[],elitism=False))
    if method=="random":raw["iteration_index_0_based"]=raw_id
    else:raw["generation"]=g
    return raw

def gate(selector,definition=None):
    candidate=old.previous.legacy.selector.decode(selector)
    domain=old.previous.legacy.selector.model.preflight(candidate,definition)
    cert=reach.check(candidate) if domain["in_domain"] else None
    admitted=domain["in_domain"] is True and cert["decision"]!="certified_unreachable"
    return dict(admitted=admitted,category="admitted" if admitted else "out_of_domain" if not domain["in_domain"] else "reachability_rejected",domain={k:domain[k] for k in ("in_domain","failure_reasons","failure_details")},reachability=cert)

def rcp_block():
    return dict(version=VERSION+":RCP",profile=capability.block(),Fanuc_operational=fanuc.practical_text(fanuc.model()),seven_pregrasp_necessary_card=card.text())

def strip_rcp(text):
    if text.count(START)!=1 or text.count(END)!=1:raise ValueError("one_RCP_block")
    before,rest=text.split(START);_,after=rest.split(END);return before+after

class Protocol(previous.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None):
        super().__init__(method,extract);self.VERSION=VERSION+"_"+method
    def prompt(self,image_manifest,count,generation,prior=None):
        if self.method not in ("base","rcp"):return "ALGORITHM_ONLY_NO_API: "+self.method
        text=previous.Protocol("base").prompt(image_manifest,6,generation,prior)
        if generation:
            text=text.replace("Start without any supplied layout or feasible parent. Baseline identifies the reference only.","Refine using only your own previous generation and its observed outcomes; best remains null without a complete cycle.")
        text+="\n\nMAIN_FREE_COMMON_V1\nThe common validator applies preflight v3 to all seven required pre_grasp endpoints; passing is necessary only. Ten independent WORLD [x,y,yaw] poses (30 coordinates), bases/sources/fixture free in the declared table/yaw domain and one of all 22 order IDs. No constructive or robot-relative decoder. No supplied layout or historical candidate. Preserve catalog allocation and explicit parking; evaluator plans HOME at robot handoffs without duplicating existing HOME parking. Exactly six raw selectors per request; invalids, duplicates, missing output and API failure consume reserved slots. Only full-cycle continuous-replay PASS has M/A/J. Search exhaustion and temporal guards are inconclusive, never physical impossibility. Propose six distinct candidates; duplicates still consume slots, no repair or replacement."
        if self.method=="rcp":text+=START+json.dumps(rcp_block(),sort_keys=True,separators=(",",":"))+END
        return text
    @staticmethod
    def category(metadata,outcome):
        if metadata.get("evaluation_status")=="search_inconclusive":return "search_inconclusive"
        return previous.Protocol.category(metadata,outcome)
    def feedback(self,rows,top_k):
        if any(r.get("method",self.method)!=self.method for r in rows):raise ValueError("own_method_feedback_only")
        eligible=[r for r in rows if self.eligible(r) and r.get("continuous_replay_PASS") is True];best=min(eligible,key=lambda r:(r["J"],r.get("generation",0),r["index"])) if eligible else None
        outcomes=[]
        for row in rows:
            stop=copy.deepcopy(row.get("diagnostic_first_stop") or row.get("first_witness") or None)
            item=dict(source_slot=row.get("slot_id") or row.get("pilot_slot"),candidate_sha256=row.get("candidate_sha256"),selector=copy.deepcopy(row.get("selector")),category=row["category"],first_stop=stop,endpoint_generation=copy.deepcopy(row.get("endpoint_generation")),first_measured_branch_collision=copy.deepcopy(row.get("first_measured_collision")),duplicate_of=row.get("duplicate_of"),physics_executed=row.get("physics_executed",False),M=row.get("M"),A=row.get("A"),J=row.get("J"),absent_fields=[])
            if item["endpoint_generation"] is None:item["absent_fields"].append("endpoint_generation:not_recorded")
            cert=row.get("reachability_certificate") or (row.get("first_witness") or {}).get("certificate")
            if cert:
                if old.previous.legacy.selector.fingerprint({k:v for k,v in cert.items() if k!="certificate_sha256"})!=cert["certificate_sha256"]:raise ValueError("certificate_integrity")
                item["first_stop"]=dict(task=cert["task"],waypoint=cert["phase"],reason=cert["reason"])
                item["necessary_certificate"]=dict(certificate_sha256=cert["certificate_sha256"],scope=cert["scope"],checks=[{k:c.get(k) for k in ("task","robot","decision","reason","margin_mm","excess_m","violated_condition","shoulder_discriminant_m2")} for c in cert.get("checks",[cert])])
            outcomes.append(item)
        return dict(schema=FEEDBACK_VERSION,source="own_immediately_previous_generation_only",best=({k:copy.deepcopy(best.get(k)) for k in ("generation","index","slot_id","selector","M","A","J")} if best else None),category_counts=dict(Counter(r["category"] for r in rows)),outcomes=outcomes,interpretation=dict(search_inconclusive="Finite IK/path/work/time search is inconclusive; not impossible.",measured_collision="Measured rejected state/branch; not universal layout impossibility. Initial HOME collision blocks this required start.",geometry_unresolved="Unresolved conservative geometry, no demonstrated collision.",reachability_rejected="Certified necessary model violation for the named exact endpoint, not collision or timeout.",missing="Null/absent means not recorded, never zero or HOME by assumption."))
