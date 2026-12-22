"""Cost pilot N=2: Case1 operators with explicit application traces."""
import copy
import hashlib
import random
from thesis.experiments import final3_protocol as previous
from thesis.benchmarks.case2_candidate import RESOURCES
from thesis.benchmarks.industrial_kitting_search_space import wrap_yaw, circular_yaw_blend
VERSION = "case2_iteration_cost_pilot_v1"
FEEDBACK_VERSION = "case2_no_visit_endpoint_feedback_v4"
METHODS = previous.METHODS
old = previous.old
reduced = previous.reduced
gate = previous.gate
BATCHES = {"random": 1, "ga": 10, "base": 6, "rcp": 6}
GA = {"population_size": 10, "tournament_size": 3, "mutation_probability": .30, "mutation_fraction": .10, "elitism": False}


def propose(method, seed, generation, slot, raw_id, parents, definition):
    if method not in ("random", "ga"):
        raise ValueError("algorithm_method")
    if method == "random" or generation == 0:
        result = previous.propose(method, seed, generation, slot, raw_id, [], definition)
        result.update(boundary_adjustments=[], crossover=False, operator_trace={
            "selection_invoked":False,"selection_reason":"independent_draw" if method=="random" else "initial_population",
            "crossover_invoked":False,"crossover_skip_reason":"independent_draw" if method=="random" else "initial_population",
            "mutation_invoked":False,"mutation_applied_resources":[],"elitism":False})
        if method == "random":
            result.pop("generation",None)
            result["iteration_index_0_based"]=raw_id
        return result
    if len(parents) != GA["population_size"] or any(p["generation"] != generation-1 for p in parents):
        raise ValueError("GA_requires_previous_ten_sealed_parents")
    rng = random.Random(int(hashlib.sha256(f"{VERSION}:{seed}:{generation}:{slot}:{raw_id}".encode()).hexdigest(),16))
    complete = [p for p in parents if old.previous.legacy.eligible(p["result"])]
    pool = complete or parents
    selection_trials=[]
    def choose():
        contestants = rng.sample(pool, min(GA["tournament_size"],len(pool)))
        chosen=min(contestants,key=lambda p: float(p["result"]["J"])) if complete else rng.choice(contestants)
        selection_trials.append({"contestants":[p["raw_id"] for p in contestants],"chosen":chosen["raw_id"],
            "mode":"complete_J_tournament_3" if complete else "uniform_no_J"})
        return chosen
    a = choose()
    b = choose() if len(complete) >= 2 else None
    layout = copy.deepcopy(a["selector"]["layout"])
    alphas = {}
    if b:
        for name in RESOURCES:
            x,y = a["selector"]["layout"][name],b["selector"]["layout"][name]
            if x == y:
                continue
            alpha = rng.random();alphas[name] = alpha
            layout[name] = {k: alpha*x[k]+(1-alpha)*y[k] for k in ("x","y")}
            layout[name]["yaw"] = circular_yaw_blend(x["yaw"],y["yaw"],alpha)
    before_mutation=copy.deepcopy(layout)
    mutations=[];adjustments=[]
    for name in RESOURCES:
        if rng.random() >= GA["mutation_probability"]:
            continue
        mutations.append(name)
        pose=layout[name]
        yaw=wrap_yaw(pose["yaw"]+rng.uniform(-.10*2*3.141592653589793,.10*2*3.141592653589793))
        x0,x1,y0,y1=old.sampling.translation_intervals(name,yaw,definition)
        proposed={"x":pose["x"]+rng.uniform(-.10*(x1-x0),.10*(x1-x0)),
                  "y":pose["y"]+rng.uniform(-.10*(y1-y0),.10*(y1-y0)),"yaw":yaw}
        bounded={"x":min(x1,max(x0,proposed["x"])),"y":min(y1,max(y0,proposed["y"])),"yaw":yaw}
        if proposed != bounded:
            adjustments.append({"resource":name,"before":proposed,"after":bounded,"reason":"Case1_explicit_individual_table_containment"})
        layout[name]=bounded
    registry=old.previous.legacy.selector.catalog()["records"]
    order_id=rng.choice((a["selector"]["order_id"],b["selector"]["order_id"])) if b else a["selector"]["order_id"]
    order_mutation=rng.random()<.2
    if order_mutation:order_id=rng.choice(registry)["order_id"]
    selected={"layout":layout,"order_id":order_id}
    candidate=old.previous.legacy.selector.decode(selected)
    return {"raw_id":raw_id,"method":method,"seed":seed,"generation":generation,"target_slot":slot,
        "selector":selected,"candidate_sha256":old.previous.legacy.selector.fingerprint(candidate),
        "parents":[a["raw_id"]]+([b["raw_id"]] if b else []),
        "selection":"complete_J_tournament_3" if complete else "uniform_previous_population_no_J",
        "crossover":bool(b),"crossover_alphas":alphas,"mutated_resources":mutations,
        "boundary_adjustments":adjustments,"repairs":len(adjustments),"overlap_repairs":0,"order_mutated":order_mutation,
        "operator_trace":{"selection_invoked":True,"eligible_objective_count":len(complete),
            "parent_pool":[p["raw_id"] for p in pool],"selection_trials":selection_trials,
            "crossover_invoked":bool(b),"crossover_skip_reason":None if b else "fewer_than_two_valid_objectives",
            "crossover_blended_resources":list(alphas),"mutation_invoked":True,"mutation_applied_resources":mutations,
            "mutation_changed_resources":[name for name in RESOURCES if before_mutation[name]!=layout[name]],
            "order_mutation_triggered":order_mutation,"elitism":False}}


class Protocol(previous.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None):
        super().__init__(method if method in ("base","rcp") else "base",extract)
        self.method=method
        self.VERSION=VERSION+"_"+method
    def schema(self,count):
        if self.method in ("base","rcp") and count!=6:raise ValueError("six_VLM_slots_required")
        return reduced.schema()  # Not used by algorithmic methods.
    def prompt(self,image_manifest,count,generation,prior=None):
        # Base/RCP initial requests must remain byte-identical to final3.
        if self.method not in ("base","rcp"):
            return "ALGORITHM_ONLY_NO_API: "+self.method
        return super().prompt(image_manifest,6,generation,prior)
    def feedback(self,rows,top_k):
        result=super().feedback(rows,top_k)
        result["schema"]=FEEDBACK_VERSION
        for item,row in zip(result["outcomes"],rows):
            value=self.extract(row) if self.extract else row
            if value.get("endpoint_generation") is not None:
                item["endpoint_generation"]=copy.deepcopy(value["endpoint_generation"])
        return result


def consume_algorithm_proposal(raw,definition=None):
    """One proposal -> one consumed slot, including every gate rejection. No loop."""
    if old.previous.legacy.selector.fingerprint(old.previous.legacy.selector.decode(raw["selector"]))!=raw["candidate_sha256"]:
        raise ValueError("algorithm_proposal_hash_mismatch")
    checked=gate(raw["selector"],definition)
    return {"proposal":copy.deepcopy(raw),"gate":checked,"slots_consumed":1,
        "physical_admitted":checked["admitted"],"resampled":False,"physics_executed":False,"M":None,"J":None}
