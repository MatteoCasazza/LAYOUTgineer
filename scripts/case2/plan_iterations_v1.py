"""OFFLINE ONLY: freeze final3 as pilot and estimate N. No resume/API/evaluator entry."""
import argparse
from collections import Counter
from datetime import datetime
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
import final_campaign_v3 as historical
import feedback_endpoint_v4 as endpoint_feedback
from thesis.experiments import iteration_protocol_v1 as model
read,sha,fingerprint=historical.read,historical.sha,historical.fingerprint
VERSION="case2_iteration_cost_audit_v1"
CASE1_FILES=tuple(ROOT/p for p in (
 "src/thesis/experiments/industrial_kitting_protocol.py","src/thesis/experiments/industrial_kitting_experiment.py",
 "src/thesis/optimization/registry.py","src/thesis/optimization/genetic_search.py","src/thesis/optimization/random_search.py",
 "src/thesis/benchmarks/industrial_kitting_search_space.py","src/thesis/benchmarks/industrial_kitting_sampling.py",
 "scripts/industrial_kitting/run_industrial_kitting_experiment.py"))


def shared_feedback(arm,rows,method):
    def extract(row):
        value=historical.extract_feedback(arm,row)
        return endpoint_feedback.enrich(arm,row,value,historical.engine)
    return model.Protocol(method,extract).feedback(rows,2)


def dimensions(n):
    if type(n) is not int or n<1:raise ValueError("positive_integer_N")
    counts={k:n*v for k,v in model.BATCHES.items()}
    return {"N":n,"iterations":{"random":"one independent extraction per iteration","ga":"one generation of ten","base":"one batch of six","rcp":"one batch of six"},
      "proposal_slots":counts,"proposal_slots_total":sum(counts.values()),
      "maximum_physical_entries":counts,"maximum_physical_wall_s":{k:v*1800 for k,v in counts.items()},
      "maximum_physical_wall_h_total":sum(counts.values())*.5,
      "logical_API_requests":{"random":0,"ga":0,"base":n,"rcp":n},
      "maximum_API_attempts_total":10*n,"maximum_API_backoff_s_total":450*n,
      "repairs_or_resampling":"No rejection resampling. Each raw Random/GA proposal is its slot, including invalids. Case1 explicit table-boundary mutation adjustments are recorded.",
      "no_finite_end_to_end_wall_or_USD_cap":"Physical caps exclude gates/export/API latency. No HTTP total deadline or priced token cap is frozen."}


def audit(root):
    root=Path(root).resolve();historical.verify(root)
    frozen={str(p.relative_to(root)):sha(p) for p in root.rglob("*") if p.is_file()}
    methods={};responses={};raw_hashes={}
    for method in model.METHODS:
        arm=root/method;paths=sorted(arm.glob("generation_*/proposal_*/summary.json"));rows=[]
        for p in paths:
            row=read(p);historical.engine.verify_seal(p.parent,row,arm);rows.append(row)
        for p in arm.rglob("progress.jsonl"):
            if (p.parent/"journal_pending.json").exists():raise ValueError("pending_historical_journal")
            _,_,last=historical.engine.Journal._prefix(None,p.read_bytes())
            if last!=read(p.parent/"status.json")["last_progress"]:raise ValueError("historical_journal_status")
        raw=[]
        for p in sorted((arm/"raw").glob("r*/raw.json")):
            value=historical.unsealed(p);gate=historical.unsealed(p.with_name("gate.json"));raw.append((value,gate))
        raw_hashes[method]=[v["candidate_sha256"] for v,g in raw]
        apis=[];tokens=Counter()
        for p in sorted(arm.glob("generation_*/api.json")):
            a=read(p);apis.append({"path":str(p.relative_to(root)),"sha256":sha(p),"wall_s":a["wall_s"],"outcome":a["outcome"],"attempts":(a.get("telemetry") or {}).get("total_attempts")})
            if a.get("response"):
                reply=p.parent/a["response"]
                usage=read(reply)["sdk_response"].get("usage_metadata") or {}
                for k in ("prompt_token_count","candidates_token_count","thoughts_token_count"):
                    tokens[k]+=usage.get(k) or 0
                responses[method]={"path":str(reply.relative_to(root)),"sha256":sha(reply)}
        wall=sum(r.get("evaluation_wall_s",0.) for r in rows)
        admitted=[v["raw_id"] for v,g in raw if g["admitted"]]
        methods[method]={"sealed_slots":len(rows),"categories":dict(Counter(r["category"] for r in rows)),
          "physical_entries":sum(bool(r.get("physics_executed")) for r in rows),"complete_cycles":sum(bool(r.get("complete")) for r in rows),
          "physical_evaluation_wall_s":wall,"physical_conditional_mean_s":wall/sum(bool(r.get("physics_executed")) for r in rows) if any(r.get("physics_executed") for r in rows) else None,
          "raw_draws":len(raw),"raw_gate_categories":dict(Counter(g["category"] for v,g in raw)),"admitted_raw_ids":admitted,
          "api":apis,"tokens":dict(tokens),"API_wall_s":sum(a["wall_s"] for a in apis),
          "initial_prompt_sha256":sha(arm/"initial_prompt.txt"),"manifest_sha256":sha(arm/"manifest.json")}
    if frozen!={str(p.relative_to(root)):sha(p) for p in root.rglob("*") if p.is_file()}:raise ValueError("historical_root_changed_during_audit")
    return {"schema":VERSION,"historical_root":str(root),"frozen_as":"pilot; no resume authorized",
       "freeze":{"files":frozen,"inventory_sha256":fingerprint(frozen)},"methods":methods,
       "random_GA_initial_raw_stream_identical":raw_hashes["random"]==raw_hashes["ga"],
       "raw_streams_not_independent_replicates":True,"response_provenance":responses,
       "case1_source_sha256":{str(p.relative_to(ROOT)):sha(p) for p in CASE1_FILES}}


def estimates(data,n):
    result=dimensions(n);m=data["methods"]
    q=m["random"]["physical_entries"]/m["random"]["raw_draws"]
    known=sum(i<n for i in m["random"]["admitted_raw_ids"]) if n<=m["random"]["raw_draws"] else None
    points={"random":known if known is not None else n*q,"ga":10*(n-1)*q,"base":n*m["base"]["physical_entries"],"rcp":n*m["rcp"]["physical_entries"]}
    counts=result["proposal_slots"]
    result["descriptive_physical_entry_proxy"]=points
    result["proxy_is_not_prediction"]={"random":"6 admitted of 96 stopped-after-six archived raw draws, not an unbiased acceptance study",
       "ga":"initial-only proxy; new Case1 offspring operator has no observed admission rate; true expected entries unknown",
       "base":"one initial batch only; future refinement changes distributions",
       "rcp":"one initial batch only; all stop at P1, not completed-cycle cost"}
    result["physical_entry_ranges"]={k:[0,v] for k,v in counts.items()}
    result["physical_entry_ranges"]["ga"]=[0,10*(n-1)]  # Initial ten archived draws all fail cheap gates.
    result["physical_entry_ranges"]["random"]=[known,known] if known is not None else [6,10] if n==100 else [0,n]
    result["known_Random_prefix_entries"]=sum(i<n for i in m["random"]["admitted_raw_ids"]) if n<=m["random"]["raw_draws"] else None
    result["observed_early_stop_wall_projection_s"]={k:points[k]*m[k]["physical_conditional_mean_s"]+n*m[k]["API_wall_s"] for k in model.METHODS}
    result["projection_excludes"]="Raw generation/gates, loads/export outside evaluation wall, future longer searches, changed refinement/GA distribution and retry latency. Not a campaign runtime forecast."
    result["observed_token_projection"]={k:{t:n*v for t,v in m[k]["tokens"].items()} for k in ("base","rcp")}
    inp=sum(m[k]["tokens"].get("prompt_token_count",0) for k in ("base","rcp"))*n
    out=sum(m[k]["tokens"].get("candidates_token_count",0)+m[k]["tokens"].get("thoughts_token_count",0) for k in ("base","rcp"))*n
    result["cost_USD_formula"]={"input_million_tokens":inp/1e6,"output_million_tokens":out/1e6,
       "formula":"input_million_tokens * account_input_USD_per_million + output_million_tokens * account_output_USD_per_million",
       "tariff_USD_per_million":None,"verified_monetary_cost":None,
       "unit_tariff_sensitivity_USD_at_1_input_1_output":(inp+out)/1e6,
       "limitations":"No verified account tariff/receipt cost. Unit tariff is mathematical sensitivity, not a Gemini price. First-generation token proxy omits added feedback/refinement and error-attempt billing."}
    return result


def prepare_report(output,root=ROOT/"results/case2/final3"):
    output=Path(output)
    if output.exists():raise ValueError("fresh_offline_audit_root_required")
    data=audit(root);output.mkdir(parents=True)
    historical.sealed(output/"final3_freeze.json",data)
    values=[estimates(data,n) for n in (5,10,20,100)]
    draft={"schema":model.VERSION,"status":"draft_no_final_N_no_execution","final_N":None,"target_N_under_discussion":100,
      "sizes_per_iteration":model.BATCHES,"GA":model.GA,"same_candidate_budgets_s":[120,600,1800],"planning_seed":7,
      "same_domain_evaluator_objective":True,"feedback_version":endpoint_feedback.VERSION,
      "initial_prompt_sha256":{k:data["methods"][k]["initial_prompt_sha256"] for k in ("base","rcp")},
      "image_model_temperature_catalog_decoder":"inherited exactly from frozen final3 manifests",
      "frozen_input_values":{k:{name:read(Path(root)/k/"manifest.json")[name] for name in ("model_settings","image_sha256","catalog_sha256","response_schema_sha256","validator","planning_seed","objective")} for k in ("base","rcp")},
      "same_initial_prompts":True,"no_nominal_seed":True,"no_candidate_substitution":True,
      "all_invalid_duplicates_API_errors_timeout_consume_slots":True,
      "Random":"N independent extractions; no generations or rejection resampling",
      "GA_population":"initial ten + N-1 replacement generations of ten; complete-only J tournament3, uniform preceding population when no J, no elitism",
      "cost_rows":values,"freeze_sha256":sha(output/"final3_freeze.json"),
      "pilot_proposal":{"status":"not_preregistered_not_executable","N":2,"proposal_slots":dimensions(2)["proposal_slots"],
         "purpose":"measure initial and first offspring/refinement costs before fixing final N",
         "maximum_physical_wall_h":23,"logical_API_requests":4,"maximum_API_attempts":20,
         "review_after_first_iteration":True,"physical_spend_guard_proposed_s":7200,
         "guard_semantics":"At most four candidate allocations of 1800 s in this measurement tranche; stop at task/candidate boundary before allocating beyond 7200. Unevaluated bound proposals remain pending, never misclassified as timeout or replaced. Review partial pilot before authorizing further execution. API latency/export excluded from physical cap.",
         "separate_root_proposed":"results/case2/iteration_cost_pilot_v1","no_final_campaign_created":True}}
    historical.sealed(output/"protocol_draft.json",draft)
    for method in ("base","rcp"):
        arm=Path(root)/method
        rows=[read(p) for p in sorted(arm.glob("generation_000/proposal_*/summary.json"))]
        historical.sealed(output/(method+"_feedback_v4_preview.json"),shared_feedback(arm,rows,method))
    return draft


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode",choices=("audit-plan",))
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();result=prepare_report(a.output)
    print(json.dumps({"status":result["status"],"final_N":None,"output":str(a.output)}))


if __name__=="__main__":main()
