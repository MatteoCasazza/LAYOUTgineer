"""One provider request, six explicit proposal slots; no physical evaluation."""
import copy
import hashlib
import json
from thesis.experiments import reduced_selector_v1 as single
VERSION="case2_reduced_batch_six_v1"
COUNT=6


def sha(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()


def schema():
    return {"type":"object","properties":{"candidates":{"type":"array","items":single.schema()}},"required":["candidates"]}


def slot(index,category,reason):
    return {"index":index,"category":category,"reason":reason,"slots_consumed":1,"repairs":0,"physics_executed":False,"M":None,"J":None,"duplicate_of":None}


def consume(text):
    result={"version":VERSION,"expected_slots":COUNT,"slots_closed":COUNT,"proposal_slots_consumed":COUNT,"model_entries_received":None,"extra_count":0,"extra_entries":[],"JSON_parsing":"failed","envelope":"not_checked","six_selectors":"not_checked","physics_executed":False,"repairs":0,"response_text_sha256":hashlib.sha256(text.encode()).hexdigest()}
    try:value=single.strict.json_value(text)
    except (ValueError,TypeError):
        result["slots"]=[slot(i,"invalid_proposal","invalid_batch_JSON") for i in range(COUNT)]
    else:
        result["JSON_parsing"]="pass"
        entries=value.get("candidates") if isinstance(value,dict) else None
        if isinstance(entries,list):
            result["model_entries_received"]=len(entries)
            result["extra_entries"]=copy.deepcopy(entries[COUNT:]);result["extra_count"]=max(0,len(entries)-COUNT)
        try:
            single.strict.v1.exact(value,("candidates",),"batch")
            if type(entries) is not list:raise ValueError("candidates_array")
        except (ValueError,TypeError):
            result["envelope"]="failed"
            result["slots"]=[slot(i,"invalid_proposal","invalid_batch_envelope") for i in range(COUNT)]
            result["unassigned_entries"]=copy.deepcopy(entries) if isinstance(entries,list) else []
        else:
            result["envelope"]="pass";result["six_selectors"]="pass" if len(entries)==COUNT else "failed"
            rows=[];seen={}
            for index in range(COUNT):
                if index>=len(entries):rows.append(slot(index,"invalid_proposal","missing_output_not_replaced"));continue
                entry=entries[index]
                try:row=single.consume(json.dumps(entry,sort_keys=True,separators=(",",":"),allow_nan=False))
                except Exception as exc:
                    row=slot(index,"local_check_infrastructure_error",type(exc).__name__)
                row.update(index=index,raw_entry=copy.deepcopy(entry),entry_sha256=sha(entry),duplicate_of=None)
                candidate_hash=row.get("candidate_sha256")
                if candidate_hash:
                    row["duplicate_of"]=seen.get(candidate_hash)
                    seen.setdefault(candidate_hash,index)
                rows.append(row)
            result["slots"]=rows
    result["invalid_slot_count"]=sum(r["category"]=="invalid_proposal" for r in result["slots"])
    result["local_infrastructure_error_count"]=sum(r["category"]=="local_check_infrastructure_error" for r in result["slots"])
    result["locally_decoded_count"]=sum(r.get("local_decode")=="pass" for r in result["slots"])
    result["preflight_admitted_count"]=sum(r["category"]=="preflight_admitted_no_physical" for r in result["slots"])
    result["duplicate_count"]=sum(r.get("duplicate_of") is not None for r in result["slots"])
    result["slot_categories"]={category:sum(r["category"]==category for r in result["slots"]) for category in sorted({r["category"] for r in result["slots"]})}
    result["batch_protocol_valid"]=(result["envelope"]=="pass" and result["six_selectors"]=="pass" and result["locally_decoded_count"]==COUNT)
    return result


def http_error(status):
    return {"version":VERSION,"expected_slots":COUNT,"slots_closed":COUNT,"proposal_slots_consumed":0,"model_entries_received":0,"JSON_parsing":"not_available","envelope":"not_checked","six_selectors":"not_checked","HTTP_status":status,"slots":[{**slot(i,"infrastructure_error","terminal_HTTP_or_transport_error"),"slots_consumed":0} for i in range(COUNT)],"physics_executed":False,"repairs":0}


def prompt(method,image_manifest):
    if method not in ("base","rcp"):raise ValueError("method")
    text=single.existing.Protocol(method).prompt(image_manifest,COUNT,0,None)
    marker="Each selector has exactly layout and order_id."
    if marker not in text:raise ValueError("historical_prompt_marker_missing")
    text=text.replace(marker,marker+" Each of the ten layout resource poses MUST be an array of exactly three finite numbers [x,y,yaw], WORLD metres and radians, never image pixels. Keep the named resource keys; choose order_id from the frozen catalog. Do not return the older named x/y/yaw pose objects.")
    return text+"\n\nREDUCED_BATCH_SIX_V1\nOne request must return exactly six selectors in candidates. The server schema omits enum/cardinality complexity; local checks remain strict. Six slots are reserved; malformed, invalid, missing or duplicate output is never repaired/replaced. Extra entries are archived/count separately, never evaluated. No physical evaluator in this technical smoke; no M/J or feasible claim."
