"""Opt-in compact provider representation; strict historical decoder remains authoritative."""
import copy
import hashlib
import json
import math
from thesis.experiments import case2_vlm_protocol_v2 as strict
from thesis.experiments import final2_generation as existing
VERSION="case2_reduced_selector_v1"
AXES=("x","y","yaw")


def resources():return tuple(strict.model.nominal()["layout"])


def schema():
    poses={name:{"type":"array","items":{"type":"number"}} for name in resources()}
    return {"type":"object","properties":{"layout":{"type":"object","properties":poses,"required":list(poses)},"order_id":{"type":"string"}},"required":["layout","order_id"]}


def decode(value):
    raw=strict.json_value(value)
    strict.v1.exact(raw,("layout","order_id"),"reduced_selector")
    strict.v1.exact(raw["layout"],resources(),"layout")
    selected={"layout":{},"order_id":raw["order_id"]}
    for name,pose in raw["layout"].items():
        if type(pose) is not list or len(pose)!=3:raise ValueError("pose_exactly_three_XYyaw:"+name)
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in pose):raise ValueError("finite_numeric_pose:"+name)
        selected["layout"][name]=dict(zip(AXES,pose))
    selected=strict.parse(selected)
    candidate=strict.decode(selected) # catalog, allocation, DAG, parking and inventory unchanged
    return selected,candidate


def consume(text):
    row={"raw_response_sha256":hashlib.sha256(text.encode()).hexdigest(),"slots_consumed":1,"repairs":0,"physics_executed":False,"M":None,"J":None}
    try:selected,candidate=decode(text)
    except (ValueError,TypeError,KeyError,OverflowError) as exc:
        row.update(category="invalid_proposal",local_decode="failed",error_type=type(exc).__name__)
        return row
    checked=existing.gate(selected) # identical economic geometry/reachability gates, no physics
    row.update(selector=selected,candidate=candidate,candidate_sha256=strict.fingerprint(candidate),local_decode="pass",gate=checked,category="preflight_admitted_no_physical" if checked["admitted"] else checked["category"])
    return row


def prompt(method,image_manifest):
    if method not in ("base","rcp"):raise ValueError("method")
    text=existing.Protocol(method).prompt(image_manifest,1,0,None)
    replacements={
      "Generate batch 0: return exactly 1 Case2 v2 selectors in the candidates array of the response schema. Each selector has exactly layout and order_id.":
      "Return exactly ONE Case2 selector with layout and order_id; no candidates wrapper. Each of the ten layout entries is the array [x,y,yaw], in this fixed order. The local decoder maps these values exactly into pose fields without repair.",
      "Return only the object with the candidates array; each entry contains layout and order_id.":
      "Return only the single selector object with layout and order_id; no batch wrapper, metadata or explanations."}
    for old,new in replacements.items():
        if old not in text:raise ValueError("historical_prompt_replacement_missing")
        text=text.replace(old,new)
    return text+"\n\nREDUCED_TRANSPORT_V1\nOne response consumes one slot, including malformed JSON, unknown order_id, wrong pose arity, invalid geometry or duplicate. Server enum/cardinality constraints are deliberately checked by the unchanged strict local decoder and gates. No candidate repair or replacement. This is a transport-only smoke, never physical feasibility."
