"""Paired comparison variant: the RCP block is the only provider-prompt delta.

Existing base/v1 RCP prompts and manifests remain untouched. Metadata version
lives outside the shared base JSON; removing this block returns exact base bytes.
"""
import json
from thesis.experiments import case2_vlm_prompt_v4 as legacy
from thesis.proposers.rcp_resources import build_profile
selector=legacy.selector
VERSION="case2_vlm_batch_refinement_rcp_block_v2"
PROMPT_VERSION="case2_prompt_v4_rcp_block_only_v2"
MARKER=legacy.MARKER
START="\n\nCASE2_RCP_BLOCK_JSON_BEGIN\n"
END="\nCASE2_RCP_BLOCK_JSON_END"
schema=legacy.schema
category=legacy.category
eligible=legacy.eligible
ranked=legacy.ranked
feedback=legacy.feedback
baseline=legacy.baseline

def block():
    return {"version":PROMPT_VERSION,"robot_capability_profile":build_profile(),
      "interpretation":"Use this profile as local-frame capability context, not a complete solution or proof of motion feasibility. The necessary preflight condition is identical for all methods. Timeout/search exhaustion remain inconclusive. No repair, replacement or resampling of returned candidates."}

def policy():
    value=legacy.policy()
    profile=build_profile()
    value.update(version=PROMPT_VERSION,rcp_version=profile["version"],rcp_sha256=profile["sha256"],
      provider_prompt_delta="exactly one delimited RCP block; all other bytes match base for identical feedback")
    return value

def strip_block(text):
    if text.count(START)!=1 or text.count(END)!=1:raise ValueError("rcp_block_cardinality")
    begin=text.index(START);end=text.index(END,begin)+len(END)
    if text.index(MARKER)<end:raise ValueError("rcp_block_position")
    return text[:begin]+text[end:]

def prompt(image_manifest,count,generation,previous=None):
    original=legacy.prompt(image_manifest,count,generation,previous)
    prefix,feedback=original.split(MARKER,1)
    return prefix+START+json.dumps(block(),sort_keys=True,separators=(",",":"))+END+MARKER+feedback
