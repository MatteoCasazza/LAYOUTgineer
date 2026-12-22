"""Opt-in common Base/RCP refinement wording; no decoder or validator changes."""
import copy
import json
VERSION='refinement_distinct_observed_v1'
MARKER='\n\nREFINEMENT_CONTEXT_JSON\n'
START='\n\nREFINEMENT_DISTINCT_OBSERVED_V1\n'
INITIAL_RULE='Start without any supplied layout or feasible parent. Baseline identifies the reference only.'
REFINEMENT_RULE='This is refinement: use your own supplied prior outcomes as diagnostic evidence, not as solutions to copy. best remains null until a verified complete cycle exists.'
INSTRUCTION='''Return exactly SIX NEW proposals, mutually distinct and different from every prior selector supplied in your own feedback. A proposal is the decoded ten-resource XY/yaw layout together with its allowed order_id; reformatting JSON or reordering resource keys does not make it new.
Use the observed failure task, waypoint and exact reason below when refining. A colliding branch is not proof that an entire layout is impossible; timeout and exhausted search remain inconclusive. Missing evidence is unknown, not zero. best=null supplies no feasible parent.
All positions and yaws remain free within the declared domain. No prescribed displacement, minimum distance from the nominal baseline or other candidate, automatic relocation, repair or new feasibility gate is introduced. Allocation, seriality and parking remain fixed by the existing contract.
Novelty is a generation request, not an added validator rule: any invalid, repeated, missing or inconclusive proposal still consumes its slot without replacement. Return only the existing six-selector JSON schema, without explanatory fields.'''


def failure_card(feedback):
    rows=feedback.get('outcomes')
    if not isinstance(rows,list) or len(rows)!=6:raise ValueError('six_own_outcomes_required')
    cards=[]
    for row in rows:
        stop=row.get('first_stop') or {};passive=row.get('passive_robot_boundary_state') or {}
        witness=row.get('first_measured_collision')
        cards.append({'slot_id':row.get('slot_id'),'category':row.get('category'),
            'task':stop.get('task'),'waypoint':stop.get('waypoint') or stop.get('phase'),
            'reason':stop.get('reason'),'duplicate_of':row.get('duplicate_of'),
            'domain_failures':(row.get('domain') or {}).get('failure_details'),
            'first_measured_collision':witness,
            'passive_state_scope':passive.get('scope'),'passive_robot':passive.get('robot'),
            'passive_stage':(passive.get('state') or {}).get('stage'),
            'missing_data':row.get('missing_data'),
            'interpretation':row.get('interpretation')})
    return {'version':VERSION,'best':feedback.get('best'),'observed_stops':cards,
            'full_evidence':'The complete own-method feedback remains in REFINEMENT_CONTEXT_JSON.previous_generation unchanged.'}


def apply(prompt):
    if START in prompt:raise ValueError('already_versioned')
    if prompt.count(MARKER)!=1:raise ValueError('feedback_marker_cardinality')
    prefix,suffix=prompt.split(MARKER)
    context,end=json.JSONDecoder().raw_decode(suffix)
    if not isinstance(context.get('generation'),int) or context['generation']<1:raise ValueError('refinement_only')
    feedback=context.get('previous_generation')
    if not isinstance(feedback,dict):raise ValueError('own_feedback_required')
    card=failure_card(feedback)
    context=copy.deepcopy(context)
    context['rules']=[REFINEMENT_RULE if r==INITIAL_RULE else r for r in context.get('rules',[])]
    context['refinement_instruction_version']=VERSION
    # Before large geometry/RCP sections; the complete feedback stays in place.
    sentence_end=prefix.find('. ')
    if sentence_end<0:raise ValueError('generation_instruction_missing')
    insertion=START+INSTRUCTION+'\n\nOBSERVED_FAILURES_COMPACT_JSON\n'+json.dumps(card,sort_keys=True,separators=(',',':'))+'\n\n'
    return prefix[:sentence_end+1]+insertion+prefix[sentence_end+2:]+MARKER+json.dumps(context,sort_keys=True,separators=(',',':'))+suffix[end:]
