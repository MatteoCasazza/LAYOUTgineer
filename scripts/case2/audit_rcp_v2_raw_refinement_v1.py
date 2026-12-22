"""Offline raw/wire/decoder audit; proposal-only common refinement, no live entry point."""
import argparse
import base64
import copy
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import continue_rcp_v2_one_generation_v1 as prior
from thesis.proposers import refinement_distinct_v1 as proposed
api=prior.api
G1=ROOT/'results/case2/diagnostic/rcp_v2_g1_batch6_seed8_20261023'
VERSION='rcp_v2_g0_g1_raw_wire_offline_audit_v1'


def schema_semantics(value):
    if isinstance(value,dict):return {k:(v.lower() if k=='type' and isinstance(v,str) else schema_semantics(v)) for k,v in value.items() if k not in ('property_ordering','propertyOrdering')}
    if isinstance(value,list):return [schema_semantics(v) for v in value]
    return value


def serialize_offline(payload):
    """Actual SDK serializer against an in-process transport; no sockets or credentials."""
    import httpx
    captured=[]
    def fake(request):
        captured.append((request.content,json.loads(request.content)))
        return httpx.Response(200,json={'candidates':[]})
    receipt=api.sdk_call(payload,secret='OFFLINE_FAKE_ONLY',transport=httpx.MockTransport(fake))
    if len(captured)!=1 or receipt.get('transport_requests')!=1:raise ValueError('offline_serialization_failed')
    return captured[0]


def raw_audit(root):
    receipt=api.unseal(root/'api/B/result.json');payload=api.read(root/'api/requests/B.json');wire=receipt['wire_redacted']
    body_text=receipt['body_raw_text_redacted']
    if receipt['redaction_applied']:raise ValueError('original_body_not_reconstructible')
    if api.digest(body_text.encode())!=receipt['body_sha256'] or api.digest(body_text.encode())!=receipt['body_raw_text_redacted_sha256']:raise ValueError('raw_body_integrity')
    body=json.loads(body_text)
    if body!=receipt['body_redacted'] or api.digest(api.encoded(body))!=receipt['body_redacted_sha256']:raise ValueError('body_object_integrity')
    text=''.join(x.get('text','') for x in body['candidates'][0]['content']['parts'] if not x.get('thought'))
    if text!=receipt['response_outputs'][0]['text_redacted'] or api.digest(text.encode())!=receipt['batch_response']['response_text_sha256']:raise ValueError('response_text_integrity')
    values=prior.smoke.batch.single.strict.json_value(text)['candidates']
    if len(values)!=6:raise ValueError('six_raw_entries_required')
    rows=[]
    for i,raw in enumerate(values):
        entry=receipt['batch_response']['slots'][i]
        selector,candidate=prior.smoke.batch.single.decode(json.dumps(raw))
        h=prior.smoke.context.fingerprint(candidate)
        if raw!=entry['raw_entry'] or prior.smoke.batch.sha(raw)!=entry['entry_sha256']:raise ValueError('raw_entry_binding')
        if selector!=entry['selector'] or candidate!=entry['candidate'] or h!=entry['candidate_sha256']:raise ValueError('decoder_binding')
        path=(root/f'e{i}/candidates/0000.json')
        if path.exists() and api.read(path)!=candidate:raise ValueError('evaluated_candidate_mismatch')
        rows.append({'slot':i,'raw_entry':raw,'raw_entry_sha256':prior.smoke.batch.sha(raw),'selector':selector,
                     'candidate':candidate,'candidate_sha256':h,'order_id':raw['order_id']})
    transmitted=wire['contents'][0]['parts'][0]['text']
    if transmitted!=payload['contents'][0]['text']:raise ValueError('prompt_wire_mismatch')
    config=wire['generationConfig']
    if config['seed']!=payload['config']['seed'] or schema_semantics(config['responseSchema'])!=schema_semantics(payload['config']['responseSchema']):raise ValueError('wire_config_mismatch')
    image=next(x['inline_data'] for x in payload['contents'] if 'inline_data'in x);local_blob=base64.b64decode(image['data_base64'])
    wire_bytes,restored=serialize_offline(payload)
    if api.digest(wire_bytes)!=receipt['wire_sha256'] or api.digest(api.encoded(restored))!=receipt['wire_json_sha256']:raise ValueError('complete_wire_serialization_hash')
    if api.redacted_payload(restored)!=wire:raise ValueError('recorded_wire_reconstruction')
    wire_data=restored['contents'][0]['parts'][1]['inlineData']['data']
    blob=base64.b64decode(wire_data,altchars=b'-_',validate=True)
    omitted=wire['contents'][0]['parts'][1]['inlineData']['image_omitted']
    # Historical redaction decodes URL-safe SDK base64 with the standard alphabet.
    # Preserve that receipt; independently validate the actual PNG with the right alphabet.
    legacy_blob=base64.b64decode(wire_data)
    if omitted!={'bytes':len(legacy_blob),'sha256':api.digest(legacy_blob)}:raise ValueError('historical_wire_image_summary_binding')
    if blob!=local_blob:raise ValueError('actual_wire_PNG_changed')
    pixels_same=True # byte-for-byte PNG equality is stronger than pixel equality
    legacy_image_hash_correct=omitted['sha256']==api.digest(blob)
    return {'HTTP_status':receipt['status'],'SDK_version':receipt['sdk_version'],'endpoint':receipt['endpoint'],
        'model':payload['model'],'generation_seed':config['seed'],'temperature':config['temperature'],
        'receipt_sha256':prior.frozen.sha(root/'api/B/result.json'),'request_file_sha256':prior.frozen.sha(root/'api/requests/B.json'),
        'wire_sha256':receipt['wire_sha256'],'wire_json_sha256':receipt['wire_json_sha256'],'body_sha256':receipt['body_sha256'],
        'response_text_sha256':api.digest(text.encode()),'response_id_sha256':api.digest(str(body.get('responseId')).encode()),
        'PNG_sha256':api.digest(local_blob),'wire_PNG_sha256':api.digest(blob),'SDK_image_pixels_equal':pixels_same,'PNG_byte_exact':True,'legacy_image_omitted_hash_correct':legacy_image_hash_correct,'legacy_image_omitted':omitted,'offline_SDK_wire_byte_exact':True,'schema_local_sha256':prior.smoke.batch.sha(payload['config']['responseSchema']),
        'schema_wire_sha256':prior.smoke.batch.sha(config['responseSchema']),'prompt':transmitted,'rows':rows}


def audit():
    prior.verify(G1);prior.prior.verify(prior.CYCLES);prior.smoke.verify(prior.SMOKE)
    old,new=raw_audit(prior.SMOKE),raw_audit(G1)
    prompt=new['prompt'];suffix=prompt.split(prior.MARKER,1)[1];context,unused=json.JSONDecoder().raw_decode(suffix)
    feedback=api.unseal(G1/'feedback.json')
    if context['previous_generation']!=feedback or context['generation']!=1:raise ValueError('transmitted_feedback_incomplete')
    comparisons=[]
    for x in new['rows']:
        matches=[v['slot'] for v in old['rows'] if v['candidate_sha256']==x['candidate_sha256']]
        raw_matches=[v['slot'] for v in old['rows'] if v['raw_entry']==x['raw_entry']]
        if matches!=raw_matches:raise ValueError('decoder_only_duplicate_requires_investigation')
        i=x['slot'];g0=old['rows'][i]['raw_entry'];g1=x['raw_entry']
        comparisons.append({'g1_slot':i,'g0_exact_matches':matches,'raw_matches':raw_matches,
            'candidate_sha256':x['candidate_sha256'],'raw_entry_sha256':x['raw_entry_sha256'],
            'same_order_as_corresponding_g0':g0['order_id']==g1['order_id'],
            'changed_resources':{k:{'g0':g0['layout'][k],'g1':v} for k,v in g1['layout'].items() if v!=g0['layout'][k]}})
    if old['response_text_sha256']==new['response_text_sha256'] or old['body_sha256']==new['body_sha256']:raise ValueError('whole_response_reuse')
    offsets={name:prompt.index(name) for name in ('CASE2_RCP_BLOCK_JSON_BEGIN','REFINEMENT_CONTEXT_JSON','FINAL2_ACCOUNTING','REDUCED_BATCH_SIX_CAMPAIGN_V1')}
    return {'version':VERSION,'integrity':'PASS','g0':old,'g1':new,'comparisons':comparisons,'feedback':feedback,
      'prompt_chars':len(prompt),'section_character_offsets_zero_based':offsets,
      'feedback_complete_in_actual_wire':True,'decoder_created_duplicates':False,'whole_response_reused':False,
      'qualification':'Equality is proved at parsed raw-selector JSON level, not byte slices of individual selector formatting. Response hashes cover the complete returned text.',
      'observed_prompt_gap':'Exactly six selectors and a generic Refine rule are requested; six NEW mutually distinct proposals are not explicitly requested. The initial-only Start without supplied layout rule survives refinement.'}


def write(root):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_audit_root_required')
    sources={str(p.relative_to(ROOT)):prior.frozen.campaign.history.inventory(p) for p in (prior.SMOKE,prior.CYCLES,G1)}
    value=audit();root.mkdir(parents=True)
    api.seal(root/'source_inventories.json',sources)
    for name in ('g0','g1'):
        api.save(root/(name+'_raw_response.json'),{'response_text_sha256':value[name]['response_text_sha256'],'raw_selectors':[r['raw_entry'] for r in value[name]['rows']]})
        api.save(root/(name+'_decoded_candidates.json'),[{'slot':r['slot'],'candidate_sha256':r['candidate_sha256'],'candidate':r['candidate']} for r in value[name]['rows']])
    api.seal(root/'audit.json',value)
    api.save(root/'proposed_refinement_instruction.json',{'version':proposed.VERSION,'text':proposed.INSTRUCTION})
    (root/'proposed_refinement_instruction.txt').write_bytes(proposed.INSTRUCTION.encode())
    # Proposed patch on the audited request only, not a modified historical run.
    text=proposed.apply(value['g1']['prompt'])
    (root/'proposed_prompt_on_audited_g1.txt').write_bytes(text.encode())
    api.seal(root/'single_smoke_plan.json',{'status':'PROPOSED_ONLY_NOT_EXECUTABLE','method':'rcp','generation_seed':9,'planning_reference_seed':7,
        'logical_requests':1,'slots':6,'max_503_retries':1,'400_retries':0,'physical_evaluations':0,'IK_trials':0,'further_generations':0,
        'model':value['g1']['model'],'temperature':value['g1']['temperature'],'PNG_sha256':value['g1']['PNG_sha256'],'schema_sha256':value['g1']['schema_local_sha256'],
        'feedback':'Own six latest g1 outcomes, best=null, exact report reasons; duplicate_of also records g0 lineage. No cross-method feedback.',
        'prompt_change':proposed.VERSION,'generation_request':'Six new proposals distinct within batch and from supplied own prior selectors; novelty is observed, not a new validator gate.',
        'accounting':'All six reservations consumed, including duplicates/invalid/missing/API error; no repair or replacement.',
        'review':'HTTP/JSON, six selectors, raw and decoded hashes, distinctness and existing domain/reachability gates only. Stop after this single response; no physics or auto-refinement.',
        'not_an_execution_payload':'The saved proposed g1 text demonstrates the delta with frozen audited feedback; future g2 requires a separately frozen latest-g1 feedback and seed9 request before execution.'})
    after={name:prior.frozen.campaign.history.inventory(ROOT/name) for name in sources}
    if after!=sources:raise ValueError('historical_sources_changed_during_audit')
    return value


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);a=p.parse_args()
    v=write(a.root);print(json.dumps({'integrity':v['integrity'],'duplicates':[r['g1_slot'] for r in v['comparisons'] if r['g0_exact_matches']],'real_API_calls':0,'real_physics':0}))
