"""One RCP v4 batch: six slots, strict decoder and economic gates; no IK/physics."""
import argparse
import base64
import copy
import importlib.metadata
import json
import os
from pathlib import Path
import sys
import time
from urllib.parse import urlsplit
from unittest.mock import patch
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'scripts/case2')]
import rcp_v3_timeout180_v1 as source
from thesis.proposers import ur5e_rcp_card_v4 as rcp
from thesis.proposers import ur5e_constraint_card_v4_proposed as card
from thesis.experiments import case2_layout_sampling_v2 as sampling
from thesis.benchmarks.case2_domain import load_case2_domain_definition
base, api = source.base, source.api
VERSION = 'case2_RCP_v4_card_batch6_seed7_v1'
SOURCE = source.DEFAULT_ROOT
DEFAULT_ROOT = ROOT/'results/case2/vlm/ur5e_P3_P6_rcp_card_v4_batch6_seed7_20261023'


def hashes():
    result = source.code_hashes()
    for module in (sys.modules[__name__], rcp, card, sampling):
        p = Path(module.__file__).resolve()
        result[str(p)] = base.sha(p)
    return result


def make_payload():
    p = copy.deepcopy(api.read(SOURCE/'api/requests/B.json'))
    p['contents'][0]['text'] = rcp.replace_block(p['contents'][0]['text'])
    return p


def equivalence():
    """Numerical verification, never a replacement decision procedure."""
    definition = load_case2_domain_definition()
    samples = []
    raw_count = 0
    for index in range(1000):
        raw_count += 1
        _, c = sampling.propose(23, index, definition)
        if base.batch.single.strict.model.preflight(c, definition)['in_domain']:
            samples.append(c)
            if len(samples) == 16:
                break
    if len(samples) != 16:
        raise ValueError('offline_domain_sample_cap')
    records = []
    max_error = 0.
    for i, c in enumerate(samples):
        for task in base.reach.TASKS:
            matrix = base.reach.check_task(c, task)
            reduced = card.observe(c, task)
            error = abs(matrix['margin_mm']-reduced['margin_mm'])
            max_error = max(max_error, error)
            if error > 1e-8:
                raise ValueError('card_frame_equivalence_failed')
            records.append({'sample': i, 'task': task, 'candidate_sha256': matrix['candidate_sha256'],
                'matrix_margin_mm': matrix['margin_mm'], 'reduced_margin_mm': reduced['margin_mm'],
                'absolute_error_mm': error})
    boundaries = []
    for task in base.reach.TASKS:
        const = card.constants()[task]
        for edge in ('r_min_m', 'r_max_m'):
            for offset in (-1e-6,-1e-9,-1e-12,-1e-15,0.,1e-15,1e-12,1e-9,1e-6):
                for yaw in (-3.141592653589793,-1.2,0.,.73,3.141592653589793):
                    c = copy.deepcopy(samples[0])
                    c['layout']['UR5e_base'] = {'x':-.1,'y':0.,'yaw':yaw}
                    c['layout']['source_'+task] = {'x':-.1+const[edge]+offset,'y':0.,'yaw':-yaw}
                    matrix = base.reach.check_task(c, task)
                    reduced = card.observe(c, task)
                    error = abs(matrix['margin_mm']-reduced['margin_mm'])
                    if error > 1e-8:
                        raise ValueError('card_boundary_equivalence_failed')
                    max_error = max(max_error,error)
                    boundaries.append({'task':task,'edge':edge,'offset_m':offset,'base_yaw':yaw,
                        'matrix_decision':matrix['decision'],
                        'unguarded_interval_rejects':reduced['r_m'] < const['r_min_m'] or reduced['r_m'] > const['r_max_m'],
                        'matrix_margin_mm':matrix['margin_mm'],
                        'reduced_margin_mm':reduced['margin_mm'],'absolute_error_mm':error,
                        'scope':'base/source contained on table; other resources not relocated to force global validity'})
    return {'status':'algebraically_equivalent_for_current_planar_frames',
        'not_bitwise_or_rounded_threshold_equivalence':True,
        'authoritative_gate':'unchanged matrix preflight v2 including v1 roundoff guards',
        'proof':'rho2=r^2; z=h+0.1565-D1+D6; r^2>=D4^2 and r^2<=D4^2+(abs(A2)+abs(A3)+D5)^2-z^2',
        'fully_in_domain_samples':len(samples),'offline_raw_draws':raw_count,
        'sample_seed':23,'samples':records,'boundary_checks':boundaries,
        'maximum_absolute_margin_error_mm':max_error,
        'boundary_offsets_m':[-1e-6,-1e-9,-1e-12,-1e-15,0.,1e-15,1e-12,1e-9,1e-6],
        'unguarded_interval_matrix_decision_disagreements':sum(r['unguarded_interval_rejects'] != (r['matrix_decision']=='certified_unreachable') for r in boundaries),
        'IK_calls':0,'physical_entries':0,'experimental_slots_created_by_checks':0}


def prepare(root, *, technical=False):
    root = Path(root).resolve()
    if root.exists() or SOURCE == root or SOURCE in root.parents:
        raise ValueError('fresh_root_required')
    source.verify(SOURCE)
    before = source.previous.inventory(SOURCE)
    p = make_payload()
    checks = equivalence()
    root.mkdir(parents=True)
    api.kwargs(p)
    (root/'api/requests').mkdir(parents=True)
    api.save(root/'api/requests/B.json',p)
    api.save(root/'api/redacted/B.json',api.redacted_payload(p))
    # A fresh manifest with truthful 180-second metadata, never reseal a file.
    transport = copy.deepcopy(api.unseal(SOURCE/'api/manifest.json'))
    transport.update(technical_fake_only=technical,timeout_ms=180000,
        request_hashes={'B':base.sha(root/'api/requests/B.json')},
        transport_version=VERSION,transport_driver_sha256=base.sha(__file__),
        provenance={'source_sha256':{str((SOURCE/'api/requests/B.json').relative_to(ROOT)):base.sha(SOURCE/'api/requests/B.json')}})
    api.seal(root/'api/manifest.json',transport)
    api.seal(root/'transport_policy.json', {'HTTP_timeout_ms':180000,'server_timeout_s':180,
        'SDK_attempts':1,'max_transport_requests':2,'retry_only_status':503,
        'retry_400':False,'uncertain_send_resend':False})
    (root/'prompt.txt').write_bytes(p['contents'][0]['text'].encode())
    (root/'card.txt').write_bytes(card.text().encode())
    api.seal(root/'offline_equivalence.json', checks)
    api.seal(root/'source_inventory.json', before)
    blob = next(x['inline_data'] for x in p['contents'] if 'inline_data' in x)
    manifest = {'version':VERSION,'technical_fake_only':technical,'RCP_version':rcp.VERSION,
        'proposal_slots':6,'logical_requests':1,'generation_seed':7,'planning_seed':7,
        'model':p['model'],'temperature':p['config']['temperature'],
        'PNG_sha256':api.digest(base64.b64decode(blob['data_base64'])),
        'schema_sha256':base.batch.sha(p['config']['responseSchema']),
        'request_sha256':base.sha(root/'api/requests/B.json'),
        'prompt_sha256':api.digest(p['contents'][0]['text'].encode()),
        'card_sha256':api.digest(card.text().encode()),'preflight':base.reach.contract(),
        'code_sha256':hashes(),'source_root':str(SOURCE),
        'source_manifest_sha256':base.sha(SOURCE/'manifest.json'),
        'scope':'single initial batch; no historical candidate import; domain and P3/P6 only; no IK, physics or refinement',
        'slot_accounting':'six reservations; invalid, missing, duplicate and terminal API error consume reservations; no repairs or substitutes',
        'budgets_reference_s':[120,600,1800],'physical_entries':0,'M':None,'A':None,'J':None,
        'artifact_sha256':{n:base.sha(root/n) for n in ('prompt.txt','card.txt','offline_equivalence.json','source_inventory.json','transport_policy.json','api/manifest.json')}}
    api.seal(root/'manifest.json', manifest)
    return verify(root)


def verify(root):
    root = Path(root).resolve()
    m = api.unseal(root/'manifest.json')
    if m['version'] != VERSION or m['code_sha256'] != hashes() or m['preflight'] != base.reach.contract():
        raise ValueError('v4_code_gate_integrity')
    if (m['proposal_slots'],m['logical_requests'],m['generation_seed'],m['planning_seed']) != (6,1,7,7):
        raise ValueError('v4_slot_seed_integrity')
    if source.previous.inventory(SOURCE) != api.unseal(root/'source_inventory.json'):
        raise ValueError('historical_root_changed')
    if base.sha(SOURCE/'manifest.json') != m['source_manifest_sha256']:
        raise ValueError('source_manifest_integrity')
    for name, digest in m['artifact_sha256'].items():
        if base.sha(root/name) != digest:
            raise ValueError('v4_artifact_integrity')
    if base.sha(root/'api/requests/B.json') != m['request_sha256'] or api.read(root/'api/requests/B.json') != make_payload():
        raise ValueError('v4_payload_integrity')
    p = api.read(root/'api/requests/B.json')
    if (root/'prompt.txt').read_bytes() != p['contents'][0]['text'].encode():
        raise ValueError('visible_prompt_integrity')
    with base.protocol.binding():
        api.verify(root/'api')
    if (root/'report.json').exists():
        report = api.unseal(root/'report.json')
        if report['API_result_sha256'] != base.sha(root/'api/B/result.json') or report['batch'] != api.unseal(root/'api/B/result.json')['batch_response']:
            raise ValueError('report_binding')
        for row in report['batch']['slots']:
            path = root/'slots'/f"{row['index']:03d}"/'result.json'
            if path.exists() and api.unseal(path) != slot_payload(root,row):
                raise ValueError('slot_binding')
    return m


def sdk_call(payload, *, secret, transport=None):
    from google import genai
    from google.genai import types
    calls = []
    def request_hook(request):
        if calls:
            raise RuntimeError('unexpected_internal_retry')
        raw = request.read()
        body = json.loads(raw)
        text = '\n'.join(p['text'] for c in body['contents'] for p in c['parts'] if 'text' in p)
        if text != payload['contents'][0]['text'] or not text.startswith(rcp.BEGIN):
            raise ValueError('wire_prompt_integrity')
        url = urlsplit(str(request.url))
        calls.append({'endpoint':{'method':request.method,'origin':url.scheme+'://'+url.netloc,'path':url.path},
            'wire_bytes':len(raw),'wire_sha256':api.digest(raw),'wire_json_sha256':api.digest(api.encoded(body)),
            'wire_redacted':api.redacted_payload(body),'HTTP_timeout_ms':180000,
            'X_Server_Timeout':request.headers.get('X-Server-Timeout'),
            'transport_timeout_s':request.extensions.get('timeout')})
        if request.headers.get('X-Server-Timeout') != '180' or any(v != 180 for v in request.extensions.get('timeout',{}).values()):
            calls[-1]['blocked_before_send'] = True
            raise ValueError('transport_timeout_integrity')
    def response_hook(response):
        raw = response.read()
        try:
            body = json.loads(raw)
        except (ValueError,UnicodeError):
            body = {'non_json_body':raw.decode(errors='replace')}
        row = calls[-1]
        row.update(status=response.status_code,body_raw_text_redacted=api.safe(raw.decode(errors='replace'),secret),
            body_sha256=api.digest(raw),body_redacted=api.safe(body,secret))
        row['body_raw_text_redacted_sha256'] = api.digest(row['body_raw_text_redacted'].encode())
        row['body_redacted_sha256'] = api.digest(api.encoded(row['body_redacted']))
        row['request_identifiers'] = {k:api.safe(response.headers[k],secret) for k in source.ab.RESPONSE_HEADERS if k in response.headers}
        if response.status_code >= 400:
            row['error_body'] = api.safe(body,secret)
        else:
            row['response_sha256'] = api.digest(raw)
            row['response_outputs'] = api.output_checks(body,payload['config']['responseSchema'],secret)
            candidates = body.get('candidates',[]) if isinstance(body,dict) else []
            text = ''.join(p.get('text','') for p in candidates[0].get('content',{}).get('parts',[]) if not p.get('thought')) if len(candidates)==1 else ''
            row['raw_response_text_redacted'] = api.safe(text,secret)
            row['batch_response'] = api.safe(api.protocol.consume(text),secret)
            row['usage'] = body.get('usageMetadata') if isinstance(body,dict) else None
    args = {'event_hooks':{'request':[request_hook],'response':[response_hook]}}
    if transport is not None:
        args['transport'] = transport
    started = time.perf_counter()
    error = None
    try:
        with genai.Client(api_key=secret,http_options=types.HttpOptions(timeout=180000,
                retry_options=types.HttpRetryOptions(attempts=1),client_args=args)) as client:
            client.models.generate_content(**api.kwargs(payload))
    except Exception as exc:
        error = type(exc).__name__
    result = calls[0] if calls else {'status':None}
    result.update(wall_s=time.perf_counter()-started,exception_type=error,
        transport_requests=len(calls),sdk_version=importlib.metadata.version('google-genai'))
    return api.safe(result,secret)


def slot_payload(root, row):
    result = source.previous.slot_payload(root,row)
    c = row.get('candidate')
    result['audit_P3_P6_margins'] = {task:base.reach.check_task(c,task) for task in base.reach.TASKS} if c else None
    result['margin_scope'] = 'observational matrix certificates for every decoded candidate, including out_of_domain; gate decisions remain in gate_results'
    return result


def run(root, *, technical=False, sender=None, after_send=None, after_slot=None):
    root = Path(root).resolve()
    verify(root)
    with patch.object(base,'verify',verify), patch.object(base,'VERSION',VERSION), patch.object(api,'sdk_call',sdk_call):
        report = base.run(root,technical=technical,sender=sender,after_send=after_send)
    if not (root/'report.json').exists():
        return report
    with api.lock(root/'api'):
        for row in report['batch']['slots']:
            source.previous.seal_once(root/'slots'/f"{row['index']:03d}"/'result.json',slot_payload(root,row))
            if after_slot:
                after_slot(row['index'])
    verify(root)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('prepare','verify','resume'))
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--execute',action='store_true')
    args = parser.parse_args()
    if args.mode == 'prepare':
        m = prepare(args.root)
        print(json.dumps({'integrity':'PASS','reserved':m['proposal_slots'],'consumed':0,'API_calls':0}))
    elif args.mode == 'verify':
        verify(args.root)
        print(json.dumps({'integrity':'PASS','API_calls':0}))
    else:
        if not args.execute:
            parser.error('explicit --execute required')
        value = run(args.root)
        print(json.dumps({k:v for k,v in value.items() if k not in ('batch','feedback_preview')},sort_keys=True))


if __name__ == '__main__':
    main()
