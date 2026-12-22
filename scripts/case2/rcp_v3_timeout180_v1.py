"""Timeout-only diagnostic of the identical RCP v3 batch; no IK or physics."""
import argparse
import copy
import importlib.metadata
import json
import os
from pathlib import Path
import sys
import time
from urllib.parse import urlsplit
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import retry_ur5e_rcp_v3_batch_v1 as previous
import diagnose_api_availability_AB_v1 as ab
base=previous.base
api=previous.api
VERSION='case2_RCP_v3_same_body_timeout180_v1'
OLD_TIMEOUT_MS=60000
NEW_TIMEOUT_MS=180000
FAILED=(previous.FAILED,previous.DEFAULT_ROOT)
AB=ab.DEFAULT_ROOT
DEFAULT_ROOT=ROOT/'results/case2/diagnostic/ur5e_P3_P6_rcp_batch6_seed7_timeout180_v1_20261023'
COPIED=previous.COPIED


def code_hashes():
    import google.genai._api_client as sdk
    hashes=base.code_hashes()
    for p in (Path(__file__).resolve(),Path(previous.__file__).resolve(),Path(ab.__file__).resolve(),Path(sdk.__file__).resolve()):
        hashes[str(p)]=base.sha(p)
    return hashes


def source_audit():
    ab.verify(AB);previous.verify(FAILED[1])
    controls={}
    for step in ('A','B'):
        path=AB/step/'receipt.json';row=api.unseal(path)
        if row.get('HTTP_status')!=200 or row.get('success') is not True or not row.get('visible_response_text','').strip() or row.get('transport_requests')!=1:
            raise ValueError('successful_A_B_required')
        controls[step]={'HTTP_status':200,'wall_s':row['wall_s'],'response':row['visible_response_text'],
            'receipt_sha256':base.sha(path),'model':api.read(AB/'requests'/(step+'.json'))['model'],'server_timeout_s':row.get('X_Server_Timeout')}
    if api.unseal(AB/'B/receipt.json')['source_A_receipt_sha256']!=controls['A']['receipt_sha256']:
        raise ValueError('A_B_receipt_link_integrity')
    rows=[];wires=set()
    for root,statuses in zip(FAILED,([503,503],[504])):
        base.verify(root)
        receipts=[api.unseal(p) for p in sorted((root/'api/B').glob('attempt_*_receipt.json'))]
        if [r.get('status') for r in receipts]!=statuses:
            raise ValueError('historical_failure_sequence_changed')
        report=api.unseal(root/'report.json')
        if (report['proposal_reservations_consumed'],report['model_proposal_slots_consumed'],report['physical_entries'])!=(6,0,0):
            raise ValueError('historical_accounting_changed')
        wires.update(r['wire_sha256'] for r in receipts)
        rows.append({'root':str(root.relative_to(ROOT)),'HTTP_statuses':statuses,
            'manifest_sha256':base.sha(root/'manifest.json'),'report_sha256':base.sha(root/'report.json'),
            'API_result_sha256':base.sha(root/'api/B/result.json'),'reservations_closed':6,'model_selectors':0})
    if len(wires)!=1:
        raise ValueError('historical_body_not_identical')
    if (FAILED[0]/'api/requests/B.json').read_bytes()!=(FAILED[1]/'api/requests/B.json').read_bytes():
        raise ValueError('source_payloads_differ')
    return {'version':VERSION,'A_B':controls,'failed_batches':rows,'wire_sha256':next(iter(wires)),
        'historical_closed_reservations':12,'historical_selectors':0,
        'interpretation':'A/B show minimal text and tiny-image calls succeeded; no proof that the full batch will fit a longer deadline.'}


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists() or any(p==root or p in root.parents for p in (*FAILED,AB)):
        raise ValueError('fresh_separate_root_required')
    audit=source_audit();source=FAILED[0];old=api.unseal(source/'manifest.json')
    payload=api.read(source/'api/requests/B.json');api.kwargs(payload)
    root.mkdir(parents=True)
    for name in COPIED:(root/name).write_bytes((source/name).read_bytes())
    api.seal(root/'source_audit.json',audit)
    api.seal(root/'source_inventories.json',{str(p):previous.inventory(p) for p in (*FAILED,AB)})
    policy={'version':VERSION,'previous_http_timeout_ms':OLD_TIMEOUT_MS,'new_http_timeout_ms':NEW_TIMEOUT_MS,
        'previous_server_timeout_s':60,'new_server_timeout_s':180,'SDK_attempts':1,
        'logical_requests':1,'max_transport_attempts':2,'retry_only_status':503,'retry_400':False,
        'uncertain_send_resend':False,'payload_or_model_parameter_changes':[],
        'only_behavioral_change':'HTTP timeout and SDK-propagated X-Server-Timeout, 60 to 180 seconds'}
    api.seal(root/'transport_policy.json',policy)
    # Fresh transport bundle; no already-sealed file is edited. The old API
    # journal format is retained, its timeout metadata now truthfully says 180s.
    api.save(root/'api/requests/B.json',payload)
    if (root/'api/requests/B.json').read_bytes()!=(source/'api/requests/B.json').read_bytes():
        raise ValueError('request_not_byte_identical')
    api.save(root/'api/redacted/B.json',api.redacted_payload(payload))
    transport=copy.deepcopy(api.unseal(source/'api/manifest.json'))
    transport.update(timeout_ms=NEW_TIMEOUT_MS,technical_fake_only=technical,
        transport_version=VERSION,transport_driver_sha256=base.sha(__file__),
        provenance={'source_sha256':{str((p/name).relative_to(ROOT)):base.sha(p/name)
            for p in FAILED for name in ('manifest.json','report.json','api/B/result.json','api/requests/B.json')}})
    api.seal(root/'api/manifest.json',transport)
    m=copy.deepcopy(old)
    m.update(version=VERSION,technical_fake_only=technical,code_sha256=code_hashes(),
        source_wire_sha256=audit['wire_sha256'],transport_policy=policy,
        prior_closed_reservations=12,new_diagnostic_reservations=6,
        historical_reservations_reopened=False,request_body_changed=False)
    names=(*COPIED,'source_audit.json','source_inventories.json','transport_policy.json','api/manifest.json')
    m['artifact_sha256']={name:base.sha(root/name) for name in names}
    api.seal(root/'manifest.json',m)
    return verify(root)


def verify(root):
    root=Path(root).resolve();m=api.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['code_sha256']!=code_hashes() or m['preflight']!=base.reach.contract():
        raise ValueError('timeout_protocol_code_integrity')
    policy=api.unseal(root/'transport_policy.json')
    if policy!=m['transport_policy'] or (policy['previous_http_timeout_ms'],policy['new_http_timeout_ms'],
        policy['previous_server_timeout_s'],policy['new_server_timeout_s'],policy['SDK_attempts'],
        policy['logical_requests'],policy['max_transport_attempts'],policy['retry_only_status'],
        policy['retry_400'],policy['uncertain_send_resend'])!=(60000,180000,60,180,1,1,2,503,False,False):
        raise ValueError('timeout_policy_integrity')
    for name,digest in m['artifact_sha256'].items():
        if base.sha(root/name)!=digest:raise ValueError('timeout_artifact_integrity')
    for name,digest in m['source_sha256'].items():
        if base.sha(ROOT/name)!=digest:raise ValueError('historical_source_changed')
    for name,files in api.unseal(root/'source_inventories.json').items():
        if previous.inventory(Path(name))!=files:raise ValueError('historical_root_changed')
    for source in FAILED:
        for name in (*COPIED,'api/requests/B.json'):
            if (root/name).read_bytes()!=(source/name).read_bytes():raise ValueError('request_input_not_byte_identical')
    if base.sha(root/'api/requests/B.json')!=m['request_sha256']:
        raise ValueError('request_integrity')
    api.verify(root/'api')
    t=api.unseal(root/'api/manifest.json')
    if t['timeout_ms']!=NEW_TIMEOUT_MS or t.get('transport_driver_sha256')!=base.sha(__file__):
        raise ValueError('transport_timeout_integrity')
    if (root/'report.json').exists():
        report=api.unseal(root/'report.json');receipt=api.unseal(root/'api/B/result.json')
        if report['API_result_sha256']!=base.sha(root/'api/B/result.json') or report['batch']!=receipt['batch_response']:
            raise ValueError('report_receipt_binding')
        if report['feedback_preview']!=base.feedback_preview(report['batch']):raise ValueError('feedback_integrity')
        for row in report['batch']['slots']:
            path=root/'slots'/f"{row['index']:03d}"/'result.json'
            if path.exists() and api.unseal(path)!=previous.slot_payload(root,row):raise ValueError('slot_integrity')
    if (root/'timeout_accounting.json').exists() and api.unseal(root/'timeout_accounting.json')!=accounting(root):
        raise ValueError('timeout_accounting_integrity')
    return m


def sdk_call(payload,*,secret,expected_wire_sha256,transport=None):
    """Original batch SDK call, timeout=180s; unchanged request body enforced."""
    from google import genai
    from google.genai import types
    calls=[]
    def request_hook(request):
        if calls:raise RuntimeError('unexpected_internal_retry')
        raw=request.read();url=urlsplit(str(request.url));body=json.loads(raw)
        calls.append({'endpoint':{'method':request.method,'origin':url.scheme+'://'+url.netloc,'path':url.path},
            'wire_bytes':len(raw),'wire_sha256':api.digest(raw),'wire_json_sha256':api.digest(api.encoded(body)),
            'wire_redacted':api.redacted_payload(body),'previous_HTTP_timeout_ms':OLD_TIMEOUT_MS,
            'HTTP_timeout_ms':NEW_TIMEOUT_MS,'X_Server_Timeout':request.headers.get('X-Server-Timeout'),
            'transport_timeout_s':request.extensions.get('timeout')})
        if calls[-1]['wire_sha256']!=expected_wire_sha256:
            calls[-1]['blocked_before_send']=True
            raise ValueError('HTTP_body_differs_from_historical_request')
        if request.headers.get('X-Server-Timeout')!='180' or any(
            value!=180 for value in request.extensions.get('timeout',{}).values()):
            calls[-1]['blocked_before_send']=True
            raise ValueError('HTTP_server_timeout_not_180')
    def response_hook(response):
        raw=response.read()
        try:body=json.loads(raw)
        except (ValueError,UnicodeError):body={'non_json_body':raw.decode(errors='replace')}
        row=calls[-1];row.update(status=response.status_code,
            body_raw_text_redacted=api.safe(raw.decode(errors='replace'),secret),body_sha256=api.digest(raw),
            body_redacted=api.safe(body,secret))
        row['body_raw_text_redacted_sha256']=api.digest(row['body_raw_text_redacted'].encode())
        row['body_redacted_sha256']=api.digest(api.encoded(row['body_redacted']))
        row['request_identifiers']={key:api.safe(response.headers[key],secret)
            for key in ab.RESPONSE_HEADERS if key in response.headers}
        if response.status_code>=400:row['error_body']=api.safe(body,secret)
        else:
            row['response_sha256']=api.digest(raw)
            row['response_outputs']=api.output_checks(body,payload['config']['responseSchema'],secret)
            candidates=body.get('candidates',[]) if isinstance(body,dict) else []
            text=''.join(p.get('text','') for p in candidates[0].get('content',{}).get('parts',[]) if not p.get('thought')) if len(candidates)==1 else ''
            row['batch_response']=api.safe(api.protocol.consume(text),secret)
            row['usage']=body.get('usageMetadata') if isinstance(body,dict) else None
            row['finish_reasons']=[c.get('finishReason') for c in candidates]
    args={'event_hooks':{'request':[request_hook],'response':[response_hook]}}
    if transport is not None:args['transport']=transport
    started=time.perf_counter();error=None
    try:
        with genai.Client(api_key=secret,http_options=types.HttpOptions(timeout=NEW_TIMEOUT_MS,
            retry_options=types.HttpRetryOptions(attempts=1),client_args=args)) as client:
            client.models.generate_content(**api.kwargs(payload))
    except Exception as exc:error=type(exc).__name__
    result=calls[0] if calls else {'status':None}
    result.update(wall_s=time.perf_counter()-started,exception_type=error,
        transport_requests=len(calls),sdk_version=importlib.metadata.version('google-genai'))
    return api.safe(result,secret)


def accounting(root):
    root=Path(root);report=api.unseal(root/'report.json') if (root/'report.json').exists() else None
    return {'version':VERSION,'previous_HTTP_timeout_ms':60000,'HTTP_timeout_ms':180000,
        'previous_server_timeout_s':60,'server_timeout_s':180,
        'historical_closed_reservations':12,'historical_selectors':0,'historical_API_attempts':3,
        'new_logical_requests_started':int((root/'api/B/intent.json').exists()),
        'new_transport_attempts':len(list((root/'api/B').glob('attempt_*_intent.json'))),
        'new_transport_receipts':len(list((root/'api/B').glob('attempt_*_receipt.json'))),
        'new_closed_reservations':report['proposal_reservations_consumed'] if report else 0,
        'new_selectors_received':report['batch'].get('model_entries_received') if report else None,
        'cumulative_closed_reservations':12+(report['proposal_reservations_consumed'] if report else 0),
        'slots_published':len(list((root/'slots').glob('*/result.json'))),'IK_calls':0,'physical_entries':0}


def run(root,*,technical=False,sender=None,after_send=None,after_slot=None):
    root=Path(root).resolve();m=verify(root)
    # Existing durable API journal, bounded 503 retry, strict decoder and gates.
    with patch.object(base,'verify',verify),patch.object(api,'sdk_call',lambda payload,secret: sdk_call(payload,secret=secret,expected_wire_sha256=m['source_wire_sha256'])):
        result=base.run(root,technical=technical,sender=sender,after_send=after_send)
    if not (root/'report.json').exists():return result
    with api.lock(root/'api'):
        for row in result['batch']['slots']:
            previous.seal_once(root/'slots'/f"{row['index']:03d}"/'result.json',previous.slot_payload(root,row))
            if after_slot:after_slot(row['index'])
        previous.seal_once(root/'timeout_accounting.json',accounting(root))
    verify(root)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('mode',choices=('prepare','verify','resume'))
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT);parser.add_argument('--execute',action='store_true');args=parser.parse_args()
    if args.mode=='prepare':prepare(args.root);print(json.dumps({'prepared':True,'timeout_s':180,'real_API_calls':0,'closed_new_reservations':0}))
    elif args.mode=='verify':verify(args.root);print(json.dumps({'integrity':'PASS','accounting':accounting(args.root)}))
    else:
        if not args.execute:parser.error('explicit --execute required')
        result=run(args.root);print(json.dumps({'state':result['state'],'HTTP_status':result.get('HTTP_status'),'accounting':accounting(args.root)}))


if __name__=='__main__':main()
