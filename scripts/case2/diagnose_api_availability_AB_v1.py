"""Isolated diagnostic A(text)/B(text+tiny PNG), one send each, no retry.

No experiment slots, selectors, evaluator, IK, simulation or optimizer imports.
Preparation and audit are offline. Each real test needs its own --execute command.
"""
import argparse
import base64
import copy
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time
from urllib.parse import urlsplit
import zlib
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/case2'))
import diagnose_final2_A_only_v1 as store
VERSION='case2_API_availability_AB_no_retry_v1'
DEFAULT_ROOT=ROOT/'results/case2/diagnostic/api_availability_AB_seed7_20261023'
ORIGINAL=ROOT/'results/case2/vlm/ur5e_P3_P6_rcp_batch6_seed7_20261023'
RETRY=ROOT/'results/case2/diagnostic/ur5e_P3_P6_rcp_batch6_seed7_retry1_20261023'
SOURCE=ORIGINAL/'api/requests/B.json'
TIMEOUT_MS=60000
TEXT='Reply with exactly OK.'
RESPONSE_HEADERS=('x-request-id','x-goog-request-id','x-google-request-id',
    'x-guploader-uploadid','x-cloud-trace-context','traceparent','server-timing','retry-after','date')


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def tiny_png():
    """Deterministic 32x32 RGB red/blue squares, not a simulation image."""
    def chunk(kind,data):
        return struct.pack('!I',len(data))+kind+data+struct.pack('!I',zlib.crc32(kind+data)&0xffffffff)
    rows=b''.join(b'\0'+b''.join(bytes((255,0,0) if x<16 else (0,0,255)) for x in range(32)) for y in range(32))
    return b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!2I5B',32,32,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(rows,9))+chunk(b'IEND',b'')


def audit():
    """Read sealed real transport receipts in diagnostic/vlm trees only."""
    command=['rg','--files','--no-messages',str(ROOT/'results/case2/diagnostic'),
        str(ROOT/'results/case2/vlm'),'-g','attempt_*_receipt.json']
    files=subprocess.run(command,capture_output=True,text=True,check=False).stdout.splitlines()
    rows=[];pins={}
    for name in sorted(files):
        path=Path(name)
        try:raw=store.read(path)
        except (ValueError,OSError):continue
        d=raw.get('payload',raw)
        if not d.get('endpoint') or not d.get('sdk_version') or d.get('status') not in (503,504):continue
        d=store.unseal(path)
        if d.get('body_redacted') is not None and store.digest(store.encoded(d['body_redacted']))!=d['body_redacted_sha256']:
            raise ValueError('historical_body_integrity')
        error=(d.get('error_body') or {}).get('error',{})
        relative=path.relative_to(ROOT).as_posix();pins[relative]=sha(path)
        wire=d.get('wire_redacted') or {}
        def has_key(value,names):
            if isinstance(value,dict):return any(k in names or has_key(v,names) for k,v in value.items())
            return isinstance(value,list) and any(has_key(v,names) for v in value)
        shape={'wire_bytes':d.get('wire_bytes'),
            'image':has_key(wire,{'inlineData','inline_data','image_omitted'}),
            'schema':has_key(wire,{'responseSchema','response_schema'}),
            'request_text_characters':sum(len(p.get('text','')) for c in wire.get('contents',[]) for p in c.get('parts',[]))}
        rows.append({'path':relative,'status':d['status'],'wall_s':d.get('wall_s'),
            'provider_error_code':error.get('status'),'provider_message_redacted':store.safe(error.get('message')),
            'exception_type':d.get('exception_type'),'SDK':d.get('sdk_version'),
            'endpoint':d['endpoint'],'request_sha256':d.get('request_sha256'),
            'wire_sha256':d.get('wire_sha256'),'request_shape':shape,'request_ids':'not recorded in historical headers'})
    client_path=ROOT/'scripts/case2/diagnose_reduced_batch_six_v1.py'
    pins[client_path.relative_to(ROOT).as_posix()]=sha(client_path)
    official=[]
    for root in (ORIGINAL,RETRY):
        for name in ('manifest.json','report.json','api/B/result.json','api/manifest.json','api/requests/B.json'):
            path=root/name;pins[path.relative_to(ROOT).as_posix()]=sha(path)
        m=store.unseal(root/'manifest.json');report=store.unseal(root/'report.json')
        if (report['proposal_reservations_consumed'],report['model_proposal_slots_consumed'],report['physical_entries'])!=(6,0,0):
            raise ValueError('historical_closed_reservations_integrity')
        official.append({'root':root.relative_to(ROOT).as_posix(),'model':m['model'],
            'HTTP_status':report['HTTP_status'],'API_attempts':report['API_attempts'],
            'reservations_closed':6,'model_outputs':0,'physical_entries':0})
    import google.genai._api_client as sdk
    sdk_path=Path(sdk.__file__)
    return {'version':VERSION,'receipts':rows,'source_sha256':pins,'official_runs':official,
        'official_reservations_closed':12,'official_selectors_received':0,
        'client_configuration':{'SDK_version':importlib.metadata.version('google-genai'),
            'SDK_module_sha256':sha(sdk_path),'SDK_module':str(sdk_path),
            'official_timeout_ms':60000,'official_client_source':client_path.relative_to(ROOT).as_posix(),'SDK_attempts':1,'official_outer_retry':'503 once only',
            'SDK_timeout_behavior':'HttpOptions.timeout /1000 used for HTTP timeout and ceil(seconds) propagated as X-Server-Timeout',
            'historical_header_limit':'Original captures omit headers: actual historical request IDs/header values are unavailable.'},
        'interpretation':'503 body explicitly reports high demand. 504 is a received server deadline response, not a locally measured ReadTimeout. The 60s propagated deadline is compatible with it; logs do not isolate image/context/service latency as the cause.'}


def sdk_pins():
    import google.genai._api_client as sdk
    return {'version':importlib.metadata.version('google-genai'),'module_sha256':sha(sdk.__file__)}


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists():raise ValueError('fresh_root_required')
    history=audit();source=store.read(SOURCE)
    settings={k:source['config'][k] for k in ('temperature','seed')}
    A={'model':source['model'],'contents':[{'text':TEXT}],'config':settings}
    B=copy.deepcopy(A);B['contents'].append({'inline_data':{'mime_type':'image/png',
        'data_base64':base64.b64encode(tiny_png()).decode()}})
    root.mkdir(parents=True)
    store.seal(root/'historical_audit.json',history)
    (root/'tiny_32x32.png').write_bytes(tiny_png())
    for label,payload in (('A',A),('B',B)):
        store.save(root/'requests'/(label+'.json'),payload)
    m={'version':VERSION,'technical_fake_only':technical,'model':source['model'],
        'generation_parameters':settings,'api_version':'v1beta','timeout_ms':TIMEOUT_MS,
        'SDK_attempts':1,'application_retries':0,'maximum_requests_per_test':1,
        'steps':['A','B'],'B_requires':'A HTTP 200, no transport exception and nonempty visible response text',
        'automatic_B':False,'no_experimental_slots':True,'sdk':sdk_pins(),
        'code_sha256':{str(Path(__file__).resolve()):sha(__file__),str(Path(store.__file__).resolve()):sha(store.__file__)},
        'input_sha256':{str(p.relative_to(root)):sha(p) for p in (root/'historical_audit.json',root/'tiny_32x32.png',root/'requests/A.json',root/'requests/B.json')},
        'scope':'only minimal connectivity/generation with and without a tiny synthetic image; not the official prompt/schema/scene, not a physical or feasibility experiment',
        'ambiguous_send':'intent without receipt never resent; stop and preserve uncertainty'}
    store.seal(root/'manifest.json',m)
    return verify(root)


def verify(root):
    root=Path(root).resolve();m=store.unseal(root/'manifest.json')
    if m['version']!=VERSION or m['sdk']!=sdk_pins() or m['timeout_ms']!=TIMEOUT_MS or m['SDK_attempts']!=1 or m['application_retries']!=0:
        raise ValueError('diagnostic_contract_integrity')
    for path,digest in m['code_sha256'].items():
        if sha(path)!=digest:raise ValueError('diagnostic_code_changed')
    for path,digest in m['input_sha256'].items():
        if sha(root/path)!=digest:raise ValueError('diagnostic_input_integrity')
    for path,digest in store.unseal(root/'historical_audit.json')['source_sha256'].items():
        if sha(ROOT/path)!=digest:raise ValueError('historical_artifact_changed')
    for step in ('A','B'):
        intent=root/step/'intent.json';receipt=root/step/'receipt.json'
        expected={'test':step,'request_sha256':sha(root/'requests'/(step+'.json')),'maximum_requests':1}
        if intent.exists() and store.unseal(intent)!=expected:raise ValueError('intent_integrity')
        if receipt.exists():
            value=store.unseal(receipt)
            if not intent.exists() or value['basis']!=expected:raise ValueError('receipt_binding')
    return m


def sdk_call(payload,*,secret,transport=None):
    """Same SDK/endpoint/timeout; save only allowlisted headers, never auth."""
    from google import genai
    from google.genai import types
    import httpx
    calls=[]
    def request_hook(request):
        if calls:raise RuntimeError('second_transport_request_forbidden')
        raw=request.read();url=urlsplit(str(request.url))
        calls.append({'endpoint':{'method':request.method,'origin':url.scheme+'://'+url.netloc,'path':url.path},
            'wire_sha256':store.digest(raw),'wire_bytes':len(raw),
            'X_Server_Timeout':request.headers.get('X-Server-Timeout'),
            'transport_timeout_s':request.extensions.get('timeout')})
    def response_hook(response):
        raw=response.read()
        try:body=json.loads(raw)
        except (ValueError,UnicodeError):body={'non_json_body':raw.decode(errors='replace')}
        calls[-1].update(HTTP_status=response.status_code,response_bytes=len(raw),
            response_sha256=store.digest(raw),body_redacted=store.safe(body,secret),
            body_text_redacted=store.safe(raw.decode(errors='replace'),secret),
            request_identifiers={k:store.safe(response.headers[k],secret) for k in RESPONSE_HEADERS if k in response.headers})
    args={'event_hooks':{'request':[request_hook],'response':[response_hook]},'follow_redirects':False}
    if transport is not None:args['transport']=transport
    parts=[]
    for part in payload['contents']:
        if 'text' in part:parts.append(part['text'])
        else:
            blob=part['inline_data'];parts.append(types.Part.from_bytes(data=base64.b64decode(blob['data_base64'],validate=True),mime_type=blob['mime_type']))
    started=time.perf_counter();error=None;kind=None
    try:
        with genai.Client(api_key=secret,http_options=types.HttpOptions(api_version='v1beta',timeout=TIMEOUT_MS,
            retry_options=types.HttpRetryOptions(attempts=1),client_args=args)) as client:
            client.models.generate_content(model=payload['model'],contents=parts,config=types.GenerateContentConfig(**payload['config']))
    except Exception as exc:
        error=type(exc).__name__
        kind='client_timeout' if isinstance(exc,httpx.TimeoutException) else 'transport_error' if isinstance(exc,httpx.TransportError) else 'SDK_error'
    row=calls[0] if calls else {'HTTP_status':None}
    row.setdefault('HTTP_status',None)
    texts=[]
    for c in (row.get('body_redacted') or {}).get('candidates',[]):
        texts.extend(p.get('text','') for p in c.get('content',{}).get('parts',[]) if not p.get('thought'))
    row.update(wall_s=time.perf_counter()-started,exception_type=error,
        error_kind='HTTP_error' if (row['HTTP_status'] or 0)>=400 else kind,
        transport_requests=len(calls),visible_response_text=''.join(texts),
        success=row['HTTP_status']==200 and error is None and bool(''.join(texts).strip()),
        automatic_retry=False)
    return store.safe(row,secret)


def run(root,step,*,technical=False,sender=None,after_send=None):
    if step not in ('A','B'):raise ValueError('unknown_test')
    root=Path(root).resolve();m=verify(root)
    if m['technical_fake_only']!=technical or technical!=(sender is not None):raise ValueError('fake_live_separation')
    with store.lock(root):
        verify(root)
        intent=root/step/'intent.json';receipt=root/step/'receipt.json'
        if receipt.exists():return store.unseal(receipt)
        if intent.exists():return {'state':'indeterminate_send_no_resend','test':step,'automatic_resend':False}
        if step=='B':
            previous=root/'A/receipt.json'
            if not previous.exists() or store.unseal(previous).get('success') is not True:
                raise ValueError('B_requires_successful_A')
        if sender is None and not os.environ.get('GEMINI_API'):raise ValueError('credential_absent_before_intent')
        basis={'test':step,'request_sha256':sha(root/'requests'/(step+'.json')),'maximum_requests':1}
        store.seal(intent,basis)
        started=time.time()
        try:
            payload=store.read(root/'requests'/(step+'.json'))
            result=sender(payload) if sender is not None else sdk_call(payload,secret=os.environ['GEMINI_API'])
        except Exception as exc:
            result={'HTTP_status':None,'success':False,'exception_type':type(exc).__name__,
                'error_kind':'sender_failure_outcome_uncertain','transport_requests':None}
        if after_send:after_send()
        result.update(basis=basis,test=step,started_unix_s=started,
            source_A_receipt_sha256=sha(root/'A/receipt.json') if step=='B' else None)
        store.seal(receipt,result)
        return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('prepare','verify','A','B'))
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--execute',action='store_true');args=parser.parse_args()
    if args.mode=='prepare':prepare(args.root);print(json.dumps({'prepared':True,'real_API_calls':0,'experimental_slots':0}))
    elif args.mode=='verify':verify(args.root);print(json.dumps({'integrity':'PASS','real_API_calls':0}))
    else:
        if not args.execute:parser.error('each test needs explicit --execute')
        result=run(args.root,args.mode)
        print(json.dumps({k:result.get(k) for k in ('test','state','HTTP_status','success','wall_s','exception_type','error_kind','request_identifiers','transport_requests')},sort_keys=True))


if __name__=='__main__':main()
