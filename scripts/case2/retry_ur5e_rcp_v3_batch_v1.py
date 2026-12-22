"""One explicit retry of the identical failed RCP v3 seed7 request; gates only."""
import argparse
import copy
import json
import sys
from pathlib import Path
from unittest.mock import patch
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'),str(ROOT/'scripts/case2')]
import ur5e_preflight_rcp_batch_v2 as base
api = base.api
VERSION = 'case2_RCP_v3_same_payload_infrastructure_retry1_v1'
FAILED = base.DEFAULT_ROOT
DEFAULT_ROOT = ROOT/'results/case2/diagnostic/ur5e_P3_P6_rcp_batch6_seed7_retry1_20261023'
COPIED = ('prompt.txt','RCP_UR5e_readable.txt','numeric_provenance.json','offline_checks.json')
_base_verify = base.verify


def inventory(root):
    return {str(p.relative_to(root)): base.sha(p) for p in sorted(Path(root).rglob('*')) if p.is_file()}


def failure_audit():
    m = _base_verify(FAILED)
    report = api.unseal(FAILED/'report.json')
    result = api.unseal(FAILED/'api/B/result.json')
    paths = sorted((FAILED/'api/B').glob('attempt_*_receipt.json'))
    receipts = [api.unseal(p) for p in paths]
    if len(receipts) != 2 or [r.get('status') for r in receipts] != [503,503] or result.get('status') != 503:
        raise ValueError('requires_sealed_503_503_failure')
    if [r.get('attempt') for r in receipts] != [0,1]:
        raise ValueError('attempt_sequence_integrity')
    sdk = api.unseal(FAILED/'api/manifest.json')['SDK_version']
    for row in receipts:
        if row.get('sdk_version') != sdk or row.get('transport_requests') != 1:
            raise ValueError('historical_SDK_or_transport_integrity')
        if row['request_sha256'] != m['request_sha256']:
            raise ValueError('historical_request_binding')
        if row.get('body_redacted') is not None and api.digest(api.encoded(row['body_redacted'])) != row['body_redacted_sha256']:
            raise ValueError('historical_body_integrity')
        if row.get('body_raw_text_redacted') is not None and api.digest(row['body_raw_text_redacted'].encode()) != row['body_raw_text_redacted_sha256']:
            raise ValueError('historical_body_text_integrity')
    wires = {r.get('wire_sha256') for r in receipts}
    if len(wires) != 1 or None in wires:
        raise ValueError('historical_wire_not_identical')
    if (report['logical_requests_consumed'],report['proposal_reservations_consumed'],
        report['slots_closed'],report['model_proposal_slots_consumed'],report['physical_entries']) != (1,6,6,0,0):
        raise ValueError('historical_accounting_integrity')
    rows = report['slot_accounting']
    if len(rows) != 6 or [r['index'] for r in rows] != list(range(6)) or any(
        r['category'] != 'infrastructure_error' or not r['reservation_consumed'] or r['model_entry_received'] for r in rows):
        raise ValueError('historical_six_sealed_reservations')
    return m, {'version': VERSION, 'failed_root': str(FAILED.relative_to(ROOT)),
        'HTTP_statuses':[503,503], 'transport_attempts':2, 'logical_requests':1,
        'historical_reservations_consumed':6, 'historical_model_outputs':0,
        'model':m['model'],'temperature':m['temperature'],'generation_seed':m['generation_seed'],
        'API_wall_s':report['API_wall_s'], 'SDK_version':sdk,
        'wire_sha256':next(iter(wires)), 'request_sha256':m['request_sha256'],
        'manifest_sha256':base.sha(FAILED/'manifest.json'),
        'report_sha256':base.sha(FAILED/'report.json'),
        'API_result_sha256':base.sha(FAILED/'api/B/result.json'),
        'receipt_sha256':{p.name:base.sha(p) for p in paths}}


def prepare(root, *, technical=False):
    root = Path(root).resolve()
    if root.exists() or root == FAILED or FAILED in root.parents:
        raise ValueError('fresh_separate_root_required')
    old, link = failure_audit()
    if old['technical_fake_only'] and not technical:
        raise ValueError('fake_source_cannot_become_live')
    frozen = inventory(FAILED)
    root.mkdir(parents=True)
    for name in COPIED:
        (root/name).write_bytes((FAILED/name).read_bytes())
    api.seal(root/'source_inventory.json',frozen)
    api.seal(root/'failure_audit.json',link)
    payload = api.read(FAILED/'api/requests/B.json')
    with base.protocol.binding():
        api.create(root/'api', {'B':payload}, technical=technical,
            provenance={'source_sha256':{str((FAILED/name).relative_to(ROOT)):base.sha(FAILED/name)
                for name in ('manifest.json','report.json','api/B/result.json','api/requests/B.json')}})
    if (root/'api/requests/B.json').read_bytes() != (FAILED/'api/requests/B.json').read_bytes():
        raise ValueError('payload_not_byte_identical')
    m = copy.deepcopy(old)
    m['technical_fake_only'] = technical
    m['retry'] = {'version':VERSION,'manual_retry_number':1,
        'failed_root':str(FAILED.relative_to(ROOT)), 'original_manifest_sha256':link['manifest_sha256'],
        'original_result_sha256':link['API_result_sha256'], 'driver_sha256':base.sha(Path(__file__)),
        'historical_reservations_reopened':False,
        'new_reservations':6,'new_logical_requests':1,'new_transport_attempts_max':2,
        'retry_only_status':503,'retry_400':False,'uncertain_send_resend':False,
        'scope':'same byte-identical request; parsing, duplicates and domain/P3/P6 gates only; no IK, physics or refinement'}
    names = (*COPIED,'source_inventory.json','failure_audit.json','api/manifest.json')
    m['artifact_sha256'] = {name:base.sha(root/name) for name in names}
    api.seal(root/'manifest.json',m)
    verify(root)
    return m


def verify(root):
    root = Path(root).resolve()
    m = _base_verify(root)
    retry = m.get('retry') or {}
    if retry.get('version') != VERSION or retry.get('driver_sha256') != base.sha(Path(__file__)):
        raise ValueError('retry_driver_integrity')
    if (retry.get('manual_retry_number'),retry.get('new_reservations'),retry.get('new_logical_requests'),
        retry.get('new_transport_attempts_max'),retry.get('retry_only_status'),retry.get('retry_400'),
        retry.get('uncertain_send_resend'),retry.get('historical_reservations_reopened')) != (1,6,1,2,503,False,False,False):
        raise ValueError('retry_policy_integrity')
    frozen = api.unseal(root/'source_inventory.json')
    if inventory(FAILED) != frozen:
        raise ValueError('historical_root_changed')
    link = api.unseal(root/'failure_audit.json')
    if retry['failed_root'] != str(FAILED.relative_to(ROOT)) or retry['original_manifest_sha256'] != link['manifest_sha256'] or retry['original_result_sha256'] != link['API_result_sha256']:
        raise ValueError('retry_provenance_binding')
    if base.sha(FAILED/'manifest.json') != link['manifest_sha256'] or base.sha(FAILED/'api/B/result.json') != link['API_result_sha256']:
        raise ValueError('retry_historical_hash_binding')
    for name in (*COPIED,'api/requests/B.json'):
        if (root/name).read_bytes() != (FAILED/name).read_bytes():
            raise ValueError('retry_input_not_byte_identical')
    if (root/'report.json').exists():
        report = api.unseal(root/'report.json')
        for index,row in enumerate(report['batch']['slots']):
            path = root/'slots'/f'{index:03d}'/'result.json'
            if path.exists() and api.unseal(path) != slot_payload(root,row):
                raise ValueError('retry_slot_integrity')
    if (root/'retry_accounting.json').exists() and api.unseal(root/'retry_accounting.json') != accounting(root):
        raise ValueError('retry_accounting_integrity')
    return m


def slot_payload(root,row):
    gate = row.get('gate') or {}
    checks = (gate.get('reachability') or {}).get('checks',[])
    skipped = 'domain_rejected_before_reachability' if row.get('category') == 'out_of_domain' else 'selector_or_API_output_unavailable'
    gates = {'domain':copy.deepcopy(gate.get('domain'))}
    for task in ('P3','P6'):
        gates[task] = copy.deepcopy(next((c for c in checks if c['task']==task),
            {'task':task,'waypoint':'pre_grasp','status':'not_run','reason':skipped}))
    return {'index':row['index'],'reservation_consumed':True,
        'API_result_sha256':base.sha(Path(root)/'api/B/result.json'),
        'raw_selector':copy.deepcopy(row.get('raw_entry')),
        'selector_sha256':row.get('entry_sha256'),
        'candidate_sha256':row.get('candidate_sha256'),
        'duplicate_of':row.get('duplicate_of'),'decoded_and_gates':copy.deepcopy(row),
        'gate_results':gates,
        'model_entry_received':'raw_entry' in row,'replacements':0,'IK_calls':0,'physical_entries':0,'M':None,'J':None}


def accounting(root):
    root = Path(root)
    report = api.unseal(root/'report.json') if (root/'report.json').exists() else None
    return {'version':VERSION,'retry_of':str(FAILED.relative_to(ROOT)),
        'historical_logical_requests':1,'historical_transport_attempts':2,
        'historical_reservations_consumed':6,'historical_model_entries_received':0,
        'new_logical_requests_started':int((root/'api/B/intent.json').exists()),
        'new_logical_requests_sealed':int((root/'api/B/result.json').exists()),
        'new_transport_attempts_started':len(list((root/'api/B').glob('attempt_*_intent.json'))),
        'new_transport_receipts':len(list((root/'api/B').glob('attempt_*_receipt.json'))),
        'new_reservations_consumed':report['proposal_reservations_consumed'] if report else 0,
        'new_model_entries_received':report['batch'].get('model_entries_received') if report else None,
        'cumulative_closed_reservations':6+(report['proposal_reservations_consumed'] if report else 0),
        'slots_published':len(list((root/'slots').glob('*/result.json'))),
        'interpretation':'Separate retry reservations; original six infrastructure_error slots stay sealed and are never substituted.',
        'physical_entries':0,'IK_calls':0}


def seal_once(path,value):
    if Path(path).exists():
        if api.unseal(path) != value:
            raise ValueError('immutable_retry_artifact_mismatch')
    else:
        api.seal(path,value)


def run(root, *, technical=False, sender=None, after_send=None, after_slot=None):
    root = Path(root).resolve()
    verify(root)
    with patch.object(base,'verify',verify):
        value = base.run(root,technical=technical,sender=sender,after_send=after_send)
    if not (root/'report.json').exists():
        return value
    with api.lock(root/'api'):
        for row in value['batch']['slots']:
            seal_once(root/'slots'/f"{row['index']:03d}"/'result.json',slot_payload(root,row))
            if after_slot:
                after_slot(row['index'])
        seal_once(root/'retry_accounting.json',accounting(root))
    verify(root)
    return value


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('prepare','verify','resume'))
    parser.add_argument('--root',type=Path,default=DEFAULT_ROOT)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if args.mode=='prepare':
        prepare(args.root)
        print(json.dumps({'integrity':'PASS','retry_reserved_slots':6,'slots_consumed':0,'real_API_calls':0}))
    elif args.mode=='verify':
        verify(args.root)
        print(json.dumps({'integrity':'PASS','accounting':accounting(args.root),'real_API_calls':0}))
    else:
        if not args.execute:
            parser.error('explicit --execute required')
        result=run(args.root)
        print(json.dumps({'state':result['state'],'HTTP_status':result.get('HTTP_status'),
            'accounting':accounting(args.root)},sort_keys=True))


if __name__=='__main__':
    main()
