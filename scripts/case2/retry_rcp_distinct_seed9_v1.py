"""One explicit infrastructure retry of the unchanged RCP seed9 batch; no physics."""
import argparse
import copy
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import smoke_rcp_distinct_seed9_v1 as base
api=base.api
VERSION='rcp_distinct_seed9_infrastructure_retry1_v1'
FAILED=ROOT/'results/case2/diagnostic/rcp_v2_distinct_batch6_seed9_20261023'
COPIED=('selector_history.json','feedback.json','feedback_readable.json','prompt.txt')


def failure_audit():
    m=base.verify(FAILED);result=api.unseal(FAILED/'api/B/result.json');report=api.unseal(FAILED/'report.json')
    paths=sorted((FAILED/'api/B').glob('attempt_*_receipt.json'))
    receipts=[api.unseal(p) for p in paths]
    if len(receipts)!=2 or [r['status'] for r in receipts]!=[503,503] or result['status']!=503:raise ValueError('requires_sealed_503_failure')
    if report['model_entries_received']!=0 or report['slots_consumed']!=6 or report['categories']!={'infrastructure_error':6}:raise ValueError('failed_attempt_accounting')
    if len({r['wire_sha256'] for r in receipts})!=1:raise ValueError('historical_payload_not_identical')
    return m,{'source_root':str(FAILED.relative_to(ROOT)),'manifest_sha256':base.prior.frozen.sha(FAILED/'manifest.json'),
        'API_result_sha256':base.prior.frozen.sha(FAILED/'api/B/result.json'),'report_sha256':base.prior.frozen.sha(FAILED/'report.json'),
        'request_sha256':base.prior.frozen.sha(FAILED/'api/requests/B.json'),'historical_wire_sha256':receipts[0]['wire_sha256'],
        'HTTP_statuses':[503,503],'receipt_sha256':{p.name:base.prior.frozen.sha(p) for p in paths},
        'prior_logical_requests':1,'prior_transport_attempts':2,'prior_slots_closed':6,'prior_model_entries_received':0}


def prepare(root,*,technical=False):
    root=Path(root).resolve()
    if root.exists() or root==FAILED or FAILED in root.parents:raise ValueError('fresh_separate_root_required')
    base.prior.frozen.campaign.legacy.common.base.check_branch();old,link=failure_audit()
    inventory=base.prior.frozen.campaign.history.inventory(FAILED)
    root.mkdir(parents=True);(root/'journal').mkdir();(root/'slots').mkdir()
    for name in COPIED:(root/name).write_bytes((FAILED/name).read_bytes())
    inventories=api.unseal(FAILED/'source_inventories.json');inventories[str(FAILED.relative_to(ROOT))]=inventory
    api.seal(root/'source_inventories.json',inventories)
    provenance={**link,'version':VERSION,'new_logical_attempt_cap':1,'new_transport_attempt_cap':2,'retry_only_status':503,
        'uncertain_send_policy':'Never resend an attempt with intent but no sealed receipt.',
        'new_driver_sha256':base.prior.frozen.sha(Path(__file__)),
        'scope':'Same batch and seed9, infrastructure retry; no new generation, no changed prompt, no IK/physics.'}
    api.seal(root/'retry_provenance.json',provenance)
    payload=api.read(FAILED/'api/requests/B.json')
    api.create(root/'api',{'B':payload},technical=technical,provenance={'source_sha256':{
        str((FAILED/'manifest.json').relative_to(ROOT)):link['manifest_sha256'],
        str((FAILED/'api/B/result.json').relative_to(ROOT)):link['API_result_sha256']}})
    m=copy.deepcopy(old);m['technical_fake_only']=technical
    m['infrastructure_retry']={'version':VERSION,'retry_of':str(FAILED.relative_to(ROOT)),'original_manifest_sha256':link['manifest_sha256'],'original_API_result_sha256':link['API_result_sha256'],'manual_retry_number':1}
    paths=[root/name for name in COPIED]+[root/'source_inventories.json',root/'retry_provenance.json',root/'api/manifest.json',root/'api/requests/B.json']
    m['inputs']={str(p.relative_to(root)):base.prior.frozen.sha(p) for p in paths}
    api.seal(root/'manifest.json',m)
    base.Journal(root/'journal').write('preregistered_infrastructure_retry',event_key='prepared',retry_of=link['manifest_sha256'],slots=6)
    base.atomic_json(root/'progress.json',{'state':'preregistered_infrastructure_retry','slots_consumed':0,'pending':list(range(6)),'physical_evaluations':0})
    verify(root);return m


def verify(root):
    root=Path(root).resolve();m=base.verify(root);p=api.unseal(root/'retry_provenance.json')
    if p['version']!=VERSION or p['new_driver_sha256']!=base.prior.frozen.sha(Path(__file__)):raise ValueError('retry_driver_integrity')
    if m['infrastructure_retry']['manual_retry_number']!=1 or p['new_logical_attempt_cap']!=1 or p['new_transport_attempt_cap']!=2:raise ValueError('retry_cap_integrity')
    if base.prior.frozen.sha(FAILED/'manifest.json')!=p['manifest_sha256'] or base.prior.frozen.sha(FAILED/'api/B/result.json')!=p['API_result_sha256']:raise ValueError('retry_source_binding')
    for name in COPIED:
        if (root/name).read_bytes()!=(FAILED/name).read_bytes():raise ValueError('retry_input_not_byte_identical')
    if (root/'api/requests/B.json').read_bytes()!=(FAILED/'api/requests/B.json').read_bytes():raise ValueError('retry_payload_not_byte_identical')
    if (root/'retry_accounting.json').exists():
        if api.unseal(root/'retry_accounting.json')!=accounting(root):raise ValueError('retry_accounting_binding')
    return m


def accounting(root):
    root=Path(root);receipt=root/'api/B/result.json';result=root/'report.json'
    attempts=list((root/'api/B').glob('attempt_*_intent.json'));closed=list((root/'api/B').glob('attempt_*_receipt.json'))
    report=api.unseal(result) if result.exists() else None
    return {'version':VERSION,'retry_of':str(FAILED.relative_to(ROOT)),
        'historical_logical_requests':1,'historical_transport_attempts':2,'historical_slots_closed':6,'historical_model_entries_received':0,
        'new_logical_requests_started':int((root/'api/B/intent.json').exists()),'new_logical_requests_sealed':int(receipt.exists()),
        'new_transport_attempts_started':len(attempts),'new_transport_receipts':len(closed),
        'uncertain_transport_attempts':len(attempts)-len(closed),'new_slots_closed':report['slots_consumed'] if report else 0,
        'new_model_entries_received':report['model_entries_received'] if report else None,
        'cumulative_closed_reservations':6+(report['slots_consumed'] if report else 0),
        'interpretation':'Historical six infrastructure reservations remain closed; retry reservations are separate, never substituted. Model outputs count separately.',
        'physical_evaluations':0,'IK_trials':0}


def run(root,**kwargs):
    root=Path(root).resolve();verify(root)
    value=base.run(root,**kwargs)
    counts=accounting(root)
    if (root/'report.json').exists():base.publish(root/'retry_accounting.json',counts)
    else:base.atomic_json(root/'retry_progress.json',counts)
    verify(root);return value


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','verify','resume'));p.add_argument('--root',type=Path,required=True);p.add_argument('--execute',action='store_true');a=p.parse_args()
    if a.mode=='prepare':prepare(a.root);print(json.dumps({'state':'preregistered_retry1','slots_consumed':0,'seed':9,'real_API_calls':0}))
    elif a.mode=='verify':verify(a.root);print(json.dumps({'integrity':'PASS','real_API_calls':0,'physical_evaluations':0}))
    else:
        if not a.execute:p.error('--execute required')
        run(a.root)
