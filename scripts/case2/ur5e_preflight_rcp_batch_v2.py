"""One preregistered RCP v3 batch; strict decoder + common P3/P6 gates only.

No IK, path search, task evaluation or refinement in this smoke.
"""
import argparse
import base64
import copy
import json
import os
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'scripts/case2')]
import diagnose_reduced_batch_six_v1 as api
import ur5e_protocol_v2 as protocol
from thesis.benchmarks import ur5e_preflight_v2 as reach
from thesis.proposers import ur5e_rcp_context_v3 as rcp
from thesis.experiments import reduced_batch_v1 as batch
from thesis.benchmarks.case2_capability_frames_v1 import sha

VERSION = 'case2_UR5e_P3_P6_RCP_batch6_v2'
SOURCE = ROOT/'results/case2/n5/rcp/generation_000/attempt_000_payload.json'
DEFAULT_ROOT = ROOT/'results/case2/vlm/ur5e_P3_P6_rcp_batch6_seed7_20261023'


def code_hashes():
    # Pin the existing runner's complete evaluator/domain set plus this version.
    import pilot_v1
    result = pilot_v1.code_hashes()
    for module in (sys.modules[__name__], protocol, reach, rcp, rcp.previous, api, batch, batch.single):
        p = Path(module.__file__).resolve()
        result[p.relative_to(ROOT).as_posix()] = sha(p)
    return result


def make_payload(source):
    payload = copy.deepcopy(source)
    if payload['config'].get('seed') != 7 or payload['config']['responseSchema'] != batch.schema():
        raise ValueError('unchanged_seed7_batch_schema_required')
    old = payload['contents'][0]['text']
    v2 = rcp.previous.replace_block(old)
    payload['contents'][0]['text'] = rcp.replace_block(v2)
    if 'nominal_selector_example' in payload['contents'][0]['text']:
        raise ValueError('nominal_layout_example_forbidden')
    # Only the RCP block changes, not the scene/domain/initial instruction.
    from thesis.experiments.case2_vlm_rcp_block_v2 import strip_block
    if strip_block(old) != strip_block(payload['contents'][0]['text']):
        raise ValueError('non_RCP_prompt_delta')
    return payload


def prepare(root, *, technical=False):
    root = Path(root).resolve()
    if root.exists():
        raise ValueError('fresh_root_required')
    import subprocess
    if subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip() != 'feature/case2-multi-robot-assembly':
        raise ValueError('Case2_branch_required')
    source = api.read(SOURCE)
    payload = make_payload(source)
    root.mkdir(parents=True)
    with protocol.binding():
        api.create(root/'api', {'B': payload}, technical=technical,
            provenance={'source_sha256': {SOURCE.relative_to(ROOT).as_posix(): sha(SOURCE)}})
    (root/'prompt.txt').write_bytes(payload['contents'][0]['text'].encode('utf-8'))
    (root/'RCP_UR5e_readable.txt').write_bytes(rcp.text().encode('utf-8'))
    api.seal(root/'numeric_provenance.json', rcp.data())
    seed9_path = ROOT/'results/case2/diagnostic/seed9_s0_handoff_home_v1_cold_20261023/input_candidate.json'
    nominal_path = ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json'
    checks = {'seed9_s0': reach.check(api.read(seed9_path)), 'nominal': reach.check(api.read(nominal_path))}
    if checks['seed9_s0']['task'] != 'P6' or checks['nominal']['decision'] != 'not_excluded':
        raise ValueError('offline_control_regression')
    api.seal(root/'offline_checks.json', {'certificates': checks,
        'source_sha256': {str(p.relative_to(ROOT)): sha(p) for p in (seed9_path, nominal_path)},
        'historical_result_reclassified': False, 'IK_calls': 0, 'physics_calls': 0})
    checkpoints = [ROOT/'results/case2/diagnostic/seed9_s0_handoff_home_v1_cold_20261023/manifest.json',
        ROOT/'results/case2/diagnostic/seed9_s0_handoff_home_v1_cold_20261023/summary.json',
        ROOT/'results/case2/resume/P6_checkpoint_v2_seed7_edge120_task600/manifest.json',
        ROOT/'results/case2/n5/manifest.json']
    source_hashes = {p.relative_to(ROOT).as_posix(): sha(p) for p in checkpoints}
    blob = next(p['inline_data'] for p in payload['contents'] if 'inline_data' in p)
    manifest = {'version': VERSION, 'technical_fake_only': technical,
        'proposal_slots': 6, 'logical_requests': 1, 'maximum_transport_requests': 2,
        'retry_only_status': 503, 'max_retries': 1, 'retry_400': False,
        'uncertain_send': 'stop; never automatically resend',
        'generation_seed': 7, 'planning_seed': 7, 'model': payload['model'],
        'temperature': payload['config']['temperature'],
        'PNG_sha256': api.digest(base64.b64decode(blob['data_base64'])),
        'schema_sha256': batch.sha(payload['config']['responseSchema']),
        'request_sha256': sha(root/'api/requests/B.json'), 'preflight': reach.contract(),
        'common_methods': list(protocol.METHODS), 'RCP_version': rcp.VERSION,
        'feedback_version': protocol.FEEDBACK_VERSION, 'code_sha256': code_hashes(),
        'source_sha256': {**source_hashes, SOURCE.relative_to(ROOT).as_posix(): sha(SOURCE)},
        'artifact_sha256': {name: sha(root/name) for name in ('prompt.txt','RCP_UR5e_readable.txt','numeric_provenance.json','offline_checks.json','api/manifest.json')},
        'budgets_reference_s': [120,600,1800],
        'counting': 'six reserved slots close including invalid, duplicate, missing and terminal API error; model responses, transport attempts and reservations are separate; no replacement, repair or cache',
        'scope': 'one INITIAL batch; strict decoding, duplicate hashes, domain and common necessary P3/P6 gate only; no IK/physics/refinement',
        'best': None, 'M': None, 'J': None, 'physical_entries': 0,
        'historical_results_imported': False, 'no_supplied_layout': True}
    api.seal(root/'manifest.json', manifest)
    return verify(root)


def verify(root):
    root = Path(root).resolve()
    m = api.unseal(root/'manifest.json')
    if m['version'] != VERSION or m['code_sha256'] != code_hashes() or m['preflight'] != reach.contract():
        raise ValueError('new_protocol_code_integrity')
    if m['proposal_slots'] != 6 or m['logical_requests'] != 1 or m['generation_seed'] != 7:
        raise ValueError('slot_seed_integrity')
    for p, digest in m['source_sha256'].items():
        if sha(ROOT/p) != digest:
            raise ValueError('historical_source_changed:' + p)
    for p, digest in m['artifact_sha256'].items():
        if sha(root/p) != digest:
            raise ValueError('artifact_integrity:' + p)
    if sha(root/'api/requests/B.json') != m['request_sha256']:
        raise ValueError('request_integrity')
    if api.read(root/'api/requests/B.json') != make_payload(api.read(SOURCE)):
        raise ValueError('payload_semantics_changed')
    with protocol.binding():
        api.verify(root/'api')
    if (root/'report.json').exists():
        report = api.unseal(root/'report.json')
        if report['API_result_sha256'] != sha(root/'api/B/result.json'):
            raise ValueError('report_receipt_integrity')
        receipt = api.unseal(root/'api/B/result.json')
        if report['batch'] != receipt['batch_response']:
            raise ValueError('report_batch_integrity')
        if report['feedback_preview'] != feedback_preview(report['batch']):
            raise ValueError('feedback_integrity')
    return m


def feedback_preview(decoded):
    rows = []
    for row in decoded['slots']:
        cert = (row.get('gate') or {}).get('reachability')
        if row['category'] == 'reachability_rejected':
            detail = protocol.certificate_feedback(cert)
        else:
            detail = {'category': row['category'], 'first_stop': None,
                'meaning': 'Economic gates only; no IK or physical conclusion.',
                'certificate_missing': cert is None}
        rows.append({'index': row['index'], 'duplicate_of': row.get('duplicate_of'), **detail})
    return {'version': protocol.FEEDBACK_VERSION, 'best': None, 'outcomes': rows,
        'scope': 'preview only; no refinement request is authorized'}


def run(root, *, technical=False, sender=None, after_send=None):
    root = Path(root).resolve()
    m = verify(root)
    if m['technical_fake_only'] != technical:
        raise ValueError('fake_live_separation')
    if (root/'report.json').exists():
        return api.unseal(root/'report.json')
    if sender is None and not (root/'api/B/result.json').exists() and 'GEMINI_API' not in os.environ:
        raise ValueError('credential_absent_no_calls')
    def send(payload):
        return sender(payload) if sender is not None else api.sdk_call(payload, secret=os.environ['GEMINI_API'])
    with protocol.binding():
        outcome = api.run(root/'api', send, technical=technical,
            sleep=(lambda _: None) if technical else api.time.sleep, after_send=after_send)
    receipt_path = root/'api/B/result.json'
    if not receipt_path.exists():
        return outcome
    receipt = api.unseal(receipt_path)
    attempts = list((root/'api/B').glob('attempt_*_receipt.json'))
    report = {'version': VERSION, 'state': outcome['state'], 'HTTP_status': receipt.get('status'),
        'API_result_sha256': sha(receipt_path), 'API_attempts': len(attempts),
        'API_wall_s': sum(api.unseal(p).get('wall_s',0) for p in attempts),
        'logical_requests_consumed': 1, 'slots_reserved': 6, 'slots_closed': 6,
        'proposal_reservations_consumed': 6,
        'slot_accounting': [{'index': row['index'], 'reservation_consumed': True,
            'model_entry_received': 'raw_entry' in row, 'category': row['category'],
            'duplicate_of': row.get('duplicate_of'), 'replacement': False}
            for row in receipt['batch_response']['slots']],
        'model_proposal_slots_consumed': receipt['batch_response'].get('proposal_slots_consumed',0),
        'batch': receipt['batch_response'], 'feedback_preview': feedback_preview(receipt['batch_response']),
        'physical_entries': 0, 'best': None, 'M': None, 'J': None}
    # api.run uses an OS lock. Serialize final report publication as well.
    with api.lock(root/'api'):
        if (root/'report.json').exists():
            return api.unseal(root/'report.json')
        api.seal(root/'report.json', report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('prepare','verify','resume'))
    parser.add_argument('--root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    if args.mode == 'prepare':
        m = prepare(args.root)
        print(json.dumps({'integrity':'PASS','slots':m['proposal_slots'],'API_calls':0}))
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
