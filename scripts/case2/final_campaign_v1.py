"""Preregister/verify/resume the final four-arm Case2 experiment. No implicit execution."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import sys
import subprocess
import time
from unittest.mock import patch
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'scripts/case2')]
import vlm_loop_v1 as engine
import measured_feedback_report_v3 as measured
from thesis.experiments import case2_final_protocol_v1 as protocol
from thesis.experiments import case2_layout_sampling_v2 as sampling
from dataclasses import asdict
read, sha, fingerprint, atomic_json = engine.read, engine.sha, engine.fingerprint, engine.atomic_json
IMAGE = ROOT/'results/case2/vlm/context_initial_scene_v1_20261019'
_original_hashes = engine.code_hashes
_original_generate = engine.generate
_original_evaluate = engine.evaluate_slot


class ProtocolStop(RuntimeError):
    pass


def code_hashes():
    values = _original_hashes()
    for path in (Path(__file__), Path(protocol.__file__), Path(sampling.__file__), Path(measured.__file__),
                 Path(protocol.compact.__file__), Path(protocol.previous.__file__), Path(protocol.previous.rcp.__file__)):
        values[path.relative_to(ROOT).as_posix()] = sha(path)
    for pattern in ('src/thesis/experiments/case2*.py', 'src/thesis/proposers/case2*.py'):
        for path in ROOT.glob(pattern):
            values[path.relative_to(ROOT).as_posix()] = sha(path)
    return values


def check_branch():
    branch = subprocess.check_output(['git', 'branch', '--show-current'], cwd=ROOT, text=True).strip()
    if branch != 'feature/case2-multi-robot-assembly':
        raise ValueError('campaign_requires_case2_branch')


def extract(root, row):
    definition = protocol.previous.legacy.selector.model.load_case2_domain_definition()
    footprints = {name: [asdict(box) for box in boxes] for name, boxes in definition.footprints}
    value, proofs = measured.extract(root, root, row, footprints, engine)
    value['evidence_sha256'] = proofs
    witness = value.get('first_stop_task_measured_witness')
    task = (row.get('first_witness') or {}).get('task')
    if witness and task and (witness.get('operation') or {}).get('task') != task:
        value['first_stop_task_measured_witness'] = None  # Preserve global witness, do not mislabel an earlier branch.
    return value


@contextmanager
def bound(method, root):
    model = protocol.Protocol(method, root, lambda row: extract(root, row))
    def generate(root, directory, context, manifest, client, sleep_fn):
        if any(read(p)['outcome'] == 'invalid_batch' for p in root.glob('generation_*/api.json') if p.parent != directory):
            raise ProtocolStop('invalid_batch_no_replacement')
        if method in ('base', 'rcp'):
            return _original_generate(root, directory, context, manifest, client, sleep_fn)
        engine.verified(root)
        parents = []
        if method == 'ga' and context['generation']:
            previous = root/f'generation_{context["generation"]-1:03d}'
            provenance = read(previous/'algorithm_proposals.json')['proposals']
            for index, raw in enumerate(provenance):
                summary = previous/f'proposal_{index:03d}'/'summary.json'
                result = read(summary)
                engine.verify_seal(summary.parent, result, root)
                parents.append({**raw, 'result': result})
        definition = model.selector.model.load_case2_domain_definition()
        candidates, proposals = [], []
        for index in range(context['count']):
            selected, raw = protocol.algorithm_proposal(method, context['generation'], index, parents, definition)
            candidates.append(selected)
            proposals.append(raw)
        raw = {'schema': protocol.VERSION+'_algorithm', 'generation': context['generation'],
               'seed': context['seed'], 'proposals': proposals, 'candidate_hashes': [fingerprint(model.selector.decode(c)) for c in candidates]}
        engine.v2.save_artifact(directory/'algorithm_proposals.json', raw)
        response = {'candidates': candidates}
        engine.v2.save_artifact(directory/'returned_batch.json', response)
        synthetic = {'generator': method, 'raw_proposals_sha256': sha(directory/'algorithm_proposals.json'),
                     'text': json.dumps(response, sort_keys=True), 'api_called': False, 'sdk_response': {}}
        engine.v2.save_artifact(directory/'algorithm_response.json', synthetic)
        receipt = {'outcome': 'received', 'reserved_slots': context['count'], 'returned_count': len(candidates),
            'extra_returned': 0, 'unfilled_slots': 0, 'response': 'algorithm_response.json',
            'response_sha256': sha(directory/'algorithm_response.json'),
            'returned_batch_sha256': sha(directory/'returned_batch.json'), 'wall_s': 0., 'generator': method}
        engine.v2.save_artifact(directory/'api.json', receipt)
        return receipt

    def evaluate(root, directory, generation, index, record, output, evaluator, stop):
        def tracked(*args):
            engine.v2.save_artifact(output/'physical_entry.json', {'candidate_sha256': record.get('candidate_sha256'), 'backend': 'fake' if evaluator else 'DIRECT'})
            return (evaluator or engine.pilot.native)(*args)
        def commit_other(path, value):
            if Path(path) != output/'summary.json':
                atomic_json(path, value)
        # A summary becomes visible only after all common accounting is attached.
        # If interrupted here, pilot's durable completion is reused, not re-evaluated.
        with patch.object(engine, 'atomic_json', commit_other):
            row = _original_evaluate(root, directory, generation, index, record, output, tracked, stop)
        if row is None:
            return None
        earlier = []
        for path in sorted(root.glob('generation_*/proposal_*/summary.json')):
            if path == output/'summary.json':
                continue
            other = read(path)
            if (other['generation'], other['index']) < (generation, index):
                earlier.append(other)
        duplicate = next((r for r in earlier if row.get('candidate_sha256') and r.get('candidate_sha256') == row['candidate_sha256']), None)
        row.update(method=method, slot_id=f'{method}/g{generation}/s{index}', proposal_slot_consumed=True,
            duplicate_of=duplicate['slot_id'] if duplicate else None, cache_status='disabled_all_methods',
            physics_executed=(output/'physical_entry.json').exists())
        row['physics_rerun'] = bool(duplicate and row['physics_executed'])
        atomic_json(output/'summary.json', row)
        return row

    with patch.object(engine, 'model', model), patch.object(engine, 'code_hashes', code_hashes), \
         patch.object(engine, 'generate', generate), patch.object(engine, 'evaluate_slot', evaluate):
        yield model


def prepare(root, *, image=IMAGE, batch_size=protocol.BATCH_SIZE, generations=protocol.GENERATIONS, technical=False):
    check_branch()
    root = Path(root).resolve()
    if root.exists():
        raise ValueError('fresh_campaign_root_required')
    if not technical and (batch_size, generations) != (6, 5):
        raise ValueError('final_preregistered_30_slots_required')
    root.mkdir(parents=True)
    arms = {}
    for method in protocol.METHODS:
        arm = root/method
        with bound(method, arm) as model:
            manifest = engine.prepare(arm, Path(image)/'scene.png', Path(image)/'manifest.json',
                batch_size=batch_size, generations=generations, seed=7)
            prompts = []
            for generation in range(generations):
                # Template for refinement; actual own feedback is sealed at execution.
                text = model.prompt(read(arm/'context/manifest.json'), batch_size, generation,
                                    {'schema': protocol.VERSION+'_feedback', 'binding': 'own_previous_generation_at_runtime'} if generation else None)
                path = arm/f'prompt_template_{generation:03d}.txt'
                path.write_bytes(text.encode('utf-8'))
                prompts.append({'path': path.relative_to(root).as_posix(), 'sha256': sha(path)})
            arms[method] = {'manifest': f'{method}/manifest.json', 'sha256': sha(arm/'manifest.json'),
                           'proposal_slots': manifest['proposal_slots'], 'prompt_templates': prompts}
    policy = engine.pilot.validator_contract()
    if 'inactive_wait' in json.dumps(policy).lower():
        raise ValueError('inactive_wait_policy_forbidden')
    manifest = {'schema': protocol.VERSION, 'technical_fake_only': technical,
        'branch': 'feature/case2-multi-robot-assembly', 'arms': arms,
        'common_validator': policy, 'reachability_preflight': engine.pilot.preflight_contract(),
        'planning_seed': 7, 'generation_seeds': list(range(7, 7+generations)),
        'batch_size': batch_size, 'generations': generations, 'allocation': 'nominal_fixed',
        'domain': 'existing broad XY/yaw for both bases, seven sources, fixture; all 22 serial DAG schedules',
        'parking': 'explicit fixed precedences selected from schedule catalog; no InactiveWait',
        'objective': manifest['objective'], 'image_sha256': manifest['image_sha256'],
        'catalog_sha256': manifest['catalog_sha256'], 'model_settings': manifest['model_settings'],
        'rcp_block_sha256': fingerprint(protocol.previous.rcp.block()),
        'rcp_profile_version': protocol.previous.rcp.block()['robot_capability_profile']['version'],
        'duplicate_scope': 'duplicate_of is earliest own-method slot; campaign_progress also groups identical hashes across methods',
        'cache': 'disabled identically for all methods; duplicates consume slots and receive fresh evaluation',
        'raw_proposal_accounting': 'one algorithm draw per slot, no redraw or repair; each API batch reserves its slots; all returned entries/extras archived and counted',
        'feedback': 'own immediately previous generation only, identical compact measured schema and best rule; RCP block sole fixed informational difference',
        'initial_layout': None, 'historical_or_diagnostic_warm_start': False,
        'maximum_physical_wall_s': len(arms)*1800*batch_size*generations,
        'maximum_API_attempts': 2*generations*manifest['model_settings']['api_max_attempts'],
        'maximum_logical_API_requests': 2*generations,
        'maximum_transport_backoff_s': 2*generations*sum(manifest['model_settings']['api_retry_seconds']*2**i for i in range(manifest['model_settings']['api_max_attempts']-1)),
        'all_in_wall_or_USD_cap': None,
        'cost_limit_caveat': 'Physical portfolio bound excludes API latency, transport backoff, CAD loading, checkpoint/export and OS scheduling. No API token cap or prepaid USD cap is configured; preserve actual usage and do not invent a monetary maximum.',
        'stop': 'after fixed slots; cooperative interruption resumes same checkpoint and residual budget; infrastructure error stops arm until explicit resume; failed API batch consumes every reserved slot; count-mismatched API batch stops arm after accounting all reserved slots and all raw extras; integrity mismatch is fail-closed',
        'outputs': ['raw responses/proposals', 'algorithm genes/operators', 'selector/candidate hashes', 'own feedback and request hashes', 'API attempts/usage', 'compact results', 'checkpoint v2/evidence', 'journal', 'progressive results', 'wall time'],
        'ga': {'population': batch_size, 'generations': generations, 'selection': 'complete-only tournament 2; uniform previous population if no complete',
               'crossover': 'uniform .5 per gene', 'mutation': 'independent uniform reset probability 1/30 per gene, .2 order', 'elitism': False,
               'repair': False, 'raw_draws_per_slot': 1, 'initial_population': 'same first six draws as Random'},
        'random': '30 independent existing full-domain containment-decoder draws, mutual overlaps retained as consumed invalids',
        'diagnostics_excluded': 'all historical and inactive-wait/parking probes remain separate and unmodified'}
    atomic_json(root/'campaign_manifest.json', manifest)
    (root/'campaign_manifest.sha256').write_text(sha(root/'campaign_manifest.json')+'\n', encoding='ascii')
    verify(root)
    return manifest


def verify(root):
    check_branch()
    root = Path(root).resolve()
    manifest = read(root/'campaign_manifest.json')
    if sha(root/'campaign_manifest.json') != (root/'campaign_manifest.sha256').read_text().strip() or manifest['schema'] != protocol.VERSION:
        raise ValueError('campaign_manifest_integrity')
    for method, arm in manifest['arms'].items():
        if sha(root/arm['manifest']) != arm['sha256']:
            raise ValueError('campaign_arm_integrity')
        for prompt in arm['prompt_templates']:
            if sha(root/prompt['path']) != prompt['sha256']:
                raise ValueError('campaign_prompt_integrity')
        with bound(method, root/method):
            engine.verified(root/method)
    return manifest


def _run(root, method, *, client=None, evaluate=None, stop=None, sleep_fn=time.sleep):
    root = Path(root).resolve()
    manifest = verify(root)
    if method not in protocol.METHODS:
        raise ValueError('campaign_method')
    fake = client is not None or evaluate is not None
    if fake != manifest['technical_fake_only']:
        raise ValueError('fake_real_output_mixing_forbidden')
    arm = root/method
    # A count error is terminal for this preregistration; no replacement batch.
    if (arm/'protocol_stop.json').exists():
        raise ValueError('campaign_sealed_protocol_stop')
    with bound(method, arm):
        try:
            rows = engine.run(arm, resume=(arm/'execution_started.json').exists(), client=client,
                              evaluate=evaluate, sleep_fn=sleep_fn, stop=stop)
        except ProtocolStop:
            rows = read(arm/'results.json')['payload']['rows']
        if rows and rows[-1]['category'] == 'infrastructure_error':
            g = rows[-1]['generation']
            directory = arm/f'generation_{g:03d}'
            batch = read(directory/'api.json')
            # No candidate exists after a failed API batch: seal ALL its reserved slots,
            # rather than silently trying the same API operation on the next resume.
            if batch['outcome'] == 'infrastructure_error':
                for index in range(manifest['batch_size']):
                    output = directory/f'proposal_{index:03d}'
                    if (output/'summary.json').exists():
                        continue
                    output, record = engine.proposal(directory, index, batch)
                    rows.append(engine.evaluate_slot(arm, directory, g, index, record, output, evaluate, None))
                rows.sort(key=lambda r: (r['generation'], r['index']))
                old = read(arm/'results.json')
                engine.publish(arm, rows, old['payload']['generations'])
        bad = [p for p in arm.glob('generation_*/api.json') if read(p)['outcome'] == 'invalid_batch']
        if bad:
            atomic_json(arm/'protocol_stop.json', {'reason': 'invalid_batch_no_replacement', 'batches': [str(p.relative_to(arm)) for p in bad]})
        return rows


def publish_progress(root, method):
    arms, groups, completed = {}, {}, []
    for name in protocol.METHODS:
        result = read(root/name/'results.json')
        if fingerprint(result['payload']) != result['sha256']:
            raise ValueError('campaign_progress_result_integrity')
        rows = result['payload']['rows']
        counts = {}
        for row in rows:
            counts[row['category']] = counts.get(row['category'], 0)+1
            if row.get('candidate_sha256'):
                groups.setdefault(row['candidate_sha256'], []).append(row['slot_id'])
            if protocol.previous.legacy.eligible(row):
                completed.append({k: row[k] for k in ('method', 'slot_id', 'M', 'A', 'J', 'candidate_sha256')})
        attempts = engine.api_accounting(root/name)
        arms[name] = {'consumed': len(rows), 'categories': counts,
            'own_duplicate_slots': sum(r.get('duplicate_of') is not None for r in rows),
            'physics_entries': sum(bool(r.get('physics_executed')) for r in rows),
            'raw_returned_entries': sum(b.get('returned_count') or 0 for b in attempts['batches']),
            'extra_returned': sum(b.get('extra_returned') or 0 for b in attempts['batches']),
            'API_attempts': attempts['attempts'], 'API_tokens': attempts['tokens'],
            'runner_wall_s': sum(read(p)['wall_s'] for p in (root/name/'campaign_invocations').glob('*.json'))}
    duplicates = {k: v for k, v in sorted(groups.items()) if len(v) > 1}
    value = {'consumed': {k: v['consumed'] for k, v in arms.items()}, 'last_method': method,
        'methods': arms, 'complete_only_values': completed,
        'best': min(completed, key=lambda r: (r['J'], r['method'], r['slot_id'])) if completed else None,
        'duplicate_hash_groups': duplicates, 'duplicate_slots_across_methods': sum(len(v)-1 for v in duplicates.values())}
    atomic_json(root/'campaign_progress.json', value)
    return value


def run(root, method, *, client=None, evaluate=None, stop=None, sleep_fn=time.sleep):
    root = Path(root).resolve()
    if method not in protocol.METHODS:
        raise ValueError('campaign_method')
    verify(root)
    locks = root/method/'campaign_manager_lock'
    locks.mkdir(exist_ok=True)
    # This outer lock includes post-loop sealing of failed API batches.
    with engine.Journal(locks)._writer():
        began = time.perf_counter()
        rows = _run(root, method, client=client, evaluate=evaluate, stop=stop, sleep_fn=sleep_fn)
        invocations = root/method/'campaign_invocations'
        invocations.mkdir(exist_ok=True)
        index = len(list(invocations.glob('*.json')))
        atomic_json(invocations/f'{index:03d}.json', {'wall_s': time.perf_counter()-began, 'consumed': len(rows)})
        publish_progress(root, method)
        return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('prepare', 'verify', 'resume'))
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--method', choices=protocol.METHODS)
    parser.add_argument('--execute-campaign', action='store_true')
    args = parser.parse_args()
    if args.mode == 'prepare':
        value = prepare(args.root)
    elif args.mode == 'verify':
        value = verify(args.root)
        value = {'integrity': 'PASS', 'slots_per_method': {k: v['proposal_slots'] for k, v in value['arms'].items()}, 'physics_or_API_executed': False}
    else:
        if not args.execute_campaign or not args.method:
            parser.error('resume requires --method and explicit --execute-campaign')
        rows = run(args.root, args.method)
        value = {'method': args.method, 'consumed': len(rows), 'best': read(args.root/args.method/'results.json')['best']}
    print(json.dumps(value, indent=2))


if __name__ == '__main__':
    main()
