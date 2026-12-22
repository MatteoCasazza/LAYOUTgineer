"""Independent 20x4 Industrial-Kitting-mechanics GA. No VLM entry point.

prepare/run/recover/censor/finalize/export require --execute. Preparing does
not evaluate. Technical roots cannot enter the native worker. Only a sealed
proposal transaction advances RNG; recovery never repeats physical dispatch.
"""
import argparse
import contextlib
import copy
import csv
import functools
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'scripts/case2')]
from thesis.experiments import ga_industrial_case2_v1 as ga
from thesis.experiments import wf20_compact_schema_v2 as store
from journal_windows_v2 import Journal, atomic_json

VERSION = 'case2_ga_industrial_fast_incremental_storage_v1'
CAPACITY_MODE = 'incremental_12GiB_v1'
DEFAULT = ROOT/'results/case2/gik1'
GIB = 1024**3
CONFIG = dict(generations=20, population=4, planned=80, seed=1707,
              tournament=3, mutation_probability=.3, mutation_fraction=.1,
              order_mutation_probability=.2, elitism=False, planning_seed=7,
              edge_s=120, task_s=600, candidate_s=1800, wall_limit_s=432000)
CAPACITY = dict(retained_per_slot_bytes=GIB, reserve_bytes=8*GIB,
                active_candidate_bytes=4*GIB)


@functools.lru_cache(maxsize=1)
def legacy():
    # Importing reuses scientific functions; no prepare/status/run from any
    # historical controller is ever called. No historical campaign is opened.
    import wf20_fast_scientific_v1 as module
    return module


def load(path):
    return store.sealed(Path(path))


def put(path, value):
    store.publish(Path(path), value)


def replace(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    atomic_json(path, dict(payload=value, sha256=store.digest(value)))


def ident(n):
    g, i = divmod(n, 4)
    return f'ga/g{g}/s{i}'


def workdir(root, n):
    return Path(root)/'work'/f'g{n//4:02d}s{n%4}'


def slotdir(root, n):
    return workdir(root, n)/'ga'/f'generation_{n//4:03d}'/f'slot_{n%4:03d}'


def entry(root, kind, n):
    return Path(root)/kind/f'{n:03d}.json'


def local_pins():
    from thesis.optimization import genetic_search
    from thesis.benchmarks import industrial_kitting_search_space
    return {str(Path(p).resolve()): store.sha(p) for p in
            (__file__, ga.__file__, genetic_search.__file__,
             industrial_kitting_search_space.__file__)}


@contextlib.contextmanager
def lock(root):
    # Same nonblocking, process-lifetime OS lock used by qualified FAST.
    # Check identity BEFORE creating even a lock file in a supplied directory.
    manifest = load(Path(root)/'manifest.json')
    if manifest.get('version') != VERSION:
        raise ValueError('foreign_campaign_root_forbidden')
    with legacy().post.lock(Path(root)/'campaign.lock'):
        yield


def alive(pid):
    if not pid:
        return False
    if os.name == 'nt':
        import ctypes
        kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        kernel.OpenProcess.restype = ctypes.c_void_p
        handle = kernel.OpenProcess(0x1000, False, int(pid))
        if not handle:
            return ctypes.get_last_error() == 5  # fail closed on access denial
        code = ctypes.c_ulong()
        try:
            if not kernel.GetExitCodeProcess(ctypes.c_void_p(handle), ctypes.byref(code)):
                return True
            return code.value == 259
        finally:
            kernel.CloseHandle(ctypes.c_void_p(handle))
    try:
        os.kill(int(pid), 0)
        return True
    except ProcessLookupError:
        return False


class Science:
    """Unchanged decoder, cold evaluator and FAST retention, own contracts."""
    def contract(self):
        f = legacy()
        with f.science_scope(), f.old.physical.source.previous.prior.previous.frozen.integrity_cache():
            decoder = f.old.model.strict.common.decoder
            catalog = copy.deepcopy(decoder.old.inputs()[1])
            value = dict(version=store.RUN_VERSION, technical_fake_only=False,
                         code_sha256=f.old.hashcode(), validator=f.old.pilot.validator_contract(),
                         physical_inputs=f.old.physical.physical_inputs(),
                         decoder_contract=decoder.contract(),
                         objective=dict(M0=f.old.pilot.model.M0, A0=f.old.pilot.model.A0,
                                        weights=[.5, .5], clamping=False),
                         planning_seed=7, budget_s=[120, 600, 1800],
                         collision_revision=f.post.correction.VERSION,
                         timing_profile=f.s.read(ROOT/'src/thesis/configs/case2_timing_profile_v1.json'),
                         storage=dict(policy=vars(store.Policy())),
                         native_modules=f.signature())
        # Freeze the JSON representation, including tuple-valued geometry
        # contracts, so a freshly read manifest compares exactly on restart.
        return json.loads(store.encode(value)), json.loads(store.encode(catalog))

    def validate(self, root, manifest):
        current, catalog = self.contract()
        if current != manifest['science'] or catalog != load(Path(root)/'assets/catalog.json'):
            raise ValueError('scientific_runtime_changed')

    def decode(self, root, attempt):
        f = legacy()
        with f.science_scope(), f.old.physical.source.previous.prior.previous.frozen.integrity_cache():
            return f.decode(attempt['raw'], 'ga')

    def worker(self, root):
        return NativeWorker(root)

    def materialize(self, root, attempt, encoded, result, history):
        f = legacy()
        n = attempt['n']
        work, slot = workdir(root, n), slotdir(root, n)
        with f.science_scope():
            if (slot/'summary.json').exists():
                row = load(slot/'summary.json')
                if row['genotype'] != attempt['raw']['genotype']:
                    raise ValueError('existing_summary_genotype')
            else:
                row = f.row_builder(dict(ga=history, random=[], base=[], rcp=[]))(
                    work, 'ga', n//4, n%4, encoded, result, time.perf_counter())
                row.update(execution_revision=VERSION, collision_check_revision=f.post.correction.VERSION)
                row.update(controller_wall_s=None,
                           wall_scope='Operational wall measured by run receipts; per-slot operational wall unavailable')
                put(slot/'summary.json', row)
            if encoded['admitted']:
                f.post.correction.validate_receipt(load(work/'collision_revision_receipt.json'),
                                                  encoded['candidate_sha256'])
            # Idempotent repair of local journal is allowed, never native work.
            journal = Journal(work/'journal')
            events = journal_events(work)
            if not any(e['kind'] == 'slot_sealed' for e in events):
                journal.write('slot_sealed', method='ga', generation=n//4,
                              index=n%4, summary_sha256=store.sha(slot/'summary.json'))
            put(work/'invocations/terminal/start.json', dict(method='ga'))
            put(work/'invocations/terminal/finish.json', dict(wall_s=0,
                scope='Eligibility receipt only; all operational wall charged by runner'))
        return {k: v for k, v in row.items() if k != 'artifacts'}

    def maintain(self, root, record):
        f = legacy()
        n = record['n']
        with f.science_scope():
            f.retain(workdir(root, n), 'ga', n//4, n%4)

    def verify(self, root, record):
        f = legacy()
        n = record['n']
        work, slot = workdir(root, n), slotdir(root, n)
        # FAST uses a batch retention receipt rather than legacy per-object
        # prune receipts. Its verifier checks kept bytes and exact namespace.
        with f.science_scope():
            projected = f.retain(work, 'ga', n//4, n%4)
        if {k: v for k, v in projected['row'].items() if k != 'artifacts'} != record['row']:
            raise ValueError('scientific_projection_changed')
        if record['encoding']['admitted']:
            receipt = load(work/'collision_revision_receipt.json')
            f.post.correction.validate_receipt(receipt, record['encoding']['candidate_sha256'])
        with f.science_scope():
            for cp in (slot/'evaluation').rglob('manifest.json'):
                header = f.s.read(cp)
                if header.get('schema') == 'case2_cycle_boundary_checkpoint_v2':
                    canonical, _, _ = f.old.physical.engine.HandoffHomePolicy().compile(record['encoding']['candidate'])
                    f.old.pilot.store.read(cp, header['payload']['identity'], canonical['schedule']['actions'])


class NativeWorker:
    def __init__(self, root):
        f = legacy()
        self.root = Path(root)
        self.proc = subprocess.Popen([sys.executable, '-B', __file__, '_worker',
            '--root', str(root), '--execute'], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, bufsize=1,
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        replace(self.root/'worker.json', dict(pid=self.proc.pid))
        self.current_work, self.tail = None, []
        f.Worker._read(self, 'ready')

    def evaluate(self, work, method, g, i):
        return legacy().Worker.evaluate(self, work, method, g, i)

    def _read(self, event):
        return legacy().Worker._read(self, event)

    def close(self):
        return legacy().Worker.close(self)


def physical_worker(root):
    root = Path(root).resolve()
    manifest = load(root/'manifest.json')
    if manifest['technical_fake_only']:
        raise ValueError('technical_root_cannot_execute_physics')
    f = legacy()
    Science().validate(root, manifest)
    print('\nWF20_FAST\t'+json.dumps(dict(event='ready')), flush=True)
    for line in sys.stdin:
        request = json.loads(line)
        g, i = request['g'], request['i']
        if request['method'] != 'ga' or not 0 <= g < 20 or not 0 <= i < 4:
            raise ValueError('worker_slot_scope')
        n = 4*g+i
        work, slot = workdir(root, n), slotdir(root, n)
        if Path(request['work']).resolve() != work or entry(root, 'records', n).exists():
            raise ValueError('worker_path_or_already_terminal')
        attempt = load(entry(root, 'attempts', n))
        dispatch = load(work/'dispatch.json')
        if dispatch['attempt_sha256'] != store.digest(attempt) or (work/'worker_started.json').exists():
            raise ValueError('single_dispatch_required')
        put(work/'worker_started.json', dict(n=n, pid=os.getpid()))
        try:
            with f.science_scope(), f.old.physical.source.previous.prior.previous.frozen.integrity_cache():
                encoded = load(slot/'encoding.json')
                policy = store.Policy(**manifest['science']['storage']['policy'])
                guard = store.Guard(work, policy)
                guard.check('evaluation')
                collector = f.post.correction.Collector()
                original_atomic, original_put = f.old.pilot.store._atomic, f.old.pilot.store._put

                def checked_atomic(path, data, *args, **kwargs):
                    guard.check('volumetric_write', len(data))
                    return original_atomic(path, data, *args, **kwargs)

                def checked_put(path, value):
                    guard.check('volumetric_write', len(f.old.pilot.store._encode(value)))
                    return original_put(path, value)

                with open(os.devnull, 'w') as quiet:
                    log = f.post.Log(work/'native.log', quiet)
                    try:
                        with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log), \
                             f.post.correction.scope(collector), \
                             patch.object(f.old.pilot.store, '_atomic', checked_atomic), \
                             patch.object(f.old.pilot.store, '_put', checked_put):
                            result = f.old.physical_once(work, 'ga', g, i, encoded['candidate'])
                    finally:
                        log.close()
                receipt = dict(collector.receipt(), candidate_sha256=encoded['candidate_sha256'],
                               execution_revision=VERSION)
                f.post.correction.validate_receipt(receipt, encoded['candidate_sha256'])
                put(work/'collision_revision_receipt.json', receipt)
                put(work/'physical_result.json', result)
            response = dict(event='result', ok=True)
        except store.StoragePause as error:
            put(work/'native_storage_pause.json', error.receipt)
            response = dict(event='result', ok=False, error='storage_pause_unknown_physical_outcome')
        except Exception as error:
            put(work/'worker_error.json', dict(type=type(error).__name__, message=str(error)))
            response = dict(event='result', ok=False, error=type(error).__name__)
        print('\nWF20_FAST\t'+json.dumps(response), flush=True)


def capacity(root, remaining, policy=None):
    policy = policy or CAPACITY
    location = Path(root).resolve()
    while not location.exists():
        location = location.parent
    free = shutil.disk_usage(location).free
    required = policy['reserve_bytes'] + policy['active_candidate_bytes']
    projected = remaining*policy['retained_per_slot_bytes'] + required
    return dict(free_bytes=free, required_bytes=required, remaining_slots=remaining,
                pass_check=free >= required, policy=policy,
                mode=CAPACITY_MODE, projected_completion_bytes=projected,
                projection_pass_check=free >= projected, projection_is_advisory=True,
                estimate_not_a_guarantee=True, hard_reservation=False)


def safe_new_root(root):
    root = Path(root).resolve()
    if root.exists() or root == ROOT or root in ROOT.parents:
        raise ValueError('fresh_independent_root_required')
    # Never nest inside an existing result/campaign, even a differently named one.
    for parent in root.parents:
        if any((parent/name).exists() for name in ('manifest.json', 'fast_manifest.json', 'snapshot.json')):
            raise ValueError('cannot_nest_in_existing_campaign')
    return root


def prepare(root, *, execute=False, backend=None, technical=False, capacity_policy=None):
    tick = time.perf_counter()
    if not execute:
        raise ValueError('explicit_prepare_required')
    backend = backend or Science()
    if technical != (not isinstance(backend, Science)):
        raise ValueError('technical_backend_identity')
    if not technical and capacity_policy is not None and capacity_policy != CAPACITY:
        raise ValueError('production_storage_reserve_must_remain_8_plus_4_GiB')
    root = safe_new_root(root)
    science, catalog = backend.contract()
    orders = [r['order_id'] for r in catalog['records']]
    if len(set(orders)) != len(orders) or not orders:
        raise ValueError('invalid_catalog')
    root.mkdir(parents=True)
    put(root/'assets/catalog.json', catalog)
    put(root/'assets/manifest.json', science)
    manifest = dict(version=VERSION, config=CONFIG, technical_fake_only=technical,
                    pins=local_pins(), science=science, orders=orders,
                    genotype_version=science['decoder_contract']['version'],
                    initial_rng=ga.state_json(random.Random(1707)),
                    assets_sha256={n: store.sha(root/'assets'/n) for n in ('manifest.json', 'catalog.json')},
                    capacity_policy=capacity_policy or CAPACITY,
                    capacity_mode=CAPACITY_MODE,
                    physics_resume=False, automatic_physical_retry=False,
                    source_campaign=None, imported_results=0,
                    adaptation='Case1 population 10 -> mandatory 4; Case2 normalized genes and order p=.2')
    put(root/'manifest.json', manifest)
    (root/'journal').mkdir()
    Journal(root/'journal').write('prepared', version=VERSION, planned=80)
    reconcile(root, *read_state(root)[1:])
    put(root/'capacity_at_prepare.json', capacity(root, 80, manifest['capacity_policy']))
    put(root/'runs/admission/finish.json', dict(wall_s=time.perf_counter()-tick, measured=True))
    return status(root)


def read_state(root, *, check_pins=True):
    root = Path(root).resolve()
    m = load(root/'manifest.json')
    if m['version'] != VERSION or m['config'] != CONFIG or m.get('capacity_mode') != CAPACITY_MODE:
        raise ValueError('campaign_version_or_config_changed')
    if not m['technical_fake_only'] and m['capacity_policy'] != CAPACITY:
        raise ValueError('production_storage_policy_changed')
    if check_pins and local_pins() != m['pins']:
        raise ValueError('implementation_changed')
    if m['source_campaign'] is not None or m['imported_results'] != 0:
        raise ValueError('historical_dependency_forbidden')
    for rel, digest in m['assets_sha256'].items():
        if store.sha(store.inside(root, 'assets/'+rel)) != digest:
            raise ValueError('frozen_assets_changed')
    attempts, records = [], []
    rng = m['initial_rng']
    for p in sorted((root/'attempts').glob('*.json')):
        a = load(p)
        n = len(attempts)
        if p != entry(root, 'attempts', n) or a['n'] != n or a['slot_id'] != ident(n) or n >= 80:
            raise ValueError('attempt_prefix')
        if a['rng_before'] != rng or a['manifest_sha256'] != store.sha(root/'manifest.json'):
            raise ValueError('rng_transaction_chain')
        ga.validate(a['raw']['genotype'], m['orders'], m['genotype_version'])
        rng = a['rng_after']
        attempts.append(a)
    for p in sorted((root/'records').glob('*.json')):
        r = load(p)
        n = len(records)
        if p != entry(root, 'records', n) or r['n'] != n or n >= len(attempts):
            raise ValueError('record_prefix')
        if r['attempt_sha256'] != store.digest(attempts[n]) or r['row']['slot_id'] != ident(n):
            raise ValueError('record_attempt_binding')
        validate_row(r['row'])
        if r['row']['genotype'] != attempts[n]['raw']['genotype']:
            raise ValueError('record_genotype_binding')
        records.append(r)
    if len(attempts) > len(records)+1:
        raise ValueError('multiple_pending_attempts')
    return m, attempts, records


def validate_row(row):
    if row['category'] == 'complete':
        if not ga.selectable(row) or any(type(row.get(k)) not in (int, float)
            or not math.isfinite(row[k]) for k in ('M', 'A')):
            raise ValueError('invalid_complete_metrics')
        expected = .5*row['M']/88.982300522 + .5*row['A']/1.286034758
        if abs(row['J']-expected) > 1e-12:
            raise ValueError('objective_changed')
    elif (row.get('complete') is not False or row.get('continuous_replay_PASS') is not False
          or any(row.get(k) is not None for k in ('J', 'M', 'A'))):
        raise ValueError('noncomplete_fitness_forbidden')


def journal_events(root):
    p = Path(root)/'journal/progress.jsonl'
    raw = p.read_bytes() if p.exists() else b''
    _, _, last = Journal._prefix(None, raw)
    if last and store.read(p.with_name('status.json'))['last_progress'] != last:
        raise ValueError('journal_status_mismatch')
    return [json.loads(line) for line in raw.splitlines()]


def checkpoint(attempts, records, initial):
    return dict(consumed=len(attempts), sealed=len(records),
                rng=attempts[-1]['rng_after'] if attempts else initial,
                last_record=store.digest(records[-1]) if records else None)


def reconcile(root, attempts, records):
    root = Path(root)
    journal = Journal(root/'journal')  # repairs only its own pending intent
    seen = {e['n']: e['record_sha256'] for e in journal_events(root) if e['kind'] == 'slot_committed'}
    for r in records:
        digest = store.sha(entry(root, 'records', r['n']))
        if r['n'] in seen and seen[r['n']] != digest:
            raise ValueError('journal_record_changed')
        if r['n'] not in seen:
            journal.write('slot_committed', n=r['n'], slot_id=ident(r['n']), record_sha256=digest)
    if set(seen)-set(range(len(records))):
        raise ValueError('journal_extra_records')
    replace(root/'checkpoint.json', checkpoint(attempts, records, load(root/'manifest.json')['initial_rng']))


def status(root):
    root = Path(root).resolve()
    m, attempts, records = read_state(root)
    pending_journal = (root/'journal/journal_pending.json').exists()
    events = [] if pending_journal else journal_events(root)
    committed = [e for e in events if e['kind'] == 'slot_committed']
    expected = checkpoint(attempts, records, m['initial_rng'])
    bookkeeping = (pending_journal or len(committed) != len(records)
                   or not (root/'checkpoint.json').exists()
                   or load(root/'checkpoint.json') != expected)
    for e in committed:
        if e['n'] >= len(records) or e['record_sha256'] != store.sha(entry(root, 'records', e['n'])):
            raise ValueError('journal_commit_binding')
    unknown = [str(p.parent.relative_to(root)) for p in root.glob('runs/*/start.json')
               if not p.with_name('finish.json').exists()]
    pending = attempts[len(records):]
    maintenance = [r['n'] for r in records if not (workdir(root, r['n'])/'maintenance_done.json').exists()]
    hashes = {str(p.relative_to(root)): store.sha(p) for p in sorted((root/'records').glob('*.json'))}
    final = load(root/'final_verification.json') if (root/'final_verification.json').exists() else {}
    return dict(version=VERSION, planned=80, consumed=len(attempts), sealed=len(records),
                pending=[a['slot_id'] for a in pending],
                uncertain_dispatch=bool(pending and (workdir(root, pending[0]['n'])/'dispatch.json').exists()),
                category_counts={k: sum(r['row']['category'] == k for r in records)
                                 for k in sorted({r['row']['category'] for r in records})},
                maintenance_pending=maintenance, bookkeeping_pending=bookkeeping,
                unknown_runs=unknown, halt=load(root/'halt.json') if (root/'halt.json').exists() else None,
                storage_pause=load(root/'storage_pause.json') if (root/'storage_pause.json').exists() else None,
                wall_s=sum(load(p)['wall_s'] for p in root.glob('runs/*/finish.json')),
                capacity=capacity(root, 80-len(records), m['capacity_policy']),
                campaign_complete=len(records) == 80,
                final_audit_verified=(final.get('status') == 'PASS' and len(records) == 80
                    and final.get('records_sha256') == hashes
                    and final.get('manifest_sha256') == store.sha(root/'manifest.json')
                    and not (unknown or pending or maintenance or bookkeeping)))


def make_workspace(root, n):
    work, slot = workdir(root, n), slotdir(root, n)
    work.mkdir(parents=True, exist_ok=True)
    slot.mkdir(parents=True, exist_ok=True)
    (work/'journal').mkdir(exist_ok=True)
    for name in ('manifest.json', 'catalog.json'):
        target = work/name
        if not target.exists():
            # A private copy, never an alias of a mutable scientific manifest.
            shutil.copyfile(Path(root)/'assets'/name, target)
        if store.sha(target) != store.sha(Path(root)/'assets'/name):
            raise ValueError('workspace_assets_changed')
    return work, slot


def seal(root, attempt, encoded, result, history, backend):
    n = attempt['n']
    row = backend.materialize(root, attempt, encoded, result, history)
    validate_row(row)
    record = dict(version=VERSION, n=n, row=row, encoding=encoded,
                  attempt_sha256=store.digest(attempt), administrative=False)
    put(entry(root, 'records', n), record)
    return record


def maintain(root, record, backend):
    work = workdir(root, record['n'])
    if (work/'maintenance_done.json').exists():
        if load(work/'maintenance_done.json')['record_sha256'] != store.digest(record):
            raise ValueError('maintenance_record_changed')
        return
    if not record['administrative']:
        backend.maintain(root, record)
    # Censored work is preserved verbatim. Never compact uncertain native work.
    put(work/'maintenance_done.json', dict(record_sha256=store.digest(record),
                                          administrative=record['administrative']))


def run(root, *, execute=False, through=19, max_hours=10, backend=None, fault=None):
    if not execute or not 0 <= through < 20 or not math.isfinite(max_hours) or max_hours <= 0:
        raise ValueError('explicit_valid_run_required')
    root = Path(root).resolve()
    backend = backend or Science()
    worker = None
    tick = time.perf_counter()
    with lock(root):
        m, attempts, records = read_state(root)
        if m['technical_fake_only'] != (not isinstance(backend, Science)):
            raise ValueError('technical_backend_identity')
        st = status(root)
        if st['unknown_runs'] or st['uncertain_dispatch'] or st['halt'] or st['maintenance_pending'] or st['bookkeeping_pending']:
            raise ValueError('recover_or_review_required')
        backend.validate(root, m)
        folder = root/'runs'/str(time.time_ns())
        put(folder/'start.json', dict(pid=os.getpid(), started_unix_s=time.time(), mode='run'))
        try:
            history = [r['row'] for r in records]
            for n in range(len(records), 4*(through+1)):
                if st['wall_s']+time.perf_counter()-tick >= 432000 or time.perf_counter()-tick >= max_hours*3600:
                    break
                disk = capacity(root, 80-len(records), m['capacity_policy'])
                if not disk['pass_check']:
                    replace(root/'storage_pause.json', dict(stage='before_reservation_or_resume', **disk))
                    break
                if (root/'storage_pause.json').exists():
                    # Preserve pause evidence, then clear only the derived marker.
                    put(root/'reviews'/f'storage_{time.time_ns()}.json', load(root/'storage_pause.json'))
                    (root/'storage_pause.json').unlink()
                if n == len(attempts):
                    before = attempts[-1]['rng_after'] if attempts else m['initial_rng']
                    parents = [r for r in history if r['generation'] == n//4-1]
                    raw, after = ga.propose(before, n//4, n%4, parents, m['orders'], m['genotype_version'])
                    attempt = dict(n=n, slot_id=ident(n), raw=raw, rng_before=before, rng_after=after,
                                   manifest_sha256=store.sha(root/'manifest.json'))
                    put(entry(root, 'attempts', n), attempt)  # RNG commit point
                    attempts.append(attempt)
                    replace(root/'checkpoint.json', checkpoint(attempts, records, m['initial_rng']))
                    if fault:
                        fault('after_reservation')
                attempt = attempts[n]
                work, slot = make_workspace(root, n)
                put(slot/'raw.json', attempt['raw'])
                if not (slot/'encoding.json').exists():
                    put(slot/'encoding_started.json', dict(attempt_sha256=store.digest(attempt)))
                    put(slot/'encoding.json', backend.decode(root, attempt))
                encoded = load(slot/'encoding.json')
                result = {}
                if encoded['admitted']:
                    if (work/'dispatch.json').exists():
                        raise ValueError('physical_redispatch_forbidden')
                    if worker is None:
                        worker = backend.worker(root)
                    if st['wall_s']+time.perf_counter()-tick >= 432000:
                        break
                    # Decoder output and worker startup may consume space after
                    # the first check. Pause BEFORE committing a dispatch marker:
                    # the same reserved proposal and RNG state remain resumable.
                    disk = capacity(root, 80-len(records), m['capacity_policy'])
                    if not disk['pass_check']:
                        replace(root/'storage_pause.json', dict(stage='before_dispatch',
                                                               slot_id=ident(n), **disk))
                        break
                    put(work/'dispatch.json', dict(attempt_sha256=store.digest(attempt)))
                    if fault:
                        fault('after_dispatch_marker')
                    result = worker.evaluate(work, 'ga', n//4, n%4)
                if fault:
                    fault('after_physical')
                record = seal(root, attempt, encoded, result, history, backend)
                if fault:
                    fault('after_record')
                maintain(root, record, backend)
                records.append(record)
                history.append(record['row'])
                Journal(root/'journal').write('slot_committed', n=n, slot_id=ident(n),
                                              record_sha256=store.sha(entry(root, 'records', n)))
                replace(root/'checkpoint.json', checkpoint(attempts, records, m['initial_rng']))
                print(json.dumps(dict(event='slot_committed', slot_id=ident(n),
                                      category=record['row']['category'], J=record['row'].get('J'))), flush=True)
                if record['row']['category'] == 'infrastructure_error':
                    raise ValueError('terminal_infrastructure_error_requires_review')
        except BaseException as error:
            replace(root/'halt.json', dict(type=type(error).__name__, message=str(error),
                n=n if 'n' in locals() else None, automatic_retry=False,
                worker_exit=worker.proc.poll() if worker is not None and hasattr(worker, 'proc') else None))
            raise
        finally:
            try:
                if worker is not None:
                    worker.close()
            finally:
                put(folder/'finish.json', dict(wall_s=time.perf_counter()-tick, measured=True))
    return status(root)


def recover(root, *, execute=False, acknowledge_interruption=False, backend=None):
    """Repair durable output/bookkeeping only. Never dispatch an evaluator."""
    if not execute:
        raise ValueError('explicit_recovery_required')
    root = Path(root).resolve()
    backend = backend or Science()
    with lock(root):
        m, attempts, records = read_state(root)
        if m['technical_fake_only'] != (not isinstance(backend, Science)):
            raise ValueError('technical_backend_identity')
        backend.validate(root, m)
        if (root/'worker.json').exists() and alive(load(root/'worker.json')['pid']):
            raise ValueError('native_worker_still_alive')
        for p in root.glob('runs/*/start.json'):
            if p.with_name('finish.json').exists():
                continue
            start = load(p)
            if alive(start['pid']) or not acknowledge_interruption:
                raise ValueError('interrupted_run_requires_explicit_review')
            put(p.with_name('finish.json'), dict(wall_s=max(0, time.time()-start['started_unix_s']),
                measured=False, accounting='conservative upper bound including idle until review'))
        history = [r['row'] for r in records]
        if len(attempts) > len(records):
            attempt = attempts[-1]
            work, slot = workdir(root, attempt['n']), slotdir(root, attempt['n'])
            if (work/'physical_result.json').exists():
                record = seal(root, attempt, load(slot/'encoding.json'),
                              load(work/'physical_result.json'), history, backend)
                records.append(record)
            elif (work/'dispatch.json').exists():
                raise ValueError('unknown_physical_outcome_requires_censor_no_retry')
            elif (slot/'encoding.json').exists() and not load(slot/'encoding.json')['admitted']:
                records.append(seal(root, attempt, load(slot/'encoding.json'), {}, history, backend))
            # Otherwise, reserved but never dispatched: run may continue the
            # same sealed proposal without advancing RNG or replacing its slot.
        for r in records:
            maintain(root, r, backend)
        reconcile(root, attempts, records)
        if (root/'halt.json').exists():
            if records and records[-1]['row']['category'] == 'infrastructure_error' and not acknowledge_interruption:
                raise ValueError('infrastructure_outcome_requires_acknowledgement')
            put(root/'reviews'/f'recovery_{time.time_ns()}.json', load(root/'halt.json'))
            (root/'halt.json').unlink()
    return status(root)


def censor(root, *, n, reason, execute=False, acknowledge_unknown=False, backend=None):
    """Explicit administrative closure; keep every native byte, J/M/A absent."""
    if not execute or not acknowledge_unknown or not reason.strip():
        raise ValueError('explicit_unknown_outcome_censor_required')
    root = Path(root).resolve()
    backend = backend or Science()
    with lock(root):
        m, attempts, records = read_state(root)
        if n != len(records) or len(attempts) != n+1:
            raise ValueError('only_current_pending_slot_can_be_censored')
        if (root/'worker.json').exists() and alive(load(root/'worker.json')['pid']):
            raise ValueError('native_worker_still_alive')
        if any(not p.with_name('finish.json').exists() for p in root.glob('runs/*/start.json')):
            raise ValueError('close_unknown_run_with_recover_first')
        work, slot = make_workspace(root, n)
        if (work/'physical_result.json').exists() or (slot/'summary.json').exists():
            raise ValueError('durable_terminal_output_must_be_recovered_not_censored')
        attempt = attempts[n]
        row = dict(slot_id=ident(n), method='ga', generation=n//4, index=n%4,
                   genotype=attempt['raw']['genotype'], category='infrastructure_error',
                   evaluation_status='administrative_censor_physical_outcome_unknown',
                   complete=False, continuous_replay_PASS=False, J=None, M=None, A=None,
                   reason=reason, record_kind='administrative_closure',
                   physics_executed=(slot/'physical_started.json').exists())
        record = dict(version=VERSION, n=n, row=row, encoding=None,
                      attempt_sha256=store.digest(attempt), administrative=True)
        put(entry(root, 'records', n), record)
        maintain(root, record, backend)
        records.append(record)
        reconcile(root, attempts, records)
        if (root/'halt.json').exists():
            put(root/'reviews'/f'censor_{time.time_ns()}.json', load(root/'halt.json'))
            (root/'halt.json').unlink()
    return status(root)


def finalize(root, *, execute=False, backend=None):
    if not execute:
        raise ValueError('explicit_finalization_required')
    root = Path(root).resolve()
    backend = backend or Science()
    with lock(root):
        m, attempts, records = read_state(root)
        st = status(root)
        if (len(records) != 80 or st['pending'] or st['unknown_runs'] or st['halt']
                or st['maintenance_pending'] or st['bookkeeping_pending']):
            raise ValueError('80_consolidated_slots_required')
        replace(root/'final_verification.json', dict(status='IN_PROGRESS'))
        before = m['initial_rng']
        history = []
        try:
            backend.validate(root, m)
            for n, (a, r) in enumerate(zip(attempts, records)):
                raw, after = ga.propose(before, n//4, n%4,
                    [row for row in history if row['generation'] == n//4-1], m['orders'], m['genotype_version'])
                if a['raw'] != raw or a['rng_after'] != after:
                    raise ValueError('proposal_or_rng_reconstruction_mismatch')
                validate_row(r['row'])
                if not r['administrative']:
                    backend.verify(root, r)
                elif r['row']['category'] != 'infrastructure_error':
                    raise ValueError('administrative_category_changed')
                history.append(r['row'])
                before = after
            result = dict(version=VERSION, status='PASS', records=80,
                          manifest_sha256=store.sha(root/'manifest.json'),
                          records_sha256={str(p.relative_to(root)): store.sha(p)
                                          for p in sorted((root/'records').glob('*.json'))},
                          verified_rng_reconstruction=True, source_campaign=None,
                          technical_fake_only=m['technical_fake_only'])
            replace(root/'final_verification.json', result)
        except BaseException:
            replace(root/'final_verification.json', dict(status='FAIL'))
            raise
    return result


def export(root, output, *, execute=False):
    if not execute:
        raise ValueError('explicit_export_required')
    root, output = Path(root).resolve(), Path(output).resolve()
    if output.exists() or output == root or root in output.parents or output in root.parents:
        raise ValueError('fresh_separate_export_required')
    with lock(root):
        m, attempts, records = read_state(root)
        if not status(root)['final_audit_verified']:
            raise ValueError('current_final_PASS_required')
        if not m['technical_fake_only']:
            Science().validate(root, m)
        output.mkdir(parents=True)
        rows = [r['row'] for r in records]
        put(output/'combined_rows.json', rows)
        keys = ('slot_id', 'generation', 'index', 'category', 'complete',
                'continuous_replay_PASS', 'J', 'M', 'A', 'reason')
        with (output/'slots_scientific.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            for row in rows:
                writer.writerow({k: json.dumps(row.get(k), ensure_ascii=False)
                                 if isinstance(row.get(k), (dict, list)) else row.get(k) for k in keys})
        best = None
        curve = []
        for n, row in enumerate(rows):
            if ga.selectable(row) and (best is None or row['J'] < best['J']):
                best = row
            curve.append(dict(evaluation=n+1, best_J=best['J'] if best else None,
                              best_slot=best['slot_id'] if best else None,
                              complete_count=sum(ga.selectable(r) for r in rows[:n+1])))
        put(output/'convergence.json', curve)
        put(output/'provenance.json', dict(version=VERSION, root=str(root), config=m['config'],
            source_campaign=None, imported_results=0, technical_fake_only=m['technical_fake_only'],
            final_verification=load(root/'final_verification.json'),
            manifest_sha256=store.sha(root/'manifest.json'),
            files_sha256={p.name: store.sha(p) for p in output.iterdir() if p.is_file()}))
    return dict(output=str(output), rows=80)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('prepare', 'run', 'status', 'recover', 'censor', 'finalize', 'export', '_worker'))
    parser.add_argument('--root', type=Path, default=DEFAULT)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--through', type=int, default=19)
    parser.add_argument('--max-hours', type=float, default=10)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--slot', type=int)
    parser.add_argument('--reason', default='')
    parser.add_argument('--acknowledge-unknown', action='store_true')
    args = parser.parse_args()
    if args.mode == 'status':
        value = status(args.root)
    elif args.mode == 'prepare':
        value = prepare(args.root, execute=args.execute)
    elif args.mode == 'run':
        value = run(args.root, execute=args.execute, through=args.through, max_hours=args.max_hours)
    elif args.mode == 'recover':
        value = recover(args.root, execute=args.execute, acknowledge_interruption=args.acknowledge_unknown)
    elif args.mode == 'censor':
        if args.slot is None:
            parser.error('--slot must be the global index 0..79')
        value = censor(args.root, n=args.slot, reason=args.reason, execute=args.execute,
                       acknowledge_unknown=args.acknowledge_unknown)
    elif args.mode == 'finalize':
        value = finalize(args.root, execute=args.execute)
    elif args.mode == 'export':
        if args.output is None:
            parser.error('--output is required')
        value = export(args.root, args.output, execute=args.execute)
    else:
        if not args.execute:
            parser.error('--execute required')
        physical_worker(args.root)
        return
    print(json.dumps(value, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
