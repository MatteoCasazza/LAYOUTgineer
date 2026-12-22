"""Batch read-only audit of closed historical slots; original writers for all other slots.

No persistent verification cache. No deletion on the closed-history path.
Global journals are checked at both ends and must be byte-identical, including
their namespace and invocation receipts. Each pack still uses the full verifier.
Caller must hold the original exclusive campaign writer lock.
"""
import hashlib
import json
from pathlib import Path
from thesis.experiments import wf20_maintenance_optimized_v1 as previous
from thesis.experiments.wf20_compact_schema_v2 import sealed, read, sha, inside, RUN_VERSION

VERSION_OPT = "WF20_closed_history_maintenance_v3"

def global_snapshot(root):
    root = Path(root).resolve()
    pending, journals = previous.journal_paths(root)
    if pending:
        raise ValueError("pending_journal")
    snapshot = {"manifest.json": sha(root / "manifest.json")}
    seals = set()
    for journal in journals:
        if "api_sessions" in journal.parts:
            continue  # API receipts are checked by the unmodified campaign verifier.
        raw = journal.read_bytes()
        _, _, last = previous.journal_prefix(raw)
        status_path = journal.with_name("status.json")
        status_raw = status_path.read_bytes()
        if last != json.loads(status_raw)["last_progress"]:
            raise ValueError("journal_changed")
        snapshot[journal.relative_to(root).as_posix()] = hashlib.sha256(raw).hexdigest()
        snapshot[status_path.relative_to(root).as_posix()] = hashlib.sha256(status_raw).hexdigest()
        if journal == root / "journal/progress.jsonl":
            for event in map(json.loads, raw.splitlines()):
                if event.get("kind") == "slot_sealed":
                    seals.add((event.get("method"), event.get("generation"), event.get("index"), event.get("summary_sha256")))
    if "journal/progress.jsonl" not in snapshot:
        raise ValueError("slot_journal_required")
    for start in root.glob("invocations/*/start.json"):
        finish = start.with_name("finish.json")
        if not finish.exists():
            raise ValueError("active_or_uncertain_invocation")
        for path in (start, finish):
            snapshot[path.relative_to(root).as_posix()] = sha(path)
    return snapshot, seals

def local_closed_check(root, slot, seals):
    root, slot = Path(root).resolve(), Path(slot).resolve()
    inside(root, slot.relative_to(root))
    if sealed(root / "manifest.json")["version"] != RUN_VERSION:
        raise ValueError("historical_root_forbidden")
    row = sealed(slot / "summary.json")
    if slot != root / row["method"] / f"generation_{row['generation']:03d}" / f"slot_{row['index']:03d}":
        raise ValueError("slot_path")
    if not 0 <= row["generation"] < 20 or not 0 <= row["index"] < 4:
        raise ValueError("slot_index")
    if (row["method"], row["generation"], row["index"], sha(slot / "summary.json")) not in seals:
        raise ValueError("slot_journal_binding")
    if row.get("category") == "infrastructure_error" or row.get("record_kind") == "administrative_closure" or row.get("evaluation_status") in ("execution_interrupted", "interrupted_unknown"):
        raise ValueError("uncertain_not_eligible")
    for path in (slot / "evaluation").glob("state.json"):
        state = read(path)
        if state.get("active") is not None or not state.get("finished"):
            raise ValueError("native_not_terminal")
    if any(p.name.endswith(".tmp") for p in slot.rglob("*") if p.is_file()):
        raise ValueError("unsealed_temporary_file")
    return row

def closed_history(root, slots):
    """Pure audit: all checks retained; successful result only after end revalidation."""
    root = Path(root).resolve()
    with previous.journal_cache():
        before, seals = global_snapshot(root)
        result = []
        for slot in slots:
            slot = Path(slot).resolve()
            row = local_closed_check(root, slot, seals)
            pack = root / "compact_storage" / slot.relative_to(root)
            # Never accept pruned.json alone. The original verifier checks every
            # object absence, intent, done receipt, retained hash and numerical proof.
            previous.verify_pack(root, slot, check_objects=True)
            if not (pack / "pruned.json").exists():
                raise ValueError("closed_history_requires_complete_pruning")
            sealed(pack / "pruned.json")
            result.append(row["slot_id"])
        after, after_seals = global_snapshot(root)
        if before != after or seals != after_seals:
            raise ValueError("global_state_changed_during_read_only_audit")
        return result

def maintain(root, *, fault=None, guard=None):
    import world_campaign_20x4_compact_storage_v2 as campaign
    root = Path(root).resolve()
    manifest = campaign.verify(root)
    done, closed, pending = [], [], []
    with campaign.identity(), campaign.compact_access(root):
        for method in campaign.old.METHODS:
            for row in campaign.old.rows(root, method):
                if row["category"] == "infrastructure_error" or row.get("record_kind") == "administrative_closure":
                    continue
                slot = campaign.old.directory(root, method, row["generation"], row["index"])
                pack = root / "compact_storage" / slot.relative_to(root)
                if manifest["storage"]["pruning_enabled"] and (pack / "commit.json").exists() and (pack / "pruned.json").exists():
                    closed.append(slot)
                else:
                    pending.append((slot, row))
        # Only read-only closed work is batched. New writes and deletion retain
        # all original per-unlink checks, ordering, fsync and recovery semantics.
        done.extend(closed_history(root, closed))
        for slot, row in pending:
            proof = campaign.old.proof(root, row) if row["complete"] else None
            previous.build(root, slot, proof=proof, guard=guard, policy=campaign.policy(root), fault=fault)
            if manifest["storage"]["pruning_enabled"]:
                previous.prune(root, slot, enabled=True, fault=fault)
            done.append(row["slot_id"])
    # Preserve the original method/generation order of the returned identifiers.
    return sorted(done, key=lambda v: (campaign.old.METHODS.index(v.split("/")[0]), int(v.split("/g")[1].split("/")[0]), int(v.rsplit("s", 1)[1])))
