"""Read-only reconciliation proposal. No apply, retry, evaluator or API entry point."""
import argparse
import hashlib
import json
import math
from pathlib import Path

VERSION = "WF20_second_native_fault_plan_v1"
SLOT = Path("random/generation_003/slot_000")
INVOCATION = "1793972070361793400"

def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()

def load(path):
    value = json.loads(Path(path).read_bytes())
    if isinstance(value, dict) and {"payload", "sha256"} <= value.keys():
        if digest(value["payload"]) != value["sha256"]:
            raise ValueError("invalid_seal:" + str(path))
        return value["payload"]
    return value

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def proposal(root, event):
    root = Path(root).resolve()
    if event["PID"] != 27916 or event["record_id"] != 248425 or event["exception"] != "0xC0000005" or event["module"] != "pybullet.cp310-win_amd64.pyd":
        raise ValueError("explicit_second_fault_evidence_required")
    if event.get("clock_changes_in_window") is not False:
        raise ValueError("clock_continuity_not_qualified")
    slot = root / SLOT
    inv = root / "invocations" / INVOCATION
    start = load(inv / "start.json")
    if start["method"] != "random":
        raise ValueError("wrong_invocation")
    elapsed = event["fault_event_unix_s"] - start["started_unix_s"]
    if not 0 < elapsed < 1800:
        raise ValueError("unexpected_fault_interval")
    charge = math.ceil(elapsed) + 1
    native = slot / "evaluation/0000_644ffd7736a0"
    manifest = load(root / "ncr1/manifest.json")
    reservation = load(root / "ncr1/retry_reserved.json")
    encoded = load(slot / "encoding.json")
    if not (reservation["maximum_new_calls"] == manifest["maximum_retry_calls"] == 1
            and reservation["new_proposals"] == 0
            and reservation["candidate_sha256"] == manifest["candidate_sha256"] == encoded["candidate_sha256"]
            and digest(encoded["candidate"]) == manifest["candidate_sha256"]
            and digest(encoded["genotype"]) == manifest["genotype_sha256"]):
        raise ValueError("retry_identity_or_budget")
    state = load(slot / "evaluation/state.json")
    if state.get("finished") or state.get("active") is None or load(slot / "evaluation/results.json")["rows"]:
        raise ValueError("terminal_or_unexpected_state_requires_different_review")
    for path in (slot / "summary.json", slot / "physical_receipt.json", native / "compact_000.json"):
        if path.exists():
            raise ValueError("possible_terminal_output_requires_review")
    last = load(native / "session_000/status.json")["last_progress"]
    if last["scope"] != "P3" or "'candidate_rank': 8" not in last["message"]:
        raise ValueError("unexpected_failure_boundary")
    if json.loads((native / "session_000/progress.jsonl").read_bytes().splitlines()[-1]) != last:
        raise ValueError("journal_status_mismatch")
    if last["cost"]["wall_time_s"] > charge:
        raise ValueError("observed_work_exceeds_charge")
    # The core starts its perf_counter BEFORE publishing start.json.
    # Reservation precedes entry into that core and bounds its unrecorded prefix.
    reservation_start = reservation["started_unix_s"]
    if not reservation_start <= start["started_unix_s"]:
        raise ValueError("reservation_must_precede_core_entry")
    global_charge = math.ceil(event["fault_event_unix_s"] - reservation_start) + 1
    # The same legacy issue affects the first fault's 164s administrative closure.
    # Preserve that receipt; propose only an additional adjustment, never rewrite it.
    first = load(root / "ncr1/original_attempt.json")
    first_event = first["event"]
    intent_path = root / "ncr1/original_controller/g03_intent.json"
    intent_start = load(intent_path)["started_unix_s"]
    first_start = load(root / "invocations" / first_event["invocation"] / "start.json")["started_unix_s"]
    if first_event.get("clock_changes_in_window") is not False or not intent_start <= first_start:
        raise ValueError("first_fault_prefix_requires_review")
    first_upper = math.ceil(first_event["fault_event_unix_s"] - intent_start) + 1
    first_receipt = root / "invocations" / first_event["invocation"] / "finish.json"
    already_charged = load(first_receipt)["wall_s"]
    if already_charged != manifest["charged_lost_invocation_wall_s"]:
        raise ValueError("first_fault_charge_binding")
    supplement = max(0, first_upper - already_charged)
    receipt = dict(record_kind="administrative_second_native_fault_closure",
                   wall_s=global_charge, wall_exact=False, measured_receipt=False, upper_bound=True,
                   fault_record_id=248425, slot_id="random/g3/s0", new_proposals=0,
                   physical_result=None, retry_exhausted=True)
    adjustment = dict(record_kind="administrative_first_fault_prefix_adjustment", wall_s=supplement,
                      original_receipt_sha256=sha(first_receipt), event_record_id=247999,
                      measured_receipt=False, upper_bound=True, physical_result=None, new_proposals=0)
    adjustment_path = root / "invocations/admin_first_fault_prefix_247999/finish.json"
    if adjustment_path.exists() and load(adjustment_path) != adjustment:
        raise ValueError("conflicting_existing_prefix_adjustment")
    first_additional = 0 if adjustment_path.exists() else supplement
    finish = inv / "finish.json"
    if finish.exists() and load(finish) != receipt:
        raise ValueError("existing_finish_must_never_be_overwritten")
    references = [
        inv / "start.json", root / "ncr1/manifest.json", root / "ncr1/retry_reserved.json",
        slot / "raw.json", slot / "encoding.json", slot / "evaluation_started.json",
        slot / "physical_started.json", slot / "evaluation/state.json", slot / "evaluation/results.json",
        native / "session_000/progress.jsonl", native / "session_000/status.json",
        native / "checkpoint_v2/manifest.json", intent_path, first_receipt, root / "ncr1/original_attempt.json",
    ]
    finishes = list((root / "invocations").glob("*/finish.json"))
    accounted_global = sum(load(p)["wall_s"] for p in finishes)
    additional = (0 if finish.exists() else global_charge) + first_additional
    if accounted_global + additional >= 432000:
        raise ValueError("global_budget_exhausted_keep_blocked")
    return dict(version=VERSION, proposal_only=True, executable=False,
                currently_accounted_global_wall_s=accounted_global,
                proposed_additional_global_wall_s=additional,
                proposed_global_wall_s=accounted_global + additional, global_limit_s=432000,
                root=str(root), invocation=INVOCATION, slot_id="random/g3/s0",
                event=event, event_digest=digest(event), elapsed_invocation_to_event_s=elapsed,
                invocation_start_to_fault_upper_s=charge, charged_wall_upper_s=global_charge,
                global_bound_basis="reservation-to-fault, including unknown pre-start core verification; conservative overcharge",
                additional_charge_if_applied_s=0 if finish.exists() else global_charge,
                first_fault_global_upper_s=first_upper,
                first_fault_supplement_proposal=dict(receipt=adjustment, additional_charge_if_applied_s=first_additional,
                    replace_existing_receipt=False, idempotency_key="WF20_first_fault_prefix_adjustment_247999"),
                accounting_warning="187s and the legacy 164s bound only the recorded start-to-fault spans, not the earlier core timer. Keep legacy receipt immutable and reconcile its prefix by a separate once-only adjustment.",
                original_lost_attempt_charge_s=manifest["charged_lost_invocation_wall_s"],
                proposed_finish=receipt, proposal_consumed_once=True, new_proposals=0,
                effective_fitness=None, feasibility=None, physical_impossibility=None,
                seal_physical_result=False, resume_allowed=False, retry_exhausted=True,
                preconditions={str(p.relative_to(root)): sha(p) for p in references + finishes},
                preservation="Keep both attempts, claim, reservation, source roots, checkpoint objects and all historical summaries unchanged.",
                proposed_actions=[
                    "Snapshot second-attempt evidence and Windows event outside the campaign before applying anything.",
                    "Require no live writer; revalidate preconditions and clock evidence.",
                    "Publish the administrative invocation finish once, never overwrite a differing receipt.",
                    "Review and publish the first-fault prefix supplement once under its idempotency key; never add 164 twice.",
                    "Append an administrative fault event without a physical slot summary or scientific fitness.",
                    "Restore a versioned stop fence without overwriting any preexisting fence.",
                    "Keep the campaign blocked; no simulation, third attempt or automatic continuation."
                ])

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--event", type=Path, required=True)
    a = p.parse_args()
    print(json.dumps(proposal(a.root, load(a.event)), indent=2))

if __name__ == "__main__":
    main()
