"""A-only HTTP diagnostic. No image, schema, B-E, campaign or physics."""
import argparse
import base64
import copy
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import re
import sys
import time
import uuid
from contextlib import contextmanager
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[2]
VERSION = "case2_http400_A_only_v1"
STEPS = "A"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def encoded(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode()


def read(path):
    return json.loads(Path(path).read_bytes())


def save(path, value):
    path = Path(path)
    if path.exists():
        raise ValueError("immutable_file_already_exists")
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = encoded(value)
    tmp = path.with_name(path.name + "." + uuid.uuid4().hex + ".tmp")
    with tmp.open("xb") as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(tmp, path)


def seal(path, value):
    save(path, {"payload": value, "sha256": digest(encoded(value))})


def unseal(path):
    value = read(path)
    if digest(encoded(value["payload"])) != value["sha256"]:
        raise ValueError("receipt_integrity")
    return value["payload"]


def safe(value, secret=None):
    if isinstance(value, dict):
        return {k: ("[REDACTED]" if k.lower() in {"authorization", "api_key", "apikey", "x-goog-api-key", "access_token"} else safe(v, secret)) for k, v in value.items()}
    if isinstance(value, list):
        return [safe(v, secret) for v in value]
    if isinstance(value, str):
        if secret:
            value = value.replace(secret, "[REDACTED]")
        value = re.sub(r"(?i)([?&](?:key|api_key|access_token)=)[^\s&\"']+", r"\1[REDACTED]", value)
        return re.sub(r"AIza[A-Za-z0-9_-]{20,}", "[REDACTED]", value)
    return value


def redacted_payload(value):
    value = copy.deepcopy(value)
    def walk(v):
        if isinstance(v, dict):
            for k in ("data_base64", "data"):
                if k in v and isinstance(v[k], str) and ("mime_type" in v or "mimeType" in v):
                    raw = base64.b64decode(v.pop(k))
                    v["image_omitted"] = {"bytes": len(raw), "sha256": digest(raw)}
            for child in list(v.values()): walk(child)
        elif isinstance(v, list):
            for child in v: walk(child)
    walk(value)
    return safe(value)


def matrix(base, rcp):
    if base["model"] != rcp["model"]:
        raise ValueError("model_mismatch")
    settings = {k: base["config"][k] for k in ("temperature", "seed")}
    if any(rcp["config"][k] != v for k, v in settings.items()):
        raise ValueError("settings_mismatch")
    images = [p for p in base["contents"] if "inline_data" in p]
    if images != [p for p in rcp["contents"] if "inline_data" in p] or len(images) != 1:
        raise ValueError("image_mismatch")
    a = {"model": base["model"], "contents": [{"text": "Return OK."}], "config": settings}
    b = copy.deepcopy(a); b["contents"] += copy.deepcopy(images)
    c = copy.deepcopy(b); c["contents"][0]["text"] = 'Return {"ok": true}.'
    c["config"].update(responseMimeType="application/json", responseSchema={"type": "object", "properties": {"ok": {"type": "boolean"}}, "required": ["ok"]})
    return dict(zip(STEPS, (a, b, c, copy.deepcopy(base), copy.deepcopy(rcp))))


def kwargs(payload):
    if (set(payload) != {"model", "contents", "config"}
            or payload["contents"] != [{"text": "Return OK."}]
            or set(payload["config"]) != {"temperature", "seed"}):
        raise ValueError("A_only_text_no_image_no_schema")
    from google.genai import types
    parts = []
    for part in payload["contents"]:
        if "text" in part: parts.append(part["text"])
        else:
            blob = part["inline_data"]
            parts.append(types.Part.from_bytes(data=base64.b64decode(blob["data_base64"], validate=True), mime_type=blob["mime_type"]))
    return {"model": payload["model"], "contents": parts, "config": types.GenerateContentConfig(**copy.deepcopy(payload["config"]))}


def sdk_call(payload, *, secret, transport=None):
    """Capture actual SDK HTTP body; never capture headers or URL query."""
    import httpx
    from google import genai
    from google.genai import types
    calls = []
    def request_hook(request):
        if calls: raise RuntimeError("unexpected_internal_retry")
        raw = request.read()
        u = urlsplit(str(request.url))
        body = json.loads(raw)
        calls.append({"endpoint": {"method": request.method, "origin": u.scheme + "://" + u.netloc, "path": u.path}, "wire_bytes": len(raw), "wire_sha256": digest(raw), "wire_json_sha256": digest(encoded(body)), "wire_redacted": redacted_payload(body)})
    def response_hook(response):
        raw = response.read()
        try: body = json.loads(raw)
        except (ValueError, UnicodeError): body = {"non_json_body": raw.decode("utf-8", errors="replace")}
        calls[-1]["status"] = response.status_code
        if response.status_code >= 400:
            calls[-1]["error_body"] = safe(body, secret)
        else:
            calls[-1]["response_sha256"] = digest(raw)
            calls[-1]["usage"] = body.get("usageMetadata") if isinstance(body, dict) else None
            calls[-1]["finish_reasons"] = [v.get("finishReason") for v in body.get("candidates", [])] if isinstance(body, dict) else []
    client_args = {"event_hooks": {"request": [request_hook], "response": [response_hook]}}
    if transport is not None: client_args["transport"] = transport
    started = time.perf_counter()
    exception = None
    try:
        with genai.Client(api_key=secret, http_options=types.HttpOptions(timeout=60000, retry_options=types.HttpRetryOptions(attempts=1), client_args=client_args)) as client:
            client.models.generate_content(**kwargs(payload))
    except Exception as exc:
        exception = type(exc).__name__  # no exception string: may contain credentials/URLs
    result = calls[0] if calls else {"status": None}
    result.update(wall_s=time.perf_counter()-started, exception_type=exception, transport_requests=len(calls), sdk_version=importlib.metadata.version("google-genai"))
    return safe(result, secret)


@contextmanager
def lock(root):
    with (root/"execution.lock").open("a+b") as stream:
        stream.seek(0, 2)
        if not stream.tell(): stream.write(b"0"); stream.flush()
        stream.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        try: yield
        finally:
            stream.seek(0)
            if os.name == "nt": msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else: fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


def create(root, payloads, *, provenance=None, technical=False):
    root = Path(root).resolve()
    for name in ("final1", "final2", "final2_smoke"):
        protected = ROOT/"results/case2"/name
        if root == protected or protected in root.parents: raise ValueError("protected_root")
    if root.exists(): raise ValueError("fresh_diagnostic_root_required")
    if set(payloads) != {"A"}: raise ValueError("A_only_request")
    kwargs(payloads["A"])
    root.mkdir(parents=True)
    hashes = {}
    for name, payload in payloads.items():
        path = root/"requests"/(name+".json")
        save(path, payload); hashes[name] = digest(path.read_bytes())
        save(root/"redacted"/(name+".json"), redacted_payload(payload))
    manifest = {"version": VERSION, "steps": list(STEPS), "request_hashes": hashes, "logical_cap": 1, "attempt_cap_per_step": 2, "transport_cap": 2, "retry_only_status": 503, "retry_delay_s": 2, "timeout_ms": 60000, "SDK_internal_attempts": 1, "SDK_version": importlib.metadata.version("google-genai"), "script_sha256": digest(Path(__file__).read_bytes()), "technical_fake_only": technical, "provenance": provenance or {}, "stop": "first non-2xx after bounded 503 retry; no automatic recovery of ambiguous send"}
    seal(root/"manifest.json", manifest)
    return manifest


def verify(root):
    root = Path(root).resolve(); m = unseal(root/"manifest.json")
    if m["version"] != VERSION or m["steps"] != list(STEPS) or m["logical_cap"] != 1 or m["transport_cap"] != 2 or m["attempt_cap_per_step"] != 2: raise ValueError("invalid_caps")
    if m["script_sha256"] != digest(Path(__file__).read_bytes()): raise ValueError("diagnostic_code_changed")
    if m["SDK_version"] != importlib.metadata.version("google-genai"): raise ValueError("SDK_version_changed")
    if set(m["request_hashes"]) != {"A"}: raise ValueError("A_only_request")
    kwargs(read(root/"requests/A.json"))
    for name, expected in m["request_hashes"].items():
        if digest((root/"requests"/(name+".json")).read_bytes()) != expected: raise ValueError("request_integrity")
    for name in STEPS:
        directory = root/name
        request_hash = m["request_hashes"][name]
        for path in directory.glob("*_intent.json"):
            v = unseal(path)
            if v.get("step") != name or v.get("request_sha256") != request_hash or v.get("attempt") not in range(2): raise ValueError("attempt_intent_binding")
        receipts = sorted(directory.glob("*_receipt.json"))
        if len(receipts) > 2: raise ValueError("attempt_cap_exceeded")
        for path in receipts:
            v = unseal(path)
            if v.get("step") != name or v.get("request_sha256") != request_hash or v.get("attempt") not in range(2): raise ValueError("receipt_binding")
            unseal(path.with_name(path.name.replace("_receipt", "_intent")))
        if (directory/"result.json").exists():
            v = unseal(directory/"result.json")
            if not receipts: raise ValueError("summary_without_receipt")
            last = unseal(receipts[-1])
            if any(v.get(k) != value for k, value in last.items()): raise ValueError("summary_receipt_mismatch")
    for path, expected in m["provenance"].get("source_sha256", {}).items():
        if digest((ROOT/path).read_bytes()) != expected: raise ValueError("historical_source_changed")
    return m


def run(root, sender, *, technical=False, sleep=time.sleep, after_send=None):
    root = Path(root).resolve()
    with lock(root):
        m = verify(root)
        if m["technical_fake_only"] != technical: raise ValueError("fake_live_separation")
        previous = None
        for name in m["steps"]:
            directory = root/name
            step = directory/"result.json"
            if step.exists():
                result = unseal(step)
            else:
                request_hash = m["request_hashes"][name]
                intent = directory/"intent.json"
                if not intent.exists(): seal(intent, {"step": name, "request_sha256": request_hash})
                if unseal(intent) != {"step": name, "request_sha256": request_hash}: raise ValueError("intent_integrity")
                for attempt in range(m["attempt_cap_per_step"]):
                    prefix = directory/("attempt_%03d" % attempt)
                    receipt = Path(str(prefix)+"_receipt.json")
                    send_intent = Path(str(prefix)+"_intent.json")
                    if receipt.exists():
                        if not send_intent.exists(): raise ValueError("receipt_without_intent")
                        result = unseal(receipt)
                        if result["request_sha256"] != request_hash or result["attempt"] != attempt: raise ValueError("receipt_binding")
                    else:
                        if send_intent.exists():
                            return {"state": "indeterminate_transport_interruption", "step": name, "attempt": attempt, "automatic_resend": False}
                        seal(send_intent, {"step": name, "attempt": attempt, "request_sha256": request_hash, "may_reach_API": True})
                        result = sender(read(root/"requests"/(name+".json")))
                        result.update(step=name, attempt=attempt, request_sha256=request_hash)
                        if after_send: after_send()
                        seal(receipt, result)
                    if result.get("status") != 503 or attempt+1 == m["attempt_cap_per_step"]: break
                    sleep(m["retry_delay_s"])
                result = {**result, "previous_success": previous, "interpretation": "HTTP result only; no physical or schema-validity conclusion from timeout/503"}
                seal(step, result)
            if not (200 <= (result.get("status") or 0) < 300):
                return {"state": "stopped", "step": name, "status": result.get("status"), "previous_success": previous, "logical_consumed": STEPS.index(name)+1}
            previous = name
        return {"state": "completed", "logical_consumed": 1}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("command", choices=["resume", "verify"])
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--execute", action="store_true")
    args = p.parse_args()
    try:
        verify(args.root)
        if args.command == "verify": print(json.dumps({"integrity": "PASS", "real_API_calls": 0})); return
        if not args.execute: raise ValueError("explicit_execute_required")
        if "GEMINI_API" not in os.environ: raise ValueError("credential_absent_no_calls")
        # Read only for SDK authentication at execution; never serialize env, auth or headers.
        result = run(args.root, lambda payload: sdk_call(payload, secret=os.environ["GEMINI_API"]))
        print(json.dumps(result, sort_keys=True))
    except Exception as exc:
        print(json.dumps({"state": "diagnostic_error", "type": type(exc).__name__}))
        sys.exit(1)


if __name__ == "__main__": main()
