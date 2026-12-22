"""Explicit, read-only resource resolution. No historical loader is patched.

Configuration precedence: explicit roots > category environment > JSON roots >
checkout defaults. Relative JSON paths are anchored to the JSON file, never CWD.
Resource IDs and reference hashes remain distinct from physical file locations.
"""
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path, PureWindowsPath
from types import MappingProxyType


DEFAULTS = {
    "config": "src/thesis/configs", "robots": "src/thesis/models/robots",
    "meshes": "src/thesis/models/robots", "cad": "assets",
    "benchmark": "assets", "inputs": "results", "outputs": "outputs",
    "fixtures": "tests/fixtures", "external": "external", "source": ".",
}


class ResourceError(ValueError):
    """Configuration, identity or resource availability failure; not infeasibility."""


def _absolute(value, label):
    if not isinstance(value, (str, os.PathLike)) or not str(value):
        raise ResourceError(f"{label} must be a nonempty path")
    result = Path(value).expanduser()
    if not result.is_absolute():
        raise ResourceError(f"{label} must be absolute (no working-directory lookup): {value}")
    return result.resolve()


def _child(root, relative):
    value = str(relative)
    win = PureWindowsPath(value)
    if not value or Path(value).is_absolute() or win.drive or win.root or ".." in value.replace("\\", "/").split("/"):
        raise ResourceError(f"Expected a relative resource path without traversal: {value}")
    result = (root / value).resolve()
    if not result.is_relative_to(root):
        raise ResourceError(f"Resource escapes configured root: {value}")
    return result


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


@dataclass(frozen=True)
class ResourceReceipt:
    resource_id: str
    path: Path
    sha256: str
    reference_sha256: str
    provenance: str


class ResourceManager:
    """Checkout resource boundary; no Downloads/original-project fallback.

    This is not a checkpoint migration API. Do not feed relocated path receipts
    into old absolute-path identity dictionaries or reinterpret old pins.
    """
    def __init__(self, *, project_root=None, config_file=None, roots=None,
                 manifest=None, environ=None):
        env = dict(os.environ if environ is None else environ)
        self.project_root = _absolute(project_root or env.get("LAYOUTGINEER_ROOT") or
                                      Path(__file__).resolve().parents[2], "project_root")
        cfg_path = config_file or env.get("LAYOUTGINEER_RESOURCE_CONFIG")
        cfg = {}
        anchor = self.project_root
        if cfg_path:
            cfg_path = _absolute(cfg_path, "resource config")
            try:
                cfg = json.loads(cfg_path.read_text(encoding="utf-8-sig"))
            except (OSError, ValueError) as exc:
                raise ResourceError(f"Cannot read resource config: {cfg_path}") from exc
            anchor = cfg_path.parent
        if not isinstance(cfg, dict) or set(cfg) - {"schema", "roots", "files", "cad_python"} or cfg.get("schema", 1) != 1:
            raise ResourceError("Unsupported resource config schema/keys")
        configured = cfg.get("roots", {})
        explicit = dict(roots or {})
        if not isinstance(configured, dict) or (set(configured) | set(explicit)) - set(DEFAULTS):
            raise ResourceError("Unknown resource root category")
        resolved = {}
        for name, default in DEFAULTS.items():
            variable = "LAYOUTGINEER_" + name.upper() + "_ROOT"
            if name in explicit:
                value = _absolute(explicit[name], name)
            elif variable in env:
                value = _absolute(env[variable], variable)
            elif name in configured:
                if not isinstance(configured[name], str) or not configured[name]:
                    raise ResourceError(f"Invalid root path: {name}")
                value = Path(configured[name]).expanduser()
                value = (anchor / value).resolve() if not value.is_absolute() else value.resolve()
            else:
                value = (self.project_root / default).resolve()
            resolved[name] = value
        self.roots = MappingProxyType(resolved)
        self._files = cfg.get("files", {})
        if not isinstance(self._files, dict):
            raise ResourceError("files must be a mapping of resource IDs to paths")
        self._file_anchor = anchor
        self._env = env
        self._cad_python = cfg.get("cad_python")
        manifest_path = _absolute(manifest, "manifest") if manifest else self.project_root / "config/resources.manifest.json"
        try:
            payload = json.loads(manifest_path.read_text(encoding="utf-8-sig"))
            if payload["schema"] != 1 or not isinstance(payload["resources"], list):
                raise ValueError("unsupported schema")
            self._entries = {}
            for entry in payload["resources"]:
                if not isinstance(entry, dict) or not isinstance(entry.get("id"), str) or not entry["id"]:
                    raise ValueError("Invalid resource ID")
                if not isinstance(entry.get("groups"), list) or not entry["groups"] or any(not isinstance(g, str) or not g for g in entry["groups"]):
                    raise ValueError("Invalid resource groups")
                if not isinstance(entry.get("relative_path"), str) or not isinstance(entry.get("provenance"), str):
                    raise ValueError("Invalid resource location/provenance")
                if not isinstance(entry.get("sha256"), str):
                    raise ValueError("Invalid SHA256")
                if entry["id"] in self._entries or entry["category"] not in DEFAULTS or len(entry["sha256"]) != 64:
                    raise ValueError("duplicate ID, category or invalid SHA256")
                int(entry["sha256"], 16)
                _child(self.roots[entry["category"]], entry["relative_path"])
                self._entries[entry["id"]] = entry
            if any(not isinstance(v, str) or not v for v in self._files.values()):
                raise ValueError("Invalid file override path")
            if set(self._files) - set(self._entries):
                raise ValueError("Unknown resource ID in file overrides")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise ResourceError(f"Invalid or missing resource manifest: {manifest_path}") from exc

    def resolve(self, category, relative, *, required=True):
        """Resolve an unregistered path; use resource() for hash-qualified inputs."""
        if category not in self.roots:
            raise ResourceError(f"Unknown resource category: {category}")
        result = _child(self.roots[category], relative)
        if required and not result.exists():
            raise ResourceError(f"Missing {category} resource: {result}; configure LAYOUTGINEER_{category.upper()}_ROOT")
        return result

    def resource(self, resource_id):
        """Validate existence AND reference bytes; never silently substitutes."""
        if resource_id not in self._entries:
            raise ResourceError(f"Unknown resource ID: {resource_id}")
        entry = self._entries[resource_id]
        override = self._env.get(entry.get("env", "")) or self._files.get(resource_id)
        if override:
            result = Path(override).expanduser()
            if entry.get("env") in self._env:
                result = _absolute(result, entry["env"])
            elif not result.is_absolute():
                result = (self._file_anchor / result).resolve()
            else:
                result = result.resolve()
        else:
            result = self.resolve(entry["category"], entry["relative_path"], required=False)
        if not result.is_file():
            raise ResourceError(f"Missing resource {resource_id}: {result}; configure its category root or files override")
        try:
            actual = sha256_file(result)
        except OSError as exc:
            raise ResourceError(f"Cannot read resource {resource_id}: {result}") from exc
        if actual != entry["sha256"]:
            raise ResourceError(f"SHA256 mismatch for {resource_id}: expected {entry['sha256']}, got {actual}; do not substitute or regenerate pinned assets")
        return ResourceReceipt(resource_id, result, actual, entry["sha256"], entry["provenance"])

    def validate(self, group=None):
        """Collect all missing/corrupt resources without launching any research code."""
        if group is not None and group not in {g for e in self._entries.values() for g in e["groups"]}:
            raise ResourceError(f"Unknown resource group: {group}")
        rows = []
        for identity, entry in self._entries.items():
            if group is not None and group not in entry["groups"]:
                continue
            try:
                receipt = self.resource(identity)
                rows.append({"id": identity, "status": "verified", "sha256": receipt.sha256})
            except ResourceError as exc:
                rows.append({"id": identity, "status": "unavailable", "reason": str(exc)})
        return rows

    def cad_interpreter(self):
        value = self._env.get("LAYOUTGINEER_CAD_PYTHON") or self._cad_python
        if not value:
            raise ResourceError("Configure LAYOUTGINEER_CAD_PYTHON explicitly; no named Conda environment is assumed")
        if not isinstance(value, (str, os.PathLike)):
            raise ResourceError("CAD Python must be an explicit path")
        path = Path(value).expanduser()
        if "LAYOUTGINEER_CAD_PYTHON" in self._env:
            path = _absolute(path, "LAYOUTGINEER_CAD_PYTHON")
        else:
            path = (self._file_anchor / path).resolve() if not path.is_absolute() else path.resolve()
        if not path.is_file():
            raise ResourceError(f"Missing CAD Python interpreter: {path}")
        return path

    def create_output(self, relative):
        """Create a fresh output directory only when explicitly requested."""
        destination = self.resolve("outputs", relative, required=False)
        try:
            destination.mkdir(parents=True, exist_ok=False)
        except FileExistsError as exc:
            raise ResourceError(f"Refusing existing output directory: {destination}") from exc
        return destination


def main(argv=None):
    """Offline inventory validation only; never loads robots or calls providers."""
    import argparse
    parser = argparse.ArgumentParser(description=main.__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--group", choices=["case1", "case2"])
    args = parser.parse_args(argv)
    try:
        manager = ResourceManager(config_file=args.config.resolve() if args.config else None)
        rows = manager.validate(args.group)
    except ResourceError as exc:
        parser.exit(2, str(exc) + "\n")
    print(json.dumps({"resources": rows}, indent=2))
    return 0 if all(row["status"] == "verified" for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
