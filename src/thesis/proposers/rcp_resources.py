"""Explicit versioned resource context; the legacy RCP source stays unchanged.

Portable mode rebinds only the external file in a PRIVATE function namespace.
No process/module global is patched; all legacy math/serialization is reused.
"""
from dataclasses import dataclass
import os
from pathlib import Path
from types import FunctionType
from thesis.resources import ResourceManager, ResourceError
from thesis.proposers import case2_rcp_v1 as legacy

LEGACY = "legacy_v1"
PORTABLE = "fanuc_resources_v1"
ROOT, TOOL = legacy.ROOT, legacy.TOOL


def selected_contract():
    value = os.environ.get("LAYOUTGINEER_RCP_CONTRACT", LEGACY)
    if value not in (LEGACY, PORTABLE):
        raise ResourceError("Unknown LAYOUTGINEER_RCP_CONTRACT: " + value)
    return value


@dataclass(frozen=True)
class RCPResourceContext:
    resources: ResourceManager
    contract: str = PORTABLE

    def fanuc(self):
        if self.contract == LEGACY:
            return legacy.FANUC
        if self.contract != PORTABLE:
            raise ResourceError("Unknown RCP resource contract: " + self.contract)
        return self.resources.resource("fanuc/fanuc_crx_10ia_l.urdf").path

    def profile(self):
        if self.contract == LEGACY:
            return legacy.build_profile()
        path = self.fanuc()
        # Only the external file binding differs. __file__, model, transforms,
        # source labels, validation and fingerprint implementation are identical.
        scope = dict(legacy.build_profile.__globals__, FANUC=path)
        function = FunctionType(legacy.build_profile.__code__, scope,
                                legacy.build_profile.__name__, legacy.build_profile.__defaults__,
                                legacy.build_profile.__closure__)
        return function()

    def external_hashes(self):
        if self.contract != PORTABLE:
            raise ResourceError("Logical external hashes require the portable contract")
        return {"external:" + name: self.resources.resource("fanuc/" + name).sha256
                for name in ("fanuc_crx_10ia_l.urdf", "visual.zip")}

    def receipt(self):
        hashes = self.external_hashes()
        return {"resource_contract": self.contract, "content_sha256": hashes,
                "locations": {name: str(self.resources.resource("fanuc/" + name).path)
                              for name in ("fanuc_crx_10ia_l.urdf", "visual.zip")},
                "profile_contract": legacy.VERSION,
                "checkpoint_compatibility": "not_inferred; legacy runtime/manifest checks remain strict"}


def context():
    return RCPResourceContext(ResourceManager(), selected_contract())


def fanuc_path():
    # Legacy default performs no new asset check or manager construction.
    return legacy.FANUC if selected_contract() == LEGACY else context().fanuc()


def build_profile():
    return legacy.build_profile() if selected_contract() == LEGACY else context().profile()


# Existing downstream model code imports this stable process-configuration value.
FANUC = fanuc_path()


def source_reference_hash(reference, root, file_sha):
    """Versioned logical-input hashing for reused runner inventory functions.

    This is not a checkpoint loader or an alias allowing historical resume.
    Existing legacy maps still hash real file paths through the supplied function.
    """
    if selected_contract() == PORTABLE and (reference.startswith("external:") or reference.startswith("resource_contract:")):
        external = context().external_hashes()
        if reference in external:
            return external[reference]
        if reference == "resource_contract:fanuc_resources_v1":
            return legacy.fingerprint({"contract": PORTABLE})
    return file_sha(Path(root) / reference)
