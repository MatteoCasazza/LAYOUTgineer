"""Synthetic stdlib-only API demonstration. No assets, native calls or providers."""
import json
import layoutgineer
from layoutgineer.benchmarks.dual_robot_assembly.candidate import PlanarPose
from layoutgineer.persistence.serialization import canonical_json_bytes


def main():
    pose = PlanarPose(0.1, 0.2, -0.3)
    payload = {"fixture_only": True, "pose": [pose.x, pose.y, pose.yaw]}
    encoded = canonical_json_bytes(payload)
    assert json.loads(encoded) == payload
    print(json.dumps({"version": layoutgineer.__version__, "payload": payload,
                      "scientific_result": False, "native_calls": 0, "provider_calls": 0}))


if __name__ == "__main__":
    main()
