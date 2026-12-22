"""Collision synchronization contracts, without connecting to PyBullet."""

import ast
import inspect
from unittest.mock import Mock, patch

import pytest

from thesis.evaluator import waypoint_motion_validator as base
from thesis.evaluator.industrial_kitting_sequence_validator import (
    IndustrialKittingSequenceValidator,
)


@pytest.mark.parametrize("method", ["check_collision", "check_carried_object_collision"])
def test_only_local_detection_is_skipped(method):
    validator = base.WaypointMotionValidator()
    self_result = {
        "collision_free": False,
        "collisions": ["self:test"],
        "collision_details": [{"type": "self_collision"}],
    }
    point = (0, 0, 0, 4, -1, None, None, None, -0.01)
    first_arg = 1 if method == "check_collision" else {
        "object_id": 1, "object_name": "component",
    }
    with (
        patch.object(base.p, "performCollisionDetection") as detection,
        patch.object(base.p, "getClosestPoints", return_value=[point]) as closest,
        patch.object(validator, "get_link_name", return_value="link"),
        patch.object(validator, "check_self_collision", return_value=self_result) as self_check,
    ):
        results = []
        for options, expected_count in [({}, 1), ({"collision_detection_is_current": False}, 1),
                                        ({"collision_detection_is_current": True}, 0)]:
            detection.reset_mock()
            closest.reset_mock()
            self_check.reset_mock()
            results.append(getattr(validator, method)(
                first_arg, {"obstacle": 2, "allowed": 3},
                {"obstacle": "obstacle"}, allowed_objects=["allowed"],
                debug_context="test", **options,
            ))
            assert detection.call_count == expected_count
            closest.assert_called_once_with(bodyA=1, bodyB=2, distance=0.0)
            if method == "check_collision":
                self_check.assert_called_once_with(robot_id=1, debug_context="test")
            else:
                self_check.assert_not_called()
        assert results[0] == results[1] == results[2]
        assert not results[0]["collision_free"]
        assert results[0]["collision_details"]


def test_all_four_industrial_call_sites_opt_in():
    # Covers home and IK too, without starting their physical scene setup.
    tree = ast.parse(inspect.getsource(IndustrialKittingSequenceValidator))
    sites = []
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr in {"check_collision", "check_carried_object_collision"}):
            options = {kw.arg: kw.value for kw in node.keywords}
            flag = options["collision_detection_is_current"]
            assert isinstance(flag, ast.Constant) and flag.value is True
            sites.append(node.func.attr)
    assert sorted(sites) == ["check_carried_object_collision"] + ["check_collision"] * 3


def test_industrial_segment_forwards_flag_after_synchronizing_setters():
    validator = IndustrialKittingSequenceValidator(verbose_progress=False)
    events = Mock()
    clear = {"collision_free": True, "collisions": [], "collision_details": []}
    carried = {"object_id": 2, "object_name": "component"}
    start = {"name": "lift", "joint_solution": [0.0] * 6, "gripper": 0.01}
    end = {"name": "transfer", "joint_solution": [0.1] * 6}
    with (
        patch.object(validator, "set_arm_joints", events.arm),
        patch.object(validator, "apply_gripper_state", events.gripper),
        patch.object(validator, "update_carried_object_pose", events.carried),
        patch.object(validator, "check_collision", events.robot_check),
        patch.object(validator, "check_carried_object_collision", events.carried_check),
    ):
        events.robot_check.return_value = clear
        events.carried_check.return_value = clear
        result = validator.validate_segment_motion(
            1, start, end, {}, {}, carried_object_state=carried,
        )
    assert result["segment_ok"]
    assert result["num_steps"] == 10
    assert [entry[0] for entry in events.mock_calls] == [
        "arm", "gripper", "carried", "robot_check", "carried_check",
    ] * 10
    for checker in (events.robot_check, events.carried_check):
        assert checker.call_count == 10
        assert all(c.kwargs["collision_detection_is_current"] is True
                   for c in checker.call_args_list)
