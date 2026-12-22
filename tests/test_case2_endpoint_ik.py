"""Endpoint-only IK/mapping tests; no planner or evaluator instantiation."""
import copy
from pathlib import Path

import numpy as np
import pybullet as p
import pytest

from thesis.benchmarks import case2_endpoint_ik as ik


@pytest.fixture
def inputs():
    scene = ik.build_case2_static_scene("v2")
    tasks,frames = ik.endpoint_tasks(scene)
    records = {r["id"]:r for r in ik.json.loads((ik.ROOT/frames["manifest_path"]).read_text())["parts"]}
    return scene,tasks,frames,records


@pytest.fixture
def sources():
    paths = Path.home()/"Downloads/fanuc_crx_10ia_l.urdf",Path.home()/"Downloads/visual.zip"
    if not all(path.is_file() for path in paths): pytest.skip("External Fanuc original assets intentionally not bundled")
    return paths


def test_all_48_targets_per_layout_reference_v2_and_preserve_nominal(inputs):
    scene,tasks,frames,_ = inputs
    assert len(tasks) == 8 and len(ik.WAYPOINTS)*len(tasks) == 48
    assert set(ik.home_helpers().CONFIGURATIONS) == {"side_by_side","opposite","diagonal"}
    for task,nominal in zip(tasks,frames["tasks"]):
        actual = copy.deepcopy(task); actual.pop("variant")
        assert actual == nominal
    alternative = tasks[-1]
    p6 = next(t for t in tasks if t["part"] == "P6" and t["variant"] == "nominal")
    assert alternative["robot"] == "Fanuc" and alternative["tcp_link"] == "vacuum_tcp"
    assert alternative["source_part_world_transform"] == p6["source_part_world_transform"]
    assert alternative["goal_part_world_transform"] == p6["goal_part_world_transform"]
    assert alternative["eligibility_status_by_robot"]["Fanuc"] == "unvalidated"
    assert frames == ik.materialize_task_frames(scene,ik.SPEC_V2_PATH)


def test_seed_search_deterministic_and_inside_limits():
    limits = [(-3.,3.)]*6
    seeds = ik.fanuc_seeds(limits)
    assert seeds == ik.fanuc_seeds(limits)
    assert len(seeds) == ik.SEARCH["fanuc_random_seed_count"]+2
    assert all(ik.in_limits(q,limits) for q in seeds)
    assert not ik.in_limits([float("nan")]*6,limits)
    assert ik.in_limits([3.]*6,limits)
    assert not ik.in_limits([np.nextafter(3.,4.)]*6,limits)


def test_pose_residual_and_explicit_acceptance_thresholds():
    target = np.eye(4); actual = target.copy(); actual[0,3] = .001
    assert ik.pose_error(actual,target)["position_error_m"] == .001
    assert ik.pose_error(actual,target)["orientation_error_rad"] == 0.
    thresholds = {"position_error_m":ik.SEARCH["position_tolerance_m"],"orientation_error_rad":ik.SEARCH["orientation_tolerance_rad"]}
    assert ik.fk_valid(thresholds)
    thresholds["position_error_m"] = np.nextafter(thresholds["position_error_m"],float("inf"))
    assert not ik.fk_valid(thresholds)


def test_endpoint_part_state_and_installed_predecessors(inputs):
    scene,tasks,_,records = inputs
    for task in tasks:
        for endpoint in ik.WAYPOINTS:
            context = ik.endpoint_state(scene,task,endpoint,records)
            if endpoint in ("pre_grasp","grasp","retreat_pick"):
                assert context["installed_parts"] == []
            else:
                assert context["installed_parts"] == ik.required_installed_parts(records,task["part"])
            if endpoint in ("place","retreat_place"):
                assert context["part_world_transform"] == task["goal_part_world_transform"]
            if endpoint in ("retreat_pick","pre_place"):
                rebuilt = np.array(context["part_world_transform"])@task["grasp_transform_part_tcp"]
                np.testing.assert_allclose(rebuilt,task["waypoints"][endpoint]["world_transform"],atol=1e-15,rtol=0)
        if task["part"] == "P7":
            assert ik.endpoint_state(scene,task,"place",records)["installed_parts"] == ["P0","P1","P2","P3","P4","P5","P6"]


@pytest.mark.parametrize("scenario,expected",[("later_branch_free",ik.FOUND),("all_collision",ik.COLLISION),("FK_failed",ik.NOT_FOUND),("outside_limits",ik.NOT_FOUND),("bad_configuration",ik.ERROR)])
def test_all_branches_considered_and_four_distinct_states(inputs,monkeypatch,scenario,expected):
    scene,tasks,_,records = inputs
    task = next(t for t in tasks if t["robot"] == "UR5e")
    target = np.array(task["waypoints"]["grasp"]["world_transform"])
    def reset(*args):
        if scenario == "bad_configuration": raise ValueError("synthetic mapping error")
        return {}
    monkeypatch.setattr(ik,"reset_endpoint",reset)
    monkeypatch.setattr(ik,"joint_limits",lambda state:[(-2,2)]*6)
    monkeypatch.setattr(ik,"base_transform",lambda *args:np.eye(4))
    monkeypatch.setattr(ik,"set_joints",lambda *args:None)
    monkeypatch.setattr(ik.p,"performCollisionDetection",lambda:None)
    actual = target.copy()
    if scenario == "FK_failed": actual[0,3] += .01
    monkeypatch.setattr(ik,"link_transform",lambda *args:actual)
    monkeypatch.setattr(ik,"candidate_solutions",lambda *args:iter([{"joints":[0.]*6,"within_limits":scenario != "outside_limits"},{"joints":[1.]*6,"within_limits":scenario != "outside_limits"}]))
    checks = []
    def collision(*args):
        checks.append(1)
        return {"collision_free":scenario == "later_branch_free" and len(checks) == 2}
    monkeypatch.setattr(ik,"collision_check",collision)
    result = ik.evaluate_endpoint("side_by_side",scene,{}, {"UR5e":{"body":0,"tcp_link_index":13}},task,"grasp",records)
    assert result["status"] == expected
    if scenario == "later_branch_free":
        assert result["selected_solution"] == [1.]*6
        assert len(result["attempts"]) == 2 and result["FK_valid_solution_count"] == 2
    if scenario == "outside_limits":
        assert all("FK_residual" in row for row in result["attempts"])
        assert not checks


def test_smoke_direct_mapping_fk_limits_and_cleanup(sources,monkeypatch):
    def forbidden(*args,**kwargs): pytest.fail("No dynamics or realtime GUI")
    monkeypatch.setattr(p,"stepSimulation",forbidden)
    before = ik.materialize_task_frames(spec_path=ik.SPEC_V2_PATH)
    report = ik.run_diagnostic(*sources,mode="smoke")
    assert report["smoke_passed"] and len(report["smoke"]) == 4
    assert not report["stage2_executed"] and not report["endpoints"]
    for row in report["smoke"]:
        assert row["status"] in (ik.FOUND,ik.COLLISION)
        assert row["FK_valid_solution_count"] > 0
        assert row["piece_state"]["other_robot_HOME"]["joint_positions_rad"] == report["smoke_mapping"][row["piece_state"]["other_robot_HOME"]["robot"]]["home_joints_rad"]
        assert not row["piece_state"]["other_robot_HOME_collision"]["unexpected"]
        for solution in row["solutions"]:
            assert ik.fk_valid(solution["FK_residual"])
            limits = report["smoke_mapping"][row["robot"]]["joint_limits_rad"]
            assert ik.in_limits(solution["joints_rad"],limits)
    assert report["smoke_mapping"]["UR5e"]["tcp_name"] == "robotiq_hande_end"
    assert report["smoke_mapping"]["Fanuc"]["joint_names"] == [f"J{i}" for i in range(1,7)]
    assert all(report["cleanup"].values()) and not p.isConnected(0)
    assert before == ik.materialize_task_frames(spec_path=ik.SPEC_V2_PATH)


def test_stage_two_never_runs_after_failed_smoke(sources,monkeypatch):
    monkeypatch.setattr(ik,"evaluate_endpoint",lambda *args:{"status":ik.NOT_FOUND})
    report = ik.run_diagnostic(*sources,mode="full")
    assert not report["smoke_passed"] and not report["stage2_executed"]
    assert not report["endpoints"] and not report["layouts"]
    assert all(report["cleanup"].values())


def test_contact_compaction_keeps_exact_minimum_and_count():
    row = {"contact_count":3,"minimum_distance_m":-1e-12,"max_penetration_m":1e-12,
           "contact_points":[{"distance_m":0.},{"distance_m":-1e-12},{"distance_m":1e-9}]}
    before = copy.deepcopy(row)
    compact = ik.compact_contacts(row)
    assert row == before
    assert compact["contact_count"] == 3 and compact["minimum_distance_m"] == -1e-12
    assert compact["contact_points"] == [{"distance_m":-1e-12}]


@pytest.mark.parametrize("robot,link,object_name,enabled,expected",[
    ("Fanuc","vacuum_lip","P6",True,True),
    ("Fanuc","vacuum_tool","P6",True,False),
    ("Fanuc","vacuum_lip","P6",False,False),
    ("Fanuc","vacuum_lip","P0",True,False),
    ("UR5e","robotiq_hande_left_finger","P6",True,True),
    ("UR5e","robotiq_hande_coupler","P6",True,False),
])
def test_intentional_contact_only_on_expected_tool_links(robot,link,object_name,enabled,expected):
    assert ik.intentional_task_contact(robot,link,object_name,"P6",enabled) is expected
