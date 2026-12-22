"""Local, temporary Fanuc collision proxy. No scene or motion integration."""
from contextlib import contextmanager
from pathlib import Path
import hashlib
import itertools
import json
import tempfile
import zipfile
import xml.etree.ElementTree as ET

import numpy as np
import pybullet as p

ROOT = Path(__file__).resolve().parents[3]
PROXY_PATH = ROOT / "assets/case2/fanuc_proxy/v1/fanuc_collision_proxy_v1.json"
TOOL_PATH = ROOT / "assets/case2/fanuc_proxy/v1/fanuc_vacuum_tool_v1.json"
PHYSICAL = ("base", "L1", "L2", "L3", "L4", "L5", "L6", "vacuum_tool", "vacuum_lip")
ARM = tuple(f"J{i}" for i in range(1, 7))
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_configs():
    proxy = json.loads(PROXY_PATH.read_text(encoding="utf-8"))
    tool = json.loads(TOOL_PATH.read_text(encoding="utf-8"))
    stem_length(tool)  # Reject impossible tool envelopes before creating files.
    return proxy, tool


def stem_length(tool):
    for key in ("cup_diameter_m", "flange_to_contact_m", "mount_diameter_m",
                "mount_thickness_m", "stem_diameter_m", "cup_height_m"):
        if not np.isfinite(tool[key]) or tool[key] <= 0:
            raise ValueError(f"Invalid positive dimension: {key}")
    length = tool["flange_to_contact_m"] - tool["mount_thickness_m"] - tool["cup_height_m"]
    if length <= 0 or tool["padding_m"] != 0:
        raise ValueError("Invalid stem length or duplicated tool padding")
    return length


def visual_triangles(data, visual):
    """Strict reader for the audited single-instance, matrix-only COLLADA files.

    Fail closed for other layouts rather than silently losing transforms.
    """
    root = ET.fromstring(data)
    unit = root.find("c:asset/c:unit", NS)
    if unit is None or float(unit.get("meter")) != 1 or root.find("c:asset/c:up_axis", NS).text != "Z_UP":
        raise ValueError("Unsupported COLLADA units/up axis")
    nodes = root.findall(".//c:visual_scene//c:node", NS)
    if len(nodes) != 1 or len(root.findall(".//c:instance_geometry", NS)) != 1:
        raise ValueError("Unsupported COLLADA hierarchy")
    node = nodes[0]
    transforms = [x for x in node if x.tag.rsplit("}", 1)[-1] in ("matrix", "translate", "rotate", "scale")]
    if len(transforms) != 1 or transforms[0].tag.rsplit("}", 1)[-1] != "matrix":
        raise ValueError("Unsupported COLLADA transforms")
    matrix = np.fromstring(transforms[0].text, sep=" ").reshape(4, 4)
    geometry_id = node.find("c:instance_geometry", NS).get("url")[1:]
    mesh = root.find(f"c:library_geometries/c:geometry[@id='{geometry_id}']/c:mesh", NS)
    position_id = mesh.find("c:vertices/c:input[@semantic='POSITION']", NS).get("source")[1:]
    source = mesh.find(f"c:source[@id='{position_id}']", NS)
    accessor = source.find("c:technique_common/c:accessor", NS)
    if int(accessor.get("stride", "1")) != 3 or int(accessor.get("offset", "0")) != 0:
        raise ValueError("Unsupported position accessor")
    vertices = np.fromstring(source.find("c:float_array", NS).text, sep=" ").reshape(-1, 3)
    origin = visual.find("origin")
    rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
    rotation = np.array(p.getMatrixFromQuaternion(p.getQuaternionFromEuler(rpy))).reshape(3, 3)
    scale = np.fromstring(visual.find("geometry/mesh").get("scale", "1 1 1"), sep=" ")
    vertices = ((np.c_[vertices, np.ones(len(vertices))] @ matrix.T)[:, :3] * scale) @ rotation.T
    vertices += np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    groups = []
    for primitive in mesh:
        kind = primitive.tag.rsplit("}", 1)[-1]
        if kind in ("polylist", "polygons", "trifans", "tristrips", "lines"):
            raise ValueError("Unsupported non-triangle mesh")
        if kind != "triangles":
            continue
        inputs = primitive.findall("c:input", NS)
        stride = max(int(i.get("offset")) for i in inputs) + 1
        offset = int(next(i for i in inputs if i.get("semantic") == "VERTEX").get("offset"))
        indices = np.fromstring(primitive.find("c:p", NS).text, sep=" ", dtype=int).reshape(-1, stride)[:, offset].reshape(-1, 3)
        groups.append(vertices[indices])
    if not groups:
        raise ValueError("No triangles")
    triangles = np.concatenate(groups)
    if not np.all(np.isfinite(triangles)):
        raise ValueError("Non-finite mesh")
    return triangles


def coverage(triangles, primitives):
    covered = np.zeros(len(triangles), dtype=bool)
    for shape in primitives:
        if shape["type"] != "box" or shape["rpy_rad"] != [0, 0, 0]:
            raise ValueError("Unsupported coverage primitive")
        center, half = np.array(shape["xyz_m"]), np.array(shape["size_m"]) / 2
        if np.any(half <= 0) or not np.all(np.isfinite(center)) or not np.all(np.isfinite(half)):
            raise ValueError("Invalid box")
        covered |= np.all(np.abs(triangles - center) <= half + 1e-10, axis=(1, 2))
    return {"triangles": len(triangles), "uncovered_triangles": int(np.count_nonzero(~covered))}


def add_shape(link, shape, visual=False):
    element = ET.SubElement(link, "visual" if visual else "collision")
    ET.SubElement(element, "origin", xyz=" ".join(map(str, shape["xyz_m"])), rpy=" ".join(map(str, shape["rpy_rad"])))
    geometry = ET.SubElement(element, "geometry")
    if shape["type"] == "box":
        ET.SubElement(geometry, "box", size=" ".join(map(str, shape["size_m"])))
    else:
        ET.SubElement(geometry, "cylinder", radius=str(shape["radius_m"]), length=str(shape["length_m"]))


def cylinder(radius, length, z):
    return {"type": "cylinder", "xyz_m": [0, 0, z], "rpy_rad": [0, 0, 0], "radius_m": radius, "length_m": length}


def fixed_link(robot, name, parent, xyz, rpy=(0, 0, 0)):
    link = ET.SubElement(robot, "link", name=name)
    joint = ET.SubElement(robot, "joint", name=f"{parent}_to_{name}", type="fixed")
    ET.SubElement(joint, "parent", link=parent)
    ET.SubElement(joint, "child", link=name)
    ET.SubElement(joint, "origin", xyz=" ".join(map(str, xyz)), rpy=" ".join(map(str, rpy)))
    return link


@contextmanager
def temporary_derivative(source_urdf, source_zip, *, tool_config_path=None):
    """Never copy originals into the repository; clean up even on failure.

    Default tool remains v1. An explicit tool_config_path selects a separate
    candidate without changing v1 inputs, arm proxy geometry or robot joints.
    """
    proxy, tool = read_configs()
    if tool_config_path is not None:
        tool = json.loads(Path(tool_config_path).read_text(encoding="utf-8"))
        stem_length(tool)
    sources = (Path(source_urdf), Path(source_zip))
    expected = (proxy["source_urdf_sha256"], proxy["source_zip_sha256"])
    if tuple(map(digest, sources)) != expected:
        raise ValueError("Source hashes differ from audited inputs")
    with tempfile.TemporaryDirectory(prefix="case2-fanuc-proxy-") as directory:
        directory = Path(directory)
        robot = ET.parse(sources[0]).getroot()
        original_joints = [ET.tostring(j) for j in robot.findall("joint")]
        checks = {}
        with zipfile.ZipFile(sources[1]) as archive:
            for name, spec in proxy["links"].items():
                link = robot.find(f"link[@name='{name}']")
                if link.findall("collision") or len(link.findall("visual")) != 1:
                    raise ValueError("Source layout differs from audited input")
                visual = link.find("visual")
                data = archive.read(f"visual/{name}.dae")  # Explicit whitelist; no extractall.
                triangles = visual_triangles(data, visual)
                checks[name] = coverage(triangles, spec["primitives"])
                if checks[name]["uncovered_triangles"]:
                    raise ValueError(f"Incomplete visual coverage: {name}")
                mesh = directory / f"{name}.dae"
                mesh.write_bytes(data)
                visual.find("geometry/mesh").set("filename", mesh.as_posix())
                for shape in spec["primitives"]:
                    add_shape(link, shape)
        mount = fixed_link(robot, "vacuum_tool", "tool_site", tool["site_mount_xyz_m"], tool["site_mount_rpy_rad"])
        stem = stem_length(tool)
        mount_shape = cylinder(tool["mount_diameter_m"] / 2, tool["mount_thickness_m"], tool["mount_thickness_m"] / 2)
        stem_shape = cylinder(tool["stem_diameter_m"] / 2, stem, tool["mount_thickness_m"] + stem / 2)
        for shape in (mount_shape, stem_shape):
            add_shape(mount, shape); add_shape(mount, shape, visual=True)
        lip = fixed_link(robot, "vacuum_lip", "vacuum_tool", [0, 0, tool["mount_thickness_m"] + stem])
        shape = cylinder(tool["cup_diameter_m"] / 2, tool["cup_height_m"], tool["cup_height_m"] / 2)
        add_shape(lip, shape); add_shape(lip, shape, visual=True)
        fixed_link(robot, "vacuum_tcp", "vacuum_lip", [*tool["tcp_lateral_offset_m"], tool["cup_height_m"]], tool["tcp_rpy_rad"])
        fixed_link(robot, "vacuum_contact", "vacuum_tcp", [0, 0, 0], tool["contact_rpy_rad"])
        if [ET.tostring(j) for j in robot.findall("joint")][:len(original_joints)] != original_joints:
            raise AssertionError("Original joints changed")
        path = directory / "fanuc_vacuum_proxy.urdf"
        ET.indent(robot)
        ET.ElementTree(robot).write(path, encoding="utf-8", xml_declaration=True)
        try:
            yield path, {"coverage": checks, "original_joints_preserved": True, "source_hashes": list(expected)}
        finally:
            if tuple(map(digest, sources)) != expected:
                raise AssertionError("Original sources changed")


@contextmanager
def loaded_proxy(path):
    """Own a DIRECT client. Never advance simulation or activate gravity."""
    client = p.connect(p.DIRECT)
    if client < 0:
        raise RuntimeError("DIRECT connection failed")
    try:
        p.setRealTimeSimulation(0, physicsClientId=client)
        p.setGravity(0, 0, 0, physicsClientId=client)
        body = p.loadURDF(str(path), useFixedBase=True, flags=p.URDF_USE_SELF_COLLISION, physicsClientId=client)
        if body < 0:
            raise RuntimeError("URDF load failed")
        joints = {}; links = {"base": -1}; parents = {}
        for index in range(p.getNumJoints(body, physicsClientId=client)):
            info = p.getJointInfo(body, index, physicsClientId=client)
            joints[info[1].decode()] = index
            links[info[12].decode()] = index
            parents[index] = info[16]
        if tuple(name for name in joints if name in ARM) != ARM:
            raise ValueError("Unexpected J1-J6 order")
        for name in ARM:
            index = joints[name]
            if p.getJointInfo(body, index, physicsClientId=client)[2] != p.JOINT_REVOLUTE:
                raise ValueError("Non-revolute arm joint")
            p.resetJointState(body, index, 0, targetVelocity=0, physicsClientId=client)
        p.performCollisionDetection(physicsClientId=client)
        yield {"client": client, "body": body, "links": links, "joints": joints, "parents": parents}
    finally:
        p.disconnect(client)


def link_pose(state, name):
    result = p.getLinkState(state["body"], state["links"][name], computeForwardKinematics=True, physicsClientId=state["client"])
    return result[4], result[5]  # Link frame, never inertial COM.


def self_collision_report(state):
    proxy, tool = read_configs()
    rows = []; unexpected = []
    for a, b in itertools.combinations(PHYSICAL, 2):
        ia, ib = state["links"][a], state["links"][b]
        adjacent = state["parents"].get(ia) == ib or state["parents"].get(ib) == ia
        points = p.getClosestPoints(state["body"], state["body"], proxy["self_collision_query_distance_m"], linkIndexA=ia, linkIndexB=ib, physicsClientId=state["client"])
        penetration = max([max(0, -point[8]) for point in points], default=0)
        classification = "clear"
        if penetration > proxy["penetration_tolerance_m"]:
            classification = "structural_parent_child" if adjacent else "unexpected"
            if (a, b) == tuple(proxy["structural_mount_contact"]["pair"]):
                # Narrow flange padding allowance, not an ignored fixed subtree.
                site_pos, site_q = link_pose(state, "tool_site")
                inv_pos, inv_q = p.invertTransform(site_pos, site_q)
                local = [p.multiplyTransforms(inv_pos, inv_q, point[6], [0, 0, 0, 1])[0] for point in points if point[8] < -proxy["penetration_tolerance_m"]]
                if penetration <= proxy["structural_mount_contact"]["max_penetration_m"] and all(-proxy["bullet_collision_margin_m"] <= x[2] <= tool["mount_thickness_m"] + proxy["bullet_collision_margin_m"] for x in local):
                    classification = "documented_flange_padding_mount_only"
            if classification == "unexpected":
                unexpected.append([a, b])
        rows.append({"pair": [a, b], "penetration_m": penetration, "classification": classification})
    return {"pairs": rows, "unexpected_pairs": unexpected}


def diagnose(state, build):
    proxy, tool = read_configs()
    from thesis.configs.case2_fanuc_vacuum_config import robot_config
    cfg = robot_config("temporary-runtime-urdf", state["joints"], state["links"])
    shapes = {name: len(p.getCollisionShapeData(state["body"], state["links"][name], physicsClientId=state["client"])) for name in PHYSICAL}
    site_pos, site_q = link_pose(state, "tool_site")
    mount_pos, mount_q = p.multiplyTransforms(site_pos, site_q, tool["site_mount_xyz_m"], p.getQuaternionFromEuler(tool["site_mount_rpy_rad"]))
    expected_pos, expected_q = p.multiplyTransforms(mount_pos, mount_q, [*tool["tcp_lateral_offset_m"], tool["flange_to_contact_m"]], p.getQuaternionFromEuler(tool["tcp_rpy_rad"]))
    tcp_pos, tcp_q = link_pose(state, "vacuum_tcp")
    contact_pos, contact_q = link_pose(state, "vacuum_contact")
    expected_contact = p.multiplyTransforms(tcp_pos, tcp_q, [0, 0, 0], p.getQuaternionFromEuler(tool["contact_rpy_rad"]))
    position_error = float(np.linalg.norm(np.array(tcp_pos) - expected_pos))
    orientation_error = float(min(np.linalg.norm(np.array(tcp_q)-expected_q), np.linalg.norm(np.array(tcp_q)+expected_q)))
    contact_error = float(np.linalg.norm(np.array(contact_pos)-tcp_pos))
    contact_orientation_error = float(min(np.linalg.norm(np.array(contact_q)-expected_contact[1]), np.linalg.norm(np.array(contact_q)+expected_contact[1])))
    aabbs = {name: p.getAABB(state["body"], state["links"][name], physicsClientId=state["client"]) for name in PHYSICAL}
    collisions = self_collision_report(state)
    shape_counts_valid = all(shapes[name] == len(proxy["links"][name]["primitives"]) for name in proxy["links"]) and shapes["vacuum_tool"] == 2 and shapes["vacuum_lip"] == 1
    passed = shape_counts_valid and position_error < 1e-6 and orientation_error < 1e-6 and contact_error < 1e-6 and contact_orientation_error < 1e-6 and not collisions["unexpected_pairs"] and all(np.all(np.isfinite(box)) and np.all(np.array(box[1]) > box[0]) for box in aabbs.values())
    return {"passed": bool(passed), "proxy_version": proxy["proxy_version"], "tool_version": tool["tool_version"], "fidelity_limits": proxy["fidelity_limits"], "license_notice": "Original model and meshes remain external; do not publish/push until provenance and license are clarified.", "bullet_margin_m": proxy["bullet_collision_margin_m"], "collision_query_distance_m": proxy["self_collision_query_distance_m"], "mount_contact_allowance": proxy["structural_mount_contact"], "inertial_notice": "Original robot inertials preserved. Empty original frames and new tool links use Bullet default inertials; not qualified for dynamics.", "scope": "Static DIRECT home geometry only; no dynamics, grasp, motion planning, payload or cell integration; no stepSimulation.", "home_joints_rad": cfg.home_joints, "joint_mapping": state["joints"], "link_mapping": state["links"], "collision_shape_counts": shapes, "aabbs_m": aabbs, "tcp": {"expected_world": [expected_pos, expected_q], "actual_world": [tcp_pos, tcp_q], "position_error_m": position_error, "quaternion_error": orientation_error, "flange_to_contact_m": tool["flange_to_contact_m"], "cup_diameter_m": tool["cup_diameter_m"], "contact_position_error_m": contact_error, "contact_quaternion_error": contact_orientation_error}, "self_collision": collisions, **build}
