"""Economic Case 2 preflight. No IK, physical evaluator or optimizer.

The default definition uses existing static-scene dimensions, never connects to
PyBullet, and derives base envelopes from existing fixed mounting geometry.
"""
import ast
import copy
from collections import Counter
from dataclasses import dataclass
import hashlib
from itertools import combinations
import json
import math
from pathlib import Path

from thesis.benchmarks.case2_candidate import (
    BASES, RESOURCES, TASKS, PlanarPose, CandidateValidationError, parse_case2_candidate,
)
from thesis.benchmarks.case2_base_footprints import load_base_footprints
from thesis.benchmarks.industrial_kitting_domain import rectangle_corners, yaw_in_domain
from thesis.benchmarks.case2_geometry_predicates import rectangles_overlap

ROOT = Path(__file__).resolve().parents[3]


class DomainDefinitionError(ValueError):
    """Missing/stale configuration is not a candidate's physical failure."""


@dataclass(frozen=True)
class FootprintRectangle:
    x: float
    y: float
    length: float
    width: float


@dataclass(frozen=True)
class Case2DomainDefinition:
    table_bounds: tuple
    footprints: tuple
    predecessors: tuple
    allowed_assignments: tuple
    pending_footprints: tuple
    input_sha256: tuple
    base_footprint_provenance: tuple = ()
    pending_footprint_reasons: tuple = ()


def _literal_constant(path, name):
    """Read an existing literal configuration without importing its physics module.

    This narrow bridge fails closed if the authoritative value stops being a
    unique top-level literal; it never executes AST nodes or other module code.
    """
    tree = ast.parse(path.read_text(encoding='utf-8'))
    values = [node.value for node in tree.body if isinstance(node, ast.Assign)
              and any(isinstance(target, ast.Name) and target.id == name for target in node.targets)]
    if len(values) != 1:
        raise DomainDefinitionError('Expected one literal configuration: ' + name)
    try:
        return ast.literal_eval(values[0])
    except (ValueError, TypeError) as exc:
        raise DomainDefinitionError('Nonliteral configuration: ' + name) from exc


def load_case2_domain_definition():
    """Read pure v1 geometry and the authoritative v2 P6 support dimensions.

    Avoid build_case2_static_scene('v2'): it imports the physics/grasp stack.
    Only its already-defined source footprint extension is needed here.
    """
    try:
        from thesis.benchmarks.case2_static_scene import build_case2_static_scene, CAD_ROOT
        scene = build_case2_static_scene('v1')
        manifest_path = CAD_ROOT / 'design_manifest.json'
        spec_path = ROOT / 'assets/case2/task_frames/task_frame_spec_v1.json'
        manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
        spec = json.loads(spec_path.read_text(encoding='utf-8'))
        records = {part['id']: part for part in manifest['parts']}
        if set(records) != {'P0', *TASKS} or manifest['product_revision'] != '2.1.1':
            raise DomainDefinitionError('Expected V2.1.1 P0-P7')
        task_specs = {task['part']: task for task in spec['tasks']}
        if set(task_specs) != set(TASKS):
            raise DomainDefinitionError('Task registry changed')
        support_path = ROOT / 'src/thesis/benchmarks/case2_p6_source_fixture.py'
        support = _literal_constant(support_path, 'BASE_DIMENSIONS_M')
        if len(support) != 3 or any(not isinstance(x, (int, float)) or isinstance(x, bool)
                                    or not math.isfinite(x) or x <= 0 for x in support):
            raise DomainDefinitionError('Invalid existing P6 support dimensions')
        footprints = []
        for task in TASKS:
            name = 'source_' + task
            size = list(scene['source_stations'][name]['footprint_dimensions_m'])
            if task == 'P6':
                # Identical to build_integrated_scene_v2's footprint maximum.
                size = [max(a, b) for a, b in zip(size, support[:2])]
            footprints.append((name, (FootprintRectangle(0., 0., *size),)))
        fixture = next(obj for obj in scene['physical_objects'] if obj['name'] == 'assembly_fixture')
        boxes = tuple(FootprintRectangle(*box['center_fixture_m'][:2], *box['dimensions_m'][:2])
                      for box in fixture['geometry']['boxes'])
        footprints.append(('assembly_fixture', boxes))
        table = next(obj for obj in scene['physical_objects'] if obj['name'] == 'table')
        dx, dy = table['geometry']['dimensions'][:2]
        x, y = (table['world_transform'][i][3] for i in (0, 1))
        predecessors = tuple((task, tuple(records[task]['predecessors'])) for task in TASKS)
        allowed = tuple((task, ((task_specs[task]['nominal_assignment'], 'nominal'),)
                         + ((('Fanuc', 'P6_X_minus_candidate'),) if task == 'P6' else ())) for task in TASKS)
        for task, parents in predecessors:
            if any(parent not in records or parent == task for parent in parents):
                raise DomainDefinitionError('Invalid manifest predecessors')
        measured_bases, unavailable_bases = load_base_footprints()
        for name in BASES:
            if name in measured_bases:
                footprints.append((name, tuple(FootprintRectangle(*box) for box in measured_bases[name]['rectangles'])))
        hashes = dict(scene['source_sha256'])
        for measurement in measured_bases.values():
            hashes.update(measurement['input_sha256'])
        for path in (spec_path, support_path, Path(__file__),
                     ROOT / 'src/thesis/benchmarks/case2_static_scene.py',
                     ROOT / 'src/thesis/benchmarks/case2_candidate.py',
                     ROOT / 'src/thesis/benchmarks/case2_base_footprints.py',
                     ROOT / 'src/thesis/benchmarks/case2_geometry_predicates.py',
                     ROOT / 'src/thesis/configs/robot_config.py'):
            hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
        return Case2DomainDefinition((x-dx/2, x+dx/2, y-dy/2, y+dy/2), tuple(footprints),
                                     predecessors, allowed, tuple(name for name in BASES if name in unavailable_bases),
                                     tuple(sorted(hashes.items())), tuple((name, measured_bases[name]) for name in BASES if name in measured_bases),
                                     tuple((name, unavailable_bases[name]) for name in BASES if name in unavailable_bases))
    except DomainDefinitionError:
        raise
    except (OSError, ValueError, KeyError, TypeError, StopIteration) as exc:
        raise DomainDefinitionError('Cannot load existing Case 2 domain inputs: ' + str(exc)) from exc


def _world_corners(pose, box):
    # Transform the existing local footprint vertices as one rigid body. Keep
    # the local offset with the geometry rather than rounding a translated
    # center before adding its half-size (which can move a touching edge).
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    local = rectangle_corners(box.x, box.y, 0., box.length, box.width)
    return tuple((pose.x + (c*x - s*y), pose.y + (s*x + c*y)) for x, y in local)


def validate_case2_candidate(value, definition=None):
    """Return stable preflight diagnostics, never a physical feasibility result.

    candidate_valid means all implemented checks passed. in_domain is False on
    a known rejection, None when required footprint checks remain deferred, and
    True only if a complete definition provides every required footprint.
    This is a partial preflight API, not case2_evaluation_v1's boolean contract.
    """
    result = {'schema': 'case2_candidate_validation_v1', 'candidate': None, 'candidate_sha256': None,
              'candidate_valid': False, 'in_domain': None, 'validation_complete': False,
              'status': 'invalid_candidate', 'failure_reasons': [], 'failure_details': [],
              'deferred_checks': [], 'physical_validation_status': 'not_run',
              'assignment_proposals': [], 'input_sha256': {}, 'base_footprint_provenance': {}}
    def fail(code, path, **details):
        result['failure_details'].append({'code': code, 'path': path, **details})
        if code not in result['failure_reasons']:
            result['failure_reasons'].append(code)
    try:
        candidate = parse_case2_candidate(value)
    except CandidateValidationError as exc:
        fail(**exc.detail)
        result['in_domain'] = False
        return result
    result['candidate'] = candidate.to_dict()
    result['candidate_sha256'] = candidate.sha256
    assignments = dict(candidate.allocation)
    positions = {}
    counts = Counter(task for batch in candidate.batches for task in batch)
    for task in TASKS:
        if counts[task] == 0:
            fail('task_missing_from_batches', '$.schedule.batches', task=task)
        elif counts[task] > 1:
            fail('task_duplicated_in_batches', '$.schedule.batches', task=task, count=counts[task])
    if not candidate.batches:
        fail('schedule_has_no_batches', '$.schedule.batches')
    for index, batch in enumerate(candidate.batches):
        path = f'$.schedule.batches[{index}]'
        if not 1 <= len(batch) <= 2:
            fail('invalid_batch_size', path, size=len(batch))
        robots = [assignments[task].robot for task in batch]
        for robot in ('UR5e', 'Fanuc'):
            if robots.count(robot) > 1:
                fail('robot_resource_conflict', path, robot=robot)
        for task in batch:
            positions.setdefault(task, index)
    for name, pose in candidate.layout:
        if not yaw_in_domain(pose.yaw):
            fail('resource_yaw_outside_domain', '$.layout.' + name + '.yaw', resource=name)
    # Structural failures never need geometry, a simulator, or domain assets.
    if result['failure_reasons']:
        result['in_domain'] = False
        return result
    try:
        definition = load_case2_domain_definition() if definition is None else definition
    except DomainDefinitionError as exc:
        fail('domain_definition_unavailable', '$', error=str(exc))
        result['status'] = 'configuration_error'
        return result
    footprints = dict(definition.footprints)
    missing = set(RESOURCES) - set(footprints)
    if (set(footprints) - set(RESOURCES) or missing != set(definition.pending_footprints)
            or not missing.issubset(BASES)):
        fail('domain_definition_unavailable', '$', error='Inconsistent footprint coverage')
        result['status'] = 'configuration_error'
        return result
    result['input_sha256'] = dict(definition.input_sha256)
    result['base_footprint_provenance'] = copy.deepcopy(dict(definition.base_footprint_provenance))
    for task, allowed in definition.allowed_assignments:
        assignment = assignments[task]
        if (assignment.robot, assignment.grasp_variant) not in allowed:
            fail('unsupported_assignment_proposal', '$.allocation.' + task, task=task)
        result['assignment_proposals'].append({'task': task, 'robot': assignment.robot,
            'grasp_variant': assignment.grasp_variant, 'physical_status': 'not_run'})
    for task, parents in definition.predecessors:
        for parent in parents:
            if parent != 'P0' and positions[parent] >= positions[task]:
                fail('dag_precedence_violated', '$.schedule.batches', predecessor=parent, task=task,
                     predecessor_batch=positions[parent], task_batch=positions[task])
    poses = dict(candidate.layout)
    polygons = {name: tuple(_world_corners(poses[name], box) for box in boxes)
                for name, boxes in footprints.items()}
    x0, x1, y0, y1 = definition.table_bounds
    for name in RESOURCES:
        if name in polygons:
            # Solve the exact admissible translation interval for this yaw.
            # Comparing candidate origins with this interval keeps inclusive
            # boundary contact without a tolerance or center/vertex rounding.
            local_pose = PlanarPose(0., 0., poses[name].yaw)
            vertices = [point for box in footprints[name] for point in _world_corners(local_pose, box)]
            allowed = (x0-min(x for x,y in vertices), x1-max(x for x,y in vertices),
                       y0-min(y for x,y in vertices), y1-max(y for x,y in vertices))
            if not (allowed[0] <= poses[name].x <= allowed[1] and allowed[2] <= poses[name].y <= allowed[3]):
                fail('resource_footprint_outside_table', '$.layout.' + name, resource=name)
        else:
            pose = poses[name]
            if not (x0 <= pose.x <= x1 and y0 <= pose.y <= y1):
                fail('resource_origin_outside_table', '$.layout.' + name, resource=name)
            result['deferred_checks'].append({'code': 'base_footprint_unavailable', 'resource': name,
                'reason': dict(definition.pending_footprint_reasons).get(name, 'Required mounting geometry unavailable'),
                'checks': ['footprint_containment', 'inter_resource_overlap']})
    for a, b in combinations(RESOURCES, 2):
        if a in polygons and b in polygons and any(rectangles_overlap(pa, pb) for pa in polygons[a] for pb in polygons[b]):
            fail('resource_footprints_overlap', '$.layout', resources=[a, b])
    result['candidate_valid'] = not result['failure_reasons']
    result['validation_complete'] = not result['deferred_checks']
    result['in_domain'] = (True if result['validation_complete'] else None) if result['candidate_valid'] else False
    result['status'] = ('valid' if result['validation_complete'] else 'valid_for_implemented_checks') if result['candidate_valid'] else 'invalid_candidate'
    return result
