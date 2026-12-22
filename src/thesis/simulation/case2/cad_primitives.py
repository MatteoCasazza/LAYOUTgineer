"""Existing two-order STEP Boolean primitive; CAD imports are lazy."""
import math
import numpy as np


def move_step(shape, matrix):
    import cadquery as cq
    # gp_Trsf accepts a rigid 3x4 matrix; no scaling of STEP vertices.
    from OCP.gp import gp_Trsf
    tr = gp_Trsf()
    tr.SetValues(*np.asarray(matrix)[:3, :].reshape(-1).tolist())
    return shape.moved(cq.Location(tr))


def boolean_common(moving, obstacle):
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    try:
        op = BRepAlgoAPI_Common(moving.wrapped, obstacle.wrapped)
        op.SetRunParallel(False)
        op.Build()
        if not op.IsDone():
            raise ValueError('Boolean IsDone false')
        common = cq.Shape.cast(op.Shape())
        volume = abs(common.Volume())
        valid = common.isValid()
        if not valid or not math.isfinite(volume) or volume > min(abs(moving.Volume()), abs(obstacle.Volume())):
            raise ValueError('Invalid common or non-finite/out-of-bounds volume')
        return {'reliable': True, 'intersection_volume_mm3': volume, 'common_valid': valid,
                'common_solid_count': len(common.Solids()), 'IsDone': True, 'kernel_fuzzy_value_mm': op.FuzzyValue()}
    except Exception as exc:
        return {'reliable': False, 'intersection_volume_mm3': None, 'error': f'{type(exc).__name__}: {exc}'}


def shape_bounds(shape):
    box = shape.BoundingBox()
    return [[box.xmin, box.ymin, box.zmin], [box.xmax, box.ymax, box.zmax]]


def audit_pair(moving, obstacle):
    forward, reverse = boolean_common(moving, obstacle), boolean_common(obstacle, moving)
    reliable = forward['reliable'] and reverse['reliable']
    if reliable:
        reliable = (forward['intersection_volume_mm3'] > 0) == (reverse['intersection_volume_mm3'] > 0)
    return {'reliable': reliable, 'intersection_volume_mm3': forward['intersection_volume_mm3'] if reliable else None,
            'forward': forward, 'reverse': reverse,
            'moving_AABB_mm': shape_bounds(moving) if reliable else None,
            'obstacle_AABB_mm': shape_bounds(obstacle) if reliable else None,
            'classification': 'unresolved' if not reliable else 'CAD_volumetric_collision' if forward['intersection_volume_mm3'] > 0 else 'no_CAD_volumetric_intersection'}
