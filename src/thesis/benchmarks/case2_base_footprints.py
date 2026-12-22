"""Static XY mounting-link envelopes, no arm/workspace or physics backend.

Rectangles are conservative projections of existing collision geometry.
No new dimensional allowance and no Bullet collision margin are added.
"""
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np

from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG
from thesis.kinematics.ur5e_kinematics import origin_transform

ROOT = Path(__file__).resolve().parents[3]
POLICY_VERSION = 'case2_mounting_collision_projection_v1'
FANUC_PROXY = ROOT / 'assets/case2/fanuc_proxy/v1/fanuc_collision_proxy_v1.json'


class BaseFootprintUnavailable(ValueError):
    pass


def _hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _vector(text, default):
    values = np.array([float(x) for x in text.split()] if text is not None else default)
    if values.shape != (3,) or not np.isfinite(values).all():
        raise BaseFootprintUnavailable('Invalid existing model vector')
    return values


def _origin(element):
    if element is None:
        return np.eye(4)
    return origin_transform(_vector(element.get('xyz'), [0., 0., 0.]),
                            _vector(element.get('rpy'), [0., 0., 0.]))


def _rectangle(low, high):
    if not np.isfinite([low, high]).all() or np.any(high <= low):
        raise BaseFootprintUnavailable('Degenerate/nonfinite mounting projection')
    return [float((low[0]+high[0])/2), float((low[1]+high[1])/2),
            float(high[0]-low[0]), float(high[1]-low[1])]


def _bounds(rectangles):
    low = np.min([[x-l/2, y-w/2] for x,y,l,w in rectangles], axis=0)
    high = np.max([[x+l/2, y+w/2] for x,y,l,w in rectangles], axis=0)
    return {'min': low.tolist(), 'max': high.tolist(), 'size': (high-low).tolist()}


def _stl_vertices(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise BaseFootprintUnavailable('Missing binary STL header')
    count = struct.unpack_from('<I', data, 80)[0]
    if count == 0 or len(data) != 84 + 50*count:
        raise BaseFootprintUnavailable('Unsupported/truncated binary STL')
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3,3)), ('attribute', '<u2')])
    vertices = np.ndarray(count, dtype=dtype, buffer=data, offset=84)['vertices'].reshape(-1,3).astype(float)
    if not np.isfinite(vertices).all():
        raise BaseFootprintUnavailable('Nonfinite mounting mesh')
    return vertices


def measure_ur5e_base(urdf_path=None):
    try:
        path = Path(urdf_path or ROOT / UR5E_HANDE_KITTING_CONFIG.urdf_path).resolve()
        robot = ET.parse(path).getroot()
        links = {link.get('name'): link for link in robot.findall('link')}
        joints = robot.findall('joint')
        children = {joint.find('child').get('link') for joint in joints}
        roots = set(links)-children
        if len(roots) != 1:
            raise BaseFootprintUnavailable('Ambiguous UR5e root frame')
        root = roots.pop()
        frames = {root: np.eye(4)}
        # Follow only fixed descendants of the mounting root. Every moving arm
        # joint terminates traversal, so shoulder/arm/tool meshes never enter.
        todo = [root]
        while todo:
            parent = todo.pop()
            for joint in joints:
                if joint.get('type') != 'fixed' or joint.find('parent').get('link') != parent:
                    continue
                child = joint.find('child').get('link')
                if child in frames:
                    raise BaseFootprintUnavailable('Cyclic fixed mounting links')
                frames[child] = frames[parent] @ _origin(joint.find('origin'))
                todo.append(child)
        if 'base_link' not in frames:
            raise BaseFootprintUnavailable('base_link is not fixed to the mounting root')
        rectangles, components = [], []
        hashes = {path.relative_to(ROOT).as_posix(): _hash(path)}
        for name in sorted(frames):
            for collision in links[name].findall('collision'):
                geometry = collision.find('geometry')
                mesh = geometry.find('mesh') if geometry is not None else None
                if mesh is None:
                    raise BaseFootprintUnavailable('Unsupported fixed mounting collision geometry')
                filename = mesh.get('filename', '')
                if '://' in filename:
                    raise BaseFootprintUnavailable('Unresolved mounting mesh URI')
                mesh_path = (path.parent / filename).resolve()
                if ROOT not in mesh_path.parents:
                    raise BaseFootprintUnavailable('Mounting mesh outside repository')
                scale = _vector(mesh.get('scale'), [1., 1., 1.])
                if np.any(scale <= 0):
                    raise BaseFootprintUnavailable('Invalid mounting mesh scale')
                vertices = _stl_vertices(mesh_path) * scale
                transform = frames[name] @ _origin(collision.find('origin'))
                world = vertices @ transform[:3,:3].T + transform[:3,3]
                low, high = world[:,:2].min(axis=0), world[:,:2].max(axis=0)
                rectangles.append(_rectangle(low, high))
                hashes[mesh_path.relative_to(ROOT).as_posix()] = _hash(mesh_path)
                components.append({'link': name, 'mesh': mesh_path.relative_to(ROOT).as_posix(),
                    'scale': scale.tolist(), 'T_candidate_root_collision': transform.tolist(),
                    'raw_projected_bounds_m': {'min':low.tolist(), 'max':high.tolist()}})
        if not rectangles:
            raise BaseFootprintUnavailable('No fixed mounting collision mesh')
        return {'resource':'UR5e_base', 'policy_version':POLICY_VERSION, 'rectangles':rectangles,
            'frame':root, 'representation':'union of local XY AABB projections of fixed mounting collision meshes',
            'components':components, 'bounds_local_m':_bounds(rectangles),
            'additional_domain_margin_m':0., 'bullet_margin_applied':False,
            'margin_policy':'Collision mesh as stored, no new padding; Bullet margins excluded.',
            'scope':'Model mounting geometry only; no moving arm/workspace, no manufacturer clearance certification.',
            'input_sha256':hashes}
    except BaseFootprintUnavailable:
        raise
    except (OSError, ValueError, KeyError, AttributeError, ET.ParseError) as exc:
        raise BaseFootprintUnavailable('Cannot derive UR5e mounting footprint: ' + str(exc)) from exc


def measure_fanuc_base(proxy_path=None):
    try:
        path = Path(proxy_path or FANUC_PROXY).resolve()
        proxy = json.loads(path.read_text(encoding='utf-8'))
        if proxy['units'] != 'm/rad' or proxy['proxy_version'] != 'fanuc-crx10ial-box-proxy-v1':
            raise BaseFootprintUnavailable('Unsupported Fanuc proxy convention')
        padding = proxy['padding_m']
        if isinstance(padding, bool) or not isinstance(padding, (int, float)) or not np.isfinite(padding) or padding < 0:
            raise BaseFootprintUnavailable('Invalid configured Fanuc proxy padding')
        rectangles = []
        primitives = proxy['links']['base']['primitives']
        for primitive in primitives:
            if primitive['type'] != 'box' or primitive['rpy_rad'] != [0,0,0]:
                raise BaseFootprintUnavailable('Unsupported base proxy primitive/orientation')
            center, size = np.array(primitive['xyz_m']), np.array(primitive['size_m'])
            if center.shape != (3,) or size.shape != (3,) or not np.isfinite([center,size]).all() or np.any(size <= 0):
                raise BaseFootprintUnavailable('Invalid base proxy box')
            rectangles.append([float(center[0]), float(center[1]), float(size[0]), float(size[1])])
        if not rectangles:
            raise BaseFootprintUnavailable('Empty Fanuc mounting proxy')
        return {'resource':'Fanuc_base', 'policy_version':POLICY_VERSION, 'rectangles':rectangles, 'frame':'base',
            'representation':'union of XY projections of links.base.primitives only',
            'source':path.relative_to(ROOT).as_posix(), 'bounds_local_m':_bounds(rectangles),
            'existing_proxy_padding_m':proxy['padding_m'], 'additional_domain_margin_m':0.,
            'bullet_margin_applied':False,
            'margin_policy':'Configured proxy padding already baked into size_m; do not add it again. Bullet margin excluded.',
            'scope':'Conservative existing model proxy; manufacturer base geometry and mounting tolerances not certified.',
            'source_urdf_sha256':proxy['source_urdf_sha256'], 'source_zip_sha256':proxy['source_zip_sha256'],
            'input_sha256':{path.relative_to(ROOT).as_posix():_hash(path)}}
    except BaseFootprintUnavailable:
        raise
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise BaseFootprintUnavailable('Cannot derive Fanuc mounting footprint: ' + str(exc)) from exc


def load_base_footprints():
    """Return available model measurements and explicit failures, never guesses."""
    measured, missing = {}, {}
    for resource, measure in (('UR5e_base',measure_ur5e_base), ('Fanuc_base',measure_fanuc_base)):
        try:
            measured[resource] = measure()
        except BaseFootprintUnavailable as exc:
            missing[resource] = str(exc)
    return measured, missing
