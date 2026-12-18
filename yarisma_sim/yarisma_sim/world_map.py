"""
Occupancy map straight from a Gazebo world file.

The map Nav2 localizes against should contain exactly what the 2D scan can see.
Instead of driving the car around with SLAM, every collision shape of the world
is intersected with the height band that pointcloud_to_laserscan keeps
(config/pointcloud_to_laserscan.yaml) and rasterized. The result is exact,
reproducible and regenerated in one command when the track changes.

World poses come from the world's <state> block when present (Gazebo saves the
models' current poses there and applies them on load), otherwise they are
composed from the nested <pose> elements.
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

# Axis-aligned bounds (xmin, xmax, ymin, ymax, zmin, zmax) [m] of meshes used by
# the track, measured from the meshes (DRC jersey barrier: COLLADA node scale 0.025).
KNOWN_MESHES = {
    'jersey_barrier.dae': (-0.304, 0.304, -0.931, 0.870, 0.0, 1.050),
}


@dataclass
class Shape:
    name: str
    corners: np.ndarray  # (8, 3) world coordinates of the shape's bounding box


def _pose(text):
    v = [float(x) for x in (text or '').split()] if text else []
    v += [0.0] * (6 - len(v))
    return v


def _matrix(pose):
    x, y, z, roll, pitch, yaw = pose
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = [x, y, z]
    return m


def _local_pose(elem):
    p = elem.find('pose')
    return _matrix(_pose(p.text if p is not None else None))


def _bounds(geometry):
    """Local bounding box of a collision geometry, or None if it has no extent we map."""
    box = geometry.find('box')
    if box is not None:
        sx, sy, sz = (float(v) for v in box.findtext('size').split())
        return (-sx / 2, sx / 2, -sy / 2, sy / 2, -sz / 2, sz / 2)
    cyl = geometry.find('cylinder')
    if cyl is not None:
        r, h = float(cyl.findtext('radius')), float(cyl.findtext('length'))
        return (-r, r, -r, r, -h / 2, h / 2)
    sph = geometry.find('sphere')
    if sph is not None:
        r = float(sph.findtext('radius'))
        return (-r, r, -r, r, -r, r)
    mesh = geometry.find('mesh')
    if mesh is not None:
        uri = mesh.findtext('uri', '')
        key = uri.rsplit('/', 1)[-1]
        if key not in KNOWN_MESHES:
            raise ValueError(f'unknown mesh {uri}: add its bounds to KNOWN_MESHES')
        b = KNOWN_MESHES[key]
        s = [float(v) for v in mesh.findtext('scale', '1 1 1').split()]
        return (b[0] * s[0], b[1] * s[0], b[2] * s[1], b[3] * s[1], b[4] * s[2], b[5] * s[2])
    return None  # plane, heightmap, ...: not an obstacle


def _corners(b, world_from_local):
    pts = np.array([[x, y, z, 1.0] for x in b[:2] for y in b[2:4] for z in b[4:]])
    return (world_from_local @ pts.T).T[:, :3]


def collision_shapes(world_file):
    """All collision shapes of a world as world-frame bounding boxes."""
    world = ET.parse(world_file).getroot().find('world')
    state = world.find('state')
    shapes = []

    def state_child(state_elem, tag, name):
        if state_elem is None:
            return None
        for c in state_elem.findall(tag):
            if c.get('name') == name:
                return c
        return None

    def walk_model(model, parent_tf, state_model, path):
        s_pose = state_model.find('pose') if state_model is not None else None
        model_tf = (_matrix(_pose(s_pose.text)) if s_pose is not None
                    else parent_tf @ _local_pose(model))
        for link in model.findall('link'):
            s_link = state_child(state_model, 'link', link.get('name'))
            s_lp = s_link.find('pose') if s_link is not None else None
            link_tf = (_matrix(_pose(s_lp.text)) if s_lp is not None
                       else model_tf @ _local_pose(link))
            for col in link.findall('collision'):
                geom = col.find('geometry')
                b = _bounds(geom) if geom is not None else None
                if b is not None:
                    shapes.append(Shape(f"{path}/{link.get('name')}/{col.get('name')}",
                                        _corners(b, link_tf @ _local_pose(col))))
        for child in model.findall('model'):
            walk_model(child, model_tf, state_child(state_model, 'model', child.get('name')),
                       f"{path}/{child.get('name')}")

    for model in world.findall('model'):
        walk_model(model, np.eye(4), state_child(state, 'model', model.get('name')),
                   model.get('name'))
    return shapes


def ground_top(shapes):
    """Return (surface height, shape) of the largest flat shape: the track pad."""
    flat = [s for s in shapes if np.ptp(s.corners[:, 2]) < 1.0]
    if not flat:
        raise ValueError('no flat collision shape (track pad) found in the world')
    pad = max(flat, key=lambda s: np.ptp(s.corners[:, 0]) * np.ptp(s.corners[:, 1]))
    return float(pad.corners[:, 2].max()), pad


def _inside_convex(px, py, poly):
    """Vectorised point-in-convex-polygon test (poly counter-clockwise)."""
    inside = np.ones(px.shape, bool)
    for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, axis=0)):
        inside &= (x1 - x0) * (py - y0) - (y1 - y0) * (px - x0) >= -1e-9
    return inside


def _hull(points):
    pts = sorted(set(map(tuple, np.round(points, 6))))
    if len(pts) < 3:
        return np.array(pts)

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) -
                                     (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(pts), half(reversed(pts))
    return np.array(lower[:-1] + upper[:-1])


def rasterize(world_file, resolution=0.1, band=(0.40, 2.30), margin=2.0):
    """
    Occupancy grid of a world.

    band: heights above the drive surface that the scan sees. Shapes overlapping
    it are obstacles. Everything off the track pad is marked occupied (the car
    would drive off the edge).

    Returns (grid, origin_xy, info) with grid[row, col], row 0 = lowest y, values
    0 = free, 100 = occupied.
    """
    shapes = collision_shapes(world_file)
    z0, pad = ground_top(shapes)
    lo, hi = z0 + band[0], z0 + band[1]
    xmin, ymin = pad.corners[:, :2].min(axis=0) - margin
    xmax, ymax = pad.corners[:, :2].max(axis=0) + margin
    w, h = int(math.ceil((xmax - xmin) / resolution)), int(math.ceil((ymax - ymin) / resolution))
    cx = xmin + (np.arange(w) + 0.5) * resolution
    cy = ymin + (np.arange(h) + 0.5) * resolution
    gx, gy = np.meshgrid(cx, cy)

    grid = np.full((h, w), 100, np.uint8)
    grid[_inside_convex(gx, gy, _hull(pad.corners[:, :2]))] = 0

    obstacles = 0
    for s in shapes:
        if s is pad or s.corners[:, 2].max() < lo or s.corners[:, 2].min() > hi:
            continue
        poly = _hull(s.corners[:, :2])
        if len(poly) < 3:
            continue
        x0, y0 = poly.min(axis=0)
        x1, y1 = poly.max(axis=0)
        c0, c1 = np.searchsorted(cx, [x0 - resolution, x1 + resolution])
        r0, r1 = np.searchsorted(cy, [y0 - resolution, y1 + resolution])
        sub = _inside_convex(gx[r0:r1, c0:c1], gy[r0:r1, c0:c1], poly)
        if sub.any():
            grid[r0:r1, c0:c1][sub] = 100
            obstacles += 1
    info = {'ground_z': z0, 'band_world': (lo, hi), 'obstacles': obstacles,
            'shapes': len(shapes)}
    return grid, (float(xmin), float(ymin)), info


def write_map(grid, origin, resolution, prefix):
    """Write <prefix>.pgm / <prefix>.yaml in map_server's trinary format."""
    img = np.where(grid >= 50, 0, 254).astype(np.uint8)[::-1]  # pgm row 0 = top (max y)
    name = prefix.rsplit('/', 1)[-1]
    with open(prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
        f.write(img.tobytes())
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {resolution}\n'
                f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
