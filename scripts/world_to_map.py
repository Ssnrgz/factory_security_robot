#!/usr/bin/env python3
"""Build the patrol reference map straight from a Gazebo world's collision geometry.

The anomaly detector flags anything the LiDAR sees that is NOT on this map, so the map
has to be exact and in the world frame (the waypoints and the AMCL start pose are
world coordinates). A SLAM map is neither: it starts at the robot's spawn pose and it
has smeared edges. This script slices every collision mesh/box/cylinder of the world
between --z-min and --z-max (the band the robot body and its LiDAR occupy), rasterises
the slice outlines, and flood-fills the free space reachable from the spawn point.
Everything the robot cannot reach (shelf footprints, the space outside the walls) is
marked occupied: a slice only gives outlines, and left "unknown" those interiors would be
open to a planner that allows unknown space.

Needs pycollada for .dae meshes:  pip install pycollada
Example:
  GAZEBO_MODEL_PATH=$(ros2 pkg prefix aws_robomaker_small_warehouse_world)/share/\
aws_robomaker_small_warehouse_world/models \
  python3 scripts/world_to_map.py worlds/aws_factory_saved.world maps/aws_warehouse
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np


# --- poses -------------------------------------------------------------------------------

def pose_matrix(text):
    """SDF pose 'x y z roll pitch yaw' -> 4x4 homogeneous transform."""
    v = [float(t) for t in (text or '').split()] + [0.0] * 6
    x, y, z, r, p, w = v[:6]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), \
        math.cos(w), math.sin(w)
    m = np.eye(4)
    m[:3, :3] = [
        [cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
        [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
        [-sp, cp * sr, cp * cr],
    ]
    m[:3, 3] = [x, y, z]
    return m


def child_pose(elem):
    p = elem.find('pose')
    return pose_matrix(p.text if p is not None else None)


# --- geometry -> triangles (world frame) ---------------------------------------------------

def resolve_uri(uri, world_dir):
    if uri.startswith('model://'):
        rel = uri[len('model://'):]
        for root in os.environ.get('GAZEBO_MODEL_PATH', '').split(os.pathsep):
            if root and os.path.isfile(os.path.join(root, rel)):
                return os.path.join(root, rel)
        raise FileNotFoundError(f'{uri} not found in GAZEBO_MODEL_PATH')
    if uri.startswith('file://'):
        uri = uri[len('file://'):]
    return uri if os.path.isabs(uri) else os.path.join(world_dir, uri)


def dae_triangles(path):
    import collada  # imported lazily: only needed for mesh worlds
    mesh = collada.Collada(path, ignore=[collada.common.DaeUnsupportedError,
                                         collada.common.DaeBrokenRefError])
    tris = []
    for geom in mesh.scene.objects('geometry'):
        for prim in geom.primitives():
            if isinstance(prim, collada.triangleset.BoundTriangleSet):
                tris.append(prim.vertex[prim.vertex_index])
            elif hasattr(prim, 'triangleset'):
                ts = prim.triangleset()
                tris.append(ts.vertex[ts.vertex_index])
    if not tris:
        return np.zeros((0, 3, 3))
    # pycollada applies node transforms but not <unit>; meshes here are in metres.
    return np.concatenate(tris).astype(float) * mesh.assetInfo.unitmeter


def box_triangles(size):
    sx, sy, sz = (float(t) / 2 for t in size.split())
    c = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(faces)]


def cylinder_triangles(radius, length, n=32):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([radius * np.cos(a), radius * np.sin(a)], 1)
    lo = np.c_[ring, np.full(n, -length / 2)]
    hi = np.c_[ring, np.full(n, length / 2)]
    j = (np.arange(n) + 1) % n
    return np.concatenate([np.stack([lo, lo[j], hi], 1), np.stack([lo[j], hi[j], hi], 1)])


def geometry_triangles(geom, world_dir):
    for g in geom:
        if g.tag == 'mesh':
            tri = dae_triangles(resolve_uri(g.findtext('uri').strip(), world_dir))
            scale = np.array([float(t) for t in (g.findtext('scale') or '1 1 1').split()])
            return tri * scale
        if g.tag == 'box':
            return box_triangles(g.findtext('size'))
        if g.tag == 'cylinder':
            return cylinder_triangles(float(g.findtext('radius')), float(g.findtext('length')))
    return np.zeros((0, 3, 3))  # plane, sphere, ...: nothing the LiDAR band cares about


def world_triangles(world_file, skip_models):
    world_dir = os.path.dirname(os.path.abspath(world_file))
    world = ET.parse(world_file).getroot().find('world')
    # A saved world also has a <state> block, and Gazebo places models where <state> says,
    # not where the <model> element says (the pallet jack differs by 1.9 m and 90 deg here).
    state_pose = {}
    state = world.find('state')
    if state is not None:
        for m in state.findall('model'):
            if m.find('pose') is not None:
                state_pose[m.get('name')] = pose_matrix(m.findtext('pose'))
    out = []
    for model in world.findall('model'):
        if model.get('name') in skip_models:
            continue
        m_tf = state_pose.get(model.get('name'), child_pose(model))
        for link in model.findall('link'):
            l_tf = m_tf @ child_pose(link)
            for col in link.findall('collision'):
                tri = geometry_triangles(col.find('geometry'), world_dir)
                if len(tri):
                    tf = l_tf @ child_pose(col)
                    h = np.c_[tri.reshape(-1, 3), np.ones(tri.shape[0] * 3)]
                    out.append((h @ tf.T)[:, :3].reshape(-1, 3, 3))
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


# --- slicing & rasterising ------------------------------------------------------------------

def slice_segments(tri, z):
    """Line segments where the plane Z=z cuts the triangles."""
    d = tri[:, :, 2] - z
    s = np.sign(d)
    crossing = ~((s > 0).all(1) | (s < 0).all(1))
    segs = []
    for t, dd in zip(tri[crossing], d[crossing]):
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if dd[i] == 0:
                pts.append(t[i, :2])
            if dd[i] * dd[j] < 0:
                k = dd[i] / (dd[i] - dd[j])
                pts.append(t[i, :2] + k * (t[j, :2] - t[i, :2]))
        if len(pts) >= 2:
            segs.append((pts[0], pts[1]))
    return segs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('world')
    ap.add_argument('out_prefix', help='writes <prefix>.pgm and <prefix>.yaml')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--z-min', type=float, default=0.05)
    ap.add_argument('--z-max', type=float, default=0.45)
    ap.add_argument('--z-step', type=float, default=0.02)
    ap.add_argument('--margin', type=float, default=1.0)
    ap.add_argument('--seed', type=float, nargs=2, default=(-6.39, 9.22),
                    help='a free point inside the building (the robot spawn)')
    ap.add_argument('--skip', nargs='*', default=[], help='model names to leave out')
    a = ap.parse_args()

    tri = world_triangles(a.world, set(a.skip))
    zs = np.arange(a.z_min, a.z_max + 1e-9, a.z_step)
    segs = [s for z in zs for s in slice_segments(tri, z)]
    if not segs:
        sys.exit('no geometry inside the z band')
    pts = np.array([p for s in segs for p in s])
    lo = pts.min(0) - a.margin
    hi = pts.max(0) + a.margin
    w, h = (np.ceil((hi - lo) / a.resolution)).astype(int)

    occ = np.zeros((h, w), np.uint8)   # row 0 = lowest y (flipped when written)
    for p, q in segs:
        p_px = tuple(np.floor((p - lo) / a.resolution).astype(int))
        q_px = tuple(np.floor((q - lo) / a.resolution).astype(int))
        cv2.line(occ, p_px, q_px, 255, 1)

    # Free = reachable from the seed without crossing an obstacle; the rest is unknown.
    free = np.zeros((h + 2, w + 2), np.uint8)
    seed = tuple(np.floor((np.array(a.seed) - lo) / a.resolution).astype(int))
    if occ[seed[1], seed[0]]:
        sys.exit(f'seed {a.seed} lies on an obstacle')
    cv2.floodFill(occ.copy(), free, seed, 128, flags=4 | (1 << 8) | cv2.FLOODFILL_MASK_ONLY)
    free = free[1:-1, 1:-1].astype(bool)

    img = np.zeros((h, w), np.uint8)         # occupied unless reachable
    img[free] = 254
    img = np.flipud(img)
    cv2.imwrite(a.out_prefix + '.pgm', img)
    with open(a.out_prefix + '.yaml', 'w') as f:
        f.write(f'# Generated by scripts/world_to_map.py from {os.path.basename(a.world)}\n'
                f'# (collision geometry sliced at z = {a.z_min:.2f}..{a.z_max:.2f} m).\n'
                f'image: {os.path.basename(a.out_prefix)}.pgm\n'
                f'mode: trinary\nresolution: {a.resolution}\n'
                f'origin: [{lo[0]:.3f}, {lo[1]:.3f}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{len(tri)} triangles, {len(segs)} segments -> {w}x{h} cells, '
          f'origin ({lo[0]:.2f}, {lo[1]:.2f}), free {free.mean():.0%}')


if __name__ == '__main__':
    main()
