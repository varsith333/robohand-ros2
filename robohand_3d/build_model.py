#!/usr/bin/env python3
"""Generate the RoboHand 3D model from its URDF geometry (no dependencies).

Outputs (into robohand_3d/):
    robohand_home.obj/.mtl    assembled robot, arm stowed straight up
    robohand_reach.obj/.mtl   pre-grasp pose (reaching forward-down)
    robohand_carry.obj/.mtl   carrying pose (swung back over the cargo deck)
    robohand_home.stl         binary STL, HOME pose (universal fallback)
    links/<link>.obj          each link in its OWN local frame
                              (for building an articulated robot in RoboDK)

Geometry + colors mirror src/robohand_description/urdf/robohand.urdf.xacro.
Pure stdlib: struct/math only.
"""
import math
import os
import struct

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'robohand_3d')
LINKS_OUT = os.path.join(OUT, 'links')

# ------------------------------------------------------------ transforms
def rpy_mat(r, p, y):
    """URDF fixed-axis R = Rz(y) * Ry(p) * Rx(r)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ]

def axis_rot(axis, q):
    x, y, z = axis
    c, s = math.cos(q), math.sin(q)
    t = 1 - c
    return [
        [t * x * x + c,     t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c,     t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]

def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]

def apply(R, v):
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])

# ------------------------------------------------------------ primitives
def box(sx, sy, sz):
    hx, hy, hz = sx / 2, sy / 2, sz / 2
    v = [(-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
         (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
             (3, 7, 6, 2), (1, 2, 6, 5), (3, 0, 4, 7)]
    tris = []
    for a, b, c, d in quads:
        tris.append((v[a], v[b], v[c]))
        tris.append((v[a], v[c], v[d]))
    return tris

def cylinder(r, length, n=32):
    h = length / 2
    ring_b = [(r * math.cos(2 * math.pi * i / n),
               r * math.sin(2 * math.pi * i / n), -h) for i in range(n)]
    ring_t = [(x, y, h) for x, y, _ in ring_b]
    cb, ct = (0, 0, -h), (0, 0, h)
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris.append((ring_b[i], ring_b[j], ring_t[j]))   # side
        tris.append((ring_b[i], ring_t[j], ring_t[i]))
        tris.append((ct, ring_t[i], ring_t[j]))          # top cap
        tris.append((cb, ring_b[j], ring_b[i]))          # bottom cap
    return tris

def sphere(r, n=24, m=16):
    def pt(i, j):
        th = 2 * math.pi * i / n
        ph = math.pi * j / m
        return (r * math.sin(ph) * math.cos(th),
                r * math.sin(ph) * math.sin(th),
                r * math.cos(ph))
    tris = []
    for j in range(m):
        for i in range(n):
            i2 = (i + 1) % n
            a, b = pt(i, j), pt(i2, j)
            c, d = pt(i2, j + 1), pt(i, j + 1)
            if j > 0:
                tris.append((a, b, c))
            if j < m - 1:
                tris.append((a, c, d))
    return tris

# ------------------------------------------- robot definition (from xacro)
# link: (name, parent, joint_xyz, joint_rpy, axis, qname, visuals)
# visual: (kind, params, local_xyz, local_rpy, color)
B = (0.15, 0.35, 0.85)          # base blue
BLACK = (0.10, 0.10, 0.10)
GREY = (0.50, 0.50, 0.50)
DGREY = (0.25, 0.25, 0.25)
TEAL = (0.00, 0.60, 0.60)
DECK = (0.75, 0.75, 0.78)
RAIL = (0.55, 0.55, 0.60)
WHITE = (0.92, 0.92, 0.92)      # ABB-style arm links
JOINT = (0.25, 0.25, 0.25)      # dark joint barrels
DARK = (0.15, 0.15, 0.15)
FINGER = (0.80, 0.80, 0.82)      # metallic jaws
REDBOX = (0.90, 0.10, 0.10)      # pick_target box, same as warehouse.sdf
# NOTE: proportions + gripper styling below are 3D-model-only (ABB-style
# chunky links, hex gripper body, metal jaws). The URDF/Gazebo/RViz robot
# is intentionally left unchanged.

ROBOT = [
    ('base_link', 'base_footprint', (0, 0, 0.16), (0, 0, 0), None, None, [
        ('box', (0.55, 0.45, 0.16), (0, 0, 0), (0, 0, 0), B)]),
    ('left_wheel_link', 'base_link', (0, 0.25, -0.08), (-math.pi / 2, 0, 0),
     (0, 0, 1), None, [('cyl', (0.08, 0.05), (0, 0, 0), (0, 0, 0), BLACK)]),
    ('right_wheel_link', 'base_link', (0, -0.25, -0.08), (-math.pi / 2, 0, 0),
     (0, 0, 1), None, [('cyl', (0.08, 0.05), (0, 0, 0), (0, 0, 0), BLACK)]),
    ('front_caster_link', 'base_link', (0.225, 0, -0.13), (0, 0, 0),
     None, None, [('sph', (0.03,), (0, 0, 0), (0, 0, 0), GREY)]),
    ('rear_caster_link', 'base_link', (-0.225, 0, -0.13), (0, 0, 0),
     None, None, [('sph', (0.03,), (0, 0, 0), (0, 0, 0), GREY)]),
    ('lidar_mast_link', 'base_link', (-0.195, 0, 0.08), (0, 0, 0),
     None, None, [('cyl', (0.02, 0.35), (0, 0, 0), (0, 0, 0), DGREY)]),
    ('lidar_link', 'lidar_mast_link', (0, 0, 0.205), (0, 0, 0),
     None, None, [('cyl', (0.05, 0.06), (0, 0, 0), (0, 0, 0), TEAL)]),
    ('cargo_deck_link', 'base_link', (-0.03, 0, 0.08), (0, 0, 0), None, None, [
        ('box', (0.26, 0.38, 0.02), (0, 0, 0.01), (0, 0, 0), DECK),
        ('box', (0.015, 0.38, 0.06), (-0.1225, 0, 0.04), (0, 0, 0), RAIL),
        ('box', (0.015, 0.38, 0.06), (0.1225, 0, 0.04), (0, 0, 0), RAIL),
        ('box', (0.26, 0.015, 0.06), (0, 0.1825, 0.04), (0, 0, 0), RAIL),
        ('box', (0.26, 0.015, 0.06), (0, -0.1825, 0.04), (0, 0, 0), RAIL),
        # delivered cargo (red pick box, sits on the plate corner)
        ('box', (0.06, 0.06, 0.06), (-0.06, 0.10, 0.05), (0, 0, 0), REDBOX)]),
    ('arm_base_link', 'base_link', (0.155, 0, 0.08), (0, 0, 0),
     None, None, [('cyl', (0.06, 0.08), (0, 0, 0), (0, 0, 0), WHITE)]),
    # chunky ABB-style links: barrels proud of the links by only ~5 mm so
    # joints read as clean dark rings instead of lumps
    ('shoulder_link', 'arm_base_link', (0, 0, 0.04), (0, 0, 0),
     (0, 0, 1), 'pan', [
        ('box', (0.10, 0.10, 0.11), (0, 0, 0.055), (0, 0, 0), WHITE),
        ('cyl', (0.055, 0.13), (0, 0, 0.10), (math.pi / 2, 0, 0), JOINT)]),
    ('upper_arm_link', 'shoulder_link', (0, 0, 0.10), (0, 0, 0),
     (0, 1, 0), 'lift', [
        ('box', (0.09, 0.09, 0.30), (0, 0, 0.15), (0, 0, 0), WHITE)]),
    ('forearm_link', 'upper_arm_link', (0, 0, 0.30), (0, 0, 0),
     (0, 1, 0), 'elbow', [
        ('box', (0.07, 0.07, 0.26), (0, 0, 0.13), (0, 0, 0), WHITE),
        ('cyl', (0.05, 0.115), (0, 0, 0.0), (math.pi / 2, 0, 0), JOINT),
        ('cyl', (0.04, 0.11), (0, 0, 0.26), (math.pi / 2, 0, 0), JOINT)]),
    # ABB-style gripper (model-only): dark hexagonal body, long metal jaws
    ('gripper_base_link', 'forearm_link', (0, 0, 0.26), (0, 0, 0),
     None, None, [
        ('cyl', (0.055, 0.08, 6), (0, 0, 0.035), (0, 0, 0), DARK)]),
    ('left_finger_link', 'gripper_base_link', (0, 0, 0.06), (0, 0, 0),
     (0, 1, 0), 'finger', [
        ('box', (0.026, 0.022, 0.11), (0, 0, 0.055), (0, 0, 0), FINGER)]),
    ('right_finger_link', 'gripper_base_link', (0, 0, 0.06), (0, 0, 0),
     None, None, [
        ('box', (0.026, 0.022, 0.11), (0, 0, 0.055), (0, 0, 0), FINGER)]),
]

# mission poses (joint angles identical to pick_carry_demo.py; carry finger
# 0.082 = model jaws gripping the 0.06 box: gap 0.082-2*0.011 = 0.060)
POSES = {
    'home':   dict(pan=0.0,    lift=0.0,    elbow=0.0,    finger=0.115),
    'reach':  dict(pan=0.0,    lift=1.144,  elbow=1.925,  finger=0.115),
    'carry':  dict(pan=3.142,  lift=-0.152, elbow=2.599,  finger=0.082),
}

# Story props (model-only, not links): the red pick box travels
# home/reach = waiting on the floor under the open jaws
# carry      = held between the jaws (floor is empty; deck already has cargo)
WORLD_PROPS = {
    'home':  [((0.06, 0.06, 0.06), REDBOX, (0.46, 0.05, 0.03))],
    'reach': [((0.06, 0.06, 0.06), REDBOX, (0.46, 0.05, 0.03))],
    'carry': [],
}
GRIP_PROPS = {
    'carry': [((0.06, 0.06, 0.06), REDBOX, (0.0, 0.041, 0.115))],
}

def kind_tris(kind, params):
    if kind == 'box':
        return box(*params)
    if kind == 'cyl':
        return cylinder(*params)
    if kind == 'sph':
        return sphere(*params)
    raise ValueError(kind)

PRISMATIC = {'finger'}   # qname -> translate along axis, not rotate

def link_world(link, pose):
    """(R, t) of a link's own frame in base_footprint frame."""
    by_name = {e[0]: e for e in ROBOT}
    chain = []
    cur = link
    while True:
        e = by_name[cur]
        chain.append(e)
        if e[1] == 'base_footprint':
            break
        cur = e[1]
    R, t = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], (0.0, 0.0, 0.0)
    for e in reversed(chain):
        _, parent, jxyz, jrpy, axis, qname, _ = e
        # p_parent = Rrpy * R_axis(q) * p_child + xyz  (xyz in PARENT frame,
        # so offset uses the parent rotation — before the joint's own rpy)
        t = tuple(a + b for a, b in zip(t, apply(R, jxyz)))
        R = mul(R, rpy_mat(*jrpy))
        if axis is not None and qname:
            q = pose[qname]
            if qname in PRISMATIC:
                # prismatic: child translates along the axis (URDF
                # Trans(xyz)*Rpy*Trans(axis*q)) - rotating instead put the
                # gripper jaws on top of each other
                off = tuple(a * q for a in axis)
                t = tuple(a + b for a, b in zip(t, apply(R, off)))
            else:
                R = mul(R, axis_rot(axis, q))
    return R, t

# ------------------------------------------------------------ writers
def mtl_name(color):
    return 'mat_%02x%02x%02x' % tuple(int(round(c * 255)) for c in color)

def write_obj(path, pose, only_link=None, split_links=False, pose_name=None):
    """Assembled OBJ (only_link=None) or per-link OBJs (local frames)."""
    if path:
        os.makedirs(os.path.dirname(path), exist_ok=True)
    materials, verts, faces = {}, [], []       # faces: (mat, [idx...])
    link_records = []                          # for split mode

    def emit(tris, color, R=None, t=None, voff=None):
        name = mtl_name(color)
        materials[name] = color
        base = len(verts) + 1
        for tri in tris:
            for v in tri:
                if R is not None:
                    w = apply(R, v)
                    w = (w[0] + t[0], w[1] + t[1], w[2] + t[2])
                else:
                    w = v
                verts.append(w)
            faces.append((name, [base, base + 1, base + 2]))
            base += 3

    if not split_links:
        # one assembled model in world frame
        for entry in ROBOT:
            name = entry[0]
            if only_link is not None and name != only_link:
                continue
            R, t = link_world(name, pose)
            for kind, params, vxyz, vrpy, color in entry[6]:
                Rv = rpy_mat(*vrpy)
                # visual verts: world = linkT * visualT * v
                Rtot = mul(R, Rv)
                ttot = tuple(a + b for a, b in zip(t, apply(R, vxyz)))
                emit(kind_tris(kind, params), color, Rtot, ttot)
        # story props: red pick box on the floor / held in the gripper
        def shift(tris, off):
            return [tuple(tuple(a + b for a, b in zip(v, off))
                          for v in tri) for tri in tris]
        for size, color, xyz in WORLD_PROPS.get(pose_name, []):
            emit(shift(box(*size), xyz), color)
        for size, color, xyz in GRIP_PROPS.get(pose_name, []):
            Rg, tg = link_world('gripper_base_link', pose)
            emit(shift(box(*size), xyz), color, Rg, tg)
        with open(path, 'w') as f:
            f.write('# RoboHand 3D model (from robohand.urdf.xacro)\n')
            f.write('mtllib %s\n'
                    % (os.path.basename(path)[:-4] + '.mtl'))
            for i, v in enumerate(verts, 1):
                f.write('v %.5f %.5f %.5f\n' % v)
            cur = None
            for mat, idx in faces:
                if mat != cur:
                    f.write('usemtl %s\n' % mat)
                    cur = mat
                f.write('f %d %d %d\n' % tuple(idx))
        with open(path[:-4] + '.mtl', 'w') as f:
            for name, color in materials.items():
                f.write('newmtl %s\nKd %.3f %.3f %.3f\n\n'
                        % ((name,) + color))
        return

    # split mode: one OBJ per link, in that link's LOCAL frame
    for entry in ROBOT:
        name = entry[0]
        verts, faces, materials = [], [], {}
        for kind, params, vxyz, vrpy, color in entry[6]:
            Rv = rpy_mat(*vrpy)
            emit(kind_tris(kind, params), color, Rv, vxyz)
        out = os.path.join(LINKS_OUT, name + '.obj')
        with open(out, 'w') as f:
            f.write('# link %s (local frame)\nmtllib %s.mtl\n'
                    % (name, name))
            for v in verts:
                f.write('v %.5f %.5f %.5f\n' % v)
            cur = None
            for mat, idx in faces:
                if mat != cur:
                    f.write('usemtl %s\n' % mat)
                    cur = mat
                f.write('f %d %d %d\n' % tuple(idx))
        with open(os.path.join(LINKS_OUT, name + '.mtl'), 'w') as f:
            for mn, color in materials.items():
                f.write('newmtl %s\nKd %.3f %.3f %.3f\n\n'
                        % ((mn,) + color))

def write_stl(path, pose, pose_name=None):
    tris_out = []
    for entry in ROBOT:
        R, t = link_world(entry[0], pose)
        for kind, params, vxyz, vrpy, color in entry[6]:
            Rv = rpy_mat(*vrpy)
            Rtot = mul(R, Rv)
            ttot = tuple(a + b for a, b in zip(t, apply(R, vxyz)))
            for tri in kind_tris(kind, params):
                tris_out.append(tuple(
                    tuple(a + b for a, b in zip(apply(Rtot, v), ttot))
                    for v in tri))
    # story props (see WORLD_PROPS / GRIP_PROPS)
    def shift(tris, off):
        return [tuple(tuple(a + b for a, b in zip(v, off))
                      for v in tri) for tri in tris]
    for size, color, xyz in WORLD_PROPS.get(pose_name, []):
        tris_out.extend(shift(box(*size), xyz))
    for size, color, xyz in GRIP_PROPS.get(pose_name, []):
        Rg, tg = link_world('gripper_base_link', pose)
        tris_out.extend(tuple(
            tuple(a + b for a, b in zip(apply(Rg, v), tg))
            for v in tri) for tri in shift(box(*size), xyz))
    with open(path, 'wb') as f:
        f.write(b'RoboHand'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris_out)))
        for a, b, c in tris_out:
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            nx, ny, nz = (uy * vz - uz * vy, uz * vx - ux * vz,
                          ux * vy - uy * vx)
            n = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(struct.pack('<3f', nx / n, ny / n, nz / n))
            for v in (a, b, c):
                f.write(struct.pack('<3f', *v))
            f.write(struct.pack('<H', 0))
    return len(tris_out)

def main():
    os.makedirs(LINKS_OUT, exist_ok=True)
    for pose_name, pose in POSES.items():
        p = os.path.join(OUT, 'robohand_%s.obj' % pose_name)
        write_obj(p, pose, pose_name=pose_name)
        n = os.path.getsize(p)
        print('%-28s %6.1f KB' % (os.path.basename(p), n / 1024))
    n = write_stl(os.path.join(OUT, 'robohand_home.stl'), POSES['home'], 'home')
    print('%-28s %6d triangles' % ('robohand_home.stl', n))
    write_obj('', None, split_links=True)
    print('links/*.obj               %d files' % len(ROBOT))
    print('\nDONE -> %s' % OUT)

if __name__ == '__main__':
    main()
