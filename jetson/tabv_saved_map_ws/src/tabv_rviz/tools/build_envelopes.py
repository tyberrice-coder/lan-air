"""Derive the RViz demo collision envelopes from its URDF and binary STL files.

Run from any directory with Python 3.10 or later. No ROS/NumPy needed.
The accepted joint tree is intentionally the tree of the supplied vehicle.
"""
import argparse
import math
import struct
import sys
from pathlib import Path
from xml.etree import ElementTree


PACKAGE = Path(__file__).resolve().parents[1]
FRAME_JOINT_DEG = 5.0
EPS = 1e-6
RENAMED = 'Update the joint-to-link mapping and kinematics in this tool first.'
IDENTITY = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
ZERO = (0., 0., 0.)


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def vector(rotation, v):
    return tuple(dot(row, v) for row in rotation)


def product(a, b):
    return tuple(tuple(dot(row, col) for col in zip(*b)) for row in a)


def add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def turn(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1-c
    return ((c+x*x*t, x*y*t-z*s, x*z*t+y*s),
            (x*y*t+z*s, c+y*y*t, y*z*t-x*s),
            (x*z*t-y*s, y*z*t+x*s, c+z*z*t))


def pose(node):
    if node is None:
        return IDENTITY, ZERO
    roll, pitch, yaw = map(float, node.get('rpy', '0 0 0').split())
    r = product(turn((0, 0, 1), yaw), product(turn((0, 1, 0), pitch), turn((1, 0, 0), roll)))
    return r, tuple(map(float, node.get('xyz', '0 0 0').split()))


def compose(parent, child):
    r, t = parent
    return product(r, child[0]), add(t, vector(r, child[1]))


def apply(frame, v):
    return add(frame[1], vector(frame[0], v))


def vertices(link, root):
    result = set()
    for col in link.findall('collision'):
        mesh = col.find('geometry/mesh')
        if mesh is None:
            raise ValueError(f"{link.get('name')}: expected triangle mesh collision geometry")
        uri = mesh.attrib['filename']
        if uri.startswith('package://') and not uri.startswith('package://tabv_rviz/'):
            raise ValueError(f"Resolve the external package for {uri!r} first")
        filename = root / uri.removeprefix('package://tabv_rviz/')
        scale = tuple(map(float, mesh.get('scale', '1 1 1').split()))
        transform = pose(col.find('origin'))
        data = filename.read_bytes()
        count, = struct.unpack_from('<I', data, 80)
        if len(data) != 84 + count*50:
            raise ValueError(f'{filename}: a binary STL is required')
        for triangle in struct.iter_unpack('<12fH', data[84:]):
            for offset in (3, 6, 9):
                coords = tuple(n*k for n, k in zip(triangle[offset:offset+3], scale))
                result.add(apply(transform, coords))
    if not result:
        raise ValueError(f"{link.get('name')}: missing collision vertices")
    return sorted(result)


def hull(points):
    points = sorted(set(points))
    def half(order):
        chain = []
        for p in order:
            while len(chain) >= 2:
                a, b = chain[-2:]
                cross = (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])
                if cross > 0:
                    break
                chain.pop()
            chain.append(p)
        return chain[:-1]
    return half(points) + half(reversed(points))


def bounds(points):
    return tuple(n for axis in zip(*points) for n in (min(axis)-EPS, max(axis)+EPS))


def generate(root):
    tree = ElementTree.parse(root/'urdf/robot.urdf').getroot()
    meshes = {node.attrib['name']: vertices(node, root) for node in tree.findall('link')}
    joints = {node.attrib['name']: node for node in tree.findall('joint')}
    parents = ('base', 'base', 'base', 'link3', 'link3', 'base', 'base', 'link5', 'link4')
    expected = {'base'} | {f'link{i}' for i in range(1, 10)}
    if set(meshes) != expected or set(joints) != {f'joint{i}' for i in range(1, 10)}:
        raise ValueError('Unexpected vehicle tree. ' + RENAMED)
    frames = {'base': (IDENTITY, ZERO)}
    axes = {}
    for i, parent in enumerate(parents, 1):
        j = joints[f'joint{i}']
        child = f'link{i}'
        if j.find('parent').get('link') != parent or j.find('child').get('link') != child:
            raise ValueError(f'Unexpected topology for joint{i}. ' + RENAMED)
        expected_types = ('fixed',) if i in (4, 5) else ('revolute', 'continuous')
        if j.get('type') not in expected_types:
            raise ValueError(f'Unexpected joint type for joint{i}. ' + RENAMED)
        frame = pose(j.find('origin'))
        if i not in (4, 5):
            axis = tuple(map(float, j.find('axis').attrib['xyz'].split()))
            length = math.sqrt(dot(axis,axis))
            axis = tuple(n/length for n in axis)
            axes[i] = axis
            if i in (1, 2):
                expected_axis = (1.,0.,0.) if i==1 else (-1.,0.,0.)
                if axis != expected_axis or frame[0] != IDENTITY:
                    raise ValueError(f'Expected mirror long-axis hinges for joint{i}. ' + RENAMED)
            if i == 3:
                frame = compose(frame, (turn(axis, math.radians(FRAME_JOINT_DEG)), ZERO))
        frames[child] = compose(frames[parent], frame)
    central = [apply(frames[n], v) for n in ('base','link3','link4','link5') for v in meshes[n]]
    lines = ['"""Generated from urdf/robot.urdf and its collision STL vertices."""',
             '',f'JOINT3_DEG = {FRAME_JOINT_DEG!r}', f'CENTRAL = {as_text(bounds(central))}', '']
    for i in (1, 2):
        mesh, origin = meshes[f'link{i}'], frames[f'link{i}'][1]
        xs = [v[0]+origin[0] for v in mesh]
        profile = hull((v[1],v[2]) for v in mesh)
        description = (min(xs)-EPS,max(xs)+EPS,origin[1],origin[2],axes[i][0])
        lines.extend([f'ARM{i} = {as_text(description)}',f'PROFILE{i} = ('])
        lines.extend(f'    {as_text(pair)},' for pair in profile)
        lines.append(')')
    lines.extend(['', '# Sweep each vertex about its actual joint axis; conservatively bound XY by a circle.',
                  '# Each record is hub x/y, axial swept z min/max and horizontal enclosing radius.', 'ROTORS = ('])
    for i in (6, 7, 8, 9):
        n = f'link{i}'
        r, (cx,cy,cz) = frames[n]
        axis = axes[i]
        az = vector(r,axis)[2]
        tilt = math.sqrt(max(0.,1.-az*az))
        lo, hi, radius = math.inf, -math.inf, 0.
        for v in meshes[n]:
            norm_sq = dot(v,v)
            parallel = dot(v,axis)
            transverse = math.sqrt(max(0.,norm_sq-parallel*parallel))
            z = cz + parallel*az
            lo, hi = min(lo,z-transverse*tilt), max(hi,z+transverse*tilt)
            radius = max(radius,math.sqrt(norm_sq))
        lines.append('    '+as_text((cx,cy,lo-EPS,hi+EPS,radius+EPS))+',')
    return '\n'.join(lines+[')', ''])


def as_text(values):
    return '('+', '.join(f'{n:.9f}' for n in values)+')'


def validate_meshes(root):
    """Check sampled true link geometry in map coordinates against the runtime boxes."""
    sys.path.insert(0, str(root))
    from tabv_rviz.model import _footprint
    tree = ElementTree.parse(root/'urdf/robot.urdf').getroot()
    meshes = {n.attrib['name']: vertices(n, root) for n in tree.findall('link')}
    joint_data = []
    for i in range(1, 10):
        j = tree.find(f"joint[@name='joint{i}']")
        unit = j.find('axis')
        axis = None
        if unit is not None:
            raw = tuple(map(float, unit.attrib['xyz'].split()))
            axis = tuple(k/math.sqrt(dot(raw,raw)) for k in raw)
        joint_data.append((j.find('parent').get('link'), j.find('child').get('link'),
                           pose(j.find('origin')), axis))
    part_index = (0, 1, 2, 0, 0, 0, 3, 4, 5, 6)
    count = 0
    for alpha in (-math.pi/2, -math.pi/4, 0.):
        for yaw in (0., 0.67):
            _, parts = _footprint(alpha, yaw)
            for spin in (0., 1.1, 2.9):
                frames = {'base': (turn((0.,0.,1.), yaw), ZERO)}
                for i, (parent, child, joint, axis) in enumerate(joint_data, 1):
                    frame = compose(frames[parent], joint)
                    if axis is not None:
                        q = -alpha if i in (1, 2) else math.radians(FRAME_JOINT_DEG) if i == 3 else spin
                        frame = compose(frame, (turn(axis, q), ZERO))
                    frames[child] = frame
                for i, name in enumerate(('base', *(f'link{n}' for n in range(1,10)))):
                    box = parts[part_index[i]]
                    for vertex in meshes[name]:
                        x,y,z = apply(frames[name], vertex)
                        if not (box.xmin <= x <= box.xmax and box.ymin <= y <= box.ymax
                                and box.zmin <= z <= box.zmax):
                            raise ValueError(f'{name} outside its envelope at {(alpha,yaw,spin)}')
                    count += 1
    print(f'Mesh FK validation passed for {count} sampled link poses.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Verify that generated bounds are up to date.')
    parser.add_argument('--validate', action='store_true', help='Also check sampled 3D mesh poses against the runtime envelopes.')
    args = parser.parse_args()
    generated = generate(PACKAGE)
    destination = PACKAGE/'tabv_rviz/model_geometry.py'
    if args.check:
        if not destination.exists() or destination.read_text(encoding='utf-8') != generated:
            raise SystemExit('Geometry is out of date. Run this tool without --check.')
        print('URDF and collision envelopes agree.')
    else:
        destination.write_text(generated, encoding='utf-8')
        print('Generated', destination)
    if args.validate:
        validate_meshes(PACKAGE)

