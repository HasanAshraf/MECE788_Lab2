"""STARTER: search for TODO. Forward kinematics straight from a URDF string (numpy only, unit-tested).

A URDF joint says: the CHILD frame sits at `origin` (xyz, then roll-pitch-yaw)
in the PARENT frame, and a revolute joint then rotates the child about `axis`
by the joint angle q; a prismatic joint slides it along `axis` by q.

So the pose of a link in a base link is a product of 4x4 transforms along the
chain from base to link:
    T_base_link = PROD over joints ( T_origin(joint) @ T_motion(joint, q) )
"""

import xml.etree.ElementTree as ET

import numpy as np


def rpy_to_matrix(roll, pitch, yaw):
    """3x3 rotation for URDF rpy: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_angle_to_matrix(axis, angle):
    """3x3 rotation of `angle` about the unit vector `axis` (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def transform(rotation=None, translation=(0.0, 0.0, 0.0)):
    t = np.eye(4)
    if rotation is not None:
        t[:3, :3] = rotation
    t[:3, 3] = translation
    return t


def matrix_to_rpy(r):
    """Roll, pitch, yaw [rad] of a rotation matrix (inverse of rpy_to_matrix)."""
    pitch = np.arcsin(-np.clip(r[2, 0], -1.0, 1.0))
    if abs(np.cos(pitch)) < 1e-9:                 # gimbal lock
        return 0.0, pitch, np.arctan2(-r[0, 1], r[1, 1])
    return np.arctan2(r[2, 1], r[2, 2]), pitch, np.arctan2(r[1, 0], r[0, 0])


def quaternion_to_rpy(x, y, z, w):
    """Roll, pitch, yaw [rad] of a unit quaternion (same convention as URDF rpy)."""
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return float(roll), float(pitch), float(yaw)


class UrdfChain:
    """The joints between a base link and a tip link of a URDF."""

    def __init__(self, urdf_xml, base, tip):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        for j in root.findall('joint'):
            origin = j.find('origin')
            xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None
                                      else '0 0 0').split()]
            rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None
                                      else '0 0 0').split()]
            axis = j.find('axis')
            by_child[j.find('child').get('link')] = {
                'name': j.get('name'),
                'type': j.get('type'),
                'parent': j.find('parent').get('link'),
                'origin': transform(rpy_to_matrix(*rpy), xyz),
                'axis': [float(v) for v in axis.get('xyz').split()] if axis is not None
                else [1.0, 0.0, 0.0],
            }
        chain, link = [], tip
        while link != base:
            if link not in by_child:
                raise ValueError(f'{tip} is not below {base} in this URDF')
            chain.append(by_child[link])
            link = by_child[link]['parent']
        self.joints = list(reversed(chain))          # base -> tip

    @property
    def movable(self):
        return [j['name'] for j in self.joints if j['type'] in ('revolute', 'continuous',
                                                                'prismatic')]

    def joint_transform(self, joint, q):
        """Transform from the parent link frame to the child link frame."""
        if joint['type'] in ('revolute', 'continuous'):
            motion = transform(axis_angle_to_matrix(joint['axis'], q))
        elif joint['type'] == 'prismatic':
            motion = transform(translation=np.asarray(joint['axis']) * q)
        else:
            motion = np.eye(4)
        return joint['origin'] @ motion

    def forward(self, positions):
        """4x4 pose of the tip in the base frame. positions: dict joint name -> value."""
        t = np.eye(4)
        # TODO (Part D1): loop over self.joints and multiply t by each joint's transform.
        return t
