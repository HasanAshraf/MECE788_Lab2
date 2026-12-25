"""Unit tests for urdf_kinematics.py (no ROS needed):

    cd ~/lab2_ws/src/MECE788_Lab2/gp180_model_tools
    python3 -m pytest test -v
"""

import math

import numpy as np

from gp180_model_tools.urdf_kinematics import (UrdfChain, axis_angle_to_matrix,
                                               matrix_to_rpy, quaternion_to_rpy,
                                               rpy_to_matrix)

# A two-joint arm: shoulder about z at 0.5 m, elbow about y 1 m further up,
# a fixed tool 0.4 m beyond the elbow.
TWO_LINK = """
<robot name="two_link">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 0 1"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 1.0"/><axis xyz="0 1 0"/></joint>
  <joint name="tool" type="fixed"><parent link="l2"/><child link="tip"/>
    <origin xyz="0.4 0 0" rpy="0 0 1.5707963"/></joint>
</robot>
"""


def test_rpy_matches_known_rotations():
    assert np.allclose(rpy_to_matrix(0, 0, math.pi / 2) @ [1, 0, 0], [0, 1, 0])
    assert np.allclose(rpy_to_matrix(math.pi / 2, 0, 0) @ [0, 1, 0], [0, 0, 1])


def test_rpy_round_trip():
    r = rpy_to_matrix(0.3, -0.4, 1.2)
    assert np.allclose(matrix_to_rpy(r), (0.3, -0.4, 1.2))


def test_axis_angle():
    assert np.allclose(axis_angle_to_matrix([0, 0, 1], math.pi / 2) @ [1, 0, 0], [0, 1, 0])


def test_chain_order_and_movable_joints():
    chain = UrdfChain(TWO_LINK, 'base', 'tip')
    assert [j['name'] for j in chain.joints] == ['j1', 'j2', 'tool']
    assert chain.movable == ['j1', 'j2']


def test_forward_zero_and_bent():
    chain = UrdfChain(TWO_LINK, 'base', 'tip')
    assert np.allclose(chain.forward({})[:3, 3], [0.4, 0, 1.5])
    # j1 = 90 deg turns the arm to +y; j2 = 90 deg tips the tool down
    t = chain.forward({'j1': math.pi / 2, 'j2': math.pi / 2})
    assert np.allclose(t[:3, 3], [0, 0, 1.1], atol=1e-6)


def test_quaternion_to_rpy():
    s = math.sin(math.pi / 4)
    assert np.allclose(quaternion_to_rpy(0, 0, s, s), (0, 0, math.pi / 2))
