"""Extract a reproducible, frozen-posture height/roll approximation from this MJCF.

This is not a contact-constrained full-robot linearization. No source files are edited.
"""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


def extract(path):
    root = ET.parse(path).getroot()
    if root.find('compiler').get('angle', 'degree') != 'radian':
        raise ValueError('This extractor requires radian joint coordinates')
    key = root.find("keyframe/key[@name='home']")
    qpos = np.fromstring(key.get('qpos'), sep=' ')
    cursor = 7
    bodies, sites = {}, {}
    # Root pose does not affect body-relative mass properties. Home quaternion is identity.
    if not np.allclose(qpos[3:7], [1, 0, 0, 0]):
        raise ValueError('Expected identity home root quaternion')

    def vec(node, attr, default='0 0 0'):
        return np.fromstring(node.get(attr, default), sep=' ')

    def visit(body, parent_pos, parent_rot):
        nonlocal cursor
        if any(k in body.attrib for k in ['quat', 'euler', 'axisangle', 'xyaxes', 'zaxis']):
            raise ValueError('Explicit body rotations require a compiled MuJoCo audit')
        pos = parent_pos + parent_rot @ vec(body, 'pos')
        rot = parent_rot.copy()
        for joint in body.findall('joint'):
            if joint.get('type', 'hinge') != 'hinge':
                raise ValueError('Only the current hinge topology is supported')
            pivot = vec(joint, 'pos')
            turn = rotation(vec(joint, 'axis', '0 0 1'), qpos[cursor])
            cursor += 1
            pos += rot @ (pivot - turn @ pivot)
            rot = rot @ turn
        inertial = body.find('inertial')
        mass = float(inertial.get('mass'))
        xx, yy, zz, xy, xz, yz = vec(inertial, 'fullinertia')
        inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        bodies[body.get('name')] = (mass, pos + rot @ vec(inertial, 'pos'), rot @ inertia @ rot.T, pos)
        for site in body.findall('site'):
            sites[site.get('name')] = pos + rot @ vec(site, 'pos')
        for child in body.findall('body'):
            visit(child, pos, rot)

    visit(root.find('worldbody/body'), np.zeros(3), np.eye(3))
    if cursor != len(qpos):
        raise ValueError('Joint order and home keyframe disagree')
    supported = [v for name, v in bodies.items() if name not in ('lwlink', 'rwlink')]
    mass = sum(v[0] for v in supported)
    com = sum(v[0] * v[1] for v in supported) / mass
    inertia = sum(v[2] + v[0] * ((v[1]-com) @ (v[1]-com) * np.eye(3) - np.outer(v[1]-com, v[1]-com)) for v in supported)
    wheel_left, wheel_right = bodies['lwlink'][3], bodies['rwlink'][3]
    limits = {}
    for actuator in root.findall('actuator/motor'):
        joint = root.find(f".//joint[@name='{actuator.get('joint')}']")
        ranges = [np.fromstring(actuator.get(k), sep=' ') for k in ['ctrlrange', 'forcerange']]
        ranges += [np.fromstring(joint.get('actuatorfrcrange'), sep=' ')]
        limits[joint.get('name')] = float(min(min(-v[0], v[1]) for v in ranges))
    spring = root.find("actuator/general[@name='left_gas_spring_actuator']")
    bias = vec(spring, 'biasprm')
    residuals = {}
    for equality in root.findall('equality/connect'):
        residuals[equality.get('name')] = float(np.linalg.norm(sites[equality.get('site1')]-sites[equality.get('site2')]))
    return {
        'source': path.name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
        'model_kind': 'frozen_home_rigid_supported_assembly',
        'state': ['height_m', 'height_rate_m_s', 'roll_rad', 'roll_rate_rad_s'],
        'input': ['left_total_vertical_support_N', 'right_total_vertical_support_N'],
        'total_mass_kg': sum(v[0] for v in bodies.values()), 'supported_mass_kg': mass,
        'supported_com_m': com.tolist(), 'roll_inertia_kg_m2': float(inertia[0, 0]),
        'half_track_m': float((wheel_left[1]-wheel_right[1])*0.5),
        'home_height_m': float((bodies['llink1'][3][2]+bodies['rlink1'][3][2]-wheel_left[2]-wheel_right[2])*0.5),
        'gravity_m_s2': 9.81, 'actuator_limits_Nm': limits,
        'spring_force_range_N': np.fromstring(spring.get('forcerange'), sep=' ').tolist(),
        'spring_stiffness_N_m': float(bias[1]), 'spring_damping_N_s_m': float(-bias[2]),
        'spring_force_at_0_12m_N': float(bias[0]+bias[1]*.12),
        'loop_residual_m': residuals,
        'assumptions': ['Both wheels contact locally level ground', 'Small roll and slow leg reconfiguration',
                        'Wheel masses excluded from supported assembly', 'Locked-posture inertia is an approximation',
                        'Force mapping must be checked against closed-chain MuJoCo Jacobians before active deployment'],
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mjcf', type=Path, default=Path('../rm26_pnx_wbr_mjcf/mjmodel.xml'))
    parser.add_argument('--output', type=Path, default=Path('config/models/mjcf_support.json'))
    args = parser.parse_args()
    result = extract(args.mjcf)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n', encoding='utf8')
    print(json.dumps(result, indent=2, ensure_ascii=False))
