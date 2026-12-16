"""ECO65-B forward kinematics straight from the pinned URDF (base_link .. link_6).

Standalone replacement of ``unloading_sim.workbench.coordinates.CoordinateModel``
for the calibration panel: same URDF bytes (SHA-256 checked), same joint order,
same frames (``frames(q)['link_1']`` / ``['link_6']`` in base_link), same
official joint-limit check. Only the serial revolute/fixed chain is parsed.
"""
from __future__ import annotations

import hashlib
import json
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
URDF = PACKAGE_ROOT/'assets'/'ECO65-B.urdf'
URDF_SHA = '08b33a0588839f9fef4f08e13bb04ff27071c332f5ac40e688949a1ea5e9970b'
JOINTS = tuple(f'joint_{i}' for i in range(1, 7))


def rigid(matrix):
    t = np.asarray(matrix, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-7, rtol=0)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-7, rtol=0)):
        raise ValueError('INVALID_RIGID_TRANSFORM: no orthogonalization or rotation repair is allowed')
    return t.copy()


def _rpy(roll, pitch, yaw):
    """Rz(yaw) @ Ry(pitch) @ Rx(roll), written as in unloading_sim.geometry (bit-identical FK)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _axis_angle(axis, value):
    """Revolute joint transform, written as in unloading_sim.robot (bit-identical FK)."""
    t = np.eye(4)
    axis = np.asarray(axis, dtype=float)
    x, y, z = axis/float(np.linalg.norm(axis))
    c, s = np.cos(value), np.sin(value)
    c1 = 1.0 - c
    t[:3, :3] = np.array([[c + x * x * c1, x * y * c1 - z * s, x * z * c1 + y * s],
                          [y * x * c1 + z * s, c + y * y * c1, y * z * c1 - x * s],
                          [z * x * c1 - y * s, z * y * c1 + x * s, c + z * z * c1]], dtype=float)
    return t


@dataclass(frozen=True)
class _Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    limit: tuple


class Kinematics:
    def __init__(self, urdf_path=URDF, expected_sha256=URDF_SHA):
        data = Path(urdf_path).read_bytes()
        if hashlib.sha256(data).hexdigest() != expected_sha256:
            raise ValueError('Pinned ECO65-B URDF hash mismatch')
        joints = {}
        for j in ET.fromstring(data).findall('joint'):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            T = np.eye(4); T[:3, :3] = _rpy(*rpy); T[:3, 3] = xyz
            ax = j.find('axis'); lim = j.find('limit')
            joints[j.find('child').get('link')] = _Joint(
                j.get('name'), j.get('type'), j.find('parent').get('link'), j.find('child').get('link'), T,
                np.array([float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()]),
                (float(lim.get('lower')), float(lim.get('upper'))) if lim is not None and lim.get('lower') else (-np.inf, np.inf))
        chain, link = [], 'link_6'
        while link != 'base_link':
            if link not in joints:
                raise ValueError(f'URDF chain broken at {link}')
            chain.append(joints[link]); link = joints[link].parent
        self.chain = chain[::-1]
        if tuple(j.name for j in self.chain if j.kind != 'fixed') != JOINTS:
            raise ValueError('URDF active joints differ from joint_1..joint_6')
        self.limits = np.array([j.limit for j in self.chain if j.kind != 'fixed'])

    def within_limits(self, q, tolerance=1e-9):
        q = np.asarray(q, float)
        return bool(np.all(q >= self.limits[:, 0]-tolerance) and np.all(q <= self.limits[:, 1]+tolerance))

    def frames(self, q):
        """base_link frame of every link from base_link to link_6."""
        q = np.asarray(q, float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('q_rad must be 6 finite values')
        if not self.within_limits(q):
            raise ValueError('Measured or replay joints exceed official URDF limits')
        T = np.eye(4); out = {'base_link': T.copy()}; k = 0   # identity base, as the workbench
        for j in self.chain:
            T = T@j.origin
            if j.kind != 'fixed':
                T = T@_axis_angle(j.axis, q[k]); k += 1
            out[j.child] = T.copy()
        return out


@dataclass(frozen=True)
class Tool:
    matrix: np.ndarray
    name: str
    status: str


class Model:
    """What the panel needs from the robot model: ``frames(q)`` and ``tool.matrix``."""

    def __init__(self, kinematics, tool=None):
        self.kinematics, self.tool = kinematics, tool

    def frames(self, q):
        return self.kinematics.frames(q)

    @classmethod
    def from_installation(cls, path, urdf=URDF):
        raw = json.loads(Path(path).read_text(encoding='utf-8-sig'))
        if raw.get('schema') != 'eco65_workbench_installation_v1':
            raise ValueError('INVALID_INSTALLATION_SCHEMA')
        cam = raw.get('camera', {})
        if cam.get('mount') != 'link_1' or cam.get('parent_frame') != 'link_1':
            raise ValueError('This calibration solves T_link1_camera: installation camera must be mounted on link_1')
        t = raw.get('tool') or {}
        if t.get('parent_frame') not in (None, 'link_6'):
            raise ValueError('Tool must use link_6')
        tool = Tool(rigid(t['matrix']), t.get('name', ''), t.get('status', '')) if t.get('matrix') is not None else None
        return cls(Kinematics(urdf), tool)


@dataclass(frozen=True)
class JointMapping:
    mapping_id: str
    source_names: tuple
    target_names: tuple
    source_indices: tuple
    signs: tuple
    zero_offsets_rad: tuple
    source_unit: str
    evidence: str

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding='utf-8'))
        for k in ('source_names', 'target_names', 'source_indices', 'signs', 'zero_offsets_rad'):
            d[k] = tuple(d[k])
        m = cls(**d)
        if (len(m.source_names) != 6 or m.target_names != JOINTS or sorted(m.source_indices) != list(range(6))
                or any(s not in (-1, 1) for s in m.signs) or m.source_unit not in ('degree', 'radian') or not m.evidence):
            raise ValueError('Invalid explicit joint mapping')
        return m

    def apply(self, values):
        q = np.asarray(values, float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('controller joints must be 6 finite values')
        if self.source_unit == 'degree':
            q = np.deg2rad(q)
        return q[list(self.source_indices)]*np.asarray(self.signs)+np.asarray(self.zero_offsets_rad, float)


@dataclass(frozen=True)
class Reference:
    """Current extrinsics file, for the comparison and its board settings only."""
    path: str
    matrix: np.ndarray
    sha256: str
    raw: dict

    @classmethod
    def load(cls, path):
        data = Path(path).read_bytes(); raw = json.loads(data.decode('utf-8-sig'))
        if raw.get('unit') != 'm' or raw.get('parent_frame') != 'link_1' or raw.get('child_frame') != 'camera_optical':
            raise ValueError('Reference extrinsics must be camera_optical in link_1, unit m')
        return cls(str(path), rigid(raw['matrix']), hashlib.sha256(data).hexdigest(), raw)
