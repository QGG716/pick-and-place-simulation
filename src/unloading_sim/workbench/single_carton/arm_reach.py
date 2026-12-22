"""Exact arm-extension bound of a flange pose (6R arm with parallel J2, J3, J4 axes and intersecting J5, J6 axes).

A pose fixes the J5/J6 intersection point, hence at most two J1 angles, and for each at most two directions of the J5
axis; each combination fixes where the J4 axis has to be, whatever J2 and J3 (elbow up or down) do. The J2-J4 distance
can never exceed the sum of the two arm links nor fall below their difference. A pose that violates this for every
combination has no joint solution at all: no seed, elbow branch, speed or path search can reach it.

Joint limits and collisions are NOT considered, so a pose within reach is not claimed to be solvable. Every
uncertainty (singular wrist, another kinematic structure) answers None = nothing proven.
"""
import numpy as np

STRUCTURE_TOLERANCE = 2e-5  # the URDF rounds its right angles to about 4e-6 rad: tens of micrometres over this arm


def _rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle) * k + (1. - np.cos(angle)) * (k @ k)


class ArmReach:
    """Built from the joint frames (base <- joint i) at the zero configuration; each joint turns about its frame's z."""

    def __init__(self, frames, flange):
        frames = [np.asarray(f, float) for f in frames]
        if len(frames) != 6:
            raise ValueError('ARM_REACH_STRUCTURE: six joints required')
        w = [f[:3, 2] for f in frames]
        p = [f[:3, 3] for f in frames]
        tol = STRUCTURE_TOLERANCE
        if (np.linalg.norm(np.cross(w[1], w[2])) > tol or np.linalg.norm(np.cross(w[1], w[3])) > tol
                or abs(w[0] @ w[1]) > tol or abs(w[4] @ w[1]) > tol or abs(w[5] @ w[4]) > tol):
            raise ValueError('ARM_REACH_STRUCTURE: J1 _|_ J2 || J3 || J4 _|_ J5 _|_ J6 required')
        a = np.stack([w[4], -w[5]], axis=1)
        s = np.linalg.lstsq(a, p[5] - p[4], rcond=None)[0]
        crossing = p[4] + s[0] * w[4]
        if np.linalg.norm(crossing - (p[5] + s[1] * w[5])) > tol:
            raise ValueError('ARM_REACH_STRUCTURE: J5 and J6 axes must intersect')
        self.axis1, self.point1 = w[0], p[0]
        self.axis2, self.shoulder = w[1], p[1]
        self.axis5 = w[4]
        inverse = np.linalg.inv(np.asarray(flange, float))
        self.crossing_flange = inverse[:3, :3] @ crossing + inverse[:3, 3]
        self.axis6_flange = inverse[:3, :3] @ w[5]
        flat = np.eye(3) - np.outer(w[1], w[1])
        self.flat = flat
        self.lateral = float((crossing - self.point1) @ w[1])
        self.crossing_from_j4 = flat @ (crossing - p[3])
        links = [float(np.linalg.norm(flat @ (p[k + 1] - p[k]))) for k in (1, 2)]
        self.longest, self.shortest = sum(links), abs(links[0] - links[1])

    def excess_m(self, flange):
        """Smallest violation (m) over all combinations; <= 0: not excluded. None: undecided."""
        flange = np.asarray(flange, float)
        crossing = flange[:3, :3] @ self.crossing_flange + flange[:3, 3] - self.point1
        axis6 = flange[:3, :3] @ self.axis6_flange
        w1, w2 = self.axis1, self.axis2
        side = np.cross(w1, w2)
        x, y = float(crossing @ w2), float(crossing @ side)
        radius = float(np.hypot(x, y))
        if radius < abs(self.lateral):
            return abs(self.lateral) - radius
        # J1 turns (cos, sin) of the horizontal position so that its w2 component is the fixed lateral offset.
        heading, half = np.arctan2(y, x), np.arccos(np.clip(self.lateral / max(radius, 1e-12), -1., 1.))
        best = None
        for q1 in (heading - half, heading + half):
            back = _rotation(w1, -q1)
            c = back @ crossing + self.point1
            a6 = back @ axis6
            normal = np.cross(w2, a6)
            size = float(np.linalg.norm(normal))
            if size < 1e-4:
                return None
            for direction in (normal / size, -normal / size):
                turn = np.arctan2(float(np.cross(self.axis5, direction) @ w2), float(self.axis5 @ direction))
                j4 = c - _rotation(w2, turn) @ self.crossing_from_j4
                distance = float(np.linalg.norm(self.flat @ (j4 - self.shoulder)))
                value = max(distance - self.longest, self.shortest - distance)
                best = value if best is None else min(best, value)
        return best


def from_model(model):
    """ArmReach of a workbench CoordinateModel (world equals robot base), or None when the structure differs."""
    joints = model.robot.joints
    frame = np.asarray(model.robot.base_transform, float).copy()
    frames = []
    if len(joints) != 6:
        return None
    for joint in joints:
        axis = np.asarray(getattr(joint, 'axis', (0., 0., 1.)), float)
        if np.linalg.norm(axis - np.array([0., 0., 1.])) > STRUCTURE_TOLERANCE:
            return None
        frame = frame @ np.asarray(joint.origin, float)
        frames.append(frame.copy())
    try:
        return ArmReach(frames, frame)
    except ValueError:
        return None
