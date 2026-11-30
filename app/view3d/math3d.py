"""3D math utilities and spherical orbit perspective camera."""

import math
from typing import Optional, Tuple


def euler_zyx_matrix(yaw: float, pitch: float, roll: float) -> Tuple[Tuple[float, float, float], ...]:
    """Returns 3x3 rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rotate_point(
    mat: Tuple[Tuple[float, float, float], ...],
    px: float,
    py: float,
    pz: float,
) -> Tuple[float, float, float]:
    """Applies a 3x3 rotation matrix to a 3D point."""
    return (
        mat[0][0] * px + mat[0][1] * py + mat[0][2] * pz,
        mat[1][0] * px + mat[1][1] * py + mat[1][2] * pz,
        mat[2][0] * px + mat[2][1] * py + mat[2][2] * pz,
    )


def lerp_angle(current: float, target: float, alpha: float) -> float:
    """Interpolates shortest angular distance between two angles in radians."""
    diff = (target - current + math.pi) % (2.0 * math.pi) - math.pi
    return current + diff * alpha


def catmull_rom(
    p0: Tuple[float, float, float],
    p1: Tuple[float, float, float],
    p2: Tuple[float, float, float],
    p3: Tuple[float, float, float],
    t: float,
) -> Tuple[float, float, float]:
    """Evaluates a 3D Catmull-Rom spline segment at parameter t in [0, 1]."""
    t2 = t * t
    t3 = t2 * t
    out = []
    for i in range(3):
        v = 0.5 * (
            (2.0 * p1[i])
            + (-p0[i] + p2[i]) * t
            + (2.0 * p0[i] - 5.0 * p1[i] + 4.0 * p2[i] - p3[i]) * t2
            + (-p0[i] + 3.0 * p1[i] - 3.0 * p2[i] + p3[i]) * t3
        )
        out.append(v)
    return (out[0], out[1], out[2])


class Camera3D:
    """Spherical orbit 3D perspective camera (Z-up right-handed world)."""

    def __init__(self):
        self.target = [0.0, 0.0, 0.4]
        self.yaw = math.radians(-130.0)
        self.pitch = math.radians(32.0)
        self.distance = 6.5
        self.fov_deg = 50.0
        self.near = 0.08

    def reset_iso(self, center: Tuple[float, float, float] = (0.0, 0.0, 0.4), distance: float = 6.5):
        self.target = [center[0], center[1], center[2]]
        self.yaw = math.radians(-130.0)
        self.pitch = math.radians(32.0)
        self.distance = max(1.5, distance)

    def set_top_view(self):
        self.yaw = math.radians(-90.0)
        self.pitch = math.radians(86.0)

    def set_side_view(self):
        self.yaw = math.radians(-90.0)
        self.pitch = math.radians(8.0)

    def get_basis(self):
        """Returns (eye, right, up, forward) unit vectors."""
        cp = math.cos(self.pitch)
        sp = math.sin(self.pitch)
        cy = math.cos(self.yaw)
        sy = math.sin(self.yaw)

        ex = self.target[0] + self.distance * cp * cy
        ey = self.target[1] + self.distance * cp * sy
        ez = self.target[2] + self.distance * sp

        fx = self.target[0] - ex
        fy = self.target[1] - ey
        fz = self.target[2] - ez
        flen = math.sqrt(fx * fx + fy * fy + fz * fz) or 1.0
        forward = (fx / flen, fy / flen, fz / flen)

        rx = forward[1]
        ry = -forward[0]
        rlen = math.sqrt(rx * rx + ry * ry)
        if rlen < 1e-6:
            right = (1.0, 0.0, 0.0)
        else:
            right = (rx / rlen, ry / rlen, 0.0)

        ux = right[1] * forward[2] - right[2] * forward[1]
        uy = right[2] * forward[0] - right[0] * forward[2]
        uz = right[0] * forward[1] - right[1] * forward[0]
        up = (ux, uy, uz)

        return (ex, ey, ez), right, up, forward

    def world_to_cam(self, x: float, y: float, z: float, basis=None) -> Tuple[float, float, float]:
        eye, right, up, forward = basis if basis is not None else self.get_basis()
        dx = x - eye[0]
        dy = y - eye[1]
        dz = z - eye[2]
        cx = dx * right[0] + dy * right[1] + dz * right[2]
        cy = dx * up[0] + dy * up[1] + dz * up[2]
        cz = dx * forward[0] + dy * forward[1] + dz * forward[2]
        return cx, cy, cz

    def project(
        self,
        x: float,
        y: float,
        z: float,
        width: int,
        height: int,
        basis=None,
    ) -> Optional[Tuple[float, float, float]]:
        if width <= 0 or height <= 0:
            return None
        cx, cy, cz = self.world_to_cam(x, y, z, basis)
        if cz <= self.near:
            return None
        scale = (0.5 * height) / math.tan(math.radians(self.fov_deg * 0.5))
        sx = width * 0.5 + (cx / cz) * scale
        sy = height * 0.5 - (cy / cz) * scale
        return sx, sy, cz

    def project_segment(
        self,
        p1: Tuple[float, float, float],
        p2: Tuple[float, float, float],
        width: int,
        height: int,
        basis=None,
    ) -> Optional[Tuple[float, float, float, float, float]]:
        """Projects a 3D line segment with near-plane clipping."""
        if width <= 0 or height <= 0:
            return None
        b = basis if basis is not None else self.get_basis()
        c1 = self.world_to_cam(p1[0], p1[1], p1[2], b)
        c2 = self.world_to_cam(p2[0], p2[1], p2[2], b)
        if c1[2] <= self.near and c2[2] <= self.near:
            return None
        if c1[2] <= self.near:
            t = (self.near - c1[2]) / (c2[2] - c1[2])
            c1 = (c1[0] + (c2[0] - c1[0]) * t, c1[1] + (c2[1] - c1[1]) * t, self.near)
        elif c2[2] <= self.near:
            t = (self.near - c2[2]) / (c1[2] - c2[2])
            c2 = (c2[0] + (c1[0] - c2[0]) * t, c2[1] + (c1[1] - c2[1]) * t, self.near)

        scale = (0.5 * height) / math.tan(math.radians(self.fov_deg * 0.5))
        x1 = width * 0.5 + (c1[0] / c1[2]) * scale
        y1 = height * 0.5 - (c1[1] / c1[2]) * scale
        x2 = width * 0.5 + (c2[0] / c2[2]) * scale
        y2 = height * 0.5 - (c2[1] / c2[2]) * scale
        return x1, y1, x2, y2, 0.5 * (c1[2] + c2[2])

    def raycast_ground(
        self,
        sx: float,
        sy: float,
        width: int,
        height: int,
        plane_z: float = 0.0,
    ) -> Optional[Tuple[float, float]]:
        """Intersects screen ray with horizontal plane z=plane_z."""
        if width <= 0 or height <= 0:
            return None
        eye, right, up, forward = self.get_basis()
        scale = (0.5 * height) / math.tan(math.radians(self.fov_deg * 0.5))
        nx = (sx - width * 0.5) / scale
        ny = (height * 0.5 - sy) / scale
        dx = forward[0] + nx * right[0] + ny * up[0]
        dy = forward[1] + nx * right[1] + ny * up[1]
        dz = forward[2] + nx * right[2] + ny * up[2]
        if abs(dz) < 1e-6:
            return None
        t = (plane_z - eye[2]) / dz
        if t <= 0:
            return None
        return eye[0] + t * dx, eye[1] + t * dy
