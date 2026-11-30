import os
import re
import math
import time
import collections
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt, pyqtSignal

from modules.aruco_dicts import DICTIONARY_NAMES, get_marker_bits


@dataclass
class AnimationFrame:
    """Single frame of a drone animation (`animation.csv`)."""
    t: float
    x: float
    y: float
    z: float
    yaw: float
    r: int
    g: int
    b: int


def parse_animation_csv(text: str, default_fps: float = 20.0) -> List[AnimationFrame]:
    """Parses clever-show / technic-show animation CSV (`[frame/t,] x, y, z, yaw, r, g, b`)."""
    frames: List[AnimationFrame] = []
    dt_default = 1.0 / max(1.0, default_fps)
    col_map: Optional[Dict[str, int]] = None

    for raw_line in text.splitlines():
        line = raw_line.split('#', 1)[0].strip()
        if not line:
            continue
        sep = ',' if ',' in line else None
        parts = [p.strip() for p in (line.split(sep) if sep else line.split()) if p.strip()]
        if not parts:
            continue

        # Detect optional header row
        lower_parts = [p.lower() for p in parts]
        if any(any(ch.isalpha() for ch in p) for p in lower_parts):
            mapping: Dict[str, int] = {}
            for idx, name in enumerate(lower_parts):
                if name in ("t", "time", "frame", "frame_number"):
                    mapping["t"] = idx
                    mapping["is_frame"] = 1 if "frame" in name else 0
                elif name == "x":
                    mapping["x"] = idx
                elif name == "y":
                    mapping["y"] = idx
                elif name == "z":
                    mapping["z"] = idx
                elif name == "yaw":
                    mapping["yaw"] = idx
                elif name in ("r", "red"):
                    mapping["r"] = idx
                elif name in ("g", "green"):
                    mapping["g"] = idx
                elif name in ("b", "blue"):
                    mapping["b"] = idx
            if {"x", "y", "z", "r", "g", "b"}.issubset(mapping.keys()):
                col_map = mapping
            continue

        try:
            vals = [float(p) for p in parts]
        except ValueError:
            continue

        if col_map is not None:
            try:
                x = vals[col_map["x"]]
                y = vals[col_map["y"]]
                z = vals[col_map["z"]]
                yaw = vals[col_map["yaw"]] if "yaw" in col_map else 0.0
                r_val = vals[col_map["r"]]
                g_val = vals[col_map["g"]]
                b_val = vals[col_map["b"]]
                if "t" in col_map:
                    t_raw = vals[col_map["t"]]
                    t = t_raw * dt_default if col_map.get("is_frame") else t_raw
                else:
                    t = len(frames) * dt_default
            except (IndexError, KeyError):
                continue
        elif len(vals) >= 8:
            # frame_or_t, x, y, z, yaw, r, g, b
            t = vals[0] * dt_default if float(vals[0]).is_integer() and (not frames or vals[0] >= len(frames)) else vals[0]
            x, y, z, yaw, r_val, g_val, b_val = vals[1:8]
        elif len(vals) == 7:
            # Standard clever-show: x, y, z, yaw, red, green, blue
            t = len(frames) * dt_default
            x, y, z, yaw, r_val, g_val, b_val = vals
        elif len(vals) >= 4:
            t = len(frames) * dt_default
            x, y, z = vals[0], vals[1], vals[2]
            yaw = vals[3]
            r_val, g_val, b_val = 56.0, 189.0, 248.0
        else:
            continue

        if 0.0 <= r_val <= 1.0 and 0.0 <= g_val <= 1.0 and 0.0 <= b_val <= 1.0 and any(
            0.0 < v < 1.0 for v in (r_val, g_val, b_val)
        ):
            r_val *= 255.0
            g_val *= 255.0
            b_val *= 255.0

        frames.append(
            AnimationFrame(
                t=t,
                x=x,
                y=y,
                z=z,
                yaw=yaw,
                r=max(0, min(255, int(round(r_val)))),
                g=max(0, min(255, int(round(g_val)))),
                b=max(0, min(255, int(round(b_val)))),
            )
        )

    return frames


def parse_led_color_value(val) -> Optional[QtGui.QColor]:
    """Parses RGB color from telemetry (`[r,g,b]`, `{'r':..}`, `#rrggbb`)."""
    if val is None:
        return None
    if isinstance(val, str):
        s = val.strip()
        if s.startswith('#') and QtGui.QColor.isValidColor(s):
            return QtGui.QColor(s)
        parts = [p.strip() for p in re.split(r'[\s,;]+', s) if p.strip()]
        if len(parts) >= 3:
            try:
                val = [float(parts[0]), float(parts[1]), float(parts[2])]
            except ValueError:
                return None
    if isinstance(val, dict):
        try:
            r = float(val.get("r", val.get("red", 0)))
            g = float(val.get("g", val.get("green", 0)))
            b = float(val.get("b", val.get("blue", 0)))
            val = [r, g, b]
        except (TypeError, ValueError):
            return None
    if isinstance(val, (list, tuple)) and len(val) >= 3:
        try:
            r, g, b = float(val[0]), float(val[1]), float(val[2])
        except (TypeError, ValueError):
            return None
        if any(math.isnan(v) for v in (r, g, b)):
            return None
        if 0.0 <= r <= 1.0 and 0.0 <= g <= 1.0 and 0.0 <= b <= 1.0 and any(0.0 < v < 1.0 for v in (r, g, b)):
            r, g, b = r * 255.0, g * 255.0, b * 255.0
        return QtGui.QColor(
            max(0, min(255, int(round(r)))),
            max(0, min(255, int(round(g)))),
            max(0, min(255, int(round(b)))),
        )
    return None


class AnimationShowManager:
    """Stores per-copter animation CSVs and provides time-synced RGB/pose sampling."""

    def __init__(self):
        self.animations: Dict[str, List[AnimationFrame]] = {}
        # Live playback per copter_id: {"start": float, "paused": bool, "elapsed": float}
        self.live_playback: Dict[str, dict] = {}
        self.preview_active = False
        self.preview_time = 0.0
        self.preview_speed = 1.0

    def load_for_copter(self, copter_id: str, filepath: str) -> int:
        with open(filepath, "r", encoding="utf-8", errors="replace") as f:
            frames = parse_animation_csv(f.read())
        if frames:
            self.animations[str(copter_id)] = frames
        return len(frames)

    def load_directory(self, directory: str) -> int:
        loaded = 0
        for name in sorted(os.listdir(directory)):
            if not name.lower().endswith((".csv", ".txt")):
                continue
            copter_id = os.path.splitext(name)[0]
            full = os.path.join(directory, name)
            if os.path.isfile(full):
                if self.load_for_copter(copter_id, full) > 0:
                    loaded += 1
        return loaded

    def start_live(self, copter_ids: List[str], start_timestamp: float):
        for cid in copter_ids:
            self.live_playback[str(cid)] = {
                "start": float(start_timestamp),
                "paused": False,
                "elapsed": 0.0,
            }

    def pause_live(self, copter_ids: List[str], now_ts: float):
        for cid in copter_ids:
            st = self.live_playback.get(str(cid))
            if st and not st["paused"]:
                st["elapsed"] = max(0.0, now_ts - st["start"])
                st["paused"] = True

    def resume_live(self, copter_ids: List[str], resume_timestamp: float):
        for cid in copter_ids:
            st = self.live_playback.get(str(cid))
            if st and st["paused"]:
                st["start"] = float(resume_timestamp) - st["elapsed"]
                st["paused"] = False

    def stop_live(self, copter_ids: Optional[List[str]] = None):
        if copter_ids is None:
            self.live_playback.clear()
        else:
            for cid in copter_ids:
                self.live_playback.pop(str(cid), None)

    def sample(self, copter_id: str, elapsed_s: float) -> Optional[AnimationFrame]:
        frames = self.animations.get(str(copter_id))
        if not frames:
            return None
        if elapsed_s <= frames[0].t:
            return frames[0]
        if elapsed_s >= frames[-1].t:
            return frames[-1]

        # Binary search for frame interval
        lo, hi = 0, len(frames) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if frames[mid].t <= elapsed_s:
                lo = mid
            else:
                hi = mid

        f0, f1 = frames[lo], frames[hi]
        span = f1.t - f0.t
        alpha = (elapsed_s - f0.t) / span if span > 1e-6 else 0.0
        dyaw = (f1.yaw - f0.yaw + math.pi) % (2.0 * math.pi) - math.pi
        return AnimationFrame(
            t=elapsed_s,
            x=f0.x + (f1.x - f0.x) * alpha,
            y=f0.y + (f1.y - f0.y) * alpha,
            z=f0.z + (f1.z - f0.z) * alpha,
            yaw=f0.yaw + dyaw * alpha,
            r=int(round(f0.r + (f1.r - f0.r) * alpha)),
            g=int(round(f0.g + (f1.g - f0.g) * alpha)),
            b=int(round(f0.b + (f1.b - f0.b) * alpha)),
        )

    def get_live_color(self, copter_id: str, now_ts: float) -> Optional[QtGui.QColor]:
        st = self.live_playback.get(str(copter_id))
        if not st or str(copter_id) not in self.animations:
            return None
        elapsed = st["elapsed"] if st["paused"] else (now_ts - st["start"])
        if elapsed < 0.0:
            elapsed = 0.0
        frames = self.animations[str(copter_id)]
        if elapsed > frames[-1].t + 1.5:
            return None
        frame = self.sample(copter_id, elapsed)
        if frame is None:
            return None
        return QtGui.QColor(frame.r, frame.g, frame.b)

    def max_duration(self) -> float:
        return max((frames[-1].t for frames in self.animations.values() if frames), default=0.0)

    def step_preview(self, dt: float) -> List[Tuple[str, AnimationFrame]]:
        if not self.preview_active or not self.animations:
            return []
        dur = self.max_duration()
        self.preview_time += dt * self.preview_speed
        if dur > 0.0 and self.preview_time > dur:
            self.preview_time %= dur
        out: List[Tuple[str, AnimationFrame]] = []
        for cid in sorted(self.animations.keys()):
            fr = self.sample(cid, self.preview_time)
            if fr is not None:
                out.append((cid, fr))
        return out


@dataclass
class MarkerItem:
    """Represents a single ArUco / waypoint marker on the 3D map."""
    marker_id: int
    length: float = 0.33
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0    # radians (aruco_pose convention)
    pitch: float = 0.0  # radians
    roll: float = 0.0   # radians


def parse_aruco_map_text(text: str, angles_in_degrees: bool = False) -> List[MarkerItem]:
    """Parses aruco_pose map text (`id length x y z [yaw pitch roll]`)."""
    markers: List[MarkerItem] = []
    for raw_line in text.splitlines():
        line = raw_line.split('#', 1)[0].strip()
        if not line:
            continue
        parts = line.replace(',', '.').split()
        if len(parts) < 5:
            continue
        try:
            marker_id = int(float(parts[0]))
            length = max(0.05, float(parts[1]))
            x = float(parts[2])
            y = float(parts[3])
            z = float(parts[4])
            yaw = float(parts[5]) if len(parts) > 5 else 0.0
            pitch = float(parts[6]) if len(parts) > 6 else 0.0
            roll = float(parts[7]) if len(parts) > 7 else 0.0
        except ValueError:
            continue
        if angles_in_degrees:
            yaw = math.radians(yaw)
            pitch = math.radians(pitch)
            roll = math.radians(roll)
        markers.append(MarkerItem(marker_id, length, x, y, z, yaw, pitch, roll))
    return markers


def format_aruco_map_text(markers: List[MarkerItem]) -> str:
    """Serializes markers into standard aruco_pose `.txt` format (angles in radians)."""
    lines = ["# id\tlength\tx\ty\tz\tyaw\tpitch\troll"]
    for m in markers:
        lines.append(
            f"{m.marker_id}\t{m.length:.3f}\t{m.x:.3f}\t{m.y:.3f}\t{m.z:.3f}\t"
            f"{m.yaw:.4f}\t{m.pitch:.4f}\t{m.roll:.4f}"
        )
    return "\n".join(lines) + "\n"


def generate_marker_grid(
    rows: int = 3,
    cols: int = 3,
    spacing: float = 1.0,
    marker_size: float = 0.33,
    origin_x: float = -1.0,
    origin_y: float = -1.0,
    z: float = 0.0,
    start_id: int = 0,
) -> List[MarkerItem]:
    """Generates a regular grid of markers."""
    markers: List[MarkerItem] = []
    idx = start_id
    for r in range(rows):
        for c in range(cols):
            markers.append(
                MarkerItem(
                    marker_id=idx,
                    length=marker_size,
                    x=round(origin_x + c * spacing, 3),
                    y=round(origin_y + r * spacing, 3),
                    z=round(z, 3),
                )
            )
            idx += 1
    return markers


def _euler_zyx_matrix(yaw: float, pitch: float, roll: float) -> Tuple[Tuple[float, float, float], ...]:
    """Returns 3x3 rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _rotate_point(
    mat: Tuple[Tuple[float, float, float], ...],
    px: float,
    py: float,
    pz: float,
) -> Tuple[float, float, float]:
    return (
        mat[0][0] * px + mat[0][1] * py + mat[0][2] * pz,
        mat[1][0] * px + mat[1][1] * py + mat[1][2] * pz,
        mat[2][0] * px + mat[2][1] * py + mat[2][2] * pz,
    )


def _lerp_angle(current: float, target: float, alpha: float) -> float:
    diff = (target - current + math.pi) % (2.0 * math.pi) - math.pi
    return current + diff * alpha


def _catmull_rom(
    p0: Tuple[float, float, float],
    p1: Tuple[float, float, float],
    p2: Tuple[float, float, float],
    p3: Tuple[float, float, float],
    t: float,
) -> Tuple[float, float, float]:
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

        # Offset from target to camera eye
        ex = self.target[0] + self.distance * cp * cy
        ey = self.target[1] + self.distance * cp * sy
        ez = self.target[2] + self.distance * sp

        fx = self.target[0] - ex
        fy = self.target[1] - ey
        fz = self.target[2] - ez
        flen = math.sqrt(fx * fx + fy * fy + fz * fz) or 1.0
        forward = (fx / flen, fy / flen, fz / flen)

        # right = normalize(forward x world_up(0, 0, 1))
        rx = forward[1] * 1.0 - forward[2] * 0.0
        ry = forward[2] * 0.0 - forward[0] * 1.0
        rz = forward[0] * 0.0 - forward[1] * 0.0
        rlen = math.sqrt(rx * rx + ry * ry + rz * rz)
        if rlen < 1e-6:
            right = (1.0, 0.0, 0.0)
        else:
            right = (rx / rlen, ry / rlen, rz / rlen)

        # up = right x forward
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
        """Projects a 3D line segment with near-plane clipping. Returns (x1, y1, x2, y2, avg_depth)."""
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


class DroneVisualState:
    """Smoothly interpolated 3D visual state for a single live or demo drone."""

    def __init__(self, key: str, copter_id: str, is_demo: bool = False):
        self.key = key
        self.copter_id = copter_id
        self.is_demo = is_demo

        self.connected = True
        self.checked = False
        self.all_checks = True
        self.fcu_status = "STANDBY"
        self.mode = ""
        self.battery_pct = None
        self.has_valid_pos = False

        self.pos = [0.0, 0.0, 0.0]
        self.target_pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.target_yaw = 0.0
        self.pitch_tilt = 0.0
        self.roll_tilt = 0.0

        self.rotor_phase = (hash(key) % 100) * 0.06
        self.led_color = QtGui.QColor(56, 189, 248)
        self.explicit_led_color: Optional[QtGui.QColor] = None
        self.has_animation_led = False
        self.trail = collections.deque(maxlen=150)
        self._last_trail_pos = None

    def set_target(self, x: float, y: float, z: float, yaw_rad: float, snap: bool = False):
        self.target_pos[0] = x
        self.target_pos[1] = y
        self.target_pos[2] = z
        self.target_yaw = yaw_rad
        if snap or not self.has_valid_pos:
            self.pos = [x, y, z]
            self.yaw = yaw_rad
            self.vel = [0.0, 0.0, 0.0]
            self._last_trail_pos = (x, y, z)
        self.has_valid_pos = True

    def step(self, dt: float):
        if not self.has_valid_pos:
            return

        dt = max(0.001, min(dt, 0.1))
        # High-responsiveness smoothing for crisp tracking at 10-30 Hz telemetry & 60 FPS display
        smooth = 1.0 - math.exp(-18.0 * dt)
        old_x, old_y, old_z = self.pos
        self.pos[0] += (self.target_pos[0] - old_x) * smooth
        self.pos[1] += (self.target_pos[1] - old_y) * smooth
        self.pos[2] += (self.target_pos[2] - old_z) * smooth
        self.yaw = _lerp_angle(self.yaw, self.target_yaw, min(1.0, 1.0 - math.exp(-22.0 * dt)))

        inst_vx = (self.pos[0] - old_x) / dt
        inst_vy = (self.pos[1] - old_y) / dt
        inst_vz = (self.pos[2] - old_z) / dt
        v_smooth = 1.0 - math.exp(-10.0 * dt)
        self.vel[0] += (inst_vx - self.vel[0]) * v_smooth
        self.vel[1] += (inst_vy - self.vel[1]) * v_smooth
        self.vel[2] += (inst_vz - self.vel[2]) * v_smooth

        # Transform world velocity to body frame for realistic quadrotor banking
        cy, sy = math.cos(-self.yaw), math.sin(-self.yaw)
        body_vx = self.vel[0] * cy - self.vel[1] * sy
        body_vy = self.vel[0] * sy + self.vel[1] * cy

        max_tilt = math.radians(22.0)
        desired_pitch = max(-max_tilt, min(max_tilt, body_vx * 0.16))
        desired_roll = max(-max_tilt, min(max_tilt, -body_vy * 0.16))
        t_smooth = 1.0 - math.exp(-12.0 * dt)
        self.pitch_tilt += (desired_pitch - self.pitch_tilt) * t_smooth
        self.roll_tilt += (desired_roll - self.roll_tilt) * t_smooth

        # Spin propellers based on airborne / active state
        is_flying = self.is_demo or self.fcu_status == "ACTIVE" or self.pos[2] > 0.12
        spin_rate = 38.0 if is_flying else (8.0 if self.connected else 0.0)
        self.rotor_phase = (self.rotor_phase + spin_rate * dt) % (2.0 * math.pi)

        # Record trail point when moved enough
        if self._last_trail_pos is None:
            self._last_trail_pos = tuple(self.pos)
        else:
            dx = self.pos[0] - self._last_trail_pos[0]
            dy = self.pos[1] - self._last_trail_pos[1]
            dz = self.pos[2] - self._last_trail_pos[2]
            if dx * dx + dy * dy + dz * dz >= 0.0025:  # 5 cm
                self.trail.append((self.pos[0], self.pos[1], self.pos[2], QtGui.QColor(self.led_color)))
                self._last_trail_pos = (self.pos[0], self.pos[1], self.pos[2])


class DemoSwarmController:
    """Generates smooth multi-drone choreographies over the current marker map."""

    PATTERNS = ("Патруль по меткам", "Шоу-формация", "Восьмёрка над картой")

    def __init__(self):
        self.active = False
        self.num_drones = 3
        self.speed = 1.0
        self.pattern = self.PATTERNS[0]
        self.sim_time = 0.0

    def reset(self):
        self.sim_time = 0.0

    def step(self, dt: float, markers: List[MarkerItem]) -> Tuple[List[DroneVisualState], List[Tuple[float, float, float]]]:
        """Advances demo simulation and returns virtual drones + planned route curve."""
        if not self.active:
            return [], []

        self.sim_time += dt * self.speed
        route_pts = self._build_route(markers)
        drones: List[DroneVisualState] = []

        # Compute map center & radius
        if markers:
            cx = sum(m.x for m in markers) / len(markers)
            cy = sum(m.y for m in markers) / len(markers)
            cz = sum(m.z for m in markers) / len(markers)
            rx = max(1.2, 0.5 * (max(m.x for m in markers) - min(m.x for m in markers)) + 0.6)
            ry = max(1.2, 0.5 * (max(m.y for m in markers) - min(m.y for m in markers)) + 0.6)
        else:
            cx, cy, cz, rx, ry = 0.0, 0.0, 0.0, 2.0, 2.0

        # Smooth takeoff envelope during first 1.8 seconds
        takeoff_factor = min(1.0, self.sim_time / 1.8)
        takeoff_ease = 0.5 - 0.5 * math.cos(takeoff_factor * math.pi)

        n = max(1, self.num_drones)
        for i in range(n):
            drone = DroneVisualState(key=f"__demo_{i}", copter_id=f"DEMO-{i+1}", is_demo=True)
            drone.fcu_status = "ACTIVE"
            drone.mode = "AUTO.SHOW"
            drone.battery_pct = max(25.0, 96.0 - (self.sim_time * 0.25) % 40.0)

            phase_offset = i / float(n)
            if self.pattern == self.PATTERNS[0] and len(route_pts) >= 2:
                # Marker Tour: smooth Catmull-Rom spline visiting all markers
                x, y, z, yaw = self._sample_spline(route_pts, self.sim_time * 0.14 + phase_offset)
                # Stagger altitudes slightly so drones never intersect
                z += 0.22 * (i - (n - 1) * 0.5) + 0.08 * math.sin(self.sim_time * 2.1 + i * 1.4)
            elif self.pattern == self.PATTERNS[1]:
                # Synchronized formation orbiting & breathing over marker map
                ang = self.sim_time * 0.75 + phase_offset * 2.0 * math.pi
                breath = 0.72 + 0.28 * math.sin(self.sim_time * 0.65)
                x = cx + rx * breath * math.cos(ang)
                y = cy + ry * breath * math.sin(ang)
                z = cz + 1.35 + 0.45 * math.sin(self.sim_time * 1.2 + phase_offset * 2.0 * math.pi)
                yaw = ang + math.pi * 0.5
            else:
                # Figure-8 (Lissajous) above the marker map
                t = self.sim_time * 0.65 + phase_offset * 2.0 * math.pi
                x = cx + rx * math.sin(t)
                y = cy + ry * 0.75 * math.sin(2.0 * t)
                z = cz + 1.45 + 0.35 * math.cos(t * 2.0 + i)
                vx = rx * math.cos(t)
                vy = ry * 1.5 * math.cos(2.0 * t)
                yaw = math.atan2(vy, vx)

            z = max(0.05, z * takeoff_ease)

            # Dynamic rainbow LED show color
            hue = int(((self.sim_time * 42.0) + i * (360.0 / n)) % 360)
            drone.led_color = QtGui.QColor.fromHsv(hue, 210, 255)
            drone.set_target(x, y, z, yaw, snap=True)
            drones.append(drone)

        return drones, route_pts

    def _build_route(self, markers: List[MarkerItem]) -> List[Tuple[float, float, float]]:
        if not markers:
            markers = generate_marker_grid(2, 2, spacing=2.2, origin_x=-1.1, origin_y=-1.1)
        ordered = sorted(markers, key=lambda m: m.marker_id)
        return [(m.x, m.y, m.z + 1.25) for m in ordered]

    def _sample_spline(
        self,
        pts: List[Tuple[float, float, float]],
        u: float,
    ) -> Tuple[float, float, float, float]:
        count = len(pts)
        s = (u % 1.0) * count
        idx = int(math.floor(s))
        t = s - idx
        p0 = pts[(idx - 1) % count]
        p1 = pts[idx % count]
        p2 = pts[(idx + 1) % count]
        p3 = pts[(idx + 2) % count]
        x, y, z = _catmull_rom(p0, p1, p2, p3, t)
        # Look slightly ahead for heading yaw
        t_next = t + 0.03
        if t_next <= 1.0:
            nx, ny, _ = _catmull_rom(p0, p1, p2, p3, t_next)
        else:
            np0, np1, np2, np3 = p1, p2, p3, pts[(idx + 3) % count]
            nx, ny, _ = _catmull_rom(np0, np1, np2, np3, t_next - 1.0)
        yaw = math.atan2(ny - y, nx - x)
        return x, y, z, yaw


class DroneMap3DWidget(QtWidgets.QWidget):
    """Interactive pure-PyQt5 3D viewport for ArUco marker maps and smoothly animated drones."""

    markerPlaced = pyqtSignal(float, float)
    droneClicked = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(240, 180)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)

        self.camera = Camera3D()
        self.markers: List[MarkerItem] = []
        self.real_drones: Dict[str, DroneVisualState] = {}
        self.demo_drones: Dict[str, DroneVisualState] = {}
        self.csv_drones: Dict[str, DroneVisualState] = {}
        self.demo_controller = DemoSwarmController()
        self.animation_manager = AnimationShowManager()
        self.route_points: List[Tuple[float, float, float]] = []

        self.show_grid = True
        self.show_trails = True
        self.show_labels = True
        self.show_route = True
        self.aruco_dictionary = DICTIONARY_NAMES[0]
        self.follow_drone_key: Optional[str] = None
        self.selected_drone_key: Optional[str] = None
        self.place_marker_mode = False

        self._hover_ground: Optional[Tuple[float, float]] = None
        self._drone_screen_boxes: List[Tuple[str, QtCore.QRectF]] = []
        self._drag_mode: Optional[str] = None
        self._last_mouse_pos = QtCore.QPoint()
        self._last_tick = time.monotonic()
        self._telem_packet_times = collections.deque(maxlen=60)
        self._measured_telem_hz = 0.0

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(16)  # ~60 FPS

    def set_markers(self, markers: List[MarkerItem]):
        self.markers = list(markers)
        self.update()

    def auto_focus(self):
        points: List[Tuple[float, float, float]] = [(m.x, m.y, m.z) for m in self.markers]
        for d in self._active_drones():
            if d.has_valid_pos:
                points.append((d.pos[0], d.pos[1], d.pos[2]))
        if not points:
            self.camera.reset_iso((0.0, 0.0, 0.4), 6.5)
            self.update()
            return
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        zs = [p[2] for p in points]
        cx = 0.5 * (min(xs) + max(xs))
        cy = 0.5 * (min(ys) + max(ys))
        cz = max(0.3, 0.5 * (min(zs) + max(zs)))
        span = max(max(xs) - min(xs), max(ys) - min(ys), 2.5)
        self.camera.reset_iso((cx, cy, cz), max(4.2, span * 1.55))
        self.update()

    def sync_real_drones(self, snapshots: List[dict], record_packet: bool = False):
        """Updates live drone targets and animation LED colors from CopterDataModel snapshots."""
        if record_packet:
            now_mono = time.monotonic()
            self._telem_packet_times.append(now_mono)
            recent = [t for t in self._telem_packet_times if now_mono - t <= 2.0]
            if len(recent) >= 2:
                span = recent[-1] - recent[0]
                if span > 1e-3:
                    per_drone = max(1, len(snapshots))
                    self._measured_telem_hz = ((len(recent) - 1) / span) / per_drone

        now_wall = time.time()
        active_keys = set()
        for snap in snapshots:
            key = snap["key"]
            active_keys.add(key)
            drone = self.real_drones.get(key)
            if drone is None:
                drone = DroneVisualState(key=key, copter_id=str(snap["copter_id"]), is_demo=False)
                self.real_drones[key] = drone

            drone.copter_id = str(snap["copter_id"])
            drone.connected = bool(snap["connected"])
            drone.checked = bool(snap["checked"])
            drone.all_checks = bool(snap["all_checks"])
            drone.fcu_status = str(snap.get("fcu_status") or "")
            drone.mode = str(snap.get("mode") or "")
            drone.battery_pct = snap.get("battery_pct")
            drone.explicit_led_color = snap.get("led_color")

            # Priority: 1) explicit telemetry LED color, 2) active animation.csv color, 3) status color
            anim_color = self.animation_manager.get_live_color(drone.copter_id, now_wall)
            if drone.explicit_led_color is not None:
                drone.led_color = QtGui.QColor(drone.explicit_led_color)
                drone.has_animation_led = True
            elif anim_color is not None:
                drone.led_color = anim_color
                drone.has_animation_led = True
            else:
                drone.has_animation_led = False
                if not drone.connected:
                    drone.led_color = QtGui.QColor(239, 68, 68)
                elif drone.fcu_status == "ACTIVE":
                    drone.led_color = QtGui.QColor(34, 211, 238)
                elif drone.all_checks:
                    drone.led_color = QtGui.QColor(52, 211, 153)
                else:
                    drone.led_color = QtGui.QColor(251, 191, 36)

            pos = snap.get("position")
            if pos is not None:
                x, y, z, yaw_deg = pos
                drone.set_target(x, y, z, math.radians(yaw_deg))

        for stale_key in list(self.real_drones.keys()):
            if stale_key not in active_keys:
                self.real_drones.pop(stale_key, None)

    def set_demo_active(self, active: bool):
        self.demo_controller.active = active
        if active:
            self.demo_controller.reset()
        else:
            self.demo_drones.clear()
            self.route_points = []
        self.update()

    def set_csv_preview_active(self, active: bool):
        self.animation_manager.preview_active = active
        if active:
            self.animation_manager.preview_time = 0.0
        else:
            self.csv_drones.clear()
        self.update()

    def _active_drones(self) -> List[DroneVisualState]:
        return list(self.real_drones.values()) + list(self.demo_drones.values()) + list(self.csv_drones.values())

    def _on_tick(self):
        now_t = time.monotonic()
        dt = max(0.001, min(0.1, now_t - self._last_tick))
        self._last_tick = now_t

        if self.demo_controller.active:
            stepped_demo, route_pts = self.demo_controller.step(dt, self.markers)
            self.route_points = route_pts
            new_keys = set()
            for d in stepped_demo:
                new_keys.add(d.key)
                existing = self.demo_drones.get(d.key)
                if existing is None:
                    d.has_animation_led = True
                    self.demo_drones[d.key] = d
                else:
                    existing.led_color = d.led_color
                    existing.has_animation_led = True
                    existing.battery_pct = d.battery_pct
                    existing.fcu_status = d.fcu_status
                    existing.mode = d.mode
                    existing.set_target(d.target_pos[0], d.target_pos[1], d.target_pos[2], d.target_yaw)
            for k in list(self.demo_drones.keys()):
                if k not in new_keys:
                    self.demo_drones.pop(k, None)

        if self.animation_manager.preview_active:
            sampled = self.animation_manager.step_preview(dt)
            csv_keys = set()
            for cid, fr in sampled:
                key = f"__csv_{cid}"
                csv_keys.add(key)
                existing = self.csv_drones.get(key)
                if existing is None:
                    existing = DroneVisualState(key=key, copter_id=f"{cid}", is_demo=True)
                    existing.fcu_status = "ACTIVE"
                    existing.mode = "CSV.SHOW"
                    self.csv_drones[key] = existing
                existing.led_color = QtGui.QColor(fr.r, fr.g, fr.b)
                existing.has_animation_led = True
                existing.set_target(fr.x, fr.y, fr.z, fr.yaw)
            for k in list(self.csv_drones.keys()):
                if k not in csv_keys:
                    self.csv_drones.pop(k, None)

        # Keep live animation colors updating smoothly at 60 FPS even between telemetry packets
        if self.animation_manager.live_playback:
            now_wall = time.time()
            for drone in self.real_drones.values():
                if drone.explicit_led_color is None:
                    anim_col = self.animation_manager.get_live_color(drone.copter_id, now_wall)
                    if anim_col is not None:
                        drone.led_color = anim_col
                        drone.has_animation_led = True

        for drone in self.real_drones.values():
            drone.step(dt)
        for drone in self.demo_drones.values():
            drone.step(dt)
        for drone in self.csv_drones.values():
            drone.step(dt)

        if self.follow_drone_key:
            target_drone = self.real_drones.get(self.follow_drone_key) or self.demo_drones.get(self.follow_drone_key)
            if target_drone and target_drone.has_valid_pos:
                s = 1.0 - math.exp(-7.0 * dt)
                for idx in range(3):
                    self.camera.target[idx] += (target_drone.pos[idx] - self.camera.target[idx]) * s

        self.update()

    # -------------------- Mouse Interaction --------------------

    def mousePressEvent(self, event: QtGui.QMouseEvent):
        self._last_mouse_pos = event.pos()
        if event.button() == Qt.LeftButton and self.place_marker_mode:
            hit = self.camera.raycast_ground(event.x(), event.y(), self.width(), self.height(), 0.0)
            if hit is not None:
                self.markerPlaced.emit(round(hit[0], 2), round(hit[1], 2))
                return

        if event.button() == Qt.LeftButton:
            # Check if clicking a drone badge/body first
            for key, rect in reversed(self._drone_screen_boxes):
                if rect.contains(event.pos()):
                    self.selected_drone_key = key
                    self.droneClicked.emit(key)
                    self.update()
                    break
            if event.modifiers() & Qt.ShiftModifier:
                self._drag_mode = "pan"
            else:
                self._drag_mode = "orbit"
        elif event.button() in (Qt.RightButton, Qt.MiddleButton):
            self._drag_mode = "pan"

    def mouseMoveEvent(self, event: QtGui.QMouseEvent):
        if self.place_marker_mode:
            self._hover_ground = self.camera.raycast_ground(event.x(), event.y(), self.width(), self.height(), 0.0)
            self.setCursor(Qt.CrossCursor)
        else:
            self._hover_ground = None
            self.setCursor(Qt.OpenHandCursor if not self._drag_mode else Qt.ClosedHandCursor)

        if not self._drag_mode:
            return

        dx = event.x() - self._last_mouse_pos.x()
        dy = event.y() - self._last_mouse_pos.y()
        self._last_mouse_pos = event.pos()

        if self._drag_mode == "orbit":
            self.camera.yaw -= dx * 0.008
            self.camera.pitch = max(math.radians(-85.0), min(math.radians(88.0), self.camera.pitch + dy * 0.008))
        elif self._drag_mode == "pan":
            _, right, up, _ = self.camera.get_basis()
            pan_scale = self.camera.distance * 0.0018
            for i in range(3):
                self.camera.target[i] -= right[i] * dx * pan_scale
                self.camera.target[i] += up[i] * dy * pan_scale
        self.update()

    def mouseReleaseEvent(self, event: QtGui.QMouseEvent):
        self._drag_mode = None
        if not self.place_marker_mode:
            self.setCursor(Qt.OpenHandCursor)

    def wheelEvent(self, event: QtGui.QWheelEvent):
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 0.88 if delta > 0 else 1.13
        self.camera.distance = max(1.0, min(60.0, self.camera.distance * factor))
        self.update()

    # -------------------- Rendering --------------------

    def paintEvent(self, event: QtGui.QPaintEvent):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        painter.setRenderHint(QtGui.QPainter.TextAntialiasing, True)

        w, h = self.width(), self.height()
        self._draw_backdrop(painter, w, h)

        basis = self.camera.get_basis()
        if self.show_grid:
            self._draw_grid_and_axes(painter, w, h, basis)

        self._draw_markers(painter, w, h, basis)
        if self.show_route and len(self.route_points) >= 2:
            self._draw_route(painter, w, h, basis)

        if self.place_marker_mode and self._hover_ground is not None:
            self._draw_place_preview(painter, w, h, basis, self._hover_ground)

        # Depth-sort drones far-to-near
        self._drone_screen_boxes.clear()
        drones = [d for d in self._active_drones() if d.has_valid_pos]
        drones.sort(key=lambda d: self.camera.world_to_cam(d.pos[0], d.pos[1], d.pos[2], basis)[2], reverse=True)

        for drone in drones:
            if self.show_trails:
                self._draw_trail(painter, w, h, basis, drone)
            self._draw_drone(painter, w, h, basis, drone)

        self._draw_hud(painter, w, h, len(drones))

    def _draw_backdrop(self, painter: QtGui.QPainter, w: int, h: int):
        grad = QtGui.QLinearGradient(0, 0, 0, h)
        grad.setColorAt(0.0, QtGui.QColor(10, 15, 29))
        grad.setColorAt(0.6, QtGui.QColor(16, 24, 44))
        grad.setColorAt(1.0, QtGui.QColor(22, 33, 56))
        painter.fillRect(0, 0, w, h, grad)

    def _compute_grid_bounds(self) -> Tuple[int, int, int, int]:
        xs = [m.x for m in self.markers] + [d.pos[0] for d in self._active_drones() if d.has_valid_pos]
        ys = [m.y for m in self.markers] + [d.pos[1] for d in self._active_drones() if d.has_valid_pos]
        if not xs:
            return -5, 5, -5, 5
        min_x = int(math.floor(min(xs))) - 2
        max_x = int(math.ceil(max(xs))) + 2
        min_y = int(math.floor(min(ys))) - 2
        max_y = int(math.ceil(max(ys))) + 2
        return min(min_x, -3), max(max_x, 3), min(min_y, -3), max(max_y, 3)

    def _draw_grid_and_axes(self, painter: QtGui.QPainter, w: int, h: int, basis):
        min_x, max_x, min_y, max_y = self._compute_grid_bounds()

        for gx in range(min_x, max_x + 1):
            is_axis = gx == 0
            seg = self.camera.project_segment((gx, min_y, 0.0), (gx, max_y, 0.0), w, h, basis)
            if seg:
                color = QtGui.QColor(70, 96, 138, 120) if is_axis else QtGui.QColor(52, 72, 108, 65)
                painter.setPen(QtGui.QPen(color, 1.3 if is_axis else 1.0))
                painter.drawLine(QtCore.QPointF(seg[0], seg[1]), QtCore.QPointF(seg[2], seg[3]))

        for gy in range(min_y, max_y + 1):
            is_axis = gy == 0
            seg = self.camera.project_segment((min_x, gy, 0.0), (max_x, gy, 0.0), w, h, basis)
            if seg:
                color = QtGui.QColor(70, 96, 138, 120) if is_axis else QtGui.QColor(52, 72, 108, 65)
                painter.setPen(QtGui.QPen(color, 1.3 if is_axis else 1.0))
                painter.drawLine(QtCore.QPointF(seg[0], seg[1]), QtCore.QPointF(seg[2], seg[3]))

        # World XYZ axes
        axes = (
            ((0, 0, 0), (1.3, 0, 0), QtGui.QColor(248, 113, 113), "X"),
            ((0, 0, 0), (0, 1.3, 0), QtGui.QColor(74, 222, 128), "Y"),
            ((0, 0, 0), (0, 0, 1.3), QtGui.QColor(96, 165, 250), "Z"),
        )
        font = painter.font()
        font.setPointSize(9)
        font.setBold(True)
        painter.setFont(font)
        for p0, p1, col, label in axes:
            seg = self.camera.project_segment(p0, p1, w, h, basis)
            if seg:
                painter.setPen(QtGui.QPen(col, 2.2))
                painter.drawLine(QtCore.QPointF(seg[0], seg[1]), QtCore.QPointF(seg[2], seg[3]))
                painter.drawText(QtCore.QPointF(seg[2] + 4, seg[3] - 4), label)

    def _draw_markers(self, painter: QtGui.QPainter, w: int, h: int, basis):
        if not self.markers:
            return

        # Sort markers far-to-near
        drones = [d for d in self._active_drones() if d.has_valid_pos]
        ordered = sorted(
            self.markers,
            key=lambda m: self.camera.world_to_cam(m.x, m.y, m.z, basis)[2],
            reverse=True,
        )

        for marker in ordered:
            mat = _euler_zyx_matrix(marker.yaw, marker.pitch, marker.roll)
            half = marker.length * 0.5
            # Top-left (-X, +Y), top-right (+X, +Y), bottom-right (+X, -Y), bottom-left (-X, -Y)
            local_corners = (
                (-half, half, 0.0),
                (half, half, 0.0),
                (half, -half, 0.0),
                (-half, -half, 0.0),
            )
            screen_poly = QtGui.QPolygonF()
            visible = True
            for lx, ly, lz in local_corners:
                rx, ry, rz = _rotate_point(mat, lx, ly, lz)
                wx, wy, wz = marker.x + rx, marker.y + ry, marker.z + rz
                proj = self.camera.project(wx, wy, wz, w, h, basis)
                if proj is None:
                    visible = False
                    break
                screen_poly.append(QtCore.QPointF(proj[0], proj[1]))
            if not visible:
                continue

            # Highlight if any drone is flying over this marker
            near_drone = any(
                ((d.pos[0] - marker.x) ** 2 + (d.pos[1] - marker.y) ** 2) <= max(0.35, marker.length * 1.6) ** 2
                for d in drones
            )

            # Real ArUco markers have a black outer border (1 module thick) and white (1) / black (0) inner cells
            border_col = QtGui.QColor(34, 211, 238) if near_drone else QtGui.QColor(148, 163, 184, 175)
            fill_col = QtGui.QColor(10, 14, 22, 248)
            painter.setPen(QtGui.QPen(border_col, 2.2 if near_drone else 1.2))
            painter.setBrush(fill_col)
            painter.drawPolygon(screen_poly)

            bits_grid = get_marker_bits(marker.marker_id, self.aruco_dictionary)
            n_cells = len(bits_grid)
            inner_scale = n_cells / (n_cells + 2.0)
            p00, p10, p11, p01 = [screen_poly[i] for i in range(4)]

            def uv_pt(u: float, v: float) -> QtCore.QPointF:
                uu = 0.5 + (u - 0.5) * inner_scale
                vv = 0.5 + (v - 0.5) * inner_scale
                top = p00 * (1.0 - uu) + p10 * uu
                bot = p01 * (1.0 - uu) + p11 * uu
                return top * (1.0 - vv) + bot * vv

            white_col = QtGui.QColor(246, 248, 252, 250)
            painter.setPen(QtGui.QPen(white_col, 0.4))
            painter.setBrush(white_col)
            for r in range(n_cells):
                for c in range(n_cells):
                    if bits_grid[r][c] == 1:
                        cell = QtGui.QPolygonF([
                            uv_pt(c / float(n_cells), r / float(n_cells)),
                            uv_pt((c + 1) / float(n_cells), r / float(n_cells)),
                            uv_pt((c + 1) / float(n_cells), (r + 1) / float(n_cells)),
                            uv_pt(c / float(n_cells), (r + 1) / float(n_cells)),
                        ])
                        painter.drawPolygon(cell)

            if self.show_labels:
                center_proj = self.camera.project(marker.x, marker.y, marker.z + 0.03, w, h, basis)
                if center_proj:
                    font = painter.font()
                    font.setPointSize(8)
                    font.setBold(True)
                    painter.setFont(font)
                    label = f"#{marker.marker_id}"
                    lx = center_proj[0] + 6
                    ly = center_proj[1] - 4
                    painter.setPen(QtGui.QColor(15, 23, 42, 220))
                    painter.drawText(QtCore.QPointF(lx + 1, ly + 1), label)
                    painter.setPen(QtGui.QColor(56, 189, 248) if near_drone else QtGui.QColor(226, 232, 240))
                    painter.drawText(QtCore.QPointF(lx, ly), label)

    def _draw_place_preview(self, painter: QtGui.QPainter, w: int, h: int, basis, hit: Tuple[float, float]):
        proj = self.camera.project(hit[0], hit[1], 0.0, w, h, basis)
        if not proj:
            return
        painter.setPen(QtGui.QPen(QtGui.QColor(56, 189, 248, 220), 2.0, Qt.DashLine))
        painter.setBrush(QtGui.QColor(56, 189, 248, 50))
        painter.drawEllipse(QtCore.QPointF(proj[0], proj[1]), 14, 14)
        painter.setPen(QtGui.QColor(186, 230, 253))
        painter.drawText(QtCore.QPointF(proj[0] + 16, proj[1] - 8), f"({hit[0]:.2f}, {hit[1]:.2f})")

    def _draw_route(self, painter: QtGui.QPainter, w: int, h: int, basis):
        pts = self.route_points
        samples = 64
        prev_pt = None
        pen = QtGui.QPen(QtGui.QColor(56, 189, 248, 95), 1.6, Qt.DashLine)
        painter.setPen(pen)
        count = len(pts)
        for s_idx in range(samples + 1):
            u = (s_idx / float(samples)) * count
            idx = int(math.floor(u)) % count
            t = u - math.floor(u)
            p = _catmull_rom(
                pts[(idx - 1) % count],
                pts[idx],
                pts[(idx + 1) % count],
                pts[(idx + 2) % count],
                t,
            )
            if prev_pt is not None:
                seg = self.camera.project_segment(prev_pt, p, w, h, basis)
                if seg:
                    painter.drawLine(QtCore.QPointF(seg[0], seg[1]), QtCore.QPointF(seg[2], seg[3]))
            prev_pt = p

    def _draw_trail(self, painter: QtGui.QPainter, w: int, h: int, basis, drone: DroneVisualState):
        pts = list(drone.trail)
        if len(pts) < 2:
            return
        total = len(pts) - 1
        for i in range(total):
            x1, y1, z1, col = pts[i]
            x2, y2, z2, _ = pts[i + 1]
            seg = self.camera.project_segment((x1, y1, z1), (x2, y2, z2), w, h, basis)
            if not seg:
                continue
            alpha = int(20 + 185 * ((i + 1) / float(total)) ** 1.6)
            c = QtGui.QColor(col)
            c.setAlpha(alpha)
            width_px = 1.0 + 2.0 * ((i + 1) / float(total))
            painter.setPen(QtGui.QPen(c, width_px, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QtCore.QPointF(seg[0], seg[1]), QtCore.QPointF(seg[2], seg[3]))

    def _draw_drone(self, painter: QtGui.QPainter, w: int, h: int, basis, drone: DroneVisualState):
        dx, dy, dz = drone.pos

        # 1. Ground shadow & vertical altitude line
        if dz > 0.04:
            shadow_proj = self.camera.project(dx, dy, 0.0, w, h, basis)
            drone_proj = self.camera.project(dx, dy, dz, w, h, basis)
            if shadow_proj and drone_proj:
                painter.setPen(QtGui.QPen(QtGui.QColor(drone.led_color.red(), drone.led_color.green(), drone.led_color.blue(), 90), 1.1, Qt.DashLine))
                painter.drawLine(QtCore.QPointF(drone_proj[0], drone_proj[1]), QtCore.QPointF(shadow_proj[0], shadow_proj[1]))

                r_shadow = max(4.0, min(18.0, 26.0 / max(1.0, shadow_proj[2])))
                painter.setPen(QtGui.QPen(QtGui.QColor(drone.led_color.red(), drone.led_color.green(), drone.led_color.blue(), 110), 1.2))
                painter.setBrush(QtGui.QColor(0, 0, 0, 85))
                painter.drawEllipse(QtCore.QPointF(shadow_proj[0], shadow_proj[1]), r_shadow, r_shadow * 0.55)

        center_proj = self.camera.project(dx, dy, dz, w, h, basis)
        if not center_proj:
            return

        # 2. Quadrotor 3D local geometry -> rotated by (yaw, pitch_tilt, roll_tilt)
        mat = _euler_zyx_matrix(drone.yaw, drone.pitch_tilt, drone.roll_tilt)
        arm_len = 0.22
        motor_offsets = (
            (arm_len * 0.707, arm_len * 0.707, 0.02),
            (arm_len * 0.707, -arm_len * 0.707, 0.02),
            (-arm_len * 0.707, -arm_len * 0.707, 0.02),
            (-arm_len * 0.707, arm_len * 0.707, 0.02),
        )

        def to_world(lx: float, ly: float, lz: float) -> Tuple[float, float, float]:
            rx, ry, rz = _rotate_point(mat, lx, ly, lz)
            return dx + rx, dy + ry, dz + rz

        # Glow aura (stronger multi-layer bloom when glowing with animation LED color)
        base_glow = 120.0 if drone.has_animation_led else 95.0
        glow_r = max(14.0, min(52.0 if drone.has_animation_led else 42.0, base_glow / max(1.0, center_proj[2])))
        glow = QtGui.QRadialGradient(center_proj[0], center_proj[1], glow_r)
        c_core = QtGui.QColor(drone.led_color)
        c_core.setAlpha(190 if drone.has_animation_led else (125 if (drone.checked or self.selected_drone_key == drone.key) else 75))
        c_mid = QtGui.QColor(drone.led_color)
        c_mid.setAlpha(85 if drone.has_animation_led else 25)
        c_edge = QtGui.QColor(drone.led_color)
        c_edge.setAlpha(0)
        glow.setColorAt(0.0, c_core)
        glow.setColorAt(0.45, c_mid)
        glow.setColorAt(1.0, c_edge)
        painter.setPen(Qt.NoPen)
        painter.setBrush(glow)
        painter.drawEllipse(QtCore.QPointF(center_proj[0], center_proj[1]), glow_r, glow_r)

        # Selection ring
        if drone.checked or self.selected_drone_key == drone.key:
            painter.setPen(QtGui.QPen(QtGui.QColor(250, 204, 21, 220), 1.8))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(QtCore.QPointF(center_proj[0], center_proj[1]), glow_r * 0.72, glow_r * 0.72)

        # Draw X-frame arms
        arm_pen = QtGui.QPen(QtGui.QColor(203, 213, 225, 235), 2.8, Qt.SolidLine, Qt.RoundCap)
        painter.setPen(arm_pen)
        motor_projs = []
        for idx, m_off in enumerate(motor_offsets):
            mw = to_world(*m_off)
            seg = self.camera.project_segment((dx, dy, dz), mw, w, h, basis)
            if seg:
                painter.drawLine(QtCore.QPointF(seg[0], seg[1]), QtCore.QPointF(seg[2], seg[3]))
            mp = self.camera.project(*mw, w, h, basis)
            motor_projs.append((idx, mw, mp))

        # Draw spinning rotors
        prop_r = 0.115
        for idx, mw, mp in motor_projs:
            if not mp:
                continue
            spin_dir = 1.0 if idx % 2 == 0 else -1.0
            ang = drone.rotor_phase * spin_dir + idx * 0.8
            # Rotor ring
            ring_pts = []
            for k in range(10):
                a = (k / 10.0) * 2.0 * math.pi
                pw = to_world(
                    motor_offsets[idx][0] + prop_r * math.cos(a),
                    motor_offsets[idx][1] + prop_r * math.sin(a),
                    motor_offsets[idx][2] + 0.015,
                )
                pp = self.camera.project(*pw, w, h, basis)
                if pp:
                    ring_pts.append(QtCore.QPointF(pp[0], pp[1]))
            if len(ring_pts) >= 3:
                ring_col = QtGui.QColor(drone.led_color) if drone.has_animation_led else QtGui.QColor(148, 163, 184)
                ring_col.setAlpha(140 if drone.has_animation_led else 115)
                fill_r = QtGui.QColor(ring_col)
                fill_r.setAlpha(36 if drone.has_animation_led else 24)
                painter.setPen(QtGui.QPen(ring_col, 1.0))
                painter.setBrush(fill_r)
                painter.drawPolygon(QtGui.QPolygonF(ring_pts))

            # Spinning propeller blades
            bx = prop_r * math.cos(ang)
            by = prop_r * math.sin(ang)
            b1 = to_world(motor_offsets[idx][0] - bx, motor_offsets[idx][1] - by, motor_offsets[idx][2] + 0.018)
            b2 = to_world(motor_offsets[idx][0] + bx, motor_offsets[idx][1] + by, motor_offsets[idx][2] + 0.018)
            bseg = self.camera.project_segment(b1, b2, w, h, basis)
            if bseg:
                painter.setPen(QtGui.QPen(QtGui.QColor(241, 245, 249, 220), 1.8, Qt.SolidLine, Qt.RoundCap))
                painter.drawLine(QtCore.QPointF(bseg[0], bseg[1]), QtCore.QPointF(bseg[2], bseg[3]))

        # Nose direction arrow
        nose_w = to_world(0.20, 0.0, 0.015)
        nseg = self.camera.project_segment((dx, dy, dz), nose_w, w, h, basis)
        if nseg:
            painter.setPen(QtGui.QPen(drone.led_color, 2.6, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QtCore.QPointF(nseg[0], nseg[1]), QtCore.QPointF(nseg[2], nseg[3]))

        # Central fuselage body LED lamp
        body_r = max(4.8, min(11.5, (26.0 if drone.has_animation_led else 22.0) / max(1.0, center_proj[2])))
        painter.setPen(QtGui.QPen(QtGui.QColor(15, 23, 42), 1.4))
        painter.setBrush(drone.led_color)
        painter.drawEllipse(QtCore.QPointF(center_proj[0], center_proj[1]), body_r, body_r)
        if drone.has_animation_led and (drone.led_color.red() + drone.led_color.green() + drone.led_color.blue()) > 20:
            painter.setPen(Qt.NoPen)
            painter.setBrush(QtGui.QColor(255, 255, 255, 130))
            painter.drawEllipse(QtCore.QPointF(center_proj[0] - body_r * 0.25, center_proj[1] - body_r * 0.25), body_r * 0.35, body_r * 0.35)

        # Register hit box
        hit_r = max(18.0, glow_r * 0.8)
        self._drone_screen_boxes.append(
            (drone.key, QtCore.QRectF(center_proj[0] - hit_r, center_proj[1] - hit_r, hit_r * 2, hit_r * 2))
        )

        # Floating telemetry label with LED color indicator dot
        if self.show_labels:
            font = painter.font()
            font.setPointSize(8)
            font.setBold(True)
            painter.setFont(font)
            bat = f" {drone.battery_pct:.0f}%" if drone.battery_pct is not None else ""
            text = f"{drone.copter_id} | z:{dz:.2f}m{bat}"
            fm = QtGui.QFontMetrics(font)
            dot_pad = 13
            tw = fm.horizontalAdvance(text) + 12 + dot_pad
            th = fm.height() + 4
            bx = center_proj[0] - tw * 0.5
            by = center_proj[1] - glow_r - th - 2
            badge_rect = QtCore.QRectF(bx, by, tw, th)
            painter.setPen(QtGui.QPen(drone.led_color, 1.2))
            painter.setBrush(QtGui.QColor(15, 23, 42, 210))
            painter.drawRoundedRect(badge_rect, 4, 4)

            # LED color dot inside badge
            painter.setPen(Qt.NoPen)
            painter.setBrush(drone.led_color)
            painter.drawEllipse(QtCore.QPointF(bx + 8, by + th * 0.5), 3.6, 3.6)

            painter.setPen(QtGui.QColor(248, 250, 252))
            painter.drawText(QtCore.QRectF(bx + dot_pad, by, tw - dot_pad - 2, th), Qt.AlignVCenter | Qt.AlignLeft, text)

    def _draw_hud(self, painter: QtGui.QPainter, w: int, h: int, drone_count: int):
        font = painter.font()
        font.setPointSize(9)
        font.setBold(False)
        painter.setFont(font)

        if self.animation_manager.preview_active:
            mode_text = "CSV АНИМАЦИЯ (ПРЕДПРОСМОТР)"
        elif self.demo_controller.active:
            mode_text = "DEMO РЕЖИМ"
        else:
            mode_text = "LIVE ТЕЛЕМЕТРИЯ"
        if self.animation_manager.live_playback:
            mode_text += " • LED АНИМАЦИЯ"
        if self.place_marker_mode:
            mode_text += " • Кликните по полу для метки"

        hz_str = f"   |   Позиция: {self._measured_telem_hz:.1f} Гц" if self._measured_telem_hz > 0.1 else ""
        info = f"{mode_text}   |   Дронов: {drone_count}   |   Меток: {len(self.markers)}{hz_str}"
        hint = "ЛКМ: вращение  •  ПКМ / Shift+ЛКМ: сдвиг  •  Колесо: зум"

        box = QtCore.QRectF(12, 10, min(w - 24, 620), 42)
        painter.setPen(QtGui.QPen(QtGui.QColor(71, 85, 105, 160), 1.0))
        painter.setBrush(QtGui.QColor(15, 23, 42, 185))
        painter.drawRoundedRect(box, 6, 6)

        painter.setPen(QtGui.QColor(56, 189, 248) if self.demo_controller.active else QtGui.QColor(52, 211, 153))
        painter.drawText(QtCore.QRectF(20, 12, box.width() - 16, 18), Qt.AlignVCenter | Qt.AlignLeft, info)
        painter.setPen(QtGui.QColor(148, 163, 184))
        painter.drawText(QtCore.QRectF(20, 30, box.width() - 16, 18), Qt.AlignVCenter | Qt.AlignLeft, hint)


class Drone3DPanel(QtWidgets.QWidget):
    """Complete 3D visualization + Marker Map Editor + Demo & CSV Animation control panel."""

    sendMapRequested = pyqtSignal(str)
    droneSelectedIn3D = pyqtSignal(str)
    detachToggleRequested = pyqtSignal()
    pollRateChanged = pyqtSignal(int)

    POLL_OPTIONS = (
        ("20 Гц (50 мс)", 20),
        ("30 Гц (33 мс)", 30),
        ("10 Гц (100 мс)", 10),
        ("5 Гц (200 мс)", 5),
        ("Только push (0 Гц)", 0),
    )

    def __init__(self, parent=None):
        super().__init__(parent)
        self._updating_table = False
        self._is_detached = False
        self._init_ui()
        # Populate with a clean starter 3x3 map so 3D looks meaningful right away
        self._set_markers(generate_marker_grid(3, 3, spacing=1.2, marker_size=0.33, origin_x=-1.2, origin_y=-1.2))
        self.view3d.auto_focus()

    def _init_ui(self):
        root_layout = QtWidgets.QHBoxLayout(self)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(6)

        # Left side: 3D Viewport + compact 2-row top bar (keeps minimum width small on MacBooks)
        left_widget = QtWidgets.QWidget()
        left_widget.setMinimumWidth(260)
        left_layout = QtWidgets.QVBoxLayout(left_widget)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(3)

        cam_bar_1 = QtWidgets.QHBoxLayout()
        cam_bar_1.setSpacing(4)
        cam_bar_2 = QtWidgets.QHBoxLayout()
        cam_bar_2.setSpacing(4)

        self.view3d = DroneMap3DWidget()
        self.view3d.markerPlaced.connect(self._on_marker_placed_by_click)
        self.view3d.droneClicked.connect(self.droneSelectedIn3D.emit)

        btn_iso = QtWidgets.QPushButton("Изометрия")
        btn_iso.clicked.connect(lambda: (self.view3d.camera.reset_iso(), self.view3d.auto_focus()))
        btn_top = QtWidgets.QPushButton("Сверху")
        btn_top.clicked.connect(lambda: (self.view3d.camera.set_top_view(), self.view3d.update()))
        btn_side = QtWidgets.QPushButton("Сбоку")
        btn_side.clicked.connect(lambda: (self.view3d.camera.set_side_view(), self.view3d.update()))
        btn_focus = QtWidgets.QPushButton("Авто-фокус")
        btn_focus.clicked.connect(self.view3d.auto_focus)

        self.chk_grid = QtWidgets.QCheckBox("Сетка")
        self.chk_grid.setChecked(True)
        self.chk_grid.toggled.connect(lambda v: (setattr(self.view3d, "show_grid", v), self.view3d.update()))

        self.chk_trails = QtWidgets.QCheckBox("Траектории")
        self.chk_trails.setChecked(True)
        self.chk_trails.toggled.connect(lambda v: (setattr(self.view3d, "show_trails", v), self.view3d.update()))

        self.chk_labels = QtWidgets.QCheckBox("Подписи")
        self.chk_labels.setChecked(True)
        self.chk_labels.toggled.connect(lambda v: (setattr(self.view3d, "show_labels", v), self.view3d.update()))

        self.combo_poll = QtWidgets.QComboBox()
        self.combo_poll.setToolTip("Частота опроса текущей позиции дронов сервером")
        for label, hz in self.POLL_OPTIONS:
            self.combo_poll.addItem(label, hz)
        self.combo_poll.currentIndexChanged.connect(self._on_poll_combo_changed)

        self.btn_detach = QtWidgets.QPushButton("🗗 В отдельное окно")
        self.btn_detach.setToolTip("Вынести 3D визуализацию в отдельное красивое окно (удобно для второго монитора)")
        self.btn_detach.clicked.connect(self.detachToggleRequested.emit)

        self.btn_toggle_sidebar = QtWidgets.QPushButton("Скрыть панель ▸")
        self.btn_toggle_sidebar.setCheckable(True)
        self.btn_toggle_sidebar.toggled.connect(self._toggle_sidebar)

        for w in (btn_iso, btn_top, btn_side, btn_focus, self.chk_grid, self.chk_trails, self.chk_labels):
            cam_bar_1.addWidget(w)
        cam_bar_1.addStretch()

        cam_bar_2.addWidget(QtWidgets.QLabel("Опрос:"))
        cam_bar_2.addWidget(self.combo_poll)
        cam_bar_2.addStretch()
        cam_bar_2.addWidget(self.btn_detach)
        cam_bar_2.addWidget(self.btn_toggle_sidebar)

        left_layout.addLayout(cam_bar_1)
        left_layout.addLayout(cam_bar_2)
        left_layout.addWidget(self.view3d, 1)
        root_layout.addWidget(left_widget, 1)

        # Right sidebar inside QScrollArea so it scales cleanly on any MacBook/laptop screen
        self.sidebar = QtWidgets.QScrollArea()
        self.sidebar.setWidgetResizable(True)
        self.sidebar.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.sidebar.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.sidebar.setMinimumWidth(265)
        self.sidebar.setMaximumWidth(335)
        self.sidebar.setSizePolicy(QtWidgets.QSizePolicy.Preferred, QtWidgets.QSizePolicy.Ignored)

        sidebar_inner = QtWidgets.QWidget()
        side_layout = QtWidgets.QVBoxLayout(sidebar_inner)
        side_layout.setContentsMargins(2, 0, 4, 0)
        side_layout.setSpacing(6)
        self.sidebar.setWidget(sidebar_inner)

        # --- Demo simulation box ---
        demo_group = QtWidgets.QGroupBox("Демо-полёт (3D симуляция)")
        demo_layout = QtWidgets.QGridLayout(demo_group)
        demo_layout.setSpacing(4)

        self.btn_demo = QtWidgets.QPushButton("▶ Запустить демо")
        self.btn_demo.setCheckable(True)
        self.btn_demo.toggled.connect(self._on_demo_toggled)

        self.combo_pattern = QtWidgets.QComboBox()
        self.combo_pattern.addItems(DemoSwarmController.PATTERNS)
        self.combo_pattern.currentTextChanged.connect(self._on_demo_params_changed)

        self.spin_demo_count = QtWidgets.QSpinBox()
        self.spin_demo_count.setRange(1, 8)
        self.spin_demo_count.setValue(3)
        self.spin_demo_count.setSuffix(" др.")
        self.spin_demo_count.valueChanged.connect(self._on_demo_params_changed)

        self.spin_demo_speed = QtWidgets.QDoubleSpinBox()
        self.spin_demo_speed.setRange(0.2, 3.0)
        self.spin_demo_speed.setSingleStep(0.2)
        self.spin_demo_speed.setValue(1.0)
        self.spin_demo_speed.setSuffix("x")
        self.spin_demo_speed.valueChanged.connect(self._on_demo_params_changed)

        demo_layout.addWidget(self.btn_demo, 0, 0, 1, 2)
        demo_layout.addWidget(QtWidgets.QLabel("Сценарий:"), 1, 0)
        demo_layout.addWidget(self.combo_pattern, 1, 1)
        demo_layout.addWidget(QtWidgets.QLabel("Дронов / Скорость:"), 2, 0)
        h_demo = QtWidgets.QHBoxLayout()
        h_demo.addWidget(self.spin_demo_count)
        h_demo.addWidget(self.spin_demo_speed)
        demo_layout.addLayout(h_demo, 2, 1)
        side_layout.addWidget(demo_group)

        # --- CSV Animation & LED Color Sync box ---
        anim_group = QtWidgets.QGroupBox("Анимация шоу и LED-подсветка (CSV)")
        anim_layout = QtWidgets.QGridLayout(anim_group)
        anim_layout.setSpacing(4)

        btn_load_csv_dir = QtWidgets.QPushButton("Папка CSV...")
        btn_load_csv_dir.setToolTip("Загрузить папку с <copter_id>.csv для подсветки дронов и 3D предпросмотра")
        btn_load_csv_dir.clicked.connect(self.load_animations_dir_dialog)

        btn_load_csv_one = QtWidgets.QPushButton("Файл .csv...")
        btn_load_csv_one.clicked.connect(self.load_animation_file_dialog)

        self.btn_csv_preview = QtWidgets.QPushButton("▶ Предпросмотр CSV")
        self.btn_csv_preview.setCheckable(True)
        self.btn_csv_preview.toggled.connect(self._on_csv_preview_toggled)

        self.lbl_csv_status = QtWidgets.QLabel("Загружено: 0 анимаций")
        self.lbl_csv_status.setStyleSheet("color: #94a3b8;")

        anim_layout.addWidget(btn_load_csv_dir, 0, 0)
        anim_layout.addWidget(btn_load_csv_one, 0, 1)
        anim_layout.addWidget(self.btn_csv_preview, 1, 0, 1, 2)
        anim_layout.addWidget(self.lbl_csv_status, 2, 0, 1, 2)
        side_layout.addWidget(anim_group)

        # --- Marker Map box ---
        map_group = QtWidgets.QGroupBox("Карта меток (ArUco / Точки)")
        map_layout = QtWidgets.QVBoxLayout(map_group)
        map_layout.setSpacing(5)

        file_row = QtWidgets.QHBoxLayout()
        btn_load = QtWidgets.QPushButton("Загрузить .txt")
        btn_load.clicked.connect(self.load_map_dialog)
        btn_save = QtWidgets.QPushButton("Сохранить .txt")
        btn_save.clicked.connect(self.save_map_dialog)
        btn_grid = QtWidgets.QPushButton("Сетка...")
        btn_grid.clicked.connect(self.generate_grid_dialog)
        file_row.addWidget(btn_load)
        file_row.addWidget(btn_save)
        file_row.addWidget(btn_grid)
        map_layout.addLayout(file_row)

        dict_row = QtWidgets.QHBoxLayout()
        dict_row.addWidget(QtWidgets.QLabel("Словарь:"))
        self.combo_dict = QtWidgets.QComboBox()
        self.combo_dict.addItems(DICTIONARY_NAMES)
        self.combo_dict.currentTextChanged.connect(
            lambda name: (setattr(self.view3d, "aruco_dictionary", name), self.view3d.update())
        )
        dict_row.addWidget(self.combo_dict, 1)
        map_layout.addLayout(dict_row)

        action_row = QtWidgets.QHBoxLayout()
        self.btn_place_mode = QtWidgets.QPushButton("✚ Клик по 3D-полу")
        self.btn_place_mode.setCheckable(True)
        self.btn_place_mode.toggled.connect(self._toggle_place_mode)
        btn_send_map = QtWidgets.QPushButton("Отправить дронам")
        btn_send_map.setToolTip("Отправить текущую карту меток выбранным в таблице дронам")
        btn_send_map.clicked.connect(self._emit_send_map)
        action_row.addWidget(self.btn_place_mode)
        action_row.addWidget(btn_send_map)
        map_layout.addLayout(action_row)

        # Quick add row
        add_grid = QtWidgets.QGridLayout()
        add_grid.setSpacing(3)
        self.in_id = QtWidgets.QSpinBox()
        self.in_id.setRange(0, 9999)
        self.in_id.setPrefix("ID:")
        self.in_len = QtWidgets.QDoubleSpinBox()
        self.in_len.setRange(0.05, 5.0)
        self.in_len.setSingleStep(0.05)
        self.in_len.setValue(0.33)
        self.in_len.setPrefix("L:")
        self.in_x = QtWidgets.QDoubleSpinBox()
        self.in_x.setRange(-100.0, 100.0)
        self.in_x.setSingleStep(0.5)
        self.in_x.setPrefix("X:")
        self.in_y = QtWidgets.QDoubleSpinBox()
        self.in_y.setRange(-100.0, 100.0)
        self.in_y.setSingleStep(0.5)
        self.in_y.setPrefix("Y:")
        self.in_z = QtWidgets.QDoubleSpinBox()
        self.in_z.setRange(-20.0, 50.0)
        self.in_z.setSingleStep(0.2)
        self.in_z.setPrefix("Z:")
        self.in_yaw = QtWidgets.QDoubleSpinBox()
        self.in_yaw.setRange(-180.0, 180.0)
        self.in_yaw.setSingleStep(15.0)
        self.in_yaw.setSuffix("°")

        btn_add_marker = QtWidgets.QPushButton("+ Добавить")
        btn_add_marker.clicked.connect(self._add_marker_from_inputs)

        add_grid.addWidget(self.in_id, 0, 0)
        add_grid.addWidget(self.in_len, 0, 1)
        add_grid.addWidget(self.in_yaw, 0, 2)
        add_grid.addWidget(self.in_x, 1, 0)
        add_grid.addWidget(self.in_y, 1, 1)
        add_grid.addWidget(self.in_z, 1, 2)
        add_grid.addWidget(btn_add_marker, 2, 0, 1, 3)
        map_layout.addLayout(add_grid)

        # Marker list table
        self.marker_table = QtWidgets.QTableWidget(0, 6)
        self.marker_table.setMinimumHeight(110)
        self.marker_table.setHorizontalHeaderLabels(["ID", "X", "Y", "Z", "L", "Yaw°"])
        self.marker_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.marker_table.verticalHeader().setVisible(False)
        self.marker_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.marker_table.itemChanged.connect(self._on_table_item_edited)
        map_layout.addWidget(self.marker_table, 1)

        del_row = QtWidgets.QHBoxLayout()
        btn_del_marker = QtWidgets.QPushButton("Удалить выбранную")
        btn_del_marker.clicked.connect(self._delete_selected_marker)
        btn_clear_map = QtWidgets.QPushButton("Очистить")
        btn_clear_map.clicked.connect(lambda: self._set_markers([]))
        del_row.addWidget(btn_del_marker)
        del_row.addWidget(btn_clear_map)
        map_layout.addLayout(del_row)

        side_layout.addWidget(map_group, 1)
        root_layout.addWidget(self.sidebar)

    def set_detached_state(self, detached: bool):
        self._is_detached = detached
        if detached:
            self.btn_detach.setText("📌 Вернуть в окно сервера")
            self.btn_detach.setToolTip("Вернуть 3D визуализацию обратно во вкладку главного окна")
        else:
            self.btn_detach.setText("🗗 В отдельное окно")
            self.btn_detach.setToolTip("Вынести 3D визуализацию в отдельное красивое окно (удобно для второго монитора)")

    def _on_poll_combo_changed(self, idx: int):
        hz = self.combo_poll.itemData(idx)
        if hz is not None:
            self.pollRateChanged.emit(int(hz))

    def _on_csv_preview_toggled(self, checked: bool):
        if checked and not self.view3d.animation_manager.animations:
            self.btn_csv_preview.setChecked(False)
            QtWidgets.QMessageBox.information(
                self, "Нет анимаций", "Сначала загрузите CSV-файлы анимации (папкой или файлом) либо отправьте их дронам."
            )
            return
        self.btn_csv_preview.setText("⏹ Стоп CSV" if checked else "▶ Предпросмотр CSV")
        self.view3d.set_csv_preview_active(checked)
        if checked:
            self.view3d.auto_focus()

    def load_animation_for_copter(self, copter_id: str, filepath: str):
        try:
            count = self.view3d.animation_manager.load_for_copter(copter_id, filepath)
        except OSError:
            return
        if count > 0:
            self._update_csv_status()

    def start_live_animation(self, copter_ids: List[str], start_timestamp: float):
        self.view3d.animation_manager.start_live(copter_ids, start_timestamp)

    def pause_live_animation(self, copter_ids: List[str]):
        self.view3d.animation_manager.pause_live(copter_ids, time.time())

    def resume_live_animation(self, copter_ids: List[str], resume_timestamp: float):
        self.view3d.animation_manager.resume_live(copter_ids, resume_timestamp)

    def stop_live_animation(self, copter_ids: Optional[List[str]] = None):
        self.view3d.animation_manager.stop_live(copter_ids)

    def _update_csv_status(self):
        n = len(self.view3d.animation_manager.animations)
        dur = self.view3d.animation_manager.max_duration()
        self.lbl_csv_status.setText(f"Загружено: {n} аним. ({dur:.1f} с)" if n else "Загружено: 0 анимаций")

    def load_animations_dir_dialog(self):
        path = QtWidgets.QFileDialog.getExistingDirectory(self, "Выберите папку с CSV-анимациями")
        if not path:
            return
        count = self.view3d.animation_manager.load_directory(path)
        self._update_csv_status()
        if count == 0:
            QtWidgets.QMessageBox.warning(self, "Анимации не найдены", "В выбранной папке не найдено подходящих .csv файлов.")

    def load_animation_file_dialog(self):
        path = QtWidgets.QFileDialog.getOpenFileName(
            self, "Выберите CSV-файл анимации", filter="Animation files (*.csv *.txt);;All files (*.*)"
        )[0]
        if not path:
            return
        cid = os.path.splitext(os.path.basename(path))[0]
        self.load_animation_for_copter(cid, path)

    def _toggle_sidebar(self, collapsed: bool):
        self.sidebar.setVisible(not collapsed)
        self.btn_toggle_sidebar.setText("Показать панель ◂" if collapsed else "Скрыть панель ▸")

    def _on_demo_toggled(self, checked: bool):
        self.btn_demo.setText("⏹ Стоп демо" if checked else "▶ Запустить демо")
        self._on_demo_params_changed()
        self.view3d.set_demo_active(checked)

    def _on_demo_params_changed(self, *_):
        self.view3d.demo_controller.pattern = self.combo_pattern.currentText()
        self.view3d.demo_controller.num_drones = self.spin_demo_count.value()
        self.view3d.demo_controller.speed = self.spin_demo_speed.value()

    def _toggle_place_mode(self, active: bool):
        self.view3d.place_marker_mode = active
        self.view3d.update()

    def _on_marker_placed_by_click(self, x: float, y: float):
        next_id = self._next_free_id()
        marker = MarkerItem(
            marker_id=next_id,
            length=self.in_len.value(),
            x=x,
            y=y,
            z=self.in_z.value(),
            yaw=math.radians(self.in_yaw.value()),
        )
        markers = list(self.view3d.markers)
        markers.append(marker)
        self._set_markers(markers)
        self.in_id.setValue(self._next_free_id())

    def _next_free_id(self) -> int:
        used = {m.marker_id for m in self.view3d.markers}
        idx = 0
        while idx in used:
            idx += 1
        return idx

    def _add_marker_from_inputs(self):
        marker = MarkerItem(
            marker_id=self.in_id.value(),
            length=self.in_len.value(),
            x=self.in_x.value(),
            y=self.in_y.value(),
            z=self.in_z.value(),
            yaw=math.radians(self.in_yaw.value()),
        )
        markers = list(self.view3d.markers)
        markers.append(marker)
        self._set_markers(markers)
        self.in_id.setValue(self._next_free_id())

    def _delete_selected_marker(self):
        rows = sorted({idx.row() for idx in self.marker_table.selectedIndexes()}, reverse=True)
        if not rows:
            return
        markers = list(self.view3d.markers)
        for r in rows:
            if 0 <= r < len(markers):
                markers.pop(r)
        self._set_markers(markers)

    def _set_markers(self, markers: List[MarkerItem]):
        self.view3d.set_markers(markers)
        self._refresh_marker_table(markers)
        self.in_id.setValue(self._next_free_id())

    def _refresh_marker_table(self, markers: List[MarkerItem]):
        self._updating_table = True
        try:
            self.marker_table.setRowCount(len(markers))
            for r, m in enumerate(markers):
                vals = (
                    str(m.marker_id),
                    f"{m.x:.2f}",
                    f"{m.y:.2f}",
                    f"{m.z:.2f}",
                    f"{m.length:.2f}",
                    f"{math.degrees(m.yaw):.1f}",
                )
                for c, val in enumerate(vals):
                    item = QtWidgets.QTableWidgetItem(val)
                    item.setTextAlignment(Qt.AlignCenter)
                    self.marker_table.setItem(r, c, item)
        finally:
            self._updating_table = False

    def _on_table_item_edited(self, item: QtWidgets.QTableWidgetItem):
        if self._updating_table:
            return
        r = item.row()
        c = item.column()
        markers = list(self.view3d.markers)
        if not (0 <= r < len(markers)):
            return
        m = markers[r]
        try:
            val = float(item.text().replace(',', '.'))
        except ValueError:
            self._refresh_marker_table(markers)
            return
        if c == 0:
            m.marker_id = int(val)
        elif c == 1:
            m.x = val
        elif c == 2:
            m.y = val
        elif c == 3:
            m.z = val
        elif c == 4:
            m.length = max(0.05, val)
        elif c == 5:
            m.yaw = math.radians(val)
        self.view3d.set_markers(markers)

    def load_map_dialog(self):
        path = QtWidgets.QFileDialog.getOpenFileName(
            self, "Выберите файл карты меток", filter="Aruco map (*.txt);;All files (*.*)"
        )[0]
        if not path:
            return
        try:
            with open(path, 'r', encoding='utf-8') as f:
                text = f.read()
        except OSError as err:
            QtWidgets.QMessageBox.warning(self, "Ошибка чтения карты", str(err))
            return

        markers = parse_aruco_map_text(text)
        if not markers:
            QtWidgets.QMessageBox.warning(
                self, "Пустая карта", "Не удалось найти метки в формате: id length x y z [yaw pitch roll]"
            )
            return
        self._set_markers(markers)
        self.view3d.auto_focus()

    def save_map_dialog(self):
        path = QtWidgets.QFileDialog.getSaveFileName(
            self, "Сохранить карту меток", directory="animation_map.txt", filter="Aruco map (*.txt);;All files (*.*)"
        )[0]
        if not path:
            return
        try:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(format_aruco_map_text(self.view3d.markers))
        except OSError as err:
            QtWidgets.QMessageBox.warning(self, "Ошибка сохранения карты", str(err))

    def generate_grid_dialog(self):
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("Генератор сетки меток")
        form = QtWidgets.QFormLayout(dlg)

        rows_sp = QtWidgets.QSpinBox()
        rows_sp.setRange(1, 20)
        rows_sp.setValue(3)
        cols_sp = QtWidgets.QSpinBox()
        cols_sp.setRange(1, 20)
        cols_sp.setValue(3)
        step_sp = QtWidgets.QDoubleSpinBox()
        step_sp.setRange(0.3, 10.0)
        step_sp.setValue(1.0)
        step_sp.setSuffix(" м")
        size_sp = QtWidgets.QDoubleSpinBox()
        size_sp.setRange(0.05, 2.0)
        size_sp.setValue(0.33)
        size_sp.setSuffix(" м")
        start_id_sp = QtWidgets.QSpinBox()
        start_id_sp.setRange(0, 9000)
        start_id_sp.setValue(0)

        form.addRow("Строк (Y):", rows_sp)
        form.addRow("Столбцов (X):", cols_sp)
        form.addRow("Шаг сетки:", step_sp)
        form.addRow("Размер метки:", size_sp)
        form.addRow("Начальный ID:", start_id_sp)

        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        buttons.accepted.connect(dlg.accept)
        buttons.rejected.connect(dlg.reject)
        form.addRow(buttons)

        if dlg.exec_() == QtWidgets.QDialog.Accepted:
            r, c, step = rows_sp.value(), cols_sp.value(), step_sp.value()
            ox = -0.5 * (c - 1) * step
            oy = -0.5 * (r - 1) * step
            markers = generate_marker_grid(
                rows=r,
                cols=c,
                spacing=step,
                marker_size=size_sp.value(),
                origin_x=ox,
                origin_y=oy,
                start_id=start_id_sp.value(),
            )
            self._set_markers(markers)
            self.view3d.auto_focus()

    def _emit_send_map(self):
        if not self.view3d.markers:
            QtWidgets.QMessageBox.information(self, "Карта пуста", "Сначала добавьте или загрузите метки.")
            return
        self.sendMapRequested.emit(format_aruco_map_text(self.view3d.markers))

    def sync_from_table_model(self, model, record_packet: bool = False):
        """Extracts drone positions, LED colors & telemetry from CopterDataModel."""
        snapshots = []
        for idx, copter in enumerate(model.data_contents):
            client = getattr(copter, "client", None)
            key = str(id(client)) if client is not None else f"row_{idx}_{copter.copter_id}"
            connected = bool(client.connected) if client is not None else False
            checked = copter.states.checked == Qt.Checked
            all_checks = bool(copter.states.all_checks)

            bat_pct = None
            if isinstance(copter.battery, (list, tuple)) and len(copter.battery) >= 2:
                try:
                    bat_val = float(copter.battery[1])
                    if not math.isnan(bat_val):
                        bat_pct = min(100.0, max(0.0, bat_val * 100.0))
                except (TypeError, ValueError):
                    pass

            pos_tuple = None
            raw_pos = copter.current_position
            if isinstance(raw_pos, (list, tuple)) and len(raw_pos) >= 4:
                try:
                    px, py, pz, pyaw = float(raw_pos[0]), float(raw_pos[1]), float(raw_pos[2]), float(raw_pos[3])
                    if not any(math.isnan(v) for v in (px, py, pz, pyaw)):
                        pos_tuple = (px, py, pz, pyaw)
                except (TypeError, ValueError):
                    pass

            led_color = parse_led_color_value(getattr(copter, "led_color", None))

            snapshots.append({
                "key": key,
                "copter_id": copter.copter_id or f"drone-{idx}",
                "connected": connected,
                "checked": checked,
                "all_checks": all_checks,
                "fcu_status": copter.fcu_status,
                "mode": copter.mode,
                "battery_pct": bat_pct,
                "position": pos_tuple,
                "led_color": led_color,
            })

        self.view3d.sync_real_drones(snapshots, record_packet=record_packet)


DARK_3D_WINDOW_STYLE = """
QMainWindow, QWidget {
    background-color: #0b1020;
    color: #e2e8f0;
}
QGroupBox {
    border: 1px solid #24324d;
    border-radius: 6px;
    margin-top: 10px;
    padding: 8px 6px 6px 6px;
    font-weight: bold;
    color: #93c5fd;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
}
QPushButton {
    background-color: #17233b;
    color: #e2e8f0;
    border: 1px solid #2d3f63;
    border-radius: 5px;
    padding: 4px 9px;
}
QPushButton:hover {
    background-color: #213254;
    border-color: #38bdf8;
}
QPushButton:checked {
    background-color: #0369a1;
    border-color: #38bdf8;
    color: #ffffff;
}
QComboBox, QSpinBox, QDoubleSpinBox {
    background-color: #11192e;
    color: #f1f5f9;
    border: 1px solid #2d3f63;
    border-radius: 4px;
    padding: 2px 6px;
}
QTableWidget {
    background-color: #0f172a;
    alternate-background-color: #131d33;
    color: #e2e8f0;
    gridline-color: #24324d;
    border: 1px solid #24324d;
    border-radius: 4px;
}
QHeaderView::section {
    background-color: #17233b;
    color: #93c5fd;
    border: none;
    border-bottom: 1px solid #2d3f63;
    padding: 3px;
}
QCheckBox {
    color: #cbd5e1;
}
"""


class Detached3DWindow(QtWidgets.QMainWindow):
    """Sleek dark aerospace window for displaying 3D visualization on a second monitor."""

    reattachRequested = pyqtSignal()

    def __init__(self, panel: Drone3DPanel, icon: Optional[QtGui.QIcon] = None, parent=None):
        super().__init__(parent)
        self.panel = panel
        self.setWindowTitle("Technic Drone Show — 3D Визуализация")
        if icon is not None:
            self.setWindowIcon(icon)
        screen = QtGui.QGuiApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            w = min(1280, max(640, int(avail.width() * 0.88)))
            h = min(800, max(480, int(avail.height() * 0.88)))
            self.resize(w, h)
            self.move(avail.x() + (avail.width() - w) // 2, avail.y() + (avail.height() - h) // 2)
        else:
            self.resize(1100, 720)
        self.setStyleSheet(DARK_3D_WINDOW_STYLE)

        toolbar = self.addToolBar("3D Вид")
        toolbar.setMovable(False)
        toolbar.setStyleSheet("QToolBar { background: #0f172a; border-bottom: 1px solid #24324d; spacing: 6px; padding: 3px; }")

        act_dock = QtWidgets.QAction("📌 Вернуть в главное окно", self)
        act_dock.triggered.connect(self.reattachRequested.emit)
        toolbar.addAction(act_dock)

        act_fs = QtWidgets.QAction("⛶ Полный экран (F11)", self)
        act_fs.setShortcut(Qt.Key_F11)
        act_fs.triggered.connect(self.toggle_fullscreen)
        toolbar.addAction(act_fs)

    def attach_panel(self):
        self.panel.setParent(self)
        self.setCentralWidget(self.panel)
        self.panel.set_detached_state(True)
        self.panel.show()

    def toggle_fullscreen(self):
        if self.isFullScreen():
            self.showNormal()
        else:
            self.showFullScreen()

    def closeEvent(self, event: QtGui.QCloseEvent):
        self.reattachRequested.emit()
        event.accept()
