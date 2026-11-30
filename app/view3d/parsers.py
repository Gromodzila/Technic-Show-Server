"""Parsers and serializers for ArUco marker maps (.txt) and drone animations (.csv)."""

import os
import re
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from PyQt5 import QtGui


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
            t = vals[0] * dt_default if float(vals[0]).is_integer() and (not frames or vals[0] >= len(frames)) else vals[0]
            x, y, z, yaw, r_val, g_val, b_val = vals[1:8]
        elif len(vals) == 7:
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
