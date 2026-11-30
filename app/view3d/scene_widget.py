"""3D viewport widget, drone visual interpolation state, and demo flight controller."""

import math
import time
import collections
from typing import Dict, List, Optional, Tuple

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt, pyqtSignal

from app.view3d.aruco_dicts import DICTIONARY_NAMES, get_marker_bits
from app.view3d.math3d import Camera3D, catmull_rom, euler_zyx_matrix, lerp_angle, rotate_point
from app.view3d.parsers import AnimationShowManager, MarkerItem, generate_marker_grid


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
        smooth = 1.0 - math.exp(-18.0 * dt)
        old_x, old_y, old_z = self.pos
        self.pos[0] += (self.target_pos[0] - old_x) * smooth
        self.pos[1] += (self.target_pos[1] - old_y) * smooth
        self.pos[2] += (self.target_pos[2] - old_z) * smooth
        self.yaw = lerp_angle(self.yaw, self.target_yaw, min(1.0, 1.0 - math.exp(-22.0 * dt)))

        inst_vx = (self.pos[0] - old_x) / dt
        inst_vy = (self.pos[1] - old_y) / dt
        inst_vz = (self.pos[2] - old_z) / dt
        v_smooth = 1.0 - math.exp(-10.0 * dt)
        self.vel[0] += (inst_vx - self.vel[0]) * v_smooth
        self.vel[1] += (inst_vy - self.vel[1]) * v_smooth
        self.vel[2] += (inst_vz - self.vel[2]) * v_smooth

        cy, sy = math.cos(-self.yaw), math.sin(-self.yaw)
        body_vx = self.vel[0] * cy - self.vel[1] * sy
        body_vy = self.vel[0] * sy + self.vel[1] * cy

        max_tilt = math.radians(22.0)
        desired_pitch = max(-max_tilt, min(max_tilt, body_vx * 0.16))
        desired_roll = max(-max_tilt, min(max_tilt, -body_vy * 0.16))
        t_smooth = 1.0 - math.exp(-12.0 * dt)
        self.pitch_tilt += (desired_pitch - self.pitch_tilt) * t_smooth
        self.roll_tilt += (desired_roll - self.roll_tilt) * t_smooth

        is_flying = self.is_demo or self.fcu_status == "ACTIVE" or self.pos[2] > 0.12
        spin_rate = 38.0 if is_flying else (8.0 if self.connected else 0.0)
        self.rotor_phase = (self.rotor_phase + spin_rate * dt) % (2.0 * math.pi)

        if self._last_trail_pos is None:
            self._last_trail_pos = tuple(self.pos)
        else:
            dx = self.pos[0] - self._last_trail_pos[0]
            dy = self.pos[1] - self._last_trail_pos[1]
            dz = self.pos[2] - self._last_trail_pos[2]
            if dx * dx + dy * dy + dz * dz >= 0.0025:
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

        if markers:
            cx = sum(m.x for m in markers) / len(markers)
            cy = sum(m.y for m in markers) / len(markers)
            cz = sum(m.z for m in markers) / len(markers)
            rx = max(1.2, 0.5 * (max(m.x for m in markers) - min(m.x for m in markers)) + 0.6)
            ry = max(1.2, 0.5 * (max(m.y for m in markers) - min(m.y for m in markers)) + 0.6)
        else:
            cx, cy, cz, rx, ry = 0.0, 0.0, 0.0, 2.0, 2.0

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
                x, y, z, yaw = self._sample_spline(route_pts, self.sim_time * 0.14 + phase_offset)
                z += 0.22 * (i - (n - 1) * 0.5) + 0.08 * math.sin(self.sim_time * 2.1 + i * 1.4)
            elif self.pattern == self.PATTERNS[1]:
                ang = self.sim_time * 0.75 + phase_offset * 2.0 * math.pi
                breath = 0.72 + 0.28 * math.sin(self.sim_time * 0.65)
                x = cx + rx * breath * math.cos(ang)
                y = cy + ry * breath * math.sin(ang)
                z = cz + 1.35 + 0.45 * math.sin(self.sim_time * 1.2 + phase_offset * 2.0 * math.pi)
                yaw = ang + math.pi * 0.5
            else:
                t = self.sim_time * 0.65 + phase_offset * 2.0 * math.pi
                x = cx + rx * math.sin(t)
                y = cy + ry * 0.75 * math.sin(2.0 * t)
                z = cz + 1.45 + 0.35 * math.cos(t * 2.0 + i)
                vx = rx * math.cos(t)
                vy = ry * 1.5 * math.cos(2.0 * t)
                yaw = math.atan2(vy, vx)

            z = max(0.05, z * takeoff_ease)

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
        x, y, z = catmull_rom(p0, p1, p2, p3, t)
        t_next = t + 0.03
        if t_next <= 1.0:
            nx, ny, _ = catmull_rom(p0, p1, p2, p3, t_next)
        else:
            np0, np1, np2, np3 = p1, p2, p3, pts[(idx + 3) % count]
            nx, ny, _ = catmull_rom(np0, np1, np2, np3, t_next - 1.0)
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
        self._timer.start(16)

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

    def mousePressEvent(self, event: QtGui.QMouseEvent):
        self._last_mouse_pos = event.pos()
        if event.button() == Qt.LeftButton and self.place_marker_mode:
            hit = self.camera.raycast_ground(event.x(), event.y(), self.width(), self.height(), 0.0)
            if hit is not None:
                self.markerPlaced.emit(round(hit[0], 2), round(hit[1], 2))
                return

        if event.button() == Qt.LeftButton:
            for key, rect in reversed(self._drone_screen_boxes):
                if rect.contains(event.pos()):
                    self.selected_drone_key = key
                    self.droneClicked.emit(key)
                    self.update()
                    break
            self._drag_mode = "pan" if (event.modifiers() & Qt.ShiftModifier) else "orbit"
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

        drones = [d for d in self._active_drones() if d.has_valid_pos]
        ordered = sorted(
            self.markers,
            key=lambda m: self.camera.world_to_cam(m.x, m.y, m.z, basis)[2],
            reverse=True,
        )

        for marker in ordered:
            mat = euler_zyx_matrix(marker.yaw, marker.pitch, marker.roll)
            half = marker.length * 0.5
            local_corners = (
                (-half, half, 0.0),
                (half, half, 0.0),
                (half, -half, 0.0),
                (-half, -half, 0.0),
            )
            screen_poly = QtGui.QPolygonF()
            visible = True
            for lx, ly, lz in local_corners:
                rx, ry, rz = rotate_point(mat, lx, ly, lz)
                wx, wy, wz = marker.x + rx, marker.y + ry, marker.z + rz
                proj = self.camera.project(wx, wy, wz, w, h, basis)
                if proj is None:
                    visible = False
                    break
                screen_poly.append(QtCore.QPointF(proj[0], proj[1]))
            if not visible:
                continue

            near_drone = any(
                ((d.pos[0] - marker.x) ** 2 + (d.pos[1] - marker.y) ** 2) <= max(0.35, marker.length * 1.6) ** 2
                for d in drones
            )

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
            p = catmull_rom(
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

        mat = euler_zyx_matrix(drone.yaw, drone.pitch_tilt, drone.roll_tilt)
        arm_len = 0.22
        motor_offsets = (
            (arm_len * 0.707, arm_len * 0.707, 0.02),
            (arm_len * 0.707, -arm_len * 0.707, 0.02),
            (-arm_len * 0.707, -arm_len * 0.707, 0.02),
            (-arm_len * 0.707, arm_len * 0.707, 0.02),
        )

        def to_world(lx: float, ly: float, lz: float) -> Tuple[float, float, float]:
            rx, ry, rz = rotate_point(mat, lx, ly, lz)
            return dx + rx, dy + ry, dz + rz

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

        if drone.checked or self.selected_drone_key == drone.key:
            painter.setPen(QtGui.QPen(QtGui.QColor(250, 204, 21, 220), 1.8))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(QtCore.QPointF(center_proj[0], center_proj[1]), glow_r * 0.72, glow_r * 0.72)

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

        prop_r = 0.115
        for idx, mw, mp in motor_projs:
            if not mp:
                continue
            spin_dir = 1.0 if idx % 2 == 0 else -1.0
            ang = drone.rotor_phase * spin_dir + idx * 0.8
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

            bx = prop_r * math.cos(ang)
            by = prop_r * math.sin(ang)
            b1 = to_world(motor_offsets[idx][0] - bx, motor_offsets[idx][1] - by, motor_offsets[idx][2] + 0.018)
            b2 = to_world(motor_offsets[idx][0] + bx, motor_offsets[idx][1] + by, motor_offsets[idx][2] + 0.018)
            bseg = self.camera.project_segment(b1, b2, w, h, basis)
            if bseg:
                painter.setPen(QtGui.QPen(QtGui.QColor(241, 245, 249, 220), 1.8, Qt.SolidLine, Qt.RoundCap))
                painter.drawLine(QtCore.QPointF(bseg[0], bseg[1]), QtCore.QPointF(bseg[2], bseg[3]))

        nose_w = to_world(0.20, 0.0, 0.015)
        nseg = self.camera.project_segment((dx, dy, dz), nose_w, w, h, basis)
        if nseg:
            painter.setPen(QtGui.QPen(drone.led_color, 2.6, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QtCore.QPointF(nseg[0], nseg[1]), QtCore.QPointF(nseg[2], nseg[3]))

        body_r = max(4.8, min(11.5, (26.0 if drone.has_animation_led else 22.0) / max(1.0, center_proj[2])))
        painter.setPen(QtGui.QPen(QtGui.QColor(15, 23, 42), 1.4))
        painter.setBrush(drone.led_color)
        painter.drawEllipse(QtCore.QPointF(center_proj[0], center_proj[1]), body_r, body_r)
        if drone.has_animation_led and (drone.led_color.red() + drone.led_color.green() + drone.led_color.blue()) > 20:
            painter.setPen(Qt.NoPen)
            painter.setBrush(QtGui.QColor(255, 255, 255, 130))
            painter.drawEllipse(QtCore.QPointF(center_proj[0] - body_r * 0.25, center_proj[1] - body_r * 0.25), body_r * 0.35, body_r * 0.35)

        hit_r = max(18.0, glow_r * 0.8)
        self._drone_screen_boxes.append(
            (drone.key, QtCore.QRectF(center_proj[0] - hit_r, center_proj[1] - hit_r, hit_r * 2, hit_r * 2))
        )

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
