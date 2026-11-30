"""Control panel, marker map editor, CSV animation loader, and detachable 3D window."""

import os
import math
import time
from typing import List, Optional

from PyQt5 import QtGui, QtWidgets
from PyQt5.QtCore import Qt, pyqtSignal

from app.view3d.aruco_dicts import DICTIONARY_NAMES
from app.view3d.parsers import (
    MarkerItem,
    format_aruco_map_text,
    generate_marker_grid,
    parse_aruco_map_text,
    parse_led_color_value,
)
from app.view3d.scene_widget import DemoSwarmController, DroneMap3DWidget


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
        self._set_markers(generate_marker_grid(3, 3, spacing=1.2, marker_size=0.33, origin_x=-1.2, origin_y=-1.2))
        self.view3d.auto_focus()

    def _init_ui(self):
        root_layout = QtWidgets.QHBoxLayout(self)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(6)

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
