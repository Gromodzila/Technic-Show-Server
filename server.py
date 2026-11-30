import os
import re
import sys
import glob
import time
import logging
import asyncio
import platform
import itertools
import subprocess
from pathlib import Path, PurePosixPath

from functools import partial, wraps
from quamash import QEventLoop

# Import server routines
from modules.server_core import Server, Client, now

# Import modules from lib, that was added to PATH on the previous step
import messaging
import config as cfg
from lib import b_partial

# Import PyQt5 related functions
from PyQt5 import QtWidgets, QtMultimedia, QtCore, QtGui
from PyQt5.QtGui import QPixmap, QIcon
from PyQt5.QtCore import Qt, pyqtSlot, QUrl
from PyQt5.QtWidgets import QFileDialog, QMessageBox, QApplication, QInputDialog, QLineEdit, QStatusBar, \
    QSplashScreen, QProgressBar

# Import gui form
from modules.ui.server_gui import Ui_MainWindow

# Import gui logic
import modules.copter_table_models as table
from modules.copter_table import CopterTableWidget, HeaderEditDialog
#  from modules.visual_land_dialog import VisualLandDialog
from modules.config_editor_models import ConfigDialog
from modules.drone_view_3d import Drone3DPanel, Detached3DWindow

startup_cwd = os.getcwd()

def multi_glob(*patterns):
    return itertools.chain.from_iterable(glob.iglob(pattern) for pattern in patterns)

def restart():  # move to core
    window.server.stop()
    window.on_quit()
    QApplication.quit()

    args = sys.argv[:]
    logging.info('Restarting {}'.format(args))
    args.insert(0, sys.executable)
    if sys.platform == 'win32':
        args = ['"%s"' % arg for arg in args]
    os.chdir(startup_cwd)
    os.execv(sys.executable, args)


def update_server():
    subprocess.call("git fetch && git pull --rebase", shell=True)
    restart()


def confirmation_required(text="Are you sure?", label="Confirm operation?"):
    def inner(f):
        @wraps(f)
        def wrapper(*args, **kwargs):
            reply = QMessageBox.question(
                args[0], label,
                text,
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No
            )
            if reply == QMessageBox.Yes:
                logging.debug("Dialog accepted")
                return f(*args, **kwargs)

            logging.debug("Dialog declined")

        return wrapper

    return inner


class ExitMsgbox(logging.Handler):
    def emit(self, record):
        loop.call_soon_threadsafe(self._emit, record)  # TODO replace loop call

    def _emit(self, record):
        # window.close()
        QMessageBox.warning(None, "Critical error in {}: {}". format(record.name, record.threadName), record.msg)
        QApplication.quit()
        sys.exit(record.msg)


class ServerQt(Server):
    def load_config(self):
        super().load_config()
        table.ModelChecks.check_git = self.config.checks_check_git_version
        table.ModelChecks.check_current_pos = self.config.checks_check_current_position
        table.ModelChecks.battery_min = self.config.checks_battery_min
        table.ModelChecks.start_pos_delta_max = self.config.checks_start_pos_delta_max
        table.ModelChecks.time_delta_max = self.config.checks_time_delta_max


# noinspection PyCallByClass,PyArgumentList
class MainWindow(QtWidgets.QMainWindow):
    _client_first_connected_signal = QtCore.pyqtSignal(object)
    _client_connection_changed_signal = QtCore.pyqtSignal(object)
    _telemetry_received_signal = QtCore.pyqtSignal(object, dict)

    def __init__(self, server):
        super(MainWindow, self).__init__()

        self.server = server
        self.model = table.CopterDataModel()
        self._detached_3d_window = None
        self._reattaching_3d = False
        self._in_telemetry_batch = False
        self._last_poll_sent = {}

        self._client_first_connected_signal.connect(self._on_new_client_connected)
        self._client_connection_changed_signal.connect(self._on_client_connection_changed)
        self._telemetry_received_signal.connect(self._on_update_table_data)

        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        self.init_ui()

        self.init_model()

        self.register_callbacks()
        self.player = QtMultimedia.QMediaPlayer()

        self._telemetry_poll_timer = QtCore.QTimer(self)
        self._telemetry_poll_timer.timeout.connect(self._poll_telemetry)
        self.set_telemetry_poll_hz(20)

    def init_ui(self):
        # Relax SetMaximumSize constraints from designer .ui so macOS Cocoa doesn't clip/lock window bounds
        self.ui.horizontalLayout.setSizeConstraint(QtWidgets.QLayout.SetDefaultConstraint)
        self.ui.verticalLayout.setSizeConstraint(QtWidgets.QLayout.SetDefaultConstraint)
        self.ui.gridLayout.setContentsMargins(6, 6, 6, 6)

        self._wrap_controls_scrollarea()
        self.init_table()

        # Connecting
        self.ui.check_button.clicked.connect(self.selfcheck_selected)
        self.ui.start_button.clicked.connect(self.send_start_time_selected)
        self.ui.pause_button.clicked.connect(self.pause_resume_selected)

        self.ui.z_checkbox.clicked.connect(self.ui.z_spin.setEnabled)
        self.ui.z_spin.setEnabled(False)

        self.ui.land_all_button.clicked.connect(b_partial(Client.broadcast_message, "land"))
        self.ui.land_all_button.clicked.connect(lambda: self.drone_3d_panel.stop_live_animation())
        self.ui.land_selected_button.clicked.connect(b_partial(self.send_to_selected, "land"))
        self.ui.land_selected_button.clicked.connect(
            lambda: self.drone_3d_panel.stop_live_animation([c.copter_id for c in self.model.user_selected()])
        )
        self.ui.disarm_all_button.clicked.connect(b_partial(Client.broadcast_message, "disarm"))
        self.ui.disarm_all_button.clicked.connect(lambda: self.drone_3d_panel.stop_live_animation())
        self.ui.disarm_selected_button.clicked.connect(b_partial(self.send_to_selected, "disarm"))
        self.ui.disarm_selected_button.clicked.connect(
            lambda: self.drone_3d_panel.stop_live_animation([c.copter_id for c in self.model.user_selected()])
        )
        self.ui.emergency_land_button.clicked.connect(b_partial(self.send_to_selected, "emergency_land"))
        self.ui.emergency_land_button.clicked.connect(
            lambda: self.drone_3d_panel.stop_live_animation([c.copter_id for c in self.model.user_selected()])
        )
        self.ui.leds_button.clicked.connect(b_partial(self.send_to_selected, "led_test"))
        self.ui.takeoff_button.clicked.connect(self.takeoff_selected)
        self.ui.flip_button.clicked.connect(self.flip_selected)
        self.ui.reboot_fcu.clicked.connect(b_partial(self.send_to_selected, "reboot_fcu"))
        self.ui.calibrate_gyro.clicked.connect(self.calibrate_gyro_selected)
        self.ui.calibrate_level.clicked.connect(self.calibrate_level_selected)

        self.ui.action_select_music_file.triggered.connect(self.select_music_file)
        self.ui.action_play_music.triggered.connect(self.play_music)
        self.ui.action_stop_music.triggered.connect(self.stop_music)

        self.ui.action_edit_any_config.triggered.connect(ConfigDialog.call_standalone_dialog)
        self.ui.action_edit_server_config.triggered.connect(self.edit_server_config)

        self.ui.action_restart_server.triggered.connect(restart)
        self.ui.action_update_server_git.triggered.connect(update_server)

        self.ui.action_select_all.triggered.connect(partial(self.ui.copter_table.select_all, Qt.Checked))
        self.ui.action_deselect_all.triggered.connect(partial(self.ui.copter_table.select_all, Qt.Unchecked))
        self.ui.action_toggle_select.triggered.connect(self.ui.copter_table.toggle_select)
        self.ui.action_remove_row.triggered.connect(self.remove_selected)
        self.ui.action_configure_columns.triggered.connect(self.configure_columns)

        self.ui.action_send_animations.triggered.connect(self.send_animations)
        self.ui.action_send_calibrations.triggered.connect(self.send_calibrations)
        self.ui.action_send_animation.triggered.connect(self.send_animation)
        self.ui.action_send_configurations.triggered.connect(self.send_config)
        self.ui.action_send_aruco_map.triggered.connect(self.send_aruco)
        self.ui.action_send_launch_file.triggered.connect(self.send_launch)
        self.ui.action_send_fcu_parameters.triggered.connect(self.send_fcu_parameters)
        self.ui.action_send_any_file.triggered.connect(self.send_any_file)
        self.ui.action_send_any_command.triggered.connect(self.send_any_command)

        self.ui.action_retrive_any_file.triggered.connect(b_partial(self.request_any_file, client_path=None))

        self.ui.action_restart_clever.triggered.connect(
            b_partial(self.send_to_selected, "service_restart", command_kwargs={"name": "technic"}))
        self.ui.action_restart_clever_show.triggered.connect(self.restart_clever_show)
        self.ui.action_restart_chrony.triggered.connect(self.restart_chrony)
        self.ui.action_reboot_all.triggered.connect(b_partial(self.send_to_selected, "reboot_all"))

        self.ui.action_set_start_to_current_position.triggered.connect(b_partial(self.send_to_selected, "move_start"))
        self.ui.action_reset_start.triggered.connect(b_partial(self.send_to_selected, "reset_start"))
        self.ui.action_set_z_offset_to_ground.triggered.connect(b_partial(self.send_to_selected, "set_z_to_ground"))
        self.ui.action_reset_z_offset.triggered.connect(b_partial(self.send_to_selected, "reset_z_offset"))

        self.ui.action_update_client_repo.triggered.connect(b_partial(self.send_to_selected, "update_repo"))

    def _wrap_controls_scrollarea(self):
        """Wraps right-side control buttons in a QScrollArea so all buttons stay reachable on macOS."""
        v_item = self.ui.horizontalLayout.takeAt(1)
        if v_item is None or v_item.layout() is None:
            return
        controls_layout = v_item.layout()
        controls_layout.setSpacing(4)
        controls_layout.setContentsMargins(4, 2, 4, 2)

        controls_widget = QtWidgets.QWidget()
        controls_widget.setLayout(controls_layout)

        # Tighten macOS native Aqua margins on buttons & form layouts inside the control sidebar
        for form_idx in range(controls_layout.count()):
            sub = controls_layout.itemAt(form_idx).layout()
            if isinstance(sub, QtWidgets.QFormLayout):
                sub.setVerticalSpacing(4)
                sub.setHorizontalSpacing(4)
                sub.setContentsMargins(0, 0, 0, 0)
        for btn in controls_widget.findChildren(QtWidgets.QPushButton):
            btn.setAttribute(Qt.WA_LayoutUsesWidgetRect, True)
            btn.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(controls_widget)
        scroll.setSizePolicy(QtWidgets.QSizePolicy.Fixed, QtWidgets.QSizePolicy.Ignored)
        sidebar_w = max(175, min(220, controls_widget.sizeHint().width() + 20))
        scroll.setFixedWidth(sidebar_w)

        self.ui.controls_scroll = scroll
        self.ui.horizontalLayout.addWidget(scroll)

    def init_table(self):
        # Remove standard table widget
        self.ui.horizontalLayout.removeWidget(self.ui.tableView)
        self.ui.tableView.close()
        # Init our custom widget
        self.ui.copter_table = CopterTableWidget(self.model, self.server.config)
        self.ui.copter_table.setObjectName("copter_table")
        self.ui.copter_table.setSizeAdjustPolicy(QtWidgets.QAbstractScrollArea.AdjustIgnored)
        self.ui.copter_table.setMinimumSize(240, 120)

        # 3D visualization panel (can be shown in tab, split view, or detached to a 2nd monitor)
        self.drone_3d_panel = Drone3DPanel(self)
        self.drone_3d_panel.setMinimumSize(280, 180)
        self.drone_3d_panel.sendMapRequested.connect(self.send_3d_map_to_selected)
        self.drone_3d_panel.droneSelectedIn3D.connect(self._on_drone_selected_in_3d)
        self.drone_3d_panel.detachToggleRequested.connect(self.toggle_detach_3d)
        self.drone_3d_panel.pollRateChanged.connect(self.set_telemetry_poll_hz)

        self.view_splitter = QtWidgets.QSplitter(Qt.Vertical)
        self.view_splitter.addWidget(self.ui.copter_table)
        self.view_splitter.addWidget(self.drone_3d_panel)
        self.view_splitter.setStretchFactor(0, 2)
        self.view_splitter.setStretchFactor(1, 3)
        self.view_splitter.setSizes([250, 530])

        left_container = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left_container)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(4)

        tab_header = QtWidgets.QHBoxLayout()
        tab_header.setSpacing(6)
        self.view_tab_bar = QtWidgets.QTabBar()
        self.view_tab_bar.setExpanding(False)
        self.view_tab_bar.addTab("📋 Таблица дронов")
        self.view_tab_bar.addTab("⚡ Таблица + 3D")
        self.view_tab_bar.addTab("🛸 3D Визуализация")
        self.view_tab_bar.setCurrentIndex(1)
        self.view_tab_bar.currentChanged.connect(self._on_view_tab_changed)

        self.btn_detach_3d = QtWidgets.QPushButton("🗗 Вынести 3D в окно")
        self.btn_detach_3d.setToolTip("Открыть 3D визуализацию в отдельном красивом окне для второго монитора")
        self.btn_detach_3d.clicked.connect(self.toggle_detach_3d)

        tab_header.addWidget(self.view_tab_bar)
        tab_header.addStretch()
        tab_header.addWidget(self.btn_detach_3d)

        left_layout.addLayout(tab_header)
        left_layout.addWidget(self.view_splitter, 1)

        # Insert to layout at left (expanding)
        self.ui.horizontalLayout.insertWidget(0, left_container, 1)
        self.ui.copter_table.setFocus()

    def _on_view_tab_changed(self, index: int):
        if index == 0:
            self._set_view_mode("table")
        elif index == 2 and self._detached_3d_window is None:
            self._set_view_mode("3d")
        else:
            if self._detached_3d_window is not None:
                self._set_view_mode("table")
            else:
                self._set_view_mode("split")

    def _set_view_mode(self, mode: str):
        if mode == "table" or self._detached_3d_window is not None:
            self.ui.copter_table.show()
            if self._detached_3d_window is None:
                self.drone_3d_panel.hide()
        elif mode == "3d":
            self.ui.copter_table.hide()
            self.drone_3d_panel.show()
        else:
            self.ui.copter_table.show()
            self.drone_3d_panel.show()
            self.view_splitter.setSizes([250, 530])

    @pyqtSlot()
    def toggle_detach_3d(self):
        if self._detached_3d_window is None:
            win3d = Detached3DWindow(self.drone_3d_panel, icon=self.windowIcon(), parent=None)
            win3d.reattachRequested.connect(self._reattach_3d_panel)
            self._detached_3d_window = win3d
            win3d.attach_panel()
            win3d.show()
            win3d.raise_()
            win3d.activateWindow()
            self.view_tab_bar.setTabEnabled(1, False)
            self.view_tab_bar.setTabEnabled(2, False)
            self.view_tab_bar.setCurrentIndex(0)
            self.btn_detach_3d.setText("📌 Вернуть 3D во вкладку")
            self.ui.copter_table.show()
        else:
            self._reattach_3d_panel()

    @pyqtSlot()
    def _reattach_3d_panel(self):
        if self._detached_3d_window is None or self._reattaching_3d:
            return
        self._reattaching_3d = True
        try:
            win3d = self._detached_3d_window
            self._detached_3d_window = None
            self.drone_3d_panel.set_detached_state(False)
            self.view_splitter.addWidget(self.drone_3d_panel)
            self.view_tab_bar.setTabEnabled(1, True)
            self.view_tab_bar.setTabEnabled(2, True)
            self.view_tab_bar.setCurrentIndex(1)
            self.btn_detach_3d.setText("🗗 Вынести 3D в окно")
            self._set_view_mode("split")
            win3d.close()
        finally:
            self._reattaching_3d = False

    @pyqtSlot(int)
    def set_telemetry_poll_hz(self, hz: int):
        if hz <= 0:
            self._telemetry_poll_timer.stop()
        else:
            interval_ms = max(25, int(round(1000.0 / hz)))
            self._telemetry_poll_timer.start(interval_ms)

    @pyqtSlot()
    def _poll_telemetry(self):
        now_t = time.monotonic()
        for copter in self.model.data_contents:
            client = getattr(copter, "client", None)
            if client is None or not client.connected:
                continue
            last_t = self._last_poll_sent.get(client, 0.0)
            has_inflight = False
            with client._request_lock:
                stale_ids = []
                for req_id, req in client._request_queue.items():
                    if req.requested_value == "telemetry":
                        if now_t - last_t > 1.5:
                            stale_ids.append(req_id)
                        else:
                            has_inflight = True
                for req_id in stale_ids:
                    client._request_queue.pop(req_id, None)
            if has_inflight:
                continue
            self._last_poll_sent[client] = now_t
            client.get_response("telemetry", self.update_table_data)

    def init_model(self):
        # Connect model signals to UI
        self.model.selected_ready_signal.connect(self.ui.start_button.setEnabled)
        self.model.selected_takeoff_ready_signal.connect(self.ui.takeoff_button.setEnabled)
        self.model.selected_flip_ready_signal.connect(self.ui.flip_button.setEnabled)
        # Connect calibrating signal (testing)
        self.model.selected_calibrating_signal.connect(self.ui.check_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.pause_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.land_all_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.land_selected_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.disarm_selected_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.disarm_all_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.emergency_land_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.leds_button.setDisabled)
        self.model.selected_calibrating_signal.connect(self.ui.reboot_fcu.setDisabled)

        self.model.selected_calibration_ready_signal.connect(self.ui.calibrate_gyro.setEnabled)
        self.model.selected_calibration_ready_signal.connect(self.ui.calibrate_level.setEnabled)

        # Set most safety-important buttons disabled
        self.model.emit_signals()

        # Keep 3D visualization synchronized with table model changes
        self.model.dataChanged.connect(self.sync_3d_view)
        self.model.rowsInserted.connect(self.sync_3d_view)
        self.model.rowsRemoved.connect(self.sync_3d_view)
        self.model.modelReset.connect(self.sync_3d_view)

    @pyqtSlot()
    def sync_3d_view(self, *_):
        if self._in_telemetry_batch:
            return
        if hasattr(self, "drone_3d_panel"):
            self.drone_3d_panel.sync_from_table_model(self.model, record_packet=False)

    @pyqtSlot(str)
    def _on_drone_selected_in_3d(self, key: str):
        for row, copter in enumerate(self.model.data_contents):
            client = getattr(copter, "client", None)
            c_key = str(id(client)) if client is not None else f"row_{row}_{copter.copter_id}"
            if c_key == key:
                proxy_idx = self.ui.copter_table.proxy_model.mapFromSource(self.model.index(row, 0))
                if proxy_idx.isValid():
                    self.ui.copter_table.selectRow(proxy_idx.row())
                break

    @pyqtSlot(str)
    def send_3d_map_to_selected(self, map_text: str):
        selected = list(self.model.user_selected())
        if not selected:
            QMessageBox.information(self, "Нет выбранных дронов", "Отметьте дроны галочками в таблице.")
            return
        import tempfile
        tmp_path = os.path.join(tempfile.gettempdir(), "animation_map.txt")
        with open(tmp_path, "w", encoding="utf-8") as f:
            f.write(map_text)

        def callback(copter):
            copter.client.send_message("service_restart", kwargs={"name": "technic"})

        self._send_files(
            [tmp_path],
            copters=selected,
            client_path="../aruco_pose/map/",
            client_filename="animation_map.txt",
            callback=callback,
            technic_dir=True,
        )

    def _fit_to_available_screen(self, maximize: bool = False):
        screen = QtGui.QGuiApplication.primaryScreen()
        if screen is None:
            return
        avail = screen.availableGeometry()
        # Clamp minimum size so Cocoa on macOS never pushes the window off-screen
        min_w = min(760, max(500, avail.width() - 40))
        min_h = min(500, max(380, avail.height() - 40))
        self.setMinimumSize(min_w, min_h)
        if maximize:
            if sys.platform == 'darwin':
                # On macOS, setting availableGeometry directly avoids Cocoa showMaximized() off-screen overflow
                self.setGeometry(avail)
            else:
                self.resize(avail.width(), avail.height())
        else:
            w = min(self.width(), avail.width())
            h = min(self.height(), avail.height())
            self.resize(w, h)
            self.move(avail.x() + (avail.width() - w) // 2, avail.y() + (avail.height() - h) // 2)

    def show(self):
        self.ui.copter_table.load_columns()
        self._fit_to_available_screen(maximize=False)
        super().show()

    def showMaximized(self):  # TODO move to widget
        self.ui.copter_table.load_columns()
        self._fit_to_available_screen(maximize=True)
        if sys.platform == 'darwin':
            super().show()
        else:
            super().showMaximized()

    def closeEvent(self, event):
        if not any(copter.connected for copter in Client.clients.values()):
            if self._detached_3d_window is not None:
                self._reattach_3d_panel()
            event.accept()
            return

        reply = QMessageBox.question(self, "Confirm exit", "There are copters connected to the server. "
                                     "Are you sure you want to exit?",
                                     QMessageBox.No | QMessageBox.Yes, QMessageBox.No)

        if reply != QMessageBox.Yes:
            event.ignore()
        else:
            if self._detached_3d_window is not None:
                self._reattach_3d_panel()
            event.accept()
            QApplication.quit()

    def on_quit(self):
        if hasattr(self, "_telemetry_poll_timer"):
            self._telemetry_poll_timer.stop()
        self.ui.copter_table.save_columns()
        self.server.config.write()
        logging.info("Exit actions completed: config saved")

    def iterate_selected(self, f, *args, **kwargs):
        for copter in self.model.user_selected():
            yield f(copter, *args, **kwargs)

    @pyqtSlot()
    def send_to_selected(self, command, command_args=(), command_kwargs=None):
        return list(self.iterate_selected(lambda copter: copter.client.send_message(
            command, command_args, command_kwargs)))

    def new_client_connected(self, client: Client):
        # Can be called from Client processor thread; marshal onto GUI thread in FIFO order
        self._client_first_connected_signal.emit(client)

    @pyqtSlot(object)
    def _on_new_client_connected(self, client: Client):
        if self.model.get_row_by_attr('client', client) is not None:
            logging.warning("Client is already in table! {}".format(client))
            return

        self.model.add_client(copter_id=client.copter_id, client=client)
        logging.debug("Added client {}".format(client))

    def client_connection_changed(self, client: Client):
        self._client_connection_changed_signal.emit(client)

    @pyqtSlot(object)
    def _on_client_connection_changed(self, client: Client):
        logging.debug("Connection {} changed {}".format(client, client.connected))
        row_data = self.model.get_row_by_attr("client", client)

        if row_data is None:
            logging.debug("Client {} is not in the table yet".format(client))
            return

        if self.server.config.table_remove_disconnected and (not client.connected):
            client.remove()
            self.model.remove_client_data(row_data)
            logging.debug("Removing from table")
            return

        row_num = self.model.get_row_index(row_data)
        if row_num is None:
            return

        if client.connected:
            self.model.update_data(row_num, 0, True, table.ModelStateRole)
        else:
            self.model.update_data(row_num, 0, False, table.ModelStateRole)
            for col, name in enumerate(self.model.columns):
                if name == "copter_id":
                    continue
                self.model.update_data(row_num, col, "NO_FCU" if name == "fcu_status" else None,
                                       table.ModelDataRole)
                self.model.update_data(row_num, col, False, table.ModelStateRole)

        logging.debug("Client status updated")

    @pyqtSlot()
    def selfcheck_selected(self):
        for copter in self.model.user_selected():
            copter.client.get_response("telemetry", self.update_table_data)

    def update_table_data(self, client, telems: dict):
        self._telemetry_received_signal.emit(client, telems)

    @pyqtSlot(object, dict)
    def _on_update_table_data(self, client, telems: dict):
        row_data = self.model.get_row_by_attr("client", client)
        row_num = self.model.get_row_index(row_data)
        if row_num is None:
            return

        self._in_telemetry_batch = True
        try:
            for key, value in telems.items():
                if key in ("led", "led_color", "color", "rgb"):
                    row_data.led_color = value
                    continue
                try:
                    col = self.model.columns.index(key)
                except ValueError:
                    logging.debug(f"No column {key} present!")
                else:
                    self.model.update_data(row_num, col, value, Qt.EditRole)
        finally:
            self._in_telemetry_batch = False

        if hasattr(self, "drone_3d_panel"):
            self.drone_3d_panel.sync_from_table_model(self.model, record_packet=True)

    @pyqtSlot()
    def remove_selected(self):
        for copter in self.model.user_selected():
            copter.client.remove()
            if not self.server.config.table_remove_disconnected:
                self.model.remove_client_data(copter)
            logging.info("Client removed from table!")

    @pyqtSlot()
    @confirmation_required("This operation will takeoff selected copters with delay and start animation. Proceed?")
    def send_start_time_selected(self):
        time_now = server.time_now()
        time_lag = 0.1
        dt = self.ui.start_delay_spin.value()
        logging.info('Wait {} seconds to start animation'.format(dt))
        if getattr(self.ui, "music_checkbox", None) and self.ui.music_checkbox.isChecked():
            music_dt = self.ui.music_delay_spin.value()
            asyncio.ensure_future(self.play_music_at_time(music_dt + time_now + time_lag), loop=loop)
            logging.info('Wait {} seconds to play music'.format(music_dt))
        # This filter constraints takeoff in real world, when copter state was normal and then some checks were failed for a while
        # for copter in filter(lambda copter: copter.states.all_checks, self.model.user_selected()):
        selected = list(self.model.user_selected())
        start_at = dt + time_now + time_lag
        for copter in selected:
            server.send_starttime(copter.client, start_at)
        self.drone_3d_panel.start_live_animation([c.copter_id for c in selected], start_at)

    @pyqtSlot()
    def pause_resume_selected(self):
        selected_ids = [c.copter_id for c in self.model.user_selected()]
        if self.ui.pause_button.text() == 'Pause':
            self.send_to_selected("pause")
            self.drone_3d_panel.pause_live_animation(selected_ids)
            self.ui.pause_button.setText('Resume')
        else:
            time_gap = 0.1  # TODO config? automatic delay detection?
            resume_at = server.time_now() + time_gap
            self.send_to_selected("resume", command_kwargs={"time": resume_at})
            self.drone_3d_panel.resume_live_animation(selected_ids, resume_at)
            self.ui.pause_button.setText('Pause')

    @pyqtSlot()
    @confirmation_required("This operation will takeoff copters immediately. Proceed?")
    def takeoff_selected(self):
        for copter in self.model.user_selected():
            if table.takeoff_checks(copter):
                if self.ui.z_checkbox.isChecked():
                    copter.client.send_message("takeoff_z", kwargs={"z": str(self.ui.z_spin.value())})  # todo int, merge commands
                else:
                    copter.client.send_message("takeoff")

    @pyqtSlot()
    @confirmation_required("This operation will flip(!!!) copters immediately. Proceed?")
    def flip_selected(self):
        for copter in self.model.user_selected():
            if table.flip_checks(copter):
                copter.client.send_message("flip")

    @pyqtSlot()
    def calibrate_gyro_selected(self):  # TODO merge commands
        col = self.model.columns.index("calibration_status")
        for copter_data_row in self.model.user_selected():
            client = copter_data_row.client
            # Update calibration status
            row = self.model.get_row_index(copter_data_row)
            data = 'CALIBRATING'
            self.model.update_data(row, col, data, table.ModelDataRole)
            # Send request
            client.get_response("calibrate_gyro", self._get_calibration_info)

    @pyqtSlot()
    def calibrate_level_selected(self):
        col = self.model.columns.index("calibration_status")
        for copter_data_row in self.model.user_selected():
            client = copter_data_row.client
            # Update calibration status
            row = self.model.get_row_index(copter_data_row)
            data = 'CALIBRATING'
            self.model.update_data(row, col, data, table.ModelDataRole)
            # Send request
            client.get_response("calibrate_level", self._get_calibration_info)

    def _get_calibration_info(self, client, value):
        col = self.model.columns.index("calibration_status")
        row_data = self.model.get_row_by_attr("client", client)
        row = self.model.get_row_index(row_data)
        if row is not None:
            data = str(value)
            self.model.update_data(row, col, data, table.ModelDataRole)

    def _send_files(self, files, copters=None, client_path="", client_filename="", match_id=False, callback=None, technic_dir=False):
        if copters is None:
            copters = self.model.user_selected()
        copters = list(copters)

        for num, file in enumerate(files):
            filepath, filename = os.path.split(file)
            logging.info("Preparing file for sending: {} {}".format(filepath, filename))

            if match_id:
                name = os.path.splitext(filename)[0]
                to_send = [copter for copter in copters if re.fullmatch(name, copter.copter_id)]
            else:
                to_send = copters

            if not to_send:
                logging.error(f"No copters to send file {filename} to")
                continue

            logging.info(f"Sending file {filename} to clients: {to_send}")
            filename = client_filename.format(num, filename) or filename

            for copter in to_send:
                if technic_dir:
                    if copter.client.technic_dir and copter.client.technic_dir != 'error':
                        path_to_send = PurePosixPath(copter.client.technic_dir) / client_path
                    else:
                        logging.error("Can't send files to technic ROS package on {}".format(copter.copter_id))
                        continue
                else:
                    path_to_send = PurePosixPath(client_path)
                copter.client.send_file(file, str(path_to_send / filename))
                if filename == "animation.csv" and file.lower().endswith((".csv", ".txt")):
                    self.drone_3d_panel.load_animation_for_copter(copter.copter_id, file)
                if callback is not None:
                    callback(copter)

    def send_files(self, prompt, ext_filter, copters=None, client_path="", client_filename="", match_id=False,
                   onefile=False, callback=None, technic_dir=False):
        if onefile:
            file = QFileDialog.getOpenFileName(self, prompt, filter=ext_filter)[0]
            files = [file] if file else []
        else:
            files = QFileDialog.getOpenFileNames(self, prompt, filter=ext_filter)[0]

        if not files:
            return

        self._send_files(files, copters, client_path, client_filename, match_id, callback, technic_dir)

    def send_directory_files(self, prompt, extensions=(), copters=None, client_path="", client_filename="",
                             match_id=False, callback=None, technic_dir=False):
        path = QFileDialog.getExistingDirectory(self, prompt)

        if not path:
            return

        if extensions:
            patterns = [path + '/*' + ext for ext in extensions]
        else:
            patterns = [path+'/*.*']

        files = multi_glob(*patterns)
        self._send_files(files, copters, client_path, client_filename, match_id, callback, technic_dir)

    def request_any_file(self, client_path=None, copters=None):
        if client_path is None:
            _client_path, ok = QInputDialog.getText(self, "Enter path of file to request from client", "Source:",
                                                    QLineEdit.Normal, "")
            if not ok:
                return
            client_path = _client_path

        save_path = QFileDialog.getSaveFileName(self, "Save file to:", directory=os.path.split(client_path)[1],
                                                filter=f"Current ext(*{os.path.splitext(client_path)[1]});;"
                                                       f"All files(*.*)")[0]
        if not save_path:
            return

        if copters is None:
            copters = self.model.user_selected()
        copters = list(copters)

        logging.info(f'Requesting file {client_path} to  local {save_path} from clients: {copters}')
        for copter in copters:
            target_path = cfg.modify_filename(save_path, f"{{}}_{copter.copter_id}") if len(copters) > 1 else save_path
            copter.client.get_file(client_path, target_path)
        logging.info('Files requested')

    @pyqtSlot()
    def send_any_file(self):
        file = QFileDialog.getOpenFileName(self, "Select any file")[0]
        if not file:
            return

        c_path, ok = QInputDialog.getText(self, "Enter path (and name) to send on client", "Destination:",
                                          QLineEdit.Normal, "")   # TODO config?
        if not ok:
            return

        c_filepath, c_filename = os.path.split(c_path)  # c stands for client
        files = [file]
        self._send_files(files, client_path=c_filepath, client_filename=c_filename)

    @pyqtSlot()
    def send_animations(self):
        self.send_directory_files("Select directory with animations", ('.csv', '.txt'), match_id=True,
                                  client_path="", client_filename="animation.csv")

    @pyqtSlot()
    def send_animation(self):
        self.send_files("Select animation file", "Animation files (*.csv)", onefile=True, client_filename="animation.csv")

    @pyqtSlot()
    def send_calibrations(self):
        self.send_directory_files("Select directory with calibrations", ('.yaml', ), match_id=True,
                                  client_path="camera_info", client_filename="calibration.yaml", technic_dir=True)

    @pyqtSlot()
    def send_aruco(self):
        def callback(copter):
            copter.client.send_message("service_restart", kwargs={"name": "technic"})

        self.send_files("Select aruco map configuration file", "Aruco map files (*.txt)", onefile=True,
                        client_path="../aruco_pose/map/", client_filename="animation_map.txt",
                        callback=callback, technic_dir=True)

    @pyqtSlot()
    def send_launch(self):
        self.send_directory_files("Select directory with launch files", ('.launch', '.yaml'), match_id=False,
                                  client_path="launch", technic_dir=True)

    @pyqtSlot()
    def send_fcu_parameters(self):
        def request_callback(client, value):
            logging.info("Send parameters to {} success: {}".format(client.copter_id, value))

        def callback(copter):
            copter.client.get_response("load_params", request_callback)

        self.send_files("Select px4 param file", "px4 params (*.params)", onefile=True,
                        client_filename="temp.params", callback=callback)

    @pyqtSlot()
    def send_config(self):
        mode, ok = QInputDialog.getItem(self, "Select config sending mode", "Mode:",
                                        ("Modify", "Rewrite"), 0, False)
        if not ok or not mode:
            return

        path = QFileDialog.getOpenFileName(self, "Select configuration file", filter="Configs (*.ini *.txt *.cfg)")[0]
        if not path:
            return

        config = cfg.ConfigManager()
        config.load_only_config(path)
        data = config.full_dict(include_defaults=False)
        logging.info(f"Loaded config from {path}")

        copters = self.model.user_selected()
        for copter in copters:
            copter.client.send_message("config", kwargs={"config": data, "mode": mode.lower()})

    @pyqtSlot()
    def send_any_command(self):
        text, ok = QInputDialog.getText(self, "Enter command to send on copter",
                                        "Command:", QLineEdit.Normal, "")
        if ok and text:
            self.send_to_selected("execute", command_kwargs={"command": text})

    @pyqtSlot()
    def restart_clever_show(self):
        for copter in self.model.user_selected():
            copter.client.send_message("service_restart", kwargs={"name": "technic-show"})

    @pyqtSlot()
    def restart_chrony(self):
        if platform.system() == 'Linux':
            os.system("pkexec systemctl restart chrony")
        for copter in self.model.user_selected():
            copter.client.send_message("repair_chrony")

    @pyqtSlot()
    def select_music_file(self):
        path = QFileDialog.getOpenFileName(self, "Select music file", filter="Music files (*.mp3 *.wav)")[0]
        if not path:
            return

        media = QUrl.fromLocalFile(path)
        content = QtMultimedia.QMediaContent(media)
        self.player.setMedia(content)
        self.ui.action_select_music_file.setText(self.ui.action_select_music_file.text() + " (selected)")

    @pyqtSlot()
    def play_music(self):
        if self.player.mediaStatus() == QtMultimedia.QMediaPlayer.InvalidMedia:
            logging.info("Can't play media")
            return
        if self.player.mediaStatus() == QtMultimedia.QMediaPlayer.NoMedia:
            logging.info("No media file")
            return

        if self.player.state() == QtMultimedia.QMediaPlayer.StoppedState or \
                self.player.state() == QtMultimedia.QMediaPlayer.PausedState:
            self.ui.action_play_music.setText("Pause music")
            self.player.play()
        else:
            self.ui.action_play_music.setText("Play music")
            self.player.pause()

    @pyqtSlot()
    def stop_music(self):
        if self.player.mediaStatus() == QtMultimedia.QMediaPlayer.InvalidMedia:
            logging.error("Can't stop media")
            return
        if self.player.mediaStatus() == QtMultimedia.QMediaPlayer.NoMedia:
            logging.error("No media file")
            return
        self.player.stop()
        self.ui.action_play_music.setText("Play music")

    async def play_music_at_time(self, t):
        if self.player.mediaStatus() == QtMultimedia.QMediaPlayer.InvalidMedia:
            logging.error("Can't play media")
            return
        if self.player.mediaStatus() == QtMultimedia.QMediaPlayer.NoMedia:
            logging.error("No media file")
            return
        self.player.stop()
        await asyncio.sleep(max(0.0, t - time.time()))
        logging.info("Playing music")
        self.player.play()

#    @pyqtSlot()
#    def visual_land(self):
#        VisualLandDialog(self.model).start()

    @pyqtSlot()
    def configure_columns(self):
        HeaderEditDialog(self.ui.copter_table, self.server.config).exec()

    @pyqtSlot()
    def edit_server_config(self):
        config = self.server.config

        def save_callback():
            config.write()

        ConfigDialog().call_config_dialog(config, save_callback, restart, name="server config")

    def register_callbacks(self):
        @messaging.message_callback("telemetry")
        def get_telem_data(client, value, **kwargs):
            self.update_table_data(client, value)

def except_hook(cls, exception, traceback):
    sys.__excepthook__(cls, exception, traceback)

def set_taskbar_icon():
    import ctypes

    myappid = 'COEX.droneshow.droneserver'
    ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(myappid)

if __name__ == "__main__":
    current_dir = os.path.dirname(os.path.realpath(__file__))
    msgbox_handler = ExitMsgbox()
    msgbox_handler.setLevel(logging.CRITICAL)

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(name)-7.7s] [%(threadName)-19.19s] [%(levelname)-7.7s]  %(message)s",
        handlers=[
            logging.FileHandler(os.path.join(current_dir, "server_logs", "{}.log".format(now))),
            logging.StreamHandler(),
            msgbox_handler
        ])

    sys.excepthook = except_hook  # for debugging (exceptions traceback)

    # Enable crisp HiDPI / Retina auto-scaling on macOS & HiDPI monitors
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    if hasattr(QtGui.QGuiApplication, "setHighDpiScaleFactorRoundingPolicy"):
        QtGui.QGuiApplication.setHighDpiScaleFactorRoundingPolicy(
            Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
        )

    app = QApplication(sys.argv)
    splash_pix = QPixmap(os.path.join(current_dir, "icons", "coex_splash.jpg"))
    splash = None
    if not splash_pix.isNull():
        splash = QSplashScreen(splash_pix)
        splash.setEnabled(False)
        splash.setWindowFlags(Qt.WindowStaysOnTopHint | Qt.FramelessWindowHint)
        progressBar = QProgressBar(splash)
        progressBar.setGeometry(25, max(0, splash_pix.height() - 80), max(100, splash_pix.width() - 50), 35)
        splash.showMessage("Loading technic-show server"+"\n\n\n\n\n", int(Qt.AlignBottom | Qt.AlignCenter), Qt.white)
        app.processEvents()
        splash.show()

    app_icon = QIcon()
    app_icon.addFile(os.path.join(current_dir, "icons", "image.svg"), QtCore.QSize(1024, 1024))
    app.setWindowIcon(app_icon)

    if sys.platform == 'win32':
        set_taskbar_icon()

    loop = QEventLoop(app)
    asyncio.set_event_loop(loop)

    # app.exec_()
    with loop:
        server = ServerQt(config_path=os.path.join(current_dir, "config", "server.ini"))
        window = MainWindow(server)

        Client.on_first_connect = window.new_client_connected
        Client.on_connect = window.client_connection_changed
        Client.on_disconnect = window.client_connection_changed

        app.aboutToQuit.connect(window.on_quit)

        server.start()

        window.showMaximized()
        if splash is not None:
            splash.close()

        loop.run_forever()

    server.stop()
    sys.exit()
