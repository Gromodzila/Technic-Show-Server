import math
import os
import shutil
import tempfile
import threading
import time
import unittest

from PyQt5 import QtGui, QtWidgets
from PyQt5.QtCore import Qt

from app.core import messaging
from app.core.server_core import Client
import app.ui.copter_table_models as table_models
from app.ui.main_window import MainWindow, ServerQt
from app.view3d import (
    DICTIONARY_NAMES,
    DemoSwarmController,
    format_aruco_map_text,
    get_marker_bits,
    parse_animation_csv,
    parse_aruco_map_text,
    parse_led_color_value,
)


class ServerAnd3DTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.tmp_dir = tempfile.mkdtemp(prefix="technic_test_")
        spec_dir = os.path.join(self.tmp_dir, "spec")
        os.makedirs(spec_dir, exist_ok=True)
        shutil.copy2("config/spec/configspec_server.ini", os.path.join(spec_dir, "configspec_server.ini"))
        self.cfg_path = os.path.join(self.tmp_dir, "server.ini")

        messaging._Singleton._instances.pop(ServerQt, None)
        self.server = ServerQt(config_path=self.cfg_path)
        self.server.config_path = self.cfg_path
        self.server.load_config()
        self.win = MainWindow(self.server)
        self.win.resize(1280, 800)
        self.win.show()
        self.app.processEvents()

    def tearDown(self):
        with Client._clients_lock:
            for c in list(Client.clients.values()):
                c.connected = False
            Client.clients.clear()
        self.win.on_quit()
        self.win.close()
        self.server.stop()
        shutil.rmtree(self.tmp_dir, ignore_errors=True)

    def test_table_models_and_messaging(self):
        self.assertTrue(math.isnan(table_models.get_position([float("nan"), 1.0, 2.0])[0]))
        self.assertTrue(math.isnan(table_models.get_position("NO_POS")[0]))
        self.assertEqual(table_models.get_position([1.0, 2.0, 3.0, 45.0, "aruco_map"]), [1.0, 2.0, 3.0])

        cm = messaging.ConnectionManager()
        cm._send(b"hello")
        cm._request_queue["0001"] = messaging.PendingRequest(
            requested_value="id",
            value=None,
            callback=None,
            callback_args=(),
            callback_kwargs={},
            request_args=(),
            request_kwargs={"foo": "bar"},
            resend=True,
        )
        cm._resend_requests()
        self.assertFalse(cm._request_queue["0001"].resend)

    def test_aruco_dictionaries_and_map_roundtrip(self):
        self.assertEqual(
            get_marker_bits(0, "DICT_4X4_1000"),
            [[1, 0, 1, 1], [0, 1, 0, 1], [0, 0, 1, 1], [0, 0, 1, 0]],
        )
        for name in DICTIONARY_NAMES:
            grid = get_marker_bits(42, name)
            self.assertEqual(len(grid), len(grid[0]))

        parsed = parse_aruco_map_text("0 0.33 0.0 0.0 0.0 0.0 0.0 0.0\n1 0.33 1.5 2.0 0.0 1.5708 0.0 0.0\n")
        self.assertEqual(len(parsed), 2)
        reparsed = parse_aruco_map_text(format_aruco_map_text(parsed))
        self.assertEqual(len(reparsed), 2)
        self.assertAlmostEqual(reparsed[1].yaw, 1.5708, places=3)

    def test_threadsafe_connect_led_csv_and_detach(self):
        client = Client("192.168.1.99")
        client.copter_id = "drone-01"
        client.connected = True

        def bg():
            self.win.new_client_connected(client)
            self.win.client_connection_changed(client)
            self.win.update_table_data(client, {
                "battery": [12.1, 0.85],
                "fcu_status": "ACTIVE",
                "calibration_status": "OK",
                "mode": "OFFBOARD",
                "selfcheck": "OK",
                "current_position": [1.2, -0.5, 1.4, 90.0, "aruco_map"],
                "led": [255, 50, 180],
            })

        t = threading.Thread(target=bg)
        t.start()
        t.join()
        self.app.processEvents()

        self.assertEqual(self.win.model.rowCount(), 1)
        row_obj = self.win.model.data_contents[0]
        self.assertTrue(row_obj.states[0])
        rd = next(iter(self.win.drone_3d_panel.view3d.real_drones.values()))
        self.assertTrue(rd.has_animation_led)
        self.assertEqual(rd.led_color, QtGui.QColor(255, 50, 180))

        # Calibration status column check (must not overwrite fcu_status)
        self.win._get_calibration_info(client, "CALIBRATED")
        self.app.processEvents()
        self.assertEqual(row_obj.fcu_status, "ACTIVE")
        self.assertEqual(row_obj.calibration_status, "CALIBRATED")

        # Animation CSV color sync
        row_obj.led_color = None
        self.win.sync_3d_view()
        csv_path = os.path.join(self.tmp_dir, "drone-01.csv")
        with open(csv_path, "w", encoding="utf-8") as f:
            f.write("frame_number,x,y,z,yaw,red,green,blue\n0,0,0,1,0,255,0,0\n20,2,0,2,1.57,0,255,0\n")
        self.win.drone_3d_panel.load_animation_for_copter("drone-01", csv_path)
        self.win.drone_3d_panel.start_live_animation(["drone-01"], time.time() - 0.5)
        self.win.drone_3d_panel.view3d._on_tick()
        self.assertTrue(100 <= rd.led_color.red() <= 160 and 100 <= rd.led_color.green() <= 160)

        # Demo & 3D render & Detach/Reattach
        self.win.drone_3d_panel.btn_demo.setChecked(True)
        for _ in range(10):
            self.win.drone_3d_panel.view3d._on_tick()
        pix = self.win.drone_3d_panel.view3d.grab()
        self.assertFalse(pix.isNull())

        self.win.toggle_detach_3d()
        self.app.processEvents()
        self.assertIsNotNone(self.win._detached_3d_window)
        self.win._detached_3d_window.close()
        self.app.processEvents()
        self.assertIsNone(self.win._detached_3d_window)

        # macOS small screen fit
        self.assertLess(self.win.minimumSizeHint().width(), 700)
        self.assertLess(self.win.minimumSizeHint().height(), 480)
        self.win.resize(1024, 640)
        self.app.processEvents()
        self.assertLessEqual(self.win.width(), 1024)

        client.on_disconnect = self.win.client_connection_changed
        client.close(inner=False, immediate=True)
        self.app.processEvents()
        self.assertEqual(row_obj.fcu_status, "NO_FCU")


if __name__ == "__main__":
    unittest.main()
