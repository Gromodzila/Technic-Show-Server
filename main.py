"""Entry point for Technic Drone Show Server (PyQt5)."""

import os
import sys
import asyncio
import logging

from quamash import QEventLoop
from PyQt5 import QtCore, QtGui
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QIcon, QPixmap
from PyQt5.QtWidgets import QApplication, QProgressBar, QSplashScreen

from app.core.server_core import Client, now
from app.paths import DEFAULT_SERVER_CONFIG, ICONS_DIR, ensure_logs_dir
from app.ui.main_window import ExitMsgbox, MainWindow, ServerQt


def except_hook(cls, exception, traceback):
    sys.__excepthook__(cls, exception, traceback)


def set_taskbar_icon():
    import ctypes

    myappid = "COEX.droneshow.droneserver"
    ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(myappid)


def main():
    logs_dir = ensure_logs_dir()
    msgbox_handler = ExitMsgbox()
    msgbox_handler.setLevel(logging.CRITICAL)

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(name)-7.7s] [%(threadName)-19.19s] [%(levelname)-7.7s]  %(message)s",
        handlers=[
            logging.FileHandler(os.path.join(logs_dir, f"{now}.log")),
            logging.StreamHandler(),
            msgbox_handler,
        ],
    )

    sys.excepthook = except_hook

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    if hasattr(QtGui.QGuiApplication, "setHighDpiScaleFactorRoundingPolicy"):
        QtGui.QGuiApplication.setHighDpiScaleFactorRoundingPolicy(
            Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
        )

    app = QApplication(sys.argv)
    splash_pix = QPixmap(str(ICONS_DIR / "coex_splash.jpg"))
    splash = None
    if not splash_pix.isNull():
        splash = QSplashScreen(splash_pix)
        splash.setEnabled(False)
        splash.setWindowFlags(Qt.WindowStaysOnTopHint | Qt.FramelessWindowHint)
        progress_bar = QProgressBar(splash)
        progress_bar.setGeometry(25, max(0, splash_pix.height() - 80), max(100, splash_pix.width() - 50), 35)
        splash.showMessage("Loading technic-show server\n\n\n\n\n", int(Qt.AlignBottom | Qt.AlignCenter), Qt.white)
        app.processEvents()
        splash.show()

    app_icon = QIcon()
    app_icon.addFile(str(ICONS_DIR / "image.svg"), QtCore.QSize(1024, 1024))
    app.setWindowIcon(app_icon)

    if sys.platform == "win32":
        set_taskbar_icon()

    loop = QEventLoop(app)
    asyncio.set_event_loop(loop)
    msgbox_handler.event_loop = loop

    with loop:
        server = ServerQt(config_path=str(DEFAULT_SERVER_CONFIG))
        window = MainWindow(server, event_loop=loop)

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


if __name__ == "__main__":
    main()
