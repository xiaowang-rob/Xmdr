"""Xmdr-Tool 电机驱动上位机 —— 纯 UI 入口（不初始化设备业务）。"""

import sys
from PySide6.QtWidgets import QApplication

from app.main_window import MainWindow


if __name__ == "__main__":
    app = QApplication(sys.argv)

    app.setApplicationName("Xmdr-Tool")
    main_window = MainWindow()
    main_window.show()

    if "--smoke-test" in sys.argv:
        from PySide6.QtCore import QTimer
        from app.services.usb_discovery import scan_usb_devices
        from app.services.device_service import CONFIG_DIR
        from app.xmdr_icons import PATHS, renderer
        from PySide6.QtGui import QImage, QPainter

        def rendered(key):
            icon = renderer(key, "#ffffff")
            image = QImage(48, 48, QImage.Format.Format_ARGB32)
            image.fill(0)
            with QPainter(image) as painter:
                icon.render(painter)
            return icon.isValid() and any(image.pixelColor(x, y).alpha()
                                          for x in range(48) for y in range(48))

        from libusb_package import get_libusb1_backend
        if not (all(rendered(key) for key in PATHS) and (CONFIG_DIR / "default.json").is_file()
                and get_libusb1_backend() is not None):
            sys.exit(2)
        scan_usb_devices()

        def check_first_frame():
            ready = (main_window.isVisible()
                     and main_window.size() == main_window._startup_rect.size()
                     and main_window.titleBar.width() == main_window.width())
            app.exit(0 if ready else 3)

        QTimer.singleShot(100, check_first_frame)
    else:
        main_window.top_area.updates.check()

    sys.exit(app.exec())
