"""主窗口和独立波形回放共用的离屏字体初始化。"""

from functools import cache
import os
import sys

from PySide6.QtCore import QStandardPaths
from PySide6.QtGui import QFontDatabase, QGuiApplication


@cache
def prepare_offscreen_fonts():
    if sys.platform != "win32" or QGuiApplication.platformName() != "offscreen":
        return

    # 离屏插件默认查找 Qt 自带字体，且不会自动枚举 Windows 的 TTC 字体集。
    fonts = QStandardPaths.StandardLocation.FontsLocation
    os.environ.setdefault("QT_QPA_FONTDIR", QStandardPaths.writableLocation(fonts))
    for name in ("msyh.ttc", "msyhbd.ttc"):
        path = QStandardPaths.locate(fonts, name)
        if path:
            QFontDatabase.addApplicationFont(path)
