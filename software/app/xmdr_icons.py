"""Lucide Static 0.468.0. Cache themed vectors and paint at native device DPI."""
import sys
from pathlib import Path
from functools import lru_cache

from PySide6.QtCore import QSize, Qt, QRectF
from PySide6.QtGui import QIcon, QPixmap, QPainter
from PySide6.QtSvg import QSvgRenderer
from qfluentwidgets import ToolButton

from app.design_tokens import current, style

ICON_DIR = (Path(sys._MEIPASS) / "app" if hasattr(sys, "_MEIPASS")
            else Path(__file__).parent) / "assets" / "icons"
PATHS = {
    "down": "chevron-down.svg",
    "filter": "filter.svg",
    "plug": "link.svg",
    "disconnect": "unlink.svg",
    "reset": "rotate-cw.svg",
    "read": "hard-drive-upload.svg",
    "write": "hard-drive-download.svg",
    "flash": "save-all.svg",
    "restore": "history.svg",
    "motor": "motor-m.svg",
    "eye": "scan-eye.svg",
    "pid": "sliders-horizontal.svg",
    "bus": "ethernet-port.svg",
    "shield": "shield.svg",
    "log": "terminal.svg",
    "list": "file-text.svg",
    "folder": "folder-open.svg",
    "save_as": "file-plus.svg",
    "delete": "trash-2.svg",
    "burn": "microchip.svg",
    "sun": "sun.svg",
    "moon": "moon.svg",
    "start": "play.svg",
    "pause": "pause.svg",
    "clear": "eraser.svg",
    "play_one": "circle-play.svg",
    "pause_one": "circle-pause.svg",
    "update": "circle-arrow-up.svg",
    "send": "send.svg",
}


@lru_cache(maxsize=160)
def renderer(name, color):
    svg = (ICON_DIR / PATHS[name]).read_bytes()
    return QSvgRenderer(svg.replace(b"currentColor", color.encode("ascii")))


class IconButton(ToolButton):
    def __init__(self, name):
        super().__init__()
        self.setIcon(name)
        self.setIconSize(QSize(21, 21))
        style(self, name if name in ("start", "pause") else "tool")

    def icon(self):
        pixmap = QPixmap(self.iconSize() * 2)
        pixmap.setDevicePixelRatio(2)
        pixmap.fill(Qt.GlobalColor.transparent)
        with QPainter(pixmap) as painter:
            self._drawIcon(self._icon, painter, QRectF(0, 0, self.iconSize().width(), self.iconSize().height()))
        return QIcon(pixmap)

    def _drawIcon(self, icon, painter, rect, state=None):
        t = current()
        color = t.ink
        if not self.isEnabled():
            painter.setOpacity(1)
            color = t.muted
        elif icon in ("start", "pause"):
            color = "#ffffff"
        elif icon == "update":
            color = t.warning
        elif self.isChecked() or self.isHover or self.isDown():
            color = t.accent
        renderer(icon, color).render(painter, rect)
