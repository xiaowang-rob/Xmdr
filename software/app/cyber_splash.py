"""Xshared startup frame and Xmdr rotating space vector."""
from math import cos, pi, sin
from pathlib import Path

from PySide6.QtCore import QElapsedTimer, QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QLinearGradient, QPainter, QPainterPath, QPen
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import QWidget

from app.status_bar import TOOL_VERSION

_LOGO_PATH = Path(__file__).parent / "images" / "logo.svg"


class XsharedSplashBase(QWidget):
    DURATION_MS = 810
    accent = "#72dac7"
    product = "Xshared"
    version = ""

    def __init__(self, main_window, duration_ms=None):
        super().__init__(None, Qt.WindowType.SplashScreen | Qt.WindowType.FramelessWindowHint)
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        self.main_window = main_window
        self.duration_ms = duration_ms or self.DURATION_MS
        self.setFixedSize(520, 300)
        self.move(main_window.screen().availableGeometry().center() - self.rect().center())
        self.logo = QSvgRenderer(_LOGO_PATH.read_text("utf8").replace("#000000", self.accent).encode())
        self.clock = QElapsedTimer()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)

    def start(self):
        self.clock.start()
        self.show()
        self.timer.start(16)

    def _tick(self):
        if self.clock.elapsed() >= self.duration_ms:
            self.timer.stop()
            self.main_window.show()
            self.close()
        else:
            self.update()

    def paintEvent(self, event):
        with QPainter(self) as painter:
            self.draw_frame(painter, min(1., self.clock.elapsed() / self.duration_ms))

    def draw_frame(self, p, progress):
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        fade = max(0., min(1., progress / .16, (1 - progress) / .19))
        p.setOpacity(fade * fade * (3 - 2 * fade))
        rect = QRectF(14.5, 12.5, 491, 271)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(2, 8, 19, 10))
        for i in range(1, 12):
            p.drawRoundedRect(rect.adjusted(-i, 3-i, i, 3+i), 12+i, 12+i)
        gradient = QLinearGradient(20, 20, 460, 280)
        gradient.setColorAt(0, QColor("#193141"))
        gradient.setColorAt(1, QColor("#0c1121"))
        p.setBrush(gradient)
        p.setPen(QColor("#476474"))
        p.drawRoundedRect(rect, 12, 12)
        p.setBrush(Qt.BrushStyle.NoBrush)
        self.logo.render(p, QRectF(41, 33, 21, 21))
        p.setPen(QColor("#ccdfed"))
        p.setFont(QFont("Segoe UI", 11, QFont.Weight.DemiBold))
        p.drawText(70, 49, "Xshared")
        p.save()
        self.draw_product(p, progress)
        p.restore()
        p.setFont(QFont("Segoe UI", 16, QFont.Weight.DemiBold))
        p.drawText(42, 239, self.product)
        end = 54 + p.fontMetrics().horizontalAdvance(self.product)
        p.setFont(QFont("Consolas", 11))
        p.setPen(QColor(self.accent))
        p.drawText(end, 239, self.version)
        p.setFont(QFont("Microsoft YaHei UI", 9))
        p.setPen(QColor("#9fb5ca"))
        stage = "初始化界面" if progress < .4 else "准备通信服务" if progress < .8 else "就绪"
        p.drawText(478 - p.fontMetrics().horizontalAdvance(stage), 238, stage)
        p.fillRect(QRectF(42, 256, 436, 2), QColor("#324457"))
        p.fillRect(QRectF(42, 256, 436 * progress, 2), QColor(self.accent))

    def draw_product(self, painter, progress):
        raise NotImplementedError


class CyberSplash(XsharedSplashBase):
    product = "Xmdr-Tool"
    version = "V" + TOOL_VERSION

    def draw_product(self, p, progress):
        p.translate(119, 134)
        angle = 2 * pi * progress - 2.18
        center = QPointF()
        p.setPen(QPen(QColor("#385365"), 1))
        p.drawEllipse(center, 58, 58)
        p.drawLine(-68, 0, 70, 0)
        p.drawLine(0, -67, 0, 67)
        p.drawLine(104, 0, 355, 0)
        p.setFont(QFont("Consolas", 10))
        p.setPen(QColor("#98adbf"))
        p.drawText(71, 4, "α")
        p.drawText(6, -61, "β")
        for i in range(36):
            a = i * pi / 18
            unit = QPointF(cos(a), sin(a))
            p.drawLine(unit * 58, unit * (53 if i % 3 == 0 else 56))
        tip = QPointF(58 * cos(angle), -58 * sin(angle))
        p.setPen(QPen(QColor(self.accent), 2.5))
        p.drawLine(center, tip)
        for d in (-.45, .45):
            p.drawLine(tip, tip - QPointF(10 * cos(angle+d), -10 * sin(angle+d)))
        p.setBrush(QColor(self.accent))
        p.drawEllipse(center, 3, 3)
        p.setBrush(Qt.BrushStyle.NoBrush)
        for i, color in enumerate((self.accent, "#81befa", "#ab9ce9")):
            phase = angle - i * 2 * pi / 3
            wave = QPainterPath()
            for x in range(252):
                point = QPointF(104+x, -44 * cos(phase - x * pi / 96))
                if x:
                    wave.lineTo(point)
                else:
                    wave.moveTo(point)
            p.setPen(QPen(QColor(color), 2))
            p.drawPath(wave)
            p.drawEllipse(wave.pointAtPercent(0), 3, 3)


def show_splash(main_window, duration_ms=CyberSplash.DURATION_MS):
    splash = CyberSplash(main_window, duration_ms)
    splash.start()
    return splash
