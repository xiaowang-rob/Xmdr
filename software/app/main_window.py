"""Xmdr-Tool 主窗口，状态栏下方常驻全局控制面板。"""

from PySide6.QtCore import QRect, QTimer
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QApplication, QWidget, QVBoxLayout, QHBoxLayout
from qfluentwidgets import (
    FluentWindow,
    FluentIcon as FIF,
    Theme,
    setTheme,
    setThemeColor,
)
from app.qt_fonts import prepare_offscreen_fonts
from app.status_bar import StatusBar, TOOL_VERSION
from app.config_page import ConfigPage
from app.control_page import ControlPage
from app.services.device_service import DeviceService


class MainWindow(FluentWindow):
    MINIMUM_SIZE = (1180, 800)

    def __init__(self):
        prepare_offscreen_fonts()
        setTheme(Theme.DARK, save=False)
        setThemeColor(QColor("#4f9cf9"), save=False)
        super().__init__()
        from app.design_tokens import LIGHT, DARK
        self.setMicaEffectEnabled(False)
        self.setCustomBackgroundColor(LIGHT.canvas, DARK.canvas)
        self.setWindowTitle(f"Xmdr-Tool V{TOOL_VERSION}")
        self.config_page = ConfigPage()
        self.control_page = ControlPage()
        self.terminal_page = self.config_page.terminal_page
        self.top_area = StatusBar(self)
        self._embed_status_bar()
        self.addSubInterface(self.config_page, FIF.SETTING, "配置")
        self.navigationInterface.hide()
        self.device_service = DeviceService(self)
        screen = self.screen().availableGeometry()
        self._startup_rect = QRect(0, 0, min(1440, screen.width()), min(960, screen.height()))
        self._startup_rect.moveCenter(screen.center())
        self._restore_startup_geometry()
        self._first_show = True

    def showEvent(self, event):
        super().showEvent(event)
        if getattr(self, "_first_show", False):
            self._first_show = False
            self._restore_startup_geometry()
            QTimer.singleShot(0, self._layout_first_frame)

    def _restore_startup_geometry(self):
        if self.isMaximized() or self.isFullScreen() or self.isMinimized():
            return
        screen = self.screen().availableGeometry()
        target = self._startup_rect
        target.setSize(target.size().boundedTo(screen.size()))
        target.moveCenter(screen.center())
        self.setMinimumSize(*(min(n, limit) for n, limit in zip(
            self.MINIMUM_SIZE, (screen.width(), screen.height()))))
        if self.geometry() != target:
            self.setGeometry(target)
        self.titleBar.setGeometry(0, 0, self.width(), 48)

    def _layout_first_frame(self):
        self._restore_startup_geometry()
        # Windows 建立原生窗口后再按最终客户区布局，覆盖首帧的临时尺寸。
        self.layout().invalidate()
        self.layout().activate()
        self.widgetLayout.activate()
        self.titleBar.setGeometry(0, 0, self.width(), 48)
        self.titleBar.layout().activate()
        self.top_area.fit_controls(self.height())
        self.config_page.layout().activate()

    def updateFrameless(self):
        # Windows 无边框窗口会提前创建窗口句柄，离屏插件不支持事后同步尺寸限制。
        if QApplication.platformName() == "offscreen" and self.windowHandle() is None:
            screen = self.screen().availableGeometry()
            self.setMinimumSize(min(self.MINIMUM_SIZE[0], screen.width()),
                                min(self.MINIMUM_SIZE[1], screen.height()))
        super().updateFrameless()

    def _embed_status_bar(self):
        self.widgetLayout.removeWidget(self.stackedWidget)
        container = QWidget(self)
        layout = QHBoxLayout(container)
        layout.setContentsMargins(16, 0, 16, 0)
        layout.setSpacing(12)
        self.titleBar.titleLabel.hide()
        title = self.titleBar.hBoxLayout
        title.takeAt(2)  # 替换标题与窗口按钮之间的伸缩空间
        title.insertWidget(2, self.top_area.toolbar, 1)
        self.stackedWidget.setContentsMargins(0, 0, 0, 0)
        left = QVBoxLayout()
        left.setSpacing(12)
        left.addWidget(self.top_area)
        self.top_area.attach_controls(self.control_page)
        left.addWidget(self.stackedWidget, 1)
        layout.addLayout(left, 1)

        # 右栏独占整列，控制面板只改变左侧内容的可用高度。
        actions = self.config_page.action_panel.layout()
        for index, button in enumerate((self.top_area.connect_but, self.top_area.system_reset_button)):
            button.setFixedSize(36, 36)
            actions.insertWidget(index, button)
        actions.insertWidget(1, self.config_page.divider())
        actions.insertStretch(3, 1)
        layout.addWidget(self.config_page.rail)
        self.widgetLayout.addWidget(container)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.titleBar.setGeometry(0, 0, self.width(), 48)
        if hasattr(self, "top_area"):
            self.top_area.fit_controls(self.height())
