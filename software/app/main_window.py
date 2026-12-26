"""XDr 主窗口，状态栏下方可展开全局控制面板。"""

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
from app.status_bar import StatusBar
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
        if QApplication.platformName() == "offscreen":
            # 离屏渲染没有系统合成的 Mica 背景，使用 Fluent 主题的实色背景。
            self.setMicaEffectEnabled(False)
        self.setWindowTitle("XDr · Tool")
        self.resize(1440, 960)
        self.setMinimumSize(*self.MINIMUM_SIZE)

        self.config_page = ConfigPage()
        self.control_page = ControlPage()
        self.terminal_page = self.config_page.terminal_page
        self.top_area = StatusBar(self)
        self._embed_status_bar()
        self.addSubInterface(self.config_page, FIF.SETTING, "配置")
        self.navigationInterface.hide()
        self.device_service = DeviceService(self)

    def updateFrameless(self):
        # Windows 无边框窗口会提前创建窗口句柄，离屏插件不支持事后同步尺寸限制。
        if QApplication.platformName() == "offscreen" and self.windowHandle() is None:
            self.setMinimumSize(*self.MINIMUM_SIZE)
        super().updateFrameless()

    def _embed_status_bar(self):
        self.widgetLayout.removeWidget(self.stackedWidget)
        container = QWidget(self)
        layout = QHBoxLayout(container)
        layout.setContentsMargins(16, 0, 16, 0)
        layout.setSpacing(12)
        self.titleBar.titleLabel.setFixedWidth(90)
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
        self.config_page.action_panel.layout().insertWidget(0, self.top_area.control_toggle)
        layout.addWidget(self.config_page.rail)
        self.widgetLayout.addWidget(container)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.titleBar.setGeometry(0, 0, self.width(), 48)
        if hasattr(self, "top_area"):
            self.top_area.fit_controls(self.height())
