"""常驻全局状态栏；连接、固件烧录与设备状态分行呈现。"""
from app.xmdr_icons import IconButton
from app.design_tokens import style

from pathlib import Path

from PySide6.QtWidgets import QWidget, QHBoxLayout, QVBoxLayout, QSizePolicy, QFileDialog
from PySide6.QtCore import Qt, Signal
from qfluentwidgets import (
    CaptionLabel,
    StrongBodyLabel,
    LineEdit,
    ProgressBar,
    VerticalSeparator,
    Theme,
    setTheme,
    isDarkTheme,
)
from PySide6.QtGui import QDesktopServices
from PySide6.QtCore import QUrl
from PySide6.QtWidgets import QMessageBox
from app.services.update_service import UpdateService, number
from app.combo_box import ComboBox
from app.ui_components import preview_button, SurfaceCard, style_console_line

# 上位机软件版本；固件版本由 CMD_CONNECT 回包回填。
TOOL_VERSION = "0.3.0"


class VersionLabel(StrongBodyLabel):
    requested = Signal()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton and self.rect().contains(event.position().toPoint()):
            self.requested.emit()
        super().mouseReleaseEvent(event)


class VersionNotice(IconButton):
    def __init__(self, product):
        super().__init__("update")
        self.product = product
        self.setFixedSize(22, 24)
        self.set_update(None, None)
        self.clicked.connect(self.show_notice)

    def set_update(self, current_version, release):
        self.hide()
        self.release = None
        if not current_version or not release:
            return
        try:
            if number(release["version"]) <= number(current_version):
                return
        except ValueError:
            return
        self.release = release
        self.installed = current_version
        self.setToolTip(f"{self.product} 可更新至 V{release['version']}")
        self.setAccessibleName(self.toolTip())
        self.show()

    def show_notice(self):
        release = self.release
        if not release:
            return
        box = QMessageBox(self)
        box.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        box.setTextFormat(Qt.TextFormat.PlainText)
        box.setWindowTitle(self.product)
        box.setText(f"当前 V{self.installed}   →   最新 V{release['version']}")
        box.setInformativeText(release["title"] + "\n" + release["summary"])
        download = box.addButton("前往下载", QMessageBox.ButtonRole.AcceptRole)
        box.addButton("关闭", QMessageBox.ButtonRole.RejectRole)
        download.clicked.connect(lambda: QDesktopServices.openUrl(QUrl(release["url"])))
        box.open()


class FirmwareFileEdit(LineEdit):
    """只读固件栏，点击直接弹出文件选择对话框。"""

    file_selected = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.firmware_path = ""
        self._directory = ""
        self.setReadOnly(True)
        self.setFixedHeight(32)
        self.setMinimumWidth(150)
        self.setPlaceholderText("选择固件文件")
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setAccessibleName("选择固件文件")
        self.setToolTip("点击选择固件文件")

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.choose_file()
        super().mousePressEvent(event)

    def choose_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择固件", self._directory,
            "固件文件 (*.bin *.dfu);;所有文件 (*)",
        )
        if path:
            self.set_firmware(path)

    def set_firmware(self, path):
        self._directory = str(Path(path).parent)
        self.firmware_path = path
        self.setText(Path(path).name)
        self.setToolTip(path)
        self.file_selected.emit(path)


class StatusBar(QWidget):
    status_changed = Signal(object, object)
    action_requested = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        main = QVBoxLayout(self)
        main.setContentsMargins(0, 0, 0, 0)
        self.card = SurfaceCard()
        content = QVBoxLayout(self.card)
        content.setContentsMargins(16, 9, 16, 9)
        content.setSpacing(7)

        self.toolbar = QWidget()
        controls = QHBoxLayout(self.toolbar)
        controls.setContentsMargins(0, 0, 10, 0)
        controls.setSpacing(5)
        self.com_port = ComboBox()
        self.com_port.addItem("未选择端口")
        self.com_port.setFixedSize(144, 32)
        self.com_port.setToolTip("选择连接端口")
        self.connect_but = IconButton("plug")
        self.connect_but.setFixedSize(32, 32)
        self.connect_but.setToolTip("连接设备")
        self.connect_but.setAccessibleName("连接设备")
        self.connect_but.setProperty("deviceAction", True)
        self.connect_but.setEnabled(False)
        self.system_reset_button = IconButton("reset")
        self.system_reset_button.setFixedSize(32, 32)
        self.system_reset_button.setAccessibleName("系统复位")
        self.system_reset_button.setToolTip("系统复位")
        self.sw_version = VersionLabel("Xmdr-Tool V" + TOOL_VERSION)
        self.sw_version.setAccessibleName("软件版本")
        self.fw_version = VersionLabel("未连接")
        self.fw_version.setAccessibleName("固件版本")
        self.updates = UpdateService(self)
        self.updates.finished.connect(self.apply_releases)
        self.releases = {}
        self.firmware_version = None
        self.sw_notice = VersionNotice("Xmdr-Tool")
        self.fw_notice = VersionNotice("固件")
        for label, badge in ((self.sw_version, self.sw_notice), (self.fw_version, self.fw_notice)):
            pair = QHBoxLayout()
            pair.setSpacing(2)
            label.setCursor(Qt.CursorShape.PointingHandCursor)
            label.setToolTip("检查更新")
            label.requested.connect(self.check_updates)
            pair.addWidget(label)
            pair.addWidget(badge)
            controls.addLayout(pair)
            self._add_separator(controls)

        self.firmware_file = FirmwareFileEdit()
        controls.addWidget(self.firmware_file, 1)
        self.flash_but = IconButton("burn")
        self.flash_but.setFixedSize(32, 32)
        self.flash_but.setEnabled(False)
        self.flash_but.setAccessibleName("烧录固件")
        self.flash_but.setToolTip("设备进入 DFU 模式后，用 dfu-util 烧录所选固件")
        self.flash_but.clicked.connect(
            lambda: self.action_requested.emit("flash_firmware")
        )
        self.firmware_file.file_selected.connect(
            lambda _: self.flash_but.setEnabled(True)
        )
        controls.addWidget(self.flash_but)
        self._add_separator(controls)

        self.host_output = LineEdit()
        self.host_output.setReadOnly(True)
        self.host_output.setFixedHeight(32)
        self.host_output.setMinimumWidth(140)
        self.host_output.setPlaceholderText("上位机执行输出")
        self.host_output.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        style_console_line(self.host_output)
        self.host_output.setAccessibleName("日志终端")
        self.host_output.setToolTip("日志终端：上位机最新执行输出")
        controls.addWidget(self.host_output, 2)
        self._add_separator(controls)

        self.theme_toggle = IconButton("sun")
        self.theme_toggle.setFixedSize(32, 32)
        self.theme_toggle.clicked.connect(self._toggle_theme)
        from qfluentwidgets import qconfig
        qconfig.themeChangedFinished.connect(self._update_theme_hint)
        self._update_theme_hint()
        controls.addWidget(self.theme_toggle)
        status = QHBoxLayout()
        status.setSpacing(6)
        self.indicators = {}
        for key, hint, width in (
            ("voltage", "母线电压", 70),
            ("temperature", "设备温度", 62),
            ("state", "电机状态", 72),
        ):
            label = StrongBodyLabel("—")
            label.setToolTip(hint)
            label.setAccessibleName(hint)
            label.setFixedWidth(width)
            if key != "state":
                style(label, "number")
            status.addWidget(label)
            self.indicators[key] = label

        self.motor_output = {}
        for key, title, hint in (("current", "电流", "当前电流"), ("duty", "占空比", "输出占空比")):
            status.addWidget(CaptionLabel(title))
            value = StrongBodyLabel("—")
            style(value, "number")
            value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            value.setAccessibleName(hint)
            value.setFixedWidth(58)
            bar = ProgressBar(self.card)
            bar.setFixedHeight(4)
            bar.setRange(0, 1000)
            bar.setValue(0)
            bar.setAccessibleName(hint)
            bar.setMinimumWidth(12)
            status.addWidget(bar, 1)
            status.addWidget(value)
            self.motor_output[key] = (value, bar)

        self.error = self.warnings = "—"
        self.alert = StrongBodyLabel("—")
        self.alert.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.alert.setMinimumWidth(104)
        status.addWidget(self.alert, 1)
        self.reset_button = preview_button("清除错误")
        status.addWidget(self.reset_button)
        self.status_row = status
        self.system_reset_button.clicked.connect(
            lambda: self.action_requested.emit("system_reset")
        )
        self.reset_button.clicked.connect(
            lambda: self.action_requested.emit("core_reset")
        )
        content.addLayout(status)
        main.addWidget(self.card)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def attach_controls(self, controls):
        self.controls = controls
        zero = controls.action_buttons[1]
        zero.setEnabled(True)
        self.status_row.addWidget(zero)
        self.com_port.setFixedWidth(controls.mode_combo.width())
        self.status_row.setSpacing(controls.control_card.layout().spacing())
        self.status_row.addWidget(self.com_port)
        self.card.layout().addWidget(controls)
        self.fit_controls(self.window().height())

    def fit_controls(self, window_height):
        height = max(self.controls.minimumSizeHint().height(), min(520, window_height - 530))
        self.controls.setFixedHeight(height)

    @staticmethod
    def _add_separator(layout):
        layout.addSpacing(4)
        separator = VerticalSeparator()
        separator.setFixedHeight(20)
        layout.addWidget(separator)
        layout.addSpacing(4)

    def set_motor_output(self, current=None, duty=None, rated_current=None):
        current_ratio = 0.0
        if current is not None and rated_current is not None and rated_current > 0:
            current_ratio = abs(current) / rated_current
        for key, text, ratio in (
            ("current", f"{current:.2f} A" if current is not None else "—", current_ratio),
            ("duty", f"{duty:.1%}" if duty is not None else "—", duty or 0.0),
        ):
            value, bar = self.motor_output[key]
            if value.text() != text:
                value.setText(text)
            position = round(1000 * min(1.0, max(0.0, ratio)))
            if bar.value() != position:
                bar.setValue(position)

    def update_status(self, values):
        """由设备数据层回填状态值，values 的 key 对应 voltage 等固定字段。"""
        changed = False
        for key, value in values.items():
            display = str(value)
            if key in ("error", "warnings"):
                if getattr(self, key) != display:
                    setattr(self, key, display)
                    changed = True
            elif key in self.indicators:
                label = self.indicators[key]
                if label.text() != display:
                    label.setText(display)
            else:
                continue
            self.status_changed.emit(key, value)
        if changed:
            self._refresh_alert()

    def _refresh_alert(self):
        dark = isDarkTheme()
        if self.error not in ("—", "NONE", "0", ""):
            text = f"错误 · {self.error}"
            color = "#ff9393" if dark else "#b42318"
        elif self.warnings not in ("—", ""):
            text = f"警告 · {self.warnings}"
            color = "#ffcc75" if dark else "#945000"
        else:
            text, color = "—", None
        self.alert.setStyleSheet(f"color: {color};" if color else "")
        self.alert.setAccessibleName(text)
        self.alert.setToolTip(text)
        self.alert.setText(self.alert.fontMetrics().elidedText(text, Qt.TextElideMode.ElideRight, self.alert.width()))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.alert.accessibleName() != "—":
            self._refresh_alert()

    def set_host_text(self, text):
        """日志终端只保留当前一行输出。"""
        self.host_output.setText(str(text))
        self.host_output.setCursorPosition(0)

    def set_firmware_version(self, text, model=""):
        """固件版本由连接回包回填，断开时复位为占位符。"""
        self.fw_notice.product = model or "固件"
        self.fw_version.setText("未连接" if text == "—" else f"{model} V{text}".strip())
        self.firmware_version = text if text != "—" else None
        self.fw_notice.set_update(self.firmware_version, self.releases.get("fw"))

    def check_updates(self):
        self.updates.check(force=True)
        self.host_output.setText("正在检查更新…")
        self._manual_check = True

    def apply_releases(self, releases):
        self.releases = releases
        self.sw_notice.set_update(TOOL_VERSION, releases.get("tool"))
        self.fw_notice.set_update(self.firmware_version, releases.get("fw"))
        if getattr(self, "_manual_check", False):
            self._manual_check = False
            available = self.sw_notice.release or self.fw_notice.release
            self.host_output.setText("点击版本旁的 ! 查看更新" if available else
                                     "未发现新版本" if releases else "未获取到版本信息")

    def set_device_enabled(self, enabled):
        self.connect_but.setEnabled(enabled)
        for button in (self.system_reset_button, self.reset_button):
            button.setEnabled(enabled)

    def _update_theme_hint(self):
        hint = "切换为浅色主题" if isDarkTheme() else "切换为深色主题"
        self.theme_toggle.setIcon("sun" if isDarkTheme() else "moon")
        self.theme_toggle.setToolTip(hint)
        self.theme_toggle.setAccessibleName(hint)

    def _toggle_theme(self):
        setTheme(Theme.LIGHT if isDarkTheme() else Theme.DARK, save=False)
        self._update_theme_hint()
        self._refresh_alert()
