"""Fluent 下拉框，离屏时使用不依赖桌面窗口管理器的菜单。"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication
from qfluentwidgets import ComboBox as FluentComboBox, MenuAnimationType
from qfluentwidgets.components.widgets.combo_box import ComboBoxMenu


class _OffscreenComboMenu(ComboBoxMenu):
    def exec(self, pos, ani=True, aniType=MenuAnimationType.DROP_DOWN):
        # 离屏插件不支持弹窗置顶、键盘独占和动画遮罩。无动画也无需合成悬停事件。
        self.setWindowFlags(Qt.WindowType.Window | Qt.WindowType.FramelessWindowHint)
        return super().exec(pos, ani=False, aniType=MenuAnimationType.NONE)


class ComboBox(FluentComboBox):
    def _createComboMenu(self):
        if QApplication.platformName() == "offscreen":
            return _OffscreenComboMenu(self)
        return super()._createComboMenu()
