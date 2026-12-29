"""CAN 报文监听预留区。"""
from PySide6.QtWidgets import QHBoxLayout, QHeaderView
from qfluentwidgets import StrongBodyLabel, CaptionLabel, TableWidget
from app.ui_components import PlainCard
from app.xmdr_icons import IconButton


class CanMonitor(PlainCard):
    def __init__(self):
        super().__init__("CAN 信号检测")
        tools = QHBoxLayout()
        tools.addWidget(StrongBodyLabel("CAN 信号检测 / 报文监听"))
        tools.addStretch()
        tools.addWidget(CaptionLabel("待接入"))
        for name, label in (("filter", "过滤"), ("clear", "清空"), ("pause", "暂停")):
            button = IconButton(name)
            button.setToolTip(label + "（预留）")
            button.setAccessibleName(label)
            button.setEnabled(False)
            tools.addWidget(button)
        self.content.addLayout(tools)
        self.table = TableWidget(self)
        self.table.setColumnCount(5)
        self.table.setHorizontalHeaderLabels(["时间", "ID", "帧格式", "DLC", "数据"])
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.content.addWidget(self.table, 1)
