"""参数配置中心：协议驱动的参数卡片与固定校准栏。"""

from math import pi
from PySide6.QtCore import QRegularExpression, QSignalBlocker
from PySide6.QtGui import QRegularExpressionValidator
from qfluentwidgets import LineEdit
from app.combo_box import ComboBox
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QWidget, QHBoxLayout, QVBoxLayout, QStackedWidget, QButtonGroup
from qfluentwidgets import CaptionLabel, HorizontalSeparator, PushButton, StrongBodyLabel

from protocol import (
    CmdId, PARAMETERS, Pidx, PARAM_PROFILE as PROFILE, PARAM_INTERNAL,
    PARAM_IDENTITY,
)
from app.monitor_page import CanMonitor
from app.parameter_input import ParameterInput
from app.ripple import COEFFICIENTS, MAP_FIELDS
from app.terminal_page import TerminalPage
from app.calibration_card import CalibrationCard, CalibrationSpec
from app.ui_components import (
    ContentPage,
    ScrollCard,
    SurfaceCard,
    CompactComboBox,
    icon_action,
)

# ============================================================
# 参数页面分组：各小节先列左栏，再列右栏。
# 字段本身的名称/单位/默认值/选项/类型由 protocol 包提供。
# ============================================================
PHASE_R = (Pidx.PARAM_MOTOR_RU, Pidx.PARAM_MOTOR_RV, Pidx.PARAM_MOTOR_RW)
PHASE_FIELDS = (*PHASE_R, Pidx.PARAM_PHASE_R_ENABLE, Pidx.PARAM_MOTOR_RS)


def phase_report(values):
    spread = (max(values) - min(values)) / (sum(values) / 3)
    if spread > .100001:
        grade = "严重不平衡，请检查绕组、接线和驱动"
    elif spread > .030001:
        grade = "存在偏差，建议补偿，也可关闭运行"
    else:
        grade = "正常"
    return f"不平衡度 {spread:.2%} · {grade}"


CURRENT_PARAMS = (
    Pidx.PARAM_CLBW_COEF, Pidx.PARAM_DCLBW, Pidx.PARAM_DCLKP, Pidx.PARAM_DCLKI,
    Pidx.PARAM_CURRENT_FEEDFORWARD, Pidx.PARAM_QCLBW, Pidx.PARAM_QCLKP, Pidx.PARAM_QCLKI,
    Pidx.PARAM_CFALPHA,
)

MOTOR_SECTIONS = (
    ("基本信息", (
        Pidx.PARAM_MOTOR_POLEPAIRS,
        Pidx.PARAM_MOTOR_RATED_CURRENT, Pidx.PARAM_MOTOR_MAX_CURRENT, Pidx.PARAM_MOTOR_KV,
    )),
    ("电气参数", (
        Pidx.PARAM_MOTOR_RS, *PHASE_R, Pidx.PARAM_PHASE_R_ENABLE,
        Pidx.PARAM_MOTOR_LD, Pidx.PARAM_MOTOR_LQ, Pidx.PARAM_MOTOR_PSIF, Pidx.PARAM_MOTOR_KE,
    )),
    ("机械参数", (Pidx.PARAM_MOTOR_J, Pidx.PARAM_MOTOR_B)),
    ("电流环", CURRENT_PARAMS),
)

OBSERVER_SECTIONS = (
    ("转子编码器", (Pidx.PARAM_ROTOR_ENC, Pidx.PARAM_POSITIVE_DIR, Pidx.PARAM_THETA_OFFSET)),
    ("正交 Sin/Cos 参数", (
        Pidx.PARAM_SINCOS_RATIO, Pidx.PARAM_SIN_AMP, Pidx.PARAM_SIN_OFFSET,
        Pidx.PARAM_SINCOS_CROSS, Pidx.PARAM_COS_AMP, Pidx.PARAM_COS_OFFSET,
        Pidx.PARAM_SINCOS_FL,
    )),
    ("ABI 编码器参数", (Pidx.PARAM_ABI_COUNT, Pidx.PARAM_ABI_INDEX, Pidx.PARAM_ABI_FILTER)),
    ("无感观测器（HFI + SMO）", (
        Pidx.PARAM_SENSORLESS, Pidx.PARAM_SL_HFI_VOLT, Pidx.PARAM_SL_POL_VOLT, Pidx.PARAM_SL_HFI_BW,
        Pidx.PARAM_HFI_SMO_THRESHOLD, Pidx.PARAM_SL_BLEND_RATIO, Pidx.PARAM_SL_SMO_GAIN,
        Pidx.PARAM_SL_VERIFIED,
    )),
)

CONTROLLER_SECTIONS = (
    ("速度环与低速补偿", (
        Pidx.PARAM_VLKP, Pidx.PARAM_VLKI,
        Pidx.PARAM_VELOCITY_LIMIT, *MAP_FIELDS,
        Pidx.PARAM_VSCHED_ENABLE, Pidx.PARAM_VSCHED_RATIO,
        Pidx.PARAM_VSCHED_START, Pidx.PARAM_VSCHED_END,
    )),
    ("位置环与加减速", (
        Pidx.PARAM_POS_PIDMODE, Pidx.PARAM_PLKP,
        Pidx.PARAM_PLKI, Pidx.PARAM_PLKD,
        Pidx.PARAM_PLALPHA,
        Pidx.PARAM_ACCELERATION_LIMIT, Pidx.PARAM_DECELERATION_LIMIT,
    )),
    ("位置限制", (Pidx.PARAM_POS_LIMIT_MODE, Pidx.PARAM_POS_MIN_LIMIT, Pidx.PARAM_POS_MAX_LIMIT)),
    ("弱磁与增磁", (
        Pidx.PARAM_FW_ENABLE, Pidx.PARAM_FW_DUTY_THRESHOLD, Pidx.PARAM_FW_CURRENT_RATIO,
        Pidx.PARAM_BOOST_ENABLE, Pidx.PARAM_BOOST_RATIO,
        Pidx.PARAM_FWLKP, Pidx.PARAM_FWLKI, Pidx.PARAM_BOOST_FULL_SPEED, Pidx.PARAM_BOOST_EXIT_SPEED,
    )),
    ("MIT 模式", (
        Pidx.PARAM_MIT_KP, Pidx.PARAM_MIT_KPMAX, Pidx.PARAM_MIT_TMAX,
        Pidx.PARAM_MIT_KD, Pidx.PARAM_MIT_KDMAX,
    )),
)

COMMUNICATION_PARAMS = (
    Pidx.PARAM_CAN_RATE,
    Pidx.PARAM_CAN_ID,
    Pidx.PARAM_CAN_MODE,
)

PROTECTION_PAGES = (
    Pidx.PARAM_UNDERVOLTAGE_THRESHOLD,
    Pidx.PARAM_OVERVOLTAGE_THRESHOLD,
    Pidx.PARAM_OVERTEMP_THRESHOLD,
)

# 校准卡片配置：with_inputs 启用独立电流/速度输入，actions 为 (命令 ID, 按钮文字)。
# help_text 可以直接改成自己的说明，点击 info 按钮弹窗显示。
CALIBRATIONS = {
    "motor": CalibrationSpec(
        scope="电机校准",
        with_inputs=True,
        actions=((CmdId.CMD_RL_TUNNING, "RL校准"),),
        help_text=(
            "-------RL 校准-------\n"
            "无需编码器：依次沿 U/V/W 三相平滑对准并做直流阶梯测阻（输出 Rs 与三相电阻 Ru/Rv/Rw 及不平衡度判定，>10% 拒绝应用），"
            "再测等效电感 L0 并附加 8 ms 静止高频凸极探测分离 Ld/Lq，合格后自动更新电机参数与电流环增益。\n"
            "校准电流不能超过电机额定电流。测量完成后固件记录本次 RL 已校准，后续点击观测器或 PSIF 校准不会重复触发 RL。\n"
            "完成后核对读回的参数，再保存到设备。"
        ),
    ),
    "observer": CalibrationSpec(
        scope="观测器校准",
        with_inputs=True,
        actions=((CmdId.CMD_OBS_TUNNING, "观测器校准"),),
        help_text=(
            "所有模式均检查无感校准条件。纯无感直接进行静止 HFI 与极性脉冲试测。\n"
            "有编码器时先拟合方向和零偏，Sin/Cos 还会拟合波形与倍率。停转后自动试测无感参数。\n"
            "凸极性或试测裕度不足时保留原无感参数，分别报告两项结果。试测可能产生轻微动作。\n"
            "使用编码器校准前请确保空载可自由旋转、已核对极对数并完成 RL/电流环配置；由固件以 10 rad/s 电角速度扫描，校准电流（A）为 d 轴励磁目标，不能超过额定电流。"
        ),
    ),
}


class ConfigPage(ContentPage):
    def __init__(self):
        super().__init__("config_page")
        self._adaptive_psif = False
        self._shaft_psif = False
        self.stack = QStackedWidget()
        self.tabs = {}
        self.page_buttons = {}
        self.navigation = QButtonGroup(self)
        self.body_scroll, viewport = self.add_scroll("config_body")
        viewport.setAlignment(Qt.AlignmentFlag(0))
        viewport.addWidget(self.stack, 1)
        self.main_layout.addWidget(self.body_scroll, 1)

        self.action_panel = SurfaceCard()
        self.action_panel.setFixedWidth(60)
        actions = QVBoxLayout(self.action_panel)
        actions.setContentsMargins(12, 7, 12, 12)
        actions.setSpacing(4)
        self.config_file = CompactComboBox()
        self.config_file.addItem("默认配置")
        self.config_file.setAccessibleName("配置文件")
        self.config_file.setToolTip("配置文件：" + self.config_file.currentText())
        self.config_file.currentTextChanged.connect(
            lambda text: self.config_file.setToolTip("配置文件：" + text)
        )
        actions.addWidget(self.divider())
        self.action_buttons = []
        for icon, text in (
            ("folder", "加载配置"), ("save_as", "另存配置"), ("delete", "删除配置"),
            ("read", "读取参数"), ("write", "写入参数"),
            ("flash", "保存参数"), ("restore", "恢复默认参数"),
        ):
            self.action_buttons.append(icon_action(icon, text))
        for button in self.action_buttons[3:]:
            actions.addWidget(button)
        actions.addWidget(self.divider())
        self.rail, rail_layout = self.add_scroll("actions")
        self.rail.setFixedWidth(64)
        rail_layout.setAlignment(Qt.AlignmentFlag(0))
        rail_layout.addWidget(self.action_panel, 1)
        self._build_motor()
        self._build_observer()
        self._build_controller()
        self._build_communication()
        self._build_protection()
        self._build_calibration()
        self.terminal_page = TerminalPage()
        self.terminal_page.main_layout.setContentsMargins(0, 0, 0, 0)
        self.add_tab("log", "日志", "log", self.terminal_page)
        self.stack.currentChanged.connect(self._sync_navigation)
        self._sync_navigation(self.stack.currentIndex())
        actions.addWidget(self.divider())
        actions.addWidget(self.config_file)
        for button in self.action_buttons[:3]:
            actions.addWidget(button)
        self.bind_parameters()
        verified = self.parameters[Pidx.PARAM_SL_VERIFIED]
        verified.set_read_only(True)
        verified.hide()
        self.sl_status.setToolTip("1 表示 HFI 和极性试测已通过。0 时禁止双模自动接管。")
        for key in PHASE_FIELDS:
            self.parameters[key].value_changed.connect(self._update_phase_status)
        self._update_phase_status()
        self.parameters[Pidx.PARAM_MOTOR_POLEPAIRS].value_changed.connect(self._update_psif_speed)
        self._update_psif_speed()
        for button, action in zip(
            self.action_buttons,
            (
                "load_config",
                "save_config_as",
                "delete_config",
                "read_parameters",
                "write_parameters",
                "save_to_device",
                "restore_defaults",
            ),
        ):
            if action == "write_parameters":
                self.write_all_button = button
            self.bind_action(button, action, lambda: self.config_file.currentText())
        for card in self.findChildren(CalibrationCard):
            card.action_requested.connect(self.action_requested)

    @staticmethod
    def divider():
        line = HorizontalSeparator()
        line.setFixedHeight(5)
        return line

    def _sync_navigation(self, index):
        self.navigation.button(index).setChecked(True)

    def add_tab(self, route, title, icon, page=None):
        if page is None:
            page = QWidget()
            page.setObjectName(route)
            QVBoxLayout(page).setContentsMargins(0, 0, 0, 0)
        self.tabs[route] = page
        index = self.stack.addWidget(page)
        button = icon_action(icon, title)
        button.setCheckable(True)
        self.navigation.addButton(button, index)
        self.action_panel.layout().addWidget(button)
        self.page_buttons[route] = button
        button.clicked.connect(lambda: self.stack.setCurrentWidget(page))
        return page.layout()

    def _update_phase_status(self, *_):
        try:
            values = [self.get_parameter(key) for key in PHASE_R]
            mean = sum(values) / 3
            enabled = self.get_parameter(Pidx.PARAM_PHASE_R_ENABLE)
            if not any(values):
                text = "尚无三相数据，请执行 RL 校准 · 补偿未生效"
            elif min(values) <= 0:
                text = "三相电阻必须均为正值 · 补偿未生效"
            else:
                text = phase_report(values)
                if max(values)-min(values) > .100001*mean:
                    text += " · 补偿不可用"
                elif abs(mean-self.get_parameter(Pidx.PARAM_MOTOR_RS)) > .001*mean:
                    text += " · 均值与 Rs 不符，补偿不可用"
                else:
                    text += " · 补偿" + ("开启" if enabled else "关闭")
        except (ValueError, TypeError, OverflowError):
            text = "请核对三相电阻和 Rs"
        self.phase_status.setText(text)
        self.phase_status.setVisible(not text.startswith("尚无"))

    def set_parameter(self, param_id, value):
        super().set_parameter(param_id, value)
        self._refresh_parameter_status(param_id, value)

    def _refresh_parameter_status(self, param_id, value):
        if param_id == Pidx.PARAM_SL_VERIFIED:
            self.sl_status.setText("无感自检 · " + ("已通过" if int(value) == 1 else "未通过"))
        if param_id in PHASE_FIELDS:
            self._update_phase_status()

    def set_protocol_parameter(self, protocol_id, value):
        updated = super().set_protocol_parameter(protocol_id, value)
        self._refresh_parameter_status(protocol_id, value)
        if protocol_id == Pidx.PARAM_MOTOR_POLEPAIRS:
            self._update_psif_speed()
        return updated

    def set_adaptive_psif(self, enabled, shaft=False):
        self._adaptive_psif = enabled
        self._shaft_psif = shaft
        self._update_psif_speed()

    def _update_psif_speed(self, *_):
        try:
            poles = self.parameters[Pidx.PARAM_MOTOR_POLEPAIRS].value()
            if not poles or poles <= 0:
                raise ValueError
            effective = poles if self._shaft_psif else max(7, poles)
            maximum = min(315, 200 * effective / 7) if self._adaptive_psif else 315
            rpm = maximum / poles * 30 / pi
            text = f"按页面极对数估算，转子最高目标约 {rpm:.0f} rpm。校准不受控制页速度限幅约束。"
        except (ValueError, TypeError):
            text = "自动扫速 · 请先读取转子极对数"
        self.motor_calibration.psif_button.setToolTip(self._psif_hint + "\n" + text)

    def set_write_busy(self, busy):
        self.write_all_button.setEnabled(not busy)
        for parameter in self.parameters.values():
            parameter.write_button.setEnabled(not busy)

    def set_config_files(self, names, current=None):
        self.config_file.clear()
        self.config_file.addItems(list(names))
        if current is not None:
            self.config_file.setCurrentText(current)

    def _profile_edit(self, text):
        raw = text.encode("ascii").ljust(12, bytes(1))
        for i, key in enumerate(PROFILE):
            field = self.parameters[key]
            with QSignalBlocker(field.editor):
                field.set_value(int.from_bytes(raw[4*i:4*i+4], "little"))

    def _profile_read(self, *_):
        raw = b"".join(self.parameters[key].value().to_bytes(4, "little") for key in PROFILE)
        with QSignalBlocker(self.profile):
            self.profile.setText(raw.rstrip(bytes(1)).decode("ascii", "replace"))

    @staticmethod
    def parameters_hint(card, key, text):
        card.parameters[PARAMETERS[key].name].label.setToolTip(text)

    def _build_motor(self):
        layout = self.add_tab("motor", "电机配置", "motor")
        self.motor_scroll = ScrollCard("电机参数")
        profile_row = QWidget()
        row = QHBoxLayout(profile_row)
        row.setContentsMargins(0, 0, 0, 0)
        from app.design_tokens import style
        title = StrongBodyLabel("参数代号")
        title.setFixedWidth(ParameterInput.DEFAULT_LABEL_WIDTH)
        row.setSpacing(6)
        row.addWidget(title)
        self.profile = LineEdit()
        self.profile.setAccessibleName("参数代号")
        self.profile.setPlaceholderText("M3508-A")
        self.profile.setMaxLength(12)
        self.profile.setValidator(QRegularExpressionValidator(QRegularExpression("[A-Za-z0-9_.-]{0,12}"), self.profile))
        self.profile.setToolTip("最多 12 位英文字母、数字、点、下划线或短横线。写入全部后可保存到设备。")
        style(self.profile, "field")
        row.addWidget(self.profile, 1)
        row.addSpacing(108)
        self.motor_scroll.add_protocol_fields(*PROFILE, hidden=PARAM_IDENTITY)
        for key in PROFILE:
            field = self.motor_scroll.parameters[PARAMETERS[key].name]
            field.hide()
            field.editor.textChanged.connect(self._profile_read)
        self.profile.textChanged.connect(self._profile_edit)
        for title, params in MOTOR_SECTIONS:
            self.motor_scroll.add_section(title)
            self.motor_scroll.add_protocol_fields(
                *params, hidden=PARAM_INTERNAL, first=profile_row if title == "基本信息" else None)
        self.phase_status = CaptionLabel()
        self.phase_status.setWordWrap(True)
        self.motor_scroll.content.addWidget(self.phase_status)
        layout.addWidget(self.motor_scroll, 1)

    def _build_calibration(self):
        motor, observer = CALIBRATIONS["motor"], CALIBRATIONS["observer"]
        self.motor_calibration = CalibrationCard(CalibrationSpec(
            scope="校准", with_inputs=True,
            actions=(motor.actions[0], *observer.actions,
                     ("psif_start", "PSIF校准"), ("controller", "控制器校准")),
            help_text=motor.help_text + "\n\n观测器校准\n" + observer.help_text +
                      "\n\n自动依赖推进：上位机会记录本次连接已完成的校准（RL / 观测器 / PSIF），固件各校准命令保持独立。"
                      "直接点击观测器校准时，若本次尚未校准 RL 会自动先完成 RL 再接续观测器；直接点击 PSIF 校准时，若 RL 或观测器尚未校准会按依赖依次自动推进，已完成项不会重复执行。\n\n"
                      "PSIF 磁链校准（USB）\n"
                      "0.3.8 起支持已标定的正交 Sin/Cos 信号和 SPI 编码器。请核对转子极对数，保持转子空载、轴端净空，期间保持 USB 连接。"
                      "固件 0.3.2 起，成功后同时更新 RAM 中的磁链和转矩常数 Kt（覆盖原值）。核对后手动保存。",
        ))
        self._psif_hint = self.motor_calibration.psif_button.toolTip()
        self.main_layout.addWidget(self.motor_calibration)

    def _confirm_encoder(self):
        from qfluentwidgets import MessageBox
        dialog = MessageBox("切换转子编码器？",
                            "PA6/PA7 与 SPI 共用，换线前断电。接有模拟信号时禁止切到 SPI。切换后请重新校准。",
                            self.window())
        dialog.yesButton.setText("确认切换")
        return dialog.exec()

    def _build_observer(self):
        layout = self.add_tab("observer", "观测器", "eye")
        self.observer_card = ScrollCard("观测器")
        self.sl_status = StrongBodyLabel("无感自检 · 未读取")
        for title, params in OBSERVER_SECTIONS:
            self.observer_card.add_section(title, self.sl_status if Pidx.PARAM_SL_VERIFIED in params else None)
            self.observer_card.add_protocol_fields(
                *params, hidden=(Pidx.PARAM_SINCOS_FL, Pidx.PARAM_SL_VERIFIED))
        self.observer_card.parameters[PARAMETERS[Pidx.PARAM_ROTOR_ENC].name].confirm_change = self._confirm_encoder
        layout.addWidget(self.observer_card, 1)

    def _build_controller(self):
        layout = self.add_tab("controller", "控制器", "pid")
        self.controller_card = card = ScrollCard("控制器")
        for title, params in CONTROLLER_SECTIONS:
            card.add_section(title)
            card.add_protocol_fields(*params, hidden=PARAM_INTERNAL.union(COEFFICIENTS))
        self.parameters_hint(card, Pidx.PARAM_BOOST_ENABLE, "低速增磁仅用于速度模式，弱磁优先。")
        self.parameters_hint(card, Pidx.PARAM_VSCHED_ENABLE, "切换后请应用设置、重新整定并回读 PI。")
        self.parameters_hint(card, Pidx.PARAM_RIPPLE_ENABLE, "更换电机或编码器前请清零两组补偿并关闭。")
        for protocol_id in (Pidx.PARAM_POS_MIN_LIMIT, Pidx.PARAM_POS_MAX_LIMIT):
            parameter = card.parameters[PARAMETERS[protocol_id].name]
            button = PushButton("取当前位置", parameter)
            button.setProperty("deviceAction", True)
            button.setAccessibleName(f"取当前位置作为{PARAMETERS[protocol_id].name}")
            parameter.layout().addWidget(button)
            self.bind_action(button, "capture_position_limit", {"id": protocol_id})
        layout.addWidget(card, 1)

    def _build_communication(self):
        layout = self.add_tab("communication", "通信", "bus")
        columns = QHBoxLayout()
        columns.setSpacing(22)
        layout.addLayout(columns)
        self.can_card = ScrollCard("CAN")
        self.can_card.content.addWidget(StrongBodyLabel("CAN 配置"))
        row = QHBoxLayout()
        frame_label = StrongBodyLabel("CAN 帧格式")
        frame_label.setFixedWidth(ParameterInput.DEFAULT_LABEL_WIDTH)
        row.setSpacing(6)
        row.addWidget(frame_label)
        self.can_format = ComboBox()
        self.can_format.setAccessibleName("CAN 帧格式")
        self.can_format.addItems(["经典 CAN", "CAN FD（预留）"])
        self.can_format.setToolTip("CAN FD 仅保存为本地预设，设备仍使用经典 CAN。")
        row.addWidget(self.can_format, 1)
        self.can_card.content.addLayout(row)
        self.can_data_rate = ComboBox()
        self.can_data_rate.setAccessibleName("数据段波特率")
        for rate in (1, 2, 4, 5, 8):
            self.can_data_rate.addItem(f"{rate} Mbit/s", userData=rate * 1000000)
        self.can_data_rate.setCurrentIndex(1)
        data_row = QWidget()
        data_layout = QHBoxLayout(data_row)
        data_layout.setContentsMargins(0, 0, 0, 0)
        rate_label = StrongBodyLabel("数据段波特率（预留）")
        rate_label.setFixedWidth(ParameterInput.DEFAULT_LABEL_WIDTH)
        data_layout.setSpacing(6)
        data_layout.addWidget(rate_label)
        data_layout.addWidget(self.can_data_rate, 1)
        self.can_card.content.addWidget(data_row)
        data_row.hide()
        self.can_format.currentIndexChanged.connect(lambda index: data_row.setVisible(index == 1))
        self.can_card.add_protocol_fields(*COMMUNICATION_PARAMS, columns=1)
        self.parameters_hint(self.can_card, Pidx.PARAM_CAN_ID, "节点 ID 为 0～15，同一总线不可重复。ID 和波特率保存重启后生效。")
        columns.addWidget(self.can_card, 1)
        self.can_monitor = CanMonitor()
        columns.addWidget(self.can_monitor, 1)

    def _build_protection(self):
        layout = self.add_tab("protection", "保护", "shield")
        self.protection_scroll = ScrollCard("保护")
        self.protection_scroll.add_section("电压与温度保护")
        self.protection_scroll.add_protocol_fields(*PROTECTION_PAGES)
        layout.addWidget(self.protection_scroll, 1)
