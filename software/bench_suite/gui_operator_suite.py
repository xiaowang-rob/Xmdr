"""V4b operator acceptance. Default transport is entirely in memory."""
import argparse
import math
import os
import struct
import sys
import time
import traceback
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bench_suite import BenchReportWriter, load_motor_profile
from PySide6.QtCore import QPoint, QTimer
from PySide6.QtWidgets import QApplication, QAbstractButton, QLabel
from qfluentwidgets import MessageBox
from app.main_window import MainWindow
from app.dialogs import TextInputDialog
from app.services import device_service, payload_codec as codec
from app.services.serial_service import SerialService, build_usb_packet
from protocol import (CmdId as C, Didx as D, Pidx as P, PARAMETERS,
                      eFeedBack, eCalibrationResult, eMotorState as M, eFault)

ACK = bytes([eFeedBack.FB_EXECUTE])
IDLE = M.MOTOR_IDLE
MODES = ["开环模式", "电流模式", "速度模式", "位置模式", "MIT"]
CHANNELS = (D.DATA_CURRENT, D.DATA_VELOCITY, D.DATA_POSITION)


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


class GuardedSerial(SerialService):
    """Only the current UI action may enqueue its prevalidated control packet."""
    def __init__(self, parent, live=False):
        self.live = live
        self.writing = ()
        self.cal_cmds = set()
        self.expected = None
        self.sent = []
        self.errors = []
        super().__init__(parent)
        self._auto_connect = False
        self.error.connect(self.errors.append)

    def scan_ports(self):
        self._auto_connect = False
        super().scan_ports()

    def reset_auto_connect(self):
        self._auto_connect = False

    def send(self, cmd_id, payload=b"", **kwargs):
        packet = (cmd_id, bytes(payload))
        allowed = cmd_id in (C.CMD_CONNECT, C.CMD_PARAM_READ)
        if self.live or isinstance(self, StatefulMockSerial):
            allowed |= cmd_id in (C.CMD_DISABLE, C.CMD_DATA_STREAM_SET)
            if packet == self.expected:
                allowed = True
                self.expected = None
            if cmd_id == C.CMD_PSIF_TUNNING and payload == b"\xb6\x00":
                allowed = True
            if packet in self.writing:
                allowed = True
            if self.live and cmd_id in self.cal_cmds:
                allowed = True
        if not allowed:
            self.errors.append(f"拒绝未授权命令 {cmd_id}")
            return False
        if super().send(cmd_id, payload, **kwargs):
            self.sent.append(packet)
            return True
        return False


class StatefulMockSerial(GuardedSerial):
    """No scan worker, reader or writer. Pump queued requests between Qt events."""
    def __init__(self, parent):
        super().__init__(parent)
        self.scan_timer.stop()
        self.monitor_timer.stop()
        self.flash = {i: meta.default for i, meta in PARAMETERS.items()}
        self.state, self.fault = IDLE, 0
        self.channels = ()
        self.seq = 0
        self.feedback = dict.fromkeys(CHANNELS, 0.)
        self.sub = 0

    @property
    def is_usb(self):
        return True

    def scan_ports(self):
        self.request_scan()

    def connect_to(self, entry):
        raise RuntimeError("离线传输禁止打开物理端口")

    def request_scan(self):
        self.ports_changed.emit([dict(device="mock", transport="usb", type="Xmdr-S APP",
                                      display="Mock USB · Xmdr-S")])

    def request_open(self, entry):
        self.ram = self.flash.copy()
        self._ready = False
        self.is_connected = True
        self.connected.emit(entry)
        self.send(C.CMD_CONNECT, b"\x01")

    def request_close(self, reason):
        self.is_connected = self._ready = False
        self.channels = ()
        self.disconnected.emit(reason)

    def disconnect_port(self, reason="退出"):
        if self.is_connected:
            self.request_close(reason)

    def receive(self, command, payload):
        for cmd, body in self._usb_parser.feed(build_usb_packet(command, payload)):
            self._dispatch_frame(cmd, body)

    def pump(self):
        while self.is_connected and not self._send_queue.empty():
            cmd, body = self._send_queue.get_nowait()
            self.receive(cmd, self.reply(cmd, body))
        if not self.is_connected:
            return
        self.receive(C.CMD_HEARTBEAT, codec.pack_heartbeat([self.state, self.fault, 24, 30, 28]))
        if self.channels:
            for _ in range(4):
                pair = bytearray()
                for _ in range(2):
                    self.seq += 1
                    values = [self.feedback[k] for k in self.channels]
                    pair.extend(codec.pack_data_stream(self.channels, values))
                    pair.extend(struct.pack("<II", self.seq, self.seq // 2))
                self.receive(C.CMD_DATA_STREAM, bytes(pair))

    def reply(self, cmd, b):
        success = ACK + bytes([eCalibrationResult.CAL_OK])
        if cmd == C.CMD_CONNECT:
            return struct.pack("<III", 0x311, 0x100, 0x200)
        if cmd == C.CMD_PARAM_READ:
            return codec.pack_param(PARAMETERS[b[0]], self.ram[b[0]])
        if cmd == C.CMD_PARAM_WRITE:
            if len(b) > 1:
                meta, value = codec.unpack_param(b)
                self.ram[meta.id] = value
        elif cmd == C.CMD_PARAM_SAVE:
            self.flash = self.ram.copy()
        elif cmd == C.CMD_DATA_ASK:
            return bytes([self.state])
        elif cmd == C.CMD_RL_TUNNING:
            phases = (.101, .102, .103)
            self.ram.update({P.PARAM_MOTOR_RS: .102, P.PARAM_MOTOR_LD: .00003,
                             P.PARAM_MOTOR_LQ: .000032, P.PARAM_MOTOR_RU: phases[0],
                             P.PARAM_MOTOR_RV: phases[1], P.PARAM_MOTOR_RW: phases[2]})
            return success + struct.pack("<3f", *phases)
        elif cmd == C.CMD_OBS_TUNNING:
            self.ram[P.PARAM_THETA_OFFSET] = .1
            return success
        elif cmd == C.CMD_PSIF_TUNNING:
            self.ram[P.PARAM_MOTOR_PSIF] = .003
            self.ram[P.PARAM_MOTOR_KE] = .0315
            return struct.pack("<8B10f", ACK[0], 182, 0, 0, 9, 1, 4, 0,
                               .003, 0, 0, 50, 0, .2, 24, 0, 0, 0)
        elif cmd == C.CMD_DATA_STREAM_SET:
            self.channels = tuple(b[1:1+b[0]])
        elif cmd == C.CMD_CTRL_CONFIG:
            self.state, self.sub = b[:2]
        elif cmd == C.CMD_DISABLE:
            self.state = IDLE
            self.feedback[D.DATA_CURRENT] = self.feedback[D.DATA_VELOCITY] = 0.
        elif cmd == C.CMD_CORE_NRST:
            self.fault = 0
        elif cmd == C.CMD_SET_ZERO_POS:
            self.feedback[D.DATA_POSITION] = 0.
        elif cmd == C.CMD_OPENLOOP_CTRL:
            self.feedback[D.DATA_VELOCITY if self.sub else D.DATA_POSITION] = struct.unpack("<Hf", b)[1]
        elif cmd == C.CMD_MIT_CTRL:
            self.feedback[D.DATA_POSITION] = int.from_bytes(b[:3], "little", signed=True) / 2**18
        else:
            channel = {C.CMD_CUR_TAU_CTRL: D.DATA_CURRENT, C.CMD_PID_VEL_CTRL: D.DATA_VELOCITY,
                       C.CMD_PID_POS_CTRL: D.DATA_POSITION}[cmd]
            self.feedback[channel] = struct.unpack("<f", b)[0]
        return ACK


class Operator:
    def __init__(self, args):
        self.args = args
        self.p = load_motor_profile(args.motor)
        self.mock = not (args.live_motor or args.probe_only)
        self.report = BenchReportWriter("gui_operator", args.report_root)
        self.controls = set()
        self.stage = "U0"
        self.start = time.monotonic()
        self.heartbeat = None
        self.deadline = None
        self.qt_errors = []
        self.values = {}
        self.logs = []
        self.replies = {}
        self.serial = None
        self.window = None

    def frame(self, cmd, body):
        self.replies[cmd] = body
        if cmd == C.CMD_HEARTBEAT:
            self.heartbeat = codec.unpack_heartbeat(body)[:2]
        elif cmd == C.CMD_PARAM_READ:
            meta, value = codec.unpack_param(body)
            self.values[meta.id] = value

    def wait(self, ready=lambda: True, timeout=3):
        end = time.monotonic() + timeout
        while True:
            if self.mock:
                self.serial.pump()
            self.app.processEvents()
            if self.qt_errors:
                raise RuntimeError(self.qt_errors.pop(0))
            if self.serial.errors:
                raise RuntimeError(self.serial.errors.pop(0))
            now = time.monotonic()
            if self.deadline and (not self.s._connected or now >= self.deadline or
                                  self.heartbeat and self.heartbeat[1]):
                raise RuntimeError("激励超时或设备故障")
            if ready():
                return
            if now >= end:
                raise TimeoutError(self.top.host_output.text() + str(self.logs[-2:]))
            time.sleep(.003)

    def click(self, button):
        check(button.isEnabled() and button.isVisible(), f"按钮不可操作 {button.text()} {button.toolTip()}")
        self.controls.add(button)
        button.click()

    def select(self, combo, index):
        check(index >= 0 and combo.isEnabled() and combo.isVisible(), combo.accessibleName())
        self.controls.add(combo)
        combo.setCurrentIndex(index)
        check(combo.currentIndex() == index, "选择未生效")

    def enter(self, widget, value):
        self.controls.add(widget)
        widget.setText(str(value))

    def step(self, title, status="PASS", detail="", **metrics):
        sid = f"{self.stage}-{len(self.report.steps)+1:02d}"
        png = None
        if not self.args.no_screenshots and status == "PASS":
            png = sid + ".png"
            check(self.window.grab().save(str(self.report.run_dir / png)), "截图失败")
        self.report.record_step(sid, title, self.stage, status, time.monotonic()-self.start,
                                detail, metrics, png)
        self.start = time.monotonic()

    def connect(self):
        combo = self.top.com_port
        self.wait(lambda: isinstance(combo.currentData(), dict), 6)
        port = (self.args.port or "").lower() if not self.mock else "mock"
        choices = [i for i in range(combo.count()) if not port or
                   combo.itemData(i)["device"].lower() == port or
                   port == "usb" and combo.itemData(i).get("transport") == "usb"]
        check(len(choices) == 1, "请通过 --port 唯一指定设备")
        self.select(combo, choices[0])
        self.heartbeat = None
        self.click(self.top.connect_but)
        self.wait(lambda: self.s._connected and self.heartbeat is not None, 6)
        text = self.top.fw_version.text()
        check(self.s._device_model and self.s._device_model in text and
              self.top.firmware_version in text, "型号或版本未回填")
        self.step("连接与握手", version=text)

    def read_all(self):
        self.values.clear()
        self.click(self.cfg.action_buttons[3])
        expected = set(self.s._reads)
        self.wait(lambda: not self.s._reads, 30)
        check(expected and expected <= self.values.keys(), "参数未读全")
        self.step("读取全部参数", count=len(expected))

    def layout(self):
        c = self.c
        combo = c.mode_combo
        check([combo.itemText(i) for i in range(combo.count())] == MODES, "模式列表")
        a, b, d, e = [w.mapTo(self.window, QPoint()) for w in
                      (combo, c.enable_button, c.selectors, c.action_buttons[0])]
        check(abs(a.y()-b.y()) <= 5 and abs(d.y()-e.y()) <= 5 and a.y() < d.y()
              and a.x() < b.x() and d.x() < e.x(), f"控制行位置 {a,b,d,e}")
        for w in (combo, c.enable_button, c.action_buttons[0], c.selectors):
            check(w.isVisible() and w.isEnabled(), "控制行不可用")
        for w in self.top.findChildren(QAbstractButton):
            check("展开" not in w.text()+w.toolTip() and
                  (c.control_card.isAncestorOf(w) or w.text() not in ("使能", "释放电机")),
                  "顶栏重复控件")

    def u0(self):
        self.layout()
        screen = self.window.screen().availableGeometry()
        expected_size = (min(1440, screen.width()), min(960, screen.height()))
        self.wait(lambda: self.window.size().toTuple() == expected_size, 2)
        size = self.window.size().toTuple()
        check(size == expected_size, str(size))
        check(self.top.fw_version.text() == "未连接", "冷启动连接异常")
        self.step("V4b 冷启动与双行控制布局", size=size, modes=MODES)
        self.connect()
        self.read_all()
        if self.args.stage not in ("U0", "all") and not self.args.probe_only:
            return
        field = self.cfg.parameters[P.PARAM_MOTOR_POLEPAIRS]
        before = field.value()

        show_dialog = TextInputDialog.exec

        def save(dialog):
            self.enter(dialog.edit, "bench")
            self.controls.add(dialog.yesButton)
            QTimer.singleShot(0, dialog.yesButton.click)
            return show_dialog(dialog)

        with patch.object(TextInputDialog, "exec", save):
            self.click(self.cfg.action_buttons[1])
        path = self.s.config_store.path("bench")
        original = path.read_bytes()
        self.enter(field.editor, 1 if before != 1 else 2)
        self.select(self.cfg.config_file, self.cfg.config_file.findText("bench"))
        self.click(self.cfg.action_buttons[0])
        check(field.value() == before and original == path.read_bytes(), "预设回读不一致")
        self.step("隔离预设另存与加载")

    def page(self, name):
        self.click(self.cfg.page_buttons[name])
        self.wait(lambda: self.cfg.stack.currentWidget() == self.cfg.tabs[name])

    def command(self, button, cmd, body=b""):
        check(self.mock or self.args.live_motor, "未授权实机动作")
        n = len(self.serial.sent)
        self.serial.expected = (cmd, body)
        try:
            self.click(button)
            check((cmd, body) in self.serial.sent[n:], f"未发送预期命令 {cmd}")
        finally:
            self.serial.expected = None

    @contextmanager
    def active(self, timeout_s=None):
        check(self.mock or self.args.live_motor, "禁止实机激励")
        self.heartbeat = None
        self.wait(lambda: self.heartbeat is not None)
        check(tuple(self.heartbeat) == (IDLE, 0), "设备非释放态或有故障")
        self.deadline = time.monotonic() + (self.p.safe_step_duration_s if timeout_s is None else timeout_s)
        self.serial.release_on_close = True
        try:
            yield
        finally:
            self.deadline = None
            self.heartbeat = None
            n = len(self.serial.sent)
            self.serial.release_on_close = True
            self.click(self.c.action_buttons[0])
            check((C.CMD_DISABLE, b"") in self.serial.sent[n:], "释放未入队")
            self.wait(lambda: self.heartbeat is not None and self.heartbeat[0] == IDLE)
            check(not self.heartbeat[1], "释放后仍有故障")

    def write(self, key, value):
        field = self.cfg.parameters[key]
        if key == P.PARAM_ROTOR_ENC:
            if self.mock or self.args.allow_encoder_change:
                with patch.object(MessageBox, "exec", return_value=True):
                    self.select(field.editor, field.editor.findData(value))
            else:
                self.select(field.editor, field.editor.findData(value))
        elif hasattr(field.editor, "findData"):
            self.select(field.editor, field.editor.findData(value))
        else:
            self.enter(field.editor, value)
        raw = codec.pack_param(PARAMETERS[key], value)
        self.serial.writing = ((C.CMD_DATA_ASK, bytes([D.DATA_MOTOR_STATE])),
                               (C.CMD_PARAM_WRITE, raw),
                               (C.CMD_PARAM_WRITE, codec.special_request("CMD_PARAM_WRITE", "apply")))
        n = len(self.serial.sent)
        try:
            self.click(field.write_button)
            self.wait(lambda: not self.s._write_steps and not self.s._reads)
            check(self.serial.writing[-1] in self.serial.sent[n:] and not self.s._pending_params,
                  "参数应用未确认")
        finally:
            self.serial.writing = ()
        self.values.pop(key, None)
        self.click(field.read_button)
        self.wait(lambda: key in self.values and not self.s._reads)
        check(math.isclose(field.value(), value, rel_tol=1e-6) and
              math.isclose(self.values[key], value, rel_tol=1e-6), "单参数核对失败")

    def u1(self):
        self.stage = "U1"
        cfg, p = self.cfg, self.p
        self.page("motor")
        coords = [cfg.parameters[i].mapTo(self.window, QPoint()) for i in
                  (P.PARAM_MOTOR_RS, P.PARAM_MOTOR_RU, P.PARAM_MOTOR_LD, P.PARAM_MOTOR_LQ)]
        a, b, c, d = coords
        check(a.x() == b.x() < c.x() == d.x() and a.y() < b.y() and c.y() < d.y(), str(coords))
        enc = cfg.parameters[P.PARAM_ROTOR_ENC].editor
        options = [enc.itemText(i) for i in range(enc.count())]
        check([enc.itemData(i) for i in range(enc.count())] == [0, 1, 5, 4, 3, 6, 7] and
              all(text.startswith(prefix) for text, prefix in zip(options, (
                  "禁用", "内置", "正交", "ABI", "MT6816", "MT6835", "AS5047"))), str(options))
        self.step("双列参数与编码器顺序", options=options)
        if not self.mock and self.heartbeat and self.heartbeat[0] == IDLE and self.heartbeat[1]:
            self.command(self.top.reset_button, C.CMD_CORE_NRST)
            self.wait(lambda: tuple(self.heartbeat) == (IDLE, 0))
            self.step("清除锁存故障", cleared=True)
        check(tuple(self.heartbeat) == (IDLE, 0), "参数操作前须释放")
        if not self.mock and not self.args.allow_encoder_change:
            check(self.values[P.PARAM_ROTOR_ENC] == p.rotor_encoder,
                  "编码器与档案不符，请断电核实 PA6/PA7 接线及配置")
        cur_max = float(self.values.get(P.PARAM_MOTOR_MAX_CURRENT) or 0.0)
        current_writes = (
            ((P.PARAM_MOTOR_MAX_CURRENT, p.max_current_a),
             (P.PARAM_MOTOR_RATED_CURRENT, p.rated_current_a))
            if p.max_current_a >= cur_max else
            ((P.PARAM_MOTOR_RATED_CURRENT, p.rated_current_a),
             (P.PARAM_MOTOR_MAX_CURRENT, p.max_current_a))
        )
        for key, value in ((P.PARAM_MOTOR_POLEPAIRS, p.pole_pairs),
                           *current_writes,
                           (P.PARAM_ROTOR_ENC, p.rotor_encoder)):
            if key == P.PARAM_ROTOR_ENC:
                self.page("observer")
            self.write(key, value)
            self.step(PARAMETERS[key].name + "写入回读", value=value)
        if self.args.ov_threshold is not None:
            self.page("protection")
            self.write(P.PARAM_OVERVOLTAGE_THRESHOLD, self.args.ov_threshold)
            self.step(PARAMETERS[P.PARAM_OVERVOLTAGE_THRESHOLD].name + "写入回读",
                      value=self.args.ov_threshold)
        self.page("motor")
        card = cfg.motor_calibration
        buttons = {b.text(): b for b in card.findChildren(QAbstractButton)}
        rl_current = self.args.rl_current if self.args.rl_current is not None else p.cal_current_a
        check(0 < rl_current <= p.rated_current_a, f"RL 校准电流越界: {rl_current}")
        for label, key, cmd, message, fields in (
            ("RL校准", "rl", C.CMD_RL_TUNNING, "RL 校准完成",
             dict(Rs=P.PARAM_MOTOR_RS, Ld=P.PARAM_MOTOR_LD, Lq=P.PARAM_MOTOR_LQ,
                  Ru=P.PARAM_MOTOR_RU, Rv=P.PARAM_MOTOR_RV, Rw=P.PARAM_MOTOR_RW)),
            ("观测器校准", "obs", C.CMD_OBS_TUNNING, "观测器校准通过",
             dict(offset=P.PARAM_THETA_OFFSET)),
            ("PSIF校准", "psif", C.CMD_PSIF_TUNNING, "ψf 校准完成",
             dict(psif=P.PARAM_MOTOR_PSIF, Kt=P.PARAM_MOTOR_KE))):
            if key == "psif" and not self.mock:
                self.step(label, "MANUAL", "固件自主扫速，UI 无电流与速度上限字段")
                continue
            for i in fields.values():
                self.values.pop(i, None)
            step_current = rl_current if key == "rl" else p.cal_current_a
            self.enter(card.inputs["tune_current"], step_current)
            packet = b"\xb6\x06" if key == "psif" else codec.pack_calibration(cmd, {"tune_current": step_current})
            n = len(self.logs)
            cal_timeout = 3.0 if self.mock else (20.0 if key == "rl" else 30.0)
            self.replies.pop(cmd, None)
            with self.active(timeout_s=cal_timeout):
                self.command(buttons[label], cmd, packet)
                self.wait(lambda: ((key in self.s._cal_done) or (cmd in self.replies)) and not self.s._reads,
                          timeout=cal_timeout)
            log = "\n".join(self.logs[n:])
            check(message in log, log)
            data = {name: self.values.get(i) for name, i in fields.items()}
            status = "PASS"
            if key == "rl":
                _, phases = codec.unpack_rl_feedback(self.replies[cmd])
                for name, r in zip(("Ru", "Rv", "Rw"), phases or ()):
                    if data[name]:
                        check(math.isclose(data[name], r, rel_tol=1e-5), "相电阻回读不一致")
                    data[name] = r
                if not all((data[k] or 0) > 0 for k in ("Ru", "Rv", "Rw")):
                    status = "WARN"
                    self.report.record_issue(status, self.stage, label, "未返回完整 Ru/Rv/Rw", log)
            check(all(v is not None and (v > 0 or k == "offset") for k, v in data.items()
                      if k not in ("Ru", "Rv", "Rw")), str(data))
            self.step(label, status, log, **data)
        self.step("控制器校准", "SKIP", "独立机械辨识需另行确认")
        self.save_and_verify()

    def save_and_verify(self):
        cfg = self.cfg
        saved = self.values.copy()
        self.replies.pop(C.CMD_PARAM_SAVE, None)
        self.command(cfg.action_buttons[5], C.CMD_PARAM_SAVE)
        self.wait(lambda: C.CMD_PARAM_SAVE in self.replies)
        check(self.replies[C.CMD_PARAM_SAVE][:1] == ACK, "保存被拒绝")
        if self.s._restart_on_save:
            end = time.monotonic() + 8.0
            while time.monotonic() < end:
                self.app.processEvents()
                # Tolerate expected USB disconnect/pipe error during firmware reboot.
                self.serial.errors[:] = [
                    e for e in self.serial.errors
                    if "Pipe error" not in e and "断开" not in e and "No such device" not in e
                ]
                if self.serial.errors:
                    raise RuntimeError(self.serial.errors.pop(0))
                if not self.s._connected and not self.serial._busy:
                    break
                time.sleep(0.02)
            if not self.mock:
                time.sleep(2.0)
                self.serial.errors.clear()
                self.serial.request_scan()
            self.connect()
        self.read_all()
        check(all(math.isclose(self.values.get(i), v, rel_tol=1e-6, abs_tol=1e-9)
                  if isinstance(v, float) else self.values.get(i) == v
                  for i, v in saved.items()), "保存后参数变化")
        self.step("参数保存与复核", count=len(saved))

    def u1b(self):
        self.stage = "U1B"
        cfg, p = self.cfg, self.p
        if not self.mock and self.heartbeat and self.heartbeat[0] == IDLE and self.heartbeat[1]:
            self.command(self.top.reset_button, C.CMD_CORE_NRST)
            self.wait(lambda: tuple(self.heartbeat) == (IDLE, 0))
            self.step("清除锁存故障", cleared=True)
        check(tuple(self.heartbeat) == (IDLE, 0), "参数操作前须释放")
        check((self.values.get(P.PARAM_MOTOR_RS) or 0) > 0, "请先完成 RL 校准 (Rs > 0)")
        check(self.values.get(P.PARAM_ROTOR_ENC) == p.rotor_encoder, "编码器与档案不符")
        self.s._cal_done.update(("rl", "obs"))

        self.page("motor")
        card = cfg.motor_calibration
        buttons = {b.text(): b for b in card.findChildren(QAbstractButton)}

        # 1) PSIF calibration (measures λ and Kt)
        for i in (P.PARAM_MOTOR_PSIF, P.PARAM_MOTOR_KE):
            self.values.pop(i, None)
        n = len(self.logs)
        self.replies.pop(C.CMD_PSIF_TUNNING, None)
        with self.active(timeout_s=35.0):
            self.command(buttons["PSIF校准"], C.CMD_PSIF_TUNNING, b"\xb6\x06")
            self.wait(lambda: ("psif" in self.s._cal_done or not self.s._psif_timer.isActive())
                      and not self.s._reads, timeout=35.0)
        psif_log = "\n".join(self.logs[n:])
        psif_val = self.values.get(P.PARAM_MOTOR_PSIF)
        kt_val = self.values.get(P.PARAM_MOTOR_KE)
        if not (psif_val and kt_val and psif_val > 0 and kt_val > 0):
            self.report.record_issue("FAIL", self.stage, "PSIF校准", "未获得有效 λ / Kt", psif_log)
            raise RuntimeError(psif_log or "PSIF 校准失败")
        self.step("PSIF校准", "PASS", psif_log, psif=psif_val, Kt=kt_val)

        # 2) Seed conservative velocity PI if zero (mc_motor.c requires vlkp > 0 to start sweep)
        if not ((self.values.get(P.PARAM_VLKP) or 0) > 0):
            self.page("controller")
            self.write(P.PARAM_VLKP, 0.05)
            self.write(P.PARAM_VLKI, 0.20)
            self.page("motor")

        # 3) Controller calibration (scope=2 mechanical sweep at gentle 3.0 A)
        from qfluentwidgets import MessageBoxBase
        sweep_current = 3.0
        self.enter(card.inputs["tune_current"], sweep_current)
        n = len(self.logs)
        self.serial.cal_cmds = {C.CMD_MECH_TUNNING, C.CMD_PID_TUNNING}
        try:
            with patch.object(MessageBoxBase, "exec", return_value=True), \
                    patch.object(MessageBox, "exec", return_value=True):
                with self.active(timeout_s=25.0):
                    self.click(buttons["控制器校准"])
                    self.wait(lambda: (not self.s._sweep_timer.isActive()
                                       and not self.s._reads
                                       and not self.s._write_steps), timeout=25.0)
        finally:
            self.serial.cal_cmds = set()
        ctrl_log = "\n".join(self.logs[n:])
        for i in (P.PARAM_MOTOR_J, P.PARAM_MOTOR_B, P.PARAM_VLKP, P.PARAM_VLKI):
            field = cfg.parameters.get(i)
            if field is not None:
                self.page("motor" if i in (P.PARAM_MOTOR_J, P.PARAM_MOTOR_B) else "controller")
                self.values.pop(i, None)
                self.click(field.read_button)
                self.wait(lambda k=i: k in self.values and not self.s._reads)
        j_val = self.values.get(P.PARAM_MOTOR_J)
        b_val = self.values.get(P.PARAM_MOTOR_B)
        vlkp = self.values.get(P.PARAM_VLKP)
        vlki = self.values.get(P.PARAM_VLKI)
        if not (vlkp and vlkp > 0):
            self.report.record_issue("WARN", self.stage, "控制器校准",
                                     "机械辨识未写入有效 vlkp，改用保守值", ctrl_log)
            self.page("controller")
            self.write(P.PARAM_VLKP, 0.05)
            self.write(P.PARAM_VLKI, 0.20)
            vlkp, vlki = 0.05, 0.20
            self.step("控制器校准", "WARN", ctrl_log, J=j_val, B=b_val, vlkp=vlkp, vlki=vlki)
        else:
            self.step("控制器校准", "PASS", ctrl_log, J=j_val, B=b_val, vlkp=vlkp, vlki=vlki)

        # 3) Write closed-loop position/MIT defaults & CAN status reply mode
        self.page("controller")
        for key, value in ((P.PARAM_PLKP, 10.0),
                           (P.PARAM_MIT_KPMAX, 50.0),
                           (P.PARAM_MIT_KDMAX, 5.0),
                           (P.PARAM_MIT_TMAX, 3.0)):
            self.write(key, value)
            self.step(PARAMETERS[key].name + "写入回读", value=value)
        self.page("communication")
        self.write(P.PARAM_CAN_MODE, 2)
        self.step(PARAMETERS[P.PARAM_CAN_MODE].name + "写入回读", value=2)

        # 4) Save to Flash and verify after reboot
        self.save_and_verify()

    def wave(self, button):
        self.click(button)
        self.wait(lambda: self.s._stream_pending is None)

    def u2(self):
        self.stage = "U2"
        c, p = self.c, self.p
        if not self.mock:
            check(self.values[P.PARAM_MOTOR_POLEPAIRS] == p.pole_pairs and
                  self.values[P.PARAM_ROTOR_ENC] == p.rotor_encoder and
                  math.isclose(self.values[P.PARAM_MOTOR_RATED_CURRENT], p.rated_current_a, rel_tol=1e-6),
                  "设备与电机档案不匹配，拒绝使能")
        for name in self.cfg.page_buttons:
            self.page(name)
        self.page("motor")
        initial = c.wave_ch[0].count()
        self.click(c.developer_mode)
        check(c.wave_ch[0].count() > initial, "开发者通道未展开")
        self.click(c.developer_mode)
        check(c.wave_ch[0].count() == initial, "开发者模式未恢复")
        for combo, channel in zip(c.wave_ch, CHANNELS):
            self.select(combo, combo.findData(channel))
            self.wait(lambda: self.s._stream_pending is None)
        for i, button in enumerate(c.wave_toggles):
            self.wave(button)
            check(not c._wave_rows[i], "通道暂停失败")
        self.step("右栏切页与示波通道选择", channels=CHANNELS)
        # Zero cumulative position while IDLE so MIT i24 Q18 ([-32, +32) rad) has full headroom.
        self.wait(lambda: self.heartbeat is not None)
        if tuple(self.heartbeat) == (IDLE, 0):
            self.command(c.action_buttons[1], C.CMD_SET_ZERO_POS)
            self.wait()
        for idx, sub, target, limit, cmd in (
            (0, 0, c.openloop_control, p.safe_pos_delta_rad, C.CMD_OPENLOOP_CTRL),
            (0, 1, c.openloop_control, p.safe_openloop_speed_rad_s, C.CMD_OPENLOOP_CTRL),
            (1, 0, c.current_control, p.safe_current_a, C.CMD_CUR_TAU_CTRL),
            (1, 1, c.torque_control, p.safe_torque_nm, C.CMD_CUR_TAU_CTRL),
            (2, 0, c.speed_control, p.safe_speed_rad_s, C.CMD_PID_VEL_CTRL),
            (3, 0, c.position_control, p.safe_pos_delta_rad, C.CMD_PID_POS_CTRL),
            (4, 0, c.mit_position, p.safe_pos_delta_rad, C.CMD_MIT_CTRL)):
            self.select(c.mode_combo, idx)
            if idx < 2:
                self.select((c.openloop_kind, c.current_kind)[idx], sub)
            self.wait()
            self.layout()
            check(c.mode_stack.currentIndex() == idx, "控制页未切换")
            self.wave(c.wave_clear_button)
            check(not any(c.wave_canvas._counts), "清空失败")
            self.wave(c.wave_start_all_button)
            self.wait(lambda: all(v is not None for v in c._latest_values) and
                      all(w.text() != "--" for w in c.wave_values))
            self.wait(lambda: all(map(math.isfinite, c._latest_values))
                      and abs(c._latest_values[0]) <= p.safe_current_a
                      and abs(c._latest_values[1]) <= p.safe_speed_rad_s, 3.0)
            feedback = list(c._latest_values)
            check(all(map(math.isfinite, feedback)) and abs(feedback[0]) <= p.safe_current_a
                  and abs(feedback[1]) <= p.safe_speed_rad_s, "反馈越界")
            base = feedback[2] if idx >= 3 else 0
            value = round(base + limit * .5, 2)
            check(0 < abs(value-base) <= limit, "目标超出限幅或低于 UI 分辨率")
            self.enter(target.maximum, value)
            self.enter(target.target, value)
            mode = c.mode_combo.currentData()
            if idx == 4:
                kp, kd = p.safe_mit_kp / 2, p.safe_mit_kd / 2
                self.page("controller")
                for i, gain in ((P.PARAM_MIT_KP, kp), (P.PARAM_MIT_KD, kd)):
                    self.enter(self.cfg.parameters[i].editor, gain)
                config = codec.pack_ctrl_config_mit(kp, kd)
                check(abs(value) < 32, "MIT 位置不可表示")
                body = codec.pack_mit_ctrl(value)
            else:
                config = codec.pack_ctrl_config(mode, sub)
                body = codec.pack_single(value)
            if idx == 0:
                duty = round(p.safe_openloop_duty_pct / 2, 2)
                check(0 < duty <= p.safe_openloop_duty_pct, "占空比越界")
                self.enter(c.openloop_duty.target, duty)
                body = codec.pack_openloop_ctrl(duty, value)
            with self.active():
                start = time.monotonic()
                count = self.serial.stream_stats()[0]
                self.command(c.enable_button, C.CMD_CTRL_CONFIG, config)
                self.wait(lambda: self.heartbeat[0] == mode)
                if self.mock and idx == 2:
                    # Dragging a slider sends immediately, independently of the send button.
                    self.controls.add(target.slider)
                    self.serial.expected = (cmd, body)
                    try:
                        target.slider.setValue(10000)
                        check(self.serial.expected is None, "滑条未下发")
                        self.wait()
                    finally:
                        self.serial.expected = None
                self.command(target.send_button, cmd, body)
                n = min(c.wave_canvas._counts)
                sent_at = time.monotonic()
                def sampled():
                    if min(c.wave_canvas._counts) <= n+2 or time.monotonic()-sent_at <= .12:
                        return False
                    return not self.mock or any(float(w.text()) != v
                                                for w, v in zip(c.wave_values, feedback))

                self.wait(sampled)
            elapsed = time.monotonic()-start
            check(all(w.text() != "--" for w in c.wave_values), "通道读数未刷新")
            fps = (self.serial.stream_stats()[0]-count)/elapsed
            self.wave(c.wave_pause_all_button)
            check(not any(c._wave_rows) and fps > 0, "采样或暂停失败")
            rows = list(zip(*(c.wave_canvas._channel_view(i) for i in range(3))))
            check(rows and all(math.isfinite(x) for row in rows for x in row), "示波样本无效")
            path = self.report.write_csv(f"scope_{idx}_{sub}.csv",
                                         ["CH1_A", "CH2_rad_s", "CH3_rad"], rows)
            self.step(MODES[idx] + " · " + target.name, mode=mode, sub=sub, target=value,
                      before=feedback, fps=round(fps, 1), lost=c._stream_loss, samples=len(rows),
                      csv=path.name, released="IDLE")

    def u3(self):
        self.stage = "U3"
        self.page("observer")
        enc = self.cfg.parameters[P.PARAM_ROTOR_ENC].editor
        old = enc.currentIndex()
        show_dialog = MessageBox.exec

        prompts = []

        def reject(dialog):
            prompts.extend(w.text() for w in dialog.findChildren(QLabel))
            self.controls.add(dialog.cancelButton)
            QTimer.singleShot(0, dialog.cancelButton.click)
            return show_dialog(dialog)

        self.controls.add(enc)
        with patch.object(MessageBox, "exec", reject):
            enc.setCurrentIndex(enc.findData(7 if enc.currentData() == 3 else 3))
            check(any("PA6/PA7" in text for text in prompts) and enc.currentIndex() == old,
                  "SPI 风险取消未回滚")
        self.page("motor")
        field = self.cfg.parameters[P.PARAM_MOTOR_POLEPAIRS]
        n = len(self.serial.sent)
        for invalid in ("abc", "256", "-1"):
            self.enter(field.editor, invalid)
            self.click(field.write_button)
            check("校验失败" in self.top.host_output.text() and len(self.serial.sent) == n,
                  "未拦截 " + invalid)
        self.click(field.read_button)
        self.wait(lambda: not self.s._reads)
        self.step("SPI 取消回滚与非法输入拦截")
        if self.mock:
            no_fault = self.top.error
            self.serial.fault = eFault.FAULT_OVERCURRENT
            self.wait()
            check(self.heartbeat[1] and self.top.error != no_fault, "故障未显示")
            self.command(self.top.reset_button, C.CMD_CORE_NRST)
            self.wait(lambda: tuple(self.heartbeat) == (IDLE, 0))
            check(self.top.error == no_fault, "故障显示未复位")
            self.command(self.c.action_buttons[1], C.CMD_SET_ZERO_POS)
            self.wait()
            check(self.serial.feedback[D.DATA_POSITION] == 0, "零点未更新")
            self.step("清除错误与设置零点", state="IDLE")
        else:
            self.step("故障注入及置零", "SKIP", "仅模拟设备")

    def failure(self):
        detail = traceback.format_exc()
        self.report.record_issue("FAIL", self.stage, "执行异常", detail, str(self.logs[-3:]))
        self.step("执行异常", "FAIL", detail)
        print(detail, file=sys.stderr)

    def run(self):
        if self.mock:
            os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        self.app = QApplication.instance() or QApplication([])
        factory = StatefulMockSerial if self.mock else lambda parent: GuardedSerial(parent, self.args.live_motor)
        old_hook = sys.excepthook

        def slot_error(*exc):
            self.qt_errors.append("".join(traceback.format_exception(*exc)))

        sys.excepthook = slot_error
        try:
            with patch.object(device_service, "SerialService", factory), \
                    patch.object(device_service, "CONFIG_DIR", self.report.run_dir / "presets"):
                self.window = MainWindow()
            self.s = self.window.device_service
            self.serial, self.cfg, self.c, self.top = self.s.serial, self.s.config_page, self.s.control_page, self.s.status
            self.serial.frame_received.connect(self.frame)
            append = self.s.terminal.append_host_log
            self.s.terminal.append_host_log = lambda msg: (self.logs.append(msg), append(msg))
            self.window.show()
            self.wait()
            self.u0()
            if not self.args.probe_only:
                for name, action in (("U1", self.u1), ("U1B", self.u1b), ("U2", self.u2), ("U3", self.u3)):
                    if self.args.stage == name or (self.args.stage == "all" and name != "U1B"):
                        action()
        except Exception:
            self.failure()
        finally:
            try:
                if self.serial and self.serial.is_connected:
                    self.click(self.top.connect_but)
                    self.wait(lambda: not self.s._connected and self.top.fw_version.text() == "未连接")
                    self.step("断开连接", version=self.top.fw_version.text())
            except Exception:
                self.failure()
            finally:
                sys.excepthook = old_hook
                try:
                    if self.serial:
                        self.serial.shutdown()
                except Exception:
                    self.failure()
                finally:
                    if self.window:
                        self.window.close()
                        self.window.deleteLater()
                    self.report.finalize(dict(motor=self.p.name, controls=len(self.controls),
                                              mode="dry-run" if self.mock else "probe" if self.args.probe_only else "live"))
        print(self.report.run_dir)
        return int(any(i["severity"] == "FAIL" for i in self.report.issues))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--motor", default="m3508", help="m3508 / m2006 / JSON")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="离线模拟（默认）")
    mode.add_argument("--probe-only", action="store_true", help="真实设备，只读 U0")
    mode.add_argument("--live-motor", action="store_true", help="实机写参数、校准和运动")
    parser.add_argument("--port", help="COMx / usb")
    parser.add_argument("--stage", choices=("U0", "U1", "U1B", "U2", "U3", "all"), default="all")
    parser.add_argument("--rl-current", type=float, default=None, help="RL 校准电流覆盖 (A)，须 <= 额定电流")
    parser.add_argument("--allow-encoder-change", action="store_true",
                        help="允许实机切换转子编码器并自动确认 PA6/PA7 弹窗（须人工先核实接线）")
    parser.add_argument("--ov-threshold", type=float, default=None,
                        help="过压保护阈值覆盖 (V)，写入 PARAM_OVERVOLTAGE_THRESHOLD")
    parser.add_argument("--report-root", type=Path)
    parser.add_argument("--no-screenshots", action="store_true")
    args = parser.parse_args(argv)
    if args.probe_only and args.stage not in ("all", "U0"):
        parser.error("--probe-only 只允许 U0")
    return args


if __name__ == "__main__":
    sys.exit(Operator(parse_args()).run())
