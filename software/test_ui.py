"""纯 UI 回归测试：QT_QPA_PLATFORM=offscreen python -m unittest test_ui -v。"""
import os
import sys
import unittest
from unittest.mock import call, patch
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import struct
from PySide6.QtCore import QEvent, QPoint, Qt, SIGNAL
from PySide6.QtGui import QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QSizePolicy
from qfluentwidgets import (
    isDarkTheme, PushButton, ToolButton, Theme, setTheme, TitleLabel, Pivot,
    PlainTextEdit, LineEdit, ProgressBar, ComboBox,
)
from app.main_window import MainWindow
from app.ui_components import (
    SectionCard, PlainCard, ScrollCard, SurfaceCard, CompactComboBox,
)
from app.parameter_input import ParameterInput
from app.calibration_card import CalibrationCard
from app.config_page import PROFILE, COMMUNICATION_PARAMS, PROTECTION_PAGES, OBSERVER_SECTIONS
from app.control_page import (
    ControlPage, MODE_PAGE_MODES, WAVE_CHANNEL_COUNT, CUSTOMER_CHANNELS, SCOPE_CHANNELS,
)
from app.services import payload_codec as codec
from app.waveform_widget import WaveformWidget
from protocol import (
    CmdId, FbId, PARAMETERS, Pidx, Didx, OBSDATA, UartFrame, eMotorState, eEncList,
)


class UITest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.window = MainWindow()
        cls.window.show()
        cls.app.processEvents()

    @classmethod
    def tearDownClass(cls):
        # unittest 没有进入应用主循环，需显式停止端口扫描并处理延迟销毁。
        cls.window.device_service.serial.shutdown()
        cls.window.close()
        cls.window.deleteLater()
        cls.app.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def test_flux_calibration_applies_only_on_confirmed_ram_update(self):
        from app.services.device_service import DeviceService
        from unittest.mock import Mock
        service = Mock()
        service._connected = service.serial.is_usb = True
        service._psif_timer.isActive.return_value = False
        DeviceService._psif_action(service, "psif_start")
        self.assertEqual(service._send_payload.call_args.args[:2],
                         (CmdId.CMD_PSIF_TUNNING, bytes([182, 6])))
        for state in (1, 6, 7, 9):
            packet = struct.pack("<8B10f", FbId.FB_EXECUTE, 182, 0, 0,
                                 state, 3, 12, 0, .00064, *([0.] * 9))
            DeviceService._receive_psif(service, packet)
            if state != 9:
                service._read_parameter.assert_not_called()
        self.assertEqual(service._read_parameter.call_args_list,
                         [call(Pidx.PARAM_MOTOR_PSIF), call(Pidx.PARAM_MOTOR_KE)])
        self.assertIn("RAM", service._event.call_args.args[0])

    def test_flux_speed_preview(self):
        page = self.window.config_page
        key = Pidx.PARAM_MOTOR_POLEPAIRS
        old = page.parameters[key].value()
        self.addCleanup(page.set_protocol_parameter, key, old)
        self.addCleanup(page.set_adaptive_psif, page._adaptive_psif, page._shaft_psif)
        page.set_protocol_parameter(key, 7)
        page.set_adaptive_psif(False)
        self.assertIn("430 rpm", page.motor_calibration.psif_button.toolTip())
        page.set_adaptive_psif(True)
        self.assertIn("273 rpm", page.motor_calibration.psif_button.toolTip())
        page.set_protocol_parameter(key, 3)
        self.assertIn("637 rpm", page.motor_calibration.psif_button.toolTip())
        page.set_adaptive_psif(True, True)
        self.assertIn("273 rpm", page.motor_calibration.psif_button.toolTip())
        page.set_protocol_parameter(key, 14)
        self.assertIn("215 rpm", page.motor_calibration.psif_button.toolTip())

    def test_flux_overspeed_snapshot(self):
        from app.services.device_service import DeviceService
        from unittest.mock import Mock
        service = Mock()
        for latched in (False, True):
            service._psif_trip_snapshot = latched
            packet = struct.pack("<8B10f", FbId.FB_EXECUTE, 182, 0, 0, 3, 2, 6, 3,
                                 0, -1.2, 378.196, 89578, 0, 3.97, 24.46, -.02, -.158, 0)
            DeviceService._receive_psif(service, packet)
            line = service._event.call_args.args[0]
            self.assertIn("第 3 档，已采集 6 个窗口", line)
            self.assertEqual("378.2 rad/s" in line, latched)
            service._read_parameter.assert_not_called()

    def pages(self):
        w = self.window
        return list(w.config_page.tabs.values())

    def test_torque_constant_enable_error(self):
        service = self.window.device_service
        with patch.object(service, "_event") as event:
            service._on_frame(CmdId.CMD_FAULT_LOG, b"ENABLE=KT")
            self.assertIn("Kt", event.call_args.args[0])

    def test_connect_capabilities_only_change_at_handshake(self):
        from unittest.mock import Mock
        from app.services.device_service import DeviceService
        service = Mock(_write_steps=[], _cmd_names={}, _device_model="Xmdr-P")
        service._handshake.isActive.return_value = True
        service.serial.confirm_handshake.return_value = True
        def reply(version):
            DeviceService._on_frame(service, CmdId.CMD_CONNECT,
                                    struct.pack("<III", version, 0, 0x10000))
        reply(0x317)
        self.assertTrue(service._voltage_pi and service._sc_ratio)
        service._handshake.isActive.return_value = False
        reply(0x101)
        self.assertTrue(service._voltage_pi and service._sc_ratio)
        service.status.set_firmware_version.assert_called_once_with("0.3.23", "Xmdr-P")
        service._handshake.isActive.return_value = True
        reply(0x1000000)
        service.serial.request_close.assert_called_once()
        service.serial.confirm_handshake.assert_called_once()
        service._set_subscription.assert_called_once()

    def test_parameter_restart(self):
        from unittest.mock import Mock
        from app.services.device_service import DeviceService
        service = Mock(_write_steps=[], _cmd_names={}, _device_model="Xmdr-P")
        entry = {"device": "test"}
        service.serial.confirm_handshake.return_value = True

        def connect(version):
            DeviceService._on_connected(service, entry)
            DeviceService._on_frame(service, CmdId.CMD_CONNECT, struct.pack("<III", version, 1, 2))

        ack = bytes([FbId.FB_EXECUTE])
        connect(0x300)
        DeviceService._on_frame(service, CmdId.CMD_PARAM_SAVE, ack)
        connect(0x301)
        DeviceService._on_frame(service, CmdId.CMD_PARAM_WRITE, ack)
        DeviceService._on_frame(service, CmdId.CMD_PARAM_SAVE, bytes([FbId.FB_FAILURE]))
        service.serial.request_close.assert_not_called()
        for cmd in (CmdId.CMD_PARAM_SAVE, CmdId.CMD_PARAM_RELOAD):
            DeviceService._on_frame(service, cmd, ack)
            service.serial.request_close.assert_called_once()
            service.serial.request_close.reset_mock()
        service.serial.request_open.assert_not_called()
        service._read_all_parameters.assert_not_called()

    def test_live_mock_session(self):
        from test_debug_cli import FakeFirmware, FakeTransport
        import time

        def wait_for(condition):
            deadline = time.monotonic() + 3
            while not condition() and time.monotonic() < deadline:
                QTest.qWait(10)
            self.assertTrue(condition())

        firmware = FakeFirmware()
        service = self.window.device_service
        serial = service.serial
        with patch("app.services.serial_service.UsbTransport", return_value=FakeTransport(firmware)):
            try:
                serial.request_open({"transport": "usb", "display": "Mock", "device": "usb:test"})
                wait_for(lambda: service._connected and not serial._busy)
                service._write_parameter(Pidx.PARAM_MOTOR_RS, 0.75)
                wait_for(lambda: not service._write_steps and not service._reads)
                self.assertFalse(service._pending_params)
                self.assertEqual(firmware.params[Pidx.PARAM_MOTOR_RS], struct.pack("<f", 0.75))
                from app.ripple import map_values
                values = map_values([(24,56,-184),(28,3,-5)])
                page = service.config_page
                for key,value in values.items():
                    self.addCleanup(page.set_parameter,key,page.get_parameter(key))
                    page.set_parameter(key,value)
                service._write_parameter(Pidx.PARAM_RIPPLE_SIN1,-184)
                wait_for(lambda: not service._write_steps and not service._reads)
                self.assertEqual(firmware.params[Pidx.PARAM_RIPPLE_SIN1],struct.pack("<h",-184))
                self.assertEqual(page.get_parameter(Pidx.PARAM_RIPPLE_SIN2),-5)
                service._write_parameter(Pidx.PARAM_RIPPLE_ENABLE,True)
                wait_for(lambda: not service._write_steps and not service._reads)
                self.assertTrue(page.get_parameter(Pidx.PARAM_RIPPLE_ENABLE))
                service._wave_map = {0: Didx.DATA_POSITION}
                service._set_subscription()
                wait_for(lambda: service._stream_timer.isActive())
                self.assertFalse(service._timed_stream)
                wait_for(lambda: service.control_page.wave_canvas._counts[0] > 0)
            finally:
                serial.request_close("模拟测试结束")
                wait_for(lambda: not serial._busy and not serial.is_connected)
                self.assertFalse(service._connected)

    def test_limits_are_not_faults(self):
        service = self.window.device_service
        base = codec.pack_heartbeat([3, 0, 16, 35, 0]) + struct.pack("<fff", 3, 0.2, 3)
        service._handle_heartbeat(base + b"\x07")
        self.assertEqual(service.status.warnings, "电流满载/速度满载/位置限幅")
        status = service.status
        error = status.error
        self.assertIn("警告", status.alert.text())
        with patch.object(service, "_terminal") as log:
            service._update_observed(Didx.DATA_FAULT, 11)
            service._update_observed(Didx.DATA_FAULT, 11)
            log.assert_called_once()
            self.assertEqual(status.alert.text(), "错误 · 过电压")
            status.update_status({"warnings": "速度满载"})
            self.assertEqual(status.alert.text(), "错误 · 过电压")
            service._update_observed(Didx.DATA_FAULT, 0)
            self.assertEqual(status.alert.text(), "警告 · 速度满载")
        service._handle_heartbeat(base + b"\x00")
        self.assertEqual(service.status.warnings, "—")
        self.assertEqual(service.status.error, error)
        self.assertEqual(status.alert.text(), "—")
        status.update_status({"error": "—", "warnings": "—"})
        self.assertEqual(status.alert.text(), "—")

    def test_legacy_firmware_rejects_voltage_gains(self):
        service = self.window.device_service
        with patch.object(service, "_connected", True), patch.object(service, "_pending_params", set()), \
                patch.object(service, "_voltage_pi", False), patch.object(service, "_send_payload") as send:
            service._write_parameter(Pidx.PARAM_DCLKP, 0.2)
            send.assert_not_called()

    def test_write_mismatch_never_applies(self):
        service = self.window.device_service
        with patch.object(service, "_connected", True), patch.object(service, "_pending_params", set()), \
                patch.object(service, "_send_payload", return_value=True) as send:
            service._write_parameter(Pidx.PARAM_MOTOR_RS, 0.75)
            self.assertEqual(send.call_count, 1)
            service._on_frame(CmdId.CMD_DATA_ASK, b"\x00")
            service._on_frame(CmdId.CMD_PARAM_WRITE, bytes([FbId.FB_EXECUTE]))
            self.assertEqual(send.call_args.args[0], CmdId.CMD_PARAM_READ)
            service._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(PARAMETERS[Pidx.PARAM_MOTOR_RS], 1.0))
            self.assertTrue(service._pending_params)
            self.assertFalse(service._write_steps)
            self.assertEqual(send.call_count, 3)

    def test_write_retry_after_timeout(self):
        s = self.window.device_service
        pid = Pidx.PARAM_CAN_ID
        raw = codec.pack_param(PARAMETERS[pid], 3)
        ack = bytes([FbId.FB_EXECUTE])
        with (patch.object(s, "_connected", True), patch.object(s, "_pending_params", set()),
              patch.object(s.serial, "send", return_value=True) as send):
            try:
                s._write_parameter(pid, 3)
                self.assertFalse(s.config_page.write_all_button.isEnabled())
                s._on_frame(CmdId.CMD_DATA_ASK, bytes([eMotorState.MOTOR_SPEED_MODE]))
                self.assertTrue(s.config_page.write_all_button.isEnabled())
                self.assertEqual(send.call_count, 1)
                self.assertFalse(s._pending_params)
                s._write_parameter(pid, 3)
                s._on_frame(CmdId.CMD_DATA_ASK, bytes([eMotorState.MOTOR_IDLE]))
                s._write_timer.timeout.emit()
                self.assertEqual(s._pending_params, {pid})
                self.assertFalse(s._send_empty(CmdId.CMD_PARAM_SAVE, "保存"))
                s._write_parameter(Pidx.PARAM_MOTOR_RS, .5)
                self.assertFalse(s._write_steps)
                for reply in (bytes([FbId.FB_FAILURE]), ack):
                    s._write_parameter(pid, 3)
                    s._on_frame(CmdId.CMD_PARAM_WRITE, ack)
                    self.assertEqual(send.call_args.args[0], CmdId.CMD_DATA_ASK)
                    s._on_frame(CmdId.CMD_DATA_ASK, bytes([eMotorState.MOTOR_IDLE]))
                    s._on_frame(CmdId.CMD_PARAM_WRITE, ack)
                    s._on_frame(CmdId.CMD_PARAM_READ, raw)
                    self.assertEqual(send.call_args.args, (CmdId.CMD_PARAM_WRITE, b"\xff"))
                    s._on_frame(CmdId.CMD_PARAM_WRITE, reply)
                    self.assertEqual(bool(s._pending_params), reply != ack)
                    self.assertFalse(s._write_steps)
                    self.assertTrue(s.config_page.write_all_button.isEnabled())
            finally:
                s._write_timer.stop()
                s._write_steps.clear()
                s.config_page.set_write_busy(False)

    def test_mit_write_checks_device_pair_and_reports_rollback(self):
        s = self.window.device_service
        idle = bytes([eMotorState.MOTOR_IDLE])
        ack = bytes([FbId.FB_EXECUTE])
        with (patch.object(s, "_connected", True), patch.object(s, "_pending_params", set()),
              patch.object(s, "_event") as event, patch.object(s.serial, "send", return_value=True) as send):
            try:
                for gain, limit in ((Pidx.PARAM_MIT_KP, Pidx.PARAM_MIT_KPMAX),
                                    (Pidx.PARAM_MIT_KD, Pidx.PARAM_MIT_KDMAX)):
                    for key, value, other, actual in ((gain, 2, limit, 0), (limit, 1, gain, 2)):
                        send.reset_mock()
                        s._write_parameter(key, value)
                        s._on_frame(CmdId.CMD_DATA_ASK, idle)
                        send.assert_called_with(CmdId.CMD_PARAM_READ, bytes([other]))
                        s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(PARAMETERS[other], actual))
                        self.assertIn(PARAMETERS[limit].name, event.call_args.args[0])
                        self.assertEqual(send.call_count, 2)
                        self.assertFalse(s._write_steps or s._pending_params)
                    send.reset_mock()
                    s._start_write([(PARAMETERS[gain], 2), (PARAMETERS[limit], 1)])
                    send.assert_not_called()
                    s._write_parameter(gain, 2)
                    s._on_frame(CmdId.CMD_DATA_ASK, idle)
                    s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(PARAMETERS[limit], 2))
                    raw = codec.pack_param(PARAMETERS[gain], 2)
                    send.assert_called_with(CmdId.CMD_PARAM_WRITE, raw)
                    s._on_frame(CmdId.CMD_PARAM_WRITE, ack)
                    s._on_frame(CmdId.CMD_PARAM_READ, raw)
                    s._on_frame(CmdId.CMD_PARAM_WRITE, bytes([FbId.FB_FAILURE, 3]))
                    self.assertIn("驱动保护", event.call_args.args[0])
                    self.assertIn("已撤销", event.call_args.args[0])
                    self.assertFalse(s._write_steps or s._pending_params)
            finally:
                s._write_timer.stop()
                s._write_steps.clear()
                s.config_page.set_write_busy(False)

    def test_invalid_temperature_recovery(self):
        s = self.window.device_service
        with patch.object(s.status, "update_status") as update:
            s._update_observed(Didx.DATA_DRIVER_TEMP, 255)
            update.assert_called_with({"temperature": "无效"})
            s._update_observed(Didx.DATA_DRIVER_TEMP, 25)
            update.assert_called_with({"temperature": "25.0 °C"})
        self.assertEqual(s._option_text(Didx.DATA_FAULT, 20), "母线电压或温度采样异常")

    def test_can_node_limits(self):
        s = self.window.device_service
        with patch.object(s, "_connected", True), patch.object(s, "_pending_params", set()), \
                patch.object(s, "_send_payload", return_value=True) as send:
            try:
                for node in (-1, 16, 712):
                    s._write_parameter(Pidx.PARAM_CAN_ID, node)
                for key in (Pidx.PARAM_CAN_RATE, Pidx.PARAM_CAN_MODE):
                    for value in (-1, len(PARAMETERS[key].options), 256):
                        s._write_parameter(key, value)
                send.assert_not_called()
                s._write_parameter(Pidx.PARAM_CAN_ID, 15)
                s._on_frame(CmdId.CMD_DATA_ASK, b"\x00")
                self.assertEqual(send.call_args.args[1],bytes([Pidx.PARAM_CAN_ID,15,0,0,0]))
            finally:
                s._write_timer.stop()
                s._write_steps.clear()
                s.config_page.set_write_busy(False)

    def test_paced_read_and_calibration_refresh(self):
        s = self.window.device_service
        self.addCleanup(s._cancel_reads)
        with patch.object(s, "_connected", True), patch.object(s, "_fixed_limits", True), \
                patch.object(s, "_sc_calibration", True), patch.object(s, "_sc_ratio", True), \
                patch.object(s, "_voltage_pi", True), patch.object(s.serial, "send", return_value=True) as send, \
                patch.object(s.config_page, "set_protocol_parameter") as fill:
            s._read_all_parameters()
            s._read_all_parameters()
            s._write_parameter(Pidx.PARAM_MOTOR_RS, 0.2)
            self.assertFalse(s._send_payload(CmdId.CMD_RL_TUNNING, b"", "test"))
            self.assertEqual(send.call_count, 1)
            s._on_frame(CmdId.CMD_PARAM_READ, bytes([255]))
            self.assertEqual(send.call_count, 1)
            from protocol import PARAM_RESERVED
            readable = sorted(set(PARAMETERS) - set(PARAM_RESERVED))
            for i, pid in enumerate(readable, 1):
                self.assertEqual(send.call_count, i)
                self.assertEqual(send.call_args.args, (CmdId.CMD_PARAM_READ, bytes([pid])))
                meta = PARAMETERS[pid]
                s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(meta, meta.default))
            self.assertFalse(s._reads)
            self.assertFalse(s._read_timer.isActive())
            self.assertEqual(fill.call_count, len(readable))
            s._read_parameter(Pidx.PARAM_MOTOR_RS)
            s._read_parameter(Pidx.PARAM_MOTOR_LD)
            s._send_empty(CmdId.CMD_DISABLE, "stop")
            self.assertFalse(s._reads)
            self.assertEqual(send.call_args.args[0], CmdId.CMD_DISABLE)
            s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(PARAMETERS[Pidx.PARAM_MOTOR_RS], .75))
            self.assertEqual(fill.call_count, len(readable))
            s._read_parameter(Pidx.PARAM_MOTOR_RS)
            s._read_timer.timeout.emit()
            self.assertFalse(s._reads)
            s._on_frame(CmdId.CMD_OBS_TUNNING, bytes([FbId.FB_EXECUTE, 0]))
            from app.ripple import MAP_FIELDS
            for pid in (Pidx.PARAM_ROTOR_ENC, Pidx.PARAM_THETA_OFFSET, Pidx.PARAM_POSITIVE_DIR,
                        Pidx.PARAM_SL_VERIFIED, Pidx.PARAM_HFI_SMO_THRESHOLD, Pidx.PARAM_SL_HFI_VOLT, Pidx.PARAM_SL_POL_VOLT,
                        *MAP_FIELDS,
                        Pidx.PARAM_SIN_AMP, Pidx.PARAM_COS_AMP, Pidx.PARAM_SIN_OFFSET,
                        Pidx.PARAM_COS_OFFSET, Pidx.PARAM_SINCOS_CROSS, Pidx.PARAM_SINCOS_RATIO,
                        Pidx.PARAM_SINCOS_FL):
                self.assertEqual(send.call_args.args, (CmdId.CMD_PARAM_READ, bytes([pid])))
                meta = PARAMETERS[pid]
                value = eEncList.ENC_SINCOS if pid == Pidx.PARAM_ROTOR_ENC else meta.default
                s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(meta, value))
            self.assertFalse(s._reads)

    def test_legacy_motor_type_import_and_bulk_write(self):
        from tempfile import TemporaryDirectory
        from app.services.config_store import ConfigStore
        s = self.window.device_service
        page = s.config_page
        key = Pidx.PARAM_MOTOR_RATED_CURRENT
        previous = page.get_parameter(key)
        profile = page.profile.text()
        try:
            with TemporaryDirectory() as tmp, patch.object(s, "config_store", ConfigStore(tmp)), \
                    patch.object(s, "_connected", True), patch.object(s, "_start_write") as write:
                for legacy_key in ("motor_type", "PARAM_MOTOR_TYPE"):
                    page.set_parameter(key, 2)
                    s.config_store.path("old").write_text(
                        '{"params":{"%s":1,"PARAM_MOTOR_RATED_CURRENT":3}}' % legacy_key)
                    s._load_config("old")
                    self.assertEqual(page.get_parameter(key), 3)
                    s._write_all_parameters()
                    write.assert_called_once()
                    records = {meta.id: value for meta, value in write.call_args.args[0]}
                    self.assertEqual(records[key], 3)
                    self.assertNotIn(Pidx.PARAM_MOTOR_TYPE, records)
                    write.reset_mock()
        finally:
            page.set_parameter(key, previous)
            page.profile.setText(profile)

    def test_legacy_sincos_preset_clears_previous_motor_fields(self):
        from tempfile import TemporaryDirectory
        from app.services.config_store import ConfigStore
        s = self.window.device_service
        page = s.config_page
        keys = (Pidx.PARAM_ROTOR_ENC, Pidx.PARAM_SINCOS_CROSS, Pidx.PARAM_SINCOS_RATIO)
        previous = {k: page.parameters[k].value() for k in keys}
        try:
            with TemporaryDirectory() as tmp, patch.object(s, "config_store", ConfigStore(tmp)), \
                    patch.object(s, "_host") as host, patch.object(s.serial, "send") as send:
                page.set_protocol_parameter(keys[1], -0.13)
                page.set_protocol_parameter(keys[2], 7)
                s.config_store.save("old", {"PARAM_ROTOR_ENC": "05"})
                s._load_config("old")
                self.assertEqual([page.parameters[k].value() for k in keys], [5, 2.0, 1])
                self.assertIn("重新校准编码器", host.call_args.args[0])
                send.assert_not_called()
        finally:
            for key, value in previous.items():
                page.set_protocol_parameter(key, value)

    def test_invalid_preset_keeps_fields_and_blocks_partial_save(self):
        s = self.window.device_service
        field = s.config_page.parameters[Pidx.PARAM_MOTOR_RS]
        before = field.value()
        with patch.object(s.config_store, "load", return_value={
                "PARAM_MOTOR_RS": before + 1, "PARAM_MOTOR_LD": float("nan")}):
            s._load_config("invalid")
        self.assertEqual(field.value(), before)
        with patch.object(field, "value", side_effect=ValueError("invalid")):
            with self.assertRaises(ValueError):
                s._collect_config_values()

    def test_reset_preset_waits_for_device_ack(self):
        s = self.window.device_service
        with patch.object(s, "_reload_all_parameters"), patch.object(s, "_load_config") as load, \
                patch.object(s, "_restart_on_save", False, create=True):
            s._handle_config_action("restore_defaults", {})
            s._on_frame(CmdId.CMD_PARAM_RELOAD, bytes([FbId.FB_FAILURE]))
            load.assert_not_called()
            s._on_frame(CmdId.CMD_PARAM_RELOAD, bytes([FbId.FB_EXECUTE]))
            load.assert_called_once_with("default", announce=True)

    def test_navigation_and_pages(self):
        w = self.window
        self.assertTrue(w.navigationInterface.isHidden())
        config = w.config_page
        self.assertEqual([b.accessibleName() for b in config.page_buttons.values()],
                         ["电机配置", "观测器", "控制器", "通信", "保护", "日志"])
        config.page_buttons["log"].click()
        QTest.qWait(350)
        self.assertIs(config.stack.currentWidget(), w.terminal_page)
        self.assertTrue(config.motor_calibration.isVisible())
        self.assertEqual(config.stack.count(), 6)
        self.assertEqual(list(config.tabs), [
            "motor", "observer", "controller", "communication", "protection", "log",
        ])
        for route, tab in config.tabs.items():
            config.page_buttons[route].click()
            QTest.qWait(350)
            self.assertTrue(config.motor_calibration.isVisible())
            self.assertTrue(config.page_buttons[route].isChecked())
            self.assertIs(config.stack.currentWidget(), tab)

    def test_controller_scope_dialog(self):
        from PySide6.QtCore import QTimer
        from qfluentwidgets import CheckBox, MessageBoxBase
        card = self.window.config_page.motor_calibration
        for expected in (None, 2, 3, 4, 5):
            def choose():
                dialog = next(d for d in self.window.findChildren(MessageBoxBase) if d.isVisible())
                if expected in (3, 4, 5):
                    dialog.findChildren(CheckBox)[expected-2].setChecked(True)
                (dialog.cancelButton if expected is None else dialog.yesButton).click()
            QTimer.singleShot(50, choose)
            self.assertEqual(card._controller_scope(), expected)

    def test_anticog_dialog_route(self):
        from app.anticog_dialog import AnticogDialog
        from qfluentwidgets import PushButton
        s = self.window.device_service
        card = self.window.config_page.motor_calibration
        controller = next(b for b in card.findChildren(PushButton)
                          if b.property("calibrationCommand")=="controller")
        with patch.object(card,"_controller_scope",return_value=5), \
             patch.object(s,"check_anticog_ready"), patch.object(AnticogDialog,"exec") as shown, \
             patch.object(s.serial,"send") as send:
            controller.click()
            shown.assert_called_once()
            send.assert_not_called()

    def test_anticog_dialog_offline(self):
        from app.anticog_dialog import AnticogDialog

        service = self.window.device_service
        with patch.object(service, "_connected", False), patch.object(service.serial, "send") as send:
            dialog = AnticogDialog(service, "1")
            self.addCleanup(dialog.deleteLater)
            self.addCleanup(dialog.close)
            dialog.show()
            self.app.processEvents()
            self.assertTrue(dialog.isVisible())
            self.assertFalse(dialog.grab().isNull())
            self.assertIn("USB", dialog.log.toPlainText())
            self.assertIsNone(dialog.job)
            dialog.stop.click()
            self.assertFalse(dialog.isVisible())
            send.assert_not_called()

    def test_anticog_cancel(self):
        from app.anticog_dialog import AnticogDialog
        s = self.window.device_service
        from unittest.mock import Mock
        dialog = AnticogDialog(s, "5")
        with patch.object(s.serial, "send") as send:
            dialog.job = Mock(action="calibrate")
            dialog.job.link.cancelled.is_set.return_value=False
            dialog.reject()
            dialog.job.link.cancel.assert_called_once()
            send.assert_called_once_with(CmdId.CMD_DISABLE)
            self.assertFalse(dialog.stop.isEnabled())
            dialog.job=None
        dialog.deleteLater()

    def test_directional_calibrate_button_and_cancel(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from app.anticog_dialog import AnticogDialog
        from qfluentwidgets import PushButton
        from unittest.mock import Mock
        s = self.window.device_service
        dialog = AnticogDialog(s, "5")
        btn = next(b for b in dialog.findChildren(PushButton) if b.text() == "自动校准双向表…")
        with TemporaryDirectory() as tmp:
            target = str(Path(tmp) / "dir_test.json")
            with patch("app.anticog_dialog.QFileDialog.getSaveFileName", return_value=(target, "JSON (*.json)")), \
                 patch("app.anticog_dialog.MessageBox.exec", return_value=1), \
                 patch.object(s, "check_anticog_ready"), \
                 patch.object(s.serial, "begin_calibration"), \
                 patch("app.anticog_dialog.ProfileJob.start") as started:
                btn.click()
                started.assert_called_once()
                self.assertEqual(dialog.job.action, "calibrate_pair")
                self.assertEqual(dialog.stop.text(), "中止并释放")
                self.assertTrue(dialog.stop.isEnabled())
            with patch.object(s.serial, "send") as send:
                dialog.job = Mock(action="calibrate_pair")
                dialog.job.link.cancelled.is_set.return_value = False
                dialog.reject()
                dialog.job.link.cancel.assert_called_once()
                send.assert_called_once_with(CmdId.CMD_DISABLE)
                self.assertFalse(dialog.stop.isEnabled())
                dialog.job = None
        dialog.deleteLater()

    def test_three_ripple_sweeps(self):
        import numpy as np
        s = self.window.device_service
        stream, mech, ram = CmdId.CMD_DATA_STREAM_SET, CmdId.CMD_MECH_TUNNING, CmdId.CMD_SPEED_RIPPLE
        ack = bytes([FbId.FB_EXECUTE])
        model = {Pidx.PARAM_MOTOR_KE:.1, Pidx.PARAM_MOTOR_J:1e-8,
                 Pidx.PARAM_MOTOR_B:0., Pidx.PARAM_MOTOR_POLEPAIRS:14}
        time = np.arange(0,4.25,.0005)
        v = np.where(time<1.75,5.,10.)
        theta = np.cumsum(v)*.0005
        h = np.cos(theta*24)
        def frames(amplitude):
            return np.column_stack((v-amplitude*h,.3*h,theta)).tolist()
        with (patch.object(s, "serial") as serial, patch.object(s, "_connected", True),
              patch.object(s, "_timed_stream", True), patch.object(s, "_paired_stream", True),
              patch.object(s.config_page, "get_parameter", side_effect=model.__getitem__),
              patch.object(s, "_event") as event):
            serial.is_usb = serial.send.return_value = True
            serial.stream_stats.return_value = (0,)*6
            def start():
                s._handle_config_action("calibrate",dict(command=CmdId.CMD_PID_TUNNING,
                    values=dict(scope=4,tune_current=5.)))
            def run(stage):
                self.assertEqual(serial.send.call_args.args[0],stream)
                s._on_frame(stream,ack)
                serial.take_stream_frames.side_effect = [([(0,0,0)]*100,0),(frames([1.8,1.,.7][stage]),0)]
                s._drain_stream()
                cmd, data = serial.send.call_args.args
                self.assertEqual((cmd,data[-1]),(mech,10 if not stage else 11))
                s._on_frame(mech,ack+bytes([0]))
                s._on_frame(stream,ack)
                if stage < 2:
                    cmd,data = serial.send.call_args.args
                    self.assertEqual((cmd,data[0]),(ram,1))
                    return ack+bytes([1])+data[1:]
            start()
            with patch.object(s,"_start_write") as write:
                for stage in range(3):
                    reply = run(stage)
                    if reply:
                        write.assert_not_called()
                        s._on_frame(ram,reply)
                write.assert_called_once()
                values = {m.id:v for m,v in write.call_args.args[0]}
                self.assertEqual(len(values),7)
                self.assertEqual(values[Pidx.PARAM_RIPPLE_ORDER1],24)
                self.assertFalse(values[Pidx.PARAM_RIPPLE_ENABLE])
            self.assertIsNone(s._trial)
            self.assertIn("复验通过",event.call_args.args[0])
            start()
            reply=run(0)
            s._send_empty(CmdId.CMD_DISABLE,"stop")
            serial.send.reset_mock()
            s._on_frame(ram,reply)
            serial.send.assert_not_called()
            self.assertIsNone(s._trial)
            self.assertFalse(s._map_timer.isActive())

    def test_controller_sweep_round_trip(self):
        from test_mechanical import sweep_samples
        s = self.window.device_service
        ack = bytes([FbId.FB_EXECUTE])
        done = ack + bytes([0])
        stream = CmdId.CMD_DATA_STREAM_SET
        with (patch.object(s, "serial") as serial, patch.object(s, "_connected", True),
              patch.object(s, "_timed_stream", True), patch.object(s, "_paired_stream", True),
              patch.object(s.config_page, "get_parameter", return_value=.1),
              patch("app.services.device_service.MessageBox") as confirm,
              patch.object(s, "_read_parameter") as read):
            serial.is_usb = serial.send.return_value = True
            serial.stream_stats.return_value = (0,)*6
            serial.take_stream_frames.side_effect = [([(0,0,0)]*100, 0), (list(sweep_samples()), 0)]
            confirm.return_value.exec.return_value = True
            s._handle_config_action("calibrate", dict(command=CmdId.CMD_PID_TUNNING, values=dict(scope=2, tune_current=20.)))
            self.assertEqual(serial.send.call_args.args[0], stream)
            s._on_frame(stream, ack)
            s._drain_stream()
            self.assertEqual(serial.send.call_args.args, (CmdId.CMD_MECH_TUNNING, struct.pack("<ffB", .1, 20., 1)))
            s._on_frame(CmdId.CMD_MECH_TUNNING, done)
            self.assertEqual(serial.send.call_args.args[0], stream)
            s._on_frame(stream, ack)
            confirm.return_value.exec.assert_called_once()
            cmd, data = serial.send.call_args.args
            self.assertEqual((cmd, len(data)), (CmdId.CMD_PID_TUNNING, 13))
            s._on_frame(cmd, done)
            self.assertEqual(read.call_count, 13)
            from protocol import PARAMETERS
            gains = {Pidx.PARAM_VLKP: .24, Pidx.PARAM_VSCHED_ENABLE: True,
                     Pidx.PARAM_VSCHED_START: 3., Pidx.PARAM_VSCHED_END: 12.,
                     Pidx.PARAM_VSCHED_RATIO: .75}
            with patch.object(s, "_event") as event, patch.object(s.config_page, "set_protocol_parameter"):
                for key, value in gains.items():
                    read.assert_any_call(key)
                    s._reads[key] = PARAMETERS[key]
                    s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(PARAMETERS[key], value))
                self.assertIsNone(s._tuned_schedule)
                self.assertIn("0.24 线性降至 0.18", event.call_args.args[0])
            self.assertFalse(s._sweep_timer.isActive())
            self.assertFalse(s._stream_channels)

    def test_controller_tuning_action(self):
        from app.services.device_service import DeviceService
        from unittest.mock import Mock
        card = self.window.config_page.motor_calibration
        editor = card.inputs["tune_current"]
        self.addCleanup(editor.setText, editor.text())
        editor.setText("2.75")
        button = next(b for b in card.findChildren(PushButton) if b.text() == "控制器校准")
        actions = []
        def record(action, payload):
            actions.append((action, payload))
        card.action_requested.connect(record)
        try:
            with patch.object(card, "_controller_scope", side_effect=[None, 1, 2]), \
                 patch.object(self.window.device_service, "_send_payload"):
                button.clicked.emit()
                self.assertFalse(actions)
                for scope in (1, 2):
                    button.clicked.emit()
                    action, payload = actions[-1]
                    self.assertEqual(payload["values"], {"scope": 1} if scope == 1 else
                                     {"scope": 2, "tune_current": 2.75})
                    service = Mock()
                    service._connected = service.serial.is_usb = True
                    DeviceService._handle_config_action(service, action, payload)
                    if scope == 2:
                        service._start_sweep.assert_called_once_with(2.75)
                        service._send_payload.assert_not_called()
                    else:
                        self.assertEqual(service._send_payload.call_args.args[:2],
                                         (CmdId.CMD_PID_TUNNING, bytes([scope])))
            service = self.window.device_service
            with patch.object(service, "_read_parameter") as read, patch.object(service, "_event"):
                service._on_frame(CmdId.CMD_PID_TUNNING, bytes([FbId.FB_FAILURE, 8]))
                read.assert_not_called()
                service._on_frame(CmdId.CMD_PID_TUNNING, bytes([FbId.FB_EXECUTE, 0]))
                self.assertEqual(read.call_count, 7)
        finally:
            card.action_requested.disconnect(record)

    def test_phase_resistance_status(self):
        page = self.window.config_page
        keys = (Pidx.PARAM_MOTOR_RU, Pidx.PARAM_MOTOR_RV, Pidx.PARAM_MOTOR_RW)
        for key in (*keys,Pidx.PARAM_MOTOR_RS,Pidx.PARAM_PHASE_R_ENABLE):
            self.addCleanup(page.set_parameter,key,page.get_parameter(key))
        page.set_parameter(Pidx.PARAM_MOTOR_RS,.1)
        page.set_parameter(Pidx.PARAM_PHASE_R_ENABLE,False)
        for spread, grade in ((.03,"正常"),(.031,"建议补偿"),(.10,"建议补偿"),(.101,"严重不平衡")):
            for key,val in zip(keys,(.1-.05*spread,.1,.1+.05*spread)):
                page.set_protocol_parameter(key,val)
            self.assertIn(grade,page.phase_status.text())
        page.set_parameter(Pidx.PARAM_PHASE_R_ENABLE,True)
        self.assertIn("不可用",page.phase_status.text())
        for key in keys:
            page.set_parameter(key,.1)
        self.assertIn("开启",page.phase_status.text())
        page.set_parameter(Pidx.PARAM_MOTOR_RS,.2)
        self.assertIn("不可用",page.phase_status.text())

    def test_speed_boost_parameters(self):
        page = self.window.config_page
        for key,value in ((Pidx.PARAM_BOOST_RATIO,.08), (Pidx.PARAM_BOOST_FULL_SPEED,8.),
                          (Pidx.PARAM_BOOST_EXIT_SPEED,26.), (Pidx.PARAM_BOOST_ENABLE,True)):
            self.addCleanup(page.set_parameter,key,page.get_parameter(key))
            self.assertTrue(page.set_protocol_parameter(key,value))
            self.assertAlmostEqual(page.get_parameter(key),value)

    def test_parameter_weakening(self):
        service = self.window.device_service
        page = service.config_page
        self.addCleanup(page.set_parameter, Pidx.PARAM_FW_ENABLE, page.get_parameter(Pidx.PARAM_FW_ENABLE))
        for flag in (True, False):
            page.set_parameter(Pidx.PARAM_FW_ENABLE, flag)
            self.assertEqual(page.get_parameter(Pidx.PARAM_FW_ENABLE), flag)
            mode = eMotorState.MOTOR_SPEED_MODE
            self.assertEqual(service._ctrl_config_payload(mode), codec.pack_ctrl_config(mode, 0))

    def test_profile_roundtrip(self):
        page = self.window.config_page
        old = [page.get_parameter(k) for k in PROFILE]
        try:
            page.profile.setText("M3508-A")
            self.assertEqual([page.get_parameter(k) for k in PROFILE], [0x3035334D, 0x412D38, 0])
            for key, word in zip(PROFILE, (0x30353358, 0x422D38, 0)):
                page.set_protocol_parameter(key, word)
            self.assertEqual(page.profile.text(), "X3508-B")
        finally:
            for key, word in zip(PROFILE, old):
                page.set_protocol_parameter(key, word)

    def test_parameter_columns(self):
        from PySide6.QtWidgets import QGridLayout

        page = self.window.config_page
        expected = (
            (page.motor_scroll, [
                (['profile', 2], [4, 77]),
                ([5, 81, 82, 83, 84], [6, 7, 8, 9]),
                ([10], [11]),
                ([12, 13, 14, 15], [76, 16, 17, 18]),
            ]),
            (page.observer_card, [
                ([21, 24], [23]),
                ([79, 37, 39], [78, 38, 40]),
                ([34, 36], [35]),
                ([20, 100, 101, 103], [25, 102, 104]),
            ]),
            (page.controller_card, [
                ([43, 44, 45, 99], [92, 91, 89, 90]),
                ([46, 47, 48, 49], [50, 62, 63]),
                ([51, 52], [53]),
                ([80, 74, 75], [88, 85]),
                ([54, 56, 58], [55, 57]),
            ]),
            (page.protection_scroll, [([66, 67], [68])]),
        )
        for card, sections in expected:
            layouts = [card.content.itemAt(i).layout() for i in range(card.content.count())]
            grids = [layout for layout in layouts if isinstance(layout, QGridLayout)]
            self.assertEqual(len(grids), len(sections))
            for grid, columns in zip(grids, sections):
                self.assertEqual(grid.count(), sum(map(len, columns)))
                for col, ids in enumerate(columns):
                    for row, key in enumerate(ids):
                        widget = page.profile.parentWidget() if key == 'profile' else page.parameters[key]
                        self.assertIs(grid.itemAtPosition(row, col).widget(), widget)

    def test_configuration_structure(self):
        page = self.window.config_page
        self.assertIsInstance(page.motor_scroll, ScrollCard)
        self.assertIsInstance(page.motor_calibration, CalibrationCard)
        self.assertIsInstance(page.observer_card, ScrollCard)
        self.assertIsInstance(page.controller_card, ScrollCard)
        self.assertIsInstance(page.protection_scroll, ScrollCard)
        self.assertTrue(page.motor_scroll.isAncestorOf(page.parameters[Pidx.PARAM_DCLKP]))
        self.assertTrue(page.controller_card.isAncestorOf(page.parameters[Pidx.PARAM_RIPPLE_ENABLE]))
        self.assertEqual(
            set(page.protection_scroll.parameters),
            {PARAMETERS[param_id].name for param_id in PROTECTION_PAGES},
        )

        # 直接枚举控件，避免同 ID 重复时被字典覆盖。
        self.assertNotIn(Pidx.PARAM_MOTOR_TYPE, page.parameters)
        visible = [field.protocol_id for field in page.findChildren(ParameterInput) if not field.isHidden()]
        self.assertEqual(len(visible), 75)
        self.assertCountEqual(
            visible,
            [2, *range(4, 19), 20, 21, 23, 24, 25, *range(34, 41), *range(43, 59),
             62, 63, 66, 67, 68, *range(71, 86), *range(88, 93), *range(99, 105)],
        )

        self.assertEqual(
            set(page.motor_calibration.inputs), {"tune_current"})
        self.assertFalse(page.motor_calibration.parameters)
        card = page.motor_calibration
        self.assertIs(card.parentWidget(), page)
        buttons = card.findChildren(PushButton)
        self.assertEqual([b.text() for b in buttons],
                         ["RL校准", "观测器校准", "PSIF校准", "控制器校准"])
        self.assertEqual(buttons[3].property("calibrationCommand"), "controller")
        self.assertIn("10 rad/s", card.spec.help_text)
        unsupported = {CmdId.CMD_MECH_TUNNING, CmdId.CMD_PID_TUNNING, CmdId.CMD_MIT_TUNNING}
        for card in page.findChildren(CalibrationCard):
            self.assertFalse(unsupported.intersection(cmd for cmd, _ in card.spec.actions))

        self.assertIsInstance(page.can_card, ScrollCard)
        self.assertEqual(
            set(page.can_card.parameters),
            {PARAMETERS[param_id].name for param_id in COMMUNICATION_PARAMS},
        )
        self.assertEqual(
            page.can_card.parameters[PARAMETERS[Pidx.PARAM_CAN_RATE].name].editor.count(), 2)
        mode = page.can_card.parameters[PARAMETERS[Pidx.PARAM_CAN_MODE].name].editor
        self.assertEqual(mode.count(), 3)
        self.assertEqual(mode.itemText(2), "状态反馈模式")
        self.assertTrue(page.tabs["communication"].isAncestorOf(page.can_monitor))
        self.assertNotIn("CAN 配置/CAN ID", page.parameters)

        self.assertEqual(len(page.action_buttons), 7)
        self.assertEqual(page.config_file.width(), 36)
        self.assertEqual(page.action_panel.width(), 60)
        self.assertIn(page.config_file.currentText(), page.config_file.toolTip())
        self.app.processEvents()
        for button in page.action_buttons:
            self.assertEqual(button.width(), page.config_file.width())
            self.assertEqual(button.x(), page.config_file.x())
            self.assertTrue(button.toolTip())
            self.assertEqual(button.toolTip(), button.accessibleName())
            self.assertGreaterEqual(button.receivers(SIGNAL("clicked()")), 1)

        parameter = page.parameters[Pidx.PARAM_MOTOR_RS]
        self.assertIsInstance(parameter, ParameterInput)
        self.assertEqual(parameter.protocol_id, Pidx.PARAM_MOTOR_RS)
        motor_rs = PARAMETERS[Pidx.PARAM_MOTOR_RS]
        expected_label = f"{motor_rs.name}（mΩ）"
        self.assertEqual(parameter.label.text(), expected_label)
        self.assertEqual(parameter.label.width(), ParameterInput.DEFAULT_LABEL_WIDTH)
        self.assertGreaterEqual(parameter.editor.minimumWidth(), ParameterInput.EDITOR_MIN_WIDTH)
        self.assertEqual(parameter.editor.sizePolicy().horizontalPolicy(), QSizePolicy.Policy.Expanding)
        parameter.set_label_width(210)
        self.assertEqual(parameter.label.width(), 210)
        for button in (parameter.write_button, parameter.default_button, parameter.read_button):
            self.assertEqual(button.width(), button.height())
            self.assertEqual(button.width(), 32)
            self.assertEqual(button.toolTip(), {
                parameter.write_button: "写入参数",
                parameter.default_button: "恢复默认",
                parameter.read_button: "读取参数",
            }[button])

        for key in (Pidx.PARAM_ABI_COUNT, Pidx.PARAM_ABI_FILTER, Pidx.PARAM_ABI_INDEX):
            self.assertIn(key, page.parameters)
            self.assertFalse(page.parameters[key].isHidden())
        self.assertEqual(page.can_format.currentText(), "经典 CAN")
        self.assertEqual(page.can_format.itemText(1), "CAN FD（预留）")
        from protocol import PARAM_INTERNAL, PARAM_DERIVED, PARAM_CALIBRATION
        from app.ripple import COEFFICIENTS
        hidden = PARAM_INTERNAL.union(COEFFICIENTS, PROFILE, [Pidx.PARAM_SINCOS_FL, Pidx.PARAM_SL_VERIFIED])
        for key, field in page.parameters.items():
            self.assertEqual(field.isHidden(), key in hidden, key)
        self.assertFalse(page.can_monitor.isHidden())
        self.assertEqual(page.can_monitor.table.columnCount(), 5)
        self.assertEqual(page.parameters[Pidx.PARAM_POSITIVE_DIR].data_type, "bool")
        self.assertEqual(page.parameters[Pidx.PARAM_POSITIVE_DIR].editor.count(), 2)
        page.set_parameter(Pidx.PARAM_MOTOR_RS, 1.25)
        self.assertEqual(page.get_parameter(Pidx.PARAM_MOTOR_RS), 1.25)

        requests = []

        def record_action(action, payload):
            requests.append((action, payload))

        page.action_requested.connect(record_action)
        try:
            page.set_device_enabled(True)
            button = next(
                button for button in page.motor_calibration.findChildren(PushButton)
                if button.text() == "RL校准"
            )
            current = page.motor_calibration.inputs["tune_current"]
            current.setText("0")
            button.clicked.emit()
            self.assertEqual(requests[-1][0], "calibration_invalid")
            current.setText("4")
            button.clicked.emit()
            current.setText("0")
            self.assertEqual(requests[-1][0], "calibrate")
            payload = requests[-1][1]
            self.assertEqual(payload["scope"], "校准")
            self.assertEqual(payload["command"], CmdId.CMD_RL_TUNNING)
            self.assertEqual(payload["values"], {"tune_current": 4.0})
            current.setText("0")
            for text in ("PSIF校准", "停止PSIF"):
                page.motor_calibration.set_psif_running(text == "停止PSIF")
                next(b for b in buttons if b.text() == text).click()
                self.assertEqual(requests[-1][0], "calibrate")
                self.assertEqual(requests[-1][1]["values"], {})
            page.motor_calibration.set_psif_running(False)
        finally:
            page.action_requested.disconnect(record_action)
            page.set_device_enabled(True)

    def test_scroll_card_is_local(self):
        w = self.window
        page = w.config_page
        w.resize(1180, 800)
        page.stack.setCurrentWidget(page.tabs["motor"])
        QTest.qWait(260)
        self.app.processEvents()
        self.assertGreater(page.motor_scroll.scroll.verticalScrollBar().maximum(), 0)
        self.assertEqual(page.motor_scroll.scroll.horizontalScrollBar().maximum(), 0)
        parent = page
        calibration_pos = page.motor_calibration.mapTo(
            parent, page.motor_calibration.rect().topLeft())
        page.motor_scroll.scroll.verticalScrollBar().setValue(
            page.motor_scroll.scroll.verticalScrollBar().maximum())
        self.app.processEvents()
        self.assertEqual(
            page.motor_calibration.mapTo(parent, page.motor_calibration.rect().topLeft()),
            calibration_pos,
        )
        w.resize(1440, 960)

    def test_parameter_constructor(self):
        parameter = ParameterInput("电流", "test/current", unit="A", label_width=92)
        self.assertEqual(parameter.label.text(), "电流（A）")
        self.assertEqual(parameter.label.width(), 92)
        self.assertEqual(parameter.editor.sizePolicy().horizontalPolicy(), QSizePolicy.Policy.Expanding)
        for button in (parameter.write_button, parameter.default_button, parameter.read_button):
            self.assertEqual(button.size().width(), 32)
            self.assertEqual(button.size().height(), 32)
        parameter.deleteLater()
        with self.assertRaises(ValueError):
            ParameterInput("电流", "test/invalid", label_width=-1)

        counter = ParameterInput("计数", 1, data_type="uint16", default=0)
        counter.set_value(65535)
        self.assertEqual(counter.value(), 65535)
        with self.assertRaises(ValueError):
            counter.set_value(65536)
        counter.deleteLater()

        flag = ParameterInput("使能", 2, data_type="bool", default=False)
        flag.set_value(True)
        self.assertTrue(flag.value())
        flag.deleteLater()

    def test_display_order_and_protocol_values(self):
        for key, expected in (
            (Pidx.PARAM_ROTOR_ENC, [("禁用", 0), ("内置", 1), ("正交", 5), ("ABI", 4),
                                    ("MT6816 (SPI)", 3), ("MT6835 (SPI)", 6), ("AS5047 (SPI)", 7)]),
            (Pidx.PARAM_CAN_RATE, [("500Kbps", 1), ("1Mbps", 0)]),
            (Pidx.PARAM_SENSORLESS, [("禁用", 0), ("HFI+SMO", 1)]),
            (Pidx.PARAM_POSITIVE_DIR, [("否", False), ("是", True)]),
        ):
            field = self.window.config_page.parameters[key]
            combo = field.editor
            self.assertEqual([(combo.itemText(i), combo.itemData(i)) for i in range(combo.count())], expected)
            # 独立控件捕获写请求，避免触发设备服务。
            isolated = ParameterInput(PARAMETERS[key].name, key, data_type=field.data_type,
                                      options=PARAMETERS[key].options)
            writes = []
            isolated.write_requested.connect(lambda pid, v: writes.append((pid, v)))
            original = field.value()
            try:
                for index, (_, value) in enumerate(expected):
                    isolated.editor.setCurrentIndex(index)
                    isolated._request_write()
                    self.assertEqual(writes[-1], (key, value))
                    field.set_value(value)
                    self.assertEqual(combo.currentIndex(), index)
                    self.assertEqual(combo.currentData(), value)
                    self.assertEqual(field.value(), value)
            finally:
                field.set_value(original)
                isolated.deleteLater()

    def test_control_page(self):
        w = self.window
        QTest.qWait(260)
        self.app.processEvents()
        page = w.control_page
        self.assertEqual(len(page.wave_ch), WAVE_CHANNEL_COUNT)
        choices = CUSTOMER_CHANNELS
        for combo in page.wave_ch:
            self.assertEqual(combo.itemText(0), "未选择")
            self.assertEqual(combo.count(), len(choices) + 1)
            for index, channel_id in enumerate(choices, 1):
                self.assertEqual(combo.itemText(index), OBSDATA[channel_id].name)
                self.assertEqual(combo.itemData(index), channel_id)
        self.assertEqual(len(page.wave_canvas.channel_colors), WAVE_CHANNEL_COUNT)
        self.assertEqual(len(page.wave_badges), WAVE_CHANNEL_COUNT)
        self.assertLessEqual(page.channel_card.width(), 250)
        self.assertEqual(len(page.action_buttons), 2)
        self.assertTrue(all(self.window.top_area.card.isAncestorOf(button)
                            for button in page.action_buttons))
        self.assertFalse(hasattr(page, "send_target"))
        for control in page.target_controls:
            self.assertIsInstance(control.send_button, ToolButton)
            self.assertTrue(control.send_button.isEnabled())
            self.assertTrue(control.send_button.toolTip())

        requests = []

        def record_action(action, payload):
            requests.append((action, payload))

        page.action_requested.connect(record_action)
        try:
            page.set_device_enabled(True)
            control = page.target_controls[0]
            control.target.setText("2.5")
            control.target.editingFinished.emit()
            control.send_button.clicked.emit()
            self.assertEqual(requests[-1], (
                "send_target", {"channel": "位置", "value": 2.5}))
        finally:
            page.action_requested.disconnect(record_action)
            page.set_device_enabled(True)

    def test_pause_freezes_same_three_phase_frame(self):
        page = ControlPage()
        try:
            self.assertFalse(any(label.isVisible() for label in page.wave_canvas.value_labels))
            page.developer_mode.setChecked(True)
            for combo, channel in zip(page.wave_ch, (Didx.DATA_CURRENT_U, Didx.DATA_CURRENT_V, Didx.DATA_CURRENT_W)):
                combo.setCurrentIndex(SCOPE_CHANNELS.index(channel) + 1)
            page._start_all_waves()
            for row, value in enumerate((-0.181, -4.503, 4.684)):
                page.add_wave_batch([row], [value])
            page.wave_canvas.update_plot()
            latest = (0.005, -4.463, 4.458)
            for row, value in enumerate(latest):
                page.add_wave_batch([row], [value])
            page._pause_all_waves()
            page.add_wave_batch([2], [-2.5])
            page._refresh_wave_values()
            for row, value in enumerate(latest):
                self.assertEqual(page.wave_canvas._display[row][-1], value)
                self.assertEqual(page.wave_values[row].text(), f"{value:.6g}")
                self.assertEqual(page.wave_canvas.value_labels[row].toPlainText(), f"{value:.6g}")
        finally:
            page.deleteLater()

    def test_ripple_capture(self):
        from app import ripple
        import numpy as np
        page = ControlPage()
        calls = []
        page.action_requested.connect(lambda a,d: calls.append((a,d)))
        try:
            page.developer_mode.setChecked(True)
            page._show_ripple()
            self.assertEqual(calls[-1], ("ripple",bytes(21)))
            page.ripple_reply(bytes([145])+bytes(21))
            for sign in (1,-1):
                page._capture_ripple()
                x = sign*np.arange(14000)*.002
                iq = sign*.25+.1*np.cos(24*x)-.05*np.sin(28*x)
                page.ripple_capture.extend(zip(x%(2*np.pi),np.full(len(x),sign*2.),iq))
                page._take_ripple(sign)
            page._ripple_send(1)
            packet = calls[-1][1]
            state,terms = ripple.unpack(bytes([145])+packet)
            self.assertEqual(state,1)
            self.assertEqual([t[0] for t in terms],[24,28])
            self.assertAlmostEqual(terms[0][1],100,delta=4)
            self.assertAlmostEqual(terms[1][2],-50,delta=3)
            page.ripple_reply(bytes([145])+packet)
            self.assertEqual(page._ripple_state,1)
            page._ripple_send(2)
            self.assertEqual(calls[-1],("ripple",bytes([2])+bytes(20)))
            page.ripple_reply(bytes([145,2])+packet[1:])
            self.assertEqual(page._ripple_state,2)
            self.assertFalse(set(a for a,d in calls)-{"wave_start","ripple"})
            with self.assertRaises(ValueError):
                ripple.unpack(bytes([145,2])+bytes(20))
            with self.assertRaises(ValueError):
                ripple.pack(1,[(24,1,0),(24,2,0)])
        finally:
            page._ripple_dialog.close()
            page.deleteLater()

    def test_speed_capture(self):
        page = ControlPage()
        requests = []
        page.action_requested.connect(lambda action, data: requests.append(action))
        try:
            page._speed_preset(False)
            self.assertEqual(requests, ["wave_start"])
            self.assertEqual([x.currentData() for x in page.wave_ch],
                             [Didx.DATA_VELOCITY_REF, Didx.DATA_VELOCITY, Didx.DATA_CURRENT])
            page.developer_mode.setChecked(True)
            page._speed_preset(True)
            self.assertEqual([x.currentData() for x in page.wave_ch],
                             [Didx.DATA_VELOCITY, Didx.DATA_CURRENT_Q_REF, Didx.DATA_CURRENT_Q])
            page.developer_mode.setChecked(False)
            self.assertEqual(page._selected_wave_channels(), [(0, Didx.DATA_VELOCITY)])
        finally:
            page.deleteLater()

    def test_speed_auto(self):
        page = ControlPage()
        service = self.window.device_service
        page.action_requested.connect(service._handle_control_action)
        page.set_mode(eMotorState.MOTOR_SPEED_MODE)
        page.speed_from.setText("5")
        page.speed_to.setText("10")
        try:
            with (patch.object(service, "control_page", page),
                  patch.object(service, "_connected", True),
                  patch.object(service, "_speed_ready", 0),
                  patch.object(service.config_page, "get_parameter", return_value=20),
                  patch.object(service.serial, "release_on_close", False),
                  patch.object(service.serial, "take_stream_frames") as frames,
                  patch.object(service, "_send_payload", return_value=True) as send):
                page.speed_watch.click()
                send.assert_not_called()
                for case in ("complete", "abort", "loss", "fault"):
                    send.reset_mock()
                    service._handle_heartbeat(codec.pack_heartbeat([eMotorState.MOTOR_SPEED_MODE, 0, 16., 25., 25.]))
                    page.speed_watch.click()
                    self.assertTrue(page.speed_testing)
                    self.assertFalse(page.speed_control.isEnabled())
                    self.assertEqual(send.call_args.args[0], CmdId.CMD_DATA_STREAM_SET)
                    service._finish_subscription(bytes([FbId.FB_EXECUTE]))
                    dt = page.wave_canvas.sample_interval_ms
                    frames.return_value = ([(0., 0., 0.)]*10, 0)
                    service._drain_stream()
                    self.assertEqual(send.call_args.args[:2], (CmdId.CMD_PID_VEL_CTRL, codec.pack_single(5)))
                    if case == "complete":
                        frames.return_value = ([(5., 5., 1.)]*int(200/dt), 0)
                        service._drain_stream()
                        self.assertEqual(send.call_args.args[:2], (CmdId.CMD_PID_VEL_CTRL, codec.pack_single(10)))
                        frames.return_value = ([(10.,5.,1.)]*int(20/dt)+[(10.,10.5,1.)]+[(10.,10.,1.)]*int(600/dt),0)
                        service._drain_stream()
                        self.assertIn("20 ms", page._speed_result)
                        self.assertIn("10.0%", page._speed_result)
                        self.assertTrue(page.speed_analysis.isEnabled())
                    elif case == "abort":
                        page.speed_watch.click()
                    elif case == "fault":
                        service._handle_heartbeat(codec.pack_heartbeat([eMotorState.MOTOR_IDLE, 1, 16., 25., 25.]))
                    else:
                        frames.return_value = ([(5.,5.,1.)]*500, 1)
                        service._drain_stream()
                    service._check_speed_test()
                    self.assertFalse(page.speed_testing)
                    self.assertTrue(page.speed_control.isEnabled())
                    self.assertEqual([x.args[0] for x in send.call_args_list],
                        [CmdId.CMD_DATA_STREAM_SET] + [CmdId.CMD_PID_VEL_CTRL]*(2 if case=="complete" else 1)
                        + [CmdId.CMD_DISABLE, CmdId.CMD_DATA_STREAM_SET])
                    service._finish_subscription(bytes([FbId.FB_EXECUTE]))
        finally:
            service._speed_timer.stop()
            service._speed_test = None
            page.deleteLater()

    def test_speed_bounds_and_timeout(self):
        from app.speed_response import SpeedTest
        for values in [("", 2), (2, 2), (3, -21), ("nan", 5), (0, "inf")]:
            with self.assertRaises(ValueError):
                SpeedTest(values, 20, 10)
        test = SpeedTest((0, -10), 20, 10)
        with self.assertRaises(ValueError):
            test.check(12)

    def test_speed_waits_for_tracking_and_handles_ramp(self):
        import numpy as np
        from app.speed_response import SpeedTest
        test = SpeedTest((1, 20), 20, 10)
        ref = np.ones(200)
        self.assertEqual(test.advance(10, ref, ref, 1, 1), 1)
        self.assertIsNone(test.advance(10.2, ref, np.zeros(200), 200, 1))
        self.assertEqual(test.advance(10.4, ref, ref, 200, 1), 20)
        ramp = np.r_[ref, np.arange(2, 21)]
        test.advance(10.5, ramp, ramp, 19, 1)
        for n in (300, 600):
            data = np.r_[ramp, np.full(n, 20)]
            test.advance(10.5+n/1000, data, data, 300, 1)
        self.assertIn("跳过阶跃", test.report)
        self.assertIn("20.00", test.summary)

    def test_speed_ramp_analysis(self):
        from app.speed_response import analyze_speed
        ref = [0]*200 + list(range(1, 10)) + [10]*200
        self.assertIn("跳过阶跃", analyze_speed(ref, ref, .5))
        with self.assertRaises(ValueError):
            analyze_speed(ref, ref[:-1], .5)
        with self.assertRaises(ValueError):
            analyze_speed(ref + [5]*200, ref + [5]*200, 1)

    def test_developer_wave_channels(self):
        page = ControlPage()
        requests = []
        page.action_requested.connect(lambda action, data: requests.append((action, data)))
        try:
            self.assertFalse(page.developer_mode.isChecked())
            self.assertNotIn(Didx.DATA_PEAK_MAX_US, CUSTOMER_CHANNELS)
            self.assertNotIn(Didx.DATA_CAN_BUS_OFF, CUSTOMER_CHANNELS)
            page.wave_ch[0].setCurrentIndex(1)
            requests.clear()
            page.developer_mode.setChecked(True)
            self.assertFalse(requests)
            for combo in page.wave_ch:
                self.assertEqual(tuple(combo.itemData(i) for i in range(1, combo.count())), SCOPE_CHANNELS)
            for row in (1, 2):
                page.wave_ch[row].setCurrentIndex(SCOPE_CHANNELS.index(Didx.DATA_SL_STAGE) + 1)
            page._start_all_waves()
            requests.clear()
            page.developer_mode.setChecked(False)
            self.assertEqual(requests, [("wave_start", {"channels": [(0, Didx.DATA_CURRENT)]})])
            self.assertEqual(page._wave_rows, [True, False, False])
            self.assertIsNone(page.wave_ch[1].currentData())
            page.developer_mode.setChecked(True)
            page.wave_ch[0].setCurrentIndex(SCOPE_CHANNELS.index(Didx.DATA_CURRENT_D) + 1)
            requests.clear()
            page.developer_mode.setChecked(False)
            self.assertEqual(requests, [("wave_stop", None)])
        finally:
            page.deleteLater()

    def test_wave_channel_change_resubscribes(self):
        page = ControlPage()
        requests = []
        page.action_requested.connect(
            lambda action, payload: requests.append((action, payload)))
        try:
            page.wave_ch[0].setCurrentIndex(1)
            self.assertEqual(requests, [("wave_start", {"channels": [(0, Didx.DATA_CURRENT)]})])
            page._pause_all_waves()
            self.assertEqual(requests[-1], ("wave_stop", None))
            page.wave_ch[0].setCurrentIndex(2)
            self.assertEqual(requests[-1][0], "wave_start")
            page.wave_ch[0].setCurrentIndex(1)

            page.add_wave_data(0, 1.0)
            page._refresh_wave_values()
            self.assertIsNotNone(page.wave_canvas._channel_view(0))

            requests.clear()
            page.wave_ch[0].setCurrentIndex(2)
            # 采样中改通道：清空旧波形 + 立即按新通道重新订阅。
            self.assertEqual(page.wave_values[0].text(), "--")
            self.assertIsNone(page.wave_canvas._channel_view(0))
            self.assertEqual(len(requests), 1)
            action, payload = requests[0]
            self.assertEqual(action, "wave_start")
            self.assertEqual(
                payload["channels"],
                [(0, page.wave_ch[0].currentData())],
            )

            # 取消通道（未选择）同样立即生效。
            requests.clear()
            page.wave_ch[0].setCurrentIndex(0)
            self.assertEqual(requests[0], ("wave_stop", None))
        finally:
            page.action_requested.disconnect()
            page.deleteLater()

    def test_waveform_refresh_and_wheel_zoom(self):
        import pyqtgraph as pg

        self.assertEqual(pg.Qt.QT_LIB, "PySide6")
        canvas = WaveformWidget(max_points=30)
        self.addCleanup(canvas.deleteLater)
        self.addCleanup(canvas.close)
        canvas.show()
        for row in range(3):
            canvas.add_waveform_data(row, [row + 1., 2., 3., 4.])
        QTest.qWait(100)  # 由 16 ms 定时器实际刷新，不手动调用绘制函数。
        for row, curve in enumerate(canvas.curves):
            self.assertEqual(curve.getData()[1].tolist(), [row + 1., 2., 3., 4.])
        canvas.auto_scale_axes()
        plot = canvas.plot_widget
        self.assertEqual(plot.getAxis("left").labelText, "幅值")
        self.assertFalse(plot.grab().isNull())
        viewport = plot.viewport()
        center = viewport.rect().center()

        def zoom(modifier):
            event = QWheelEvent(center, viewport.mapToGlobal(center), QPoint(), QPoint(0, 120),
                                Qt.MouseButton.NoButton, modifier, Qt.ScrollPhase.ScrollUpdate, False)
            self.app.sendEvent(viewport, event)
            self.assertTrue(event.isAccepted())
            return plot.viewRange()

        x, y = plot.viewRange()
        x1, y1 = zoom(Qt.KeyboardModifier.NoModifier)
        self.assertEqual(x1, x)
        self.assertLess(y1[1] - y1[0], y[1] - y[0])
        self.assertEqual((canvas.auto_x, canvas.auto_y), (True, False))
        x2, y2 = zoom(Qt.KeyboardModifier.ShiftModifier)
        self.assertLess(x2[1] - x2[0], x1[1] - x1[0])
        self.assertEqual(y2, y1)
        self.assertFalse(canvas.auto_x)
        QTest.mouseDClick(viewport, Qt.MouseButton.LeftButton, pos=center)
        QTest.mouseRelease(viewport, Qt.MouseButton.LeftButton, pos=center)
        self.assertTrue(canvas.auto_x and canvas.auto_y)

    def test_waveform_draw_reuses_buffer(self):
        from PySide6.QtCore import QPointF
        canvas = WaveformWidget(max_points=4, min_view_points=2, max_view_points=3)
        canvas.show()
        try:
            canvas.add_waveform_data(0, [1.0, 2.0, 3.0])
            canvas._batch_update_plot()
            # 刷新只重画有数据的通道，其余通道保持空。
            self.assertEqual(len(canvas.curves[0].getData()[1]), 3)
            self.assertIsNone(canvas.curves[1].getData()[1])

            # 悬停复用绘制缓存，不再重建整段数组。
            center = canvas.plot_widget.sceneBoundingRect().center()
            with patch.object(
                    WaveformWidget, "_channel_view",
                    side_effect=AssertionError("悬停不应重建数组")):
                canvas._on_mouse_hover(QPointF(center))

            # 强制全量刷新与批量刷新走同一条绘制路径。
            with patch.object(canvas, "_redraw") as redraw:
                canvas._batch_update_plot()
                redraw.assert_not_called()  # 没有脏通道就不重画
                canvas.add_waveform_data(1, 5.0)
                canvas._batch_update_plot()
                redraw.assert_called_once_with([1])
        finally:
            canvas.deleteLater()

    def test_engineering_units_preserve_raw_values(self):
        for unit, scale, label in (("Ω", 1000, "mΩ"), ("H", 1000000, "µH"), ("Wb", 1000, "mWb")):
            field = ParameterInput("参数", 1, unit=unit)
            raw = 1.234567891 / scale
            field.set_value(raw)
            self.assertIn(label, field.label.text())
            self.assertEqual(field.editor.text(), "1.23457")
            field.editor.editingFinished.emit()
            self.assertEqual(field.value(), raw)
            field.editor.setText("3.75")
            writes = []
            field.write_requested.connect(lambda _, value: writes.append(value))
            field._request_write()
            self.assertEqual(writes, [3.75 / scale])
            field.deleteLater()

    def test_gain_units_and_round_trip(self):
        from app.parameter_input import parameter_text
        for gain, unit, raw, shown, edited in (
            (Pidx.PARAM_DCLKP, "mV/A", 0.028, "28", 0.0125),
            (Pidx.PARAM_QCLKP, "mV/A", 0.028, "28", 0.0125),
            (Pidx.PARAM_DCLKI, "mV/(A·ms)", 328.5, "328.5", 12.5),
            (Pidx.PARAM_QCLKI, "mV/(A·ms)", 328.5, "328.5", 12.5),
            (Pidx.PARAM_VLKP, "A/(rad/s)", 0.1, "0.1", 12.5),
            (Pidx.PARAM_VLKI, "A/rad", 1.0, "1", 12.5),
            (Pidx.PARAM_FWLKP, "A", 2.5, "2.5", 12.5),
            (Pidx.PARAM_FWLKI, "A/s", 10.0, "10", 12.5),
        ):
            field = self.window.config_page.parameters[gain]
            original = field.value()
            try:
                field.set_value(raw)
                self.assertIn(f"（{unit}）", field.label.text())
                self.assertEqual(field.editor.text(), shown)
                self.assertEqual(parameter_text(PARAMETERS[gain], raw), f"{shown} {unit}")
                self.assertEqual(field.value(), raw)
                field.editor.setText("12.5")
                self.assertEqual(field.value(), edited)
            finally:
                field.set_value(original)

    def test_control_panel_fixed(self):
        w = self.window
        self.assertFalse(hasattr(w.top_area, "control_toggle"))
        with patch.object(w.device_service.serial, "send") as send:
            for name in ("log", "motor"):
                w.config_page.page_buttons[name].click()
                QTest.qWait(100)
                self.assertTrue(w.control_page.isVisible())
                self.assertTrue(w.top_area.card.isAncestorOf(w.control_page))
            send.assert_not_called()

    def test_rl_phase_log(self):
        import struct
        s = self.window.device_service
        self.addCleanup(s._cancel_reads)
        with patch.object(s, "_connected", True), patch.object(s, "_event") as event, \
                patch.object(s.serial, "send", return_value=True), patch.object(s.config_page, "set_protocol_parameter"):
            ok = bytes([FbId.FB_EXECUTE, 0])
            for direct, value in ((True, .1), (False, .1), (False, 0)):
                event.reset_mock()
                s._on_frame(CmdId.CMD_RL_TUNNING, ok + (struct.pack("<3f", .1, .1, .1) if direct else b""))
                if not direct:
                    for key in list(s._reads):
                        meta = PARAMETERS[key]
                        val = value if key in (Pidx.PARAM_MOTOR_RU, Pidx.PARAM_MOTOR_RV, Pidx.PARAM_MOTOR_RW) else meta.default
                        s._on_frame(CmdId.CMD_PARAM_READ, codec.pack_param(meta, val))
                log = str(event.call_args_list)
                self.assertIn("Ru=100.000 mΩ，Rv=100.000 mΩ，Rw=100.000 mΩ" if value else "单轴 Rs 辨识", log)
                if value:
                    self.assertIn("不平衡度", log)
                s._cancel_reads()

    def test_paired_stream_negotiation(self):
        service = self.window.device_service
        page = ControlPage()
        try:
            with (patch.object(service, "control_page", page),
                  patch.object(service, "_connected", True),
                  patch.object(service, "_timed_stream", True),
                  patch.object(service, "_paired_stream", True),
                  patch.object(service.serial, "_usb", object()),
                  patch.object(service, "_wave_map", {0: Didx.DATA_POSITION}),
                  patch.object(service, "_send_payload", return_value=True) as send):
                service._set_subscription()
                self.assertTrue(send.call_args.args[1].endswith(codec.STREAM_PAIR))
                service._finish_subscription(bytes([FbId.FB_EXECUTE]))
                self.assertEqual(page.wave_canvas.window_points(), 6000)
                service._wave_map = {1: Didx.DATA_VELOCITY}
                service._set_subscription()
                service._finish_subscription(bytes([FbId.FB_FAILURE]))
                self.assertTrue(send.call_args.args[1].endswith(codec.STREAM_TIMED))
                service._finish_subscription(bytes([FbId.FB_EXECUTE]))
                self.assertEqual(page.wave_canvas.window_points(), 3000)
                service._wave_map = {}
                service._set_subscription()
                service._finish_subscription(bytes([FbId.FB_EXECUTE]))
        finally:
            page.deleteLater()

    def test_waveform_x_window_follows_sample_rate(self):
        canvas = WaveformWidget(max_points=4000)
        try:
            # 固件 1ms 一帧、显示 3s → 3000 点。
            self.assertEqual(canvas.window_points(), 3000)
            # 采样率变化只影响跨度，与波形幅度无关。
            canvas.set_sample_interval(1.25)
            self.assertEqual(canvas.window_points(), 2400)
            self.assertEqual(canvas.window_points(), 2400)
            # 换算结果超过缓冲容量时按容量截断：没有的数据画不出来。
            canvas.set_sample_interval(0.5)
            self.assertEqual(canvas.window_points(), canvas.max_points)
            canvas.set_sample_interval(0.1)
            self.assertEqual(canvas.window_points(), canvas.max_points)
            # 采样间隔未知时退回 max_view_points。
            canvas.set_sample_interval(None)
            self.assertEqual(canvas.window_points(), canvas.max_view_points)

            canvas.set_sample_interval(1.0)
            for value in range(3500):
                canvas.add_waveform_data(0, float(value % 100))
            canvas.auto_scale_x_axis()
            x_range = canvas.plot_widget.getViewBox().viewRange()[0]
            self.assertAlmostEqual(x_range[1], 3500, places=3)
            self.assertAlmostEqual(x_range[1] - x_range[0], 3000, places=3)

            # 数据不足一个窗口时左对齐到 0。
            canvas.clear_waveforms()
            canvas.add_waveform_data(0, 1.0)
            canvas.auto_scale_x_axis()
            x_range = canvas.plot_widget.getViewBox().viewRange()[0]
            self.assertAlmostEqual(x_range[0], 0, places=3)
            self.assertAlmostEqual(x_range[1], 3000, places=3)
        finally:
            canvas.deleteLater()

    def test_waveform_ring_buffer(self):
        canvas = WaveformWidget(max_points=4, min_view_points=2, max_view_points=3)
        try:
            for value in (1.0, 2.0, 3.0, 4.0):
                canvas.add_waveform_data(0, value)
            self.assertEqual(
                canvas._channel_view(0).tolist(), [1.0, 2.0, 3.0, 4.0])
            # 缓冲满后环形覆盖最旧数据，顺序仍是旧 → 新。
            canvas.add_waveform_data(0, [5.0, 6.0])
            self.assertEqual(
                canvas._channel_view(0).tolist(), [3.0, 4.0, 5.0, 6.0])
            # 同一采样值可同时写入多行（多行订阅同一信号）。
            canvas.add_waveform_data((1, 2), 7.0)
            self.assertEqual(canvas._channel_view(1).tolist(), [7.0])
            self.assertEqual(canvas._channel_view(2).tolist(), [7.0])
            self.assertIsNone(canvas._channel_view(3))
            canvas.clear_waveforms()
            self.assertIsNone(canvas._channel_view(0))
        finally:
            canvas.deleteLater()

    def test_fault_heartbeat_logged_once(self):
        service = self.window.device_service
        service.terminal.clear_log()
        try:
            for code in (0, 1, 1, 1, 0):
                service._handle_heartbeat(codec.pack_heartbeat([1, code, 48.0, 40.0, 41.0]))
            self.assertEqual(service.terminal.output.toPlainText().count("电机故障"), 1)
        finally:
            service._clear_status()

    def test_stream_frames_skip_terminal(self):
        service = self.window.device_service
        service.terminal.clear_log()
        with patch.object(service, "_stream_channels", []):
            service._on_frame(
                CmdId.CMD_DATA_STREAM,
                codec.pack_data_stream([Didx.DATA_POSITION], [1.0]))
            service._on_frame(
                CmdId.CMD_HEARTBEAT,
                codec.pack_heartbeat([1, 0, 48.0, 40.0, 41.0]))
        self.assertEqual(service.terminal.output.toPlainText().strip(), "")
        service._on_frame(CmdId.CMD_PARAM_WRITE, bytes([FbId.FB_EXECUTE]))
        self.assertEqual(service.terminal.output.toPlainText(), "")
        service._on_frame(CmdId.CMD_FAULT_LOG, b"fault detail")
        self.assertIn("fault detail", service.terminal.output.toPlainText())
        service._on_frame(CmdId.CMD_CONNECT, b"")
        self.assertIn("CMD_CONNECT", service.terminal.output.toPlainText())

    def test_data_stream_subscription_mapping(self):
        page = ControlPage()
        service = self.window.device_service
        try:
            with patch.object(service, "control_page", page), \
                    patch.object(service, "_connected", True), \
                    patch.object(service, "_send_payload", return_value=True):
                service._wave_map = {
                    0: Didx.DATA_POSITION, 1: Didx.DATA_POSITION, 2: Didx.DATA_VELOCITY,
                }
                service._set_subscription()
                self.assertFalse(service._stream_channels)
                service._finish_subscription(bytes([FbId.FB_EXECUTE]))
                self.assertEqual(service._stream_channels, (Didx.DATA_POSITION, Didx.DATA_VELOCITY))

                payload = codec.pack_data_stream(service._stream_channels, [1.5, -2.5])
                with patch.object(service.serial, "take_stream_frames", return_value=([codec.StreamDecoder(service._stream_channels).decode(payload)] * 2, 0)):
                    service._drain_stream()
                self.assertEqual(page.wave_canvas._channel_view(0).tolist(), [1.5, 1.5])
                self.assertEqual(page.wave_canvas._channel_view(1).tolist(), [1.5, 1.5])
                self.assertEqual(page.wave_canvas._channel_view(2).tolist(), [-2.5, -2.5])

                service._wave_map = {}
                service._set_subscription()
                service._finish_subscription(bytes([FbId.FB_EXECUTE]))
                self.assertEqual(service._stream_channels, ())
        finally:
            page.deleteLater()

    def test_slider_changes_send_targets(self):
        page = ControlPage()
        service = self.window.device_service
        page.action_requested.connect(service._handle_control_action)
        cases = [
            (eMotorState.MOTOR_OPENLOOP, page.openloop_duty, None,
             CmdId.CMD_OPENLOOP_CTRL, lambda: codec.pack_openloop_ctrl(50, 0)),
            (eMotorState.MOTOR_OPENLOOP, page.openloop_control, None,
             CmdId.CMD_OPENLOOP_CTRL, lambda: codec.pack_openloop_ctrl(50, 3.14)),
            (eMotorState.MOTOR_OPENLOOP, page.openloop_control,
             lambda: page.openloop_kind.setCurrentIndex(1),
             CmdId.CMD_OPENLOOP_CTRL, lambda: codec.pack_openloop_ctrl(50, 100)),
            (eMotorState.MOTOR_CURRENT_MODE, page.current_control, None,
             CmdId.CMD_CUR_TAU_CTRL, lambda: codec.pack_current_torque(5)),
            (eMotorState.MOTOR_CURRENT_MODE, page.torque_control,
             lambda: page.current_kind.setCurrentIndex(1),
             CmdId.CMD_CUR_TAU_CTRL, lambda: codec.pack_current_torque(2.5)),
            (eMotorState.MOTOR_SPEED_MODE, page.speed_control, None,
             CmdId.CMD_PID_VEL_CTRL, lambda: codec.pack_single(50)),
            (eMotorState.MOTOR_POSITION_MODE, page.position_control, None,
             CmdId.CMD_PID_POS_CTRL, lambda: codec.pack_single(90)),
            (eMotorState.MOTOR_MIT_MODE, page.mit_position, None,
             CmdId.CMD_MIT_CTRL, lambda: codec.pack_mit_ctrl(90)),
        ]
        try:
            with patch.object(service, "control_page", page), \
                    patch.object(service, "_connected", True), \
                    patch.object(service.serial, "send", return_value=True) as send:
                for mode, control, setup, command, expected in cases:
                    with self.subTest(mode=mode, channel=control.name, setup=setup):
                        page.set_mode(mode)
                        if setup:
                            setup()
                        send.reset_mock()
                        control.slider.setValue(5000)
                        send.assert_called_once_with(command, expected())
                        # 同值不重复发送；手动发送按钮仍然可用。
                        control.slider.setValue(5000)
                        send.assert_called_once_with(command, expected())
                        control.send_button.clicked.emit()
                        self.assertEqual(send.call_count, 2)

                send.reset_mock()
                service._connected = False
                page.mit_position.slider.setValue(2500)
                send.assert_not_called()
        finally:
            page.deleteLater()

    def test_target_updates_do_not_send(self):
        page = ControlPage()
        requests = []
        page.action_requested.connect(lambda action, payload: requests.append((action, payload)))
        try:
            control = page.openloop_control
            control.slider.setValue(5000)
            requests.clear()
            page.openloop_kind.setCurrentIndex(1)
            control.maximum.setText("0")
            control.maximum.editingFinished.emit()
            control.maximum.setText("-10")
            control.maximum.editingFinished.emit()
            page.set_targets({"位置": 2.5, "速度": 3, "电流": 1})
            self.assertEqual(requests, [])
            control.slider.setValue(5000)
            self.assertEqual(requests, [
                ("send_target", {"channel": "开环速度", "value": -5.0}),
            ])
            requests.clear()
            # 非零滑条改成零跨度，也不应下发控制命令。
            control.maximum.setText("0")
            control.maximum.editingFinished.emit()
            self.assertEqual(requests, [])
        finally:
            page.deleteLater()

    def test_ctrl_config_core_reset_and_mit_branch(self):
        service = self.window.device_service
        page = self.window.control_page
        mode_control = {
            eMotorState.MOTOR_OPENLOOP: lambda: page.openloop_kind.setCurrentIndex(1),
            eMotorState.MOTOR_CURRENT_MODE:
                lambda: page.current_kind.setCurrentIndex(1),
            eMotorState.MOTOR_SPEED_MODE: lambda: None,
            eMotorState.MOTOR_POSITION_MODE: lambda: None,
            eMotorState.MOTOR_MIT_MODE: lambda: None,
        }
        try:
            with patch.object(service, "_connected", True), \
                    patch.object(service.serial, "send", return_value=True) as send:
                for mode, control in (
                    (eMotorState.MOTOR_OPENLOOP, 1),
                    (eMotorState.MOTOR_CURRENT_MODE, 1),
                    (eMotorState.MOTOR_SPEED_MODE, 0),
                    (eMotorState.MOTOR_POSITION_MODE, 0),
                ):
                    with self.subTest(mode=mode):
                        page.set_mode(mode)
                        mode_control[mode]()
                        send.reset_mock()
                        service._handle_control_action("enable", None)
                        # 使能只发一次配置，不再补发目标值。
                        send.assert_called_once_with(
                            CmdId.CMD_CTRL_CONFIG,
                            codec.pack_ctrl_config(mode, control),
                        )

                page.set_mode(eMotorState.MOTOR_MIT_MODE)
                send.reset_mock()
                with patch.object(service.config_page, "get_parameter", side_effect=ValueError("invalid")):
                    service._handle_control_action("enable", {})
                send.assert_not_called()
                service._handle_control_action("enable", {})
                self.assertEqual(send.call_count, 1)
                self.assertEqual(send.call_args_list[0][0][0], CmdId.CMD_CTRL_CONFIG)
                payload = send.call_args_list[0][0][1]
                self.assertEqual(len(payload), 8)
                self.assertEqual(payload[0], eMotorState.MOTOR_MIT_MODE)

                send.reset_mock()
                service._handle_status_action("core_reset")
                send.assert_called_once_with(CmdId.CMD_CORE_NRST, b"")
        finally:
            page.openloop_kind.setCurrentIndex(0)
            page.set_mode(eMotorState.MOTOR_OPENLOOP)

    def test_status_bar_reset_buttons_emit_actions(self):
        status = self.window.top_area
        actions = []
        status.action_requested.connect(actions.append)
        try:
            status.reset_button.clicked.emit()
            status.system_reset_button.clicked.emit()
            self.assertEqual(actions, ["core_reset", "system_reset"])
        finally:
            status.action_requested.disconnect(actions.append)

    def test_target_ranges(self):
        page = self.window.control_page
        for control in page.target_controls:
            self.assertEqual(control.minimum.text(), "0")
            self.assertEqual(control.minimum.accessibleName(),
                             control.target.accessibleName().replace("目标值", "最小值"))
            for end in (10, -10):
                control.maximum.setText(str(end))
                control.maximum.editingFinished.emit()
                control.slider.setValue(5000)
                self.assertAlmostEqual(float(control.target.text()), end / 2)
                control.target.setText(str(end / 4))
                control.target.editingFinished.emit()
                self.assertEqual(control.slider.value(), 2500)
                control.slider.setValue(10000)
                self.assertAlmostEqual(float(control.target.text()), end)
            control.maximum.setText("0")
            control.maximum.editingFinished.emit()
            self.assertFalse(control.slider.isEnabled())
            self.assertEqual(float(control.target.text()), 0)
            control.maximum.setText("10")
            control.maximum.editingFinished.emit()
            control.slider.setValue(5000)
            self.assertEqual(float(control.target.text()), 5)
            control.maximum.setText("10")
        self.assertIn("A", page.targets[2].toolTip())

    def test_control_modes(self):
        page = self.window.control_page
        # 其他测试可能切换过模式，先回到开环页再验证。
        page.set_mode(eMotorState.MOTOR_OPENLOOP)
        self.assertIsInstance(page.mode_combo, ComboBox)
        self.assertEqual(page.mode_stack.count(), len(MODE_PAGE_MODES))
        self.assertEqual(page.mode_combo.count(), len(MODE_PAGE_MODES))
        self.assertEqual(page.mode_combo.currentText(), MODE_PAGE_MODES[0][0])
        self.assertTrue(page.enable_button.isEnabled())
        self.assertEqual(page.get_mode(), eMotorState.MOTOR_OPENLOOP)
        self.assertEqual(page.mode_stack.currentIndex(), 0)
        self.assertFalse(page.mode_combo.isHidden())
        self.assertEqual(page.mode_combo.currentIndex(), 0)

        page.set_mode(eMotorState.MOTOR_OPENLOOP)
        self.assertEqual(page.mode_stack.currentIndex(), 0)
        self.assertEqual(page.mode_combo.currentIndex(), 0)
        self.assertEqual(page.openloop_kind.count(), 2)
        self.assertEqual(page.openloop_control.name, "开环角度")
        self.assertEqual(page.openloop_control.label.text(), "开环角度(rad)")
        page.openloop_kind.setCurrentIndex(1)
        self.assertEqual(page.openloop_control.name, "开环速度")
        self.assertEqual(page.openloop_control.label.text(), "开环速度(rad/s)")
        self.assertEqual(page.openloop_control.maximum.text(), "200")

        page.set_mode(eMotorState.MOTOR_CURRENT_MODE)
        self.assertEqual(page.mode_stack.currentIndex(), 1)
        self.assertFalse(page.is_torque_mode())
        self.assertEqual(page.current_control.name, "电流")
        self.assertEqual(page.current_control.label.text(), "电流(A)")
        page.current_kind.setCurrentIndex(1)
        self.assertEqual(page.mode_stack.currentIndex(), 1)
        self.assertTrue(page.is_torque_mode())
        self.assertEqual(page.torque_control.name, "力矩")
        self.assertEqual(page.torque_control.label.text(), "力矩(N·m)")

        page.set_mode(eMotorState.MOTOR_SPEED_MODE)
        self.assertEqual(page.mode_stack.currentIndex(), 2)
        page.set_mode(eMotorState.MOTOR_POSITION_MODE)
        self.assertEqual(page.mode_stack.currentIndex(), 3)

        page.set_mode(eMotorState.MOTOR_MIT_MODE)
        self.assertEqual(page.mode_stack.currentIndex(), 4)
        self.assertFalse(hasattr(page, "mit_csv_path"))
        self.assertTrue(page.mit_position.isVisibleTo(page.mode_stack))
        self.assertTrue(page.enable_button.isEnabled())

        # 下拉框只切页，不发送模式命令。
        page.set_mode(eMotorState.MOTOR_OPENLOOP)
        page.mode_combo.setCurrentIndex(1)
        self.assertEqual(page.mode_stack.currentIndex(), 1)
        self.assertEqual(page.get_mode(), eMotorState.MOTOR_CURRENT_MODE)

        requests = []

        def record_action(action, payload):
            requests.append((action, payload))

        page.action_requested.connect(record_action)
        try:
            page.set_mode(eMotorState.MOTOR_OPENLOOP)
            page.mode_combo.setCurrentIndex(1)
            self.assertEqual(requests, [])

            page.enable_button.clicked.emit()
            self.assertEqual(requests[-1][0], "enable")

            page.set_mode(eMotorState.MOTOR_MIT_MODE)
            page.set_device_enabled(True)
            requests.clear()
            page.enable_button.clicked.emit()
            self.assertEqual(requests, [("enable", None)])
        finally:
            page.action_requested.disconnect(record_action)
            page.set_device_enabled(True)
            page.openloop_kind.setCurrentIndex(0)
            page.set_mode(eMotorState.MOTOR_OPENLOOP)

    def test_parameter_defaults_from_preset(self):
        page = self.window.config_page
        preset = self.window.device_service.config_store.load("default")
        self.window.device_service._load_config("default", announce=False)
        for parameter in page.parameters.values():
            meta = PARAMETERS.get(parameter.protocol_id)
            if meta is not None and meta.id_name in preset and not parameter.read_only:
                self.assertEqual(parameter.value(), preset[meta.id_name])

    def test_fluent_text_dialog(self):
        from app.dialogs import TextInputDialog
        from qfluentwidgets.components.dialog_box import MessageBoxBase

        dialog = TextInputDialog("保存配置", "配置名称：", "default", self.window)
        try:
            self.assertIsInstance(dialog, MessageBoxBase)
            self.assertEqual(dialog.value(), "default")
        finally:
            dialog.close()

    def test_status_bar_firmware_row(self):
        from app.status_bar import TOOL_VERSION
        status = self.window.top_area
        self.assertEqual(status.sw_version.text(), "Xmdr-Tool V" + TOOL_VERSION)
        status.set_firmware_version("1.2.3", "Xmdr-S")
        self.assertEqual(status.fw_version.text(), "Xmdr-S V1.2.3")
        status.set_firmware_version("—")
        self.assertEqual(status.fw_version.text(), "未连接")

        # 固件栏只读，点击直接弹文件对话框；选中前烧录不可用。
        firmware = status.firmware_file
        firmware.firmware_path = ""
        firmware.setText("")
        self.assertIsInstance(status.flash_but, ToolButton)
        self.assertEqual(status.flash_but.text(), "")
        status.flash_but.setEnabled(False)
        self.assertTrue(firmware.isReadOnly())
        self.assertFalse(status.flash_but.isEnabled())
        with patch("app.status_bar.QFileDialog.getOpenFileName",
                   return_value=("/tmp/firmware.bin", "")):
            firmware.choose_file()
        self.assertEqual(firmware.firmware_path, "/tmp/firmware.bin")
        self.assertEqual(firmware.text(), "firmware.bin")
        self.assertEqual(firmware.toolTip(), "/tmp/firmware.bin")
        self.assertTrue(status.flash_but.isEnabled())

        # 日志终端就是状态栏的单行显示框，只保留最新一条输出。
        self.assertTrue(status.host_output.isReadOnly())
        status.set_host_text("第一行")
        status.set_host_text("第二行")
        self.assertEqual(status.host_output.text(), "第二行")

        actions = []
        status.action_requested.connect(actions.append)
        try:
            status.flash_but.clicked.emit()
            self.assertEqual(actions, ["flash_firmware"])
        finally:
            status.action_requested.disconnect(actions.append)
            firmware.firmware_path = ""
            firmware.setText("")
            status.flash_but.setEnabled(False)

    def test_flash_firmware_guards(self):
        service = self.window.device_service
        status = self.window.top_area
        status.firmware_file.firmware_path = ""
        with patch("app.services.device_service.QProcess") as process_cls:
            service._flash_firmware()
            process_cls.assert_not_called()
        self.assertIn("请先点击固件栏选择固件文件", status.host_output.text())
        # 烧录进行中不允许重复启动。
        with patch.object(service, "_flash_process", object()), \
                patch("app.services.device_service.QProcess") as process_cls:
            service._flash_firmware()
            process_cls.assert_not_called()

    def test_flash_firmware_builds_dfu_command(self):
        import tempfile
        from PySide6.QtCore import QProcess
        service = self.window.device_service
        status = self.window.top_area
        with tempfile.NamedTemporaryFile(suffix=".bin") as tmp:
            tmp.write(b"\x00" * 16)
            tmp.flush()
            status.firmware_file.firmware_path = tmp.name
            entry = {"transport": "usb", "type": "XDr-S BL",
                     "vid": 0x0483, "pid": 0x5761, "device": "usb:0483:5761:1:2"}
            try:
                with patch.object(status.com_port, "currentData", return_value=entry), \
                        patch("app.services.device_service.QProcess") as process_cls:
                    process = process_cls.return_value
                    service._flash_firmware()
                    process.setProgram.assert_called_once_with("dfu-util")
                    process.setArguments.assert_called_once_with(
                        ["-d", "0483:5761", "-a", "0", "-D", tmp.name])
                    process.start.assert_called_once_with()
                    self.assertIs(service._flash_process, process)
                    self.assertFalse(status.flash_but.isEnabled())
                # 退出枚举比较要用真实 QProcess，放在 patch 之外模拟正常退出。
                service._flash_finished(process, 0, QProcess.ExitStatus.NormalExit)
                self.assertIsNone(service._flash_process)
                self.assertTrue(status.flash_but.isEnabled())
                self.assertEqual(status.host_output.text(), "烧录完成")
            finally:
                status.firmware_file.firmware_path = ""
                status.flash_but.setEnabled(False)

    def test_page_and_status_api(self):
        w = self.window
        status = w.top_area
        status.update_status({"voltage": "48.0 V", "state": "运行"})
        self.assertEqual(status.indicators["voltage"].text(), "48.0 V")
        self.assertEqual(status.indicators["state"].text(), "运行")

        w.config_page.set_parameter(Pidx.PARAM_MOTOR_RS, 1.25)
        self.assertEqual(w.config_page.get_parameter(Pidx.PARAM_MOTOR_RS), 1.25)
        self.assertIn(Pidx.PARAM_MOTOR_RS, w.config_page.parameters)
        w.control_page.set_targets({"位置": "2.5"})
        self.assertEqual(w.control_page.targets[0].text(), "2.50")
        w.terminal_page.set_log("test")
        self.assertEqual(w.terminal_page.output.toPlainText(), "test")

    def test_business_layer(self):
        w = self.window
        service = w.device_service
        self.assertIn("default", service.config_store.names())
        stored = service.config_store.load("default")
        service._load_config("default", announce=False)
        if "PARAM_MOTOR_RS" in stored:
            self.assertAlmostEqual(
                w.config_page.get_parameter(Pidx.PARAM_MOTOR_RS),
                float(stored["PARAM_MOTOR_RS"]),
                places=9,
            )
        values = service._collect_config_values()
        self.assertIn("PARAM_MOTOR_RS", values)

        self.assertEqual(
            service._build_target_payload("位置", 0.0)[0], CmdId.CMD_PID_POS_CTRL)
        w.control_page.set_mode(eMotorState.MOTOR_MIT_MODE)
        self.assertEqual(
            service._build_target_payload("位置", 0.0)[0], CmdId.CMD_MIT_CTRL)
        w.control_page.set_mode(eMotorState.MOTOR_IDLE)

        packet = service.serial._build_packet(CmdId.CMD_CONNECT, b"")
        self.assertEqual(packet[0], UartFrame.UART_PACKET_HEAD)
        self.assertEqual(packet[-1], UartFrame.UART_PACKET_TAIL)
        self.assertEqual(packet[1], CmdId.CMD_CONNECT)
        self.assertEqual(len(packet), 5)
        received = []
        service.serial.frame_received.connect(
            lambda cmd_id, data: received.append((cmd_id, data)))
        service.serial._buffer = bytearray(packet)
        service.serial._parse_buffer()
        self.assertEqual(received, [(CmdId.CMD_CONNECT, b"")])

    def test_payload_codec(self):
        rs = PARAMETERS[Pidx.PARAM_MOTOR_RS]
        payload = codec.pack_param(rs, 1.25)
        meta, value = codec.unpack_param(payload)
        self.assertEqual(meta.id, rs.id)
        self.assertAlmostEqual(value, 1.25)

        records = [
            (PARAMETERS[Pidx.PARAM_MOTOR_TYPE], 1),
            (PARAMETERS[Pidx.PARAM_MOTOR_POLEPAIRS], 7),
        ]
        batch = codec.pack_params_all_write(records)
        start, restored = codec.unpack_params_all_read(batch)
        self.assertEqual(start, Pidx.PARAM_MOTOR_TYPE)
        self.assertEqual([(m.id, v) for m, v in restored],
                         [(m.id, v) for m, v in records])

        status_values = [1, 0, 48.0, 40.0, 41.0]
        heartbeat = codec.pack_heartbeat(status_values)
        self.assertEqual(codec.unpack_heartbeat(heartbeat), status_values)

        wave_ids = [Didx.DATA_POSITION]
        data_stream = codec.pack_data_stream(wave_ids, [3.14])
        got_wave = codec.unpack_data_stream(data_stream, wave_ids)
        self.assertAlmostEqual(got_wave[0], 3.14, places=5)
        with self.assertRaises(ValueError):
            codec.pack_stream_set(list(range(6)))

        self.assertEqual(len(codec.pack_openloop_ctrl(0.5, 1.0)), 6)
        self.assertEqual(len(codec.pack_current_torque(2.0)), 4)
        self.assertEqual(len(codec.pack_single(1.0)), 4)
        self.assertEqual(len(codec.pack_mit_ctrl(1, 2, 3)), 8)
        self.assertEqual(len(codec.pack_ctrl_config(4, 1)), 2)
        self.assertEqual(len(codec.pack_ctrl_config_mit(1, 2)), 8)
        self.assertEqual(codec.pack_connect(True), b"\x01")

    def test_output_and_business_isolation(self):
        w = self.window
        for output in (w.top_area.host_output, w.terminal_page.output):
            self.assertTrue(output.isReadOnly())
        self.assertFalse(any(name in sys.modules for name in [
            "functions.com_port", "functions.wave", "functions.IAP_downloader",
        ]))
        for button in w.findChildren(PushButton):
            if button.property("deviceAction"):
                self.assertTrue(button.isEnabled())
        self.assertEqual(len(w.config_page.page_buttons), 6)

    def test_theme_and_local_controls(self):
        setTheme(Theme.DARK, save=False)
        QTest.mouseClick(self.window.top_area.theme_toggle, Qt.MouseButton.LeftButton)
        self.assertFalse(isDarkTheme())
        QTest.mouseClick(self.window.top_area.theme_toggle, Qt.MouseButton.LeftButton)
        self.assertTrue(isDarkTheme())

    def test_visual_consistency(self):
        w = self.window
        self.assertIsInstance(w.config_page.config_file, CompactComboBox)
        w.config_page.page_buttons["motor"].click()
        QTest.qWait(260)
        for combo in (w.config_page.config_file, w.top_area.com_port):
            QTest.mouseClick(combo, Qt.MouseButton.LeftButton)
            self.app.processEvents()
            self.assertIsNotNone(combo.dropMenu)
            self.assertTrue(combo.dropMenu.isVisible())
            self.assertEqual(len(combo.dropMenu.actions()), combo.count())
            self.assertEqual(combo.dropMenu.actions()[combo.currentIndex()].text(), combo.currentText())
            combo.dropMenu.close()
        for card in w.findChildren(SurfaceCard):
            self.assertEqual(card.borderRadius, 8)
            self.assertEqual(card._hoverBackgroundColor(), card._normalBackgroundColor())
        for theme, background in [(Theme.LIGHT, "#f5f7fa"), (Theme.DARK, "#191d24")]:
            setTheme(theme, save=False)
            for page in self.pages() + [w.control_page]:
                if page is not w.control_page:
                    w.config_page.stack.setCurrentWidget(page)
                QTest.qWait(260)
                self.assertFalse(page.grab().isNull())
            for editor in (w.top_area.host_output, w.terminal_page.output):
                self.assertIn(background, editor.styleSheet())
                if isinstance(editor, PlainTextEdit):
                    self.assertTrue(editor.tabChangesFocus())
            for card in w.findChildren(SectionCard):
                for field in card.fields.values():
                    self.assertEqual(field.height(), 32)

    def test_drag_coalesces_and_flushes_last_target(self):
        page = ControlPage()
        self.addCleanup(page.deleteLater)
        control = page.speed_control
        slider = control.slider
        slider.resize(300, 30)
        with patch.object(page, "_send_target") as send:
            QTest.mousePress(slider, Qt.LeftButton, pos=QPoint(60, 15))
            for value in range(3000, 6000, 100):
                slider.setValue(value)
            send.assert_not_called()
            for _ in range(100):
                if send.called:
                    break
                QTest.qWait(10)
            send.assert_called_once_with(control)
            slider.setValue(9000)
            QTest.mouseRelease(slider, Qt.LeftButton, pos=QPoint(265, 15))
            self.assertEqual(send.call_count, 2)
            QTest.qWait(40)
            self.assertEqual(send.call_count, 2)

    def test_encoder_confirmation_and_diagnostic(self):
        page = self.window.config_page
        field = page.parameters[Pidx.PARAM_ROTOR_ENC]
        self.addCleanup(field.set_value, field.value())
        with patch.object(field, "confirm_change", return_value=False) as confirm:
            field.set_value(field.editor.itemData(0))
            confirm.assert_not_called()
            field.editor.setCurrentIndex(1)
            confirm.assert_called_once()
            self.assertEqual(field.editor.currentIndex(), 0)
        page.set_protocol_parameter(Pidx.PARAM_SL_VERIFIED, 1)
        self.assertIn("已通过", page.sl_status.text())
        self.assertTrue(page.parameters[Pidx.PARAM_SL_VERIFIED].isHidden())

    def test_repeat_scan_keeps_port_selection(self):
        from unittest.mock import Mock
        from app.services.device_service import DeviceService
        service = Mock()
        combo = service.status.com_port
        entries = [dict(device="COM7", description="USB", display="COM7")]
        DeviceService._on_ports_changed(service, entries)
        DeviceService._on_ports_changed(service, [dict(entries[0])])
        combo.clear.assert_called_once()
        DeviceService._on_ports_changed(service, [dict(entries[0], description="UART")])
        self.assertEqual(combo.clear.call_count, 2)

    def test_frozen_config_migration_preserves_presets(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from app.services.device_service import _config_directory
        with TemporaryDirectory() as directory, patch.dict(os.environ, LOCALAPPDATA=directory), \
                patch.object(sys, "frozen", True, create=True):
            old = Path(directory) / "XDr-Tool" / "config"
            old.mkdir(parents=True)
            (old / "my.json").write_text("{}")
            root = _config_directory()
            self.assertEqual(root.parent.name, "Xmdr-Tool")
            self.assertEqual((root / "my.json").read_text(), "{}")
            (root / "my.json").write_text("[1]")
            self.assertEqual((_config_directory() / "my.json").read_text(), "[1]")
            self.assertEqual((old / "my.json").read_text(), "{}")

    def test_can_fd_local_options(self):
        from tempfile import TemporaryDirectory
        from app.services.config_store import ConfigStore
        page = self.window.config_page
        self.addCleanup(page.can_format.setCurrentIndex, 0)
        page.can_format.setCurrentIndex(1)
        self.assertFalse(page.can_data_rate.parentWidget().isHidden())
        with TemporaryDirectory() as directory:
            store = ConfigStore(directory)
            options = {"enabled": True, "data_bitrate": 4000000}
            params = {"PARAM_CAN_ID": 2}
            store.save("fd", params, can_options=options)
            loaded = {}
            self.assertEqual(store.load("fd", can_options=loaded), params)
            self.assertEqual(loaded, options)
        page.can_format.setCurrentIndex(0)
        self.assertTrue(page.can_data_rate.parentWidget().isHidden())

    def test_first_frame_restores_collapsed_window(self):
        w = self.window
        original = w.geometry()
        self.addCleanup(w.setGeometry, original)
        # 模拟原生窗口首次布局缩小，保留 QWidget 的最小尺寸约束。
        w.windowHandle().resize(80, 60)
        self.app.processEvents()
        self.assertLess(w.width(), w._startup_rect.width())
        w._layout_first_frame()
        self.assertEqual(w.size(), w._startup_rect.size())
        self.assertEqual(w.titleBar.width(), w.width())

    def test_geometry(self):
        w = self.window
        for width, height in [(1180, 800), (1440, 960)]:
            w.resize(width, height)
            for page in self.pages():
                w.config_page.stack.setCurrentWidget(page)
                QTest.qWait(360)
                self.app.processEvents()
                top = w.top_area
                card_pos = top.card.mapTo(w, top.card.rect().topLeft())
                pos = page.mapTo(w, page.rect().topLeft())
                self.assertLessEqual(abs(card_pos.x() - pos.x()), 1)
                self.assertLessEqual(abs(top.card.width() - page.width()), 2)
                gap = pos.y() - card_pos.y() - top.card.height()
                self.assertTrue(12 <= gap <= 16, (width, page.objectName(), gap))
                self.assertLessEqual(top.height(), max(130, top.minimumSizeHint().height()))
                for widget in [top.com_port, top.sw_notice, top.fw_version,
                               top.sw_version, top.firmware_file, top.flash_but,
                               top.host_output, top.fw_notice,
                               top.reset_button, top.theme_toggle]:
                    parent = top.card if top.card.isAncestorOf(widget) else top.toolbar
                    rect = widget.rect().translated(widget.mapTo(parent, widget.rect().topLeft()))
                    self.assertTrue(parent.rect().contains(rect), widget.accessibleName())
            config = w.config_page
            rail_widgets = [top.connect_but, top.system_reset_button, *config.action_buttons[3:],
                            *config.page_buttons.values(), config.config_file, *config.action_buttons[:3]]
            self.assertEqual([b.y() for b in rail_widgets], sorted(b.y() for b in rail_widgets))

            def rail_positions():
                return [item.mapTo(w, item.rect().topLeft()) for item in rail_widgets]

            before = rail_positions()
            gap = rail_widgets[2].y() - rail_widgets[1].geometry().bottom() - 1
            self.assertGreater(gap, 20)
            self.assertEqual(config.action_panel.height() - rail_widgets[-1].geometry().bottom() - 1, 12)
            if width == 1180:
                small_gap = gap
            else:
                self.assertEqual(gap - small_gap, 160)
            self.assertGreater(before[0].x(), card_pos.x() + top.card.width())
            w.config_page.page_buttons["motor"].click()
            QTest.qWait(380)
            self.assertEqual(rail_positions(), before)
            self.assertEqual(config.rail.verticalScrollBar().maximum(), 0)
            controls = w.control_page
            self.assertFalse(controls.wave_canvas.plot_widget.getAxis("bottom").isVisible())
            self.assertEqual(controls.action_buttons[0].size(), controls.enable_button.size())
            self.assertEqual(controls.enable_button.width(), 92)
            self.assertEqual(controls.mode_combo.width(), 144)
            self.assertEqual(top.status_row.spacing(), 6)
            self.assertEqual(controls.control_card.layout().spacing(), 6)
            def x(widget):
                return widget.mapTo(w, QPoint()).x()

            release = controls.action_buttons[0]
            enable = controls.enable_button
            self.assertEqual(x(top.com_port) + top.com_port.width(), x(enable) + enable.width())
            self.assertEqual([label for label, _ in MODE_PAGE_MODES],
                             ["开环模式", "电流模式", "速度模式", "位置模式", "MIT"])
            for index, (_, state) in enumerate(MODE_PAGE_MODES):
                controls.mode_combo.setCurrentIndex(index)
                self.app.processEvents()
                self.assertEqual(controls.mode_combo.currentData(), state)
                mode = controls.mode_combo
                self.assertTrue(enable.isVisible() and release.isVisible())
                self.assertEqual(enable.y(), mode.y())
                self.assertEqual(enable.x(), mode.x() + mode.width() + 6)
                self.assertEqual(release.x(), enable.x())
                self.assertEqual(release.y(), enable.y() + enable.height() + 6)
                self.assertEqual(release.y(), controls.selectors.y())
                for button in (enable, release):
                    self.assertIs(button.parentWidget(), controls.control_card)
                    self.assertTrue(controls.control_card.rect().contains(button.geometry()))
            controls.mode_combo.setCurrentIndex(0)
            self.assertTrue(controls.enable_button.isVisible())
            controls.set_stream_rate(10000)
            self.assertFalse(controls.stream_status.isVisible())
            self.assertFalse(controls.speed_more.isVisible())
            previous = controls.developer_mode.geometry().bottom()
            for combo, value in zip(controls.wave_ch, controls.wave_values):
                self.assertGreater(combo.y(), previous)
                self.assertGreater(value.y(), combo.geometry().bottom())
                self.assertEqual(combo.geometry().right(), value.geometry().right())
                previous = value.geometry().bottom()
            for value, bar in top.motor_output.values():
                self.assertLess(abs(value.geometry().center().y() - top.alert.geometry().center().y()), 8)
            self.assertEqual(w.height(), height)
            self.assertGreater(w.stackedWidget.height(), 180)
            self.assertEqual(w.config_page.body_scroll.horizontalScrollBar().maximum(), 0)
            self.assertTrue(w.control_page.isVisible() and w.config_page.isVisible())
            for widget in (w.control_page.wave_canvas, w.control_page.channel_card,
                           w.control_page.control_card):
                rect = widget.rect().translated(widget.mapTo(top.card, widget.rect().topLeft()))
                self.assertTrue(top.card.rect().contains(rect))
            QTest.qWait(220)
            self.assertEqual(rail_positions(), before)
            self.assertLess(config.stack.mapTo(w, config.stack.rect().topRight()).x(),
                            config.action_panel.mapTo(w, config.action_panel.rect().topLeft()).x())
        w.resize(1440, 960)

    def test_sensorless_toggle_and_mode_guard(self):
        w = self.window
        page = w.control_page
        service = w.device_service
        cfg = w.config_page
        self.assertFalse(hasattr(page, "sensorless_toggle"))

        # Pure sensorless blocks POSITION/MIT, while encoder+sensorless dual mode allows them
        sent = []
        with patch.object(service, "_send_payload", side_effect=lambda *a, **k: sent.append(a) or True):
            cfg.set_protocol_parameter(Pidx.PARAM_SENSORLESS, 1)
            cfg.set_protocol_parameter(Pidx.PARAM_ROTOR_ENC, eEncList.ENC_NONE)
            page.set_mode(eMotorState.MOTOR_POSITION_MODE)
            service._send_enable_control()
            self.assertEqual(sent, [])
            cfg.set_protocol_parameter(Pidx.PARAM_ROTOR_ENC, eEncList.ENC_MT6816)
            service._send_enable_control()
            self.assertEqual(len(sent), 1)
            self.assertEqual(sent[0][0], CmdId.CMD_CTRL_CONFIG)
            cfg.set_protocol_parameter(Pidx.PARAM_SENSORLESS, 0)

        # Developer mode exposes all 7 sensorless observables, SPI tab removed, Sin/Cos renamed
        from protocol import OBSDATA
        for did in (
            Didx.DATA_SL_THETA_HFI, Didx.DATA_SL_THETA_SMO, Didx.DATA_SL_OMEGA,
            Didx.DATA_SL_ALPHA, Didx.DATA_SL_STAGE, Didx.DATA_SL_FAULT, Didx.DATA_SL_POL_DELTA,
        ):
            self.assertIn(did, OBSDATA)
        tab_names = [name for name, _ in OBSERVER_SECTIONS]
        self.assertNotIn("SPI 编码器", tab_names)
        self.assertNotIn("正交 Sin/Cos 信号", tab_names)
        sl_fields = dict(OBSERVER_SECTIONS)["无感观测器（HFI + SMO）"]
        self.assertIn(Pidx.PARAM_SL_VERIFIED, sl_fields)
        self.assertTrue(self.window.config_page.parameters[Pidx.PARAM_SL_VERIFIED].read_only)
        self.assertEqual(len(sl_fields), 8)


if __name__ == "__main__":
    unittest.main()
