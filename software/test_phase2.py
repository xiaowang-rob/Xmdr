"""Instrument UI and offline release checks."""
from io import BytesIO
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import Qt, QRectF
from PySide6.QtGui import QImage, QPainter
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QWidget

from app.design_tokens import LIGHT, DARK, rules
from app.qt_fonts import prepare_offscreen_fonts
from app.services.update_service import fetch, parse_releases, TTL, UpdateService
from app.status_bar import StatusBar
from app.xmdr_icons import PATHS, renderer


class ReleaseTests(unittest.TestCase):
    @patch("app.services.update_service.urlopen")
    def test_cache_expiry_and_offline(self, request):
        with TemporaryDirectory() as folder:
            cache = Path(folder) / "cache.json"
            request.return_value = BytesIO(b'[{"tag_name":"Xmdr-Tool-V0.4.0"}]')
            first = fetch(cache)
            self.assertEqual(first["tool"]["version"], "0.4.0")
            self.assertEqual(fetch(cache), first)
            request.assert_called_once()
            self.assertEqual(request.call_args.kwargs["timeout"], 4)
            request.side_effect = TimeoutError()
            self.assertEqual(fetch(cache, force=True), {})
            os.utime(cache, (0, cache.stat().st_mtime - TTL))
            self.assertEqual(fetch(cache), {})
            self.assertEqual(request.call_count, 3)

    def test_stable_streams(self):
        data = parse_releases([{"tag_name": tag} for tag in
                               ("v0.3.9", "Xmdr-S-V0.3.10", "tool-v0.4.0", "other", "fw-v1.2.3-beta")]
                              + [{"tag_name": "tool-v1.0.0", "draft": True},
                                 {"tag_name": "fw-v1.0.0", "prerelease": True}])
        self.assertEqual(data["fw"]["version"], "0.3.10")
        self.assertEqual(data["tool"]["version"], "0.4.0")


class InstrumentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        prepare_offscreen_fonts()

    def test_tokens(self):
        for t in (LIGHT, DARK):
            self.assertEqual(len({t.canvas, t.control, t.border, t.surface}), 4)
            self.assertEqual(len({t.danger, t.active, t.pause, t.accent}), 4)
            self.assertIn(t.danger, rules(t, "danger"))
            self.assertIn(t.active, rules(t, "start"))
        self.assertNotEqual(LIGHT.canvas, DARK.canvas)

    def test_svg(self):
        self.assertEqual(len(PATHS), len(set(PATHS.values())))
        for name in PATHS:
            image = QImage(48, 48, QImage.Format.Format_ARGB32)
            image.fill(Qt.GlobalColor.transparent)
            svg = renderer(name, DARK.ink)
            self.assertTrue(svg.isValid(), name)
            with QPainter(image) as p:
                svg.render(p, QRectF(0, 0, 48, 48))
            self.assertTrue(any(image.pixelColor(x, y).alpha() for x in range(48)
                                for y in range(48)), name)

    @patch("app.services.update_service.urlopen", side_effect=OSError)
    def test_worker_offline(self, request):
        with TemporaryDirectory() as folder:
            service = UpdateService(self.app)
            service.cache = Path(folder) / "releases.json"
            results = []
            service.finished.connect(results.append)
            service.check()
            for _ in range(50):
                if results:
                    break
                QTest.qWait(10)
            self.assertEqual(results, [{}])
            request.assert_called_once()
            service.deleteLater()

    def test_notices(self):
        bar = StatusBar()
        self.addCleanup(bar.deleteLater)
        self.assertTrue(bar.sw_notice.isHidden())
        self.assertTrue(bar.fw_notice.isHidden())
        bar.apply_releases(parse_releases([{"tag_name": "tool-v0.3.0"}]))
        self.assertTrue(bar.sw_notice.isHidden())
        bar.apply_releases(parse_releases([{"tag_name": "tool-v0.4.0"}, {"tag_name": "fw-v0.3.28"}]))
        self.assertFalse(bar.sw_notice.isHidden())
        self.assertTrue(bar.fw_notice.isHidden())
        bar.set_firmware_version("0.3.27")
        self.assertFalse(bar.fw_notice.isHidden())
        bar.set_firmware_version("—")
        self.assertTrue(bar.fw_notice.isHidden())
        bar.apply_releases({})
        self.assertTrue(bar.sw_notice.isHidden())
