"""GitHub stable releases. Only the worker touches disk or network."""
import json
from pathlib import Path
from queue import SimpleQueue
import re
from threading import Thread
import time
from urllib.parse import quote
from urllib.request import urlopen

from PySide6.QtCore import QObject, QStandardPaths, QTimer, Signal

REPO = "xiaowang-rob/Xmdr"
API = f"https://api.github.com/repos/{REPO}/releases?per_page=100"
TTL = 86400
TAG = re.compile(r"(?:(?:xmdr|xdr)[-_/ ]?)?(tool|host|sw|firmware|fw|s)?[-_/ ]?v?(\d+\.\d+\.\d+)", re.I)


def number(version):
    return tuple(map(int, version.split(".")))


def parse_releases(rows):
    latest = {}
    for row in rows:
        if not isinstance(row, dict) or row.get("draft") or row.get("prerelease"):
            continue
        tag = str(row.get("tag_name", ""))
        match = TAG.fullmatch(tag)
        if not match:
            continue
        product, version = match.groups()
        # Bare vX.Y.Z is the drive firmware stream.
        key = "tool" if (product or "").lower() in ("tool", "host", "sw") else "fw"
        if key not in latest or number(version) > number(latest[key]["version"]):
            latest[key] = dict(version=version, title=str(row.get("name") or tag),
                               summary=str(row.get("body") or "")[:650],
                               url=f"https://github.com/{REPO}/releases/tag/{quote(tag, safe='')}")
    return latest


def fetch(cache, force=False):
    if not force:
        try:
            if 0 <= time.time() - cache.stat().st_mtime < TTL:
                rows = json.loads(cache.read_text("utf8"))
                if isinstance(rows, list):
                    return parse_releases(rows)
        except (OSError, ValueError):
            pass
    try:
        with urlopen(API, timeout=4) as response:
            rows = json.load(response)
        if not isinstance(rows, list):
            return {}
        releases = parse_releases(rows)
    except (OSError, ValueError):
        return {}
    try:
        cache.parent.mkdir(parents=True, exist_ok=True)
        tmp = cache.with_suffix(".tmp")
        tmp.write_text(json.dumps(rows), "utf8")
        tmp.replace(cache)
    except OSError:
        pass
    return releases


def _worker(queue, cache, force):
    try:
        result = fetch(cache, force)
    except Exception:
        result = {}
    queue.put(result)


class UpdateService(QObject):
    finished = Signal(dict)

    def __init__(self, parent):
        super().__init__(parent)
        self.results = SimpleQueue()
        self.timer = QTimer(self, interval=100)
        self.timer.timeout.connect(self._poll)
        self.cache = Path(QStandardPaths.writableLocation(
            QStandardPaths.StandardLocation.CacheLocation)) / "releases.json"

    def check(self, force=False):
        if not self.timer.isActive():
            self.timer.start()
            Thread(target=_worker, args=(self.results, self.cache, force), daemon=True).start()

    def _poll(self):
        if not self.results.empty():
            self.timer.stop()
            self.finished.emit(self.results.get())
