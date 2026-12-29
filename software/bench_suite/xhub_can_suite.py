"""XHub CAN bench. With no explicit hardware switches this runs a simulation."""
import argparse
from contextlib import contextmanager
from dataclasses import asdict
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / "docs/验证记录/bench_runs"
sys.path.insert(0, str(ROOT.parent / "Xhub/software/sdk"))
from xhub_sdk import XHub, CanFrame, Ack
from xhub_config import BusConfig, config_packet, config_reply
from xhub_can import Capture

if __package__:
    from . import xdr_can_proto as p
else:
    import xdr_can_proto as p

A, M, R = p.XdrAction, p.XdrMode, p.XdrReply
RATE, NODE, MODE, STATE = 71, 72, 73, 17
LIMITS = dict(current=.2, torque=.02, speed=1., delta=.05, duty=1., duration=.5)
STATES = {M.POSITION: 5, M.VELOCITY: 4, M.CURRENT: 3, M.TORQUE: 3,
          M.MIT: 6, M.OPEN_ANGLE: 2, M.OPEN_SPEED: 2}


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    for flag, help_text in (
        ("dry-run", "force simulation even with hardware flags"),
        ("probe-only", "health/config read only, add --allow-tx for QUERY and READ_PARAM"),
        ("allow-tx", "configure real XHub and allow CAN reads"),
        ("live-motor", "requires --allow-tx for real C1-C3 motion"),
        ("no-csv", "disable capture")):
        parser.add_argument("--" + flag, action="store_true", help=help_text)
    parser.add_argument("--node", type=int, choices=range(16), default=1)
    parser.add_argument("--stage", choices=["C0","C1","C2","C3","all"], default="all")
    parser.add_argument("--bitrate", type=int, choices=[500000,1000000], default=1000000)
    parser.add_argument("--dry-run-root", help="temporary report destination for offline tests")
    for key, default, unit in zip(LIMITS, (.05,.005,.2,.01,.2,.15),
                                  ("A","Nm","rad/s","rad","%%","s per motion block")):
        parser.add_argument("--"+key, type=float, default=default,
                            help=f"{unit}, default {default}, max {LIMITS[key]}")
    o = parser.parse_args(argv)
    if not (o.allow_tx or o.live_motor or o.probe_only):
        o.dry_run = True
    if o.dry_run_root and not o.dry_run:
        parser.error("--dry-run-root requires simulation")
    if o.live_motor and (o.probe_only or not o.allow_tx):
        parser.error("--live-motor requires --allow-tx and excludes --probe-only")
    if not o.dry_run and not o.live_motor and o.stage != "C0":
        if o.stage != "all":
            parser.error("motion requires --allow-tx --live-motor")
        o.stage = "C0"
    if o.probe_only:
        o.stage = "C0"
    for k, limit in LIMITS.items():
        if not 0 < getattr(o,k) <= limit:
            parser.error(f"require 0 < {k} <= {limit}")
    return o


class Simulation:
    """SDK event stream with virtual time and independent firmware watchdog."""
    def __init__(self):
        self.events = []
        self.rate = 500000
        self.mode = 2
        self.state = 0
        self.last = self.t = time.perf_counter()
        self.watchdog = .25

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds
        if self.t - self.last >= self.watchdog:
            self.state = 0

    def health(self):
        return dict(online=True, rx_high_water=2, rx_backlog=len(self.events), tx_backlog=0)

    def configure(self, bus=None, rate=None):
        config_packet(bus, rate)
        if bus:
            self.rate = rate
        self.events.append(config_reply(self.t, struct.pack("<BIIB",0,self.rate,115200,0)))

    def recv(self, timeout):
        self.sleep(.0001 if self.events else timeout)
        return self.events.pop(0) if self.events else None

    def send_can(self, ident, data, *, ttl):
        self.events.append(Ack(self.t, "can", True))
        code = ident >> 5
        status = b"\xe8\x03" + bytes(6)
        result = b"\x91"
        if code == 13:
            result = status
        elif code == 10:
            result = data + {RATE: bytes([int(self.rate == 500000)]),
                             NODE: struct.pack("<I", ident & 15), MODE: bytes([self.mode])}[data[0]]
        elif code == 11:
            result = bytes([self.state])
        elif code == 1:
            self.state = 0
        else:
            self.last = self.t
            if code == 2:
                self.state = data[0]
            elif self.mode == 2:
                result = status
            if not self.mode:
                return
        self.events.append(CanFrame(self.t, ident | 16, result, len(result)))

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass


def stats(samples):
    s = sorted(samples)
    return {f"P{q}": s[math.ceil(len(s)*q/100)-1] for q in (50,95,99)} | {"Max": s[-1]}


class Bench:
    def __init__(self, o, hub, capture=None):
        self.o, self.h, self.capture = o, hub, capture
        self.sim = isinstance(hub, Simulation)
        self.now = hub.now if self.sim else time.perf_counter
        self.sleep = hub.sleep if self.sim else time.sleep
        self.ready = False
        self.end = 0
        self.cmd = p.XdrCommand(o.node)
        self.log = dict(options=vars(o), simulated=self.sim, issues=[], completed=[],
                        timeouts=0, nacks=0, peaks={}, modes=[], feedback=[], rtt_ms={})

    def health(self):
        h = self.h.health()
        self.log["health"] = h
        for key in ("rx_high_water","rx_backlog","tx_backlog"):
            self.log["peaks"][key] = max(h[key], self.log["peaks"].get(key,0))
        if not h["online"] or any(h.get(k) for k in
                ("host_drops","tx_expired","tx_rejected","crc_or_length_errors")):
            raise RuntimeError(f"XHub health {h}")

    def record(self, direction, ident, data, t):
        if self.capture:
            self.capture.push(t, ("",direction,f"{ident:03X}","STD",len(data),data.hex(" "),"","",""))

    def receive(self, deadline):
        while self.now() < deadline:
            event = self.h.recv(timeout=max(0, deadline-self.now()))
            if event is None:
                break
            if isinstance(event, CanFrame):
                if event.remote or event.extended or event.dlc != len(event.data):
                    continue
                self.record("RX", event.arbitration_id, event.data, event.timestamp)
            yield event

    def timeout(self, what):
        self.log["timeouts"] += 1
        raise TimeoutError(what)

    def configure(self, write):
        start = self.now()
        self.h.configure(*(("can", self.o.bitrate) if write else ()))
        for e in self.receive(start+1):
            if isinstance(e, BusConfig) and e.timestamp >= start:
                self.log.setdefault("config", []).append(asdict(e))
                if e.status or e.can_rate != self.o.bitrate:
                    raise RuntimeError(f"bitrate/config mismatch {e}")
                return
        self.timeout("BusConfig")

    def request(self, action, cmd=None):
        o = self.o
        motion = action in (A.ENABLE, A.TARGET, A.RELEASE)
        if (not self.ready or (o.dry_run and not self.sim) or
                (not o.dry_run and (not o.allow_tx or (motion and not o.live_motor))) or
                (o.probe_only and action not in (A.QUERY,A.READ_PARAM))):
            raise PermissionError(action.name)
        cmd = cmd or self.cmd
        frame = p.pack_frame(cmd, action)
        expected = R.ACK
        if action == A.QUERY:
            expected = R.STATUS
        elif action in (A.READ_PARAM,A.READ_DATA):
            expected = R.VALUE
        elif action in (A.ENABLE,A.TARGET):
            if self.mode == 0:
                expected = None
            elif self.mode == 2 and action == A.TARGET:
                expected = R.STATUS
        start = self.now()
        ttl = .05
        if action in (A.ENABLE,A.TARGET):
            ttl = min(ttl, self.end-start)
            if ttl <= 0:
                self.timeout("motion duration")
        self.h.send_can(frame.id, frame.data, ttl=ttl)
        self.record("TX",frame.id,frame.data,start)
        accepted, reply = False, None
        for e in self.receive(start + (.015 if expected is None else .05)):
            if not isinstance(e, (Ack, CanFrame)) or e.timestamp < start:
                continue
            if isinstance(e, Ack) and e.bus == "can":
                if not e.queued:
                    raise RuntimeError("XHub rejected CAN")
                accepted = True
            elif isinstance(e, CanFrame) and e.arbitration_id == frame.id | 16:
                reply = p.unpack_frame(p.XdrCanFrame(e.arbitration_id, e.data))
                if not p.matches(reply, cmd, action):
                    raise RuntimeError("unexpected index")
                if reply.kind == R.NACK:
                    self.log["nacks"] += 1
                    raise RuntimeError(f"{action.name} NACK 0x9E")
                if reply.kind != expected:
                    raise RuntimeError(f"{action.name} unexpected {reply.kind.name}")
                if expected == R.STATUS:
                    self.log["status"] = asdict(reply) | {"value": ""}
                    if reply.fault or not (reply.position_valid and reply.velocity_valid and reply.iq_valid):
                        raise RuntimeError(f"invalid status {reply}")
            if accepted and reply:
                return reply
        if expected is not None or not accepted:
            self.timeout(action.name)

    def read(self, index, size=1):
        action = A.READ_DATA if index == STATE else A.READ_PARAM
        r = self.request(action, p.XdrCommand(self.o.node, index=index))
        if r.size != size:
            raise RuntimeError(f"wrong length for {index}")
        return int.from_bytes(r.value,"little")

    def check_state(self, state):
        actual = self.read(STATE)
        while state and actual == 1 and self.now() + .003 < self.end:
            self.sleep(.002)
            actual = self.read(STATE)
        if actual != state:
            raise RuntimeError(f"motor_state={actual}, expected {state}")

    def c0(self):
        self.ready = False
        self.health()
        if self.o.probe_only and not self.o.allow_tx:
            self.configure(False)
            return
        self.configure(True)
        self.configure(False)
        self.ready = True
        self.request(A.QUERY)
        rate, node, self.mode = self.read(RATE), self.read(NODE,4), self.read(MODE)
        self.log["params"] = dict(rate=rate,node=node,mode=self.mode)
        if rate != int(self.o.bitrate == 500000) or node != self.o.node or self.mode > 2:
            raise RuntimeError("Xmdr parameter mismatch")
        if not self.o.probe_only:
            self.check_state(0)
            self.log["initial_state"] = 0

    @contextmanager
    def motion(self):
        self.health()
        self.check_state(0)
        status = self.request(A.QUERY)
        if not self.sim and abs(status.velocity_rad_s) >= .1:
            settle_end = self.now() + 2.0
            while abs(status.velocity_rad_s) >= .1 and self.now() < settle_end:
                self.sleep(0.05)
                status = self.request(A.QUERY)
        if abs(status.velocity_rad_s) >= .1:
            raise RuntimeError("start requires stationary rotor")
        self.end = self.now() + self.o.duration
        try:
            yield
        finally:
            self.end = 0
            try:
                self.request(A.RELEASE)
                self.check_state(0)
            except BaseException as exc:
                self.log["issues"].append(f"RELEASE unconfirmed {exc!r}")
                raise

    def drive(self, mode, zero=False):
        o = self.o
        cmd = p.XdrCommand(o.node, mode)
        if mode in (M.POSITION, M.MIT):
            cmd.position_rad = self.request(A.QUERY).position_rad + o.delta
            if mode == M.MIT:
                cmd.kp, cmd.kd = .05, .002
        elif mode in (M.OPEN_ANGLE, M.OPEN_SPEED):
            cmd.duty_percent = o.duty
            if mode == M.OPEN_SPEED:
                cmd.velocity_rad_s = o.speed
            else:
                cmd.position_rad = o.delta
        elif mode == M.CURRENT:
            cmd.current_a = 0 if zero else o.current
        elif mode == M.TORQUE:
            cmd.torque_nm = o.torque
        elif mode == M.VELOCITY:
            cmd.velocity_rad_s = o.speed
        p.pack_frame(cmd, A.TARGET)
        self.request(A.ENABLE, cmd)
        if not self.sim:
            # Allow one closed-loop PWM sample to seed i_dq.q after mode transition.
            self.sleep(0.002)
        if not self.mode:
            # No drive ACK. Check that the requested controller actually started.
            self.check_state(STATES[mode])
        self.request(A.TARGET, cmd)
        self.check_state(STATES[mode])
        self.log["modes"].append(mode.name)
        return cmd

    def c1(self):
        for mode in (range(3) if self.sim else [self.mode]):
            if self.sim:
                self.h.mode = mode
            self.mode = self.read(MODE)
            if self.mode != mode:
                raise RuntimeError("feedback mode changed")
            with self.motion():
                self.drive(M.CURRENT, zero=True)
            self.log["feedback"].append(mode)

    def c2(self):
        for mode in (M.OPEN_ANGLE,M.OPEN_SPEED,M.CURRENT,M.TORQUE,M.VELOCITY,M.POSITION,M.MIT):
            with self.motion():
                self.drive(mode)

    def periodic(self, hz):
        samples = []
        starts = []
        with self.motion():
            cmd = self.drive(M.CURRENT, zero=True)
            start = self.now()
            due = start
            while due + 1/hz < self.end:
                if due > self.now():
                    self.sleep(max(0, due-self.now()))
                t = self.now()
                if t >= self.end:
                    break
                starts.append(t)
                self.request(A.TARGET, cmd)
                samples.append((self.now()-t)*1000)
                self.health()
                due = max(due + 1/hz, self.now())
        if len(samples) < 2:
            raise RuntimeError("insufficient RTT samples")
        actual = (len(samples)-1)/(starts[-1]-starts[0])
        self.log["rtt_ms"][hz] = stats(samples) | dict(count=len(samples),actual_hz=actual)
        if actual < .95*hz:
            self.log["issues"].append(f"{hz} Hz achieved {actual:.1f} Hz")

    def c3(self):
        with self.motion():
            for m in (M.POSITION,M.VELOCITY,M.CURRENT,M.TORQUE,M.MIT,M.POSITION):
                self.drive(m)
        # Deliberately interrupt a zero-current stream, never a position hold.
        with self.motion():
            self.drive(M.CURRENT, zero=True)
            start = self.now()
            self.sleep(.18)
            self.check_state(3)
            early = self.now()-start
            self.sleep(max(0,.32-early))
            self.request(A.QUERY)
            self.check_state(0)
            self.log["watchdog"] = dict(before=3, active_ms=early*1000, after=0,
                                        elapsed_ms=(self.now()-start)*1000)
        for hz in (500,1000):
            self.periodic(hz)

    def run(self):
        for name, fn in zip(("C0","C1","C2","C3"),(self.c0,self.c1,self.c2,self.c3)):
            if name != "C0" and self.o.stage not in ("all",name):
                continue
            self.log["stage"] = name
            if name in ("C2","C3") and self.mode != 2:
                raise RuntimeError("C2/C3 require feedback mode 2")
            fn()
            self.health()
            self.log["completed"].append(name)


def run(o, root=RUNS, hub=None):
    if o.dry_run and o.dry_run_root:
        root = Path(o.dry_run_root)
    folder = root / (datetime.now().strftime("%Y%m%d_%H%M%S")+f"_xhub_can_node{o.node}")
    folder.mkdir(parents=True, exist_ok=False)
    log = dict(options=vars(o), issues=[])
    cap = None
    try:
        if not o.no_csv:
            cap = Capture(folder/"capture.csv")
        if o.dry_run:
            hub = Simulation()
        elif hub is None:
            hub = XHub(allow_tx=o.allow_tx)
        bench = Bench(o,hub,cap)
        log = bench.log
        with hub:
            bench.run()
    except BaseException as exc:
        log["issues"].append(repr(exc))
        raise
    finally:
        if cap:
            cap.close()
            if cap.error:
                log["issues"].append(cap.error)
        log["result"] = "FAIL" if log["issues"] else "PASS"
        data = json.dumps(log, ensure_ascii=False, indent=2)
        title = "离线模拟" if o.dry_run else "实机"
        (folder/"summary.json").write_text(data, encoding="utf8")
        lines = [f"# {title} · node {o.node} · {o.stage} · {log['result']}",
                 f"目标 {o.bitrate} bit/s，完成阶段 {' / '.join(log.get('completed', []))}",
                 f"已测反馈模式 {log.get('feedback', [])}，超时 {log.get('timeouts',0)}，NACK {log.get('nacks',0)}"]
        if log.get("rtt_ms"):
            table = ["|目标 Hz|实测 Hz|样本|P50 ms|P95 ms|P99 ms|Max ms|","|---|---|---|---|---|---|---|"]
            for hz, r in log["rtt_ms"].items():
                table.append(f"|{hz}|{r['actual_hz']:.1f}|{r['count']}|"
                             + "|".join(f"{r[k]:.4f}" for k in ("P50","P95","P99","Max"))+"|")
            lines.append("\n".join(table))
        lines.extend(log["issues"])
        lines.append(f"```json\n{data}\n```\n")
        (folder/"report.md").write_text("\n\n".join(lines), encoding="utf8")
        (folder/"issues.md").write_text("# 问题清单\n\n" + "".join(
            f"- [ ] {issue}\n" for issue in log["issues"]), encoding="utf8")
        print(folder, log["result"])
    return log


if __name__ == "__main__":
    sys.exit(int(bool(run(options())["issues"])))
