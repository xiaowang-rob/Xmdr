"""12-scenario robotics joint bench suite (S1-S12).

Default mode is pure offline simulation (`--dry-run --backend sim`).
Hardware backends (`can`, `usb`) refuse any motion command unless `--live-motor`
is explicitly supplied (`can` also requires `--allow-tx`). Every scenario runs
inside `try/finally` to guarantee `release()` on normal exit or failure.
"""

from __future__ import annotations

import argparse
from contextlib import contextmanager
import csv
from dataclasses import asdict, dataclass, field
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys
import time
from typing import Any, Callable, Iterable, Protocol

ROOT = Path(__file__).resolve().parents[2]
RUNS_DIR = ROOT / "docs" / "验证记录" / "bench_runs"
XHUB_SDK_DIR = ROOT.parent / "Xhub" / "software" / "sdk"

if __package__:
    from . import xdr_can_proto as proto
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import xdr_can_proto as proto

M = proto.XdrMode
A = proto.XdrAction
R = proto.XdrReply

# Hard safety caps for live bench runs (cannot be exceeded via CLI without editing code).
HARD_CAPS = {
    "current_a": 20.0,
    "torque_nm": 0.45,
    "speed_rad_s": 50.0,
    "pos_rad": 6.2831853,
    "mit_kp": 5.0,
    "mit_kd": 0.5,
    "duration_s": 60.0,
}

ALL_SCENARIOS = tuple(f"S{i}" for i in range(1, 13))


@dataclass(frozen=True)
class SafetyLimits:
    max_current_a: float = 0.5
    max_torque_nm: float = 0.05
    max_speed_rad_s: float = 10.0
    soft_min_rad: float = -1.2
    soft_max_rad: float = 1.2
    max_mit_kp: float = 0.2
    max_mit_kd: float = 0.02
    vbus_nominal_v: float = 24.0
    vbus_ov_limit_v: float = 28.5
    collision_iq_a: float = 0.42
    collision_retreat_ms: float = 30.0
    collision_vel_rad_s: float = 2.0
    collision_retreat_rad: float = 0.15
    homing_vel_rad_s: float = -0.8
    homing_current_thresh_a: float = 0.30
    homing_stall_eps_rad: float = 0.005
    homing_stall_s: float = 0.20
    homing_blanking_s: float = 0.0
    homing_timeout_s: float = 3.0
    clamp_approach_vel_rad_s: float = 1.5
    clamp_contact_iq_a: float = 0.22
    clamp_hold_torque_nm: float = 0.03
    interactive_hold_s: float = 0.45
    watchdog_timeout_s: float = 0.25
    soak_duration_s: float = 2.0

    def validate(self) -> None:
        checks = [
            ("max_current_a", self.max_current_a, HARD_CAPS["current_a"]),
            ("max_torque_nm", self.max_torque_nm, HARD_CAPS["torque_nm"]),
            ("max_speed_rad_s", self.max_speed_rad_s, HARD_CAPS["speed_rad_s"]),
            ("max_mit_kp", self.max_mit_kp, HARD_CAPS["mit_kp"]),
            ("max_mit_kd", self.max_mit_kd, HARD_CAPS["mit_kd"]),
            ("soak_duration_s", self.soak_duration_s, HARD_CAPS["duration_s"]),
        ]
        for name, value, cap in checks:
            if not (math.isfinite(value) and 0.0 < value <= cap):
                raise ValueError(f"Safety limit {name}={value} out of (0, {cap}]")
        if not (self.soft_min_rad < self.soft_max_rad):
            raise ValueError("soft_min_rad must be < soft_max_rad")
        if abs(self.soft_min_rad) > HARD_CAPS["pos_rad"] or abs(self.soft_max_rad) > HARD_CAPS["pos_rad"]:
            raise ValueError(f"soft limits exceed ±{HARD_CAPS['pos_rad']:.2f} rad")


@dataclass
class JointSample:
    t_s: float
    pos_rad: float
    vel_rad_s: float
    iq_a: float
    vbus_v: float = 24.0
    temp_c: float = 30.0
    state: int = 0
    fault: int = 0
    rtt_ms: float = 0.0
    cmd_mode: str = "NONE"
    cmd_val: float = 0.0
    ext_torque_nm: float = 0.0


@dataclass
class ScenarioResult:
    scenario_id: str
    title: str
    status: str  # PASS | FAIL | WARN | SKIP
    duration_s: float
    metrics: dict[str, Any] = field(default_factory=dict)
    detail: str = ""
    samples: list[JointSample] = field(default_factory=list, repr=False)


class JointBackend(Protocol):
    name: str
    simulated: bool
    supports_hw_zero: bool

    def now(self) -> float: ...
    def step_sleep(self, dt_s: float) -> None: ...
    def connect(self) -> None: ...
    def close(self) -> None: ...
    def read_state(self) -> JointSample: ...
    def enable(self, mode: proto.XdrMode, kp: float = 0.0, kd: float = 0.0) -> None: ...
    def send_target(
        self,
        mode: proto.XdrMode,
        *,
        position_rad: float = 0.0,
        velocity_rad_s: float = 0.0,
        current_a: float = 0.0,
        torque_nm: float = 0.0,
        kp: float = 0.0,
        kd: float = 0.0,
    ) -> JointSample: ...
    def release(self) -> None: ...
    def set_zero_pos(self) -> float: ...
    def health(self) -> dict[str, Any]: ...


_MODE_STATE = {
    M.NONE: 0,
    M.OPEN_ANGLE: 2,
    M.OPEN_SPEED: 2,
    M.CURRENT: 3,
    M.TORQUE: 3,
    M.VELOCITY: 4,
    M.POSITION: 5,
    M.MIT: 6,
}


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _percentiles(values: Iterable[float]) -> dict[str, float]:
    xs = sorted(values)
    if not xs:
        return {"P50": 0.0, "P95": 0.0, "P99": 0.0, "Max": 0.0}
    out = {}
    for p in (50, 95, 99):
        idx = max(0, min(len(xs) - 1, math.ceil(len(xs) * p / 100) - 1))
        out[f"P{p}"] = round(xs[idx], 4)
    out["Max"] = round(xs[-1], 4)
    return out


class SimJointBackend:
    """Deterministic physics-aware joint simulator for offline S1-S12 verification."""

    name = "sim"
    simulated = True
    supports_hw_zero = True

    def __init__(
        self,
        *,
        limits: SafetyLimits | None = None,
        hard_stop_min_rad: float | None = -0.35,
        hard_stop_max_rad: float | None = None,
        stall_mode: bool = False,
        dt_s: float = 0.005,
    ) -> None:
        self.limits = limits or SafetyLimits()
        self.t = 0.0
        self.dt_s = dt_s
        self.pos_raw = 0.0
        self.pos_home = 0.0
        self.vel = 0.0
        self.iq = 0.0
        self.vbus = self.limits.vbus_nominal_v
        self.temp_c = 28.0
        self.mode = M.NONE
        self.state = 0
        self.fault = 0
        self.kp = 0.0
        self.kd = 0.0
        self.last_cmd_t = 0.0
        self.release_count = 0
        self.ext_torque_nm = 0.0
        self.hard_stop_min_rad = hard_stop_min_rad
        self.hard_stop_max_rad = hard_stop_max_rad
        self.contact_wall_rad: float | None = None
        self.stall_mode = stall_mode
        # Physical plant parameters (scaled for responsive bench simulation).
        self.inertia = 0.0022
        self.viscous_b = 0.006
        self.kt = 0.11
        self.vel_kp = 0.22
        self.vel_ki = 0.65
        self.vel_int = 0.0
        self.pos_kp = 8.0
        self.pos_kd = 0.05
        self.connected = False
        self.fail_on_step: int | None = None
        self._step_counter = 0

    def now(self) -> float:
        return self.t

    def connect(self) -> None:
        self.connected = True
        self.last_cmd_t = self.t

    def close(self) -> None:
        self.connected = False

    def health(self) -> dict[str, Any]:
        return {"online": self.connected, "simulated": True, "rx_high_water": 1, "drops": 0}

    def _pos(self) -> float:
        return self.pos_raw - self.pos_home

    def _advance(self, dt_s: float, *, cmd_mode: proto.XdrMode | None = None, cmd_val: float = 0.0,
                 pos_ref: float = 0.0, vel_ref: float = 0.0, cur_ref: float = 0.0,
                 trq_ref: float = 0.0) -> None:
        substeps = max(1, int(math.ceil(dt_s / 0.001)))
        h = dt_s / substeps
        for _ in range(substeps):
            self.t += h
            if self.state != 0 and (self.t - self.last_cmd_t) > self.limits.watchdog_timeout_s:
                self.state = 0
                self.mode = M.NONE
                self.iq = 0.0
                self.vel_int = 0.0
                self.release_count += 1

            motor_trq = 0.0
            if self.state != 0:
                active = cmd_mode or self.mode
                if active == M.CURRENT:
                    self.iq = _clamp(cur_ref, -self.limits.max_current_a, self.limits.max_current_a)
                    motor_trq = self.iq * self.kt
                elif active == M.TORQUE:
                    req_trq = _clamp(trq_ref, -self.limits.max_torque_nm, self.limits.max_torque_nm)
                    self.iq = _clamp(req_trq / self.kt, -self.limits.max_current_a, self.limits.max_current_a)
                    motor_trq = self.iq * self.kt
                elif active == M.VELOCITY:
                    if self.stall_mode:
                        self.vel = 0.0
                        self.iq = 0.05
                        motor_trq = 0.0
                    else:
                        err = _clamp(vel_ref, -self.limits.max_speed_rad_s, self.limits.max_speed_rad_s) - self.vel
                        # Simple anti-windup clamp
                        self.vel_int = _clamp(self.vel_int + err * h, -0.35, 0.35)
                        req_iq = self.vel_kp * err + self.vel_ki * self.vel_int
                        self.iq = _clamp(req_iq, -self.limits.max_current_a, self.limits.max_current_a)
                        motor_trq = self.iq * self.kt
                elif active == M.POSITION:
                    clamped_ref = _clamp(pos_ref, self.limits.soft_min_rad, self.limits.soft_max_rad)
                    err = clamped_ref - self._pos()
                    target_vel = _clamp(self.pos_kp * err - self.pos_kd * self.vel,
                                        -self.limits.max_speed_rad_s, self.limits.max_speed_rad_s)
                    verr = target_vel - self.vel
                    req_iq = self.vel_kp * verr + 0.04 * err
                    self.iq = _clamp(req_iq, -self.limits.max_current_a, self.limits.max_current_a)
                    motor_trq = self.iq * self.kt
                elif active == M.MIT:
                    kp = _clamp(self.kp, 0.0, self.limits.max_mit_kp)
                    kd = _clamp(self.kd, 0.0, self.limits.max_mit_kd)
                    req_trq = kp * (pos_ref - self._pos()) + kd * (vel_ref - self.vel) + trq_ref
                    req_trq = _clamp(req_trq, -self.limits.max_torque_nm, self.limits.max_torque_nm)
                    self.iq = _clamp(req_trq / self.kt, -self.limits.max_current_a, self.limits.max_current_a)
                    motor_trq = self.iq * self.kt
            else:
                self.iq = 0.0

            wall_trq = 0.0
            if self.hard_stop_min_rad is not None and self.pos_raw < self.hard_stop_min_rad:
                pen = self.hard_stop_min_rad - self.pos_raw
                wall_trq += 12.0 * pen - 0.15 * self.vel
            if self.hard_stop_max_rad is not None and self.pos_raw > self.hard_stop_max_rad:
                pen = self.pos_raw - self.hard_stop_max_rad
                wall_trq -= 12.0 * pen + 0.15 * self.vel
            if self.contact_wall_rad is not None and self._pos() > self.contact_wall_rad:
                pen = self._pos() - self.contact_wall_rad
                wall_trq -= 18.0 * pen + 0.18 * self.vel

            net_trq = motor_trq + self.ext_torque_nm + wall_trq - self.viscous_b * self.vel
            acc = net_trq / self.inertia
            if not self.stall_mode:
                self.vel += acc * h
                self.vel = _clamp(self.vel, -self.limits.max_speed_rad_s * 1.5, self.limits.max_speed_rad_s * 1.5)
                self.pos_raw += self.vel * h

            # Mild hard-stop clamp so position never tunnels through wall.
            if self.hard_stop_min_rad is not None and self.pos_raw < self.hard_stop_min_rad - 0.02:
                self.pos_raw = self.hard_stop_min_rad - 0.02
                if self.vel < 0:
                    self.vel = 0.0
            if self.hard_stop_max_rad is not None and self.pos_raw > self.hard_stop_max_rad + 0.02:
                self.pos_raw = self.hard_stop_max_rad + 0.02
                if self.vel > 0:
                    self.vel = 0.0

            # Simple regenerative bus rise during braking power (iq * vel < 0)
            elec_power = motor_trq * self.vel
            regen_bump = max(0.0, -elec_power) * 1.4
            self.vbus = self.limits.vbus_nominal_v + min(3.2, regen_bump)
            self.temp_c += (self.iq * self.iq * 0.08 - (self.temp_c - 28.0) * 0.02) * h

    def step_sleep(self, dt_s: float) -> None:
        self._advance(dt_s)

    def read_state(self) -> JointSample:
        return JointSample(
            t_s=self.t,
            pos_rad=self._pos(),
            vel_rad_s=self.vel,
            iq_a=self.iq,
            vbus_v=self.vbus,
            temp_c=self.temp_c,
            state=self.state,
            fault=self.fault,
            rtt_ms=0.25,
            cmd_mode=self.mode.name,
            ext_torque_nm=self.ext_torque_nm,
        )

    def enable(self, mode: proto.XdrMode, kp: float = 0.0, kd: float = 0.0) -> None:
        self.mode = mode
        self.state = _MODE_STATE[mode]
        self.kp = kp
        self.kd = kd
        self.last_cmd_t = self.t

    def send_target(
        self,
        mode: proto.XdrMode,
        *,
        position_rad: float = 0.0,
        velocity_rad_s: float = 0.0,
        current_a: float = 0.0,
        torque_nm: float = 0.0,
        kp: float = 0.0,
        kd: float = 0.0,
    ) -> JointSample:
        self._step_counter += 1
        if self.fail_on_step is not None and self._step_counter >= self.fail_on_step:
            raise RuntimeError("injected backend failure")
        if self.mode != mode or (mode == M.MIT and (kp != self.kp or kd != self.kd)):
            self.enable(mode, kp=kp, kd=kd)
        self.last_cmd_t = self.t
        cmd_val = {
            M.POSITION: position_rad,
            M.VELOCITY: velocity_rad_s,
            M.CURRENT: current_a,
            M.TORQUE: torque_nm,
            M.MIT: position_rad,
        }.get(mode, 0.0)
        self._advance(
            self.dt_s,
            cmd_mode=mode,
            cmd_val=cmd_val,
            pos_ref=position_rad,
            vel_ref=velocity_rad_s,
            cur_ref=current_a,
            trq_ref=torque_nm,
        )
        # Simulated CAN RTT jitter (0.18 - 0.55 ms)
        rtt_ms = 0.22 + 0.06 * abs(math.sin(self._step_counter * 0.37))
        return JointSample(
            t_s=self.t,
            pos_rad=self._pos(),
            vel_rad_s=self.vel,
            iq_a=self.iq,
            vbus_v=self.vbus,
            temp_c=self.temp_c,
            state=self.state,
            fault=self.fault,
            rtt_ms=rtt_ms,
            cmd_mode=mode.name,
            cmd_val=cmd_val,
            ext_torque_nm=self.ext_torque_nm,
        )

    def release(self) -> None:
        self.state = 0
        self.mode = M.NONE
        self.iq = 0.0
        self.vel_int = 0.0
        self.release_count += 1

    def set_zero_pos(self) -> float:
        prev = self.pos_home
        self.pos_home = self.pos_raw
        return self.pos_home - prev


class XHubCanJointBackend:
    """Real XHub CAN backend with strict bitrate verification and safety gates."""

    name = "can"
    simulated = False
    supports_hw_zero = False  # Xmdr CAN has no CMD_SET_ZERO_POS; tracks software offset.

    def __init__(
        self,
        *,
        node: int = 1,
        bitrate: int = 1_000_000,
        allow_tx: bool = False,
        live_motor: bool = False,
        limits: SafetyLimits | None = None,
        timeout_s: float = 0.05,
        hub: Any = None,
    ) -> None:
        if not (0 <= node <= 15):
            raise ValueError(f"CAN node must be 0..15, got {node}")
        if bitrate not in (500_000, 1_000_000):
            raise ValueError(f"Unsupported CAN bitrate: {bitrate}")
        self.node = node
        self.bitrate = bitrate
        self.allow_tx = allow_tx
        self.live_motor = live_motor
        self.limits = limits or SafetyLimits()
        self.timeout_s = timeout_s
        self._hub = hub
        self._pos_home = 0.0
        self._t0 = time.perf_counter()
        self._active_mode = M.NONE
        self._kp = 0.0
        self._kd = 0.0
        self._vbus_v = self.limits.vbus_nominal_v
        self._temp_c = 30.0
        self._sample_seq = 0
        self._last_sample = JointSample(0.0, 0.0, 0.0, 0.0, vbus_v=self._vbus_v, temp_c=self._temp_c)

    def now(self) -> float:
        return time.perf_counter() - self._t0

    def step_sleep(self, dt_s: float) -> None:
        time.sleep(max(0.0, dt_s))

    def _require_motion_allowed(self) -> None:
        if not (self.allow_tx and self.live_motor):
            raise PermissionError("CAN motion requires BOTH allow_tx=True and live_motor=True")

    def connect(self) -> None:
        if not self.allow_tx:
            raise PermissionError("CAN backend requires allow_tx=True to configure bitrate")
        if self._hub is None:
            sys.path.insert(0, str(XHUB_SDK_DIR))
            from xhub_sdk import XHub  # type: ignore
            self._hub = XHub(allow_tx=True)
        self._hub.__enter__()
        self._hub.configure(bus="can", rate=self.bitrate)
        self._wait_bus_config(self.bitrate)
        # Verify bitrate readback
        self._hub.configure()
        self._wait_bus_config(self.bitrate)
        self.set_zero_pos()

    def _wait_bus_config(self, expected_rate: int) -> None:
        deadline = time.perf_counter() + 1.0
        while time.perf_counter() < deadline:
            ev = self._hub.recv(timeout=max(0.005, deadline - time.perf_counter()))
            if ev is not None and getattr(ev, "can_rate", None) is not None:
                if ev.can_rate != expected_rate:
                    raise RuntimeError(f"XHub CAN bitrate mismatch: got {ev.can_rate}, expected {expected_rate}")
                return
        raise TimeoutError(f"Timed out waiting for XHub CAN bitrate {expected_rate}")

    def close(self) -> None:
        if self._hub is not None:
            try:
                self._hub.__exit__(None, None, None)
            finally:
                self._hub = None

    def health(self) -> dict[str, Any]:
        return dict(self._hub.health()) if self._hub is not None else {"online": False}

    def _request(self, cmd: proto.XdrCommand, action: proto.XdrAction) -> tuple[proto.XdrFeedback, float]:
        if action in (A.ENABLE, A.TARGET):
            self._require_motion_allowed()
        frame = proto.pack_frame(cmd, action)
        t_start = time.perf_counter()
        rx = self._hub.request_can(
            frame.id,
            frame.data,
            match=lambda f: self._match_raw(f, cmd, action),
            on_event=lambda _ev: None,
            timeout=self.timeout_s,
        )
        rtt_ms = (time.perf_counter() - t_start) * 1000.0
        fb = proto.unpack_frame(proto.XdrCanFrame(rx.arbitration_id, rx.data))
        if fb.kind == R.NACK:
            raise RuntimeError(f"CAN NACK for action={action.name} mode={cmd.mode.name}")
        return fb, rtt_ms

    @staticmethod
    def _match_raw(raw_frame: Any, cmd: proto.XdrCommand, action: proto.XdrAction) -> bool:
        try:
            fb = proto.unpack_frame(proto.XdrCanFrame(raw_frame.arbitration_id, raw_frame.data))
            return proto.matches(fb, cmd, action)
        except ValueError:
            return False

    def _read_vbus_temp(self) -> None:
        v_fb, _ = self._request(proto.XdrCommand(self.node, index=19), A.READ_DATA)
        if v_fb.size == 4:
            v = struct.unpack("<f", v_fb.value)[0]
            if math.isfinite(v):
                self._vbus_v = v
        t_fb, _ = self._request(proto.XdrCommand(self.node, index=20), A.READ_DATA)
        if t_fb.size == 4:
            tc = struct.unpack("<f", t_fb.value)[0]
            if math.isfinite(tc):
                self._temp_c = tc

    def read_state(self) -> JointSample:
        fb, rtt_ms = self._request(proto.XdrCommand(self.node), A.QUERY)
        pos = (fb.position_rad - self._pos_home) if fb.position_valid else self._last_sample.pos_rad
        vel = fb.velocity_rad_s if fb.velocity_valid else self._last_sample.vel_rad_s
        iq = fb.iq_a if fb.iq_valid else self._last_sample.iq_a
        state_fb, _ = self._request(proto.XdrCommand(self.node, index=17), A.READ_DATA)
        state = state_fb.value[0] if state_fb.size >= 1 else 0
        self._read_vbus_temp()
        self._last_sample = JointSample(
            t_s=self.now(),
            pos_rad=pos,
            vel_rad_s=vel,
            iq_a=iq,
            vbus_v=self._vbus_v,
            temp_c=self._temp_c,
            state=state,
            fault=fb.fault,
            rtt_ms=rtt_ms,
            cmd_mode=self._active_mode.name,
        )
        return self._last_sample

    def enable(self, mode: proto.XdrMode, kp: float = 0.0, kd: float = 0.0) -> None:
        self._require_motion_allowed()
        kp_c = _clamp(kp, 0.0, self.limits.max_mit_kp)
        kd_c = _clamp(kd, 0.0, self.limits.max_mit_kd)
        self._request(proto.XdrCommand(self.node, mode, kp=kp_c, kd=kd_c), A.ENABLE)
        # Allow one closed-loop PWM sample to seed i_dq.q before the first TARGET frame.
        time.sleep(0.002)
        self._active_mode = mode
        self._kp, self._kd = kp_c, kd_c

    def send_target(
        self,
        mode: proto.XdrMode,
        *,
        position_rad: float = 0.0,
        velocity_rad_s: float = 0.0,
        current_a: float = 0.0,
        torque_nm: float = 0.0,
        kp: float = 0.0,
        kd: float = 0.0,
    ) -> JointSample:
        self._require_motion_allowed()
        if self._active_mode != mode or (mode == M.MIT and (kp != self._kp or kd != self._kd)):
            self.enable(mode, kp=kp, kd=kd)
        cmd = proto.XdrCommand(
            node=self.node,
            mode=mode,
            position_rad=_clamp(position_rad, self.limits.soft_min_rad, self.limits.soft_max_rad) + self._pos_home,
            velocity_rad_s=_clamp(velocity_rad_s, -self.limits.max_speed_rad_s, self.limits.max_speed_rad_s),
            current_a=_clamp(current_a, -self.limits.max_current_a, self.limits.max_current_a),
            torque_nm=_clamp(torque_nm, -self.limits.max_torque_nm, self.limits.max_torque_nm),
            kp=_clamp(kp, 0.0, self.limits.max_mit_kp),
            kd=_clamp(kd, 0.0, self.limits.max_mit_kd),
        )
        fb, rtt_ms = self._request(cmd, A.TARGET)
        self._sample_seq += 1
        if self._sample_seq % 10 == 0:
            self._read_vbus_temp()
        pos = (fb.position_rad - self._pos_home) if fb.position_valid else self._last_sample.pos_rad
        vel = fb.velocity_rad_s if fb.velocity_valid else self._last_sample.vel_rad_s
        iq = fb.iq_a if fb.iq_valid else self._last_sample.iq_a
        self._last_sample = JointSample(
            t_s=self.now(),
            pos_rad=pos,
            vel_rad_s=vel,
            iq_a=iq,
            vbus_v=self._vbus_v,
            temp_c=self._temp_c,
            state=_MODE_STATE[mode],
            fault=fb.fault,
            rtt_ms=rtt_ms,
            cmd_mode=mode.name,
        )
        return self._last_sample

    def release(self) -> None:
        if self._hub is not None and self.allow_tx:
            try:
                self._request(proto.XdrCommand(self.node), A.RELEASE)
            finally:
                self._active_mode = M.NONE

    def set_zero_pos(self) -> float:
        sample = self.read_state()
        raw = sample.pos_rad + self._pos_home
        delta = raw - self._pos_home
        if self._active_mode == M.NONE and self._hub is not None:
            # CMD_SET_ZERO_POS (code 9) calls motor_zero() silently with no CAN reply.
            tx_id = (9 << 5) | self.node
            self._hub.send_can(tx_id, b"")
            deadline = time.perf_counter() + self.timeout_s
            while time.perf_counter() < deadline:
                ev = self._hub.recv(max(0.002, deadline - time.perf_counter()))
                if getattr(ev, "bus", None) == "can" and hasattr(ev, "queued"):
                    break
            time.sleep(0.005)
            self._pos_home = 0.0
            after = self.read_state()
            if abs(after.pos_rad) < 0.5:
                return delta
            self._pos_home = after.pos_rad
            return delta
        self._pos_home = raw
        return delta


class UsbJointBackend:
    """USB backend guard placeholder (actual GUI/USB driving lives in gui_operator_suite.py)."""

    name = "usb"
    simulated = False
    supports_hw_zero = True

    def __init__(self, *, port: str | None = None, live_motor: bool = False, limits: SafetyLimits | None = None) -> None:
        self.port = port
        self.live_motor = live_motor
        self.limits = limits or SafetyLimits()

    def connect(self) -> None:
        if not self.live_motor:
            raise PermissionError("USB joint backend requires --live-motor (use gui_operator_suite.py for UI tests)")
        raise NotImplementedError(
            "Direct headless USB joint loop is intentionally deferred; run gui_operator_suite.py for USB GUI testing "
            "or joint_scenarios.py --backend can --allow-tx --live-motor for real-time closed-loop scenarios."
        )

    def close(self) -> None:
        pass

    def release(self) -> None:
        pass


@contextmanager
def _guarded_motion(backend: JointBackend):
    try:
        yield
    finally:
        backend.release()


def run_s1_hard_stop_homing(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S1: VELOCITY crawl -> |Iq|>=thresh OR stall |dpos|<=eps for stall_s -> zero -> POSITION hold."""
    t0 = backend.now()
    samples: list[JointSample] = []
    trigger = "timeout"
    stall_anchor_pos: float | None = None
    stall_anchor_t: float | None = None
    dt_s = 0.01

    with _guarded_motion(backend):
        backend.enable(M.VELOCITY)
        deadline = t0 + lim.homing_timeout_s
        while backend.now() < deadline:
            s = backend.send_target(M.VELOCITY, velocity_rad_s=lim.homing_vel_rad_s)
            samples.append(s)
            if (backend.now() - t0) < lim.homing_blanking_s:
                # Ignore startup acceleration / cogging inrush during blanking window.
                stall_anchor_pos = None
                stall_anchor_t = None
            else:
                if abs(s.iq_a) >= lim.homing_current_thresh_a:
                    trigger = "current"
                    break
                if stall_anchor_pos is None or stall_anchor_t is None:
                    stall_anchor_pos, stall_anchor_t = s.pos_rad, s.t_s
                elif abs(s.pos_rad - stall_anchor_pos) > lim.homing_stall_eps_rad:
                    # Joint is still moving: slide the window anchor forward.
                    stall_anchor_pos, stall_anchor_t = s.pos_rad, s.t_s
                elif (s.t_s - stall_anchor_t) >= lim.homing_stall_s:
                    trigger = "stall"
                    break
            if not backend.simulated:
                backend.step_sleep(dt_s)

        if trigger == "timeout":
            return ScenarioResult("S1", "硬限位自动寻零", "FAIL", backend.now() - t0,
                                  {"trigger": trigger}, "未在时限内触发电流或堵转到位判据", samples)

        zero_delta = backend.set_zero_pos()
        backend.enable(M.POSITION)
        hold_steps = 30 if backend.simulated else 150
        for _ in range(hold_steps):
            s = backend.send_target(M.POSITION, position_rad=0.0)
            samples.append(s)
            if not backend.simulated:
                backend.step_sleep(dt_s)

    hold_err = abs(samples[-1].pos_rad)
    status = "PASS" if hold_err <= 0.05 else "WARN"
    return ScenarioResult(
        "S1",
        "硬限位自动寻零（电流/堵转双判据 + 热切位置保持）",
        status,
        backend.now() - t0,
        {
            "trigger": trigger,
            "hw_zero_used": backend.supports_hw_zero,
            "zero_delta_rad": round(zero_delta, 4),
            "peak_iq_a": round(max(abs(x.iq_a) for x in samples), 4),
            "hold_error_rad": round(hold_err, 4),
        },
        f"触发源={trigger}，零点偏移={zero_delta:.4f} rad，保持误差={hold_err:.4f} rad",
        samples,
    )


def run_s2_soft_limits(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S2: Bidirectional soft-limit clamping and reversal anti-windup."""
    t0 = backend.now()
    samples: list[JointSample] = []
    targets = [lim.soft_max_rad + 0.5, lim.soft_min_rad - 0.5, 0.0]
    with _guarded_motion(backend):
        backend.enable(M.POSITION)
        for tgt in targets:
            for _ in range(35):
                samples.append(backend.send_target(M.POSITION, position_rad=tgt))
                if not backend.simulated:
                    backend.step_sleep(0.01)
    max_pos = max(x.pos_rad for x in samples)
    min_pos = min(x.pos_rad for x in samples)
    ok = max_pos <= lim.soft_max_rad + 0.08 and min_pos >= lim.soft_min_rad - 0.08
    return ScenarioResult(
        "S2",
        "双向软限位钳位与防饱和",
        "PASS" if ok else "FAIL",
        backend.now() - t0,
        {
            "min_pos_rad": round(min_pos, 4),
            "max_pos_rad": round(max_pos, 4),
            "soft_min_rad": lim.soft_min_rad,
            "soft_max_rad": lim.soft_max_rad,
        },
        f"实测范围 [{min_pos:.3f}, {max_pos:.3f}] rad",
        samples,
    )


def run_s3_mit_impedance(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S3: MIT variable-stiffness impedance (soft / medium / stiff / pure damping)."""
    t0 = backend.now()
    samples: list[JointSample] = []
    profiles = [
        ("soft", round(0.08 * lim.max_mit_kp, 4), round(0.4 * lim.max_mit_kd, 4), 0.02),
        ("medium", round(0.32 * lim.max_mit_kp, 4), round(0.6 * lim.max_mit_kd, 4), 0.02),
        ("stiff", lim.max_mit_kp, round(0.8 * lim.max_mit_kd, 4), 0.02),
        ("damping_only", 0.0, round(0.9 * lim.max_mit_kd, 4), 0.02),
    ]
    steps = 45 if backend.simulated else int(round(max(lim.interactive_hold_s, 1.0) / 0.01))
    deflections: dict[str, float] = {}
    with _guarded_motion(backend):
        if isinstance(backend, SimJointBackend):
            backend.pos_raw = backend.pos_home
            backend.vel = 0.0
        for label, kp, kd, load_nm in profiles:
            backend.enable(M.MIT, kp=kp, kd=kd)
            if isinstance(backend, SimJointBackend):
                backend.ext_torque_nm = load_nm
            seg: list[JointSample] = []
            for _ in range(steps):
                s = backend.send_target(M.MIT, position_rad=0.0, velocity_rad_s=0.0, torque_nm=0.0, kp=kp, kd=kd)
                seg.append(s)
                samples.append(s)
                if not backend.simulated:
                    backend.step_sleep(0.01)
            deflections[label] = round(max(abs(x.pos_rad) for x in seg) if not backend.simulated else abs(seg[-1].pos_rad), 4)
        if isinstance(backend, SimJointBackend):
            backend.ext_torque_nm = 0.0
    ordered = deflections["soft"] >= deflections["medium"] >= deflections["stiff"]
    return ScenarioResult(
        "S3",
        "MIT 变刚度柔顺阻抗与纯阻尼",
        "PASS" if ordered else "WARN",
        backend.now() - t0,
        {"deflections_rad": deflections},
        f"扰动偏转软/中/硬/纯阻尼={deflections}",
        samples,
    )


def run_s4_admittance_drag(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S4: Outer-loop admittance (M*ddq + B*dq + K*(q_v-q0) = tau_ext) + zero-force drag (K=0)."""
    t0 = backend.now()
    samples: list[JointSample] = []
    dt = 0.005
    max_spring_disp = 0.0
    max_drag_disp = 0.0
    with _guarded_motion(backend):
        backend.enable(M.POSITION)
        if backend.simulated:
            M_virt, B_virt, K_virt = 0.015, 0.08, 0.25
            q_v, dq_v = 0.0, 0.0
            # Phase A: compliant spring return (K > 0)
            for i in range(90):
                tau_ext = 0.03 if 10 <= i < 45 else 0.0
                if isinstance(backend, SimJointBackend):
                    backend.ext_torque_nm = tau_ext
                ddq = (tau_ext - B_virt * dq_v - K_virt * q_v) / M_virt
                dq_v += ddq * dt
                q_v = _clamp(q_v + dq_v * dt, lim.soft_min_rad, lim.soft_max_rad)
                s = backend.send_target(M.POSITION, position_rad=q_v)
                samples.append(s)
                max_spring_disp = max(max_spring_disp, abs(s.pos_rad))
            spring_end = abs(samples[-1].pos_rad)

            # Phase B: zero-force teaching drag (K = 0)
            q_v, dq_v = 0.0, 0.0
            for i in range(60):
                tau_ext = 0.025 if i < 30 else 0.0
                if isinstance(backend, SimJointBackend):
                    backend.ext_torque_nm = tau_ext
                ddq = (tau_ext - B_virt * dq_v) / M_virt
                dq_v += ddq * dt
                q_v = _clamp(q_v + dq_v * dt, lim.soft_min_rad, lim.soft_max_rad)
                s = backend.send_target(M.POSITION, position_rad=q_v)
                samples.append(s)
                max_drag_disp = max(max_drag_disp, abs(s.pos_rad))
            if isinstance(backend, SimJointBackend):
                backend.ext_torque_nm = 0.0
            ok = max_spring_disp > 0.03 and spring_end < max_spring_disp and max_drag_disp > 0.03
        else:
            # Real interactive hand-torque admittance using Iq feedback outside deadzone.
            kt = 0.01954
            iq_deadzone = 0.70
            steps_per_phase = int(round(max(lim.interactive_hold_s, 3.0) / dt))
            M_virt, B_spring, K_spring, B_drag = 0.004, 0.025, 0.06, 0.020
            q_v, dq_v, prev_iq = 0.0, 0.0, 0.0

            # Phase A: virtual spring admittance (push & release -> auto-return to 0)
            for _ in range(steps_per_phase):
                tau_ext = -math.copysign(max(0.0, abs(prev_iq) - iq_deadzone), prev_iq) * kt
                ddq = (tau_ext - B_spring * dq_v - K_spring * q_v) / M_virt
                dq_v = _clamp(dq_v + ddq * dt, -8.0, 8.0)
                q_v = _clamp(q_v + dq_v * dt, lim.soft_min_rad, lim.soft_max_rad)
                s = backend.send_target(M.POSITION, position_rad=q_v)
                s.ext_torque_nm = tau_ext
                prev_iq = s.iq_a
                samples.append(s)
                max_spring_disp = max(max_spring_disp, abs(s.pos_rad))
                backend.step_sleep(dt)
            spring_end = abs(samples[-1].pos_rad)

            # Phase B: zero-force teaching drag (K = 0, smooth handoff from current pos)
            drag_start = samples[-1].pos_rad
            q_v, dq_v = drag_start, 0.0
            for _ in range(steps_per_phase):
                tau_ext = -math.copysign(max(0.0, abs(prev_iq) - iq_deadzone), prev_iq) * kt
                ddq = (tau_ext - B_drag * dq_v) / M_virt
                dq_v = _clamp(dq_v + ddq * dt, -8.0, 8.0)
                q_v = _clamp(q_v + dq_v * dt, lim.soft_min_rad, lim.soft_max_rad)
                s = backend.send_target(M.POSITION, position_rad=q_v)
                s.ext_torque_nm = tau_ext
                prev_iq = s.iq_a
                samples.append(s)
                max_drag_disp = max(max_drag_disp, abs(s.pos_rad - drag_start))
                backend.step_sleep(dt)
            ok = max_spring_disp > 0.05 and spring_end < max_spring_disp and max_drag_disp > 0.05
    return ScenarioResult(
        "S4",
        "导纳控制与零力示教拖动",
        "PASS" if ok else "WARN",
        backend.now() - t0,
        {
            "max_spring_disp_rad": round(max_spring_disp, 4),
            "spring_return_err_rad": round(spring_end, 4),
            "max_drag_disp_rad": round(max_drag_disp, 4),
        },
        f"弹簧最大偏移={max_spring_disp:.3f} rad，回弹残差={spring_end:.3f} rad，示教拖动偏移={max_drag_disp:.3f} rad",
        samples,
    )


def run_s5_collision_retreat(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S5: Collision spike detection and rapid safe retreat (<30 ms)."""
    t0 = backend.now()
    samples: list[JointSample] = []
    detected_t: float | None = None
    retreated_t: float | None = None
    with _guarded_motion(backend):
        backend.enable(M.VELOCITY)
        max_steps = 80 if backend.simulated else 1200
        retreat_hold = 0
        for i in range(max_steps):
            if isinstance(backend, SimJointBackend) and 15 <= i <= 25:
                backend.ext_torque_nm = -0.09
            elif isinstance(backend, SimJointBackend):
                backend.ext_torque_nm = 0.0
            if detected_t is None:
                s = backend.send_target(M.VELOCITY, velocity_rad_s=lim.collision_vel_rad_s)
                if (backend.now() - t0) >= lim.homing_blanking_s and abs(s.iq_a) >= lim.collision_iq_a:
                    detected_t = s.t_s
                    backend.set_zero_pos()
                    backend.enable(M.POSITION)
                    s = backend.send_target(M.POSITION, position_rad=-lim.collision_retreat_rad)
                    retreated_t = s.t_s
            else:
                s = backend.send_target(M.POSITION, position_rad=-lim.collision_retreat_rad)
                retreat_hold += 1
                if not backend.simulated and retreat_hold >= 150:
                    samples.append(s)
                    break
            samples.append(s)
            if not backend.simulated:
                backend.step_sleep(0.005)
    reaction_ms = ((retreated_t - detected_t) * 1000.0) if (detected_t is not None and retreated_t is not None) else -1.0
    retreat_delta_rad = round(samples[-1].pos_rad, 4) if detected_t is not None and samples else 0.0
    ok = detected_t is not None and 0.0 <= reaction_ms <= lim.collision_retreat_ms
    return ScenarioResult(
        "S5",
        "碰撞检测与安全退让",
        "PASS" if ok else "FAIL",
        backend.now() - t0,
        {"detected": detected_t is not None, "reaction_ms": round(reaction_ms, 3),
         "retreat_delta_rad": retreat_delta_rad,
         "peak_iq_a": round(max(abs(x.iq_a) for x in samples), 4)},
        f"碰撞检出={detected_t is not None}，退让响应={reaction_ms:.2f} ms，回退量={retreat_delta_rad:.3f} rad",
        samples,
    )


def run_s6_constant_force_clamp(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S6: Approach wall slowly -> detect contact -> hold constant torque/current."""
    t0 = backend.now()
    samples: list[JointSample] = []
    contacted = False
    hold_iq: list[float] = []
    with _guarded_motion(backend):
        if isinstance(backend, SimJointBackend):
            backend.pos_raw = backend.pos_home
            backend.contact_wall_rad = 0.20
        backend.enable(M.VELOCITY)
        max_steps = 100 if backend.simulated else 1800
        hold_steps = int(round(max(lim.interactive_hold_s, 1.5) / 0.005))
        for _ in range(max_steps):
            if not contacted:
                s = backend.send_target(M.VELOCITY, velocity_rad_s=lim.clamp_approach_vel_rad_s)
                if (backend.now() - t0) >= lim.homing_blanking_s and abs(s.iq_a) >= lim.clamp_contact_iq_a:
                    contacted = True
                    backend.enable(M.TORQUE)
            else:
                s = backend.send_target(M.TORQUE, torque_nm=min(lim.clamp_hold_torque_nm, lim.max_torque_nm))
                hold_iq.append(s.iq_a)
                if not backend.simulated and len(hold_iq) >= hold_steps:
                    samples.append(s)
                    break
            samples.append(s)
            if not backend.simulated:
                backend.step_sleep(0.005)
        if isinstance(backend, SimJointBackend):
            backend.contact_wall_rad = None
    steady = hold_iq[10:] if len(hold_iq) > 15 else hold_iq
    ripple = max(steady) - min(steady) if steady else 999.0
    avg = sum(steady) / len(steady) if steady else 0.0
    ripple_limit = 0.10 if backend.simulated else 0.60
    ok = contacted and len(hold_iq) >= 5 and ripple <= ripple_limit
    return ScenarioResult(
        "S6",
        "恒力夹持与接触保压",
        "PASS" if ok else "WARN",
        backend.now() - t0,
        {"contacted": contacted, "hold_samples": len(hold_iq),
         "iq_avg_a": round(avg, 4), "iq_ripple_a": round(ripple, 4)},
        f"接触触发={contacted}，保压样本={len(hold_iq)}，稳态平均电流={avg:.4f} A，电流纹波={ripple:.4f} A",
        samples,
    )


def run_s7_sine_tracking(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S7: Dynamic sinusoidal trajectory tracking and zero-crossing smoothness."""
    t0 = backend.now()
    samples: list[JointSample] = []
    amp = min(0.4, abs(lim.soft_max_rad) * 0.5)
    freq_hz = 0.8
    errors: list[float] = []
    with _guarded_motion(backend):
        backend.enable(M.POSITION)
        for i in range(140):
            dt_rel = i * 0.01
            ref = amp * math.sin(2.0 * math.pi * freq_hz * dt_rel)
            s = backend.send_target(M.POSITION, position_rad=ref)
            samples.append(s)
            errors.append(ref - s.pos_rad)
            if not backend.simulated:
                backend.step_sleep(0.01)
    rms = math.sqrt(sum(e * e for e in errors) / len(errors))
    max_err = max(abs(e) for e in errors)
    return ScenarioResult(
        "S7",
        "动态正弦轨迹跟踪与过零平滑",
        "PASS" if rms <= 0.20 else "WARN",
        backend.now() - t0,
        {"amp_rad": round(amp, 3), "freq_hz": freq_hz, "rms_error_rad": round(rms, 4), "max_error_rad": round(max_err, 4)},
        f"RMS={rms:.4f} rad，Max={max_err:.4f} rad",
        samples,
    )


def run_s8_step_load_rejection(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S8: Step load apply/release disturbance rejection in velocity hold."""
    t0 = backend.now()
    samples: list[JointSample] = []
    target_v = min(4.0 if backend.simulated else 10.0, lim.max_speed_rad_s * 0.5)
    total_steps = 120 if backend.simulated else 800
    with _guarded_motion(backend):
        backend.enable(M.VELOCITY)
        for i in range(total_steps):
            if isinstance(backend, SimJointBackend):
                backend.ext_torque_nm = -0.025 if 40 <= i < 80 else 0.0
            samples.append(backend.send_target(M.VELOCITY, velocity_rad_s=target_v))
            if not backend.simulated:
                backend.step_sleep(0.005)
        if isinstance(backend, SimJointBackend):
            backend.ext_torque_nm = 0.0
    load_vels = [x.vel_rad_s for x in samples[40:80]]
    dip = target_v - min(load_vels)
    final_err = abs(target_v - samples[-1].vel_rad_s)
    return ScenarioResult(
        "S8",
        "突加/突卸阶跃负载抗扰",
        "PASS" if final_err <= 1.0 else "WARN",
        backend.now() - t0,
        {"target_vel_rad_s": target_v, "max_dip_rad_s": round(dip, 4), "recovery_err_rad_s": round(final_err, 4)},
        f"最大跌落={dip:.3f} rad/s，恢复误差={final_err:.3f} rad/s",
        samples,
    )


def run_s9_speed_profile_regen(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S9: Low-speed crawl -> high-speed burst -> braking regen bus monitoring."""
    t0 = backend.now()
    samples: list[JointSample] = []
    hi_v = min(lim.max_speed_rad_s, 8.0)
    with _guarded_motion(backend):
        backend.enable(M.VELOCITY)
        for v_ref, count in ((0.6, 40), (hi_v, 50), (0.0, 40)):
            for _ in range(count):
                samples.append(backend.send_target(M.VELOCITY, velocity_rad_s=v_ref))
                if not backend.simulated:
                    backend.step_sleep(0.005)
    vbus_peak = max(x.vbus_v for x in samples)
    ok = vbus_peak < lim.vbus_ov_limit_v
    return ScenarioResult(
        "S9",
        "低速爬行→高速突发→制动回生母线监测",
        "PASS" if ok else "FAIL",
        backend.now() - t0,
        {"vbus_peak_v": round(vbus_peak, 3), "vbus_ov_limit_v": lim.vbus_ov_limit_v,
         "vel_peak_rad_s": round(max(abs(x.vel_rad_s) for x in samples), 3)},
        f"母线峰值={vbus_peak:.2f} V（过压线 {lim.vbus_ov_limit_v:.2f} V）",
        samples,
    )


def run_s10_hot_switch_chain(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S10: Bumpless closed-loop hot-switch chain VEL->POS->MIT->TORQUE->CUR->VEL."""
    t0 = backend.now()
    samples: list[JointSample] = []
    steps = [
        (M.VELOCITY, {"velocity_rad_s": 1.0}),
        (M.POSITION, {}),
        (M.MIT, {"kp": 0.08, "kd": 0.01}),
        (M.TORQUE, {"torque_nm": 0.01}),
        (M.CURRENT, {"current_a": 0.1}),
        (M.VELOCITY, {"velocity_rad_s": 0.5}),
    ]
    iq_jumps: list[float] = []
    prev_iq: float | None = None
    with _guarded_motion(backend):
        for mode, kwargs in steps:
            if mode in (M.POSITION, M.MIT):
                kwargs["position_rad"] = _clamp(samples[-1].pos_rad, lim.soft_min_rad, lim.soft_max_rad)
            for k in range(15):
                s = backend.send_target(mode, **kwargs)
                if k == 0 and prev_iq is not None:
                    iq_jumps.append(abs(s.iq_a - prev_iq))
                prev_iq = s.iq_a
                samples.append(s)
                if not backend.simulated:
                    backend.step_sleep(0.005)
    max_jump = max(iq_jumps) if iq_jumps else 0.0
    ok = max_jump <= lim.max_current_a * 1.1
    return ScenarioResult(
        "S10",
        "全闭环无冲击热切换链路",
        "PASS" if ok else "WARN",
        backend.now() - t0,
        {"chain": "VEL->POS->MIT->TORQUE->CUR->VEL", "max_iq_jump_a": round(max_jump, 4)},
        f"切换瞬间最大电流跳变={max_jump:.4f} A",
        samples,
    )


def run_s11_watchdog_and_estop(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S11: Jitter (<150 ms) tolerance + >300 ms silence watchdog release + E-stop re-enable."""
    t0 = backend.now()
    samples: list[JointSample] = []
    with _guarded_motion(backend):
        backend.enable(M.CURRENT)
        samples.append(backend.send_target(M.CURRENT, current_a=0.05))
        # Jitter < watchdog should keep motor enabled
        backend.step_sleep(0.12)
        alive = backend.read_state()
        samples.append(alive)
        if alive.state == 0:
            return ScenarioResult("S11", "看门狗断流与急停再使能", "FAIL", backend.now() - t0,
                                  {"jitter_alive": False}, "120 ms 抖动期误触发释放", samples)

        # Silence > 300 ms must release motor
        backend.step_sleep(0.32)
        tripped = backend.read_state()
        samples.append(tripped)
        if tripped.state != 0:
            return ScenarioResult("S11", "看门狗断流与急停再使能", "FAIL", backend.now() - t0,
                                  {"watchdog_released": False}, "超过 300 ms 断流未释放", samples)

        # E-stop & bumpless re-enable
        backend.enable(M.CURRENT)
        samples.append(backend.send_target(M.CURRENT, current_a=0.0))
        backend.release()
        after_estop = backend.read_state()
        samples.append(after_estop)
        backend.enable(M.CURRENT)
        re_enabled = backend.send_target(M.CURRENT, current_a=0.0)
        samples.append(re_enabled)

    ok = alive.state != 0 and tripped.state == 0 and after_estop.state == 0 and re_enabled.state != 0
    return ScenarioResult(
        "S11",
        "250 ms 看门狗断流保护 / 抖动容忍 / 急停再使能",
        "PASS" if ok else "FAIL",
        backend.now() - t0,
        {"jitter_alive": alive.state != 0, "watchdog_released": tripped.state == 0,
         "estop_released": after_estop.state == 0, "re_enabled": re_enabled.state != 0},
        "抖动保持、断流释放、急停与无冲击再使能均符合预期",
        samples,
    )


def run_s12_soak_and_rtt(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S12: Parameterized duration thermal & RTT endurance soak."""
    t0 = backend.now()
    samples: list[JointSample] = []
    rtts: list[float] = []
    period_s = 0.01
    with _guarded_motion(backend):
        backend.enable(M.CURRENT)
        i = 0
        while (backend.now() - t0) < lim.soak_duration_s:
            cur = 0.08 * math.sin(i * 0.2)
            s = backend.send_target(M.CURRENT, current_a=cur)
            samples.append(s)
            rtts.append(s.rtt_ms)
            i += 1
            if not backend.simulated:
                backend.step_sleep(period_s)
    rtt_stats = _percentiles(rtts)
    temp_rise = samples[-1].temp_c - samples[0].temp_c if samples else 0.0
    return ScenarioResult(
        "S12",
        "周期持久热态与 RTT 延迟长跑",
        "PASS" if len(samples) >= 5 else "FAIL",
        backend.now() - t0,
        {"samples": len(samples), "rtt_ms": rtt_stats, "temp_rise_c": round(temp_rise, 3),
         "peak_iq_a": round(max(abs(x.iq_a) for x in samples), 4)},
        f"样本={len(samples)}，RTT P99={rtt_stats['P99']:.3f} ms，温升={temp_rise:.2f} °C",
        samples,
    )


def run_s13_mit_trajectory(backend: JointBackend, lim: SafetyLimits) -> ScenarioResult:
    """S13: MIT sinusoidal position+velocity feedforward trajectory tracking."""
    t0 = backend.now()
    samples: list[JointSample] = []
    rtts: list[float] = []
    errors: list[float] = []
    kp = round(0.8 * lim.max_mit_kp, 4)
    kd = round(0.8 * lim.max_mit_kd, 4)
    amp = 0.4 if backend.simulated else min(6.0, abs(lim.soft_max_rad) * 0.95)
    freq_hz = 0.5
    omega = 2.0 * math.pi * freq_hz
    dt_s = 0.005
    steps = 120 if backend.simulated else 1200

    with _guarded_motion(backend):
        backend.enable(M.MIT, kp=kp, kd=kd)
        for i in range(steps):
            t_rel = i * dt_s
            pos_ref = amp * math.sin(omega * t_rel)
            vel_ref = amp * omega * math.cos(omega * t_rel)
            s = backend.send_target(
                M.MIT,
                position_rad=pos_ref,
                velocity_rad_s=vel_ref,
                torque_nm=0.0,
                kp=kp,
                kd=kd,
            )
            samples.append(s)
            rtts.append(s.rtt_ms)
            errors.append(pos_ref - s.pos_rad)
            if not backend.simulated:
                backend.step_sleep(dt_s)

    rms = math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else 0.0
    max_err = max((abs(e) for e in errors), default=0.0)
    peak_iq = max((abs(x.iq_a) for x in samples), default=0.0)
    peak_vel = max((abs(x.vel_rad_s) for x in samples), default=0.0)
    rtt_stats = _percentiles(rtts)
    thresh = 0.25 if backend.simulated else 0.50
    return ScenarioResult(
        "S13",
        "MIT 正弦轨迹跟踪（位置+速度前馈）",
        "PASS" if rms <= thresh else "WARN",
        backend.now() - t0,
        {
            "kp": kp,
            "kd": kd,
            "amp_rad": round(amp, 3),
            "freq_hz": freq_hz,
            "samples": len(samples),
            "rms_error_rad": round(rms, 4),
            "max_error_rad": round(max_err, 4),
            "peak_iq_a": round(peak_iq, 4),
            "peak_vel_rad_s": round(peak_vel, 3),
            "rtt_ms": rtt_stats,
        },
        f"Kp={kp}, Kd={kd}, RMS={rms:.4f} rad, Max={max_err:.4f} rad, 峰值Iq={peak_iq:.3f} A",
        samples,
    )


SCENARIO_REGISTRY: dict[str, Callable[[JointBackend, SafetyLimits], ScenarioResult]] = {
    "S1": run_s1_hard_stop_homing,
    "S2": run_s2_soft_limits,
    "S3": run_s3_mit_impedance,
    "S4": run_s4_admittance_drag,
    "S5": run_s5_collision_retreat,
    "S6": run_s6_constant_force_clamp,
    "S7": run_s7_sine_tracking,
    "S8": run_s8_step_load_rejection,
    "S9": run_s9_speed_profile_regen,
    "S10": run_s10_hot_switch_chain,
    "S11": run_s11_watchdog_and_estop,
    "S12": run_s12_soak_and_rtt,
    "S13": run_s13_mit_trajectory,
}


def write_scenario_report(
    results: list[ScenarioResult],
    *,
    report_root: Path = RUNS_DIR,
    run_name: str = "joint_scenarios",
    metadata: dict[str, Any] | None = None,
    write_csv_traces: bool = True,
) -> Path:
    folder = Path(report_root) / f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{run_name}"
    folder.mkdir(parents=True, exist_ok=False)
    issues: list[str] = []
    summary_items = []
    for r in results:
        summary_items.append({
            "scenario_id": r.scenario_id,
            "title": r.title,
            "status": r.status,
            "duration_s": round(r.duration_s, 4),
            "metrics": r.metrics,
            "detail": r.detail,
        })
        if r.status in ("FAIL", "WARN"):
            issues.append(f"[{r.status}] {r.scenario_id} {r.title}: {r.detail}")
        if write_csv_traces and r.samples:
            csv_path = folder / f"{r.scenario_id}.csv"
            with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t_s", "pos_rad", "vel_rad_s", "iq_a", "vbus_v", "temp_c", "state", "fault", "rtt_ms", "cmd_mode", "cmd_val", "ext_torque_nm"])
                for s in r.samples:
                    w.writerow([
                        f"{s.t_s:.6f}", f"{s.pos_rad:.5f}", f"{s.vel_rad_s:.5f}", f"{s.iq_a:.5f}",
                        f"{s.vbus_v:.3f}", f"{s.temp_c:.2f}", s.state, s.fault, f"{s.rtt_ms:.4f}",
                        s.cmd_mode, f"{s.cmd_val:.5f}", f"{s.ext_torque_nm:.5f}",
                    ])

    overall = "FAIL" if any(r.status == "FAIL" for r in results) else ("WARN" if issues else "PASS")
    payload = {
        "overall": overall,
        "metadata": metadata or {},
        "scenarios": summary_items,
        "issues": issues,
    }
    (folder / "summary.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    md = [
        f"# 关节典型工况测试报告 · {overall}",
        "",
        "| 场景 | 名称 | 状态 | 耗时 (s) | 关键结果 |",
        "|---|---|---|---:|---|",
    ]
    for r in results:
        md.append(f"| {r.scenario_id} | {r.title} | {r.status} | {r.duration_s:.3f} | {r.detail} |")
    if issues:
        md += ["", "## 问题清单"] + [f"- [ ] {x}" for x in issues]
    (folder / "report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    (folder / "issues.md").write_text(
        "# 问题清单\n\n" + ("\n".join(f"- [ ] {x}" for x in issues) + "\n" if issues else "无问题。\n"),
        encoding="utf-8",
    )
    return folder


def run_suite(
    backend: JointBackend,
    scenario_ids: list[str],
    limits: SafetyLimits,
    *,
    report_root: Path = RUNS_DIR,
    write_csv_traces: bool = True,
) -> tuple[list[ScenarioResult], Path]:
    limits.validate()
    results: list[ScenarioResult] = []
    backend.connect()
    try:
        for sid in scenario_ids:
            if not backend.simulated:
                backend.release()
                backend.step_sleep(0.3)
                backend.set_zero_pos()
            fn = SCENARIO_REGISTRY[sid]
            try:
                res = fn(backend, limits)
            except BaseException as exc:
                backend.release()
                res = ScenarioResult(sid, sid, "FAIL", 0.0, {"error": repr(exc)}, f"异常中止并已释放: {exc}")
                results.append(res)
                raise
            results.append(res)
    finally:
        try:
            backend.release()
        finally:
            backend.close()
        folder = write_scenario_report(
            results,
            report_root=report_root,
            run_name=f"joint_{backend.name}",
            metadata={"backend": backend.name, "simulated": backend.simulated, "limits": asdict(limits)},
            write_csv_traces=write_csv_traces,
        )
    return results, folder


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--backend", choices=("sim", "can", "usb"), default="sim")
    p.add_argument("--profile", choices=("default", "m3508-bench"), default="default")
    p.add_argument("--scenarios", default="all", help="all or comma-separated IDs like S1,S3,S4")
    p.add_argument("--dry-run", action="store_true", help="force offline sim backend")
    p.add_argument("--allow-tx", action="store_true", help="required for real CAN bitrate/TX")
    p.add_argument("--live-motor", action="store_true", help="required for real hardware motion")
    p.add_argument("--node", type=int, default=1)
    p.add_argument("--bitrate", type=int, choices=(500000, 1000000), default=1000000)
    p.add_argument("--duration-s", type=float, default=2.0, help="S12 soak duration in seconds")
    p.add_argument("--report-root", default=str(RUNS_DIR))
    p.add_argument("--no-csv", action="store_true")
    args = p.parse_args(argv)
    if args.dry_run:
        args.backend = "sim"
    if args.backend != "sim" and not args.live_motor:
        p.error(f"--backend {args.backend} requires --live-motor (default is --backend sim)")
    if args.backend == "can" and not args.allow_tx:
        p.error("--backend can requires BOTH --allow-tx and --live-motor")
    if args.scenarios.strip().lower() == "all":
        args.scenario_list = list(ALL_SCENARIOS)
    else:
        ids = [x.strip().upper() for x in args.scenarios.split(",") if x.strip()]
        bad = [x for x in ids if x not in SCENARIO_REGISTRY]
        if bad or not ids:
            p.error(f"Invalid scenarios: {bad or ids}")
        args.scenario_list = ids
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.profile == "m3508-bench":
        limits = SafetyLimits(
            max_current_a=10.0,
            max_torque_nm=0.20,
            max_speed_rad_s=20.0,
            soft_min_rad=-6.28,
            soft_max_rad=6.28,
            max_mit_kp=0.15,
            max_mit_kd=0.0020,
            homing_vel_rad_s=-4.0,
            homing_current_thresh_a=4.0,
            homing_stall_eps_rad=0.015,
            homing_stall_s=0.35,
            homing_blanking_s=0.30,
            homing_timeout_s=10.0,
            clamp_approach_vel_rad_s=12.0,
            clamp_contact_iq_a=3.0,
            clamp_hold_torque_nm=0.10,
            collision_vel_rad_s=5.0,
            collision_iq_a=5.0,
            collision_retreat_rad=0.8,
            interactive_hold_s=5.0,
            soak_duration_s=args.duration_s,
        )
    else:
        limits = SafetyLimits(soak_duration_s=args.duration_s)
    limits.validate()
    if args.backend == "sim":
        backend: JointBackend = SimJointBackend(limits=limits)
    elif args.backend == "can":
        backend = XHubCanJointBackend(
            node=args.node,
            bitrate=args.bitrate,
            allow_tx=args.allow_tx,
            live_motor=args.live_motor,
            limits=limits,
        )
    else:
        backend = UsbJointBackend(live_motor=args.live_motor, limits=limits)
    results, folder = run_suite(
        backend,
        args.scenario_list,
        limits,
        report_root=Path(args.report_root),
        write_csv_traces=not args.no_csv,
    )
    print(f"REPORT: {folder}")
    return int(any(r.status == "FAIL" for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
