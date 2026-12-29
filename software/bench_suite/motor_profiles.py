"""Motor nameplates and conservative operator limits. SI units unless marked."""
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path


def _scenarios():
    return {
        "S1": dict(homing_vel_rad_s=-0.8, homing_current_thresh_a=0.15,
                   homing_stall_eps_rad=0.005, homing_stall_s=0.2),
        "S2": dict(soft_limit_rad=0.15),
        "S3": dict(kp=0.08, kd=0.008),
        "S4": dict(damping=0.008),
        "S5": dict(retreat_rad=0.05),
        "S6": dict(hold_current_a=0.1),
        "S7": dict(amplitude_rad=0.1, frequency_hz=0.5),
        "S8": dict(speed_rad_s=1),
        "S9": dict(crawl_rad_s=0.3, burst_rad_s=3),
        "S10": dict(transition_s=0.1),
        "S11": dict(silence_s=0.35),
        "S12": dict(duration_s=0.5),
    }


@dataclass(frozen=True)
class MotorProfile:
    name: str
    display_name: str
    pole_pairs: int
    rated_current_a: float
    max_current_a: float
    cal_current_a: float
    safe_openloop_duty_pct: float
    safe_openloop_speed_rad_s: float
    safe_current_a: float
    safe_torque_nm: float
    safe_speed_rad_s: float
    safe_pos_delta_rad: float
    safe_mit_kp: float
    safe_mit_kd: float
    safe_step_duration_s: float
    kv_rpm_per_v: float = 0
    kt_nm_per_a: float = 0
    rotor_encoder: int = 3
    vbus_nominal_v: float = 24
    can_node: int = 1
    can_bitrate: int = 1000000
    scenarios: dict[str, dict] = field(default_factory=_scenarios)
    notes: str = "MT6816 为示例，实机前须核实编码器、接线及铭牌。"

    def __post_init__(self):
        for key, value in vars(self).items():
            if key in ("name", "display_name", "notes"):
                if not isinstance(value, str) or (key != "notes" and not value.strip()):
                    raise ValueError(key)
            elif key == "scenarios":
                for sid, defaults in _scenarios().items():
                    if not isinstance(value, dict) or not isinstance(value.get(sid), dict):
                        raise ValueError(sid)
                    if not defaults.keys() <= value[sid].keys():
                        raise ValueError(sid)
                    for k, v in value[sid].items():
                        if type(v) not in (int, float) or not math.isfinite(v) or (
                                v == 0 or (v < 0 and k != "homing_vel_rad_s")):
                            raise ValueError(k)
            elif (type(value) not in (int, float) or not math.isfinite(value) or value < 0
                  or value == 0 and key not in ("kv_rpm_per_v", "kt_nm_per_a", "rotor_encoder")):
                raise ValueError(key)
        for key, valid in (("pole_pairs", range(1, 256)), ("can_node", range(1, 16)),
                           ("can_bitrate", (500000, 1000000)),
                           ("rotor_encoder", (0, 1, 3, 4, 5, 6, 7))):
            if type(getattr(self, key)) is not int or getattr(self, key) not in valid:
                raise ValueError(key)
        if not self.safe_current_a <= self.rated_current_a <= self.max_current_a or (
                self.cal_current_a > self.rated_current_a or self.safe_openloop_duty_pct > 100):
            raise ValueError("电流或占空比越界")
        reference = globals().get("BUILTIN_PROFILES", {}).get(self.name.lower())
        if reference and any(v > getattr(reference, k) for k, v in vars(self).items()
                             if k.startswith("safe_")):
            raise ValueError("超出内置台架限幅")


BUILTIN_PROFILES = {
    "m3508": MotorProfile("m3508", "DJI M3508", 7, 20, 40, 10, 8, 15, .5, .05, 10, .5, .2, .02, 1,
                          rotor_encoder=5, notes="正交 Sin/Cos 信号 (ENC_SINCOS=5)；实机前须核实接线及铭牌。"),
    "m2006": MotorProfile("m2006", "DJI M2006", 7, 3, 5, 1, 4, 7, .25, .02, 5, .2, .1, .01, .6),
}


def load_motor_profile(name_or_path: str) -> MotorProfile:
    preset = BUILTIN_PROFILES.get(str(name_or_path).lower())
    if preset:
        return preset
    try:
        return MotorProfile(**json.loads(Path(name_or_path).read_text(encoding="utf-8-sig")))
    except (TypeError, OverflowError) as exc:
        raise ValueError(f"档案格式错误 {exc}") from exc


def save_motor_profile_template(path: Path):
    Path(path).write_text(json.dumps(asdict(BUILTIN_PROFILES["m3508"]), indent=2,
                                    ensure_ascii=False), encoding="utf-8")
