"""Shared geometry constants, joint limits, presets, and servo calibration config for MK-VI V3.4."""

import copy
import json
import os
from typing import Any, Dict, List, Tuple

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONFIG_PATH = os.path.join(APP_DIR, "servo_config.json")

# Exact MK-VI V3.4 mechanical dimensions (mm) — 1:1 with generate_mk6_cad.py
GEOM = {
    "Z_J1": 52.10,
    "J2_LOCAL_Z": 56.00,
    "D1": 108.10,            # Z_J1 + J2_LOCAL_Z
    "L_UPPER": 112.00,
    "J4_FLANGE_Z": 59.60,    # 59.5 + 0.10
    "L_FOREARM_B": 64.00,
    "L_FOREARM": 123.60,     # J4_FLANGE_Z + L_FOREARM_B
    "J6_FLANGE_Z": 59.60,    # 59.5 + 0.10
    "TOOL_OFFSET_Z": 5.25,
    "L_WRIST_BASE": 64.85,   # J6_FLANGE_Z + TOOL_OFFSET_Z
    "J7_SERVO_POS": (0.0, -16.0, 63.5),
    "GRIPPER_TIP_LOCAL": (0.0, 15.6, 104.0),  # Relative to T_tool (V3.5 slim parallel center)
    "PINION_PITCH_R_MM": 12.0,
    "PEN_BODY_LEN": 52.50,                    # 07_Tool_Spring_Pen_Plotter height above T_tool
    "BASE_RADIUS": 74.00,                     # Ø148 mm base shell
}

JOINT_NAMES: List[str] = [
    "J1 底座旋转",
    "J2 大臂俯仰",
    "J3 肘部弯曲",
    "J4 小臂自转",
    "J5 手腕俯仰",
    "J6 末端旋腕",
    "J7 齿轮平夹爪",
]

# Soft limits (deg): J1 ±140° matches ±145° base raceway; J4/J6 ±150° prevents internal 3P cable twisting
JOINT_LIMITS: List[Tuple[float, float]] = [
    (-140.0, 140.0),   # J1 (V3.4: inside 35..325 deg = ±145 deg annular raceway)
    (-75.0, 80.0),     # J2
    (-92.0, 100.0),    # J3 (link contact at -95.75 / +103.75 deg -> >=3 deg margin)
    (-150.0, 150.0),   # J4
    (-92.0, 100.0),    # J5 (link contact at -95.0 / +104.25 deg -> >=3 deg margin)
    (-150.0, 150.0),   # J6
    (-125.0, 5.0),     # J7 (-119.4°=100% wide open 50.4mm parallel gap, 0°=0% closed 0.4mm)
]

PRESETS: Dict[str, Dict[str, Any]] = {
    "ready": {"label": "战斗待机", "tool": "gripper", "angles": [0.0, 15.0, 58.0, 0.0, 62.0, 0.0, -76.4]},
    "home": {"label": "机械归零", "tool": "gripper", "angles": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
    "grab": {"label": "桌面抓取", "tool": "gripper", "angles": [-5.2, 25.2, 64.1, 0.0, 90.7, 0.0, -110.0]},
    "pen_ready": {"label": "写字待机", "tool": "pen", "angles": [0.0, 20.0, 96.0, 0.0, 64.0, 0.0, 0.0]},
    "fold": {"label": "低耗折叠", "tool": "gripper", "angles": [0.0, -55.0, 98.0, 0.0, 75.0, 0.0, -24.0]},
}

DEFAULT_CONFIG: Dict[str, Any] = {
    "version": "V3.5",
    "baudrate": 1000000,
    "default_speed": 600,
    "default_accel": 25,
    "max_torque": 800,
    "gripper_max_torque": 220,
    "gripper_force_stop_load_pct": 18.0,
    "gripper_force_stop_current_ma": 380,
    "gripper_force_backoff_deg": 1.2,
    "gripper_close_deg": 0.0,
    "gripper_open_deg": -119.4,
    "gripper_calibrated": False,
    "hw_safe_speed": True,
    "pen_protrusion_mm": 28.0,
    "paper_z_mm": 2.0,
    "pen_lift_mm": 14.0,
    "control_facing_deg": 0.0,
    "wasd_layout": "planar",
    "follow_cam_dir": False,
    "servos": [
        {"index": i, "id": i + 1, "name": JOINT_NAMES[i], "sign": 1, "offset_deg": 0.0,
         "min_deg": JOINT_LIMITS[i][0], "max_deg": JOINT_LIMITS[i][1]}
        for i in range(7)
    ],
}


def load_servo_config(path: str = DEFAULT_CONFIG_PATH) -> Dict[str, Any]:
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                loaded = json.load(f)
            for k in ("baudrate", "default_speed", "default_accel", "max_torque",
                      "gripper_max_torque", "gripper_force_stop_load_pct",
                      "gripper_force_stop_current_ma", "gripper_force_backoff_deg",
                      "gripper_close_deg", "gripper_open_deg", "gripper_calibrated",
                      "hw_safe_speed",
                      "pen_protrusion_mm", "paper_z_mm", "pen_lift_mm",
                      "control_facing_deg", "wasd_layout", "follow_cam_dir"):
                if k in loaded:
                    cfg[k] = loaded[k]
            if isinstance(loaded.get("servos"), list) and len(loaded["servos"]) == 7:
                for i, s in enumerate(loaded["servos"]):
                    cfg["servos"][i].update(s)
        except Exception:
            pass
    return cfg


def save_servo_config(cfg: Dict[str, Any], path: str = DEFAULT_CONFIG_PATH) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)


def clamp_joints(angles_deg: List[float], cfg: Dict[str, Any] | None = None) -> List[float]:
    limits = (
        [(float(s["min_deg"]), float(s["max_deg"])) for s in cfg["servos"]]
        if cfg and "servos" in cfg
        else JOINT_LIMITS
    )
    out = []
    for i, a in enumerate(angles_deg[:7]):
        lo, hi = limits[i]
        out.append(max(lo, min(hi, float(a))))
    while len(out) < 7:
        out.append(0.0)
    return out


def gripper_pct_to_j7(pct: float, cfg: Dict[str, Any] | None = None) -> float:
    """Map 0% (closed) .. 100% (open) to J7 angle using calibrated endpoints when available."""
    close_deg = float(cfg.get("gripper_close_deg", 0.0)) if cfg else 0.0
    open_deg = float(cfg.get("gripper_open_deg", -119.4)) if cfg else -119.4
    p = max(0.0, min(100.0, float(pct)))
    return close_deg + (p / 100.0) * (open_deg - close_deg)


def j7_to_gripper_pct(j7_deg: float, cfg: Dict[str, Any] | None = None) -> float:
    close_deg = float(cfg.get("gripper_close_deg", 0.0)) if cfg else 0.0
    open_deg = float(cfg.get("gripper_open_deg", -119.4)) if cfg else -119.4
    span = open_deg - close_deg
    if abs(span) < 1e-6:
        return 0.0
    p = (float(j7_deg) - close_deg) / span * 100.0
    return max(0.0, min(100.0, p))
