#!/usr/bin/env python3
"""
Project MK-VI V3.4 · 3D 数字孪生控制台后端 (FastAPI + WebSocket)
支持：虚拟仿真 / 真机 ST-3215 双模式、6轴逆解、PS5手柄60Hz增量控、示教录放、同轴写字引擎与急停保护
"""

import argparse
import asyncio
import json
import math
import os
import sys
import threading
import time
import webbrowser
from contextlib import asynccontextmanager
from typing import Any, Dict, List, Optional, Set, Tuple

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel

APP_DIR = os.path.dirname(os.path.abspath(__file__))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from mk6_core import (
    DualSenseManager,
    JOINT_LIMITS,
    PRESETS,
    PhysicsWorld,
    SimulatedArm,
    STS3215Bus,
    clamp_joints,
    detect_active_chain,
    estimate_j2_torque_kgcm,
    forward_kinematics,
    generate_writing_plan,
    gripper_pct_to_j7,
    j7_to_gripper_pct,
    list_serial_ports,
    load_servo_config,
    save_servo_config,
    solve_dynamic_velocity_step,
    solve_ik,
)
from mk6_core.sts3215 import REG_TORQUE_ENABLE, REG_TORQUE_LIMIT, decode_status_error, deg_to_ticks, ticks_to_deg

REPO_ROOT = os.path.dirname(os.path.dirname(APP_DIR))
STATIC_DIR = os.path.join(APP_DIR, "static")
RECORDINGS_PATH = os.path.join(APP_DIR, "recordings.json")

_STL_ROOT = os.path.join(REPO_ROOT, "cad", "stl")
_STL_ASA = os.path.join(_STL_ROOT, "asa")
_STL_CF = os.path.join(_STL_ROOT, "cf")
STL_PARTS: Dict[str, str] = {
    "01A": os.path.join(_STL_ASA, "01A_Base_Weighted_Shell.stl"),
    "01B": os.path.join(_STL_ASA, "01B_Base_Bottom_Seal_Lid.stl"),
    "01C": os.path.join(_STL_ASA, "01C_Rear_IO_Bezel.stl"),
    "02": os.path.join(_STL_CF, "02_Shoulder_Turntable_Yoke.stl"),
    "03": os.path.join(_STL_CF, "03_Upper_Arm_Hollow_Exoskeleton.stl"),
    "04A": os.path.join(_STL_CF, "04A_Elbow_Pitch_Hub.stl"),
    "04B": os.path.join(_STL_CF, "04B_Forearm_Roll_Clevis.stl"),
    "05A": os.path.join(_STL_CF, "05A_Wrist_Pitch_Housing.stl"),
    "05B": os.path.join(_STL_CF, "05B_Wrist_Dovetail_Rotor.stl"),
    "06A": os.path.join(_STL_CF, "06A_Tool_Gripper_Body.stl"),
    "06B": os.path.join(_STL_CF, "06B_Tool_Gripper_Jaw.stl"),
    "07": os.path.join(_STL_ASA, "07_Tool_Spring_Pen_Plotter.stl"),
    "08": os.path.join(_STL_CF, "08_Wrist_Camera_Pod.stl"),
}


class ConnectReq(BaseModel):
    port: str = "sim"


class PhysicsToggleReq(BaseModel):
    enabled: bool


class PhysicsSpawnReq(BaseModel):
    material: str = "wood"


class TorqueReq(BaseModel):
    enabled: bool


class JointsReq(BaseModel):
    angles: List[float]
    speed: Optional[int] = None
    tool: Optional[str] = None


class SingleJointReq(BaseModel):
    index: int
    angle: float
    speed: Optional[int] = None


class ServoIdReq(BaseModel):
    id: Optional[int] = None


class ServoTestJogReq(BaseModel):
    id: int
    delta_deg: float = 5.0


class ResetConfirmReq(BaseModel):
    burn_eeprom: bool = False


class PS5ConfigReq(BaseModel):
    layout: Optional[str] = None
    deadzone: Optional[float] = None
    expo: Optional[bool] = None
    rumble: Optional[bool] = None
    inv_fwd: Optional[bool] = None
    inv_z: Optional[bool] = None


class IKReq(BaseModel):
    x: float
    y: float
    z: float
    pitch_deg: float = 180.0
    roll_deg: float = 0.0
    j4_deg: float = 0.0
    tool: Optional[str] = None
    move: bool = True
    speed: Optional[int] = None


class ToolReq(BaseModel):
    tool: str


class TeachRecordReq(BaseModel):
    label: Optional[str] = None
    dwell_s: float = 0.35
    speed: int = 500


class TeachPlayReq(BaseModel):
    loop: bool = False


class PlotterReq(BaseModel):
    mode: str = "text"
    content: str = "MK-VI"
    origin_x: float = 182.0
    origin_y: float = 0.0
    paper_z: Optional[float] = None
    lift_mm: Optional[float] = None
    char_height: float = 22.0
    shape_radius: float = 24.0


class ArmController:
    def __init__(self) -> None:
        self.cfg: Dict[str, Any] = load_servo_config()
        self.sim = SimulatedArm()
        self.physics = PhysicsWorld()
        self._last_grip_squeeze_pct: float = 0.0
        self._last_jaw_stop_deg: Optional[float] = None
        self._last_desk_load_boost: List[float] = [0.0] * 7
        self._cart_desk_push_mm: float = 0.0
        self.bus = STS3215Bus(baudrate=int(self.cfg.get("baudrate", 1000000)))

        self.mode: str = "sim"  # "sim" or "hardware"
        self.port: str = "sim"
        self.tool: str = "gripper"  # "gripper" or "pen"
        self.torque_enabled: bool = True

        self.angles: List[float] = list(PRESETS["ready"]["angles"])
        self.goal_angles: List[float] = list(self.angles)
        self.cmd_angles: List[float] = list(self.angles)
        self.cmd_speed: int = int(self.cfg.get("default_speed", 600))

        self.telemetry: List[Dict[str, Any]] = self.sim.get_telemetry(self.cfg)
        self._hw_lock = threading.RLock()
        self._hw_poll_idx: int = 0
        self._hw_miss_count: List[int] = [0] * 7
        self._hw_offline_tick: int = 0
        self._hw_offline_cursor: int = 0
        self._stall_elapsed: List[float] = [0.0] * 7
        self._stall_start_ticks: List[int] = [2048] * 7
        self._stall_diag_msg: List[str] = [""] * 7
        self._stall_diag_done: List[bool] = [False] * 7
        self._connect_alerts: List[str] = []
        self._thermal_alerts: List[str] = []
        self.alerts: List[str] = []
        self.status_msg: str = "已就绪（虚拟仿真模式）"
        self.limit_rumble_flag: bool = False
        self.rumble_strength: float = 0.0

        # Trajectory player (Teach Replay or Pen Plotter)
        self.traj_queue: List[Dict[str, Any]] = []
        self.traj_idx: int = 0
        self.traj_total: int = 0
        self.traj_active: bool = False
        self.traj_loop: bool = False
        self.traj_kind: str = "idle"  # "idle" | "teach" | "plotter"
        self.traj_dwell_until: float = 0.0

        # Teach keyframes & plotter preview & permanent multi-stroke ink
        self.recordings: List[Dict[str, Any]] = self._load_recordings()
        self.plotter_preview_strokes: List[List[List[float]]] = []
        self.ink_strokes: List[List[List[float]]] = []
        self._ink_pen_down: bool = False
        self._ink_point_count: int = 0

        # Version counters for slim WebSocket delta broadcasts
        self._cfg_ver: int = 1
        self._rec_ver: int = 1
        self._preview_ver: int = 1
        self._ink_ver: int = 1

        # Continuous velocity streaming state
        self.vel_jog: Dict[str, Any] = {
            "mode": "none",
            "vx": 0.0, "vy": 0.0, "vz": 0.0,
            "v_pitch": 0.0, "v_roll": 0.0, "v_grip": 0.0,
            "joint_idx": -1, "joint_dps": 0.0,
            "speed": 760,
            "expires_at": 0.0,
        }

        # Cached Cartesian target for smooth Gamepad / Jog / Gizmo movement
        fk0 = self._current_fk()
        self.cart_target: List[float] = list(fk0["tip_xyz"])
        self.cart_pitch: float = float(fk0["pitch_deg"])
        self.cart_roll: float = float(self.angles[5])
        self.dynamic_ctrl: Dict[str, Any] = {
            "active_ids": [1, 2, 3, 4, 5, 6],
            "tip_key": "tip",
            "tip_label": "末端夹爪/笔尖",
            "driven_joints": [],
            "singularity_mode": "idle",
            "note": "",
        }
        self.reset_wizard_active: bool = False
        self._refresh_dynamic_chain_info()

        self.ps5 = DualSenseManager()
        self.ps5_speed_idx: int = 1
        self._ps5_cam_orbit: List[float] = [0.0, 0.0, 0.0]
        self._ps5_lightbar_rgb: Tuple[int, int, int] = (0, 125, 255)
        self._ps5_r2_resist: float = 0.0

        self.ws_clients: Set[WebSocket] = set()
        self.ws_client_vers: Dict[WebSocket, Dict[str, int]] = {}

    def _load_recordings(self) -> List[Dict[str, Any]]:
        if os.path.exists(RECORDINGS_PATH):
            try:
                with open(RECORDINGS_PATH, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, list):
                    return data
            except Exception:
                pass
        return []

    def _save_recordings(self) -> None:
        with open(RECORDINGS_PATH, "w", encoding="utf-8") as f:
            json.dump(self.recordings, f, indent=2, ensure_ascii=False)

    def _current_fk(self) -> Dict[str, Any]:
        return forward_kinematics(
            self.angles,
            tool=self.tool,
            pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
        )

    def _active_online_mask(self) -> List[bool]:
        if self.mode != "hardware":
            return [True] * 7
        return [bool(t.get("online")) for t in self.telemetry[:7]]

    def _refresh_dynamic_chain_info(self, driven: Optional[List[Dict[str, Any]]] = None, mode: str = "idle", note: str = "") -> None:
        chain = detect_active_chain(self._active_online_mask())
        self.dynamic_ctrl = {
            "active_ids": chain["active_ids"],
            "tip_key": chain["tip_key"],
            "tip_label": chain["tip_label"],
            "driven_joints": driven if driven is not None else [],
            "singularity_mode": mode,
            "note": note,
        }

    def _sync_cart_from_angles(self, angles: List[float]) -> None:
        fk = forward_kinematics(
            angles,
            tool=self.tool,
            pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
        )
        chain = detect_active_chain(self._active_online_mask())
        tip_key = chain["tip_key"]
        self.cart_target = list(fk["joints_xyz"].get(tip_key, fk["tip_xyz"]))
        if abs(angles[3]) < 1.0:
            self.cart_pitch = float(angles[1] + angles[2] + angles[4])
        else:
            self.cart_pitch = float(fk["pitch_deg"])
        self.cart_roll = float(angles[5])

    def _reset_stall_watch(self, idx: Optional[int] = None) -> None:
        indices = range(7) if idx is None else [idx]
        for i in indices:
            self._stall_elapsed[i] = 0.0
            self._stall_start_ticks[i] = int(self.telemetry[i].get("pos_ticks", 2048)) if i < len(self.telemetry) else 2048
            self._stall_diag_msg[i] = ""
            self._stall_diag_done[i] = False

    def _rebuild_hw_alerts(self) -> None:
        merged: List[str] = []
        seen = set()
        for src in (self._thermal_alerts, [m for m in self._stall_diag_msg if m], self._connect_alerts):
            for msg in src:
                if msg and msg not in seen:
                    seen.add(msg)
                    merged.append(msg)
        self.alerts = merged

    def _refresh_missing_alert(self) -> None:
        missing = [
            int(self.cfg["servos"][i]["id"])
            for i in range(7)
            if not self.telemetry[i].get("online")
        ]
        filtered = [a for a in self._connect_alerts if not a.startswith("未检测到舵机 ID:")]
        if missing:
            filtered.insert(0, f"未检测到舵机 ID: {missing}")
        self._connect_alerts = filtered
        self._rebuild_hw_alerts()

    def _prepare_and_enable_online_servos(
        self,
        online_ids: List[int],
        hold_targets: List[Tuple[int, int, int, int]],
    ) -> Tuple[List[str], List[str]]:
        max_tq = int(self.cfg.get("max_torque", 800))
        repaired_notes: List[str] = []
        failed_notes: List[str] = []

        # 1. Inspect & repair EEPROM BEFORE writing hold targets (never enables torque here)
        for sid in online_ids:
            eep = self.bus.ensure_eeprom_ready(sid, max_torque=max_tq)
            for item in eep.get("repaired", []):
                repaired_notes.append(f"ID {sid}: {item}")
            if not eep.get("ok"):
                issues = eep.get("diag", {}).get("issues") or ["EEPROM 校验未通过"]
                failed_notes.append(f"ID {sid}: {'；'.join(issues)}")

        # 2. Soft-start: sync current physical ticks to goal BEFORE enabling torque
        if hold_targets:
            self.bus.sync_write_goals(hold_targets)

        # 3. Set torque limit, enable torque, and read back actual RAM registers to confirm
        for sid in online_ids:
            self.bus.write_u16(sid, REG_TORQUE_LIMIT, max_tq)
            ok_en = self.bus.set_torque_enable(sid, True)
            if not ok_en:
                self.bus._sleep(0.01)
                self.bus.set_torque_enable(sid, True)
            raw, err = self.bus.read_bytes_with_error(sid, REG_TORQUE_ENABLE, 10)
            if raw is None or len(raw) < 10:
                failed_notes.append(f"ID {sid} 上力状态回读失败")
                continue
            en = int(raw[0])
            tq_lim = int(raw[8] | (raw[9] << 8))
            probs: List[str] = []
            if en != 1:
                probs.append(f"TORQUE_ENABLE={en}")
            if tq_lim < 200:
                probs.append(f"TORQUE_LIMIT={tq_lim}")
            if err != 0:
                probs.append("/".join(decode_status_error(err)))
            if probs:
                failed_notes.append(f"ID {sid} 上力未生效 ({'，'.join(probs)})")

        return repaired_notes, failed_notes

    def connect(self, port: str) -> Dict[str, Any]:
        with self._hw_lock:
            self.stop_trajectory()
            self._hw_miss_count = [0] * 7
            self._hw_offline_tick = 0
            self._hw_offline_cursor = 0
            self._thermal_alerts = []
            self._connect_alerts = []
            self._reset_stall_watch()

            if port == "sim" or not port:
                self.bus.close()
                self.mode = "sim"
                self.port = "sim"
                self.torque_enabled = self.sim.torque_enabled
                self.angles = list(self.sim.angles)
                self.goal_angles = list(self.angles)
                self.cmd_angles = list(self.angles)
                self.telemetry = self.sim.get_telemetry(self.cfg)
                self.alerts = []
                self.status_msg = "已切换至虚拟仿真模式"
                self._sync_cart_from_angles(self.angles)
                return {"ok": True, "mode": self.mode, "message": self.status_msg}

            try:
                self.bus.open(port=port, baudrate=int(self.cfg.get("baudrate", 1000000)))
            except Exception as e:
                self.mode = "sim"
                self.port = "sim"
                self.status_msg = f"串口打开失败: {e}"
                return {"ok": False, "mode": "sim", "message": self.status_msg}

            # Soft-start: read real angles WITHOUT clamping out-of-limit servos so arm never jumps
            read_angles = list(self.angles)
            new_tel = []
            online_ids: List[int] = []
            hold_targets: List[Tuple[int, int, int, int]] = []
            limit_warns: List[str] = []
            accel = int(self.cfg.get("default_accel", 25))
            for i, scfg in enumerate(self.cfg["servos"]):
                sid = int(scfg["id"])
                tel = self.bus.read_telemetry(sid, sign=int(scfg.get("sign", 1)), offset_deg=float(scfg.get("offset_deg", 0.0)))
                new_tel.append(tel)
                if tel["online"]:
                    online_ids.append(sid)
                    deg = float(tel["deg"])
                    read_angles[i] = deg
                    hold_targets.append((sid, int(tel["pos_ticks"]), 350, accel))
                    lo = float(scfg.get("min_deg", JOINT_LIMITS[i][0]))
                    hi = float(scfg.get("max_deg", JOINT_LIMITS[i][1]))
                    if deg < lo - 1.0 or deg > hi + 1.0:
                        limit_warns.append(f"⚠️ ID {sid} 当前角度 {deg:.1f}° 超出安全限位 [{lo:.0f}°, {hi:.0f}°]（可直接点【设为 0° (2048)】重置零位）")

            if not online_ids:
                self.bus.close()
                self.mode = "sim"
                self.port = "sim"
                self.status_msg = "串口已连但未扫描到 1~7 号舵机，请检查 12V 电源与总线接线"
                return {"ok": False, "mode": "sim", "message": self.status_msg}

            repaired_notes, failed_notes = self._prepare_and_enable_online_servos(online_ids, hold_targets)

            self.mode = "hardware"
            self.port = port
            self.telemetry = new_tel
            self.angles = list(read_angles)
            self.goal_angles = list(read_angles)
            self.cmd_angles = list(read_angles)
            self.torque_enabled = (len(failed_notes) < len(online_ids))
            self._refresh_dynamic_chain_info()
            self._sync_cart_from_angles(clamp_joints(read_angles, self.cfg))
            self._reset_stall_watch()

            missing = [int(s["id"]) for s in self.cfg["servos"] if int(s["id"]) not in online_ids]
            self._connect_alerts = []
            if missing:
                self._connect_alerts.append(f"未检测到舵机 ID: {missing}")
            self._connect_alerts.extend(limit_warns)
            self._connect_alerts.extend(failed_notes)
            self._rebuild_hw_alerts()

            repair_tag = f"（已自动修复 {len(repaired_notes)} 项寄存器）" if repaired_notes else ""
            fail_tag = f" · {len(failed_notes)} 项异常" if failed_notes else ""
            self.status_msg = f"真机已连接 ({port}) · 在线 {len(online_ids)}/7 颗{repair_tag}{fail_tag}"
            return {
                "ok": True,
                "mode": self.mode,
                "online_ids": online_ids,
                "repaired": repaired_notes,
                "failed": failed_notes,
                "message": self.status_msg,
            }

    def clear_vel_jog(self) -> None:
        self.vel_jog["mode"] = "none"
        self.vel_jog["vx"] = 0.0
        self.vel_jog["vy"] = 0.0
        self.vel_jog["vz"] = 0.0
        self.vel_jog["v_pitch"] = 0.0
        self.vel_jog["v_roll"] = 0.0
        self.vel_jog["v_grip"] = 0.0
        self.vel_jog["joint_idx"] = -1
        self.vel_jog["joint_dps"] = 0.0
        self._cart_desk_push_mm = 0.0

    def set_vel_cart(self, msg: Dict[str, Any]) -> Dict[str, Any]:
        vx = float(msg.get("vx", 0.0))
        vy = float(msg.get("vy", 0.0))
        vz = float(msg.get("vz", 0.0))
        vp = float(msg.get("v_pitch", 0.0))
        vr = float(msg.get("v_roll", 0.0))
        vg = float(msg.get("v_grip", 0.0))
        spd = max(120, min(1400, int(msg.get("speed", 760))))
        if abs(vx) + abs(vy) + abs(vz) + abs(vp) + abs(vr) + abs(vg) <= 1e-4:
            self.clear_vel_jog()
            return {"ok": True}
        if self.traj_active:
            self.status_msg = "自动轨迹运行中，请先点击【停止】"
            return {"ok": False, "message": self.status_msg}
        if not self.torque_enabled:
            self.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
            return {"ok": False, "message": self.status_msg}
        self.vel_jog.update({
            "mode": "cart",
            "vx": vx, "vy": vy, "vz": vz,
            "v_pitch": vp, "v_roll": vr, "v_grip": vg,
            "speed": spd,
            "expires_at": time.monotonic() + 0.35,
        })
        return {"ok": True}

    def set_vel_joint(self, msg: Dict[str, Any]) -> Dict[str, Any]:
        idx = int(msg.get("index", -1))
        dps = float(msg.get("dps", 0.0))
        if not (0 <= idx < 7) or abs(dps) <= 1e-3:
            self.clear_vel_jog()
            return {"ok": True}
        if self.traj_active:
            self.status_msg = "自动轨迹运行中，请先点击【停止】"
            return {"ok": False, "message": self.status_msg}
        if not self.torque_enabled:
            self.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
            return {"ok": False, "message": self.status_msg}
        if self.mode == "hardware" and not self.telemetry[idx].get("online"):
            self.status_msg = f"ID {idx + 1} 舵机离线，无法移动（请检查接线或点刷新重连）"
            return {"ok": False, "message": self.status_msg}
        self.vel_jog.update({
            "mode": "joint",
            "joint_idx": idx,
            "joint_dps": dps,
            "expires_at": time.monotonic() + 0.35,
        })
        return {"ok": True}

    def set_orientation(self, pitch_deg: float, roll_deg: Optional[float] = None) -> Dict[str, Any]:
        if not self.torque_enabled or self.traj_active:
            return {"ok": False, "message": "当前处于卸力或自动运行状态"}
        self.clear_vel_jog()
        npitch = max(35.0, min(195.0, float(pitch_deg)))
        nroll = self.cart_roll if roll_deg is None else max(-150.0, min(150.0, float(roll_deg)))
        pen_pro = float(self.cfg.get("pen_protrusion_mm", 28.0))
        cx, cy, cz = self.cart_target
        r_xy = math.hypot(cx, cy)
        ux, uy = (cx / r_xy, cy / r_xy) if r_xy > 1e-4 else (1.0, 0.0)
        paper_z = float(self.cfg.get("paper_z_mm", 2.0))
        min_z = max(8.0, paper_z)

        candidates = [(0.0, 0.0), (0.0, 14.0), (0.0, -22.0), (0.0, 28.0), (0.0, -45.0),
                      (-25.0, 0.0), (25.0, 0.0), (0.0, -65.0), (45.0, 0.0), (-45.0, 0.0)]
        res = None
        used_pos = [cx, cy, cz]
        for dr, dz_try in candidates:
            nr = max(95.0, min(280.0, r_xy + dr))
            tx = ux * nr
            ty = uy * nr
            tz = max(min_z, min(335.0, cz + dz_try))
            cand = solve_ik(
                tx, ty, tz,
                pitch_deg=npitch,
                roll_deg=nroll,
                tool=self.tool,
                pen_protrusion_mm=pen_pro,
                current_angles=self.goal_angles,
            )
            if cand["ok"]:
                res = cand
                used_pos = [tx, ty, tz]
                break
        if not res or not res["ok"]:
            self.limit_rumble_flag = True
            self.status_msg = "当前位置无法调整到该朝向（可先略微移近或移远后再试）"
            return {"ok": False, "message": self.status_msg}
        res["angles_deg"][6] = self.goal_angles[6]
        self.set_joints(res["angles_deg"], speed=680, sync_cart=False)
        self.cart_target = used_pos
        self.cart_pitch = npitch
        self.cart_roll = nroll
        self.status_msg = f"末端朝向: 倾角 {npitch:.0f}° · 旋转 {nroll:.0f}°"
        return {"ok": True, "pitch_deg": npitch, "roll_deg": nroll}

    def drag_target(self, x: float, y: float, z: float, speed: int = 1050) -> None:
        if not self.torque_enabled or self.traj_active:
            return
        self.clear_vel_jog()
        cx, cy, cz = self.cart_target
        self.apply_gamepad_delta({
            "dx": float(x) - cx,
            "dy": float(y) - cy,
            "dz": float(z) - cz,
            "d_pitch": 0.0,
            "d_roll": 0.0,
            "speed": speed,
        })

    def clear_ink(self) -> Dict[str, Any]:
        self.ink_strokes.clear()
        self._ink_pen_down = False
        self._ink_point_count = 0
        self._ink_ver += 1
        return {"ok": True}

    def set_torque(self, enabled: bool) -> Dict[str, Any]:
        with self._hw_lock:
            self._reset_stall_watch()
            want = bool(enabled)
            if not want:
                self.clear_vel_jog()
                self.stop_trajectory()

            if self.mode == "sim":
                self.torque_enabled = want
                self.sim.set_torque(self.torque_enabled)
                if self.torque_enabled:
                    self.angles = list(self.sim.angles)
                    self.goal_angles = list(self.angles)
                    self.cmd_angles = list(self.angles)
                    self._sync_cart_from_angles(self.angles)
                self.status_msg = "已上力保持" if self.torque_enabled else "已卸力（可手动掰动示教）"
                return {"ok": True, "torque_enabled": self.torque_enabled, "message": self.status_msg}

            if want:
                # Re-read actual pose & repair EEPROM BEFORE writing hold targets (prevents jump)
                accel = int(self.cfg.get("default_accel", 25))
                hold_targets: List[Tuple[int, int, int, int]] = []
                online_ids: List[int] = []
                read_angles = list(self.angles)
                for i, scfg in enumerate(self.cfg["servos"]):
                    sid = int(scfg["id"])
                    tel = self.bus.read_telemetry(sid, int(scfg.get("sign", 1)), float(scfg.get("offset_deg", 0.0)))
                    self.telemetry[i] = tel
                    if tel["online"]:
                        self._hw_miss_count[i] = 0
                        read_angles[i] = float(tel["deg"])
                        online_ids.append(sid)
                        hold_targets.append((sid, int(tel["pos_ticks"]), 350, accel))

                if not online_ids:
                    self.torque_enabled = False
                    self.status_msg = "未检测到在线舵机，无法上力"
                    return {"ok": False, "torque_enabled": False, "message": self.status_msg}

                self.angles = list(read_angles)
                self.goal_angles = list(read_angles)
                self.cmd_angles = list(read_angles)
                self._sync_cart_from_angles(clamp_joints(read_angles, self.cfg))

                repaired_notes, failed_notes = self._prepare_and_enable_online_servos(online_ids, hold_targets)
                self._connect_alerts = [
                    a for a in self._connect_alerts
                    if a.startswith("未检测到舵机 ID:") or "超出安全限位" in a
                ]
                self._connect_alerts.extend(failed_notes)
                self._rebuild_hw_alerts()

                if len(failed_notes) >= len(online_ids):
                    self.torque_enabled = False
                    self.status_msg = "上力失败：" + "；".join(failed_notes)
                    return {"ok": False, "torque_enabled": False, "message": self.status_msg}

                self.torque_enabled = True
                repair_tag = f"（修复 {len(repaired_notes)} 项）" if repaired_notes else ""
                self.status_msg = f"已上力保持{repair_tag}"
                return {
                    "ok": True,
                    "torque_enabled": True,
                    "repaired": repaired_notes,
                    "failed": failed_notes,
                    "message": self.status_msg,
                }

            self.torque_enabled = False
            self.bus.emergency_stop_all()
            self._reset_stall_watch()
            self._rebuild_hw_alerts()
            self.status_msg = "已卸力（可手动掰动示教）"
            return {"ok": True, "torque_enabled": False, "message": self.status_msg}

    def emergency_stop(self) -> Dict[str, Any]:
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            self._reset_stall_watch()
            self.torque_enabled = False
            if self.mode == "hardware":
                self.bus.emergency_stop_all()
                self._rebuild_hw_alerts()
            else:
                self.sim.set_torque(False)
            self.status_msg = "急停已触发：全机卸力"
            return {"ok": True, "torque_enabled": False, "message": self.status_msg}

    def set_tool(self, tool: str) -> Dict[str, Any]:
        if tool not in ("gripper", "pen"):
            return {"ok": False, "message": f"未知末端工具: {tool}"}
        self.tool = tool
        self._ink_pen_down = False
        self._sync_cart_from_angles(self.angles)
        self.status_msg = f"末端已切换为: {'双指机械爪' if tool == 'gripper' else '同轴弹簧写字头'}"
        return {"ok": True, "tool": self.tool}

    def set_single_joint(self, index: int, angle: float, speed: Optional[int] = None, sync_cart: bool = True) -> Dict[str, Any]:
        if not (0 <= int(index) < 7):
            return {"ok": False, "message": f"无效关节序号: {index}"}
        idx = int(index)
        if self.mode == "hardware":
            if not self.torque_enabled:
                self.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                return {"ok": False, "message": self.status_msg}
            if not self.telemetry[idx].get("online"):
                self.status_msg = f"ID {idx + 1} 舵机离线，无法移动（请检查接线或点刷新重连）"
                return {"ok": False, "message": self.status_msg}

        scfg = self.cfg["servos"][idx]
        lo = float(scfg.get("min_deg", JOINT_LIMITS[idx][0]))
        hi = float(scfg.get("max_deg", JOINT_LIMITS[idx][1]))
        clamped_deg = round(max(lo, min(hi, float(angle))), 2)

        if not self.torque_enabled and self.mode == "sim":
            nxt = list(self.angles)
            nxt[idx] = clamped_deg
            return self.set_joints(nxt, speed=speed, sync_cart=sync_cart)

        self.goal_angles[idx] = clamped_deg
        if speed is not None:
            self.cmd_speed = max(80, min(2000, int(speed)))
        if self.mode == "sim":
            self.sim.set_targets(self.goal_angles, self.cmd_speed)
        else:
            self._stall_diag_done[idx] = False
        if sync_cart:
            self._sync_cart_from_angles(self.goal_angles)
        return {"ok": True, "index": idx, "angle": clamped_deg}

    def set_joints(self, angles: List[float], speed: Optional[int] = None, sync_cart: bool = True) -> Dict[str, Any]:
        if not self.torque_enabled:
            # In limp sim mode allow dragging virtual sliders directly as virtual hand-guiding
            if self.mode == "sim":
                clamped = clamp_joints(angles, self.cfg)
                if self.physics.enabled:
                    desk_res = self.physics.resolve_arm_desk_step(
                        0.02,
                        clamped,
                        clamped,
                        tool=self.tool,
                        torque_enabled=False,
                        pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
                    )
                    clamped = desk_res["resolved_angles"]
                    self._last_desk_load_boost = list(desk_res["joint_load_boost"])
                self.sim.force_pose(clamped)
                self.angles = list(clamped)
                self.goal_angles = list(clamped)
                self.cmd_angles = list(clamped)
                if sync_cart:
                    self._sync_cart_from_angles(clamped)
                return {"ok": True, "angles": clamped}
            self.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
            return {"ok": False, "message": self.status_msg}

        clamped = clamp_joints(angles, self.cfg)
        self.goal_angles = clamped
        if speed is not None:
            self.cmd_speed = max(80, min(2000, int(speed)))
        if self.mode == "sim":
            self.sim.set_targets(clamped, self.cmd_speed)
        else:
            for idx in range(7):
                self._stall_diag_done[idx] = False
        if sync_cart:
            self._sync_cart_from_angles(clamped)
        return {"ok": True, "angles": clamped}

    def _hw_target_ids(self, sid: Optional[int]) -> List[int]:
        if sid is not None:
            return [int(sid)]
        ids = [int(self.cfg["servos"][i]["id"]) for i in range(7) if self.telemetry[i].get("online")]
        return ids if ids else [int(s["id"]) for s in self.cfg["servos"]]

    def diagnose_servos(self, sid: Optional[int] = None) -> Dict[str, Any]:
        if self.mode != "hardware" or not self.bus.is_open:
            return {"ok": False, "message": "当前为虚拟仿真模式，请先连接真机串口后再诊断", "servos": []}
        if sid is not None and not (1 <= int(sid) <= 7):
            return {"ok": False, "message": f"舵机 ID 必须在 1~7 之间 (收到 {sid})", "servos": []}
        with self._hw_lock:
            target_ids = [int(sid)] if sid is not None else [int(s["id"]) for s in self.cfg["servos"]]
            servos = [self.bus.read_servo_diagnostics(s) for s in target_ids]
            online_list = [d for d in servos if d.get("online")]
            unhealthy = [d for d in online_list if not d.get("healthy")]
            summary = f"在线 {len(online_list)}/{len(target_ids)} 颗 · 异常 {len(unhealthy)} 颗"
            self.status_msg = f"舵机诊断完成：{summary}"
            return {"ok": True, "servos": servos, "summary": summary, "message": self.status_msg}

    def repair_servos(self, sid: Optional[int] = None) -> Dict[str, Any]:
        if self.mode != "hardware" or not self.bus.is_open:
            return {"ok": False, "message": "当前为虚拟仿真模式，请先连接真机串口"}
        if sid is not None and not (1 <= int(sid) <= 7):
            return {"ok": False, "message": f"舵机 ID 必须在 1~7 之间 (收到 {sid})"}
        with self._hw_lock:
            self.clear_vel_jog()
            max_tq = int(self.cfg.get("max_torque", 800))
            target_ids = self._hw_target_ids(sid)
            results: List[Dict[str, Any]] = []
            repaired_count = 0
            failed_msgs: List[str] = []
            for s in target_ids:
                res = self.bus.ensure_position_mode_ready(
                    s,
                    max_torque=max_tq,
                    enable_torque=self.torque_enabled,
                )
                results.append(res)
                if res.get("repaired"):
                    repaired_count += len(res["repaired"])
                diag = res.get("diag", {})
                if 1 <= s <= 7:
                    idx = s - 1
                    scfg = self.cfg["servos"][idx]
                    tel = self.bus.read_telemetry(s, sign=int(scfg.get("sign", 1)), offset_deg=float(scfg.get("offset_deg", 0.0)))
                    self.telemetry[idx] = tel
                    if tel["online"]:
                        self._hw_miss_count[idx] = 0
                        self.angles[idx] = float(tel["deg"])
                        self.goal_angles[idx] = float(tel["deg"])
                        self.cmd_angles[idx] = float(tel["deg"])
                    self._reset_stall_watch(idx)
                if not res.get("ok") and diag.get("online"):
                    failed_msgs.append(f"ID {s}: {'；'.join(diag.get('issues') or ['修复未通过'])}")
            self._connect_alerts = [
                a for a in self._connect_alerts
                if a.startswith("未检测到舵机 ID:") or "超出安全限位" in a
            ]
            self._connect_alerts.extend(failed_msgs)
            self._refresh_missing_alert()
            ok = len(failed_msgs) == 0
            self.status_msg = (
                f"寄存器修复完成（已修 {repaired_count} 项）"
                if ok
                else ("部分修复失败：" + "；".join(failed_msgs))
            )
            return {"ok": ok, "repaired_count": repaired_count, "results": results, "message": self.status_msg}

    def calibrate_middle_servo(self, sid: int) -> Dict[str, Any]:
        if not (1 <= int(sid) <= 7):
            return {"ok": False, "message": f"舵机 ID 必须在 1~7 之间 (收到 {sid})"}
        if self.mode != "hardware" or not self.bus.is_open:
            return {"ok": False, "message": "当前为虚拟仿真模式，请先连接真机串口"}
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            idx = int(sid) - 1
            scfg = self.cfg["servos"][idx]
            sign = int(scfg.get("sign", 1))
            off_deg = float(scfg.get("offset_deg", 0.0))

            before_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
            if not before_tel["online"]:
                self.status_msg = f"ID {sid} 舵机离线，无法标定零位"
                return {"ok": False, "id": sid, "message": self.status_msg}
            before_ticks = int(before_tel["pos_ticks"])

            cal_ok = self.bus.calibrate_middle(sid)
            if cal_ok and abs(off_deg) > 1e-6:
                scfg["offset_deg"] = 0.0
                off_deg = 0.0
                save_servo_config(self.cfg)
                self._cfg_ver += 1
            max_tq = int(self.cfg.get("max_torque", 800))
            if self.torque_enabled:
                ready_res = self.bus.ensure_position_mode_ready(sid, max_torque=max_tq, enable_torque=True)
            else:
                ready_res = self.bus.ensure_eeprom_ready(sid, max_torque=max_tq)

            after_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
            self.telemetry[idx] = after_tel
            self._hw_miss_count[idx] = 0 if after_tel["online"] else self._hw_miss_count[idx]
            after_ticks = int(after_tel["pos_ticks"])
            if after_tel["online"]:
                self.angles[idx] = float(after_tel["deg"])
                self.goal_angles[idx] = float(after_tel["deg"])
                self.cmd_angles[idx] = float(after_tel["deg"])
            self._sync_cart_from_angles(clamp_joints(self.angles, self.cfg))
            self._reset_stall_watch(idx)
            self._connect_alerts = [
                a for a in self._connect_alerts
                if not (f"ID {sid} " in a and "超出安全限位" in a)
            ]
            self._rebuild_hw_alerts()

            ok = bool(cal_ok and after_tel["online"] and abs(after_ticks - 2048) <= 12 and ready_res.get("ok", True))
            self.status_msg = (
                f"ID {sid} 已设为新 0° (#{before_ticks} → #{after_ticks})"
                if ok
                else f"ID {sid} 标定零位异常 (#{before_ticks} → #{after_ticks})"
            )
            return {
                "ok": ok,
                "id": sid,
                "before_ticks": before_ticks,
                "after_ticks": after_ticks,
                "deg": after_tel["deg"],
                "diag": ready_res.get("diag"),
                "message": self.status_msg,
            }

    def test_jog_servo(self, sid: int, delta_deg: float = 5.0) -> Dict[str, Any]:
        if not (1 <= int(sid) <= 7):
            return {"ok": False, "message": f"舵机 ID 必须在 1~7 之间 (收到 {sid})"}
        if self.mode != "hardware" or not self.bus.is_open:
            return {"ok": False, "message": "当前为虚拟仿真模式，请先连接真机串口"}
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            idx = int(sid) - 1
            scfg = self.cfg["servos"][idx]
            sign = int(scfg.get("sign", 1))
            off_deg = float(scfg.get("offset_deg", 0.0))
            lo = float(scfg.get("min_deg", JOINT_LIMITS[idx][0]))
            hi = float(scfg.get("max_deg", JOINT_LIMITS[idx][1]))
            max_tq = int(self.cfg.get("max_torque", 800))

            ready_res = self.bus.ensure_position_mode_ready(sid, max_torque=max_tq, enable_torque=True)
            if not ready_res.get("diag", {}).get("online"):
                self.status_msg = f"ID {sid} 舵机离线，无法测转"
                return {"ok": False, "moved": False, "id": sid, "message": self.status_msg}

            before_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
            before_ticks = int(before_tel["pos_ticks"])
            before_deg = float(before_tel["deg"])

            mag = max(1.0, min(10.0, abs(float(delta_deg))))
            step_deg = mag if float(delta_deg) >= 0.0 else -mag
            cand_deg = before_deg + step_deg
            cand_ticks = deg_to_ticks(cand_deg, sign=sign, offset_deg=off_deg)
            # Pick a direction that actually has tick/limit headroom
            if abs(cand_ticks - before_ticks) < 12 or cand_ticks >= 4094 or cand_ticks <= 1 or (
                lo <= before_deg <= hi and not (lo <= cand_deg <= hi)
            ):
                step_deg = -step_deg
                cand_deg = before_deg + step_deg
                cand_ticks = deg_to_ticks(cand_deg, sign=sign, offset_deg=off_deg)
                if lo <= before_deg <= hi:
                    cand_deg = max(lo, min(hi, cand_deg))
                    cand_ticks = deg_to_ticks(cand_deg, sign=sign, offset_deg=off_deg)

            # Safe low speed <= 0.40 rad/s (260 ticks/s)
            self.bus.move_servo(sid, cand_ticks, speed=260, accel=20)
            peak_ticks = before_ticks
            for _ in range(12):
                self.bus._sleep(0.05)
                cur = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                if cur["online"]:
                    pt = int(cur["pos_ticks"])
                    if abs(pt - before_ticks) > abs(peak_ticks - before_ticks):
                        peak_ticks = pt
                    if abs(pt - cand_ticks) <= 4:
                        break

            # Smoothly return to starting position
            self.bus.move_servo(sid, before_ticks, speed=260, accel=20)
            for _ in range(12):
                self.bus._sleep(0.05)
                cur = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                if cur["online"] and abs(int(cur["pos_ticks"]) - before_ticks) <= 4:
                    break

            after_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
            diag_after = self.bus.read_servo_diagnostics(sid)
            self.telemetry[idx] = after_tel
            if after_tel["online"]:
                self._hw_miss_count[idx] = 0
                self.angles[idx] = float(after_tel["deg"])
                self.goal_angles[idx] = float(after_tel["deg"])
                self.cmd_angles[idx] = float(after_tel["deg"])
            self._reset_stall_watch(idx)

            delta_ticks = peak_ticks - before_ticks
            moved = abs(delta_ticks) >= 6
            self.status_msg = (
                f"ID {sid} 测转通过 (峰值变化 {delta_ticks:+d} ticks)"
                if moved
                else f"ID {sid} 测转未动 (变化仅 {delta_ticks:+d} ticks，请看诊断详情)"
            )
            return {
                "ok": moved,
                "moved": moved,
                "id": sid,
                "before_ticks": before_ticks,
                "peak_ticks": peak_ticks,
                "after_ticks": int(after_tel["pos_ticks"]),
                "delta_ticks": delta_ticks,
                "diag": diag_after,
                "message": self.status_msg,
            }

    def direction_check_servo(self, sid: int) -> Dict[str, Any]:
        """Slowly nudge one online servo by +6° (or -6° if near +hi) and return smoothly for physical direction verification."""
        if not (1 <= int(sid) <= 7):
            return {"ok": False, "message": f"舵机 ID 必须在 1~7 之间 (收到 {sid})"}
        if self.mode != "hardware" or not self.bus.is_open:
            return {"ok": False, "message": "当前为虚拟仿真模式，请先连接真机串口"}
        expected_map = {
            1: "底座逆时针向左边（+Y）旋转",
            2: "大臂向正前方（+X）俯下",
            3: "肘部小臂向前下方弯折",
            4: "小臂逆时针旋转（从上往下看）",
            5: "手腕向前下方点头",
            6: "末端夹爪/笔头逆时针旋转",
            7: "夹爪略微闭合收缩",
        }
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            idx = int(sid) - 1
            scfg = self.cfg["servos"][idx]
            sign = int(scfg.get("sign", 1))
            off_deg = float(scfg.get("offset_deg", 0.0))
            lo = float(scfg.get("min_deg", JOINT_LIMITS[idx][0]))
            hi = float(scfg.get("max_deg", JOINT_LIMITS[idx][1]))
            max_tq = int(self.cfg.get("max_torque", 800))

            ready_res = self.bus.ensure_position_mode_ready(sid, max_torque=max_tq, enable_torque=True)
            if not ready_res.get("diag", {}).get("online"):
                self.status_msg = f"ID {sid} 舵机离线，无法做方向自检"
                return {"ok": False, "id": sid, "message": self.status_msg}

            before_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
            before_ticks = int(before_tel["pos_ticks"])
            before_deg = float(before_tel["deg"])

            step = 6.0 if (before_deg + 6.0 <= hi) else -6.0
            if step < 0 and before_deg + step < lo:
                step = max(2.0, hi - before_deg)
            cand_deg = before_deg + step
            cand_ticks = deg_to_ticks(cand_deg, sign=sign, offset_deg=off_deg)

            # Slow safe speed ~0.27 rad/s (180 ticks/s)
            self.bus.move_servo(sid, cand_ticks, speed=180, accel=18)
            peak_ticks = before_ticks
            for _ in range(11):
                self.bus._sleep(0.05)
                cur = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                if cur["online"]:
                    pt = int(cur["pos_ticks"])
                    if abs(pt - before_ticks) > abs(peak_ticks - before_ticks):
                        peak_ticks = pt
                    if abs(pt - cand_ticks) <= 4:
                        break
            self.bus._sleep(0.15)
            self.bus.move_servo(sid, before_ticks, speed=180, accel=18)
            for _ in range(11):
                self.bus._sleep(0.05)
                cur = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                if cur["online"] and abs(int(cur["pos_ticks"]) - before_ticks) <= 4:
                    break

            after_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
            self.telemetry[idx] = after_tel
            if after_tel["online"]:
                self.angles[idx] = float(after_tel["deg"])
                self.goal_angles[idx] = float(after_tel["deg"])
                self.cmd_angles[idx] = float(after_tel["deg"])
            self._reset_stall_watch(idx)

            exp_txt = expected_map.get(sid, "正向微动")
            if step < 0:
                exp_txt = f"已接近正限位，本次测反向 ({step:+.0f}°)：应与上述正向动作相反"
            delta_ticks = peak_ticks - before_ticks
            moved = abs(delta_ticks) >= 6
            self.status_msg = (
                f"ID {sid} 方向自检 ({step:+.0f}°)：正常应表现为「{exp_txt}」；如真实方向相反请点【反转方向】"
                if moved
                else f"ID {sid} 自检未动 (Δticks={delta_ticks:+d})，请先检查供电或【一键修复】"
            )
            return {
                "ok": moved,
                "moved": moved,
                "id": sid,
                "step_deg": step,
                "expected_motion": exp_txt,
                "delta_ticks": delta_ticks,
                "message": self.status_msg,
            }

    def flip_servo_sign(self, sid: int) -> Dict[str, Any]:
        """Atomically invert a servo's rotation direction (sign) and recompute offset_deg for ZERO position jump."""
        if not (1 <= int(sid) <= 7):
            return {"ok": False, "message": f"舵机 ID 必须在 1~7 之间 (收到 {sid})"}
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            idx = int(sid) - 1
            scfg = self.cfg["servos"][idx]
            old_sign = int(scfg.get("sign", 1))
            old_off = float(scfg.get("offset_deg", 0.0))

            if self.mode == "hardware" and self.bus.is_open and self.telemetry[idx].get("online"):
                tel = self.bus.read_telemetry(sid, sign=old_sign, offset_deg=old_off)
                if tel["online"]:
                    pos_ticks = int(tel["pos_ticks"])
                    cur_deg = float(tel["deg"])
                else:
                    cur_deg = float(self.angles[idx])
                    pos_ticks = deg_to_ticks(cur_deg, sign=old_sign, offset_deg=old_off)
            else:
                cur_deg = float(self.angles[idx])
                pos_ticks = deg_to_ticks(cur_deg, sign=old_sign, offset_deg=old_off)

            new_sign = -old_sign
            new_off = round(((float(pos_ticks) - 2048.0) * 360.0 / 4096.0) * new_sign - cur_deg, 2)
            scfg["sign"] = new_sign
            scfg["offset_deg"] = new_off
            save_servo_config(self.cfg)
            self._cfg_ver += 1

            if self.mode == "hardware" and self.telemetry[idx].get("online"):
                new_deg = round(ticks_to_deg(pos_ticks, sign=new_sign, offset_deg=new_off), 2)
                self.telemetry[idx]["pos_ticks"] = pos_ticks
                self.telemetry[idx]["deg"] = new_deg
                self.angles[idx] = new_deg
                self.goal_angles[idx] = new_deg
                self.cmd_angles[idx] = new_deg
                self._sync_cart_from_angles(clamp_joints(self.angles, self.cfg))

            self.status_msg = f"ID {sid} 方向已无跳变反转（sign={new_sign:+d}, offset={new_off:+.2f}°）"
            return {
                "ok": True,
                "id": sid,
                "sign": new_sign,
                "offset_deg": new_off,
                "pos_ticks": pos_ticks,
                "message": self.status_msg,
                "config": self.cfg,
            }

    def begin_straighten_reset(self) -> Dict[str, Any]:
        """Step 1 of 2-step reset: safely relax all servo torque so user can straighten arm by hand."""
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            self._reset_stall_watch()
            self._thermal_alerts.clear()
            self.reset_wizard_active = True

            if self.mode == "hardware" and self.bus.is_open:
                self.bus.emergency_stop_all()
                self.torque_enabled = False
            else:
                self.torque_enabled = False
                self.sim.set_torque(False)

            self._rebuild_hw_alerts()
            self.status_msg = "已全机松劲：请用手把机械臂完全掰直，扶稳后点【掰直了，设为默认 0° 并上力】"
            return {
                "ok": True,
                "active": True,
                "torque_enabled": False,
                "message": self.status_msg,
            }

    def cancel_straighten_reset(self) -> Dict[str, Any]:
        """Abort straighten reset and soft-hold the arm's current pose without altering saved zero offsets."""
        with self._hw_lock:
            self.reset_wizard_active = False
        res = self.set_torque(True)
        if res.get("ok"):
            self.status_msg = "已取消重设并原地恢复上力"
        return {
            "ok": bool(res.get("ok")),
            "active": False,
            "torque_enabled": self.torque_enabled,
            "message": self.status_msg,
        }

    def confirm_straighten_reset(self, burn_eeprom: bool = False) -> Dict[str, Any]:
        """
        Step 2 of 2-step reset: repair registers on all online servos, set current straight ticks
        as the persistent 0.0 deg reference, align goal/cmd angles to zero, and re-enable torque without jump.
        """
        with self._hw_lock:
            self.clear_vel_jog()
            self.stop_trajectory()
            self._reset_stall_watch()
            self._thermal_alerts.clear()

            if self.mode != "hardware":
                self.sim.angles = [0.0] * 7
                self.sim.goal_angles = [0.0] * 7
                self.sim.set_torque(True)
                self.torque_enabled = True
                self.angles = [0.0] * 7
                self.goal_angles = [0.0] * 7
                self.cmd_angles = [0.0] * 7
                self.reset_wizard_active = False
                self._refresh_dynamic_chain_info()
                self._sync_cart_from_angles(self.angles)
                self.status_msg = "仿真臂已重设为笔直 0° 并上力"
                return {"ok": True, "mode": "sim", "message": self.status_msg}

            if not self.bus.is_open:
                self.reset_wizard_active = False
                self.status_msg = "真机串口未打开，请先连接串口"
                return {"ok": False, "message": self.status_msg}

            max_tq = int(self.cfg.get("max_torque", 800))
            accel = int(self.cfg.get("default_accel", 25))
            online_ids: List[int] = []
            repaired_notes: List[str] = []
            failed_notes: List[str] = []
            hold_targets: List[Tuple[int, int, int, int]] = []

            for i, scfg in enumerate(self.cfg["servos"]):
                sid = int(scfg["id"])
                if not self.bus.ping(sid, timeout=0.025):
                    self.telemetry[i] = {
                        "id": sid, "online": False, "pos_ticks": 2048, "deg": 0.0,
                        "load_pct": 0.0, "voltage_v": 0.0, "temp_c": 0, "current_ma": 0,
                    }
                    self.angles[i] = 0.0
                    self.goal_angles[i] = 0.0
                    self.cmd_angles[i] = 0.0
                    continue

                online_ids.append(sid)
                self._hw_miss_count[i] = 0
                eep = self.bus.ensure_eeprom_ready(sid, max_torque=max_tq)
                for item in eep.get("repaired", []):
                    repaired_notes.append(f"ID {sid}: {item}")

                sign = int(scfg.get("sign", 1))
                if burn_eeprom:
                    cal_ok = self.bus.calibrate_middle(sid)
                    if cal_ok:
                        scfg["offset_deg"] = 0.0
                    tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=float(scfg.get("offset_deg", 0.0)))
                else:
                    raw_tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=0.0)
                    if raw_tel["online"]:
                        raw_ticks = int(raw_tel["pos_ticks"])
                        new_off = round(((raw_ticks - 2048.0) * 360.0 / 4096.0) * sign, 2)
                        scfg["offset_deg"] = new_off
                        tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=new_off)
                    else:
                        tel = raw_tel

                self.telemetry[i] = tel
                if tel["online"]:
                    deg = float(tel["deg"])
                    self.angles[i] = deg
                    self.goal_angles[i] = deg
                    self.cmd_angles[i] = deg
                    hold_targets.append((sid, int(tel["pos_ticks"]), 350, accel))

            if not online_ids:
                self.status_msg = "未检测到任何在线舵机，请检查 12V 电源与总线排线"
                return {"ok": False, "online_ids": [], "message": self.status_msg}

            save_servo_config(self.cfg)
            self._cfg_ver += 1

            prep_repaired, prep_failed = self._prepare_and_enable_online_servos(online_ids, hold_targets)
            repaired_notes.extend(prep_repaired)
            failed_notes.extend(prep_failed)

            self.torque_enabled = (len(failed_notes) < len(online_ids))
            self.reset_wizard_active = False

            missing = [int(s["id"]) for s in self.cfg["servos"] if int(s["id"]) not in online_ids]
            self._connect_alerts = []
            if missing:
                self._connect_alerts.append(f"未检测到舵机 ID: {missing}")
            self._connect_alerts.extend(failed_notes)
            self._rebuild_hw_alerts()
            self._refresh_dynamic_chain_info()
            self._sync_cart_from_angles(clamp_joints(self.angles, self.cfg))

            rep_tag = f"（已自动修复 {len(repaired_notes)} 项）" if repaired_notes else ""
            if failed_notes:
                self.status_msg = f"部分重设完成，但存在异常：{'；'.join(failed_notes)}"
            else:
                mode_tag = "已写硬件 2048 并" if burn_eeprom else "已设为默认 0° 并"
                self.status_msg = f"扳直重设完成：J{', J'.join(str(x) for x in online_ids)} {mode_tag}原地稳固上力{rep_tag}"
            return {
                "ok": len(failed_notes) == 0,
                "online_ids": online_ids,
                "repaired": repaired_notes,
                "failed": failed_notes,
                "torque_enabled": self.torque_enabled,
                "config": self.cfg,
                "message": self.status_msg,
            }

    def move_ik(self, req: IKReq) -> Dict[str, Any]:
        self.clear_vel_jog()
        tool = req.tool or self.tool
        res = solve_ik(
            req.x, req.y, req.z,
            pitch_deg=req.pitch_deg,
            roll_deg=req.roll_deg,
            j4_deg=req.j4_deg,
            tool=tool,
            pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
            current_angles=self.goal_angles,
        )
        if not res["ok"]:
            self.status_msg = f"逆解不可达: {res['reason']}"
            return res
        if req.move:
            if req.tool and req.tool != self.tool:
                self.tool = req.tool
            self.set_joints(res["angles_deg"], speed=req.speed, sync_cart=False)
            self.cart_target = [req.x, req.y, req.z]
            self.cart_pitch = req.pitch_deg
            self.cart_roll = req.roll_deg
            self.status_msg = f"IK 到位 ({req.x:.1f}, {req.y:.1f}, {req.z:.1f}) mm"
        return res

    def apply_preset(self, name: str) -> Dict[str, Any]:
        if name not in PRESETS:
            return {"ok": False, "message": f"未知预设: {name}"}
        self.clear_vel_jog()
        self.stop_trajectory()
        p = PRESETS[name]
        self.tool = p["tool"]
        if not self.torque_enabled and self.mode == "hardware":
            return {"ok": False, "message": "真机卸力中，请先点击【上力】"}
        self.set_joints(list(p["angles"]), speed=520, sync_cart=True)
        self.status_msg = f"执行预设姿态: {p['label']}"
        return {"ok": True, "preset": name, "angles": p["angles"], "tool": self.tool}

    def apply_gamepad_delta(self, msg: Dict[str, Any]) -> None:
        if not self.torque_enabled or self.traj_active:
            return
        dx = float(msg.get("dx", 0.0))
        dy = float(msg.get("dy", 0.0))
        dz = float(msg.get("dz", 0.0))
        d_roll = float(msg.get("d_roll", 0.0))
        d_pitch = float(msg.get("d_pitch", 0.0))
        d_grip = msg.get("d_grip", None)
        grip_pct = msg.get("grip_pct", None)
        jog_speed = max(120, min(1400, int(msg.get("speed", 900))))

        if d_grip is not None and self.tool == "gripper":
            base_deg = self.goal_angles[6]
            if float(d_grip) > 0.0 and self.mode == "sim" and self._last_jaw_stop_deg is not None:
                base_deg = min(base_deg, self.angles[6])
            cur_pct = j7_to_gripper_pct(base_deg)
            self.goal_angles[6] = gripper_pct_to_j7(max(0.0, min(100.0, cur_pct + float(d_grip))))
            if self.mode == "sim":
                self.sim.set_targets(self.goal_angles, jog_speed)
        elif grip_pct is not None and self.tool == "gripper":
            self.goal_angles[6] = gripper_pct_to_j7(float(grip_pct))
            if self.mode == "sim":
                self.sim.set_targets(self.goal_angles, jog_speed)

        if abs(dx) > 1e-4 or abs(dy) > 1e-4 or abs(dz) > 1e-4 or abs(d_roll) > 1e-4 or abs(d_pitch) > 1e-4:
            pen_pro = float(self.cfg.get("pen_protrusion_mm", 28.0))
            paper_z = float(self.cfg.get("paper_z_mm", 2.0))
            phys_active = (self.mode == "sim") and self.physics.enabled
            min_cart_z = (-2.5 if (phys_active and self.tool == "gripper") else max(0.0, paper_z))

            cx, cy, cz = self.cart_target
            if phys_active:
                desk_c = self.physics.last_desk_contact
                touching_desk = bool(desk_c.get("active", False)) or (self.tool == "gripper" and cz <= min_cart_z + 0.6)
                if dz < -1e-4 and touching_desk:
                    self._cart_desk_push_mm = min(20.0, self._cart_desk_push_mm + abs(dz))
                    fn = float(desk_c.get("normal_force_n", 0.0))
                    if fn < 1.0:
                        fn = min(40.0, self._cart_desk_push_mm * 2.6)
                    drag_scale = max(0.32, 1.0 - 0.030 * fn)
                    dx *= drag_scale
                    dy *= drag_scale
                    self.limit_rumble_flag = True
                    self.rumble_strength = max(self.rumble_strength, min(1.0, 0.20 + fn / 28.0))
                elif dz > 1e-4:
                    self._cart_desk_push_mm = max(0.0, self._cart_desk_push_mm - dz * 1.8)
                elif bool(desk_c.get("active", False)):
                    fn = float(desk_c.get("normal_force_n", 0.0))
                    drag_scale = max(0.35, 1.0 - 0.025 * fn)
                    dx *= drag_scale
                    dy *= drag_scale
            else:
                self._cart_desk_push_mm = 0.0

            online_mask = self._active_online_mask()
            joint_limits = [(float(s["min_deg"]), float(s["max_deg"])) for s in self.cfg.get("servos", [])[:7]]
            facing_deg = float(self.cfg.get("control_facing_deg", 0.0))
            max_step_deg = max(4.5, min(9.0, float(jog_speed) * 0.008))

            res = solve_dynamic_velocity_step(
                current_angles=self.goal_angles,
                dx=dx, dy=dy, dz=dz,
                d_pitch=d_pitch, d_roll=d_roll,
                online_mask=online_mask,
                tool=self.tool,
                pen_protrusion_mm=pen_pro,
                joint_limits=joint_limits if len(joint_limits) == 7 else None,
                min_z_mm=min_cart_z,
                max_step_deg=max_step_deg,
                facing_deg=facing_deg,
            )

            if res["ok"]:
                nxt = list(res["angles_deg"])
                nxt[6] = self.goal_angles[6]
                self.set_joints(nxt, speed=jog_speed, sync_cart=False)
                self.cart_target = list(res["tip_xyz"])
                fk_upd = forward_kinematics(nxt, tool=self.tool, pen_protrusion_mm=pen_pro)
                self.cart_pitch = float(nxt[1] + nxt[2] + nxt[4]) if abs(nxt[3]) < 1.0 else float(fk_upd["pitch_deg"])
                self.cart_roll = float(nxt[5])
                self._refresh_dynamic_chain_info(
                    driven=res.get("driven_joints", []),
                    mode=res.get("singularity_mode", "dls"),
                    note=res.get("note", ""),
                )
            else:
                # Axis-by-axis workspace boundary sliding fallback
                moved = False
                cur_q = list(self.goal_angles)
                last_res = res
                for sdx, sdy, sdz, sdp, sdr in (
                    (dx, 0.0, 0.0, 0.0, 0.0),
                    (0.0, dy, 0.0, 0.0, 0.0),
                    (0.0, 0.0, dz, 0.0, 0.0),
                    (0.0, 0.0, 0.0, d_pitch, 0.0),
                    (0.0, 0.0, 0.0, 0.0, d_roll),
                ):
                    if abs(sdx) + abs(sdy) + abs(sdz) + abs(sdp) + abs(sdr) <= 1e-4:
                        continue
                    sub = solve_dynamic_velocity_step(
                        current_angles=cur_q,
                        dx=sdx, dy=sdy, dz=sdz,
                        d_pitch=sdp, d_roll=sdr,
                        online_mask=online_mask,
                        tool=self.tool,
                        pen_protrusion_mm=pen_pro,
                        joint_limits=joint_limits if len(joint_limits) == 7 else None,
                        min_z_mm=min_cart_z,
                        max_step_deg=max_step_deg,
                        facing_deg=facing_deg,
                    )
                    if sub["ok"]:
                        cur_q = list(sub["angles_deg"])
                        cur_q[6] = self.goal_angles[6]
                        last_res = sub
                        moved = True
                if moved:
                    self.set_joints(cur_q, speed=jog_speed, sync_cart=False)
                    self.cart_target = list(last_res["tip_xyz"])
                    fk_upd = forward_kinematics(cur_q, tool=self.tool, pen_protrusion_mm=pen_pro)
                    self.cart_pitch = float(cur_q[1] + cur_q[2] + cur_q[4]) if abs(cur_q[3]) < 1.0 else float(fk_upd["pitch_deg"])
                    self.cart_roll = float(cur_q[5])
                    self._refresh_dynamic_chain_info(
                        driven=last_res.get("driven_joints", []),
                        mode=last_res.get("singularity_mode", "dls"),
                        note=last_res.get("note", ""),
                    )
                else:
                    self.limit_rumble_flag = True
                    self._refresh_dynamic_chain_info(
                        driven=[],
                        mode=res.get("singularity_mode", "blocked"),
                        note=res.get("note", res.get("reason", "")),
                    )

    def stop_trajectory(self) -> None:
        self.clear_vel_jog()
        self.traj_active = False
        self.traj_queue = []
        self.traj_idx = 0
        self.traj_total = 0
        self.traj_loop = False
        self.traj_kind = "idle"

    def teach_record(self, req: TeachRecordReq) -> Dict[str, Any]:
        item = {
            "label": req.label or f"点位 #{len(self.recordings) + 1}",
            "angles": [round(float(a), 2) for a in self.angles],
            "tool": self.tool,
            "dwell_s": round(max(0.05, float(req.dwell_s)), 2),
            "speed": max(120, min(1600, int(req.speed))),
        }
        self.recordings.append(item)
        self._save_recordings()
        self._rec_ver += 1
        self.status_msg = f"已记录示教点: {item['label']}"
        return {"ok": True, "recordings": self.recordings}

    def teach_delete(self, idx: int) -> Dict[str, Any]:
        if 0 <= idx < len(self.recordings):
            self.recordings.pop(idx)
            self._save_recordings()
            self._rec_ver += 1
        return {"ok": True, "recordings": self.recordings}

    def teach_clear(self) -> Dict[str, Any]:
        self.recordings = []
        self._save_recordings()
        self._rec_ver += 1
        return {"ok": True, "recordings": self.recordings}

    def teach_play(self, loop: bool = False) -> Dict[str, Any]:
        if not self.recordings:
            return {"ok": False, "message": "还没有录制任何示教点位"}
        if not self.torque_enabled:
            return {"ok": False, "message": "请先点击【上力】再回放轨迹"}
        self.clear_vel_jog()
        self.traj_queue = [
            {
                "angles": list(r["angles"]),
                "speed": int(r.get("speed", 500)),
                "dwell_s": float(r.get("dwell_s", 0.35)),
            }
            for r in self.recordings
        ]
        self.traj_idx = 0
        self.traj_total = len(self.traj_queue)
        self.traj_loop = bool(loop)
        self.traj_kind = "teach"
        self.traj_active = True
        self.traj_dwell_until = 0.0
        self._dispatch_traj_step()
        self.status_msg = f"正在回放示教轨迹 (共 {self.traj_total} 点)"
        return {"ok": True}

    def plotter_plan(self, req: PlotterReq) -> Dict[str, Any]:
        paper_z = float(req.paper_z if req.paper_z is not None else self.cfg.get("paper_z_mm", 2.0))
        lift_mm = float(req.lift_mm if req.lift_mm is not None else self.cfg.get("pen_lift_mm", 14.0))
        plan = generate_writing_plan(
            mode=req.mode,
            content=req.content,
            origin_x=req.origin_x,
            origin_y=req.origin_y,
            paper_z=paper_z,
            lift_mm=lift_mm,
            char_height=req.char_height,
            shape_radius=req.shape_radius,
            pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
        )
        self.plotter_preview_strokes = plan["strokes_2d"]
        self._preview_ver += 1
        return plan

    def plotter_run(self, req: PlotterReq) -> Dict[str, Any]:
        if not self.torque_enabled:
            return {"ok": False, "message": "请先点击【上力】再执行书写"}
        self.clear_vel_jog()
        plan = self.plotter_plan(req)
        if not plan["trajectory"]:
            return {"ok": False, "message": "路径不可达或为空"}
        self.tool = "pen"
        self._ink_pen_down = False
        self.traj_queue = plan["trajectory"]
        self.traj_idx = 0
        self.traj_total = len(self.traj_queue)
        self.traj_loop = False
        self.traj_kind = "plotter"
        self.traj_active = True
        self.traj_dwell_until = 0.0
        self._dispatch_traj_step()
        self.status_msg = f"开始自动书写：{req.content} ({self.traj_total} 步)"
        return {"ok": True, "plan": {k: v for k, v in plan.items() if k != "trajectory"}}

    def _dispatch_traj_step(self) -> None:
        if self.traj_idx >= len(self.traj_queue):
            return
        step = self.traj_queue[self.traj_idx]
        self.set_joints(step["angles"], speed=int(step.get("speed", 450)), sync_cart=True)

    def _process_ps5_native(self, dt: float) -> None:
        ev = self.ps5.consume_step(dt)
        if not ev.get("connected"):
            self._ps5_cam_orbit = [0.0, 0.0, 0.0]
            self._ps5_r2_resist = 0.0
            return

        edges = ev.get("edges", set())
        if "circle" in edges:
            self.emergency_stop()
            self.ps5.trigger_rumble_pulse(0.18, 1.0, 0.95)
            self.status_msg = "🛑 PS5 急停卸力"
            self._ps5_lightbar_rgb = (255, 25, 25)
            self.ps5.set_feedback(rgb=self._ps5_lightbar_rgb, rumble_weak=0.0, rumble_strong=0.0, r2_resistance=0.0)
            self._ps5_cam_orbit = [0.0, 0.0, 0.0]
            return

        if self.reset_wizard_active:
            self._ps5_lightbar_rgb = (255, 25, 25)
            self.ps5.set_feedback(rgb=self._ps5_lightbar_rgb, rumble_weak=0.0, rumble_strong=0.0, r2_resistance=0.0)
            self._ps5_cam_orbit = [0.0, 0.0, 0.0]
            return

        if "cross" in edges:
            self.teach_record(TeachRecordReq())
            self.ps5.trigger_rumble_pulse(0.06, 0.40, 0.20)
        if "square" in edges:
            cur_p = float(self.cart_pitch)
            next_p = 135.0 if abs(cur_p - 180.0) < 18.0 else (90.0 if abs(cur_p - 135.0) < 18.0 else 180.0)
            self.set_orientation(next_p, self.cart_roll)
            self.ps5.trigger_rumble_pulse(0.05, 0.32, 0.16)
        if "triangle" in edges:
            self.apply_preset("ready")
            self.ps5.trigger_rumble_pulse(0.06, 0.35, 0.18)
        if "dpad_left" in edges and self.ps5_speed_idx > 0:
            self.ps5_speed_idx -= 1
            self.ps5.trigger_rumble_pulse(0.045, 0.26, 0.12)
        if "dpad_right" in edges and self.ps5_speed_idx < 2:
            self.ps5_speed_idx += 1
            self.ps5.trigger_rumble_pulse(0.045, 0.36, 0.20)
        # Options: SAFE torque re-enable only (never drops torque while elevated)
        if "options" in edges and not self.torque_enabled:
            self.set_torque(True)
            self.ps5.trigger_rumble_pulse(0.08, 0.45, 0.35)
            self.status_msg = "⚡ PS5 已恢复上力保持"
        if "create" in edges:
            self.cfg["follow_cam_dir"] = not bool(self.cfg.get("follow_cam_dir", False))
            self._cfg_ver += 1
            save_servo_config(self.cfg)
            self.ps5.trigger_rumble_pulse(0.045, 0.30, 0.15)

        fine_held = bool(ev.get("fine_held", False))
        cam_held = bool(ev.get("cam_held", False))
        if cam_held:
            self._ps5_cam_orbit = [round(float(ev["rx"]), 3), round(float(ev["ry"]), 3), round(float(ev["ly"]), 3)]
        else:
            self._ps5_cam_orbit = [0.0, 0.0, 0.0]
            spd_tiers = (
                (28.0, 26.0, 32.0, 420),
                (62.0, 54.0, 64.0, 780),
                (112.0, 88.0, 95.0, 1150),
            )
            pos_v, rot_v, grip_v, srv_spd = spd_tiers[max(0, min(2, self.ps5_speed_idx))]
            scale = 0.30 if fine_held else 1.0
            cmd_srv = max(160, int(round(srv_spd * 0.45))) if fine_held else srv_spd
            prefs = ev.get("prefs", {})
            fwd_sign = -1.0 if prefs.get("inv_fwd") else 1.0
            z_sign = -1.0 if prefs.get("inv_z") else 1.0

            if prefs.get("layout") == "vertical":
                in_left = -float(ev["lx"]) * pos_v * scale * dt
                dz_val = (-float(ev["ly"]) * z_sign) * pos_v * scale * dt
                in_fwd = (-float(ev["ry"]) * fwd_sign) * pos_v * scale * dt
            else:
                in_fwd = (-float(ev["ly"]) * fwd_sign) * pos_v * scale * dt
                in_left = -float(ev["lx"]) * pos_v * scale * dt
                dz_val = (-float(ev["ry"]) * z_sign) * pos_v * scale * dt

            facing_rad = math.radians(float(self.cfg.get("control_facing_deg", 0.0)))
            cy, sy = math.cos(facing_rad), math.sin(facing_rad)
            dx = in_fwd * cy - in_left * sy
            dy = in_fwd * sy + in_left * cy
            d_roll = float(ev["rx"]) * rot_v * scale * dt
            d_pitch = ((1.0 if ev.get("dpad_up") else 0.0) - (1.0 if ev.get("dpad_down") else 0.0)) * rot_v * scale * dt
            l2 = float(ev.get("l2", 0.0))
            r2 = float(ev.get("r2", 0.0))
            d_grip = (l2 - r2) * grip_v * scale * dt if abs(l2 - r2) > 0.06 else 0.0

            if abs(dx) + abs(dy) + abs(dz_val) + abs(d_pitch) + abs(d_roll) + abs(d_grip) > 1e-3:
                self.apply_gamepad_delta({
                    "dx": dx,
                    "dy": dy,
                    "dz": dz_val,
                    "d_pitch": d_pitch,
                    "d_roll": d_roll,
                    "d_grip": d_grip if abs(d_grip) > 1e-4 else None,
                    "speed": cmd_srv,
                })

        if not self.torque_enabled:
            rgb = (255, 25, 25)
        elif cam_held:
            rgb = (90, 90, 255)
        elif fine_held:
            rgb = (255, 140, 0)
        elif self.mode == "hardware":
            rgb = (0, 210, 80)
        else:
            rgb = (0, 125, 255)
        self._ps5_lightbar_rgb = rgb

        j7_load = abs(float(self.telemetry[6].get("load_pct", 0.0))) if len(self.telemetry) >= 7 else 0.0
        r2_res = min(1.0, max(0.0, (j7_load - 18.0) / 68.0)) if self.torque_enabled else 0.0
        self._ps5_r2_resist = r2_res

        if self.limit_rumble_flag:
            strength = max(0.2, min(1.0, self.rumble_strength if self.rumble_strength > 0.0 else 0.5))
            wk = min(1.0, 0.22 + strength * 0.72)
            st = min(1.0, 0.12 + strength * 0.65)
        else:
            wk, st = 0.0, 0.0
        self.ps5.set_feedback(rgb=rgb, rumble_weak=wk, rumble_strong=st, r2_resistance=r2_res)

    def step_50hz(self, dt: float) -> None:
        now = time.monotonic()
        self._process_ps5_native(dt)

        # 0. Advance continuous velocity streaming jog
        vj = self.vel_jog
        if vj["mode"] != "none":
            if now > vj["expires_at"] or not self.torque_enabled or self.traj_active:
                self.clear_vel_jog()
            elif vj["mode"] == "cart":
                vg = vj["v_grip"]
                self.apply_gamepad_delta({
                    "dx": vj["vx"] * dt,
                    "dy": vj["vy"] * dt,
                    "dz": vj["vz"] * dt,
                    "d_pitch": vj["v_pitch"] * dt,
                    "d_roll": vj["v_roll"] * dt,
                    "d_grip": (vg * dt) if abs(vg) > 1e-4 else None,
                    "speed": vj["speed"],
                })
            elif vj["mode"] == "joint":
                idx = int(vj["joint_idx"])
                dps = float(vj["joint_dps"])
                if 0 <= idx < 7 and abs(dps) > 1e-3:
                    nxt_val = float(self.goal_angles[idx])
                    if idx == 6 and dps < 0.0 and self.mode == "sim" and self._last_jaw_stop_deg is not None:
                        nxt_val = min(nxt_val, self.angles[6])
                    nxt_val += dps * dt
                    spd = max(260, min(1400, int(abs(dps) * 5.5)))
                    self.set_single_joint(idx, nxt_val, speed=spd, sync_cart=True)

        # 1. Advance simulator + physics or sync hardware
        if self.mode == "sim":
            phys_on = self.physics.enabled
            payload_g = self.physics.held_mass_g() if phys_on else 0.0
            self.sim.step(
                dt,
                payload_g=payload_g,
                jaw_min_open_deg=self._last_jaw_stop_deg if phys_on else None,
                desk_load_boost=self._last_desk_load_boost if phys_on else None,
            )
            if phys_on:
                desk_res = self.physics.resolve_arm_desk_step(
                    dt,
                    self.sim.angles,
                    self.goal_angles,
                    tool=self.tool,
                    torque_enabled=self.torque_enabled,
                    pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
                    extra_push_mm=self._cart_desk_push_mm,
                )
                if desk_res["collided"]:
                    self.sim.angles = list(desk_res["resolved_angles"])
                    for ji in (1, 2, 4):
                        self.sim.velocities[ji] *= 0.25
                self._last_desk_load_boost = list(desk_res["joint_load_boost"])
                dc = desk_res["contact"]
                if dc["active"]:
                    if desk_res["impact"] or dc["normal_force_n"] >= 6.0:
                        self.limit_rumble_flag = True
                        self.rumble_strength = max(
                            self.rumble_strength,
                            min(1.0, 0.20 + float(dc["normal_force_n"]) / 28.0),
                        )
                    if self.vel_jog["mode"] != "cart" and self._cart_desk_push_mm > 0.0:
                        self._cart_desk_push_mm = max(0.0, self._cart_desk_push_mm - 4.0 * dt)
                else:
                    self._cart_desk_push_mm = 0.0
                self.angles = list(self.sim.angles)
                phys_res = self.physics.step(
                    dt,
                    self._current_fk(),
                    self.angles,
                    self.goal_angles,
                    self.tool,
                    self.torque_enabled,
                )
                self._last_jaw_stop_deg = phys_res["jaw_stop_deg"]
                self._last_grip_squeeze_pct = phys_res["grip_squeeze_pct"]
                payload_g = phys_res["held_mass_g"]
            else:
                self._last_jaw_stop_deg = None
                self._last_grip_squeeze_pct = 0.0
                self._last_desk_load_boost = [0.0] * 7
                self._cart_desk_push_mm = 0.0
                self.angles = list(self.sim.angles)
                payload_g = 0.0
            self.telemetry = self.sim.get_telemetry(
                self.cfg,
                payload_g=payload_g,
                grip_squeeze_pct=self._last_grip_squeeze_pct,
                desk_load_boost=self._last_desk_load_boost if phys_on else None,
            )
        else:
            self._last_jaw_stop_deg = None
            self._last_grip_squeeze_pct = 0.0
            self._last_desk_load_boost = [0.0] * 7
            self._cart_desk_push_mm = 0.0
            if self._hw_lock.acquire(blocking=False):
                try:
                    # Interpolate cmd_angles smoothly toward goal_angles
                    if self.torque_enabled:
                        safe_speed = bool(self.cfg.get("hw_safe_speed", True))
                        if safe_speed:
                            max_dps = max(15.0, min(45.0, float(self.cmd_speed) * 0.12))
                            hw_spd = min(int(self.cmd_speed), 450)
                        else:
                            max_dps = max(25.0, min(180.0, float(self.cmd_speed) * 0.28))
                            hw_spd = min(int(self.cmd_speed), 1400)
                        max_step = max_dps * dt
                        for i in range(7):
                            diff = self.goal_angles[i] - self.cmd_angles[i]
                            if abs(diff) <= max_step:
                                self.cmd_angles[i] = self.goal_angles[i]
                            else:
                                self.cmd_angles[i] += math.copysign(max_step, diff)

                        targets = []
                        accel = int(self.cfg.get("default_accel", 25))
                        for i, scfg in enumerate(self.cfg["servos"]):
                            if self.telemetry[i]["online"]:
                                ticks = deg_to_ticks(
                                    self.cmd_angles[i],
                                    sign=int(scfg.get("sign", 1)),
                                    offset_deg=float(scfg.get("offset_deg", 0.0)),
                                )
                                targets.append((int(scfg["id"]), ticks, hw_spd, accel))
                        try:
                            self.bus.sync_write_goals(targets)
                        except Exception as e:
                            self._thermal_alerts = [f"总线写入异常: {e}"]

                    # Online-first polling: only spend regular 50Hz reads on online servos;
                    # probe offline IDs lazily (~1/s) so missing servos never block UI responsiveness.
                    online_indices = [i for i in range(7) if self.telemetry[i].get("online")]
                    offline_indices = [i for i in range(7) if not self.telemetry[i].get("online")]
                    if online_indices:
                        poll_count = min(len(online_indices), 4 if not self.torque_enabled else 2)
                        for _ in range(poll_count):
                            i = online_indices[self._hw_poll_idx % len(online_indices)]
                            self._hw_poll_idx = (self._hw_poll_idx + 1) % len(online_indices)
                            scfg = self.cfg["servos"][i]
                            sid = int(scfg["id"])
                            sign = int(scfg.get("sign", 1))
                            off_deg = float(scfg.get("offset_deg", 0.0))
                            prev_tel = self.telemetry[i]
                            tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                            if not tel["online"]:
                                self._hw_miss_count[i] += 1
                                if self._hw_miss_count[i] < 3:
                                    continue
                                self.telemetry[i] = tel
                                self._refresh_missing_alert()
                                continue

                            self._hw_miss_count[i] = 0
                            if int(tel["temp_c"]) >= 65:
                                # Require two agreeing reads before acting on high temperature (filters single-read glitches)
                                tel2 = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                                if tel2["online"]:
                                    agreed = abs(int(tel2["temp_c"]) - int(tel["temp_c"])) <= 3
                                    tel = tel2
                                    tel["temp_confirmed"] = agreed
                                else:
                                    if prev_tel.get("online"):
                                        tel["temp_c"] = int(prev_tel.get("temp_c", 0))
                                    tel["temp_confirmed"] = False
                            else:
                                tel["temp_confirmed"] = True
                            self.telemetry[i] = tel
                            self.angles[i] = tel["deg"]

                    self._hw_offline_tick += 1
                    if offline_indices and self._hw_offline_tick >= 50:
                        self._hw_offline_tick = 0
                        idx = offline_indices[self._hw_offline_cursor % len(offline_indices)]
                        self._hw_offline_cursor += 1
                        scfg = self.cfg["servos"][idx]
                        sid = int(scfg["id"])
                        if self.bus.ping(sid, timeout=0.008):
                            tel = self.bus.read_telemetry(
                                sid,
                                sign=int(scfg.get("sign", 1)),
                                offset_deg=float(scfg.get("offset_deg", 0.0)),
                            )
                            if tel["online"]:
                                self._hw_miss_count[idx] = 0
                                self.telemetry[idx] = tel
                                self.angles[idx] = tel["deg"]
                                self.goal_angles[idx] = tel["deg"]
                                self.cmd_angles[idx] = tel["deg"]
                                if self.torque_enabled:
                                    self.bus.ensure_position_mode_ready(
                                        sid,
                                        max_torque=int(self.cfg.get("max_torque", 800)),
                                        enable_torque=True,
                                    )
                                self._refresh_missing_alert()

                    # Motion stall watchdog: diagnose & surface actionable cause if an online servo stops obeying
                    if self.torque_enabled:
                        for i in range(7):
                            tel = self.telemetry[i]
                            if not tel.get("online") or abs(self.goal_angles[i] - self.angles[i]) < 3.0:
                                self._reset_stall_watch(i)
                                continue
                            cur_ticks = int(tel.get("pos_ticks", 2048))
                            if self._stall_elapsed[i] == 0.0:
                                self._stall_start_ticks[i] = cur_ticks
                                self._stall_elapsed[i] = dt
                            elif abs(cur_ticks - self._stall_start_ticks[i]) >= 4:
                                self._stall_start_ticks[i] = cur_ticks
                                self._stall_elapsed[i] = dt
                                self._stall_diag_msg[i] = ""
                                self._stall_diag_done[i] = False
                            else:
                                self._stall_elapsed[i] += dt
                                if self._stall_elapsed[i] >= 1.5 and not self._stall_diag_done[i]:
                                    self._stall_diag_done[i] = True
                                    sid = int(self.cfg["servos"][i]["id"])
                                    diag = self.bus.read_servo_diagnostics(sid)
                                    if diag.get("issues"):
                                        self._stall_diag_msg[i] = (
                                            f"⚠️ ID {sid} 未按指令转动（{'；'.join(diag['issues'])}），请点【状态→一键修复】"
                                        )
                                    else:
                                        self._stall_diag_msg[i] = (
                                            f"⚠️ ID {sid} 收到目标 {self.goal_angles[i]:.1f}° 但停在 {self.angles[i]:.1f}°（寄存器正常，请检查 12V 供电或机械卡阻）"
                                        )
                    else:
                        self._reset_stall_watch()

                    # Thermal & brownout protection
                    t_alerts: List[str] = []
                    for t in self.telemetry:
                        if not t["online"]:
                            continue
                        if t["temp_c"] >= 72 and t.get("temp_confirmed", False):
                            if self.torque_enabled:
                                self.emergency_stop()
                            t_alerts.append(f"🛑 ID {t['id']} 温度 {t['temp_c']}°C 过高，已自动急停卸力！")
                            break
                        if t["temp_c"] >= 65 and t.get("temp_confirmed", False):
                            t_alerts.append(f"⚠️ ID {t['id']} 温度偏高 ({t['temp_c']}°C)，建议折叠休息")
                        if 0.0 < t["voltage_v"] < 10.5:
                            t_alerts.append(f"⚠️ 供电电压偏低 ({t['voltage_v']}V)，请检查 12V 电源")
                    if self.torque_enabled:
                        max_hw_load = max(
                            (abs(float(t.get("load_pct", 0.0))) for t in self.telemetry if t.get("online")),
                            default=0.0,
                        )
                        if max_hw_load >= 60.0:
                            self.limit_rumble_flag = True
                            self.rumble_strength = max(
                                self.rumble_strength,
                                min(1.0, 0.22 + (max_hw_load - 60.0) / 45.0),
                            )
                    self._thermal_alerts = t_alerts
                    self._rebuild_hw_alerts()
                finally:
                    self._hw_lock.release()

        # 2. Record permanent multi-stroke live ink when coaxial pen touches paper
        fk = self._current_fk()
        if self.tool == "pen":
            paper_z = float(self.cfg.get("paper_z_mm", 2.0))
            tx, ty, tz = fk["tip_xyz"]
            if self.traj_active and self.traj_kind == "plotter" and self.traj_idx < len(self.traj_queue):
                touching = bool(self.traj_queue[self.traj_idx].get("pen_down", False)) and (tz <= paper_z + 2.6)
            else:
                touching = tz <= paper_z + 2.2
            if touching and self._ink_point_count < 15000:
                if not self._ink_pen_down or not self.ink_strokes:
                    self.ink_strokes.append([[round(tx, 1), round(ty, 1), round(tz, 1)]])
                    self._ink_pen_down = True
                    self._ink_point_count += 1
                    self._ink_ver += 1
                else:
                    last_pt = self.ink_strokes[-1][-1]
                    if math.hypot(tx - last_pt[0], ty - last_pt[1]) >= 1.1:
                        self.ink_strokes[-1].append([round(tx, 1), round(ty, 1), round(tz, 1)])
                        self._ink_point_count += 1
                        self._ink_ver += 1
            elif tz > paper_z + 2.8 or (self.traj_active and self.traj_kind == "plotter" and not touching):
                self._ink_pen_down = False
        else:
            self._ink_pen_down = False

        # 3. Advance active trajectory
        if self.traj_active and self.traj_queue:
            cur_wp = self.traj_queue[self.traj_idx]
            err = max(abs(self.angles[i] - cur_wp["angles"][i]) for i in range(6))
            tol = 2.6 if self.mode == "hardware" else 1.2
            if err <= tol:
                if self.traj_dwell_until == 0.0:
                    self.traj_dwell_until = now + float(cur_wp.get("dwell_s", 0.05))
                if now >= self.traj_dwell_until:
                    self.traj_dwell_until = 0.0
                    self.traj_idx += 1
                    if self.traj_idx >= len(self.traj_queue):
                        if self.traj_loop:
                            self.traj_idx = 0
                            self._dispatch_traj_step()
                        else:
                            kind = self.traj_kind
                            self.stop_trajectory()
                            self.status_msg = "书写完成！" if kind == "plotter" else "示教回放完成！"
                    else:
                        self._dispatch_traj_step()

    def build_state_payload(self, full: bool = True, client_vers: Optional[Dict[str, int]] = None) -> Dict[str, Any]:
        if self.mode == "hardware":
            cur_ids = detect_active_chain(self._active_online_mask())["active_ids"]
            if cur_ids != self.dynamic_ctrl.get("active_ids"):
                self._refresh_dynamic_chain_info()
        fk_full = self._current_fk()
        fk = fk_full if full else {
            "tip_xyz": fk_full["tip_xyz"],
            "pitch_deg": fk_full["pitch_deg"],
            "joints_xyz": fk_full["joints_xyz"],
        }
        rumble = self.limit_rumble_flag
        rumble_strength = round(
            self.rumble_strength if self.rumble_strength > 0.0 else (0.55 if rumble else 0.0),
            3,
        )
        self.limit_rumble_flag = False
        self.rumble_strength = 0.0
        phys_active = (self.mode == "sim") and self.physics.enabled
        payload_g = self.physics.held_mass_g() if phys_active else 0.0
        payload: Dict[str, Any] = {
            "type": "state",
            "mode": self.mode,
            "port": self.port,
            "tool": self.tool,
            "torque_enabled": self.torque_enabled,
            "angles": [round(a, 2) for a in self.angles],
            "goal_angles": [round(a, 2) for a in self.goal_angles],
            "gripper_pct": round(j7_to_gripper_pct(self.angles[6]), 1),
            "fk": fk,
            "cart_target": [round(v, 2) for v in self.cart_target],
            "cart_pitch": round(self.cart_pitch, 2),
            "cart_roll": round(self.cart_roll, 2),
            "j2_torque_kgcm": estimate_j2_torque_kgcm(self.angles, payload_g=payload_g),
            "telemetry": self.telemetry,
            "dynamic_ctrl": self.dynamic_ctrl,
            "reset_wizard_active": self.reset_wizard_active,
            "alerts": self.alerts,
            "status_msg": self.status_msg,
            "limit_rumble": rumble,
            "rumble_strength": rumble_strength,
            "ps5_native": {
                **self.ps5.get_status_payload(),
                "speed_idx": self.ps5_speed_idx,
                "cam_orbit": list(self._ps5_cam_orbit),
                "lightbar_rgb": list(self._ps5_lightbar_rgb),
                "r2_resistance": round(self._ps5_r2_resist, 2),
            },
            "physics": self.physics.get_state_payload(active=phys_active),
            "traj": {
                "active": self.traj_active,
                "kind": self.traj_kind,
                "idx": self.traj_idx,
                "total": self.traj_total,
                "loop": self.traj_loop,
            },
        }
        if full or (client_vers is not None and client_vers.get("rec") != self._rec_ver):
            payload["recordings"] = self.recordings
        if full or (client_vers is not None and client_vers.get("preview") != self._preview_ver):
            payload["plotter_preview"] = self.plotter_preview_strokes
        if full or (client_vers is not None and client_vers.get("ink") != self._ink_ver):
            payload["ink_strokes"] = self.ink_strokes
        if full or (client_vers is not None and client_vers.get("cfg") != self._cfg_ver):
            payload["config"] = self.cfg
        return payload


ctrl = ArmController()


async def control_loop() -> None:
    last = time.monotonic()
    tick = 0
    while True:
        now = time.monotonic()
        dt = min(0.05, now - last)
        last = now
        ctrl.step_50hz(dt)
        tick += 1
        # Broadcast slim delta state to connected WebSocket clients at 25 Hz
        if tick % 2 == 0 and ctrl.ws_clients:
            cur_vers = {
                "cfg": ctrl._cfg_ver,
                "rec": ctrl._rec_ver,
                "preview": ctrl._preview_ver,
                "ink": ctrl._ink_ver,
            }
            core_dict = ctrl.build_state_payload(full=False, client_vers=cur_vers)
            core_json = json.dumps(core_dict, ensure_ascii=False)
            dead = []
            for ws in list(ctrl.ws_clients):
                try:
                    cv = ctrl.ws_client_vers.get(ws)
                    if cv == cur_vers:
                        await ws.send_text(core_json)
                    else:
                        d_dict = dict(core_dict)
                        if not cv or cv.get("rec") != cur_vers["rec"]:
                            d_dict["recordings"] = ctrl.recordings
                        if not cv or cv.get("preview") != cur_vers["preview"]:
                            d_dict["plotter_preview"] = ctrl.plotter_preview_strokes
                        if not cv or cv.get("ink") != cur_vers["ink"]:
                            d_dict["ink_strokes"] = ctrl.ink_strokes
                        if not cv or cv.get("cfg") != cur_vers["cfg"]:
                            d_dict["config"] = ctrl.cfg
                        await ws.send_text(json.dumps(d_dict, ensure_ascii=False))
                        ctrl.ws_client_vers[ws] = dict(cur_vers)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                ctrl.ws_clients.discard(ws)
                ctrl.ws_client_vers.pop(ws, None)
        await asyncio.sleep(0.02)


@asynccontextmanager
async def lifespan(app: FastAPI):
    ctrl.ps5.start()
    task = asyncio.create_task(control_loop())
    try:
        yield
    finally:
        task.cancel()
        ctrl.ps5.stop()
        ctrl.bus.close()


app = FastAPI(title="MK-VI V3.4 Console", lifespan=lifespan)


@app.get("/")
def index():
    return FileResponse(
        os.path.join(STATIC_DIR, "index.html"),
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
    )


@app.get("/api/state")
def api_state():
    return ctrl.build_state_payload()


@app.get("/api/ports")
def api_ports():
    return {"ports": list_serial_ports()}


@app.get("/api/config")
def api_get_config():
    return ctrl.cfg


@app.post("/api/config")
def api_save_config(new_cfg: Dict[str, Any]):
    with ctrl._hw_lock:
        ctrl.cfg.update(new_cfg)
        if "hw_safe_speed" in new_cfg:
            ctrl.cfg["hw_safe_speed"] = bool(new_cfg["hw_safe_speed"])
        if "follow_cam_dir" in new_cfg:
            ctrl.cfg["follow_cam_dir"] = bool(new_cfg["follow_cam_dir"])
        if "control_facing_deg" in new_cfg:
            ctrl.cfg["control_facing_deg"] = float(new_cfg["control_facing_deg"])
        if "wasd_layout" in new_cfg and new_cfg["wasd_layout"] in ("vertical", "planar"):
            ctrl.cfg["wasd_layout"] = str(new_cfg["wasd_layout"])
        save_servo_config(ctrl.cfg)
        if ctrl.mode == "hardware" and "servos" in new_cfg:
            for i, scfg in enumerate(ctrl.cfg.get("servos", [])[:7]):
                tel = ctrl.telemetry[i]
                if tel.get("online"):
                    deg = round(
                        ticks_to_deg(
                            int(tel["pos_ticks"]),
                            sign=int(scfg.get("sign", 1)),
                            offset_deg=float(scfg.get("offset_deg", 0.0)),
                        ),
                        2,
                    )
                    tel["deg"] = deg
                    ctrl.angles[i] = deg
                    ctrl.goal_angles[i] = deg
                    ctrl.cmd_angles[i] = deg
            ctrl._sync_cart_from_angles(clamp_joints(ctrl.angles, ctrl.cfg))
        ctrl._cfg_ver += 1
        return {"ok": True, "config": ctrl.cfg}


@app.post("/api/connect")
def api_connect(req: ConnectReq):
    return ctrl.connect(req.port)


@app.post("/api/torque")
def api_torque(req: TorqueReq):
    return ctrl.set_torque(req.enabled)


@app.post("/api/estop")
def api_estop():
    return ctrl.emergency_stop()


@app.post("/api/tool")
def api_tool(req: ToolReq):
    return ctrl.set_tool(req.tool)


@app.post("/api/joints")
def api_joints(req: JointsReq):
    if req.tool:
        ctrl.set_tool(req.tool)
    return ctrl.set_joints(req.angles, speed=req.speed)


@app.post("/api/joint")
def api_single_joint(req: SingleJointReq):
    return ctrl.set_single_joint(req.index, req.angle, speed=req.speed)


@app.get("/api/servo/diagnose")
def api_servo_diagnose(id: Optional[int] = None):
    return ctrl.diagnose_servos(sid=id)


@app.post("/api/servo/repair")
def api_servo_repair(req: ServoIdReq):
    return ctrl.repair_servos(sid=req.id)


@app.post("/api/servo/calibrate_middle")
def api_servo_calibrate_middle(req: ServoIdReq):
    if req.id is None:
        return {"ok": False, "message": "请指定要设为 0° 的舵机 ID (1~7)"}
    return ctrl.calibrate_middle_servo(int(req.id))


@app.post("/api/servo/test_jog")
def api_servo_test_jog(req: ServoTestJogReq):
    return ctrl.test_jog_servo(req.id, delta_deg=req.delta_deg)


@app.post("/api/servo/direction_check")
def api_servo_direction_check(req: ServoIdReq):
    if req.id is None:
        return {"ok": False, "message": "请指定要检测方向的舵机 ID (1~7)"}
    return ctrl.direction_check_servo(int(req.id))


@app.post("/api/servo/flip_sign")
def api_servo_flip_sign(req: ServoIdReq):
    if req.id is None:
        return {"ok": False, "message": "请指定要反转方向的舵机 ID (1~7)"}
    return ctrl.flip_servo_sign(int(req.id))


@app.post("/api/reset_pose/begin")
def api_reset_pose_begin():
    return ctrl.begin_straighten_reset()


@app.post("/api/reset_pose/confirm")
def api_reset_pose_confirm(req: ResetConfirmReq):
    return ctrl.confirm_straighten_reset(burn_eeprom=bool(req.burn_eeprom))


@app.post("/api/reset_pose/cancel")
def api_reset_pose_cancel():
    return ctrl.cancel_straighten_reset()


@app.post("/api/ps5/config")
def api_ps5_config(req: PS5ConfigReq):
    prefs = ctrl.ps5.update_prefs(req.model_dump(exclude_none=True))
    return {"ok": True, "prefs": prefs}


@app.post("/api/ps5/test_rumble")
def api_ps5_test_rumble():
    st = ctrl.ps5.get_status_payload()
    if not st.get("connected"):
        return {"ok": False, "message": "未检测到原生 DualSense 手柄"}
    ctrl.ps5.trigger_rumble_pulse(0.18, 0.78, 0.68, force=True)
    return {"ok": True, "message": "已发送原生震动测试脉冲"}


@app.post("/api/ps5/calibrate_center")
def api_ps5_calibrate_center():
    return ctrl.ps5.calibrate_center()


@app.post("/api/ik")
def api_ik(req: IKReq):
    return ctrl.move_ik(req)


@app.post("/api/preset/{name}")
def api_preset(name: str):
    return ctrl.apply_preset(name)


@app.post("/api/teach/record")
def api_teach_record(req: TeachRecordReq):
    return ctrl.teach_record(req)


@app.delete("/api/teach/{idx}")
def api_teach_delete(idx: int):
    return ctrl.teach_delete(idx)


@app.post("/api/teach/clear")
def api_teach_clear():
    return ctrl.teach_clear()


@app.post("/api/teach/play")
def api_teach_play(req: TeachPlayReq):
    return ctrl.teach_play(loop=req.loop)


@app.post("/api/trajectory/stop")
def api_traj_stop():
    ctrl.stop_trajectory()
    ctrl.status_msg = "轨迹已停止"
    return {"ok": True}


@app.post("/api/plotter/preview")
def api_plotter_preview(req: PlotterReq):
    plan = ctrl.plotter_plan(req)
    return {k: v for k, v in plan.items() if k != "trajectory"}


@app.post("/api/plotter/run")
def api_plotter_run(req: PlotterReq):
    return ctrl.plotter_run(req)


@app.post("/api/plotter/clear_ink")
def api_plotter_clear_ink():
    return ctrl.clear_ink()


@app.get("/api/meshes")
def api_meshes():
    items = []
    for part_id, fpath in STL_PARTS.items():
        if os.path.isfile(fpath):
            items.append({"id": part_id, "size_bytes": os.path.getsize(fpath)})
    return {"parts": items}


@app.get("/api/meshes/{part_id}")
def api_mesh_file(part_id: str):
    fpath = STL_PARTS.get(part_id)
    if not fpath or not os.path.isfile(fpath):
        return JSONResponse({"ok": False, "message": f"未找到模型: {part_id}"}, status_code=404)
    return FileResponse(
        fpath,
        media_type="application/octet-stream",
        headers={"Cache-Control": "public, max-age=3600"},
    )


@app.post("/api/physics/toggle")
def api_physics_toggle(req: PhysicsToggleReq):
    return ctrl.physics.toggle(req.enabled)


@app.post("/api/physics/reset")
def api_physics_reset():
    return ctrl.physics.reset_scene()


@app.post("/api/physics/spawn")
def api_physics_spawn(req: PhysicsSpawnReq):
    return ctrl.physics.spawn_block(req.material)


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    ctrl.ws_clients.add(ws)
    cur_vers = {
        "cfg": ctrl._cfg_ver,
        "rec": ctrl._rec_ver,
        "preview": ctrl._preview_ver,
        "ink": ctrl._ink_ver,
    }
    ctrl.ws_client_vers[ws] = dict(cur_vers)
    await ws.send_text(json.dumps(ctrl.build_state_payload(full=True), ensure_ascii=False))
    last_notice_at = 0.0

    async def send_reject_notice(message: str, level: str = "warn") -> None:
        nonlocal last_notice_at
        now = time.monotonic()
        if now - last_notice_at >= 1.2:
            last_notice_at = now
            await ws.send_text(json.dumps({"type": "notice", "level": level, "message": message}, ensure_ascii=False))

    try:
        while True:
            raw = await ws.receive_text()
            msg = json.loads(raw)
            mtype = msg.get("type")
            res: Optional[Dict[str, Any]] = None
            if mtype in ("gamepad_delta", "jog"):
                if not ctrl.torque_enabled and ctrl.mode == "hardware":
                    ctrl.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                    await send_reject_notice(ctrl.status_msg)
                else:
                    ctrl.apply_gamepad_delta(msg)
            elif mtype == "jog_step":
                ctrl.clear_vel_jog()
                if not ctrl.torque_enabled and ctrl.mode == "hardware":
                    ctrl.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                    await send_reject_notice(ctrl.status_msg)
                else:
                    ctrl.apply_gamepad_delta(msg)
            elif mtype == "vel_cart":
                res = ctrl.set_vel_cart(msg)
            elif mtype == "vel_joint":
                res = ctrl.set_vel_joint(msg)
            elif mtype == "set_orientation":
                res = ctrl.set_orientation(
                    float(msg.get("pitch_deg", ctrl.cart_pitch)),
                    msg.get("roll_deg", None),
                )
            elif mtype == "drag_target":
                if not ctrl.torque_enabled and ctrl.mode == "hardware":
                    ctrl.status_msg = "当前处于卸力状态，请先点击顶部【上力】"
                    await send_reject_notice(ctrl.status_msg)
                else:
                    ctrl.drag_target(
                        float(msg.get("x", ctrl.cart_target[0])),
                        float(msg.get("y", ctrl.cart_target[1])),
                        float(msg.get("z", ctrl.cart_target[2])),
                        speed=int(msg.get("speed", 1050)),
                    )
            elif mtype == "joint":
                ctrl.clear_vel_jog()
                res = ctrl.set_single_joint(
                    int(msg.get("index", -1)),
                    float(msg.get("angle", 0.0)),
                    speed=msg.get("speed"),
                )
            elif mtype == "joints":
                ctrl.clear_vel_jog()
                res = ctrl.set_joints(msg.get("angles", ctrl.angles), speed=msg.get("speed"))
            elif mtype == "estop":
                ctrl.emergency_stop()
            elif mtype == "preset":
                res = ctrl.apply_preset(msg.get("name", "ready"))
            elif mtype == "teach_record":
                ctrl.teach_record(TeachRecordReq())

            if res is not None and res.get("ok") is False:
                await send_reject_notice(str(res.get("message") or "操作未执行"))
    except WebSocketDisconnect:
        ctrl.ws_clients.discard(ws)
        ctrl.ws_client_vers.pop(ws, None)
    except Exception:
        ctrl.ws_clients.discard(ws)
        ctrl.ws_client_vers.pop(ws, None)


def main() -> None:
    parser = argparse.ArgumentParser(description="MK-VI V3.4 3D 数字孪生控制台")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}"
    print("=" * 70)
    print(f"🦾 MK-VI V3.4 控制台启动中 -> {url}")
    print("   支持：虚拟仿真 / ST-3215 真机直连 / PS5 手柄 / 示教录放 / 自动写字")
    print("=" * 70)
    if not args.no_browser:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
