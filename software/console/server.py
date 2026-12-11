#!/usr/bin/env python3
"""
Project MK-VI V3.3 · 3D 数字孪生控制台后端 (FastAPI + WebSocket)
支持：虚拟仿真 / 真机 ST-3215 双模式、6轴逆解、PS5手柄60Hz增量控、示教录放、同轴写字引擎与急停保护
"""

import argparse
import asyncio
import json
import math
import os
import sys
import time
import webbrowser
from contextlib import asynccontextmanager
from typing import Any, Dict, List, Optional, Set

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel

APP_DIR = os.path.dirname(os.path.abspath(__file__))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from mk6_core import (
    JOINT_LIMITS,
    PRESETS,
    PhysicsWorld,
    SimulatedArm,
    STS3215Bus,
    clamp_joints,
    estimate_j2_torque_kgcm,
    forward_kinematics,
    generate_writing_plan,
    gripper_pct_to_j7,
    j7_to_gripper_pct,
    list_serial_ports,
    load_servo_config,
    save_servo_config,
    solve_ik,
)
from mk6_core.sts3215 import REG_TORQUE_LIMIT, deg_to_ticks

REPO_ROOT = os.path.dirname(os.path.dirname(APP_DIR))
STATIC_DIR = os.path.join(APP_DIR, "static")
RECORDINGS_PATH = os.path.join(APP_DIR, "recordings.json")

_STL_ROOT = os.path.join(REPO_ROOT, "cad", "stl")
_STL_ASA = os.path.join(_STL_ROOT, "asa")
_STL_CF = os.path.join(_STL_ROOT, "cf")
STL_PARTS: Dict[str, str] = {
    "01A": os.path.join(_STL_ASA, "01A_Base_Weighted_Shell.stl"),
    "01B": os.path.join(_STL_ASA, "01B_Base_Bottom_Seal_Lid.stl"),
    "02": os.path.join(_STL_CF, "02_Shoulder_Turntable_Yoke.stl"),
    "03": os.path.join(_STL_CF, "03_Upper_Arm_Hollow_Exoskeleton.stl"),
    "04A": os.path.join(_STL_CF, "04A_Elbow_Pitch_Hub.stl"),
    "04B": os.path.join(_STL_CF, "04B_Forearm_Roll_Clevis.stl"),
    "05A": os.path.join(_STL_CF, "05A_Wrist_Pitch_Housing.stl"),
    "05B": os.path.join(_STL_CF, "05B_Wrist_Dovetail_Rotor.stl"),
    "06A": os.path.join(_STL_CF, "06A_Tool_Gripper_Body.stl"),
    "06B": os.path.join(_STL_CF, "06B_Tool_Gripper_Jaw.stl"),
    "07": os.path.join(_STL_ASA, "07_Tool_Spring_Pen_Plotter.stl"),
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
    origin_x: float = 170.0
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
        self._hw_poll_idx: int = 0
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

    def _sync_cart_from_angles(self, angles: List[float]) -> None:
        fk = forward_kinematics(
            angles,
            tool=self.tool,
            pen_protrusion_mm=float(self.cfg.get("pen_protrusion_mm", 28.0)),
        )
        self.cart_target = list(fk["tip_xyz"])
        if abs(angles[3]) < 1.0:
            self.cart_pitch = float(angles[1] + angles[2] + angles[4])
        else:
            self.cart_pitch = float(fk["pitch_deg"])
        self.cart_roll = float(angles[5])

    def connect(self, port: str) -> Dict[str, Any]:
        self.stop_trajectory()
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
            return {"ok": False, "mode": "sim", "message": f"串口打开失败: {e}"}

        # Soft-start: read current real angles & pre-sync goal ticks BEFORE enabling torque so arm never jumps!
        read_angles = list(self.angles)
        new_tel = []
        online_ids = []
        hold_targets = []
        accel = int(self.cfg.get("default_accel", 25))
        for i, scfg in enumerate(self.cfg["servos"]):
            sid = int(scfg["id"])
            tel = self.bus.read_telemetry(sid, sign=int(scfg.get("sign", 1)), offset_deg=float(scfg.get("offset_deg", 0.0)))
            new_tel.append(tel)
            if tel["online"]:
                online_ids.append(sid)
                read_angles[i] = tel["deg"]
                hold_targets.append((sid, int(tel["pos_ticks"]), 350, accel))
        if hold_targets:
            self.bus.sync_write_goals(hold_targets)
            for sid in online_ids:
                self.bus.write_u16(sid, REG_TORQUE_LIMIT, int(self.cfg.get("max_torque", 800)))
                self.bus.set_torque_enable(sid, True)

        if not online_ids:
            self.bus.close()
            self.mode = "sim"
            self.port = "sim"
            return {"ok": False, "mode": "sim", "message": "串口已连但未扫描到 1~7 号舵机，请检查 12V 电源与总线接线"}

        self.mode = "hardware"
        self.port = port
        self.torque_enabled = True
        self.telemetry = new_tel
        self.angles = clamp_joints(read_angles, self.cfg)
        self.goal_angles = list(self.angles)
        self.cmd_angles = list(self.angles)
        self._sync_cart_from_angles(self.angles)

        missing = [int(s["id"]) for s in self.cfg["servos"] if int(s["id"]) not in online_ids]
        self.alerts = ([f"未检测到舵机 ID: {missing}"] if missing else [])
        self.status_msg = f"真机已连接 ({port}) · 在线 {len(online_ids)}/7 颗"
        return {"ok": True, "mode": self.mode, "online_ids": online_ids, "message": self.status_msg}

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

    def set_vel_cart(self, msg: Dict[str, Any]) -> None:
        vx = float(msg.get("vx", 0.0))
        vy = float(msg.get("vy", 0.0))
        vz = float(msg.get("vz", 0.0))
        vp = float(msg.get("v_pitch", 0.0))
        vr = float(msg.get("v_roll", 0.0))
        vg = float(msg.get("v_grip", 0.0))
        spd = max(120, min(1400, int(msg.get("speed", 760))))
        if abs(vx) + abs(vy) + abs(vz) + abs(vp) + abs(vr) + abs(vg) <= 1e-4:
            self.clear_vel_jog()
            return
        self.vel_jog.update({
            "mode": "cart",
            "vx": vx, "vy": vy, "vz": vz,
            "v_pitch": vp, "v_roll": vr, "v_grip": vg,
            "speed": spd,
            "expires_at": time.monotonic() + 0.35,
        })

    def set_vel_joint(self, msg: Dict[str, Any]) -> None:
        idx = int(msg.get("index", -1))
        dps = float(msg.get("dps", 0.0))
        if not (0 <= idx < 7) or abs(dps) <= 1e-3:
            self.clear_vel_jog()
            return
        self.vel_jog.update({
            "mode": "joint",
            "joint_idx": idx,
            "joint_dps": dps,
            "expires_at": time.monotonic() + 0.35,
        })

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
        self.torque_enabled = bool(enabled)
        if not self.torque_enabled:
            self.clear_vel_jog()
            self.stop_trajectory()
        if self.mode == "sim":
            self.sim.set_torque(self.torque_enabled)
            if self.torque_enabled:
                self.angles = list(self.sim.angles)
                self.goal_angles = list(self.angles)
                self.cmd_angles = list(self.angles)
                self._sync_cart_from_angles(self.angles)
        else:
            if self.torque_enabled:
                # Re-read actual pose & write goal = present_pos BEFORE enabling torque (prevents jump)
                accel = int(self.cfg.get("default_accel", 25))
                hold_targets = []
                online_ids = []
                for i, scfg in enumerate(self.cfg["servos"]):
                    sid = int(scfg["id"])
                    tel = self.bus.read_telemetry(sid, int(scfg.get("sign", 1)), float(scfg.get("offset_deg", 0.0)))
                    self.telemetry[i] = tel
                    if tel["online"]:
                        self.angles[i] = tel["deg"]
                        online_ids.append(sid)
                        hold_targets.append((sid, int(tel["pos_ticks"]), 350, accel))
                self.goal_angles = list(self.angles)
                self.cmd_angles = list(self.angles)
                self._sync_cart_from_angles(self.angles)
                if hold_targets:
                    self.bus.sync_write_goals(hold_targets)
                    for sid in online_ids:
                        self.bus.write_u16(sid, REG_TORQUE_LIMIT, int(self.cfg.get("max_torque", 800)))
                        self.bus.set_torque_enable(sid, True)
            else:
                self.bus.emergency_stop_all()
        self.status_msg = "已上力保持" if self.torque_enabled else "已卸力（可手动掰动示教）"
        return {"ok": True, "torque_enabled": self.torque_enabled, "message": self.status_msg}

    def emergency_stop(self) -> Dict[str, Any]:
        self.clear_vel_jog()
        self.stop_trajectory()
        self.torque_enabled = False
        if self.mode == "hardware":
            self.bus.emergency_stop_all()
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
            return {"ok": False, "message": "当前处于卸力状态，请先点击【上力】"}

        clamped = clamp_joints(angles, self.cfg)
        self.goal_angles = clamped
        if speed is not None:
            self.cmd_speed = max(80, min(2000, int(speed)))
        if self.mode == "sim":
            self.sim.set_targets(clamped, self.cmd_speed)
        if sync_cart:
            self._sync_cart_from_angles(clamped)
        return {"ok": True, "angles": clamped}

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
            cp, cr = self.cart_pitch, self.cart_roll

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

            def clamp_pose(px: float, py: float, pz: float, pp: float, pr: float):
                return (
                    max(-260.0, min(285.0, px)),
                    max(-260.0, min(260.0, py)),
                    max(min_cart_z, min(340.0, pz)),
                    max(35.0, min(195.0, pp)),
                    max(-150.0, min(150.0, pr)),
                )

            nx, ny, nz, npitch, nroll = clamp_pose(cx + dx, cy + dy, cz + dz, cp + d_pitch, cr + d_roll)

            res = solve_ik(
                nx, ny, nz,
                pitch_deg=npitch,
                roll_deg=nroll,
                tool=self.tool,
                pen_protrusion_mm=pen_pro,
                current_angles=self.goal_angles,
            )
            if res["ok"]:
                res["angles_deg"][6] = self.goal_angles[6]
                self.set_joints(res["angles_deg"], speed=jog_speed, sync_cart=False)
                self.cart_target = [nx, ny, nz]
                self.cart_pitch = npitch
                self.cart_roll = nroll
            else:
                # Smooth workspace boundary sliding: apply valid axis components independently
                moved = False
                best_angles = None
                for sdx, sdy, sdz, sdp, sdr in (
                    (dx, 0.0, 0.0, 0.0, 0.0),
                    (0.0, dy, 0.0, 0.0, 0.0),
                    (0.0, 0.0, dz, 0.0, 0.0),
                    (0.0, 0.0, 0.0, d_pitch, 0.0),
                    (0.0, 0.0, 0.0, 0.0, d_roll),
                ):
                    if abs(sdx) + abs(sdy) + abs(sdz) + abs(sdp) + abs(sdr) <= 1e-4:
                        continue
                    tx, ty, tz, tp, tr = clamp_pose(cx + sdx, cy + sdy, cz + sdz, cp + sdp, cr + sdr)
                    sub = solve_ik(
                        tx, ty, tz,
                        pitch_deg=tp,
                        roll_deg=tr,
                        tool=self.tool,
                        pen_protrusion_mm=pen_pro,
                        current_angles=best_angles or self.goal_angles,
                    )
                    if sub["ok"]:
                        cx, cy, cz, cp, cr = tx, ty, tz, tp, tr
                        best_angles = sub["angles_deg"]
                        moved = True
                if moved and best_angles is not None:
                    best_angles[6] = self.goal_angles[6]
                    self.set_joints(best_angles, speed=jog_speed, sync_cart=False)
                    self.cart_target = [cx, cy, cz]
                    self.cart_pitch = cp
                    self.cart_roll = cr
                else:
                    self.limit_rumble_flag = True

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

    def step_50hz(self, dt: float) -> None:
        now = time.monotonic()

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
                    nxt = list(self.goal_angles)
                    if idx == 6 and dps < 0.0 and self.mode == "sim" and self._last_jaw_stop_deg is not None:
                        nxt[6] = min(nxt[6], self.angles[6])
                    nxt[idx] += dps * dt
                    spd = max(260, min(1400, int(abs(dps) * 5.5)))
                    self.set_joints(nxt, speed=spd, sync_cart=True)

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
                    self.alerts = [f"总线写入异常: {e}"]

            # Poll 2 servos per tick when powered, boost to 4 (~28Hz) when limp for responsive hand-guiding sync
            poll_count = 4 if not self.torque_enabled else 2
            for _ in range(poll_count):
                i = self._hw_poll_idx
                self._hw_poll_idx = (self._hw_poll_idx + 1) % 7
                scfg = self.cfg["servos"][i]
                sid = int(scfg["id"])
                sign = int(scfg.get("sign", 1))
                off_deg = float(scfg.get("offset_deg", 0.0))
                prev_tel = self.telemetry[i]
                tel = self.bus.read_telemetry(sid, sign=sign, offset_deg=off_deg)
                if tel["online"] and int(tel["temp_c"]) >= 65:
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
                elif tel["online"]:
                    tel["temp_confirmed"] = True
                self.telemetry[i] = tel
                if tel["online"]:
                    self.angles[i] = tel["deg"]

            # Thermal & brownout protection
            alerts = []
            for t in self.telemetry:
                if not t["online"]:
                    continue
                if t["temp_c"] >= 72 and t.get("temp_confirmed", False):
                    if self.torque_enabled:
                        self.emergency_stop()
                    alerts.append(f"🛑 ID {t['id']} 温度 {t['temp_c']}°C 过高，已自动急停卸力！")
                    break
                if t["temp_c"] >= 65 and t.get("temp_confirmed", False):
                    alerts.append(f"⚠️ ID {t['id']} 温度偏高 ({t['temp_c']}°C)，建议折叠休息")
                if 0.0 < t["voltage_v"] < 10.5:
                    alerts.append(f"⚠️ 供电电压偏低 ({t['voltage_v']}V)，请检查 12V 电源")
            self.alerts = alerts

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
            "alerts": self.alerts,
            "status_msg": self.status_msg,
            "limit_rumble": rumble,
            "rumble_strength": rumble_strength,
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
    task = asyncio.create_task(control_loop())
    try:
        yield
    finally:
        task.cancel()
        ctrl.bus.close()


app = FastAPI(title="MK-VI V3.3 Console", lifespan=lifespan)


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
    ctrl.cfg.update(new_cfg)
    if "hw_safe_speed" in new_cfg:
        ctrl.cfg["hw_safe_speed"] = bool(new_cfg["hw_safe_speed"])
    save_servo_config(ctrl.cfg)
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
    try:
        while True:
            raw = await ws.receive_text()
            msg = json.loads(raw)
            mtype = msg.get("type")
            if mtype in ("gamepad_delta", "jog"):
                ctrl.apply_gamepad_delta(msg)
            elif mtype == "jog_step":
                ctrl.clear_vel_jog()
                ctrl.apply_gamepad_delta(msg)
            elif mtype == "vel_cart":
                ctrl.set_vel_cart(msg)
            elif mtype == "vel_joint":
                ctrl.set_vel_joint(msg)
            elif mtype == "set_orientation":
                ctrl.set_orientation(
                    float(msg.get("pitch_deg", ctrl.cart_pitch)),
                    msg.get("roll_deg", None),
                )
            elif mtype == "drag_target":
                ctrl.drag_target(
                    float(msg.get("x", ctrl.cart_target[0])),
                    float(msg.get("y", ctrl.cart_target[1])),
                    float(msg.get("z", ctrl.cart_target[2])),
                    speed=int(msg.get("speed", 1050)),
                )
            elif mtype == "joints":
                ctrl.clear_vel_jog()
                ctrl.set_joints(msg.get("angles", ctrl.angles), speed=msg.get("speed"))
            elif mtype == "estop":
                ctrl.emergency_stop()
            elif mtype == "preset":
                ctrl.apply_preset(msg.get("name", "ready"))
            elif mtype == "teach_record":
                ctrl.teach_record(TeachRecordReq())
    except WebSocketDisconnect:
        ctrl.ws_clients.discard(ws)
        ctrl.ws_client_vers.pop(ws, None)
    except Exception:
        ctrl.ws_clients.discard(ws)
        ctrl.ws_client_vers.pop(ws, None)


def main() -> None:
    parser = argparse.ArgumentParser(description="MK-VI V3.3 3D 数字孪生控制台")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}"
    print("=" * 70)
    print(f"🦾 MK-VI V3.3 控制台启动中 -> {url}")
    print("   支持：虚拟仿真 / ST-3215 真机直连 / PS5 手柄 / 示教录放 / 自动写字")
    print("=" * 70)
    if not args.no_browser:
        import threading
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
