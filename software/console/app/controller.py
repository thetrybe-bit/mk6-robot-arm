"""Core ArmController combining servo, motion, teach/plotter, and PS5 mixins."""

import json
import math
import os
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Set, Tuple

from fastapi import WebSocket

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

from .models import IKReq, PlotterReq, RECORDINGS_PATH, TeachRecordReq
from .ctrl_motion import MotionMixin
from .ctrl_ps5 import PS5Mixin
from .ctrl_servo_tools import ServoToolsMixin
from .ctrl_teach_plot import TeachPlotMixin


class ArmController(ServoToolsMixin, MotionMixin, TeachPlotMixin, PS5Mixin):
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
        self.gripper_cal: Dict[str, Any] = {
            "active": False,
            "open_ticks": None,
            "close_ticks": None,
            "open_deg": None,
            "close_deg": None,
        }
        self.gripper_force_stopped: bool = False
        self._grip_over_elapsed: float = 0.0
        self._grip_last_force_msg: str = ""
        self._refresh_dynamic_chain_info()

        self.ps5 = DualSenseManager()
        self.ps5_speed_idx: int = 1
        self._ps5_cam_orbit: List[float] = [0.0, 0.0, 0.0]
        self._ps5_lightbar_rgb: Tuple[int, int, int] = (0, 125, 255)
        self._ps5_r2_resist: float = 0.0

        self.ws_clients: Set[WebSocket] = set()
        self.ws_client_vers: Dict[WebSocket, Dict[str, int]] = {}

    def _save_cfg(self) -> None:
        srv_mod = sys.modules.get("server")
        fn = getattr(srv_mod, "save_servo_config", None) if srv_mod is not None else None
        if fn is None:
            fn = save_servo_config
        fn(self.cfg)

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

    def _servo_max_torque(self, sid: int) -> int:
        if int(sid) == 7:
            return max(100, min(400, int(self.cfg.get("gripper_max_torque", 220))))
        return max(200, min(1000, int(self.cfg.get("max_torque", 800))))

    def _prepare_and_enable_online_servos(
        self,
        online_ids: List[int],
        hold_targets: List[Tuple[int, int, int, int]],
    ) -> Tuple[List[str], List[str]]:
        repaired_notes: List[str] = []
        failed_notes: List[str] = []
        grip_cal_active = bool(self.gripper_cal.get("active"))

        # 1. Inspect & repair EEPROM BEFORE writing hold targets (never enables torque here)
        for sid in online_ids:
            tq = self._servo_max_torque(sid)
            eep = self.bus.ensure_eeprom_ready(sid, max_torque=tq)
            for item in eep.get("repaired", []):
                repaired_notes.append(f"ID {sid}: {item}")
            if not eep.get("ok"):
                issues = eep.get("diag", {}).get("issues") or ["EEPROM 校验未通过"]
                failed_notes.append(f"ID {sid}: {'；'.join(issues)}")

        # 2. Soft-start: sync current physical ticks to goal BEFORE enabling torque
        eff_targets = [t for t in hold_targets if not (grip_cal_active and int(t[0]) == 7)]
        if eff_targets:
            self.bus.sync_write_goals(eff_targets)

        # 3. Set per-servo torque limit, enable torque, and read back actual RAM registers to confirm
        for sid in online_ids:
            if grip_cal_active and int(sid) == 7:
                self.bus.set_torque_enable(sid, False)
                continue
            tq = self._servo_max_torque(sid)
            min_ok = min(200, max(80, tq - 20))
            self.bus.write_u16(sid, REG_TORQUE_LIMIT, tq)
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
            if tq_lim < min_ok:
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
                        grip_cal_active = bool(self.gripper_cal.get("active"))
                        for i, scfg in enumerate(self.cfg["servos"]):
                            if grip_cal_active and i == 6:
                                continue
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
                        poll_list: List[int] = []
                        need_j7_prio = (6 in online_indices) and (
                            bool(self.gripper_cal.get("active"))
                            or (
                                self.torque_enabled
                                and (
                                    abs(self.goal_angles[6] - self.angles[6]) > 0.8
                                    or abs(self.vel_jog.get("v_grip", 0.0)) > 1e-4
                                )
                            )
                        )
                        if need_j7_prio:
                            poll_list.append(6)
                        poll_count = min(len(online_indices), 4 if not self.torque_enabled else 2)
                        for _ in range(poll_count):
                            cand = online_indices[self._hw_poll_idx % len(online_indices)]
                            self._hw_poll_idx = (self._hw_poll_idx + 1) % len(online_indices)
                            if cand not in poll_list:
                                poll_list.append(cand)
                        for i in poll_list:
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

                    # Layer 2: 50Hz Gripper Force-Feedback Soft-Stop Clutch (ID 7)
                    if self.torque_enabled and not self.gripper_cal.get("active") and self.telemetry[6].get("online"):
                        close_deg = float(self.cfg.get("gripper_close_deg", 0.0))
                        open_deg = float(self.cfg.get("gripper_open_deg", -119.4))
                        close_dir = 1.0 if close_deg >= open_deg else -1.0
                        diff_toward_close = (float(self.goal_angles[6]) - float(self.angles[6])) * close_dir
                        cmd_closing = (
                            (diff_toward_close > 0.8)
                            or (self.vel_jog.get("mode") == "cart" and float(self.vel_jog.get("v_grip", 0.0)) < -1e-4)
                            or (
                                self.vel_jog.get("mode") == "joint"
                                and int(self.vel_jog.get("joint_idx", -1)) == 6
                                and float(self.vel_jog.get("joint_dps", 0.0)) * close_dir > 1e-4
                            )
                        )
                        backoff = max(0.0, min(5.0, float(self.cfg.get("gripper_force_backoff_deg", 1.2))))
                        cmd_opening = (
                            (diff_toward_close < -(backoff + 0.8))
                            or (self.vel_jog.get("mode") == "cart" and float(self.vel_jog.get("v_grip", 0.0)) > 1e-4)
                            or (
                                self.vel_jog.get("mode") == "joint"
                                and int(self.vel_jog.get("joint_idx", -1)) == 6
                                and float(self.vel_jog.get("joint_dps", 0.0)) * close_dir < -1e-4
                            )
                        )
                        if cmd_opening:
                            self._grip_over_elapsed = 0.0
                            self.gripper_force_stopped = False
                        elif cmd_closing:
                            load_lim = float(self.cfg.get("gripper_force_stop_load_pct", 18.0))
                            curr_lim = int(self.cfg.get("gripper_force_stop_current_ma", 380))
                            j7_load = abs(float(self.telemetry[6].get("load_pct", 0.0)))
                            j7_curr = int(self.telemetry[6].get("current_ma", 0))
                            if j7_load >= load_lim or j7_curr >= curr_lim:
                                self._grip_over_elapsed += dt
                                if self._grip_over_elapsed >= 0.12:
                                    backoff = max(0.0, min(5.0, float(self.cfg.get("gripper_force_backoff_deg", 1.2))))
                                    scfg7 = self.cfg["servos"][6]
                                    lo7 = float(scfg7.get("min_deg", -42.0))
                                    hi7 = float(scfg7.get("max_deg", 5.0))
                                    safe_deg = round(max(lo7, min(hi7, float(self.angles[6]) - close_dir * backoff)), 2)
                                    self.goal_angles[6] = safe_deg
                                    self.cmd_angles[6] = safe_deg
                                    if self.vel_jog.get("mode") == "cart" and float(self.vel_jog.get("v_grip", 0.0)) < 0.0:
                                        self.vel_jog["v_grip"] = 0.0
                                    if self.vel_jog.get("mode") == "joint" and int(self.vel_jog.get("joint_idx", -1)) == 6:
                                        self.clear_vel_jog()
                                    safe_ticks = deg_to_ticks(
                                        safe_deg,
                                        sign=int(scfg7.get("sign", 1)),
                                        offset_deg=float(scfg7.get("offset_deg", 0.0)),
                                    )
                                    try:
                                        self.bus.sync_write_goals([(7, safe_ticks, 260, int(self.cfg.get("default_accel", 25)))])
                                    except Exception:
                                        pass
                                    self.gripper_force_stopped = True
                                    self._grip_over_elapsed = 0.0
                                    self.limit_rumble_flag = True
                                    self.rumble_strength = max(self.rumble_strength, 0.55)
                                    self.status_msg = f"🤏 夹爪力反馈软停：已停止闭合并微退 {backoff:.1f}°（负载 {j7_load:.1f}% · {j7_curr}mA）"
                                    self._grip_last_force_msg = self.status_msg
                                    self._reset_stall_watch(6)
                            else:
                                self._grip_over_elapsed = max(0.0, self._grip_over_elapsed - dt * 2.0)
                        else:
                            self._grip_over_elapsed = 0.0
                    else:
                        self._grip_over_elapsed = 0.0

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
                                        max_torque=self._servo_max_torque(sid),
                                        enable_torque=not (sid == 7 and bool(self.gripper_cal.get("active"))),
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
            "gripper_pct": round(j7_to_gripper_pct(self.angles[6], self.cfg), 1),
            "gripper_cal": dict(self.gripper_cal),
            "gripper_force_stopped": bool(self.gripper_force_stopped),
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
