"""Cartesian velocity jog, joint velocity jog, orientation, drag, IK, preset, and gamepad delta mixin."""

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


class MotionMixin:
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
        target_angles = list(p["angles"])
        if self.mode == "hardware":
            target_angles[6] = float(self.goal_angles[6])
        self.set_joints(target_angles, speed=520, sync_cart=True)
        self.status_msg = f"执行预设姿态: {p['label']}"
        return {"ok": True, "preset": name, "angles": target_angles, "tool": self.tool}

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

        grip_cal_active = bool(self.gripper_cal.get("active"))
        if not grip_cal_active and d_grip is not None and self.tool == "gripper":
            base_deg = self.goal_angles[6]
            if float(d_grip) > 0.0:
                self.gripper_force_stopped = False
                if self.mode == "sim" and self._last_jaw_stop_deg is not None:
                    base_deg = min(base_deg, self.angles[6])
            cur_pct = j7_to_gripper_pct(base_deg, self.cfg)
            self.goal_angles[6] = gripper_pct_to_j7(max(0.0, min(100.0, cur_pct + float(d_grip))), self.cfg)
            if self.mode == "sim":
                self.sim.set_targets(self.goal_angles, jog_speed)
        elif not grip_cal_active and grip_pct is not None and self.tool == "gripper":
            cur_pct = j7_to_gripper_pct(self.goal_angles[6], self.cfg)
            if float(grip_pct) > cur_pct + 0.5:
                self.gripper_force_stopped = False
            self.goal_angles[6] = gripper_pct_to_j7(float(grip_pct), self.cfg)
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
