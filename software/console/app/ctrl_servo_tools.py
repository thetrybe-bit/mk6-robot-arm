"""Servo diagnostics, repair, zero-calibration, direction check, and straighten-reset wizard mixin."""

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


class ServoToolsMixin:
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
                self._save_cfg()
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
            self._save_cfg()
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

            self._save_cfg()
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
