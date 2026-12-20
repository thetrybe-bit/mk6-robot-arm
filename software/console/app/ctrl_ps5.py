"""Native macOS DualSense PS5 controller integration mixin."""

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


class PS5Mixin:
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
            self._save_cfg()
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
