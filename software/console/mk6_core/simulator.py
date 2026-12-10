"""Virtual 7-servo ST3215 digital twin simulator for hardware-free practice & verification."""

import math
from typing import Any, Dict, List, Optional

from .config import PRESETS, clamp_joints
from .kinematics import estimate_j2_torque_kgcm
from .sts3215 import deg_to_ticks


class SimulatedArm:
    """Simulates smooth angular motion, thermal buildup, load%, and limp mode."""

    def __init__(self) -> None:
        self.angles: List[float] = list(PRESETS["ready"]["angles"])
        self.targets: List[float] = list(self.angles)
        self.velocities: List[float] = [0.0] * 7
        self.torque_enabled: bool = True
        self.temps: List[float] = [28.0] * 7
        self.voltage_v: float = 12.1
        self.speed_limit_dps: float = 160.0

    def set_targets(self, angles_deg: List[float], speed_raw: int = 600) -> None:
        self.targets = clamp_joints(angles_deg)
        # ST3215 speed ~ 0.088 deg/step -> scale roughly 30..240 deg/s
        self.speed_limit_dps = max(25.0, min(260.0, float(speed_raw) * 0.28))

    def set_torque(self, enabled: bool) -> None:
        self.torque_enabled = bool(enabled)
        if not self.torque_enabled:
            self.velocities = [0.0] * 7

    def force_pose(self, angles_deg: List[float]) -> None:
        """Used when simulating hand-guided teaching while torque is off."""
        clamped = clamp_joints(angles_deg)
        self.angles = list(clamped)
        self.targets = list(clamped)
        self.velocities = [0.0] * 7

    def step(
        self,
        dt: float,
        payload_g: float = 0.0,
        jaw_min_open_deg: Optional[float] = None,
        desk_load_boost: Optional[List[float]] = None,
    ) -> None:
        if dt <= 0:
            return
        max_step = self.speed_limit_dps * dt
        if self.torque_enabled:
            for i in range(7):
                tgt = self.targets[i]
                if i == 6 and jaw_min_open_deg is not None:
                    tgt = min(tgt, float(jaw_min_open_deg))
                diff = tgt - self.angles[i]
                if abs(diff) <= max_step:
                    self.velocities[i] = diff / dt
                    self.angles[i] = tgt
                else:
                    step_val = math.copysign(max_step, diff)
                    self.velocities[i] = step_val / dt
                    self.angles[i] += step_val
            if jaw_min_open_deg is not None:
                self.angles[6] = min(self.angles[6], float(jaw_min_open_deg))
        else:
            # In limp mode, targets track current pose to avoid snap on re-enable
            self.targets = list(self.angles)

        j2_tq = estimate_j2_torque_kgcm(self.angles, payload_g=payload_g)
        for i in range(7):
            boost = float(desk_load_boost[i]) if (desk_load_boost and i < len(desk_load_boost)) else 0.0
            load_factor = (j2_tq / 30.0) if i == 1 else (0.12 if self.torque_enabled else 0.0)
            load_factor = max(load_factor, min(1.0, boost / 80.0))
            ambient_eq = 28.0 + load_factor * 28.0
            self.temps[i] += (ambient_eq - self.temps[i]) * min(1.0, dt * 0.08)

    def get_telemetry(
        self,
        cfg: Dict[str, Any],
        payload_g: float = 0.0,
        grip_squeeze_pct: float = 0.0,
        desk_load_boost: Optional[List[float]] = None,
    ) -> List[Dict[str, Any]]:
        j2_tq = estimate_j2_torque_kgcm(self.angles, payload_g=payload_g)
        out = []
        for i in range(7):
            scfg = cfg["servos"][i]
            sign = int(scfg.get("sign", 1))
            offset = float(scfg.get("offset_deg", 0.0))
            boost = float(desk_load_boost[i]) if (desk_load_boost and i < len(desk_load_boost)) else 0.0
            if not self.torque_enabled:
                load_pct = 0.0
                curr_ma = 45
            else:
                vel_load = min(18.0, abs(self.velocities[i]) * 0.10)
                if i == 1:
                    load_pct = min(98.0, (j2_tq / 30.0) * 100.0 + vel_load * 0.5 + boost)
                    curr_ma = int(120 + load_pct * 18)
                elif i in (2, 4):
                    load_pct = round(
                        min(95.0, 8.0 + abs(math.sin(math.radians(self.angles[i]))) * 14.0 + (payload_g / 1000.0) * 35.0 + vel_load + boost),
                        1,
                    )
                    curr_ma = int(95 + load_pct * 12)
                elif i == 6:
                    load_pct = round(min(95.0, max(4.5 + vel_load, float(grip_squeeze_pct))), 1)
                    curr_ma = int(90 + load_pct * 14)
                else:
                    load_pct = round(min(92.0, 4.5 + vel_load + boost), 1)
                    curr_ma = int(85 + load_pct * 11)

            out.append({
                "id": int(scfg["id"]),
                "online": True,
                "pos_ticks": deg_to_ticks(self.angles[i], sign=sign, offset_deg=offset),
                "deg": round(self.angles[i], 2),
                "load_pct": round(load_pct, 1),
                "voltage_v": self.voltage_v,
                "temp_c": int(round(self.temps[i])),
                "current_ma": curr_ma,
            })
        return out
