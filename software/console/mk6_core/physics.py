"""Modular 3D rigid-body physics sandbox for MK-VI V3.3 (NumPy-only, zero external dependencies)."""

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple
import numpy as np

from .config import GEOM, clamp_joints
from .kinematics import forward_kinematics

DESK_BOUNDS: Dict[str, float] = {
    "x_min": -320.0,
    "x_max": 360.0,
    "y_min": -320.0,
    "y_max": 320.0,
    "z_top": 0.0,
    "thickness_mm": 22.0,
}


def _arm_desk_spheres(
    fk: Dict[str, Any],
    tool: str = "gripper",
    pen_protrusion_mm: float = 28.0,
) -> List[Tuple[str, np.ndarray, float]]:
    jxyz = fk["joints_xyz"]
    T_tool = np.array(fk["joint_frames"]["tool"], dtype=np.float64)
    T_j7 = np.array(fk["joint_frames"]["j7"], dtype=np.float64)
    R_tool = T_tool[:3, :3]
    p_tool = T_tool[:3, 3]
    p_j3 = np.array(jxyz["j3"], dtype=np.float64)
    p_j4 = np.array(jxyz["j4"], dtype=np.float64)
    p_j5 = np.array(jxyz["j5"], dtype=np.float64)
    p_forearm_mid = 0.5 * (p_j3 + p_j4)
    p_palm = p_tool + R_tool @ np.array([0.0, 0.0, 26.0], dtype=np.float64)

    spheres: List[Tuple[str, np.ndarray, float]] = [
        ("elbow", p_j3, 20.0),
        ("forearm", p_forearm_mid, 18.0),
        ("wrist", p_j5, 18.0),
        ("palm", p_palm, 18.0),
    ]
    if tool == "gripper":
        p_fix_tip = p_tool + R_tool @ np.array([14.0, 0.0, 91.5], dtype=np.float64)
        p_mov_tip = (T_j7 @ np.array([9.0, 0.0, 38.0, 1.0], dtype=np.float64))[:3]
        spheres.append(("fix_tip", p_fix_tip, 2.5))
        spheres.append(("mov_tip", p_mov_tip, 2.5))
    else:
        p_pen_tip = p_tool + R_tool @ np.array([0.0, 0.0, 52.5 + float(pen_protrusion_mm)], dtype=np.float64)
        p_pen_collar = p_tool + R_tool @ np.array([0.0, 0.0, 44.0], dtype=np.float64)
        spheres.append(("pen_tip", p_pen_tip, 0.8))
        spheres.append(("pen_collar", p_pen_collar, 8.0))
    return spheres


def evaluate_arm_desk_contacts(
    fk: Dict[str, Any],
    tool: str = "gripper",
    pen_protrusion_mm: float = 28.0,
) -> Dict[str, Any]:
    """Evaluate signed penetration depth and clearance between arm collision spheres and Z=0 desk."""
    z_top = DESK_BOUNDS["z_top"]
    x_min, x_max = DESK_BOUNDS["x_min"], DESK_BOUNDS["x_max"]
    y_min, y_max = DESK_BOUNDS["y_min"], DESK_BOUNDS["y_max"]

    best_part = ""
    best_center = np.zeros(3, dtype=np.float64)
    best_pen = -1e9
    min_clearance = 1e9

    for name, center, radius in _arm_desk_spheres(fk, tool=tool, pen_protrusion_mm=pen_protrusion_mm):
        cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
        if cx < x_min or cx > x_max or cy < y_min or cy > y_max:
            continue
        clearance = (cz - radius) - z_top
        pen = -clearance
        if clearance < min_clearance:
            min_clearance = clearance
        if pen > best_pen:
            best_pen = pen
            best_part = name
            best_center = center

    if min_clearance > 1e8:
        min_clearance = 999.0
        best_pen = 0.0
    max_pen = max(0.0, float(best_pen))
    return {
        "colliding": max_pen > 0.0,
        "pen_mm": float(max_pen),
        "min_clearance_mm": float(min_clearance),
        "part": best_part,
        "contact_xyz": [float(best_center[0]), float(best_center[1]), float(z_top)],
    }


def quat_norm(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / n


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ], dtype=np.float64)


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_norm(q)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def rotmat_to_quat(R: np.ndarray) -> np.ndarray:
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + R[1, 1] - R[0, 0] - R[2, 2])) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + R[2, 2] - R[0, 0] - R[1, 1])) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return quat_norm(np.array([w, x, y, z], dtype=np.float64))


def _euler_xyz_quat(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    rx, ry, rz = math.radians(rx_deg) * 0.5, math.radians(ry_deg) * 0.5, math.radians(rz_deg) * 0.5
    qx = np.array([math.cos(rx), math.sin(rx), 0.0, 0.0], dtype=np.float64)
    qy = np.array([math.cos(ry), 0.0, math.sin(ry), 0.0], dtype=np.float64)
    qz = np.array([math.cos(rz), 0.0, 0.0, math.sin(rz)], dtype=np.float64)
    return quat_norm(quat_mul(qz, quat_mul(qy, qx)))


MATERIAL_PRESETS: Dict[str, Dict[str, Any]] = {
    "wood": {"name": "木块", "size_mm": (24.0, 24.0, 24.0), "mass_g": 35.0, "color": "#c89763"},
    "aluminum": {"name": "铝块", "size_mm": (22.0, 22.0, 22.0), "mass_g": 85.0, "color": "#96a3b3"},
    "steel": {"name": "铁块", "size_mm": (20.0, 20.0, 20.0), "mass_g": 180.0, "color": "#d94f26"},
}


@dataclass
class RigidBlock:
    """Single 3D rigid cuboid body with mass, inertia, pose, and velocities in mm/s & rad/s."""

    id: str
    label: str
    material: str
    size_mm: Tuple[float, float, float]
    mass_g: float
    color: str
    pos: np.ndarray
    quat: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64))
    vel: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    omega: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    grasped: bool = False
    grasp_rel_pos: Optional[np.ndarray] = None
    grasp_rel_rot: Optional[np.ndarray] = None
    sleeping: bool = False
    release_cooldown_s: float = 0.0
    inv_mass: float = field(init=False)
    inv_inertia_body: np.ndarray = field(init=False)
    half_extents: np.ndarray = field(init=False)
    bound_radius: float = field(init=False)

    def __post_init__(self) -> None:
        self.pos = np.array(self.pos, dtype=np.float64)
        self.quat = quat_norm(np.array(self.quat, dtype=np.float64))
        self.vel = np.array(self.vel, dtype=np.float64)
        self.omega = np.array(self.omega, dtype=np.float64)
        m_kg = max(1e-4, float(self.mass_g) / 1000.0)
        self.inv_mass = 1.0 / m_kg
        sx, sy, sz = (float(v) for v in self.size_mm)
        self.half_extents = np.array([0.5 * sx, 0.5 * sy, 0.5 * sz], dtype=np.float64)
        self.bound_radius = float(np.linalg.norm(self.half_extents))
        i_xx = (m_kg / 12.0) * (sy * sy + sz * sz)
        i_yy = (m_kg / 12.0) * (sx * sx + sz * sz)
        i_zz = (m_kg / 12.0) * (sx * sx + sy * sy)
        self.inv_inertia_body = np.array([1.0 / i_xx, 1.0 / i_yy, 1.0 / i_zz], dtype=np.float64)


class PhysicsWorld:
    """Self-contained 3D rigid-body physics sandbox interacting with the MK-VI gripper."""

    G_MM_S2 = -9810.0
    SUBSTEPS = 8
    MAX_BLOCKS = 8
    RESTITUTION = 0.18
    MU_TABLE = 0.58
    MU_BLOCK = 0.48
    BASE_COLLIDE_R = 76.0
    BASE_COLLIDE_Z = 56.0

    # CAD jaw contact midpoints: fixed finger inner face in T_tool, moving jaw inner face in T_j7
    P_FIX_LOCAL = np.array([14.0, 0.0, 89.0], dtype=np.float64)
    P_MOV_LOCAL = np.array([12.5, 0.0, 34.0], dtype=np.float64)

    def __init__(self) -> None:
        self.enabled: bool = True
        self.blocks: List[RigidBlock] = []
        self.drop_zone: Dict[str, float] = {"x": 150.0, "y": -95.0, "radius": 28.0}
        self._spawn_counter: int = 0
        self._rng = np.random.default_rng(2026)
        self._prev_T_tool: Optional[np.ndarray] = None
        self._prev_arm_pts: Optional[List[np.ndarray]] = None
        self.idle_skipped_steps: int = 0
        self._prev_contact_xy: Optional[Tuple[float, float]] = None
        self._prev_min_clearance_mm: float = 999.0
        self.last_desk_contact: Dict[str, Any] = self._empty_desk_contact()
        self.reset_scene()

    @staticmethod
    def _empty_desk_contact() -> Dict[str, Any]:
        return {
            "active": False,
            "part": "",
            "pos": [0.0, 0.0, DESK_BOUNDS["z_top"]],
            "penetration_mm": 0.0,
            "squeeze_mm": 0.0,
            "normal_force_n": 0.0,
            "friction_force_n": 0.0,
            "total_force_n": 0.0,
            "impact": False,
        }

    def reset_scene(self) -> Dict[str, Any]:
        self._spawn_counter = 3
        self.blocks = [
            RigidBlock(
                id="wood_1",
                label="木块 (35g)",
                material="wood",
                size_mm=(24.0, 24.0, 24.0),
                mass_g=35.0,
                color="#c89763",
                pos=np.array([172.0, 0.0, 12.0]),
            ),
            RigidBlock(
                id="alu_1",
                label="铝块 (85g)",
                material="aluminum",
                size_mm=(22.0, 22.0, 22.0),
                mass_g=85.0,
                color="#96a3b3",
                pos=np.array([165.0, 52.0, 11.0]),
            ),
            RigidBlock(
                id="steel_1",
                label="铁块 (180g)",
                material="steel",
                size_mm=(20.0, 20.0, 20.0),
                mass_g=180.0,
                color="#d94f26",
                pos=np.array([165.0, -52.0, 10.0]),
            ),
        ]
        for b in self.blocks:
            b.sleeping = True
        self._prev_T_tool = None
        self._prev_arm_pts = None
        self._prev_contact_xy = None
        self._prev_min_clearance_mm = 999.0
        self.last_desk_contact = self._empty_desk_contact()
        return {"ok": True, "blocks": len(self.blocks)}

    def toggle(self, enabled: bool) -> Dict[str, Any]:
        self.enabled = bool(enabled)
        if not self.enabled:
            for b in self.blocks:
                b.grasped = False
                b.grasp_rel_pos = None
                b.grasp_rel_rot = None
                b.vel.fill(0.0)
                b.omega.fill(0.0)
        return {"ok": True, "enabled": self.enabled}

    def spawn_block(
        self,
        material: str = "wood",
        pos_xyz: Optional[Tuple[float, float, float]] = None,
        tilt_deg: Optional[Tuple[float, float, float]] = None,
    ) -> Dict[str, Any]:
        mat_key = material if material in MATERIAL_PRESETS else "wood"
        spec = MATERIAL_PRESETS[mat_key]
        if len(self.blocks) >= self.MAX_BLOCKS:
            for idx, b in enumerate(self.blocks):
                if not b.grasped:
                    self.blocks.pop(idx)
                    break

        self._spawn_counter += 1
        if pos_xyz is None:
            px = float(168.0 + self._rng.uniform(-24.0, 24.0))
            py = float(self._rng.uniform(-48.0, 48.0))
            pz = 92.0
            for _ in range(12):
                cand_x = float(self._rng.uniform(144.0, 192.0))
                cand_y = float(self._rng.uniform(-48.0, 48.0))
                if all(math.hypot(cand_x - float(b.pos[0]), cand_y - float(b.pos[1])) >= 30.0 for b in self.blocks):
                    px, py = cand_x, cand_y
                    break
            else:
                overlapping_tops = [
                    float(b.pos[2]) + float(b.half_extents[2])
                    for b in self.blocks
                    if math.hypot(px - float(b.pos[0]), py - float(b.pos[1])) < 30.0
                ]
                if overlapping_tops:
                    pz = max(92.0, max(overlapping_tops) + 28.0)
        else:
            px, py, pz = (float(v) for v in pos_xyz)

        if tilt_deg is None:
            rx = float(self._rng.uniform(-14.0, 14.0))
            ry = float(self._rng.uniform(-14.0, 14.0))
            rz = float(self._rng.uniform(-25.0, 25.0))
        else:
            rx, ry, rz = (float(v) for v in tilt_deg)

        blk = RigidBlock(
            id=f"{mat_key}_{self._spawn_counter}",
            label=f"{spec['name']} ({int(spec['mass_g'])}g)",
            material=mat_key,
            size_mm=spec["size_mm"],
            mass_g=spec["mass_g"],
            color=spec["color"],
            pos=np.array([px, py, pz]),
            quat=_euler_xyz_quat(rx, ry, rz),
        )
        self.blocks.append(blk)
        return {"ok": True, "block_id": blk.id, "total": len(self.blocks)}

    def held_block(self) -> Optional[RigidBlock]:
        for b in self.blocks:
            if b.grasped:
                return b
        return None

    def held_mass_g(self) -> float:
        b = self.held_block()
        return float(b.mass_g) if b is not None else 0.0

    @classmethod
    def _jaw_gap_at_angle(cls, th7_deg: float) -> float:
        r = math.radians(th7_deg)
        c, s = math.cos(r), math.sin(r)
        j7x, _, _ = GEOM["J7_SERVO_POS"]
        mx, _, mz = cls.P_MOV_LOCAL
        x_mov_in_tool = j7x + (c * mx + s * mz)
        return max(4.0, float(cls.P_FIX_LOCAL[0] - x_mov_in_tool))

    @classmethod
    def _solve_jaw_stop_deg(cls, target_gap_mm: float) -> float:
        lo, hi = -42.0, 5.0
        for _ in range(14):
            mid = 0.5 * (lo + hi)
            if cls._jaw_gap_at_angle(mid) > target_gap_mm:
                lo = mid
            else:
                hi = mid
        return round(0.5 * (lo + hi), 2)

    @staticmethod
    def _block_corners(b: RigidBlock, R: np.ndarray) -> np.ndarray:
        hx, hy, hz = b.half_extents
        local = np.array([
            [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
            [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
        ], dtype=np.float64)
        return b.pos[None, :] + (local @ R.T)

    @staticmethod
    def _rotmat_to_rotvec(R: np.ndarray) -> np.ndarray:
        tr = max(-1.0, min(3.0, float(np.trace(R))))
        angle = math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0))))
        if angle < 1e-6:
            return np.zeros(3, dtype=np.float64)
        denom = 2.0 * math.sin(angle)
        if abs(denom) < 1e-8:
            return np.zeros(3, dtype=np.float64)
        axis = np.array([
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1],
        ], dtype=np.float64) / denom
        return axis * angle

    def _resolve_desk_and_bounds(self, b: RigidBlock) -> None:
        R = quat_to_rotmat(b.quat)
        corners = self._block_corners(b, R)
        pen = corners[corners[:, 2] < 0.0]
        if len(pen) > 0:
            min_z = float(np.min(pen[:, 2]))
            b.pos[2] += -min_z
            I_inv_w = R @ np.diag(b.inv_inertia_body) @ R.T
            jn_accum = np.zeros(len(pen), dtype=np.float64)
            for p_idx in range(2):
                for idx, c_pt in enumerate(pen):
                    r = np.array([c_pt[0] - b.pos[0], c_pt[1] - b.pos[1], c_pt[2] - (b.pos[2] + min_z)], dtype=np.float64)
                    v_c = b.vel + np.cross(b.omega, r)
                    v_n = float(v_c[2])
                    if v_n < 0.0:
                        rxn = np.array([r[1], -r[0], 0.0], dtype=np.float64)
                        ang_term = float(np.cross(I_inv_w @ rxn, r)[2])
                        denom = b.inv_mass + max(0.0, ang_term)
                        e = self.RESTITUTION if (p_idx == 0 and abs(v_n) > 120.0) else 0.0
                        j_n = -(1.0 + e) * v_n / max(1e-9, denom)
                        jn_accum[idx] += max(0.0, j_n)
                        imp_n = np.array([0.0, 0.0, j_n], dtype=np.float64)
                        b.vel += imp_n * b.inv_mass
                        b.omega += I_inv_w @ np.cross(r, imp_n)

            for idx, c_pt in enumerate(pen):
                if jn_accum[idx] <= 0.0:
                    continue
                r = np.array([c_pt[0] - b.pos[0], c_pt[1] - b.pos[1], c_pt[2] - (b.pos[2] + min_z)], dtype=np.float64)
                v_c2 = b.vel + np.cross(b.omega, r)
                v_t = np.array([v_c2[0], v_c2[1], 0.0], dtype=np.float64)
                vt_len = float(np.linalg.norm(v_t))
                if vt_len > 1e-4:
                    t_dir = v_t / vt_len
                    rxt = np.cross(r, t_dir)
                    denom_t = b.inv_mass + max(0.0, float(np.dot(np.cross(I_inv_w @ rxt, r), t_dir)))
                    j_t = -vt_len / max(1e-9, denom_t)
                    j_t_max = self.MU_TABLE * jn_accum[idx]
                    j_t = max(-j_t_max, min(j_t_max, j_t))
                    imp_t = j_t * t_dir
                    b.vel += imp_t * b.inv_mass
                    b.omega += I_inv_w @ np.cross(r, imp_t)

            if len(pen) >= 3 and abs(b.vel[2]) < 40.0:
                b.omega *= 0.85
                b.vel[0] *= 0.92
                b.vel[1] *= 0.92

        # Cylindrical robot base exclusion (R=76mm, Z < 56mm)
        half_max = float(np.max(b.half_extents))
        if b.pos[2] - half_max < self.BASE_COLLIDE_Z:
            r_xy = math.hypot(float(b.pos[0]), float(b.pos[1]))
            min_r = self.BASE_COLLIDE_R + float(max(b.half_extents[0], b.half_extents[1]))
            if r_xy < min_r:
                nx, ny = (b.pos[0] / r_xy, b.pos[1] / r_xy) if r_xy > 1e-4 else (1.0, 0.0)
                b.pos[0] = nx * min_r
                b.pos[1] = ny * min_r
                vn = float(b.vel[0] * nx + b.vel[1] * ny)
                if vn < 0.0:
                    b.vel[0] -= (1.0 + self.RESTITUTION) * vn * nx
                    b.vel[1] -= (1.0 + self.RESTITUTION) * vn * ny

        # Desk area clamp [-340, 340] mm
        for ax in (0, 1):
            lim = 340.0 - float(b.half_extents[ax])
            if b.pos[ax] > lim:
                b.pos[ax] = lim
                if b.vel[ax] > 0.0:
                    b.vel[ax] *= -0.3
            elif b.pos[ax] < -lim:
                b.pos[ax] = -lim
                if b.vel[ax] < 0.0:
                    b.vel[ax] *= -0.3

    def _resolve_block_pair(self, a: RigidBlock, b: RigidBlock) -> None:
        delta = b.pos - a.pos
        dist = float(np.linalg.norm(delta))
        if dist >= a.bound_radius + b.bound_radius:
            return

        Ra = quat_to_rotmat(a.quat)
        Rb = quat_to_rotmat(b.quat)
        axes = [Ra[:, 0], Ra[:, 1], Ra[:, 2], Rb[:, 0], Rb[:, 1], Rb[:, 2]]
        min_pen = 1e9
        best_axis = None
        for ax in axes:
            proj_a = float(np.sum(a.half_extents * np.abs(Ra.T @ ax)))
            proj_b = float(np.sum(b.half_extents * np.abs(Rb.T @ ax)))
            center_dist = abs(float(np.dot(delta, ax)))
            pen = proj_a + proj_b - center_dist
            if pen <= 0.0:
                return
            if pen < min_pen:
                min_pen = pen
                best_axis = ax if float(np.dot(delta, ax)) >= 0.0 else -ax

        if best_axis is None or min_pen <= 0.0:
            return

        a.sleeping = False
        b.sleeping = False
        a_grounded = float(best_axis[2]) > 0.7 and float(np.min(self._block_corners(a, Ra)[:, 2])) <= 0.25
        b_grounded = float(best_axis[2]) < -0.7 and float(np.min(self._block_corners(b, Rb)[:, 2])) <= 0.25
        wa = 0.0 if a_grounded else a.inv_mass
        wb = 0.0 if b_grounded else b.inv_mass
        inv_sum = wa + wb
        if inv_sum <= 1e-9:
            wa, wb = a.inv_mass, b.inv_mass
            inv_sum = wa + wb
        corr = min_pen / inv_sum
        a.pos -= best_axis * (corr * wa)
        b.pos += best_axis * (corr * wb)

        # Collect real overlapping corners (plus centroid fallback) for physically stable flat-face stacking
        contact_pts: List[np.ndarray] = []
        for c in self._block_corners(b, Rb):
            loc = Ra.T @ (c - a.pos)
            if np.all(np.abs(loc) <= a.half_extents + 0.6):
                contact_pts.append(c)
        for c in self._block_corners(a, Ra):
            loc = Rb.T @ (c - b.pos)
            if np.all(np.abs(loc) <= b.half_extents + 0.6):
                contact_pts.append(c)
        if not contact_pts:
            contact_pts.append(a.pos + best_axis * (float(np.sum(a.half_extents * np.abs(Ra.T @ best_axis))) - 0.5 * min_pen))

        Ia_inv = np.zeros((3, 3)) if a_grounded else (Ra @ np.diag(a.inv_inertia_body) @ Ra.T)
        Ib_inv = np.zeros((3, 3)) if b_grounded else (Rb @ np.diag(b.inv_inertia_body) @ Rb.T)

        jn_accum = np.zeros(len(contact_pts), dtype=np.float64)
        for p_idx in range(2):
            for idx, p_contact in enumerate(contact_pts):
                ra = p_contact - a.pos
                rb = p_contact - b.pos
                va = a.vel + np.cross(a.omega, ra)
                vb = b.vel + np.cross(b.omega, rb)
                v_rel = vb - va
                v_n = float(np.dot(v_rel, best_axis))
                if v_n < 0.0:
                    ang_a = np.cross(Ia_inv @ np.cross(ra, best_axis), ra)
                    ang_b = np.cross(Ib_inv @ np.cross(rb, best_axis), rb)
                    denom = inv_sum + max(0.0, float(np.dot(ang_a + ang_b, best_axis)))
                    e = self.RESTITUTION if (p_idx == 0 and abs(v_n) > 100.0) else 0.0
                    j_n = -(1.0 + e) * v_n / max(1e-9, denom)
                    jn_accum[idx] += max(0.0, j_n)
                    imp_n = j_n * best_axis
                    a.vel -= imp_n * wa
                    a.omega -= Ia_inv @ np.cross(ra, imp_n)
                    b.vel += imp_n * wb
                    b.omega += Ib_inv @ np.cross(rb, imp_n)

        for idx, p_contact in enumerate(contact_pts):
            if jn_accum[idx] <= 0.0:
                continue
            ra = p_contact - a.pos
            rb = p_contact - b.pos
            v_rel2 = (b.vel + np.cross(b.omega, rb)) - (a.vel + np.cross(a.omega, ra))
            v_t = v_rel2 - float(np.dot(v_rel2, best_axis)) * best_axis
            vt_len = float(np.linalg.norm(v_t))
            if vt_len > 1e-4:
                t_dir = v_t / vt_len
                ang_ta = np.cross(Ia_inv @ np.cross(ra, t_dir), ra)
                ang_tb = np.cross(Ib_inv @ np.cross(rb, t_dir), rb)
                denom_t = inv_sum + max(0.0, float(np.dot(ang_ta + ang_tb, t_dir)))
                j_t = -vt_len / max(1e-9, denom_t)
                j_t = max(-self.MU_BLOCK * jn_accum[idx], min(self.MU_BLOCK * jn_accum[idx], j_t))
                imp_t = j_t * t_dir
                a.vel -= imp_t * wa
                a.omega -= Ia_inv @ np.cross(ra, imp_t)
                b.vel += imp_t * wb
                b.omega += Ib_inv @ np.cross(rb, imp_t)

        if len(contact_pts) >= 3 and abs(float(np.dot(b.vel - a.vel, best_axis))) < 40.0:
            b.omega *= 0.85

    def _resolve_arm_nudging(self, b: RigidBlock, arm_spheres: List[Tuple[np.ndarray, float, np.ndarray]]) -> None:
        R = quat_to_rotmat(b.quat)
        for center, radius, s_vel in arm_spheres:
            rel = R.T @ (center - b.pos)
            clamped = np.clip(rel, -b.half_extents, b.half_extents)
            diff_loc = rel - clamped
            dist_sq = float(np.dot(diff_loc, diff_loc))
            if dist_sq >= radius * radius:
                continue
            b.sleeping = False
            dist = math.sqrt(max(1e-12, dist_sq))
            if dist > 1e-5:
                n_loc = diff_loc / dist
                n_world = -(R @ n_loc)  # Push block away from arm sphere
                pen = radius - dist
            else:
                n_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
                pen = radius * 0.5
            b.pos += n_world * pen
            v_rel = float(np.dot(b.vel - s_vel, n_world))
            if v_rel < 0.0:
                b.vel -= 1.15 * v_rel * n_world
                contact_r = (R @ clamped)
                I_inv_w = R @ np.diag(b.inv_inertia_body) @ R.T
                b.omega += I_inv_w @ np.cross(contact_r, -0.35 * v_rel * n_world / max(1e-4, b.inv_mass))

    def step(
        self,
        dt: float,
        fk: Dict[str, Any],
        angles_deg: List[float],
        goal_angles_deg: List[float],
        tool: str,
        torque_enabled: bool,
    ) -> Dict[str, Any]:
        if not self.enabled or dt <= 0.0:
            return {"held_mass_g": 0.0, "jaw_stop_deg": None, "grip_squeeze_pct": 0.0}

        T_tool = np.array(fk["joint_frames"]["tool"], dtype=np.float64)
        T_j7 = np.array(fk["joint_frames"]["j7"], dtype=np.float64)
        R_tool = T_tool[:3, :3]
        p_tool = T_tool[:3, 3]
        R_tool_T = R_tool.T

        # Estimate true tool linear & angular velocity from previous tick
        had_prev = self._prev_T_tool is not None
        v_tool = np.zeros(3, dtype=np.float64)
        omega_tool = np.zeros(3, dtype=np.float64)
        if self._prev_T_tool is not None:
            v_tool = (p_tool - self._prev_T_tool[:3, 3]) / dt
            v_norm = float(np.linalg.norm(v_tool))
            if v_norm > 800.0:
                v_tool = v_tool * (800.0 / v_norm)
            dR = R_tool @ self._prev_T_tool[:3, :3].T
            omega_tool = self._rotmat_to_rotvec(dR) / dt
            o_norm = float(np.linalg.norm(omega_tool))
            if o_norm > 8.0:
                omega_tool = omega_tool * (8.0 / o_norm)
        self._prev_T_tool = T_tool.copy()

        for b in self.blocks:
            if b.release_cooldown_s > 0.0:
                b.release_cooldown_s = max(0.0, b.release_cooldown_s - dt)

        # Idle short-circuit: skip 8x NumPy substeps when all blocks sleep & arm is stationary/clear
        if (
            had_prev
            and not self.last_desk_contact.get("active", False)
            and self.held_block() is None
            and all(b.sleeping and b.release_cooldown_s <= 0.0 for b in self.blocks)
            and float(np.linalg.norm(v_tool)) < 0.8
            and float(np.linalg.norm(omega_tool)) < 0.02
            and abs(float(goal_angles_deg[6]) - float(angles_deg[6])) < 0.05
        ):
            jxyz_q = fk["joints_xyz"]
            check_pts = (
                p_tool,
                np.array(jxyz_q["tip"], dtype=np.float64),
                np.array(jxyz_q["j5"], dtype=np.float64),
                np.array(jxyz_q["j3"], dtype=np.float64),
            )
            near = False
            for b in self.blocks:
                lim = b.bound_radius + 32.0
                for pt in check_pts:
                    if float(np.linalg.norm(b.pos - pt)) < lim:
                        near = True
                        break
                if near:
                    break
            if not near:
                self.idle_skipped_steps += 1
                return {"held_mass_g": 0.0, "jaw_stop_deg": None, "grip_squeeze_pct": 0.0}

        # Moving jaw face midpoint expressed in T_tool local coords
        p_mov_world = (T_j7 @ np.append(self.P_MOV_LOCAL, 1.0))[:3]
        p_mov_in_tool = R_tool_T @ (p_mov_world - p_tool)
        gap_mm = max(4.0, float(self.P_FIX_LOCAL[0] - p_mov_in_tool[0]))
        gap_goal = self._jaw_gap_at_angle(float(goal_angles_deg[6]))

        jaw_stop_deg: Optional[float] = None
        grip_squeeze_pct: float = 0.0

        max_open_gap = self._jaw_gap_at_angle(-40.0)

        # 1. Hold / Release currently grasped block
        held = self.held_block()
        if held is not None:
            R_blk = quat_to_rotmat(held.quat)
            R_loc = R_tool_T @ R_blk
            span_x = float(sum(held.size_mm[k] * abs(R_loc[0, k]) for k in range(3)))
            effective_span = min(span_x, max_open_gap - 3.5)
            jaw_stop_hold = max(-33.5, self._solve_jaw_stop_deg(max(4.5, effective_span - 0.5)))
            goal_opening = (
                (float(goal_angles_deg[6]) < float(angles_deg[6]) - 0.8 and gap_goal > effective_span + 1.0)
                or (float(goal_angles_deg[6]) < jaw_stop_hold - 2.2)
            )
            wide_open_release = (float(angles_deg[6]) <= -35.0) or (float(goal_angles_deg[6]) <= -36.0)
            if (not torque_enabled) or (tool != "gripper") or (gap_mm > effective_span + 2.5) or goal_opening or wide_open_release:
                held.grasped = False
                held.grasp_rel_pos = None
                held.grasp_rel_rot = None
                held.sleeping = False
                held.release_cooldown_s = 0.65
                held.vel = v_tool + np.cross(omega_tool, held.pos - p_tool)
                v_n = float(np.linalg.norm(held.vel))
                if v_n > 800.0:
                    held.vel = held.vel * (800.0 / v_n)
                held.omega = omega_tool.copy()
                held = None
            else:
                assert held.grasp_rel_pos is not None and held.grasp_rel_rot is not None
                held.pos = p_tool + R_tool @ held.grasp_rel_pos
                R_new = R_tool @ held.grasp_rel_rot
                held.quat = rotmat_to_quat(R_new)
                held.vel.fill(0.0)
                held.omega.fill(0.0)
                held.sleeping = False
                # Keep grasped block above desk plane Z=0
                corners = self._block_corners(held, R_new)
                min_z = float(np.min(corners[:, 2]))
                if min_z < 0.0:
                    held.pos[2] += -min_z
                jaw_stop_deg = jaw_stop_hold
                over_close = max(0.0, float(goal_angles_deg[6]) - jaw_stop_deg)
                grip_squeeze_pct = round(min(85.0, 15.0 + over_close * 4.5), 1)

        # 2. Check new grasp candidate if gripper is free & active
        if (
            held is None
            and tool == "gripper"
            and torque_enabled
            and float(angles_deg[6]) > -35.0
            and float(goal_angles_deg[6]) > -35.0
        ):
            for b in self.blocks:
                if b.release_cooldown_s > 0.0:
                    continue
                p_loc = R_tool_T @ (b.pos - p_tool)
                R_loc = R_tool_T @ quat_to_rotmat(b.quat)
                span_x = float(sum(b.size_mm[k] * abs(R_loc[0, k]) for k in range(3)))
                effective_span = min(span_x, max_open_gap - 3.5)
                in_x = (p_mov_in_tool[0] - 4.0) <= p_loc[0] <= (self.P_FIX_LOCAL[0] + 4.0)
                in_y = abs(float(p_loc[1])) <= (b.size_mm[1] * 0.5 + 9.0)
                in_z = 62.0 <= float(p_loc[2]) <= 108.0
                actively_closing = float(goal_angles_deg[6]) > float(angles_deg[6]) + 0.15
                tight_static_fit = (abs(float(goal_angles_deg[6]) - float(angles_deg[6])) <= 0.15) and (gap_mm <= effective_span + 0.5)
                closing_or_fit = actively_closing or tight_static_fit
                if in_x and in_y and in_z and gap_mm <= effective_span + 1.6 and closing_or_fit:
                    b.grasped = True
                    b.sleeping = False
                    for other in self.blocks:
                        if other is not b:
                            other.sleeping = False
                    mid_x = 0.5 * (float(p_mov_in_tool[0]) + float(self.P_FIX_LOCAL[0]))
                    p_loc[0] = max(float(p_mov_in_tool[0]) + span_x * 0.5, min(float(self.P_FIX_LOCAL[0]) - span_x * 0.5, mid_x))
                    b.grasp_rel_pos = p_loc.copy()
                    b.grasp_rel_rot = R_loc.copy()
                    b.pos = p_tool + R_tool @ b.grasp_rel_pos
                    b.vel.fill(0.0)
                    b.omega.fill(0.0)
                    held = b
                    jaw_stop_deg = max(-33.5, self._solve_jaw_stop_deg(max(4.5, effective_span - 0.5)))
                    over_close = max(0.0, float(goal_angles_deg[6]) - jaw_stop_deg)
                    grip_squeeze_pct = round(min(85.0, 15.0 + over_close * 4.5), 1)
                    break

        # 3. Build arm collision spheres for nudging free blocks
        jxyz = fk["joints_xyz"]
        p_fix_tip = p_tool + R_tool @ np.array([17.5, 0.0, 92.0], dtype=np.float64)
        p_mov_tip = (T_j7 @ np.array([9.0, 0.0, 40.0, 1.0], dtype=np.float64))[:3]
        p_palm = p_tool + R_tool @ np.array([-4.0, 0.0, 46.0], dtype=np.float64)
        p_j5 = np.array(jxyz["j5"], dtype=np.float64)
        p_j3 = np.array(jxyz["j3"], dtype=np.float64)
        cur_pts = [p_palm, p_fix_tip, p_mov_tip, p_j5, p_j3]
        radii = [18.0, 4.5, 4.5, 20.0, 20.0]
        arm_spheres: List[Tuple[np.ndarray, float, np.ndarray]] = []
        for idx, pt in enumerate(cur_pts):
            if self._prev_arm_pts is not None and idx < len(self._prev_arm_pts):
                sv = (pt - self._prev_arm_pts[idx]) / dt
                sn = float(np.linalg.norm(sv))
                if sn > 800.0:
                    sv = sv * (800.0 / sn)
            else:
                sv = np.zeros(3, dtype=np.float64)
            arm_spheres.append((pt, radii[idx], sv))
        self._prev_arm_pts = [p.copy() for p in cur_pts]

        # 4. Sub-stepped rigid-body integration & collisions
        sub_dt = dt / float(self.SUBSTEPS)
        lin_damp = max(0.0, 1.0 - 0.35 * sub_dt)
        ang_damp = max(0.0, 1.0 - 1.2 * sub_dt)
        free_blocks = [b for b in self.blocks if not b.grasped]

        for _ in range(self.SUBSTEPS):
            for b in free_blocks:
                if b.sleeping:
                    continue
                b.vel[2] += self.G_MM_S2 * sub_dt
                b.vel *= lin_damp
                b.omega *= ang_damp
                b.pos += b.vel * sub_dt
                w_quat = np.array([0.0, b.omega[0], b.omega[1], b.omega[2]], dtype=np.float64)
                b.quat = quat_norm(b.quat + 0.5 * sub_dt * quat_mul(w_quat, b.quat))

            for i in range(len(free_blocks)):
                for j in range(i + 1, len(free_blocks)):
                    if not (free_blocks[i].sleeping and free_blocks[j].sleeping):
                        self._resolve_block_pair(free_blocks[i], free_blocks[j])

            for b in free_blocks:
                if b.release_cooldown_s <= 0.0:
                    self._resolve_arm_nudging(b, arm_spheres)

            # Resolve desk & boundary contact LAST so stacked bottom blocks are never pushed underground
            for b in free_blocks:
                if not b.sleeping:
                    self._resolve_desk_and_bounds(b)

        # 5. Sleep check after substeps (only sleep when >= 3 corners rest stably on desk)
        for b in free_blocks:
            R = quat_to_rotmat(b.quat)
            corners_z = self._block_corners(b, R)[:, 2]
            min_z = float(np.min(corners_z))
            if (
                min_z <= 0.6
                and int(np.sum(corners_z <= 1.2)) >= 3
                and float(np.linalg.norm(b.vel)) < 6.0
                and float(np.linalg.norm(b.omega)) < 0.12
            ):
                b.vel.fill(0.0)
                b.omega.fill(0.0)
                b.sleeping = True

        return {
            "held_mass_g": float(held.mass_g) if held is not None else 0.0,
            "jaw_stop_deg": jaw_stop_deg,
            "grip_squeeze_pct": grip_squeeze_pct,
        }

    def resolve_arm_desk_step(
        self,
        dt: float,
        current_angles_deg: List[float],
        goal_angles_deg: List[float],
        tool: str = "gripper",
        torque_enabled: bool = True,
        pen_protrusion_mm: float = 28.0,
        extra_push_mm: float = 0.0,
    ) -> Dict[str, Any]:
        """Project penetrating arm joints onto Z=0 desk and compute normal/friction reaction."""
        if not self.enabled or dt <= 0.0:
            self._prev_contact_xy = None
            self._prev_min_clearance_mm = 999.0
            self.last_desk_contact = self._empty_desk_contact()
            return {
                "collided": False,
                "resolved_angles": list(current_angles_deg),
                "joint_load_boost": [0.0] * 7,
                "contact": dict(self.last_desk_contact),
                "friction_drag_scale": 1.0,
                "impact": False,
            }

        q_proj = list(current_angles_deg)
        fk_cur = forward_kinematics(q_proj, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
        ev_cur = evaluate_arm_desk_contacts(fk_cur, tool=tool, pen_protrusion_mm=pen_protrusion_mm)

        raw_pen = float(ev_cur["pen_mm"])
        min_clear = float(ev_cur["min_clearance_mm"])
        was_active = bool(self.last_desk_contact.get("active", False))
        v_down = max(0.0, (self._prev_min_clearance_mm - min_clear) / dt) if self._prev_min_clearance_mm < 900.0 else 0.0
        self._prev_min_clearance_mm = min_clear

        grazing_push = (min_clear <= 0.45) and (extra_push_mm > 0.05)
        in_contact = (raw_pen > 0.0) or grazing_push

        if raw_pen > 0.0:
            eps = 0.25
            for _ in range(6):
                fk_p = forward_kinematics(q_proj, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
                ev_p = evaluate_arm_desk_contacts(fk_p, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
                pen_p = float(ev_p["pen_mm"])
                if pen_p <= 0.05:
                    break
                part_name = ev_p["part"]
                base_spheres = dict((n, (c, r)) for n, c, r in _arm_desk_spheres(fk_p, tool=tool, pen_protrusion_mm=pen_protrusion_mm))
                if part_name not in base_spheres:
                    break
                bc, br = base_spheres[part_name]
                z0 = float(bc[2]) - br

                grad = [0.0, 0.0, 0.0]
                pitch_joints = (1, 2, 4)
                for gi, j_idx in enumerate(pitch_joints):
                    q_eps = list(q_proj)
                    q_eps[j_idx] += eps
                    fk_e = forward_kinematics(q_eps, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
                    sp_e = dict((n, (c, r)) for n, c, r in _arm_desk_spheres(fk_e, tool=tool, pen_protrusion_mm=pen_protrusion_mm))
                    if part_name in sp_e:
                        ec, er = sp_e[part_name]
                        grad[gi] = ((float(ec[2]) - er) - z0) / eps

                g_norm2 = sum(g * g for g in grad)
                if g_norm2 < 1e-6:
                    break
                lift = pen_p + 0.02
                for gi, j_idx in enumerate(pitch_joints):
                    dq = max(-12.0, min(12.0, lift * grad[gi] / (g_norm2 + 1e-4)))
                    q_proj[j_idx] += dq
                q_proj = clamp_joints(q_proj)

            fk_after = forward_kinematics(q_proj, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
            ev_after = evaluate_arm_desk_contacts(fk_after, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
            final_pen = float(ev_after["pen_mm"])
            contact_xyz = ev_after["contact_xyz"] if ev_after["part"] else ev_cur["contact_xyz"]
            contact_part = ev_after["part"] or ev_cur["part"]
        else:
            final_pen = raw_pen
            contact_xyz = ev_cur["contact_xyz"]
            contact_part = ev_cur["part"]

        if not in_contact:
            self._prev_contact_xy = None
            self.last_desk_contact = self._empty_desk_contact()
            return {
                "collided": False,
                "resolved_angles": list(current_angles_deg),
                "joint_load_boost": [0.0] * 7,
                "contact": dict(self.last_desk_contact),
                "friction_drag_scale": 1.0,
                "impact": False,
            }

        fk_goal = forward_kinematics(goal_angles_deg, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
        ev_goal = evaluate_arm_desk_contacts(fk_goal, tool=tool, pen_protrusion_mm=pen_protrusion_mm)
        goal_pen = float(ev_goal["pen_mm"])

        squeeze_mm = max(0.0, raw_pen + min(24.0, 0.35 * goal_pen) + min(22.0, float(extra_push_mm)))
        raw_normal = max(0.5, 2.6 * squeeze_mm + 0.035 * v_down)
        normal_force_n = min(45.0, raw_normal if torque_enabled else max(0.4, 0.35 * raw_normal))

        cx, cy = float(contact_xyz[0]), float(contact_xyz[1])
        if was_active and self._prev_contact_xy is not None:
            vt_mm_s = math.hypot(cx - self._prev_contact_xy[0], cy - self._prev_contact_xy[1]) / dt
        else:
            vt_mm_s = 0.0
        self._prev_contact_xy = (cx, cy)

        mu_eff = self.MU_TABLE * min(1.0, vt_mm_s / 15.0)
        friction_force_n = min(30.0, mu_eff * normal_force_n)
        total_force_n = math.hypot(normal_force_n, friction_force_n)
        drag_scale = max(0.32, 1.0 - 0.030 * normal_force_n) if torque_enabled else 1.0

        if torque_enabled:
            base_boost = min(82.0, normal_force_n * 2.25 + friction_force_n * 1.1)
            load_boost = [
                round(min(60.0, friction_force_n * 2.2), 1),
                round(min(85.0, base_boost), 1),
                round(min(80.0, base_boost * 0.85), 1),
                round(min(30.0, friction_force_n * 0.8), 1),
                round(min(75.0, base_boost * 0.72), 1),
                round(min(25.0, friction_force_n * 0.6), 1),
                0.0,
            ]
        else:
            load_boost = [0.0] * 7

        impact = (not was_active and normal_force_n >= 1.0) or (v_down > 45.0)
        contact = {
            "active": True,
            "part": contact_part or "tip",
            "pos": [round(cx, 2), round(cy, 2), DESK_BOUNDS["z_top"]],
            "penetration_mm": round(final_pen, 3),
            "squeeze_mm": round(squeeze_mm, 2),
            "normal_force_n": round(normal_force_n, 2),
            "friction_force_n": round(friction_force_n, 2),
            "total_force_n": round(total_force_n, 2),
            "impact": bool(impact),
        }
        self.last_desk_contact = contact
        return {
            "collided": raw_pen > 0.0,
            "resolved_angles": q_proj if raw_pen > 0.0 else list(current_angles_deg),
            "joint_load_boost": load_boost,
            "contact": contact,
            "friction_drag_scale": round(drag_scale, 3),
            "impact": bool(impact),
        }

    def get_state_payload(self, active: Optional[bool] = None) -> Dict[str, Any]:
        is_enabled = self.enabled if active is None else bool(active)
        held = self.held_block() if is_enabled else None
        return {
            "enabled": is_enabled,
            "held_mass_g": round(float(held.mass_g), 1) if held is not None else 0.0,
            "held_block_id": held.id if held is not None else None,
            "held_label": held.label if held is not None else None,
            "drop_zone": self.drop_zone,
            "desk_bounds": DESK_BOUNDS,
            "desk_contact": dict(self.last_desk_contact) if is_enabled else self._empty_desk_contact(),
            "blocks": [
                {
                    "id": b.id,
                    "label": b.label,
                    "material": b.material,
                    "size_mm": [round(float(v), 1) for v in b.size_mm],
                    "mass_g": round(float(b.mass_g), 1),
                    "color": b.color,
                    "pos": [round(float(v), 2) for v in b.pos],
                    "quat": [round(float(v), 4) for v in b.quat],
                    "grasped": bool(b.grasped),
                }
                for b in self.blocks
            ],
        }
