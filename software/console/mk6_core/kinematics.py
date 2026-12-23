"""Exact V3.4 6-DOF Forward/Inverse Kinematics & Shoulder Static Torque Estimator."""

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple
import numpy as np

from .config import GEOM, JOINT_LIMITS


def mat4_trans(x: float, y: float, z: float) -> np.ndarray:
    M = np.eye(4, dtype=np.float64)
    M[0, 3], M[1, 3], M[2, 3] = x, y, z
    return M


def mat4_rot_x(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    M = np.eye(4, dtype=np.float64)
    M[1, 1], M[1, 2] = c, -s
    M[2, 1], M[2, 2] = s, c
    return M


def mat4_rot_y(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    M = np.eye(4, dtype=np.float64)
    M[0, 0], M[0, 2] = c, s
    M[2, 0], M[2, 2] = -s, c
    return M


def mat4_rot_z(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    M = np.eye(4, dtype=np.float64)
    M[0, 0], M[0, 1] = c, -s
    M[1, 0], M[1, 1] = s, c
    return M


def tool_tip_offset(tool: str = "gripper", pen_protrusion_mm: float = 28.0) -> Tuple[float, float, float]:
    if tool == "pen":
        return (0.0, 0.0, GEOM["PEN_BODY_LEN"] + float(pen_protrusion_mm))
    return GEOM["GRIPPER_TIP_LOCAL"]


def forward_kinematics(
    angles_deg: List[float],
    tool: str = "gripper",
    pen_protrusion_mm: float = 28.0,
) -> Dict[str, Any]:
    """Compute exact 4x4 transforms, world joint points, servo centers, and tool tip pose."""
    th = [float(a) for a in angles_deg[:7]]
    while len(th) < 7:
        th.append(0.0)
    th1, th2, th3, th4, th5, th6, th7 = th

    # Servo local transforms identical to generate_mk6_cad.py
    servo_y_horn_act = 18.625
    t_s1 = mat4_trans(0.0, 0.0, 52.00 - servo_y_horn_act) @ mat4_rot_z(-90.0) @ mat4_rot_x(90.0)
    t_s2_loc = mat4_trans(0.0, 0.0, GEOM["J2_LOCAL_Z"])
    t_s3_loc = mat4_trans(0.0, 0.0, GEOM["L_UPPER"])
    t_s4_loc = mat4_trans(0.0, 0.0, 59.5 - servo_y_horn_act) @ mat4_rot_z(90.0) @ mat4_rot_x(90.0)
    t_s5_loc = mat4_trans(0.0, 0.0, GEOM["L_FOREARM_B"])
    t_s6_loc = mat4_trans(0.0, 0.0, 59.5 - servo_y_horn_act) @ mat4_rot_z(90.0) @ mat4_rot_x(90.0)
    t_s7_loc = mat4_trans(*GEOM["J7_SERVO_POS"])

    t_j1 = mat4_trans(0.0, 0.0, GEOM["Z_J1"]) @ mat4_rot_z(th1)
    t_j2 = t_j1 @ mat4_trans(0.0, 0.0, GEOM["J2_LOCAL_Z"]) @ mat4_rot_y(th2)
    t_j3 = t_j2 @ mat4_trans(0.0, 0.0, GEOM["L_UPPER"]) @ mat4_rot_y(th3)
    t_j4 = t_j3 @ mat4_trans(0.0, 0.0, GEOM["J4_FLANGE_Z"]) @ mat4_rot_z(th4)
    t_j5 = t_j4 @ mat4_trans(0.0, 0.0, GEOM["L_FOREARM_B"]) @ mat4_rot_y(th5)
    t_j6 = t_j5 @ mat4_trans(0.0, 0.0, GEOM["J6_FLANGE_Z"]) @ mat4_rot_z(th6)
    t_tool = t_j6 @ mat4_trans(0.0, 0.0, GEOM["TOOL_OFFSET_Z"])
    t_j7 = t_tool @ mat4_trans(*GEOM["J7_SERVO_POS"]) @ mat4_rot_y(th7)

    tip_off = tool_tip_offset(tool, pen_protrusion_mm)
    t_tip = t_tool @ mat4_trans(*tip_off)

    servo_mats = {
        "ID_1": t_s1,
        "ID_2": t_j1 @ t_s2_loc,
        "ID_3": t_j2 @ t_s3_loc,
        "ID_4": t_j3 @ t_s4_loc,
        "ID_5": t_j4 @ t_s5_loc,
        "ID_6": t_j5 @ t_s6_loc,
        "ID_7": t_tool @ t_s7_loc,
    }

    z_dir = t_tip[:3, 2]
    pitch_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(z_dir[2])))))

    # Roll relative to horizontal plane projection around tool Z
    return {
        "T_end": [[round(float(v), 5) for v in row] for row in t_tip],
        "tip_xyz": [round(float(v), 3) for v in t_tip[:3, 3]],
        "tool_z_dir": [round(float(v), 5) for v in z_dir],
        "pitch_deg": round(pitch_deg, 2),
        "joints_xyz": {
            "base": [0.0, 0.0, 0.0],
            "j1": [round(float(v), 2) for v in t_j1[:3, 3]],
            "j2": [round(float(v), 2) for v in t_j2[:3, 3]],
            "j3": [round(float(v), 2) for v in t_j3[:3, 3]],
            "j4": [round(float(v), 2) for v in t_j4[:3, 3]],
            "j5": [round(float(v), 2) for v in t_j5[:3, 3]],
            "j6": [round(float(v), 2) for v in t_j6[:3, 3]],
            "tool": [round(float(v), 2) for v in t_tool[:3, 3]],
            "tip": [round(float(v), 2) for v in t_tip[:3, 3]],
        },
        "joint_frames": {
            "j1": t_j1.tolist(),
            "j2": t_j2.tolist(),
            "j3": t_j3.tolist(),
            "j4": t_j4.tolist(),
            "j5": t_j5.tolist(),
            "j6": t_j6.tolist(),
            "tool": t_tool.tolist(),
            "j7": t_j7.tolist(),
            "tip": t_tip.tolist(),
        },
        "servo_centers": {
            k: [round(float(v), 2) for v in m[:3, 3]]
            for k, m in servo_mats.items()
        },
    }


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def _in_limits(angles6: List[float]) -> bool:
    for i in range(6):
        lo, hi = JOINT_LIMITS[i]
        if angles6[i] < lo - 1e-3 or angles6[i] > hi + 1e-3:
            return False
    return True


def _check_desk_and_base_safety(fk: Dict[str, Any]) -> Tuple[bool, str]:
    pts = fk["joints_xyz"]
    for name in ("j3", "j4", "j5", "j6", "tool", "tip"):
        px, py, pz = pts[name]
        min_z = -2.5 if name == "tip" else 8.0
        if pz < min_z:
            return False, f"部位 {name} 低于桌面安全高度 (Z={pz:.1f}mm)"
        r_xy = math.hypot(px, py)
        if pz < 56.0 and r_xy < 84.0:
            return False, f"部位 {name} 可能碰撞底座 (R={r_xy:.1f}mm, Z={pz:.1f}mm)"
    return True, "OK"


def _analytical_ik_candidates(
    x: float,
    y: float,
    z: float,
    pitch_deg: float,
    roll_deg: float,
    tool: str,
    pen_protrusion_mm: float,
) -> List[List[float]]:
    x_off, y_off, z_off = tool_tip_offset(tool, pen_protrusion_mm)
    l5_z = GEOM["L_WRIST_BASE"] + z_off
    phi = math.radians(pitch_deg)
    th6 = _wrap_deg(roll_deg)

    # Account for radial gripper XY-offset under wrist rotation th6
    c6, s6 = math.cos(math.radians(th6)), math.sin(math.radians(th6))
    u_x = x_off * c6 - y_off * s6
    u_y = x_off * s6 + y_off * c6
    r_target = math.hypot(x, y)
    if r_target <= abs(u_y) + 1e-4:
        return []

    x1_tip = math.sqrt(max(0.0, r_target * r_target - u_y * u_y))
    th1 = _wrap_deg(math.degrees(math.atan2(y, x) - math.atan2(u_y, x1_tip)))

    # Wrist J5 position in J1 vertical plane
    dx = x1_tip - (l5_z * math.sin(phi) + u_x * math.cos(phi))
    dz = z - (l5_z * math.cos(phi) - u_x * math.sin(phi)) - GEOM["D1"]

    l1 = GEOM["L_UPPER"]
    l2 = GEOM["L_FOREARM"]
    d2 = dx * dx + dz * dz
    cos_th3 = (d2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if cos_th3 < -1.0001 or cos_th3 > 1.0001:
        return []
    cos_th3 = max(-1.0, min(1.0, cos_th3))

    cands = []
    # Prefer elbow-up (th3 >= 0) first, fallback to elbow-down
    for sign_elbow in (1.0, -1.0):
        sin_th3 = sign_elbow * math.sqrt(max(0.0, 1.0 - cos_th3 * cos_th3))
        th3 = math.degrees(math.atan2(sin_th3, cos_th3))
        a = l1 + l2 * cos_th3
        b = l2 * sin_th3
        th2 = _wrap_deg(math.degrees(math.atan2(dx, dz) - math.atan2(b, a)))
        th5 = _wrap_deg(pitch_deg - th2 - th3)
        cands.append([th1, th2, th3, 0.0, th5, th6])
    return cands


def _numeric_dls_refine(
    q_init6: List[float],
    target_pos: np.ndarray,
    target_z_dir: np.ndarray,
    j4_fixed: float,
    tool: str,
    pen_protrusion_mm: float,
) -> List[float]:
    """Damped Least Squares polish for non-zero J4 or near-boundary refinement."""
    q = np.array(q_init6, dtype=np.float64)
    q[3] = j4_fixed
    active_idx = [0, 1, 2, 4, 5] if abs(j4_fixed) > 1e-4 else [0, 1, 2, 4]
    eps = 1e-3
    lam = 0.25

    for _ in range(36):
        fk = forward_kinematics(q.tolist() + [0.0], tool, pen_protrusion_mm)
        p = np.array(fk["tip_xyz"], dtype=np.float64)
        zdir = np.array(fk["tool_z_dir"], dtype=np.float64)
        e_pos = target_pos - p
        e_ori = np.cross(zdir, target_z_dir) * 45.0
        err = np.concatenate([e_pos, e_ori])
        if np.linalg.norm(e_pos) < 0.02 and np.linalg.norm(e_ori) < 0.02:
            break

        J = np.zeros((6, len(active_idx)), dtype=np.float64)
        for col, j_idx in enumerate(active_idx):
            qp = q.copy()
            qp[j_idx] += eps
            fkp = forward_kinematics(qp.tolist() + [0.0], tool, pen_protrusion_mm)
            pp = np.array(fkp["tip_xyz"], dtype=np.float64)
            zp = np.array(fkp["tool_z_dir"], dtype=np.float64)
            J[:3, col] = (pp - p) / eps
            J[3:, col] = np.cross(zdir, zp) * 45.0 / eps

        dq = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), err)
        dq = np.clip(dq, -8.0, 8.0)
        for col, j_idx in enumerate(active_idx):
            lo, hi = JOINT_LIMITS[j_idx]
            q[j_idx] = max(lo, min(hi, q[j_idx] + dq[col]))
    return q.tolist()


def solve_ik(
    x: float,
    y: float,
    z: float,
    pitch_deg: float = 180.0,
    roll_deg: float = 0.0,
    j4_deg: float = 0.0,
    tool: str = "gripper",
    pen_protrusion_mm: float = 28.0,
    current_angles: Optional[List[float]] = None,
) -> Dict[str, Any]:
    """Solve 6-DOF IK with joint limits, base/desk safety, and minimal motion selection."""
    j7 = float(current_angles[6]) if (current_angles and len(current_angles) >= 7) else 0.0
    seeds = _analytical_ik_candidates(x, y, z, pitch_deg, roll_deg, tool, pen_protrusion_mm)

    if not seeds and abs(j4_deg) < 1e-3:
        return {"ok": False, "angles_deg": [], "error_mm": 999.0, "reason": "目标超出臂展范围"}

    if abs(j4_deg) >= 1e-3:
        base_seed = seeds[0] if seeds else (list(current_angles[:6]) if current_angles else [0, 20, 60, j4_deg, 60, 0])
        phi = math.radians(pitch_deg)
        yaw = math.atan2(y, x)
        target_z = np.array([math.sin(phi) * math.cos(yaw), math.sin(phi) * math.sin(yaw), math.cos(phi)])
        seeds = [_numeric_dls_refine(base_seed, np.array([x, y, z]), target_z, j4_deg, tool, pen_protrusion_mm)]

    valid = []
    reasons: List[str] = []
    for c in seeds:
        c = [max(JOINT_LIMITS[i][0], min(JOINT_LIMITS[i][1], c[i])) if abs(c[i] - max(JOINT_LIMITS[i][0], min(JOINT_LIMITS[i][1], c[i]))) < 0.05 else c[i] for i in range(6)]
        if not _in_limits(c):
            for i in range(6):
                lo, hi = JOINT_LIMITS[i]
                if c[i] < lo or c[i] > hi:
                    reasons.append(f"J{i+1} 角度 {c[i]:.1f}° 超出限位 [{lo:.0f}°, {hi:.0f}°]")
                    break
            continue

        fk = forward_kinematics(c + [j7], tool, pen_protrusion_mm)
        err_mm = float(np.linalg.norm(np.array(fk["tip_xyz"]) - np.array([x, y, z])))
        if err_mm > 1.5:
            reasons.append(f"末端位置误差过大 ({err_mm:.2f}mm)")
            continue

        safe, why = _check_desk_and_base_safety(fk)
        if not safe:
            reasons.append(why)
            continue

        dist_cost = 0.0
        if current_angles:
            dist_cost = sum(abs(c[i] - float(current_angles[i])) for i in range(6))
        # Slightly prefer elbow-up (th3 >= 0) when costs are comparable
        elbow_bias = 0.0 if c[2] >= 0.0 else 120.0
        valid.append((dist_cost + elbow_bias, err_mm, c))

    if not valid:
        return {"ok": False, "angles_deg": [], "error_mm": 999.0, "reason": reasons[0] if reasons else "关节超出安全限位"}

    valid.sort(key=lambda item: item[0])
    _, best_err, best6 = valid[0]
    best7 = [round(a, 3) for a in best6] + [round(j7, 3)]
    return {"ok": True, "angles_deg": best7, "error_mm": round(best_err, 4), "reason": "OK"}


def estimate_j2_torque_kgcm(angles_deg: List[float], payload_g: float = 0.0) -> float:
    """
    Approximate static gravity holding torque (kg·cm) on J2 shoulder servo (ID 2).
    Component masses (g) & CoM approximate the 7x 65g ST3215 servos + 3D printed links.
    """
    th2, th3, th5 = math.radians(angles_deg[1]), math.radians(angles_deg[2]), math.radians(angles_deg[4])
    p23 = th2 + th3
    p235 = th2 + th3 + th5

    # Horizontal lever arms from J2 pivot (cm)
    r_upper_arm = 5.6 * math.sin(th2)
    r_j3_servo = 11.2 * math.sin(th2)
    r_j4_servo = 11.2 * math.sin(th2) + 4.1 * math.sin(p23)
    r_j5_servo = 11.2 * math.sin(th2) + 12.36 * math.sin(p23)
    r_j6_servo = r_j5_servo + 4.1 * math.sin(p235)
    r_tool = r_j5_servo + 12.0 * math.sin(p235)

    torque = (
        0.045 * abs(r_upper_arm)
        + 0.068 * abs(r_j3_servo)
        + 0.085 * abs(r_j4_servo)
        + 0.075 * abs(r_j5_servo)
        + 0.080 * abs(r_j6_servo)
        + (0.105 + payload_g / 1000.0) * abs(r_tool)
    )
    return round(abs(torque), 2)


def detect_active_chain(online_mask: Optional[Sequence[bool]] = None) -> Dict[str, Any]:
    """Select the effective controlled tip and active joints based on which servos are online."""
    if online_mask is None:
        mask = [True] * 6
    else:
        mask = [bool(online_mask[i]) if i < len(online_mask) else False for i in range(6)]

    if mask[4] or mask[5]:
        tip_key = "tip"
        max_idx = 5
        tip_label = "末端夹爪/笔尖"
        safety_keys: Tuple[str, ...] = ("j3", "j4", "j5", "j6", "tool", "tip")
    elif mask[2] or mask[3]:
        tip_key = "j5"
        max_idx = 3
        tip_label = "小臂前端"
        safety_keys = ("j3", "j4", "j5")
    elif mask[1]:
        tip_key = "j3"
        max_idx = 1
        tip_label = "大臂肘端"
        safety_keys = ("j3",)
    else:
        tip_key = "j2"
        max_idx = 0
        tip_label = "底座转盘"
        safety_keys = ()

    active_indices = [i for i in range(max_idx + 1) if mask[i]]
    return {
        "mask": mask,
        "tip_key": tip_key,
        "max_idx": max_idx,
        "tip_label": tip_label,
        "active_indices": active_indices,
        "active_ids": [i + 1 for i in active_indices],
        "safety_keys": safety_keys,
    }


def _check_partial_safety(
    fk: Dict[str, Any],
    tip_key: str,
    safety_keys: Sequence[str],
    min_z_mm: float = 0.0,
) -> Tuple[bool, str, float, float]:
    """Check desk and base collision strictly on active links; returns (ok, reason, min_z_margin, min_base_r)."""
    pts = fk["joints_xyz"]
    worst_z_margin = 999.0
    worst_base_r = 999.0
    for name in safety_keys:
        if name not in pts:
            continue
        px, py, pz = pts[name]
        lim_z = float(min_z_mm) if name == tip_key else max(4.0, float(min_z_mm))
        worst_z_margin = min(worst_z_margin, pz - lim_z)
        if pz < lim_z - 0.15:
            return False, f"部位 {name} 低于桌面安全高度 (Z={pz:.1f}mm)", worst_z_margin, worst_base_r
        if pz < 56.0 and name not in ("base", "j1", "j2"):
            r_xy = math.hypot(px, py)
            worst_base_r = min(worst_base_r, r_xy)
            if r_xy < 84.0:
                return False, f"部位 {name} 可能碰撞底座 (R={r_xy:.1f}mm, Z={pz:.1f}mm)", worst_z_margin, worst_base_r
    return True, "OK", worst_z_margin, worst_base_r


def solve_dynamic_velocity_step(
    current_angles: Sequence[float],
    dx: float = 0.0,
    dy: float = 0.0,
    dz: float = 0.0,
    d_pitch: float = 0.0,
    d_roll: float = 0.0,
    online_mask: Optional[Sequence[bool]] = None,
    tool: str = "gripper",
    pen_protrusion_mm: float = 28.0,
    joint_limits: Optional[Sequence[Tuple[float, float]]] = None,
    min_z_mm: float = 0.0,
    max_step_deg: float = 6.0,
    facing_deg: float = 0.0,
) -> Dict[str, Any]:
    """
    Dynamically route Cartesian motion across currently online servos using
    weighted damped least squares (DLS) with singularity crouch/yaw escape and limit redistribution.
    Offline joints are never modified.
    """
    chain = detect_active_chain(online_mask)
    active_idx: List[int] = chain["active_indices"]
    tip_key: str = chain["tip_key"]
    tip_label: str = chain["tip_label"]
    safety_keys: Tuple[str, ...] = chain["safety_keys"]

    q = [float(a) for a in current_angles[:7]]
    while len(q) < 7:
        q.append(0.0)
    limits = list(joint_limits) if joint_limits is not None else list(JOINT_LIMITS)

    if not active_idx:
        return {
            "ok": False,
            "angles_deg": q,
            "tip_xyz": forward_kinematics(q, tool, pen_protrusion_mm)["joints_xyz"][tip_key],
            "tip_key": tip_key,
            "tip_label": tip_label,
            "active_ids": [],
            "driven_joints": [],
            "singularity_mode": "none",
            "note": "无在线运动关节",
            "reason": "无在线运动关节",
        }

    fk0 = forward_kinematics(q, tool, pen_protrusion_mm)
    p0 = np.array(fk0["joints_xyz"][tip_key], dtype=np.float64)
    pitch0 = float(fk0["pitch_deg"])

    k = len(active_idx)
    eps = 0.05
    J_pos = np.zeros((3, k), dtype=np.float64)
    J_pitch = np.zeros((1, k), dtype=np.float64)
    for col, j_i in enumerate(active_idx):
        qp = list(q)
        qp[j_i] += eps
        fkp = forward_kinematics(qp, tool, pen_protrusion_mm)
        pp = np.array(fkp["joints_xyz"][tip_key], dtype=np.float64)
        J_pos[:, col] = (pp - p0) / eps
        J_pitch[0, col] = (float(fkp["pitch_deg"]) - pitch0) / eps

    dq_full = [0.0] * 7
    singularity_mode = "dls"
    note = ""

    r_xy = math.hypot(float(p0[0]), float(p0[1]))
    upright = (abs(q[1]) + abs(q[2]) < 14.0)
    horiz_mag = math.hypot(dx, dy)
    z_sens = float(np.linalg.norm(J_pos[2, :]))

    # 1. Straight-up singularity escape for Downward (S) or Horizontal (A/D/E/Q) commands
    if upright and horiz_mag > 1e-4 and r_xy < 22.0 and (1 in active_idx or 2 in active_idx):
        singularity_mode = "yaw_align"
        target_yaw = math.degrees(math.atan2(dy, dx))
        err_fwd = _wrap_deg(target_yaw - q[0])
        err_back = _wrap_deg(target_yaw + 180.0 - q[0])

        j1_lo, j1_hi = limits[0]
        fwd_ok = (j1_lo <= q[0] + err_fwd <= j1_hi)
        back_ok = (j1_lo <= q[0] + err_back <= j1_hi)
        if fwd_ok and (not back_ok or abs(err_fwd) <= abs(err_back) + 1e-3):
            err_yaw, s_tilt = err_fwd, 1.0
        elif back_ok:
            err_yaw, s_tilt = err_back, -1.0
        else:
            err_yaw, s_tilt = err_fwd, 1.0

        if 0 in active_idx and abs(err_yaw) > 0.5:
            dq_full[0] = max(-max_step_deg * 1.4, min(max_step_deg * 1.4, err_yaw))

        if abs(err_yaw) <= 45.0:
            lean = min(max_step_deg * 0.85, max(1.0, horiz_mag * 0.45)) * s_tilt
            if 1 in active_idx:
                dq_full[1] += lean * 0.75
            if 2 in active_idx:
                dq_full[2] += lean * 0.45
            if dz < -1e-4 and 2 in active_idx:
                dq_full[2] += min(max_step_deg * 0.5, abs(dz) * 0.25) * s_tilt
            note = f"直立转向并舒展向目标 ({target_yaw:.0f}°)"
        else:
            note = f"直立对准中：底座先转向目标 ({abs(err_yaw):.0f}°)"

    elif upright and dz < -1e-4 and z_sens < 0.55 and (1 in active_idx or 2 in active_idx):
        singularity_mode = "crouch_escape"
        bend = min(max_step_deg * 0.85, max(1.1, abs(dz) * 0.45))
        if 1 in active_idx:
            dq_full[1] += bend * 0.70
        if 2 in active_idx:
            dq_full[2] += bend * 0.90
        if 0 in active_idx and abs(_wrap_deg(facing_deg - q[0])) > 1.0 and r_xy < 8.0:
            dq_full[0] += max(-max_step_deg, min(max_step_deg, _wrap_deg(facing_deg - q[0]) * 0.5))
        note = "直立下蹲脱离奇异点"

    else:
        # 2. Weighted Damped Least Squares with two-pass joint-limit redistribution
        base_weights = []
        for col, j_i in enumerate(active_idx):
            col_norm = float(np.linalg.norm(J_pos[:, col]))
            if col_norm < 1e-3:
                base_weights.append(0.0)
            else:
                w = 1.0 if j_i < 4 else 0.55
                base_weights.append(w)

        def _solve_weighted_dls(weights: List[float]) -> np.ndarray:
            use_pitch_row = (tip_key == "tip" and 4 in active_idx and abs(q[1]) + abs(q[2]) >= 8.0)
            if use_pitch_row:
                w_ori = 0.14 if abs(d_pitch) < 1e-4 else 0.65
                J_aug = np.vstack([J_pos, J_pitch * w_ori])
                dp_aug = np.array([dx, dy, dz, d_pitch * w_ori], dtype=np.float64)
            else:
                J_aug = J_pos
                dp_aug = np.array([dx, dy, dz], dtype=np.float64)

            W = np.diag(np.array(weights, dtype=np.float64))
            JW = J_aug @ W
            m = J_aug.shape[0]
            try:
                svals = np.linalg.svd(JW[:3, :], compute_uv=False)
                min_s = float(svals[-1]) if len(svals) else 0.0
            except Exception:
                min_s = 1.0
            lam = 0.55 if min_s >= 0.35 else 1.8
            mat = JW @ J_aug.T + (lam ** 2) * np.eye(m, dtype=np.float64)
            try:
                dq_vec = W @ J_aug.T @ np.linalg.solve(mat, dp_aug)
            except np.linalg.LinAlgError:
                dq_vec = np.zeros(k, dtype=np.float64)
            return dq_vec

        dq_sol = _solve_weighted_dls(base_weights)

        # Pass 2: smoothly shift motion away from joints pressing their soft limits
        adj_weights = list(base_weights)
        shifted = False
        for col, j_i in enumerate(active_idx):
            lo, hi = limits[j_i]
            dq_v = float(dq_sol[col])
            if q[j_i] <= lo + 6.0 and dq_v < -1e-4:
                margin = max(0.0, q[j_i] - lo) / 6.0
                adj_weights[col] *= margin * margin * 0.25
                shifted = True
            elif q[j_i] >= hi - 6.0 and dq_v > 1e-4:
                margin = max(0.0, hi - q[j_i]) / 6.0
                adj_weights[col] *= margin * margin * 0.25
                shifted = True
        if shifted:
            dq_sol = _solve_weighted_dls(adj_weights)
            note = "接近限位：已自动切换其余关节代偿"

        for col, j_i in enumerate(active_idx):
            dq_full[j_i] = float(dq_sol[col])
        if abs(d_roll) > 1e-4:
            if 5 in active_idx:
                dq_full[5] += float(d_roll)
            elif 3 in active_idx:
                dq_full[3] += float(d_roll)
        if abs(d_pitch) > 1e-4 and tip_key == "tip" and 4 in active_idx and abs(dq_full[4]) < 0.05:
            dq_full[4] += float(d_pitch)

        max_abs = max((abs(dq_full[j]) for j in active_idx), default=0.0)
        if max_abs > max_step_deg:
            scale = max_step_deg / max_abs
            for j in active_idx:
                dq_full[j] *= scale

    q_new = list(q)
    for j in active_idx:
        lo, hi = limits[j]
        q_new[j] = round(max(lo, min(hi, q[j] + dq_full[j])), 3)

    fk_new = forward_kinematics(q_new, tool, pen_protrusion_mm)
    p_new = np.array(fk_new["joints_xyz"][tip_key], dtype=np.float64)

    _, _, prev_z_m, prev_r = _check_partial_safety(fk0, tip_key, safety_keys, min_z_mm=min_z_mm)
    safe_new, why_new, new_z_m, new_r = _check_partial_safety(fk_new, tip_key, safety_keys, min_z_mm=min_z_mm)

    if not safe_new:
        improving_z = (new_z_m > prev_z_m + 1e-3) if prev_z_m < 0 else True
        improving_r = (new_r > prev_r + 1e-3) if prev_r < 84.0 else True
        if not (improving_z and improving_r):
            return {
                "ok": False,
                "angles_deg": q,
                "tip_xyz": [round(float(v), 3) for v in p0],
                "tip_key": tip_key,
                "tip_label": tip_label,
                "active_ids": chain["active_ids"],
                "driven_joints": [],
                "singularity_mode": singularity_mode,
                "note": why_new,
                "reason": why_new,
            }

    driven = [
        {"id": j + 1, "index": j, "dq": round(q_new[j] - q[j], 2)}
        for j in active_idx
        if abs(q_new[j] - q[j]) >= 0.04
    ]
    if not driven and (abs(dx) + abs(dy) + abs(dz) + abs(d_pitch) + abs(d_roll) > 1e-4):
        return {
            "ok": False,
            "angles_deg": q,
            "tip_xyz": [round(float(v), 3) for v in p0],
            "tip_key": tip_key,
            "tip_label": tip_label,
            "active_ids": chain["active_ids"],
            "driven_joints": [],
            "singularity_mode": singularity_mode,
            "note": "已到达活动关节行程极限",
            "reason": "已到达活动关节行程极限",
        }

    return {
        "ok": True,
        "angles_deg": q_new,
        "tip_xyz": [round(float(v), 3) for v in p_new],
        "tip_key": tip_key,
        "tip_label": tip_label,
        "active_ids": chain["active_ids"],
        "driven_joints": driven,
        "singularity_mode": singularity_mode,
        "note": note,
        "reason": "OK",
    }
