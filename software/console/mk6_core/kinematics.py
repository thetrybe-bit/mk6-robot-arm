"""Exact V3.2 6-DOF Forward/Inverse Kinematics & Shoulder Static Torque Estimator."""

import math
from typing import Any, Dict, List, Optional, Tuple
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
    x_off, _, z_off = tool_tip_offset(tool, pen_protrusion_mm)
    l5_z = GEOM["L_WRIST_BASE"] + z_off
    phi = math.radians(pitch_deg)
    th6 = _wrap_deg(roll_deg)

    # Account for radial gripper X-offset under wrist rotation th6
    u_x = x_off * math.cos(math.radians(th6))
    u_y = x_off * math.sin(math.radians(th6))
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
    r_j5_servo = 11.2 * math.sin(th2) + 11.755 * math.sin(p23)
    r_j6_servo = r_j5_servo + 4.1 * math.sin(p235)
    r_tool = r_j5_servo + 11.0 * math.sin(p235)

    torque = (
        0.045 * abs(r_upper_arm)
        + 0.068 * abs(r_j3_servo)
        + 0.085 * abs(r_j4_servo)
        + 0.075 * abs(r_j5_servo)
        + 0.080 * abs(r_j6_servo)
        + (0.105 + payload_g / 1000.0) * abs(r_tool)
    )
    return round(abs(torque), 2)
