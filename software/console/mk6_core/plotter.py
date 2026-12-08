"""Coaxial spring-buffered pen writing & vector drawing trajectory generator."""

import math
from typing import Any, Dict, List, Tuple

from .kinematics import solve_ik

# Single-stroke normalized font glyphs inside [0..1] (width) x [0..1] (height)
# Each character is a list of polylines; (0, 0) = bottom-left, (1, 1) = top-right.
SINGLE_STROKE_FONT: Dict[str, List[List[Tuple[float, float]]]] = {
    "A": [[(0.0, 0.0), (0.5, 1.0), (1.0, 0.0)], [(0.2, 0.38), (0.8, 0.38)]],
    "B": [[(0.0, 0.0), (0.0, 1.0), (0.7, 1.0), (0.95, 0.85), (0.95, 0.65), (0.7, 0.52), (0.0, 0.52)],
          [(0.7, 0.52), (0.98, 0.38), (0.98, 0.14), (0.7, 0.0), (0.0, 0.0)]],
    "C": [[(0.95, 0.82), (0.72, 1.0), (0.28, 1.0), (0.0, 0.72), (0.0, 0.28), (0.28, 0.0), (0.72, 0.0), (0.95, 0.18)]],
    "D": [[(0.0, 0.0), (0.0, 1.0), (0.65, 1.0), (1.0, 0.72), (1.0, 0.28), (0.65, 0.0), (0.0, 0.0)]],
    "E": [[(0.95, 1.0), (0.0, 1.0), (0.0, 0.0), (0.95, 0.0)], [(0.0, 0.52), (0.75, 0.52)]],
    "F": [[(0.95, 1.0), (0.0, 1.0), (0.0, 0.0)], [(0.0, 0.52), (0.75, 0.52)]],
    "G": [[(0.95, 0.82), (0.72, 1.0), (0.28, 1.0), (0.0, 0.72), (0.0, 0.28), (0.28, 0.0), (0.78, 0.0), (0.98, 0.22), (0.98, 0.48), (0.55, 0.48)]],
    "H": [[(0.0, 0.0), (0.0, 1.0)], [(1.0, 0.0), (1.0, 1.0)], [(0.0, 0.52), (1.0, 0.52)]],
    "I": [[(0.2, 1.0), (0.8, 1.0)], [(0.5, 1.0), (0.5, 0.0)], [(0.2, 0.0), (0.8, 0.0)]],
    "J": [[(0.85, 1.0), (0.85, 0.25), (0.6, 0.0), (0.25, 0.0), (0.05, 0.22)]],
    "K": [[(0.0, 0.0), (0.0, 1.0)], [(0.95, 1.0), (0.0, 0.45), (0.98, 0.0)]],
    "L": [[(0.0, 1.0), (0.0, 0.0), (0.92, 0.0)]],
    "M": [[(0.0, 0.0), (0.0, 1.0), (0.5, 0.38), (1.0, 1.0), (1.0, 0.0)]],
    "N": [[(0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 1.0)]],
    "O": [[(0.5, 1.0), (0.88, 0.82), (1.0, 0.5), (0.88, 0.18), (0.5, 0.0), (0.12, 0.18), (0.0, 0.5), (0.12, 0.82), (0.5, 1.0)]],
    "P": [[(0.0, 0.0), (0.0, 1.0), (0.72, 1.0), (0.98, 0.84), (0.98, 0.62), (0.72, 0.48), (0.0, 0.48)]],
    "Q": [[(0.5, 1.0), (0.88, 0.82), (1.0, 0.5), (0.88, 0.18), (0.5, 0.0), (0.12, 0.18), (0.0, 0.5), (0.12, 0.82), (0.5, 1.0)],
          [(0.58, 0.28), (1.0, -0.05)]],
    "R": [[(0.0, 0.0), (0.0, 1.0), (0.72, 1.0), (0.98, 0.84), (0.98, 0.62), (0.72, 0.48), (0.0, 0.48)],
          [(0.52, 0.48), (1.0, 0.0)]],
    "S": [[(0.95, 0.85), (0.7, 1.0), (0.25, 1.0), (0.02, 0.82), (0.08, 0.6), (0.9, 0.42), (0.98, 0.18), (0.72, 0.0), (0.25, 0.0), (0.0, 0.16)]],
    "T": [[(0.0, 1.0), (1.0, 1.0)], [(0.5, 1.0), (0.5, 0.0)]],
    "U": [[(0.0, 1.0), (0.0, 0.25), (0.25, 0.0), (0.75, 0.0), (1.0, 0.25), (1.0, 1.0)]],
    "V": [[(0.0, 1.0), (0.5, 0.0), (1.0, 1.0)]],
    "W": [[(0.0, 1.0), (0.25, 0.0), (0.5, 0.58), (0.75, 0.0), (1.0, 1.0)]],
    "X": [[(0.0, 1.0), (1.0, 0.0)], [(1.0, 1.0), (0.0, 0.0)]],
    "Y": [[(0.0, 1.0), (0.5, 0.48), (1.0, 1.0)], [(0.5, 0.48), (0.5, 0.0)]],
    "Z": [[(0.0, 1.0), (1.0, 1.0), (0.0, 0.0), (1.0, 0.0)]],
    "0": [[(0.5, 1.0), (0.9, 0.78), (0.95, 0.5), (0.9, 0.22), (0.5, 0.0), (0.1, 0.22), (0.05, 0.5), (0.1, 0.78), (0.5, 1.0)],
          [(0.18, 0.2), (0.82, 0.8)]],
    "1": [[(0.25, 0.78), (0.55, 1.0), (0.55, 0.0)], [(0.2, 0.0), (0.9, 0.0)]],
    "2": [[(0.08, 0.78), (0.3, 1.0), (0.72, 1.0), (0.95, 0.78), (0.92, 0.55), (0.05, 0.0), (0.98, 0.0)]],
    "3": [[(0.08, 0.84), (0.35, 1.0), (0.75, 1.0), (0.95, 0.8), (0.92, 0.6), (0.45, 0.5), (0.95, 0.38), (0.98, 0.18), (0.75, 0.0), (0.32, 0.0), (0.06, 0.16)]],
    "4": [[(0.75, 0.0), (0.75, 1.0), (0.05, 0.32), (0.98, 0.32)]],
    "5": [[(0.92, 1.0), (0.1, 1.0), (0.08, 0.56), (0.7, 0.6), (0.98, 0.42), (0.96, 0.16), (0.7, 0.0), (0.22, 0.0), (0.04, 0.16)]],
    "6": [[(0.85, 0.88), (0.62, 1.0), (0.28, 1.0), (0.05, 0.65), (0.05, 0.2), (0.32, 0.0), (0.75, 0.0), (0.96, 0.22), (0.94, 0.46), (0.68, 0.56), (0.06, 0.5)]],
    "7": [[(0.05, 1.0), (0.98, 1.0), (0.35, 0.0)]],
    "8": [[(0.5, 0.52), (0.16, 0.65), (0.16, 0.88), (0.5, 1.0), (0.84, 0.88), (0.84, 0.65), (0.5, 0.52),
           (0.1, 0.38), (0.08, 0.14), (0.5, 0.0), (0.92, 0.14), (0.9, 0.38), (0.5, 0.52)]],
    "9": [[(0.94, 0.52), (0.32, 0.45), (0.06, 0.62), (0.08, 0.86), (0.34, 1.0), (0.72, 1.0), (0.95, 0.78), (0.95, 0.32), (0.68, 0.0), (0.25, 0.0)]],
    "-": [[(0.15, 0.5), (0.85, 0.5)]],
    ".": [[(0.45, 0.08), (0.55, 0.08), (0.55, 0.0), (0.45, 0.0), (0.45, 0.08)]],
    "!": [[(0.5, 1.0), (0.5, 0.28)], [(0.5, 0.1), (0.5, 0.0)]],
    ":": [[(0.5, 0.72), (0.5, 0.62)], [(0.5, 0.22), (0.5, 0.12)]],
    "/": [[(0.1, 0.0), (0.9, 1.0)]],
    " ": [],
}

PRESET_SHAPES = ("star", "square", "circle", "heart", "spiral")


def _shape_strokes(shape: str, radius_mm: float = 24.0) -> List[List[Tuple[float, float]]]:
    """Generate centered (u, v) strokes in mm where +u is desk +Y (right) and +v is desk +X (forward)."""
    s = shape.lower().strip()
    if s == "square":
        r = radius_mm
        return [[(-r, -r), (r, -r), (r, r), (-r, r), (-r, -r)]]
    if s == "circle":
        pts = [(radius_mm * math.cos(a), radius_mm * math.sin(a))
               for a in [i * 2.0 * math.pi / 48.0 for i in range(49)]]
        return [pts]
    if s == "star":
        pts = []
        r_out, r_in = radius_mm, radius_mm * 0.40
        for i in range(11):
            ang = math.radians(90.0 + i * 36.0)
            rad = r_out if (i % 2 == 0) else r_in
            pts.append((rad * math.cos(ang), rad * math.sin(ang)))
        return [pts]
    if s == "heart":
        pts = []
        scale = radius_mm / 17.5
        for i in range(65):
            t = (i / 64.0) * 2.0 * math.pi
            hx = 16.0 * (math.sin(t) ** 3)
            hy = 13.0 * math.cos(t) - 5.0 * math.cos(2 * t) - 2.0 * math.cos(3 * t) - math.cos(4 * t)
            pts.append((hx * scale, hy * scale))
        return [pts]
    if s == "spiral":
        pts = []
        turns = 2.6
        steps = 90
        for i in range(steps + 1):
            f = i / steps
            ang = f * turns * 2.0 * math.pi
            rad = 2.0 + (radius_mm - 2.0) * f
            pts.append((rad * math.cos(ang), rad * math.sin(ang)))
        return [pts]
    return []


def _text_strokes(text: str, char_height_mm: float = 22.0, spacing_ratio: float = 1.28) -> List[List[Tuple[float, float]]]:
    clean = [ch for ch in text.upper() if ch in SINGLE_STROKE_FONT]
    if not clean:
        clean = list("MK-VI")

    char_w = char_height_mm * 0.62
    step_x = char_w * spacing_ratio
    total_w = max(char_w, (len(clean) - 1) * step_x + char_w)
    # Keep text safely inside desk Y span [-76, +76] mm (152 mm total width)
    if total_w > 150.0:
        scale = 150.0 / total_w
        char_height_mm *= scale
        char_w *= scale
        step_x *= scale
        total_w = 150.0

    start_u = -total_w * 0.5
    start_v = -char_height_mm * 0.5
    strokes: List[List[Tuple[float, float]]] = []
    for idx, ch in enumerate(clean):
        ox = start_u + idx * step_x
        for poly in SINGLE_STROKE_FONT[ch]:
            if len(poly) >= 2:
                strokes.append([(ox + px * char_w, start_v + py * char_height_mm) for px, py in poly])
    return strokes


def _densify_polyline(pts: List[Tuple[float, float]], max_seg_mm: float = 3.5) -> List[Tuple[float, float]]:
    if len(pts) < 2:
        return pts
    out = [pts[0]]
    for i in range(1, len(pts)):
        x0, y0 = out[-1]
        x1, y1 = pts[i]
        dist = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(dist / max_seg_mm)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return out


def generate_writing_plan(
    mode: str = "text",
    content: str = "MK-VI",
    origin_x: float = 170.0,
    origin_y: float = 0.0,
    paper_z: float = 2.0,
    lift_mm: float = 14.0,
    char_height: float = 22.0,
    shape_radius: float = 24.0,
    pen_protrusion_mm: float = 28.0,
) -> Dict[str, Any]:
    """
    Build 3D desk writing waypoints + pre-solved 6-DOF IK joint trajectory.
    Desk coordinates: +u maps to world +Y (left-to-right when facing from base? Wait:
    from base looking along +X, +Y is left, -Y is right, so u maps to -Y for natural left->right reading!).
    """
    if mode == "shape":
        uv_strokes = _shape_strokes(content, radius_mm=shape_radius)
    else:
        uv_strokes = _text_strokes(content, char_height_mm=char_height)

    # Map paper (u=right, v=up) -> robot world (X = origin_x + v, Y = origin_y - u)
    #Clamp inside verified writing envelope X in [130, 210], Y in [-82, +82]
    world_strokes_2d: List[List[List[float]]] = []
    waypoints: List[Dict[str, Any]] = []

    z_up = float(paper_z) + float(lift_mm)
    z_dn = float(paper_z)

    for poly in uv_strokes:
        dense = _densify_polyline(poly, max_seg_mm=3.5)
        w_poly = []
        for u, v in dense:
            wx = max(130.0, min(210.0, float(origin_x) + v))
            wy = max(-82.0, min(82.0, float(origin_y) - u))
            w_poly.append([round(wx, 2), round(wy, 2)])
        if len(w_poly) < 2:
            continue
        world_strokes_2d.append(w_poly)

        sx, sy = w_poly[0]
        waypoints.append({"xyz": [sx, sy, z_up], "pen_down": False})
        waypoints.append({"xyz": [sx, sy, z_dn], "pen_down": True})
        for wx, wy in w_poly[1:]:
            waypoints.append({"xyz": [wx, wy, z_dn], "pen_down": True})
        ex, ey = w_poly[-1]
        waypoints.append({"xyz": [ex, ey, z_up], "pen_down": False})

    # Pre-solve IK across all waypoints cleanly
    trajectory: List[Dict[str, Any]] = []
    last_angles = [0.0, 20.0, 96.0, 0.0, 64.0, 0.0, 0.0]
    reachable_count = 0
    errors: List[str] = []

    for idx, wp in enumerate(waypoints):
        wx, wy, wz = wp["xyz"]
        res = solve_ik(
            wx, wy, wz,
            pitch_deg=180.0,
            roll_deg=0.0,
            tool="pen",
            pen_protrusion_mm=pen_protrusion_mm,
            current_angles=last_angles,
        )
        if res["ok"]:
            reachable_count += 1
            last_angles = res["angles_deg"]
            trajectory.append({
                "angles": res["angles_deg"],
                "xyz": wp["xyz"],
                "pen_down": wp["pen_down"],
                "speed": 460 if wp["pen_down"] else 720,
                "dwell_s": 0.06 if (idx == 0 or not wp["pen_down"]) else 0.0,
            })
        else:
            errors.append(f"点#{idx} ({wx:.1f},{wy:.1f},{wz:.1f}): {res['reason']}")

    return {
        "ok": len(trajectory) > 0 and reachable_count == len(waypoints),
        "mode": mode,
        "content": content,
        "strokes_2d": world_strokes_2d,
        "total_waypoints": len(waypoints),
        "reachable_count": reachable_count,
        "errors": errors[:5],
        "trajectory": trajectory,
    }
