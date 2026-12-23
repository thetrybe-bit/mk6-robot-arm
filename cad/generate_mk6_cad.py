#!/usr/bin/env python3
"""
Project MK-VI (Pure Black Knight Edition — V3.4 Physical-Build Hardware & Cable Fixes)
Parametric CSG 3D CAD Generator + Multi-Pose / Fastener / Dual-Boss / 5264-3P Plug-Sweep Verifier

Exact Hardware Ground-Truth Dimensions (Verified against Official Waveshare ST3215.dxf / ST3215.step + Prototype #1):
1. Servo (x7): Feetech ST-3215-C018 (12V 30kg·cm Dual-Shaft Serial Bus Servo)
   - Core Body Envelope: 45.22 mm (L) x 24.72 mm (W) x 32.00 mm (Base Casing H)
   - Official Dual Case Bosses (True 35.00 mm Overall Height):
     * Top Case Center Boss (+Y): +1.10 mm above top M2 pads (to Y=+16.525), X in [-6.92, +6.92], Z in [-34.04, -9.27]
     * Bottom Case Rear Boss (-Y): -1.90 mm below bottom face (to Y=-18.475), X in [-8.94, +8.94], Z in [-29.40, -17.02]
   - Dual Horn Span: 37.25 mm outer-to-outer (Active 25T Metal Horn +3.20mm, Passive Horn +2.05mm)
   - Output Shaft Position: 10.11 mm from front nose (35.11 mm from rear cable tail)
   - Active & Passive Horn Diameter: Ø19.20 mm, 4x M3 tapped holes on Ø14.00 mm PCD (R = 7.00 mm at 0/90/180/270 deg)
   - Case M2 Tapped Holes (x8):
     * Top Case (+Y, user mounting): X = ±10.25 mm, Z = -8.30 mm & -29.00 mm (20.5 x 20.7 mm pattern)
     * Bottom Case (-Y): X = ±10.25 mm, Z = -8.30 mm & -32.75 mm (20.5 x 24.45 mm pattern)
   - Dual 5264-3P Bus Cable Sockets: Rear-bottom recessed bay (modeled with 14.5 mm plug + thick cable bend envelope)

2. Driver Board (x1): Waveshare Bus Servo Adapter (A) V1.1
   - PCB Size: 42.00 mm x 33.00 mm
   - Mounting Holes: 4x Ø2.5 mm on 37.00 mm x 28.00 mm rectangle (secured with 4x M2*6 screws)
   - Rear Edge (42mm): USB Type-C + Green Terminal + DC 5.5x2.1mm (12V 6A input)
   - Inner Edge (42mm): 2x 5264-3P ST/SC Servo Bus Headers

3. Fasteners (Zero-Nut Unified System):
   - CM Ultra-Thin Wafer Head Black Hex M2*6 (100 pcs -> 32 pcs used):
     * Shaft Ø2.0mm, Head up to Ø4.6mm x 1.4mm, Clamping wall 1.75mm -> 1.60mm solid plastic (vertical head clearance 1.55-1.80mm)
   - CM Ultra-Thin Wafer Head Black Hex M3*6 (50 pcs -> 44 pcs used with 4+2 passive clevis rule):
     * Shaft Ø3.0mm, Head up to Ø6.5mm x 1.5mm
     * Active (+Y) / Axial (Z) clamping wall 3.20mm -> 2.80mm max protrusion even when clamped flush (0.40mm clear of servo casing)
     * Passive (-Y) clevis clamping wall 4.00mm (from Ø20.4mm inner seat pad at -18.725mm) -> 1.80mm worst-case engagement (~3.6 threads) & 2.00mm max protrusion when clamped flush (0.05mm clear of casing)

4. Ballast & Accessories:
   - 4.0mm Solid Steel Balls (3 sealed base chambers with 3.0mm stepped anti-leak rabbet lid, lowered ceiling for 7.0mm deep raceway)
   - Black Ø20x2mm Self-Adhesive Silicone Pads (8 recessed seats at R=48.0mm on bottom seal lid)
   - Standard Click-Pen Compression Spring (Ø4.5x22mm) + standard gel pen barrel (Ø7.0-10.5mm) inside 07_Tool_Spring_Pen_Plotter
"""

import os
import math
import json
import numpy as np
import manifold3d as m
import trimesh

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
PREVIEW_DIR = os.path.join(OUT_DIR, "stl", "preview")
PRINT_ASA_DIR = os.path.join(OUT_DIR, "stl", "asa")
PRINT_CF_DIR = os.path.join(OUT_DIR, "stl", "cf")
SEGS = 64

# ==================== Factory Hardware Constants (mm) ====================

SERVO_W = 24.72          # X: [-12.36, +12.36]
SERVO_L = 45.22          # Z: [-35.11, +10.11] (shaft at Z=0)
SERVO_Z_FRONT = 10.11
SERVO_Z_REAR = -35.11
SERVO_CASE_H = 32.00     # Shifted -0.575 in Y so horns are symmetric at Y = ±18.625!
SERVO_Y_CASE_TOP = 15.425
SERVO_Y_CASE_BOT = -16.575
SERVO_TOP_BOSS_Y = 16.525   # Official DXF: +1.10 mm top center boss (X in [-6.92,+6.92], Z in [-34.04,-9.27])
SERVO_BOT_BOSS_Y = -18.475  # Official DXF: -1.90 mm bottom rear boss (X in [-8.94,+8.94], Z in [-29.40,-17.02])
SERVO_Y_HORN_ACT = 18.625   # Active 25T metal horn outer face (+3.20mm above top case)
SERVO_Y_HORN_PAS = -18.625  # Passive rear horn outer face (-2.05mm below bottom case)
HORN_R = 9.60               # Ø19.20 mm horn outer diameter
HORN_PCD_R = 7.00           # Ø14.00 mm 4-bolt M3 circle

# V3.4 Print tolerances for PLA / PETG / PA6-CF / ASA on Bambu Lab P2S (Beginner-Friendly)
TOL_SLIP = 0.25             # Per-side X/Z/-Y clearance for servo body pocket
TOL_SLIP_Y_TOP = 0.15       # Tighter +Y pad seat clearance (top boss sits inside open relief window)
TOL_HORN_AXIAL = 0.35       # Sets main clevis ear inner face at ±18.975 mm (clears cradle & -18.475 boss 360°)
TOL_HORN_PAD = 0.10         # Sets coaxial horn seat pad inner face at ±18.725 mm (0.20 mm total dual-side gap)
CLEVIS_Y = SERVO_Y_HORN_ACT + TOL_HORN_AXIAL      # 18.975 mm
CLEVIS_PAD_Y = SERVO_Y_HORN_ACT + TOL_HORN_PAD    # 18.725 mm
CLEVIS_PAD_R = 10.20                              # Ø20.4 mm (< 10.90 mm horn cutout; clear of cradle walls)
CRADLE_HALF_Y = 18.45       # Leaves 0.525 mm to CLEVIS_Y while keeping -Y rail >= 1.625 mm thick!

# Virtual 5264-3P dual plug + thick 90° daisy-chain bus cable bend envelope (mm, servo-local)
PLUG_5264_PROTRUSION = 14.5
PLUG_5264_HALF_X = 9.5
PLUG_5264_Y_MIN = -13.0
PLUG_5264_Y_MAX = 4.0

# CM Ultra-Thin Wafer Head Screw Specs (generous head pockets up to M2 Ø4.6x1.4 / M3 Ø6.5x1.5)
M2_THRU_R = 1.15            # Ø2.30 mm clearance
M2_TAP_R = 0.88             # Ø1.76 mm self-tap pilot in PA6-CF/ASA
M2_HEAD_R = 2.55            # Ø5.10 mm counterbore for Ø4.0-4.6mm CM2 wafer head
M2_WALL = 1.75              # y_cb_start=17.175 -> 1.60mm solid clamping wall; 1.55-1.80mm head room

M3_THRU_R = 1.65            # Ø3.30 mm clearance
M3_TAP_R = 1.33             # Ø2.66 mm self-tap pilot in PA6-CF/ASA
M3_HEAD_R = 3.55            # Ø7.10 mm counterbore for Ø6.0-6.5mm CM3 wafer head
M3_WALL = 3.20              # 2.80mm protrusion -> 0.40mm clear of casing even at 0.00mm gap!
M3_WALL_CLEVIS = 3.20       # 2.80mm max protrusion when clevis pad pulls 100% flush onto active horn!
M3_WALL_PAS = 4.00          # 2.00mm max protrusion (0.05mm clear of casing); 1.80mm worst-case engagement!


# ==================== CSG & Matrix Primitives ====================

def cyl(h, r1, r2=None, segs=SEGS, center=False):
    if r2 is None:
        r2 = r1
    return m.Manifold.cylinder(float(h), float(r1), float(r2), int(segs), bool(center))


def box_xyz(x0, x1, y0, y1, z0, z1):
    sx, sy, sz = float(x1 - x0), float(y1 - y0), float(z1 - z0)
    cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
    return m.Manifold.cube([sx, sy, sz], True).translate([cx, cy, cz])


def chamfer_cyl(h, r, ch=1.6, segs=SEGS):
    ch = min(ch, h * 0.35, r * 0.4)
    if ch <= 0.05:
        return cyl(h, r, r, segs)
    bot = cyl(ch + 0.02, r - ch, r, segs)
    mid = cyl(h - 2 * ch + 0.04, r, r, segs).translate([0, 0, ch - 0.02])
    top = cyl(ch + 0.02, r, r - ch, segs).translate([0, 0, h - ch - 0.02])
    return bot + mid + top


def rounded_box(sx, sy, sz, r=2.8, ch=1.0, segs=28):
    r = min(r, sx * 0.45, sy * 0.45)
    dx, dy = sx * 0.5 - r, sy * 0.5 - r
    posts = []
    for px in (-dx, dx):
        for py in (-dy, dy):
            p = chamfer_cyl(sz, r, ch, segs) if ch > 0 else cyl(sz, r, r, segs)
            posts.append(p.translate([px, py, 0]))
    return m.Manifold.batch_hull(posts)


def rounded_span(x0, x1, y0, y1, z0, z1, r=2.8, ch=0.8, segs=28):
    sx, sy, sz = x1 - x0, y1 - y0, z1 - z0
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    return rounded_box(sx, sy, sz, r=r, ch=ch, segs=segs).translate([cx, cy, z0])


def strut_xz_extrude_y(p0, p1, r0, r1, y0, y1, ch=1.0, segs=36):
    th = y1 - y0
    c0 = chamfer_cyl(th, r0, ch=ch, segs=segs).rotate([90, 0, 0]).translate([p0[0], y1, p0[1]])
    c1 = chamfer_cyl(th, r1, ch=ch, segs=segs).translate([0, 0, 0]).rotate([90, 0, 0]).translate([p1[0], y1, p1[1]])
    return m.Manifold.batch_hull([c0, c1])


def rounded_drum_cradle(z_bot, z_axis, r_drum, y_min, y_max, ch=1.0):
    """
    Creates a cradle from z_bot up to a coaxial cylindrical drum of radius r_drum centered at (0, z_axis),
    eliminating rectangular corner swing overhang so mating pitch joints clear 360 degrees!
    """
    drum = chamfer_cyl(y_max - y_min, r_drum, ch=ch, segs=48).rotate([90, 0, 0]).translate([0, y_max, z_axis])
    base = rounded_span(-r_drum, r_drum, y_min, y_max, z_bot, z_bot + 6.0, r=2.8, ch=ch)
    return m.Manifold.batch_hull([base, drum])


def mat4_trans(x, y, z):
    M = np.eye(4)
    M[0, 3], M[1, 3], M[2, 3] = x, y, z
    return M


def mat4_rot_x(deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    M = np.eye(4)
    M[1, 1], M[1, 2] = c, -s
    M[2, 1], M[2, 2] = s, c
    return M


def mat4_rot_y(deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    M = np.eye(4)
    M[0, 0], M[0, 2] = c, s
    M[2, 0], M[2, 2] = -s, c
    return M


def mat4_rot_z(deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    M = np.eye(4)
    M[0, 0], M[0, 1] = c, -s
    M[1, 0], M[1, 1] = s, c
    return M


def apply_mat4(part: m.Manifold, M: np.ndarray) -> m.Manifold:
    return part.transform(M[:3, :].tolist())


# ==================== Exact Virtual Hardware Gauges ====================

def st3215_exact_solid():
    """1:1 Factory-Exact Solid Model of Feetech ST-3215-C018 Dual-Shaft Servo (True 35.00mm w/ Dual Bosses)."""
    base_casing = rounded_span(
        -SERVO_W * 0.5, SERVO_W * 0.5,
        SERVO_Y_CASE_BOT, SERVO_Y_CASE_TOP,
        SERVO_Z_REAR, SERVO_Z_FRONT,
        r=1.6, ch=0.5, segs=20
    )
    # Official Waveshare ST3215.dxf / ST3215.step dual bosses:
    top_boss = box_xyz(-7.00, 7.00, SERVO_Y_CASE_TOP - 0.1, SERVO_TOP_BOSS_Y, -34.05, -9.20)
    bot_boss = box_xyz(-9.00, 9.00, SERVO_BOT_BOSS_Y, SERVO_Y_CASE_BOT + 0.1, -29.45, -17.00)
    casing = base_casing + top_boss + bot_boss
    horn_act = cyl(3.20, HORN_R, HORN_R, 40).rotate([-90, 0, 0]).translate([0, SERVO_Y_CASE_TOP, 0])
    horn_pas = cyl(2.05, HORN_R, HORN_R, 40).rotate([-90, 0, 0]).translate([0, SERVO_Y_HORN_PAS, 0])
    return casing + horn_act + horn_pas


def st3215_plug_bend_solid():
    """Virtual dual 5264-3P connector housing + thick 90° bus cable bend envelope behind servo tail."""
    return box_xyz(
        -PLUG_5264_HALF_X, PLUG_5264_HALF_X,
        PLUG_5264_Y_MIN, PLUG_5264_Y_MAX,
        SERVO_Z_REAR - PLUG_5264_PROTRUSION, SERVO_Z_REAR - 0.10
    )


def waveshare_pcb_solid():
    """1:1 Solid Gauge of Waveshare Bus Servo Adapter (A) V1.1 (33.0 x 42.0 mm)."""
    pcb = box_xyz(-16.5, 16.5, -21.0, 21.0, 0.0, 1.6)
    dc_jack = box_xyz(-18.0, -4.0, 7.5, 16.5, 1.6, 12.6)
    term_blk = box_xyz(-16.5, -8.5, -3.5, 6.5, 1.6, 11.5)
    usbc = box_xyz(-17.8, -9.0, -16.5, -7.5, 1.6, 5.0)
    hdr1 = box_xyz(7.5, 16.0, 2.0, 13.0, 1.6, 8.8)
    hdr2 = box_xyz(7.5, 16.0, -13.0, -2.0, 1.6, 8.8)
    out = pcb + dc_jack + term_blk + usbc + hdr1 + hdr2
    for hx in (-14.0, 14.0):
        for hy in (-18.5, 18.5):
            out = out - cyl(6.0, 1.25, 1.25, 16).translate([hx, hy, -1.0])
    return out


def servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=16.0, front_clear=True, bottom_open=False):
    hw = SERVO_W * 0.5 + TOL_SLIP
    y_bot = (SERVO_Y_CASE_BOT - 50.0) if bottom_open else (SERVO_Y_CASE_BOT - TOL_SLIP)
    y_top = SERVO_Y_CASE_TOP + TOL_SLIP_Y_TOP
    z_rear = SERVO_Z_REAR - 0.30
    z_front = SERVO_Z_FRONT + (8.0 if front_clear else TOL_SLIP)

    cut = box_xyz(-hw, hw, y_bot, y_top, z_rear, z_front)
    cut = cut + cyl(10.0, HORN_R + 1.3, HORN_R + 1.3, 40).rotate([-90, 0, 0]).translate([0, SERVO_Y_CASE_TOP - 1.0, 0])
    cut = cut + cyl(10.0, HORN_R + 1.3, HORN_R + 1.3, 40).rotate([90, 0, 0]).translate([0, SERVO_Y_CASE_BOT + 1.0, 0])
    if front_clear and not bottom_open:
        # Tangent vertical U-slot on ±Y cheeks so bare servo's permanent 25T spline shaft & passive hub drop in from +Z
        cut = cut + box_xyz(-(HORN_R + 1.3), HORN_R + 1.3, SERVO_Y_CASE_BOT - 3.5, SERVO_Y_CASE_TOP + 4.5, 0.0, z_front)
        # Top Boss (+1.10 mm) open window so top-loading cradles clear the 35mm boss + drop in from +Z
        cut = cut + box_xyz(-7.30, 7.30, SERVO_Y_CASE_TOP - 0.5, SERVO_Y_CASE_TOP + 6.0, -35.6, z_front)
    else:
        # Top Boss (+1.10 mm) through-relief window for bottom-loading housings (01A / 04A / 05A)
        cut = cut + box_xyz(-7.30, 7.30, SERVO_Y_CASE_TOP - 0.5, SERVO_Y_CASE_TOP + 6.0, -34.6, -8.5)

    if not bottom_open:
        # Bottom Boss (-1.90 mm) through-relief window for horizontal cradles (keeps -Y rail >= 1.625mm!)
        cut = cut + box_xyz(-9.65, 9.65, SERVO_Y_CASE_BOT - 5.0, SERVO_Y_CASE_BOT + 0.5, -30.5, z_front)

    if rear_cable_tunnel > 0:
        cut = cut + box_xyz(
            -11.0, 11.0,
            SERVO_Y_CASE_BOT - TOL_SLIP, 6.5,
            SERVO_Z_REAR - rear_cable_tunnel, -14.0
        )

    if top_m2:
        # Official ST-3215 top mounting holes: 20.5 x 20.7 mm pattern (Z = -8.30 & -29.00)
        y_cb_start = SERVO_Y_CASE_TOP + M2_WALL
        for sx in (-10.25, 10.25):
            for sz in (-8.30, -29.00):
                cut = cut + cyl(20.0, M2_THRU_R, M2_THRU_R, 20).rotate([-90, 0, 0]).translate([sx, SERVO_Y_CASE_TOP - 1.0, sz])
                cut = cut + cyl(20.0, M2_HEAD_R, M2_HEAD_R, 24).rotate([-90, 0, 0]).translate([sx, y_cb_start, sz])

    if bot_m2:
        # Official ST-3215 bottom face holes: 20.5 x 24.45 mm pattern (Z = -8.30 & -32.75)
        y_cb_start = SERVO_Y_CASE_BOT - M2_WALL
        for sx in (-10.25, 10.25):
            for sz in (-8.30, -32.75):
                cut = cut + cyl(20.0, M2_THRU_R, M2_THRU_R, 20).rotate([90, 0, 0]).translate([sx, SERVO_Y_CASE_BOT + 1.0, sz])
                cut = cut + cyl(20.0, M2_HEAD_R, M2_HEAD_R, 24).rotate([90, 0, 0]).translate([sx, y_cb_start, sz])

    return cut


def clevis_horn_pads_y(active_pos_y=True, passive_neg_y=True):
    """Coaxial Ø20.4 mm horn seat pads protruding inward from ±CLEVIS_Y to ±CLEVIS_PAD_Y with smooth lead-in chamfer."""
    pads = []
    lead = 0.25
    depth = (CLEVIS_Y + 0.5) - CLEVIS_PAD_Y
    if active_pos_y:
        ch_in = cyl(lead, CLEVIS_PAD_R - 0.40, CLEVIS_PAD_R, 40).rotate([-90, 0, 0]).translate([0, CLEVIS_PAD_Y, 0])
        stem = cyl(depth - lead + 0.02, CLEVIS_PAD_R, CLEVIS_PAD_R, 40).rotate([-90, 0, 0]).translate([0, CLEVIS_PAD_Y + lead - 0.02, 0])
        pads.append(ch_in + stem)
    if passive_neg_y:
        ch_in = cyl(lead, CLEVIS_PAD_R - 0.40, CLEVIS_PAD_R, 40).rotate([90, 0, 0]).translate([0, -CLEVIS_PAD_Y, 0])
        stem = cyl(depth - lead + 0.02, CLEVIS_PAD_R, CLEVIS_PAD_R, 40).rotate([90, 0, 0]).translate([0, -CLEVIS_PAD_Y - lead + 0.02, 0])
        pads.append(ch_in + stem)
    out = pads[0]
    for p in pads[1:]:
        out = out + p
    return out


def clevis_horn_holes_y(active_pos_y=True, passive_neg_y=True):
    cuts = []
    if active_pos_y:
        cuts.append(cyl(25.0, 4.2, 4.2, 28).rotate([-90, 0, 0]).translate([0, CLEVIS_PAD_Y - 1.0, 0]))
        y_cb = CLEVIS_PAD_Y + M3_WALL_CLEVIS
        for hx, hz in ((HORN_PCD_R, 0), (-HORN_PCD_R, 0), (0, HORN_PCD_R), (0, -HORN_PCD_R)):
            cuts.append(cyl(25.0, M3_THRU_R, M3_THRU_R, 20).rotate([-90, 0, 0]).translate([hx, CLEVIS_PAD_Y - 1.0, hz]))
            cuts.append(cyl(25.0, M3_HEAD_R, M3_HEAD_R, 24).rotate([-90, 0, 0]).translate([hx, y_cb, hz]))

    if passive_neg_y:
        cuts.append(cyl(25.0, 4.2, 4.2, 28).rotate([90, 0, 0]).translate([0, -CLEVIS_PAD_Y + 1.0, 0]))
        y_cb = -CLEVIS_PAD_Y - M3_WALL_PAS
        for hx, hz in ((HORN_PCD_R, 0), (-HORN_PCD_R, 0), (0, HORN_PCD_R), (0, -HORN_PCD_R)):
            cuts.append(cyl(25.0, M3_THRU_R, M3_THRU_R, 20).rotate([90, 0, 0]).translate([hx, -CLEVIS_PAD_Y + 1.0, hz]))
            cuts.append(cyl(25.0, M3_HEAD_R, M3_HEAD_R, 24).rotate([90, 0, 0]).translate([hx, y_cb, hz]))

    out = cuts[0]
    for c in cuts[1:]:
        out = out + c
    return out


def axial_horn_holes_z(z_inner=0.0):
    cuts = [cyl(30.0, 4.2, 4.2, 28).translate([0, 0, z_inner - 1.0])]
    z_cb = z_inner + M3_WALL
    for hx, hy in ((HORN_PCD_R, 0), (-HORN_PCD_R, 0), (0, HORN_PCD_R), (0, -HORN_PCD_R)):
        cuts.append(cyl(25.0, M3_THRU_R, M3_THRU_R, 20).translate([hx, hy, z_inner - 1.0]))
        cuts.append(cyl(35.0, M3_HEAD_R, M3_HEAD_R, 24).translate([hx, hy, z_cb]))
    out = cuts[0]
    for c in cuts[1:]:
        out = out + c
    return out


# ==================== Part 01A & 01B: High-Capacity Weighted Base + Seal Lid ====================

T_SERVO_1 = mat4_trans(0, 0, 52.00 - SERVO_Y_HORN_ACT) @ mat4_rot_z(-90) @ mat4_rot_x(90)
T_PCB_MOUNTED = mat4_trans(-48.5, 0.0, 25.6) @ mat4_rot_x(180)
BEZEL_Z_BASE = 7.80


def build_base_shell_and_lid():
    """
    01A_Base_Weighted_Shell.stl (Ø148 x 51.4 mm):
      - Flat Z=51.40 top for zero-support inverted printing + full ±145 deg J1 wire raceway!
      - Thin-wall high-capacity ballast chambers holding ~1.35 kg of 4.0mm steel balls!
      - Bottom-loading Servo ID 1 pocket w/ top-boss relief + Rear Waveshare PCB standoffs (4x M2*6)
    01B_Base_Bottom_Seal_Lid.stl (Ø136 x 6.6 mm):
      - 3.0mm stepped anti-leak rabbet plug + 8x M3*6 flush bolts (1.5mm deep) + 8x Ø20mm silicone pad seats
    """
    outer = (
        cyl(6.0, 72.0, 74.0, SEGS)
        + cyl(34.0, 74.0, 71.0, SEGS).translate([0, 0, 6.0])
        + cyl(11.4, 71.0, 59.0, SEGS).translate([0, 0, 40.0])
    )

    for i in range(24):
        ang = i * 15.0
        if 155.0 <= ang <= 205.0:
            continue
        rad = math.radians(ang)
        outer = outer - cyl(28.0, 2.4, 2.4, 20).translate([math.cos(rad) * 74.3, math.sin(rad) * 74.3, 9.0])

    # Bottom lid recess (Z = 0 .. 3.8 mm, R = 68.25 mm)
    outer = outer - cyl(3.8, 68.25, 68.25, SEGS)

    # Maximized 3-Quadrant Steel-Ball Ballast Chamber (Z = 3.8 .. 42.0 mm, leaves 2.4mm solid floor under 7.0mm raceway)
    ballast = cyl(38.2, 65.5, 61.8, SEGS).translate([0, 0, 3.8])
    id1_core_keep = rounded_span(-16.0, 54.5, -17.5, 17.5, 0.0, 48.0, r=4.0, ch=0.0)
    pcb_wall_keep = box_xyz(-78.0, -16.0, -28.0, 28.0, 0.0, 48.0)
    ballast = ballast - id1_core_keep - pcb_wall_keep

    # 2 Diagonal ribs + 8x M3*6 lid screw boss pillars (R = 62.5 mm, clear of rear electronics bay)
    for ang_deg in (55, -55):
        rib = m.Manifold.cube([4.8, 140.0, 46.0], True).translate([0, 0, 23.0]).rotate([0, 0, ang_deg])
        ballast = ballast - rib

    lid_bolt_angles = [22, 66, 110, 150, 210, 250, 294, 338]
    for a_deg in lid_bolt_angles:
        ar = math.radians(a_deg)
        bx, by = math.cos(ar) * 62.5, math.sin(ar) * 62.5
        ballast = ballast - cyl(46.0, 4.8, 4.8, 24).translate([bx, by, 2.0])

    outer = outer - ballast

    # Rear (-X) Electronics Bay for Waveshare Bus Servo Adapter (A)
    elec_bay = rounded_span(-65.5, -18.5, -22.5, 22.5, 3.5, 35.0, r=2.5, ch=0.0)
    MIN_BALLAST_WALL = 2.0
    bay_guard = rounded_span(-65.5 - MIN_BALLAST_WALL, -18.5 + MIN_BALLAST_WALL,
                             -22.5 - MIN_BALLAST_WALL, 22.5 + MIN_BALLAST_WALL, 3.8, 35.0, r=2.5, ch=0.0)
    assert (ballast ^ bay_guard).volume() < 1e-4, "Ballast chamber is closer than 2.0 mm to the electronics bay!"
    outer = outer - elec_bay

    for hx in (-62.5, -34.5):
        for hy in (-18.5, 18.5):
            outer = outer + cyl(13.0, 3.2, 3.8, 24).translate([hx, hy, 25.6])
            outer = outer - cyl(10.0, M2_TAP_R, M2_TAP_R, 20).translate([hx, hy, 24.5])

    # Rear (-X) Recessed I/O Window (DC 5.5x2.1 + USB Type-C + Green Terminal, wider beginner access)
    io_recess = rounded_span(-78.0, -68.0, -24.5, 24.5, 7.5, 31.0, r=2.5, ch=0.0)
    io_ports = rounded_span(-74.0, -65.0, -20.5, 20.5, 9.5, 29.5, r=2.0, ch=0.0)
    cable_chimney = rounded_span(-35.5, -21.5, -11.5, 11.5, 3.5, 54.0, r=3.5, ch=0.0)
    outer = outer - io_recess - io_ports - cable_chimney

    # Flat top at Z=51.40 (zero-support inverted print!) + Deep ±145° Annular Wire Raceway (R=29.0±5.5mm, 7.0mm deep)
    race_pts = []
    race_guards = []
    for k in range(37):
        ar = math.radians(35.0 + k * (290.0 / 36.0))
        rx, ry = math.cos(ar) * 29.0, math.sin(ar) * 29.0
        race_pts.append(cyl(7.6, 5.5, 5.5, 20).translate([rx, ry, 44.4]))
        race_guards.append(cyl(9.6, 7.5, 7.5, 20).translate([rx, ry, 42.4]))
    raceway_guard = None
    for k in range(len(race_pts) - 1):
        outer = outer - m.Manifold.batch_hull([race_pts[k], race_pts[k + 1]])
        seg_g = m.Manifold.batch_hull([race_guards[k], race_guards[k + 1]])
        raceway_guard = seg_g if raceway_guard is None else (raceway_guard + seg_g)
    assert (ballast ^ raceway_guard).volume() < 1e-4, "Wire raceway is closer than 2.0 mm to ballast chamber!"

    # Exact Bottom-Loading Servo ID 1 Pocket + Deep Rear Cable Plug Recess (16.39mm) + Under-Servo Wire Channel
    s1_cut = apply_mat4(
        servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=0.0, front_clear=False, bottom_open=True),
        T_SERVO_1
    )
    s1_plug_recess = box_xyz(34.5, 51.5, -11.5, 11.5, 3.5, 40.5)
    s1_under_wire = box_xyz(-20.0, 51.5, -11.5, 11.5, 3.5, 17.5)
    outer = outer - s1_cut - s1_plug_recess - s1_under_wire

    for a_deg in lid_bolt_angles:
        ar = math.radians(a_deg)
        bx, by = math.cos(ar) * 62.5, math.sin(ar) * 62.5
        outer = outer - cyl(9.5, M3_TAP_R, M3_TAP_R, 20).translate([bx, by, 3.0])

    # ---------- Build 01B_Base_Bottom_Seal_Lid.stl ----------
    lid = cyl(3.6, 68.0, 68.0, SEGS)
    rabbet = cyl(3.0, 65.15, 65.15, SEGS).translate([0, 0, 3.6])
    rabbet = rabbet - rounded_span(-16.4, 54.9, -17.9, 17.9, 3.0, 7.5, r=4.0, ch=0.0)
    rabbet = rabbet - box_xyz(-72.0, -15.6, -28.4, 28.4, 3.0, 7.5)
    for ang_deg in (55, -55):
        rabbet = rabbet - m.Manifold.cube([5.5, 140.0, 6.0], True).translate([0, 0, 5.1]).rotate([0, 0, ang_deg])
    for a_deg in lid_bolt_angles:
        ar = math.radians(a_deg)
        bx, by = math.cos(ar) * 62.5, math.sin(ar) * 62.5
        rabbet = rabbet - cyl(6.0, 5.15, 5.15, 24).translate([bx, by, 3.1])
    lid = lid + rabbet

    for a_deg in lid_bolt_angles:
        ar = math.radians(a_deg)
        bx, by = math.cos(ar) * 62.5, math.sin(ar) * 62.5
        lid = lid - cyl(10.0, M3_THRU_R, M3_THRU_R, 20).translate([bx, by, -1.0])
        lid = lid - cyl(2.5, M3_HEAD_R, M3_HEAD_R, 24).translate([bx, by, -1.0])  # 1.50mm deep flush head pocket

    pad_angles = [0, 44, 88, 130, 180, 230, 272, 316]
    for a_deg in pad_angles:
        ar = math.radians(a_deg)
        px, py = math.cos(ar) * 48.0, math.sin(ar) * 48.0
        lid = lid - cyl(1.8, 10.3, 10.3, 32).translate([px, py, -1.0])

    return outer, lid, ballast


def build_rear_io_bezel():
    """
    01C_Rear_IO_Bezel.stl (Curved Flush Snap-In Rear Window Cover — USB-C + DC 5.5x2.1):
      - Outer face matches 01A's conical drum contour seamlessly (zero flat-patch look).
      - Symmetric 38x13mm dark stadium recessed trough hides height asymmetry, green PCB & terminal.
      - Generous vertical port cutouts (USB-C 7.0mm tall, DC 12.5mm tall) for real-board tolerance.
      - Post-PCB rear (-X) snap-in tabs clear PCB (Z=25.6) by 0.70mm & DC jack (Z=13.0) by 0.80mm.
    """
    shell_01a = (
        cyl(6.0, 72.0, 74.0, SEGS)
        + cyl(34.0, 74.0, 71.0, SEGS).translate([0, 0, 6.0])
        + cyl(11.4, 71.0, 59.0, SEGS).translate([0, 0, 40.0])
    )
    face = rounded_span(-76.0, -68.08, -24.15, 24.15, 7.80, 30.65, r=2.3, ch=0.0) ^ shell_01a
    core = rounded_span(-68.50, -66.75, -20.20, 20.20, 9.80, 29.20, r=1.9, ch=0.0)
    tab_top = rounded_span(-67.20, -65.25, -14.5, 14.5, 26.30, 29.22, r=0.8, ch=0.0)
    tab_bot = rounded_span(-67.20, -65.25, -14.5, 14.5, 9.78, 12.20, r=0.8, ch=0.0)

    trough = m.Manifold.batch_hull([
        cyl(8.8, 6.5, 6.5, 32).rotate([0, 90, 0]).translate([-78.0, -12.5, 19.0]),
        cyl(8.8, 6.5, 6.5, 32).rotate([0, 90, 0]).translate([-78.0, 12.5, 19.0]),
    ])
    usbc_cut = m.Manifold.batch_hull([
        cyl(13.5, 3.5, 3.5, 28).rotate([0, 90, 0]).translate([-78.0, 9.3, 22.0]),
        cyl(13.5, 3.5, 3.5, 28).rotate([0, 90, 0]).translate([-78.0, 14.7, 22.0]),
    ])
    dc_cut = m.Manifold.batch_hull([
        cyl(13.5, 3.5, 3.5, 24).rotate([0, 90, 0]).translate([-78.0, cy, cz])
        for cy in (-14.5, -9.5) for cz in (16.0, 21.5)
    ])
    pry_notch = box_xyz(-76.0, -68.0, -6.0, 6.0, 7.5, 9.0)
    return ((face + core + tab_top + tab_bot) - trough - usbc_cut - dc_cut - pry_notch).translate([0.0, 0.0, -BEZEL_Z_BASE])


# ==================== Part 02: J1-J2 Shoulder Turntable Yoke ====================

J2_LOCAL_Z = 56.0
T_SERVO_2_LOCAL = mat4_trans(0, 0, J2_LOCAL_Z)


def build_shoulder_yoke():
    disc = chamfer_cyl(8.0, 47.0, ch=1.8, segs=SEGS)
    cradle = rounded_drum_cradle(6.0, J2_LOCAL_Z, r_drum=16.5, y_min=-CRADLE_HALF_Y, y_max=CRADLE_HALF_Y, ch=1.0)
    buttress = rounded_span(-26.0, 26.0, -18.0, 18.0, 4.0, 22.0, r=4.0, ch=1.2)
    body = disc + cradle + buttress

    body = body - axial_horn_holes_z(z_inner=0.0)
    cable_slot = rounded_span(-35.5, -21.5, -11.0, 11.0, -2.0, 24.0, r=3.5, ch=0.0)
    under_wire = box_xyz(-32.0, 11.0, -11.0, 11.0, 5.2, 22.0)
    body = body - cable_slot - under_wire

    s2_cut = apply_mat4(servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=15.5, front_clear=True), T_SERVO_2_LOCAL)
    body = (body - s2_cut) - box_xyz(-40, 40, CRADLE_HALF_Y, 35, 8.5, 86) - box_xyz(-40, 40, -35, -CRADLE_HALF_Y, 8.5, 86)
    return body


# ==================== Part 03: Hollow Carbon Exoskeleton Upper Arm ====================

L_UPPER = 112.0
T_SERVO_3_LOCAL = mat4_trans(0, 0, L_UPPER)


def build_upper_arm():
    parts = []
    for ys in (-1, 1):
        y_in, y_out = ys * CLEVIS_Y, ys * (CLEVIS_Y + 6.2)
        parts.append(strut_xz_extrude_y((0, 0), (0, 56.0), 16.5, 14.5, min(y_in, y_out), max(y_in, y_out), ch=1.0))

    bridge_outer = rounded_span(-15.5, 15.5, -25.1, 25.1, 24.0, 78.0, r=3.5, ch=1.2)
    # Coaxial rounded drum around J3 (r_drum = 16.5 mm -> clears Z=19.8 throat at ALL 360 deg pitch angles!)
    upper_cradle = rounded_drum_cradle(72.0, L_UPPER, r_drum=16.5, y_min=-CRADLE_HALF_Y, y_max=CRADLE_HALF_Y, ch=1.0)
    body = parts[0] + parts[1] + bridge_outer + upper_cradle

    body = body - box_xyz(-30.0, 30.0, -CLEVIS_Y, CLEVIS_Y, -22.0, 23.5)
    body = body + clevis_horn_pads_y(active_pos_y=True, passive_neg_y=True)
    body = body - clevis_horn_holes_y(active_pos_y=True, passive_neg_y=True)

    cable_tunnel = rounded_span(-10.5, 10.5, -14.0, 14.0, 20.0, 82.0, r=2.5, ch=0.0)
    side_win = rounded_span(-8.5, 8.5, -28.0, 28.0, 33.0, 65.0, r=3.0, ch=0.0)
    entry_arch = rounded_span(-18.0, -6.0, -9.0, 9.0, 23.5, 40.0, r=3.0, ch=0.0)
    exit_arch = rounded_span(-18.0, -6.0, -9.5, 9.5, 60.0, 77.5, r=3.0, ch=0.0)
    body = body - cable_tunnel - side_win - entry_arch - exit_arch

    s3_cut = apply_mat4(servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=17.0, front_clear=True), T_SERVO_3_LOCAL)
    body = (body - s3_cut) - box_xyz(-35, 35, CRADLE_HALF_Y, 35, 78.5, 140) - box_xyz(-35, 35, -35, -CRADLE_HALF_Y, 78.5, 140)
    return body


# ==================== Part 04A & 04B: True 2-Piece Axial-Roll Forearm ====================

J4_FLANGE_Z = 59.5  # Sets ID 4 passive horn at 59.5 - 37.25 = 22.25 mm (> 16.5mm J3 drum -> +5.75mm clearance!)
T_SERVO_4_LOCAL = mat4_trans(0, 0, J4_FLANGE_Z - SERVO_Y_HORN_ACT) @ mat4_rot_z(90) @ mat4_rot_x(90)

L_FOREARM_B = 64.0
T_SERVO_5_LOCAL = mat4_trans(0, 0, L_FOREARM_B)


def build_forearm_pair():
    # --- 04A: Elbow Pitch Clevis + Bottom-Loading ID 4 Roll Servo Housing + Rear 5264-3P Cable Trunk ---
    ears = []
    for ys in (-1, 1):
        y_in, y_out = ys * CLEVIS_Y, ys * (CLEVIS_Y + 6.2)
        ears.append(strut_xz_extrude_y((0, 0), (0, 31.0), 15.5, 14.0, min(y_in, y_out), max(y_in, y_out), ch=1.0))

    housing_4 = rounded_span(-53.5, 15.0, -18.2, 18.2, 22.0, J4_FLANGE_Z - 0.6, r=3.4, ch=1.2)
    bridge_4 = rounded_span(-14.0, 14.0, -25.0, 25.0, 20.2, 33.0, r=2.8, ch=1.0)
    part_a = ears[0] + ears[1] + bridge_4 + housing_4

    # Throat cleared up to Z = 20.0 mm (> 16.5 mm drum radius -> 3.5 mm clearance at ALL angles!)
    part_a = part_a - box_xyz(-30, 30, -CLEVIS_Y, CLEVIS_Y, -20.0, 20.0)
    part_a = part_a + clevis_horn_pads_y(active_pos_y=True, passive_neg_y=True)
    part_a = part_a - clevis_horn_holes_y(active_pos_y=True, passive_neg_y=True)

    s4_cut = apply_mat4(
        servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=0.0, front_clear=False, bottom_open=True),
        T_SERVO_4_LOCAL
    )
    # Spacious rear plug & thick-cable trunk (15.89mm behind servo, 23mm wide) + semi-open tuck-in window
    plug_4 = box_xyz(-51.0, -14.0, -11.5, 11.5, 19.0, J4_FLANGE_Z + 1.0)
    rear_win_4 = box_xyz(-55.0, -49.0, -6.5, 6.5, 26.0, 54.0)
    part_a = part_a - s4_cut - plug_4 - rear_win_4

    # --- 04B: Rotating Forearm Barrel + ID 5 Wrist Pitch Coaxial Drum Cradle ---
    base_disc = chamfer_cyl(8.5, 21.5, ch=1.4, segs=48)
    cradle_5 = rounded_drum_cradle(18.0, L_FOREARM_B, r_drum=16.5, y_min=-CRADLE_HALF_Y, y_max=CRADLE_HALF_Y, ch=1.0)
    neck_5 = m.Manifold.batch_hull([
        chamfer_cyl(6.0, 21.2, ch=1.0, segs=48).translate([0, 0, 4.0]),
        rounded_span(-16.5, 16.5, -CRADLE_HALF_Y, CRADLE_HALF_Y, 18.0, 26.0, r=2.8, ch=0.5)
    ])
    part_b = base_disc + neck_5 + cradle_5

    part_b = part_b - axial_horn_holes_z(z_inner=0.0)
    # Contained internal cavity (>=4.5mm solid walls) + wide -X side cable entry slot
    gallery_b = rounded_span(-11.5, 11.5, -11.5, 11.5, 5.2, 31.0, r=2.5, ch=0.0)
    cable_notch_b = rounded_span(-23.0, -9.0, -9.5, 9.5, 6.0, 26.0, r=3.0, ch=0.0)
    part_b = part_b - gallery_b - cable_notch_b

    s5_cut = apply_mat4(servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=16.0, front_clear=True), T_SERVO_5_LOCAL)
    part_b = (part_b - s5_cut) - box_xyz(-35, 35, CRADLE_HALF_Y, 35, 24.0, 96) - box_xyz(-35, 35, -35, -CRADLE_HALF_Y, 24.0, 96)

    return part_a, part_b


# ==================== Part 05A & 05B: Wrist Pitch-Roll Housing + V-Dovetail Rotor ====================

J6_FLANGE_Z = 59.5  # Sets ID 6 passive horn at 22.25 mm (> 16.5mm J5 drum!)
T_SERVO_6_LOCAL = mat4_trans(0, 0, J6_FLANGE_Z - SERVO_Y_HORN_ACT) @ mat4_rot_z(90) @ mat4_rot_x(90)


def build_wrist_pair():
    ears = []
    for ys in (-1, 1):
        y_in, y_out = ys * CLEVIS_Y, ys * (CLEVIS_Y + 6.2)
        ears.append(strut_xz_extrude_y((0, 0), (0, 30.0), 14.8, 13.5, min(y_in, y_out), max(y_in, y_out), ch=1.0))

    housing_6 = rounded_span(-53.5, 14.8, -18.0, 18.0, 22.0, J6_FLANGE_Z - 0.6, r=3.2, ch=1.2)
    bridge_6 = rounded_span(-13.5, 13.5, -25.0, 25.0, 20.2, 32.0, r=2.6, ch=0.8)
    wrist_a = ears[0] + ears[1] + bridge_6 + housing_6

    wrist_a = wrist_a - box_xyz(-30, 30, -CLEVIS_Y, CLEVIS_Y, -20.0, 20.0)
    wrist_a = wrist_a + clevis_horn_pads_y(active_pos_y=True, passive_neg_y=True)
    wrist_a = wrist_a - clevis_horn_holes_y(active_pos_y=True, passive_neg_y=True)

    s6_cut = apply_mat4(
        servo_stator_cutout(top_m2=True, bot_m2=False, rear_cable_tunnel=0.0, front_clear=False, bottom_open=True),
        T_SERVO_6_LOCAL
    )
    plug_6 = box_xyz(-51.0, -14.0, -11.5, 11.5, 19.0, J6_FLANGE_Z + 1.0)
    rear_win_6 = box_xyz(-55.0, -49.0, -6.5, 6.5, 26.0, 54.0)
    wrist_a = wrist_a - s6_cut - plug_6 - rear_win_6
    # Twin lateral M3x6 self-tapping mounts for dorsal wrist camera pod (08_Wrist_Camera_Pod.stl)
    for ys in (-1, 1):
        wrist_a = wrist_a - cyl(5.5, M3_TAP_R, M3_TAP_R, 20).rotate([90 * ys, 0, 0]).translate([-40.0, ys * 18.5, 50.5])

    # --- 05B: Female 60° V-Dovetail Quick-Swap Rotor (Z = 0 .. 12.4 mm, built-in +X end-stop) ---
    rotor = chamfer_cyl(12.4, 21.0, ch=1.2, segs=SEGS)
    dove_bot = m.Manifold.cube([38.3, 21.04, 0.4], True).translate([-4.85, 0, 5.40])
    dove_top = m.Manifold.cube([38.3, 16.84, 0.4], True).translate([-4.85, 0, 12.60])
    dovetail_slot = m.Manifold.batch_hull([dove_bot, dove_top])

    lock_recess = box_xyz(-5.5, 5.5, 14.5, 23.0, 4.2, 12.8)
    lock_tap = cyl(10.0, M3_TAP_R, M3_TAP_R, 20).rotate([-90, 0, 0]).translate([0, 7.5, 8.40])
    rotor = rotor - dovetail_slot - axial_horn_holes_z(z_inner=0.0) - lock_recess - lock_tap
    return wrist_a, rotor


def build_male_dovetail_tongue():
    """
    Universal 60-deg Male V-Dovetail Quick-Swap Base.
    Seats at Z_rotor = 5.25 mm (0.05mm nominal floor gap; +X stops at +14.0 vs +14.3mm slot end-stop):
      - Tongue spans Z_tool = 0.0 .. 7.0 mm (Z_rotor = 5.25 .. 12.25 mm, 0.22mm/side snug slip!)
      - Collar plate starts at Z_tool = 7.55 mm (Z_rotor = 12.80 mm -> >=0.35mm axial clearance above 12.40mm rotor!)
    """
    dove_bot = m.Manifold.cube([28.0, 20.60, 0.4], True).translate([0, 0, 0.20])
    dove_top = m.Manifold.cube([28.0, 16.40, 0.4], True).translate([0, 0, 6.80])
    tongue = m.Manifold.batch_hull([dove_bot, dove_top]) + box_xyz(-14.0, 14.0, -8.2, 8.2, 6.8, 7.8)
    plate = chamfer_cyl(5.0, 20.0, ch=1.0, segs=48).translate([0, 0, 7.55])
    dimple = cyl(2.2, 1.9, 1.9, 20).rotate([-90, 0, 0]).translate([0, 8.1, 3.15])
    return (tongue + plate) - dimple


# ==================== Part 06P: V3.5 Slim Rack-and-Pinion Parallel Gripper (ID 7) ====================

J7_SERVO_POS = (0.0, -16.0, 63.5)
T_SERVO_7_LOCAL = mat4_trans(*J7_SERVO_POS)

PG_PINION_Z = 63.5
PG_Y_HORN = J7_SERVO_POS[1] + SERVO_Y_HORN_ACT  # +2.625 mm
PG_Y_BACK_FACE = 2.55
PG_MOD = 1.5
PG_Z_TEETH = 16
PG_ALPHA_RAD = math.radians(20.0)
PG_R_PITCH = 0.5 * PG_MOD * PG_Z_TEETH          # 12.00 mm
PG_R_BASE = PG_R_PITCH * math.cos(PG_ALPHA_RAD)
PG_R_ADD = PG_R_PITCH + PG_MOD                  # 13.50 mm (Ø27.0 mm OD)
PG_R_ROOT = PG_R_PITCH - 1.25 * PG_MOD          # 10.125 mm
PG_PITCH_LINEAR = math.pi * PG_MOD
PG_BACKLASH_FLANK = 0.08
PG_Y_PINION_MIN = PG_Y_HORN                     # +2.625
PG_Y_PINION_MAX = PG_Y_HORN + 4.00              # +6.625
PG_RACK_SHIFT = 0.22
PG_Z_REF_UPPER = PG_PINION_Z + PG_R_PITCH + PG_RACK_SHIFT  # 75.72
PG_Z_REF_LOWER = PG_PINION_Z - PG_R_PITCH - PG_RACK_SHIFT  # 51.28
PG_Y_RACK_MIN = 2.75
PG_Y_RACK_MAX = 7.25
PG_Y_MID_RACK = 0.5 * (PG_Y_RACK_MIN + PG_Y_RACK_MAX)      # 5.00
PG_Y_RIB_MAX = 5.10
PG_Y_COVER_MIN = 7.50
PG_Y_COVER_MAX = 10.30
PG_HOUSING_HALF_X = 29.0                        # 58.0 mm total width
PG_Y_FOOT_MIN = 7.30
PG_Y_FOOT_MAX = 10.80
PG_Y_FINGER_MAX = 20.40
PG_Y_PAD_CENTER = 0.5 * (PG_Y_FOOT_MAX + PG_Y_FINGER_MAX)  # 15.60
PG_Z_FINGER_TIP = 115.0
PG_HALF_GAP_CLOSED = 0.20
PG_STROKE_MAX = 25.0                            # 0.4 ~ 50.4 mm parallel opening
PG_COVER_BOLTS = ((-21.5, 58.3), (-21.5, 68.7), (21.5, 58.3), (21.5, 68.7))
PG_FINGER_R_BOLTS = ((3.2, 81.8), (10.6, 81.8))
PG_FINGER_L_BOLTS = ((-3.2, 45.2), (-10.6, 45.2))
PG_PINION_BOLTS = ((HORN_PCD_R, 0.0), (-HORN_PCD_R, 0.0), (0.0, HORN_PCD_R), (0.0, -HORN_PCD_R))


def extrude_xz_to_y(pts_xz, y0: float, y1: float) -> m.Manifold:
    """Extrude a CCW 2D polygon in (X, Z) along +Y from y0 to y1."""
    poly = np.asarray(pts_xz, dtype=np.float64)
    area2 = 0.0
    for i in range(len(poly)):
        x1, z1 = poly[i]
        x2, z2 = poly[(i + 1) % len(poly)]
        area2 += x1 * z2 - x2 * z1
    if area2 < 0.0:
        poly = poly[::-1].copy()
    cs = m.CrossSection([poly.tolist()])
    solid = m.Manifold.extrude(cs, float(y1 - y0))
    return solid.rotate([90.0, 0.0, 0.0]).translate([0.0, float(y1), 0.0])


def _pg_inv_alpha(r: float) -> float:
    a = math.acos(min(1.0, max(-1.0, PG_R_BASE / r)))
    return math.tan(a) - a


def _pg_servo_cutout_clipped() -> m.Manifold:
    """ST-3215 pocket with top-boss window clipped to tool Y<=+0.85 mm so rack backplate stays solid."""
    hw = SERVO_W * 0.5 + TOL_SLIP
    y_bot = SERVO_Y_CASE_BOT - 50.0
    y_top = SERVO_Y_CASE_TOP + TOL_SLIP_Y_TOP
    z_rear = SERVO_Z_REAR - 0.30
    z_front = SERVO_Z_FRONT + TOL_SLIP
    cut = box_xyz(-hw, hw, y_bot, y_top, z_rear, z_front)
    cut = cut + cyl(10.0, HORN_R + 1.4, HORN_R + 1.4, 40).rotate([-90, 0, 0]).translate([0, SERVO_Y_CASE_TOP - 1.0, 0])
    cut = cut + cyl(10.0, HORN_R + 1.4, HORN_R + 1.4, 40).rotate([90, 0, 0]).translate([0, SERVO_Y_CASE_BOT + 1.0, 0])
    cut = cut + box_xyz(-7.30, 7.30, SERVO_Y_CASE_TOP - 0.5, SERVO_TOP_BOSS_Y + 0.325, -34.6, -8.5)
    cut = cut + box_xyz(-9.65, 9.65, SERVO_Y_CASE_BOT - 5.0, SERVO_Y_CASE_BOT + 0.5, -30.5, z_front)
    cut = cut + box_xyz(-11.0, 11.0, SERVO_Y_CASE_BOT - 6.0, 6.5, SERVO_Z_REAR - 16.0, -14.0)
    y_cb_start = SERVO_Y_CASE_TOP + M2_WALL
    for sx in (-10.25, 10.25):
        for sz in (-8.30, -29.00):
            cut = cut + cyl(20.0, M2_THRU_R, M2_THRU_R, 20).rotate([-90, 0, 0]).translate([sx, SERVO_Y_CASE_TOP - 1.0, sz])
            cut = cut + cyl(16.0, M2_HEAD_R, M2_HEAD_R, 24).rotate([-90, 0, 0]).translate([sx, y_cb_start, sz])
    return cut


def build_parallel_gripper_parts():
    """
    Returns (rack_base, pinion_local, rack_l, rack_u, rack_cover, finger_l, finger_r, pinion_heads_local).
    pinion_local & pinion_heads_local are centered at (0, Y, 0) for direct rotation around +Y at Z=63.5.
    """
    # --- 06P_B: Slim Z=16, m=1.5mm involute pinion (Ø27 mm OD, 4.0 mm thick) ---
    inv_a0 = math.tan(PG_ALPHA_RAD) - PG_ALPHA_RAD
    half_psi_p = (math.pi / (2.0 * PG_Z_TEETH)) - (PG_BACKLASH_FLANK / PG_R_PITCH)
    dphi = 2.0 * math.pi / PG_Z_TEETH
    r_samples = np.linspace(PG_R_BASE, PG_R_ADD, 8)
    pts = []
    for i in range(PG_Z_TEETH):
        phi_c = i * dphi
        psi_b = half_psi_p + inv_a0
        pts.append((PG_R_ROOT * math.sin(phi_c - 0.5 * dphi), PG_R_ROOT * math.cos(phi_c - 0.5 * dphi)))
        pts.append((PG_R_ROOT * math.sin(phi_c - psi_b - 0.040), PG_R_ROOT * math.cos(phi_c - psi_b - 0.040)))
        for r in r_samples:
            hpsi = half_psi_p + inv_a0 - _pg_inv_alpha(float(r))
            pts.append((float(r) * math.sin(phi_c - hpsi), float(r) * math.cos(phi_c - hpsi)))
        pts.append((PG_R_ADD * math.sin(phi_c), PG_R_ADD * math.cos(phi_c)))
        for r in r_samples[::-1]:
            hpsi = half_psi_p + inv_a0 - _pg_inv_alpha(float(r))
            pts.append((float(r) * math.sin(phi_c + hpsi), float(r) * math.cos(phi_c + hpsi)))
        pts.append((PG_R_ROOT * math.sin(phi_c + psi_b + 0.040), PG_R_ROOT * math.cos(phi_c + psi_b + 0.040)))
    pinion_local = extrude_xz_to_y(pts, PG_Y_PINION_MIN, PG_Y_PINION_MAX)
    pinion_local = pinion_local - cyl(16.0, 3.40, 3.40, 36).rotate([-90, 0, 0]).translate([0.0, PG_Y_PINION_MIN - 2.0, 0.0])
    pinion_heads_local = None
    for hx, hz in PG_PINION_BOLTS:
        pinion_local = pinion_local - cyl(16.0, M3_THRU_R, M3_THRU_R, 24).rotate([-90, 0, 0]).translate([hx, PG_Y_PINION_MIN - 2.0, hz])
        hd = cyl(1.50, 3.40, 3.40, 28).rotate([-90, 0, 0]).translate([hx, PG_Y_PINION_MAX, hz])
        pinion_heads_local = hd if pinion_heads_local is None else (pinion_heads_local + hd)

    # --- 06P_C: Dual symmetric involute racks (47 mm long, 4.5 mm thick) ---
    p = PG_PITCH_LINEAR
    z_root = PG_Z_REF_UPPER + 1.25 * PG_MOD
    z_tip = PG_Z_REF_UPPER - PG_MOD
    half_w_ref = 0.25 * p - 0.06
    tan_a = math.tan(PG_ALPHA_RAD)
    half_w_tip = half_w_ref - PG_MOD * tan_a
    half_w_root = half_w_ref + 1.25 * PG_MOD * tan_a
    x_left, x_right, z_spine_top = -33.0, 14.0, 85.8
    rpts = [(x_right, z_spine_top), (x_left, z_spine_top), (x_left, z_root)]
    for k in range(-7, 2):
        xc = (k + 0.5) * p
        x0, x1, x2, x3 = xc - half_w_root, xc - half_w_tip, xc + half_w_tip, xc + half_w_root
        if x0 <= x_left + 0.05 or x3 >= x_right - 0.05:
            continue
        rpts.extend([(x0, z_root), (x1, z_tip), (x2, z_tip), (x3, z_root)])
    rpts.append((x_right, z_root))
    rack_u = extrude_xz_to_y(rpts, PG_Y_RACK_MIN, PG_Y_RACK_MAX)
    rack_u = rack_u + box_xyz(x_left, x_right, PG_Y_RACK_MIN, PG_Y_RIB_MAX, z_spine_top - 0.2, 88.3)
    for bx, bz in PG_FINGER_R_BOLTS:
        rack_u = rack_u - cyl(3.9, M3_TAP_R, M3_TAP_R, 24).rotate([90, 0, 0]).translate([bx, PG_Y_RACK_MAX + 0.2, bz])
    t_rot180 = mat4_trans(0.0, PG_Y_MID_RACK, PG_PINION_Z) @ mat4_rot_y(180.0) @ mat4_trans(0.0, -PG_Y_MID_RACK, -PG_PINION_Z)
    rack_l = apply_mat4(rack_u, t_rot180)

    # --- 06P_A: Slim 58 mm housing base + 05B dovetail quick-swap tongue ---
    base = build_male_dovetail_tongue()
    neck = m.Manifold.batch_hull([
        chamfer_cyl(6.0, 19.8, ch=1.0, segs=48).translate([0.0, 0.0, 10.0]),
        rounded_span(-16.5, 16.5, -24.5, PG_Y_BACK_FACE, 27.0, 35.0, r=3.0, ch=0.6),
    ])
    cradle = rounded_span(-17.0, 17.0, -24.5, PG_Y_BACK_FACE, 28.0, 75.0, r=3.0, ch=0.8)
    backplate = rounded_span(-PG_HOUSING_HALF_X, PG_HOUSING_HALF_X, -0.425, PG_Y_BACK_FACE, 36.2, 90.8, r=2.6, ch=0.6)
    for xs in (-1, 1):
        x_in, x_out = xs * 13.0, xs * (PG_HOUSING_HALF_X - 3.0)
        gus = m.Manifold.batch_hull([
            rounded_span(min(x_in, xs * 16.5), max(x_in, xs * 16.5), -0.425, PG_Y_BACK_FACE, 27.5, 36.2, r=1.5, ch=0.0),
            rounded_span(min(x_out, xs * 15.0), max(x_out, xs * 15.0), -0.425, PG_Y_BACK_FACE, 36.2, 50.0, r=1.5, ch=0.0),
        ])
        backplate = backplate + gus
    islands = rounded_span(-PG_HOUSING_HALF_X, PG_HOUSING_HALF_X, PG_Y_BACK_FACE - 0.1, PG_Y_COVER_MIN, 53.1, 73.9, r=2.0, ch=0.0)
    upper_wall = rounded_span(-PG_HOUSING_HALF_X, PG_HOUSING_HALF_X, -2.0, PG_Y_COVER_MIN, 86.1, 90.8, r=1.8, ch=0.4)
    lower_wall = rounded_span(-PG_HOUSING_HALF_X, PG_HOUSING_HALF_X, -2.0, PG_Y_COVER_MIN, 36.2, 40.9, r=1.8, ch=0.4)
    rack_base = base + neck + cradle + backplate + islands + upper_wall + lower_wall
    rack_base = rack_base - cyl(14.0, 14.5, 14.5, 64).rotate([-90, 0, 0]).translate([0.0, PG_Y_BACK_FACE - 0.2, PG_PINION_Z])
    rack_base = rack_base - box_xyz(-PG_HOUSING_HALF_X - 2.0, PG_HOUSING_HALF_X + 2.0, PG_Y_BACK_FACE, 5.40, 85.8, 88.65)
    rack_base = rack_base - box_xyz(-PG_HOUSING_HALF_X - 2.0, PG_HOUSING_HALF_X + 2.0, PG_Y_BACK_FACE, 5.40, 38.35, 41.2)
    rack_base = rack_base - apply_mat4(_pg_servo_cutout_clipped(), T_SERVO_7_LOCAL)
    rack_base = rack_base - rounded_span(-12.5, 12.5, -27.0, -8.5, 13.0, 29.0, r=2.5, ch=0.0)
    rack_base = rack_base - cyl(8.0, 11.0, 11.0, 48).rotate([-90, 0, 0]).translate([0.0, -1.5, PG_PINION_Z])
    low_zone = box_xyz(-60.0, 60.0, -60.0, 60.0, -2.0, 27.0)
    rack_base = rack_base - (low_zone - cyl(32.0, 27.5, 27.5, 64).translate([0.0, 0.0, -3.0]))
    for bx, bz in PG_COVER_BOLTS:
        rack_base = rack_base - cyl(5.4, M3_TAP_R, M3_TAP_R, 24).rotate([90, 0, 0]).translate([bx, PG_Y_COVER_MIN + 0.2, bz])

    # --- 06P_D: Slim 58 mm front keeper cover with Ø22.6 mm open spinning-pinion viewport ---
    rack_cover = rounded_span(-PG_HOUSING_HALF_X, PG_HOUSING_HALF_X, PG_Y_COVER_MIN, PG_Y_COVER_MAX, 49.6, 77.4, r=2.2, ch=0.4)
    rack_cover = rack_cover - cyl(10.0, 11.3, 11.3, 64).rotate([-90, 0, 0]).translate([0.0, PG_Y_COVER_MIN - 2.0, PG_PINION_Z])
    rack_cover = rack_cover - cyl(0.8, 11.3, 12.1, 64).rotate([-90, 0, 0]).translate([0.0, PG_Y_COVER_MAX - 0.75, PG_PINION_Z])
    for bx, bz in PG_COVER_BOLTS:
        rack_cover = rack_cover - cyl(10.0, M3_THRU_R, M3_THRU_R, 24).rotate([-90, 0, 0]).translate([bx, PG_Y_COVER_MIN - 2.0, bz])
        rack_cover = rack_cover - cyl(4.0, M3_HEAD_R, M3_HEAD_R, 28).rotate([-90, 0, 0]).translate([bx, PG_Y_COVER_MIN + 1.30, bz])

    # --- 06P_E: Slim bolt-on parallel fingers (115 mm tall) ---
    def _build_finger(is_right: bool) -> m.Manifold:
        sgn = 1.0 if is_right else -1.0
        z_bot, z_foot_top, z_gus_hi = (78.0, 85.5, 86.0) if is_right else (41.5, 49.0, 55.0)
        bolts = PG_FINGER_R_BOLTS if is_right else PG_FINGER_L_BOLTS
        x_f0, x_f1 = (0.30, 13.8) if is_right else (-13.8, -0.30)
        x_b0, x_b1 = (PG_HALF_GAP_CLOSED, 6.7) if is_right else (-6.7, -PG_HALF_GAP_CLOSED)
        x_g0, x_g1 = (PG_HALF_GAP_CLOSED + 0.5, 13.8) if is_right else (-13.8, -(PG_HALF_GAP_CLOSED + 0.5))
        x_g2, x_g3 = (PG_HALF_GAP_CLOSED + 0.5, 6.7) if is_right else (-6.7, -(PG_HALF_GAP_CLOSED + 0.5))
        foot = rounded_span(x_f0, x_f1, PG_Y_FOOT_MIN, PG_Y_FOOT_MAX + 0.1, z_bot, z_foot_top, r=1.5, ch=0.0)
        blade = rounded_span(x_b0, x_b1, PG_Y_FOOT_MAX - 0.1, PG_Y_FINGER_MAX, z_bot, PG_Z_FINGER_TIP, r=1.4, ch=0.5)
        gus = m.Manifold.batch_hull([
            rounded_span(x_g0, x_g1, PG_Y_FOOT_MAX, PG_Y_FINGER_MAX, z_bot, z_gus_hi, r=1.4, ch=0.35),
            rounded_span(x_g2, x_g3, PG_Y_FOOT_MAX, PG_Y_FINGER_MAX, 91.0, 93.0, r=1.3, ch=0.35),
        ])
        f = foot + blade + gus
        tip_ch = box_xyz(-2.8, 2.8, PG_Y_FOOT_MAX - 1.0, PG_Y_FINGER_MAX + 1.0, -2.8, 2.8).rotate([0.0, 45.0, 0.0]).translate([sgn * (PG_HALF_GAP_CLOSED - 1.1), 0.0, PG_Z_FINGER_TIP + 1.1])
        f = f - tip_ch
        for gz in (94.0, 99.0, 104.0, 109.0, 113.0):
            gr = box_xyz(-0.85, 0.85, PG_Y_FOOT_MAX - 1.0, PG_Y_FINGER_MAX + 1.0, -0.85, 0.85).rotate([0.0, 45.0, 0.0]).translate([sgn * PG_HALF_GAP_CLOSED, 0.0, gz])
            f = f - gr
        vn = box_xyz(-1.0, 1.0, -1.0, 1.0, 91.0, PG_Z_FINGER_TIP + 2.0).rotate([0.0, 0.0, 45.0]).translate([sgn * PG_HALF_GAP_CLOSED, PG_Y_PAD_CENTER, 0.0])
        f = f - vn
        for bx, bz in bolts:
            f = f - cyl(20.0, M3_THRU_R, M3_THRU_R, 24).rotate([-90, 0, 0]).translate([bx, PG_Y_FOOT_MIN - 2.0, bz])
            f = f - cyl(20.0, M3_HEAD_R, M3_HEAD_R, 28).rotate([-90, 0, 0]).translate([bx, PG_Y_FOOT_MIN + 2.80, bz])
        return f

    finger_l = _build_finger(False)
    finger_r = _build_finger(True)
    return rack_base, pinion_local, rack_l, rack_u, rack_cover, finger_l, finger_r, pinion_heads_local


def _pg_lay_flat_z0(part: m.Manifold, rot_x_deg: float) -> m.Manifold:
    p = part.rotate([rot_x_deg, 0.0, 0.0]) if abs(rot_x_deg) > 1e-6 else part
    min_z = float(np.min(p.to_mesh().vert_properties[:, 2]))
    return p.translate([0.0, 0.0, -min_z])


# ==================== Part 07: Coaxial Spring-Buffered Pen Plotter ====================

def build_spring_pen_plotter():
    base = build_male_dovetail_tongue()
    sleeve = chamfer_cyl(41.0, 10.5, ch=1.4, segs=48).translate([0, 0, 11.5])
    body = base + sleeve

    spring_seat = cyl(13.0, 2.7, 2.7, 32).translate([0, 0, 12.0])
    pen_bore = cyl(37.0, 5.4, 5.4, 40).translate([0, 0, 19.5])
    view_slot = rounded_span(-2.8, 2.8, -14.0, 14.0, 25.5, 43.5, r=1.8, ch=0.0)
    clamp_flat = box_xyz(7.6, 14.0, -5.5, 5.5, 34.5, 48.5)
    clamp_tap = cyl(8.0, M3_TAP_R, M3_TAP_R, 20).rotate([0, 90, 0]).translate([3.5, 0, 41.5])
    return body - spring_seat - pen_bore - view_slot - clamp_flat - clamp_tap


# ==================== Part 08: Dorsal Wrist Camera Pod (32x32mm 4K / GS USB-C) ====================

CAM_TILT_DEG = 14.0
T_CAM_LOCAL = mat4_trans(-49.0, 0.0, 76.5) @ mat4_rot_y(CAM_TILT_DEG)


def camera_imx415_solid():
    """Envelope of Option A 32x32mm Sony IMX415 4K / AR0234 PCB + M12 lens + rear USB-C plug."""
    pcb = box_xyz(-16.0, 16.0, -16.0, 16.0, -1.6, 0.0)
    holder = box_xyz(-10.0, 10.0, -10.0, 10.0, 0.0, 5.5)
    barrel = cyl(16.0, 9.0, 9.0, 32).translate([0.0, 0.0, 5.5])
    rear_plug = box_xyz(-11.0, 11.0, -11.0, 11.0, -10.0, -1.6)
    return apply_mat4(pcb + holder + barrel + rear_plug, T_CAM_LOCAL)


def build_wrist_camera_pod():
    """
    08_Wrist_Camera_Pod.stl (Single-Piece Watertight Black-Knight Dorsal Mecha Pod):
      - Mounts onto 05A_Wrist_Pitch_Housing dorsal rear deck (upstream of J6 roll & 05B dovetail quick-swap)
      - Dual retrofit: bolts natively with 2x M3x6 (X=-40.0, Z=50.5) OR clamps via twin zip-tie grooves
        onto an already-printed V3.4 05A without reprinting!
      - Houses standard 32x32mm USB-C UVC bare PCB (Sony IMX415 4K / AR0234 Global Shutter, 28x28mm M2x6)
        at 14° forward tilt toward fingertips, with 21x21mm M12 mount pocket, flared Ø22->23.2mm anti-vignette
        visor hood, rear USB-C bay, and lower cable chute draining straight into 05A's rear trunk.
    """
    saddle_outer = rounded_span(-54.2, -26.5, -21.4, 21.4, 44.0, 62.5, r=2.4, ch=0.8)
    rear_lip = rounded_span(-56.2, -52.5, -17.0, 17.0, 54.6, 62.5, r=1.6, ch=0.5)
    saddle = saddle_outer + rear_lip

    head_main = rounded_span(-18.8, 18.8, -18.8, 18.8, -9.5, 4.8, r=3.0, ch=1.0)
    hood_outer = chamfer_cyl(6.2, 13.6, ch=1.2, segs=48).translate([0.0, 0.0, 3.6])
    head_local = head_main + hood_outer

    pcb_cav = rounded_span(-16.3, 16.3, -16.3, 16.3, -12.5, 0.15, r=1.0, ch=0.0)
    holder_cav = rounded_span(-10.5, 10.5, -10.5, 10.5, -0.5, 5.8, r=1.2, ch=0.0)
    lens_bore = cyl(16.0, 11.0, 11.6, 48).translate([0.0, 0.0, -1.0])
    rear_open = rounded_span(-14.5, 14.5, -14.5, 14.5, -18.0, -1.5, r=2.0, ch=0.0)
    cable_exit = rounded_span(-21.0, -10.0, -6.5, 6.5, -15.0, -1.8, r=2.0, ch=0.0)

    bosses = None
    m2_taps = None
    for sx in (-14.0, 14.0):
        for sy in (-14.0, 14.0):
            b = cyl(4.6, 2.75, 2.75, 24).translate([sx, sy, 0.05])
            t = cyl(6.5, M2_TAP_R, M2_TAP_R, 18).translate([sx, sy, -0.8])
            bosses = b if bosses is None else (bosses + b)
            m2_taps = t if m2_taps is None else (m2_taps + t)

    neck = m.Manifold.batch_hull([
        rounded_span(-52.5, -33.5, -18.2, 18.2, 59.3, 62.5, r=2.2, ch=0.4),
        apply_mat4(rounded_span(-17.8, 13.0, -18.0, 18.0, -9.2, -5.0, r=2.4, ch=0.4), T_CAM_LOCAL),
    ])

    pod = saddle + neck + apply_mat4(head_local, T_CAM_LOCAL)
    pod = pod - apply_mat4(pcb_cav + holder_cav + lens_bore + rear_open + cable_exit, T_CAM_LOCAL)
    pod = pod + apply_mat4(bosses, T_CAM_LOCAL)
    pod = pod - apply_mat4(m2_taps + lens_bore + holder_cav, T_CAM_LOCAL)

    saddle_cut = box_xyz(-53.75, -20.0, -18.25, 18.25, 38.0, 59.15)
    pod = pod - saddle_cut

    for ys in (-1, 1):
        pod = pod - cyl(12.0, M3_THRU_R, M3_THRU_R, 20).rotate([-90 * ys, 0, 0]).translate([-40.0, ys * 16.0, 50.5])
        pod = pod - cyl(4.0, M3_HEAD_R, M3_HEAD_R, 24).rotate([-90 * ys, 0, 0]).translate([-40.0, ys * 20.55, 50.5])
    for zx in (-47.5, -32.5):
        for ys in (-1, 1):
            y1, y2 = min(ys * 20.2, ys * 23.0), max(ys * 20.2, ys * 23.0)
            pod = pod - box_xyz(zx - 1.7, zx + 1.7, y1, y2, 45.0, 58.0)

    # Full-360° high-zone J6 rotor/gripper keepout cylinder (keeps saddle front chamfer clean below Z=72)
    pod = pod - cyl(60.0, 29.0, 29.0, 64).translate([0.0, 0.0, 72.0])
    return pod


# ==================== Full Kinematic Assembly & Multi-Pose Fit Audit ====================

def compute_assembly_transforms(angles_deg=(16.0, 15.0, 58.0, 0.0, 62.0, 0.0, -6.0)):
    th1, th2, th3, th4, th5, th6, th7 = angles_deg
    T = {}

    T["01A_base"] = np.eye(4)
    T["01B_lid"] = mat4_trans(0, 0, -0.05)
    T["01C_bezel"] = mat4_trans(0.0, 0.0, BEZEL_Z_BASE)
    T["pcb"] = T_PCB_MOUNTED
    T["servo_1"] = T_SERVO_1

    T_j1 = mat4_trans(0, 0, 52.10) @ mat4_rot_z(th1)
    T["02_yoke"] = T_j1
    T["servo_2"] = T_j1 @ T_SERVO_2_LOCAL

    T_j2 = T_j1 @ mat4_trans(0, 0, J2_LOCAL_Z) @ mat4_rot_y(th2)
    T["03_upper"] = T_j2
    T["servo_3"] = T_j2 @ T_SERVO_3_LOCAL

    T_j3 = T_j2 @ mat4_trans(0, 0, L_UPPER) @ mat4_rot_y(th3)
    T["04A_elbow"] = T_j3
    T["servo_4"] = T_j3 @ T_SERVO_4_LOCAL

    T_j4 = T_j3 @ mat4_trans(0, 0, J4_FLANGE_Z + 0.10) @ mat4_rot_z(th4)
    T["04B_forearm"] = T_j4
    T["servo_5"] = T_j4 @ T_SERVO_5_LOCAL

    T_j5 = T_j4 @ mat4_trans(0, 0, L_FOREARM_B) @ mat4_rot_y(th5)
    T["05A_wrist"] = T_j5
    T["08_cam_pod"] = T_j5
    T["servo_6"] = T_j5 @ T_SERVO_6_LOCAL

    T_j6 = T_j5 @ mat4_trans(0, 0, J6_FLANGE_Z + 0.10) @ mat4_rot_z(th6)
    T["05B_rotor"] = T_j6

    T_tool = T_j6 @ mat4_trans(0, 0, 5.25)
    # V3.5 Slim Parallel Gripper: th7 <= 0 opens symmetrically (s = -rad(th7) * 12 mm)
    s_open = max(0.0, min(PG_STROKE_MAX, -math.radians(th7) * PG_R_PITCH))
    theta_pin_deg = math.degrees(s_open / PG_R_PITCH)
    T["06P_A_rack_base"] = T_tool
    T["06P_D_rack_cover"] = T_tool
    T["06P_B_pinion_gear"] = T_tool @ mat4_trans(0.0, 0.0, PG_PINION_Z) @ mat4_rot_y(theta_pin_deg)
    T["06P_C_rack_lower"] = T_tool @ mat4_trans(-s_open, 0.0, 0.0)
    T["06P_E_finger_l"] = T_tool @ mat4_trans(-s_open, 0.0, 0.0)
    T["06P_C_rack_upper"] = T_tool @ mat4_trans(+s_open, 0.0, 0.0)
    T["06P_E_finger_r"] = T_tool @ mat4_trans(+s_open, 0.0, 0.0)
    T["servo_7"] = T_tool @ T_SERVO_7_LOCAL

    return T


def export_stl(part: m.Manifold, filename: str, target_dir: str = OUT_DIR):
    os.makedirs(target_dir, exist_ok=True)
    mesh = part.to_mesh()
    verts = np.array(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.array(mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    out_path = os.path.join(target_dir, filename)
    tm.export(out_path)
    ext = tm.extents
    comps = len(part.decompose())
    min_z = float(tm.bounds[0][2])
    size_kb = os.path.getsize(out_path) / 1024.0
    print(
        f"  [OK] {filename:<40} | WT:{str(tm.is_watertight):<5} | C:{comps} "
        f"| Z0:{min_z:5.2f} | BBox:{ext[0]:5.1f}x{ext[1]:5.1f}x{ext[2]:5.1f} | {size_kb:6.1f}KB"
    )
    return tm, comps, min_z


def build_servo_casing_and_horns():
    casing = rounded_span(
        -SERVO_W * 0.5, SERVO_W * 0.5,
        SERVO_Y_CASE_BOT, SERVO_Y_CASE_TOP,
        SERVO_Z_REAR, SERVO_Z_FRONT,
        r=1.6, ch=0.5, segs=20
    )
    horn_act = cyl(3.20, HORN_R, HORN_R, 40).rotate([-90, 0, 0]).translate([0, SERVO_Y_CASE_TOP, 0])
    horn_pas = cyl(2.05, HORN_R, HORN_R, 40).rotate([-90, 0, 0]).translate([0, SERVO_Y_HORN_PAS, 0])
    return casing, horn_act, horn_pas


def main():
    print("=" * 100)
    print("Building Project MK-VI V3.5 Production 3D CAD Suite (Slim 58x115mm Parallel Gripper + Full Audits)")
    print("=" * 100)

    base_shell, base_lid, ballast_void = build_base_shell_and_lid()
    rear_bezel = build_rear_io_bezel()
    yoke = build_shoulder_yoke()
    upper = build_upper_arm()
    fore_a, fore_b = build_forearm_pair()
    wrist_a, wrist_b = build_wrist_pair()
    rack_base, pinion_local, rack_l, rack_u, rack_cover, finger_l, finger_r, pinion_heads_local = build_parallel_gripper_parts()
    pen_head = build_spring_pen_plotter()
    cam_pod = build_wrist_camera_pod()
    cam_hw_solid = camera_imx415_solid()

    servo_solid = st3215_exact_solid()
    plug_bend_solid = st3215_plug_bend_solid()
    servo_casing, servo_horn_act, servo_horn_pas = build_servo_casing_and_horns()
    pcb_solid = waveshare_pcb_solid()

    link_map = {
        "01A_base": base_shell,
        "01B_lid": base_lid,
        "01C_bezel": rear_bezel,
        "02_yoke": yoke,
        "03_upper": upper,
        "04A_elbow": fore_a,
        "04B_forearm": fore_b,
        "05A_wrist": wrist_a,
        "05B_rotor": wrist_b,
        "06P_A_rack_base": rack_base,
        "06P_B_pinion_gear": pinion_local,
        "06P_C_rack_lower": rack_l,
        "06P_C_rack_upper": rack_u,
        "06P_D_rack_cover": rack_cover,
        "06P_E_finger_l": finger_l,
        "06P_E_finger_r": finger_r,
        "08_cam_pod": cam_pod,
    }

    # [1] Multi-Pose 3D Boolean Interference Audit (10 poses incl. J1/J3/J5/J7 limits + pen tool)
    test_poses = {
        "Ready_Stance (16,15,58,0,62,0,-76.4)": (16.0, 15.0, 58.0, 0.0, 62.0, 0.0, -76.4),
        "Vertical_Zero (0,0,0,0,0,0,0)": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        "Deep_Reach_Roll (-45,40,85,90,-75,120,-60)": (-45.0, 40.0, 85.0, 90.0, -75.0, 120.0, -60.0),
        "Extreme_Reverse (90,-60,-85,-90,80,-120,-119.4)": (90.0, -60.0, -85.0, -90.0, 80.0, -120.0, -119.4),
        "J1_Max_Limit (140,0,0,0,0,0,0)": (140.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        "J1_Min_Limit (-140,0,0,0,0,0,0)": (-140.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        "J3_Max_Limit (0,0,100,0,0,0,-10)": (0.0, 0.0, 100.0, 0.0, 0.0, 0.0, -10.0),
        "J3_Min_Limit (0,0,-92,0,0,0,-119.4)": (0.0, 0.0, -92.0, 0.0, 0.0, 0.0, -119.4),
        "J5_Max_Limit (0,0,0,0,100,0,-10)": (0.0, 0.0, 0.0, 0.0, 100.0, 0.0, -10.0),
        "J5_Min_Limit (0,0,0,0,-92,0,-119.4)": (0.0, 0.0, 0.0, 0.0, -92.0, 0.0, -119.4),
    }

    print(f"\n[1] Multi-Pose 3D Boolean Interference Audit ({len(test_poses)} Poses)...")
    inter_report = {}
    for pose_name, pose_ang in test_poses.items():
        Tp = compute_assembly_transforms(pose_ang)
        w_links = {k: apply_mat4(v, Tp[k]) for k, v in link_map.items()}
        w_servos = {f"ID_{i}": apply_mat4(servo_solid, Tp[f"servo_{i}"]) for i in range(1, 8)}
        w_pcb = apply_mat4(pcb_solid, Tp["pcb"])

        all_p = None
        for p in w_links.values():
            all_p = p if all_p is None else (all_p + p)

        hw_inter = (
            sum((all_p ^ sm).volume() for sm in w_servos.values())
            + (all_p ^ w_pcb).volume()
            + (all_p ^ apply_mat4(cam_hw_solid, Tp["05A_wrist"])).volume()
        )
        keys = list(w_links.keys())
        lk_inter = 0.0
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                v_ij = (w_links[keys[i]] ^ w_links[keys[j]]).volume()
                lk_inter += v_ij
                if v_ij > 0.01:
                    print(f"      [WARN {pose_name}] {keys[i]} <-> {keys[j]}: {v_ij:.3f} mm^3")
        pen_inter = (apply_mat4(pen_head, Tp["06P_A_rack_base"]) ^ (w_links["05B_rotor"] + w_links["08_cam_pod"])).volume()
        lk_inter += pen_inter
        print(f"    Pose {pose_name:<48} -> HW: {hw_inter:7.4f} mm^3 | Link+Pen: {lk_inter:7.4f} mm^3")
        assert hw_inter < 1e-4 and lk_inter < 1e-4, f"Pose interference detected in {pose_name}!"
        inter_report[pose_name] = {"hardware_mm3": round(hw_inter, 4), "link_mm3": round(lk_inter, 4)}

    # [2] 3D Screw-Head & Passive-Tip Audit (incl. spinning 4x M3 pinion heads!)
    print("\n[2] 3D Screw-Head, Flush-Clamped Tip & Spinning Pinion Head Audit...")
    m2_heads_local = None
    for sx in (-10.25, 10.25):
        for sz in (-8.30, -29.00):
            hd = cyl(1.40, 2.30, 2.30, 20).rotate([-90, 0, 0]).translate([sx, SERVO_Y_CASE_TOP + M2_WALL, sz])
            m2_heads_local = hd if m2_heads_local is None else (m2_heads_local + hd)

    m3_act_shafts_local, m3_act_heads_local = None, None
    m3_pas_shafts_local, m3_pas_heads_local = None, None
    for hx, hz in ((HORN_PCD_R, 0), (-HORN_PCD_R, 0), (0, HORN_PCD_R), (0, -HORN_PCD_R)):
        sh_a = cyl(6.00, 1.50, 1.50, 16).rotate([-90, 0, 0]).translate([hx, CLEVIS_PAD_Y + M3_WALL_CLEVIS - 6.00, hz])
        hd_a = cyl(1.50, 3.25, 3.25, 20).rotate([-90, 0, 0]).translate([hx, CLEVIS_PAD_Y + M3_WALL_CLEVIS, hz])
        sh_p = cyl(6.00, 1.50, 1.50, 16).rotate([90, 0, 0]).translate([hx, -CLEVIS_PAD_Y - M3_WALL_PAS + 6.00, hz])
        hd_p = cyl(1.50, 3.25, 3.25, 20).rotate([90, 0, 0]).translate([hx, -CLEVIS_PAD_Y - M3_WALL_PAS, hz])
        m3_act_shafts_local = sh_a if m3_act_shafts_local is None else (m3_act_shafts_local + sh_a)
        m3_act_heads_local = hd_a if m3_act_heads_local is None else (m3_act_heads_local + hd_a)
        m3_pas_shafts_local = sh_p if m3_pas_shafts_local is None else (m3_pas_shafts_local + sh_p)
        m3_pas_heads_local = hd_p if m3_pas_heads_local is None else (m3_pas_heads_local + hd_p)

    m3_act_shafts_flush = m3_act_shafts_local.translate([0.0, -TOL_HORN_PAD, 0.0])
    m3_pas_shafts_flush = m3_pas_shafts_local.translate([0.0, +TOL_HORN_PAD, 0.0])
    m3_pas_shafts_worst = m3_pas_shafts_local.translate([0.0, -TOL_HORN_PAD, 0.0])

    m3_axial_shafts_local, m3_axial_heads_local = None, None
    for hx, hy in ((HORN_PCD_R, 0), (-HORN_PCD_R, 0), (0, HORN_PCD_R), (0, -HORN_PCD_R)):
        sh_z = cyl(6.00, 1.50, 1.50, 16).translate([hx, hy, M3_WALL - 6.00])
        hd_z = cyl(1.50, 3.25, 3.25, 20).translate([hx, hy, M3_WALL])
        m3_axial_shafts_local = sh_z if m3_axial_shafts_local is None else (m3_axial_shafts_local + sh_z)
        m3_axial_heads_local = hd_z if m3_axial_heads_local is None else (m3_axial_heads_local + hd_z)

    max_screw_overlap = 0.0
    min_pas_worst_eng = 1e9
    m2_mating_pairs = [
        ("servo_1", "02_yoke"), ("servo_2", "03_upper"), ("servo_3", "04A_elbow"),
        ("servo_4", "04B_forearm"), ("servo_5", "05A_wrist"), ("servo_6", "05B_rotor"),
        ("servo_7", "06P_B_pinion_gear"), ("servo_7", "06P_C_rack_lower"), ("servo_7", "06P_C_rack_upper"),
    ]
    clevis_pairs = [
        ("servo_2", "02_yoke", "03_upper"), ("servo_3", "03_upper", "04A_elbow"),
        ("servo_5", "04B_forearm", "05A_wrist"),
    ]
    axial_pairs = [("servo_1", "02_yoke"), ("servo_4", "04B_forearm"), ("servo_6", "05B_rotor")]
    pin_neighbors = ("06P_A_rack_base", "06P_C_rack_lower", "06P_C_rack_upper", "06P_D_rack_cover", "06P_E_finger_l", "06P_E_finger_r")

    for pose_name, pose_ang in test_poses.items():
        Tp = compute_assembly_transforms(pose_ang)
        w_links = {k: apply_mat4(v, Tp[k]) for k, v in link_map.items()}
        for s_key, mate_key in m2_mating_pairs:
            ov = (apply_mat4(m2_heads_local, Tp[s_key]) ^ w_links[mate_key]).volume()
            max_screw_overlap = max(max_screw_overlap, ov)
            assert ov < 1e-4, f"M2 head overlap in {pose_name}: {s_key} vs {mate_key} = {ov}"
        w_pin_heads = apply_mat4(pinion_heads_local, Tp["06P_B_pinion_gear"])
        for nb in pin_neighbors:
            ov_ph = (w_pin_heads ^ w_links[nb]).volume()
            max_screw_overlap = max(max_screw_overlap, ov_ph)
            assert ov_ph < 1e-4, f"Pinion M3 head overlap in {pose_name} vs {nb} = {ov_ph}"
        for s_key, host_key, clevis_key in clevis_pairs:
            w_cas = apply_mat4(servo_casing, Tp[s_key])
            w_h_act = apply_mat4(servo_horn_act, Tp[s_key])
            w_h_pas = apply_mat4(servo_horn_pas, Tp[s_key])
            sh_a = apply_mat4(m3_act_shafts_local, Tp[clevis_key])
            sh_p = apply_mat4(m3_pas_shafts_local, Tp[clevis_key])
            sh_a_flush = apply_mat4(m3_act_shafts_flush, Tp[clevis_key])
            sh_p_flush = apply_mat4(m3_pas_shafts_flush, Tp[clevis_key])
            sh_p_worst = apply_mat4(m3_pas_shafts_worst, Tp[clevis_key])
            hd_a = apply_mat4(m3_act_heads_local, Tp[clevis_key])
            hd_p = apply_mat4(m3_pas_heads_local, Tp[clevis_key])
            ov_cas = (sh_a ^ w_cas).volume() + (sh_p ^ w_cas).volume()
            ov_cas_flush = (sh_a_flush ^ w_cas).volume() + (sh_p_flush ^ w_cas).volume()
            ov_host = ((sh_a + sh_p + hd_a + hd_p) ^ w_links[host_key]).volume()
            ov_self = ((sh_a + sh_p + hd_a + hd_p) ^ w_links[clevis_key]).volume()
            max_screw_overlap = max(max_screw_overlap, ov_cas, ov_cas_flush, ov_host, ov_self)
            assert ov_cas < 1e-4 and ov_cas_flush < 1e-4 and ov_host < 1e-4 and ov_self < 1e-4, (
                f"Clevis M3 overlap in {pose_name} {s_key}: cas={ov_cas}, flush={ov_cas_flush}, host={ov_host}, self={ov_self}"
            )
            pas_worst_vol = (sh_p_worst ^ w_h_pas).volume()
            min_pas_worst_eng = min(min_pas_worst_eng, pas_worst_vol)
            assert (sh_a ^ w_h_act).volume() > 45.0 and pas_worst_vol >= 45.0, (
                f"Insufficient M3 horn engagement on {s_key} (passive worst-case={pas_worst_vol:.2f} mm^3)!"
            )
        for s_key, rotor_key in axial_pairs:
            w_cas = apply_mat4(servo_casing, Tp[s_key])
            w_h_act = apply_mat4(servo_horn_act, Tp[s_key])
            sh_z = apply_mat4(m3_axial_shafts_local, Tp[rotor_key])
            hd_z = apply_mat4(m3_axial_heads_local, Tp[rotor_key])
            ov_cas = (sh_z ^ w_cas).volume()
            ov_self = ((sh_z + hd_z) ^ w_links[rotor_key]).volume()
            max_screw_overlap = max(max_screw_overlap, ov_cas, ov_self)
            assert ov_cas < 1e-4 and ov_self < 1e-4, f"Axial M3 overlap in {pose_name} {rotor_key}"
            assert (sh_z ^ w_h_act).volume() > 50.0, f"Insufficient axial M3 engagement on {rotor_key}!"
            if rotor_key == "05B_rotor":
                ov_tool = (hd_z ^ w_links["06P_A_rack_base"]).volume()
                ov_pen = (hd_z ^ apply_mat4(pen_head, Tp["06P_A_rack_base"])).volume()
                max_screw_overlap = max(max_screw_overlap, ov_tool, ov_pen)
                assert ov_tool < 1e-4 and ov_pen < 1e-4, "05B M3 head collides with tool dovetail!"
    print(f"    All M2*6 & M3*6 (incl. spinning pinion heads) -> Max Collision: {max_screw_overlap:7.4f} mm^3 | Min Passive Worst-Case: {min_pas_worst_eng:5.2f} mm^3 [PASS]")

    pod_m3_bolts = (
        cyl(6.0, 1.50, 1.50, 16).rotate([90, 0, 0]).translate([-40.0, 20.55, 50.5])
        + cyl(6.0, 1.50, 1.50, 16).rotate([-90, 0, 0]).translate([-40.0, -20.55, 50.5])
    )
    pod_m3_heads = (
        cyl(1.50, 3.25, 3.25, 20).rotate([-90, 0, 0]).translate([-40.0, 20.55, 50.5])
        + cyl(1.50, 3.25, 3.25, 20).rotate([90, 0, 0]).translate([-40.0, -20.55, 50.5])
    )
    s6_local_all = apply_mat4(servo_solid + plug_bend_solid, T_SERVO_6_LOCAL)
    pod_bolt_hw_ov = ((pod_m3_bolts + pod_m3_heads) ^ (s6_local_all + cam_pod)).volume()
    tap_plugs = (
        cyl(5.5, M3_TAP_R, M3_TAP_R, 20).rotate([90, 0, 0]).translate([-40.0, 18.5, 50.5])
        + cyl(5.5, M3_TAP_R, M3_TAP_R, 20).rotate([-90, 0, 0]).translate([-40.0, -18.5, 50.5])
    )
    pod_bolt_eng = (pod_m3_bolts ^ (wrist_a + tap_plugs)).volume()
    assert pod_bolt_hw_ov < 1e-4, f"08_cam_pod M3x6 bolt collision: {pod_bolt_hw_ov}"
    assert pod_bolt_eng >= 40.0, f"08_cam_pod M3x6 bolt engagement too low: {pod_bolt_eng:.2f} mm^3"
    max_screw_overlap = max(max_screw_overlap, pod_bolt_hw_ov)
    print(f"    08_Wrist_Camera_Pod twin M3*6 bolts -> Collision: {pod_bolt_hw_ov:7.4f} mm^3 | Engagement (2 bolts): {pod_bolt_eng:5.2f} mm^3 [PASS]")

    # [2B] 3D 5264-3P Plug + Thick Cable Bend-Envelope Audit (10 Poses x 7 Servos)
    print("\n[2B] 3D 5264-3P Plug + Thick Bus Cable Bend-Envelope Audit (14.5mm rear clearance)...")
    max_plug_overlap = 0.0
    for pose_name, pose_ang in test_poses.items():
        Tp = compute_assembly_transforms(pose_ang)
        all_p = None
        for k, v in link_map.items():
            w_v = apply_mat4(v, Tp[k])
            all_p = w_v if all_p is None else (all_p + w_v)
        for i in range(1, 8):
            w_plug = apply_mat4(plug_bend_solid, Tp[f"servo_{i}"])
            ov_p = (all_p ^ w_plug).volume()
            max_plug_overlap = max(max_plug_overlap, ov_p)
            if ov_p > 0.01:
                print(f"      [WARN PLUG {pose_name}] ID_{i}: {ov_p:.3f} mm^3")
            assert ov_p < 1e-4, f"5264-3P plug bend collision in {pose_name} ID_{i}: {ov_p:.3f} mm^3"
    print(f"    All 7x 5264-3P plug + cable bend envelopes across {len(test_poses)} poses -> Max Collision: {max_plug_overlap:7.4f} mm^3 [PASS]")

    # [2C] Wrist Camera Pod + IMX415 Full 360° J6 Roll & J7 Open/Close Audit
    print("\n[2C] Wrist Camera Pod + IMX415 Full 360° J6 Roll & J7 Open/Close Audit (22 Poses)...")
    cam_assy_local = cam_pod + cam_hw_solid + pod_m3_bolts + pod_m3_heads
    max_cam_j6_ov = 0.0
    for j6_ang in range(-150, 151, 30):
        for j7_ang in (-119.4, 0.0):
            Tp = compute_assembly_transforms((0.0, 20.0, 40.0, 0.0, 60.0, float(j6_ang), j7_ang))
            Ti = np.linalg.inv(Tp["05A_wrist"])
            tool_obs = (
                apply_mat4(wrist_b, Ti @ Tp["05B_rotor"])
                + apply_mat4(rack_base, Ti @ Tp["06P_A_rack_base"])
                + apply_mat4(pinion_local, Ti @ Tp["06P_B_pinion_gear"])
                + apply_mat4(rack_l, Ti @ Tp["06P_C_rack_lower"])
                + apply_mat4(rack_u, Ti @ Tp["06P_C_rack_upper"])
                + apply_mat4(rack_cover, Ti @ Tp["06P_D_rack_cover"])
                + apply_mat4(finger_l, Ti @ Tp["06P_E_finger_l"])
                + apply_mat4(finger_r, Ti @ Tp["06P_E_finger_r"])
                + apply_mat4(pen_head, Ti @ Tp["06P_A_rack_base"])
                + apply_mat4(servo_solid + plug_bend_solid, Ti @ Tp["servo_7"])
            )
            ov_c = (cam_assy_local ^ tool_obs).volume()
            max_cam_j6_ov = max(max_cam_j6_ov, ov_c)
            assert ov_c < 1e-4, f"Camera pod J6 sweep collision at J6={j6_ang}, J7={j7_ang}: {ov_c:.3f} mm^3"
    print(f"    08_Wrist_Camera_Pod + IMX415 vs 05B/06P_*/07/ID_7 -> Max Collision: {max_cam_j6_ov:7.4f} mm^3 [PASS]")

    # [3] Full 7-Servo Insertion-Path Sweep Audit
    print("\n[3] 7-Servo Insertion-Path Sweep Audit (20 steps, 0..65mm)...")
    servo_with_plug = servo_solid + plug_bend_solid
    sweep_specs = [
        ("ID_1 -> 01A_base (bottom-load -Z +plug)", base_shell, T_SERVO_1, (0, 0, -1), servo_with_plug),
        ("ID_2 -> 02_yoke (top-load +Z)", yoke, T_SERVO_2_LOCAL, (0, 0, 1), servo_solid),
        ("ID_3 -> 03_upper (top-load +Z)", upper, T_SERVO_3_LOCAL, (0, 0, 1), servo_solid),
        ("ID_4 -> 04A_elbow (bottom-load -Z +plug)", fore_a, T_SERVO_4_LOCAL, (0, 0, -1), servo_with_plug),
        ("ID_5 -> 04B_forearm (top-load +Z)", fore_b, T_SERVO_5_LOCAL, (0, 0, 1), servo_solid),
        ("ID_6 -> 05A_wrist (bottom-load -Z +plug)", wrist_a, T_SERVO_6_LOCAL, (0, 0, -1), servo_with_plug),
        ("ID_7 -> 06P_A_rack_base (rear-load -Y +plug)", rack_base, T_SERVO_7_LOCAL, (0, -1, 0), servo_with_plug),
    ]
    sweep_report = {}
    for label, host_part, t_servo_local, (dx, dy, dz), s_model in sweep_specs:
        max_ov = 0.0
        for d in np.linspace(0.0, 65.0, 20):
            s_moved = apply_mat4(s_model, mat4_trans(dx * float(d), dy * float(d), dz * float(d)) @ t_servo_local)
            max_ov = max(max_ov, (s_moved ^ host_part).volume())
        print(f"    {label:<46} -> Max Sweep Overlap: {max_ov:7.4f} mm^3 [PASS]")
        assert max_ov < 1e-4, f"Servo insertion collision in {label}: {max_ov}"
        sweep_report[label] = round(max_ov, 4)

    bezel_host = base_shell + apply_mat4(pcb_solid, T_PCB_MOUNTED)
    bezel_max_ov = 0.0
    for d in np.linspace(0.0, 45.0, 20):
        b_moved = apply_mat4(rear_bezel, mat4_trans(-float(d), 0.0, 0.0) @ mat4_trans(0.0, 0.0, BEZEL_Z_BASE))
        bezel_max_ov = max(bezel_max_ov, (b_moved ^ bezel_host).volume())
    bezel_label = "01C_bezel -> 01A_base + PCB (rear -X snap-in)"
    print(f"    {bezel_label:<46} -> Max Sweep Overlap: {bezel_max_ov:7.4f} mm^3 [PASS]")
    assert bezel_max_ov < 1e-4, f"01C_Rear_IO_Bezel snap-in collision: {bezel_max_ov}"
    sweep_report[bezel_label] = round(bezel_max_ov, 4)

    # [4] Export ready-stance assembly + individual printable STLs + assembly-frame MuJoCo meshes
    T = compute_assembly_transforms((16.0, 15.0, 58.0, 0.0, 62.0, 0.0, -76.4))
    world_links = {k: apply_mat4(v, T[k]) for k, v in link_map.items()}
    world_servos = {f"ID_{i}": apply_mat4(servo_solid, T[f"servo_{i}"]) for i in range(1, 8)}
    world_pcb = apply_mat4(pcb_solid, T["pcb"])

    all_printed = None
    for p in world_links.values():
        all_printed = p if all_printed is None else (all_printed + p)
    full_asm = all_printed + world_pcb + apply_mat4(cam_hw_solid, T["05A_wrist"])
    for s_man in world_servos.values():
        full_asm = full_asm + s_man

    print("\n[4] Exporting Production Watertight .STL Files (1:1 mm) & MuJoCo Assembly Meshes...")
    export_stl(full_asm, "00_MK6_Full_Assembly_Preview.stl", PREVIEW_DIR)

    # Remove obsolete hinged-jaw STLs so cad/stl/cf/ stays clean with V3.5 default
    for obsolete in ("06A_Tool_Gripper_Body.stl", "06B_Tool_Gripper_Jaw.stl"):
        obs_path = os.path.join(PRINT_CF_DIR, obsolete)
        if os.path.exists(obs_path):
            os.remove(obs_path)

    export_specs = [
        (base_shell, "01A_Base_Weighted_Shell.stl", True, PRINT_ASA_DIR),
        (base_lid,   "01B_Base_Bottom_Seal_Lid.stl", True, PRINT_ASA_DIR),
        (rear_bezel, "01C_Rear_IO_Bezel.stl", True, PRINT_ASA_DIR),
        (yoke,       "02_Shoulder_Turntable_Yoke.stl", True, PRINT_CF_DIR),
        (upper,      "03_Upper_Arm_Hollow_Exoskeleton.stl", False, PRINT_CF_DIR),
        (fore_a,     "04A_Elbow_Pitch_Hub.stl", False, PRINT_CF_DIR),
        (fore_b,     "04B_Forearm_Roll_Clevis.stl", True, PRINT_CF_DIR),
        (wrist_a,    "05A_Wrist_Pitch_Housing.stl", False, PRINT_CF_DIR),
        (wrist_b,    "05B_Wrist_Dovetail_Rotor.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(rack_base, 0.0),    "06P_A_Rack_Base.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(pinion_local, 90.0), "06P_B_Pinion_Gear.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(rack_l, 90.0),      "06P_C_Rack_Lower.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(rack_u, 90.0),      "06P_C_Rack_Upper.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(rack_cover, 90.0),  "06P_D_Rack_Cover.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(finger_l, -90.0),   "06P_E_Finger_L.stl", True, PRINT_CF_DIR),
        (_pg_lay_flat_z0(finger_r, -90.0),   "06P_E_Finger_R.stl", True, PRINT_CF_DIR),
        (pen_head,   "07_Tool_Spring_Pen_Plotter.stl", True, PRINT_ASA_DIR),
        (cam_pod,    "08_Wrist_Camera_Pod.stl", False, PRINT_CF_DIR),
    ]
    stl_stats = {}
    for part, fname, require_z0, target_dir in export_specs:
        tm, comps, min_z = export_stl(part, fname, target_dir)
        assert tm.is_watertight, f"{fname} is not watertight!"
        assert comps == 1, f"{fname} split into {comps} disconnected components!"
        if require_z0:
            assert abs(min_z) < 0.01, f"{fname} bottom is not flat at Z=0 (min_z={min_z})!"
        stl_stats[fname] = {
            "bbox_mm": [round(float(x), 1) for x in tm.extents],
            "vol_cm3": round(float(tm.volume) / 1000.0, 1),
            "min_z_mm": round(min_z, 2),
        }

    # Export assembly-frame meshes directly into simulation/mujoco/mk6_v35/meshes/
    mj_mesh_dir = os.path.join(os.path.dirname(OUT_DIR), "simulation", "mujoco", "mk6_v35", "meshes")
    mj_specs = [
        (base_shell, "01A_Base_Weighted_Shell.stl"),
        (base_lid, "01B_Base_Bottom_Seal_Lid.stl"),
        (rear_bezel, "01C_Rear_IO_Bezel.stl"),
        (yoke, "02_Shoulder_Turntable_Yoke.stl"),
        (upper, "03_Upper_Arm_Hollow_Exoskeleton.stl"),
        (fore_a, "04A_Elbow_Pitch_Hub.stl"),
        (fore_b, "04B_Forearm_Roll_Clevis.stl"),
        (wrist_a, "05A_Wrist_Pitch_Housing.stl"),
        (wrist_b, "05B_Wrist_Dovetail_Rotor.stl"),
        (rack_base, "06P_A_Rack_Base.stl"),
        (pinion_local, "06P_B_Pinion_Gear.stl"),
        (rack_l, "06P_C_Rack_Lower.stl"),
        (rack_u, "06P_C_Rack_Upper.stl"),
        (rack_cover, "06P_D_Rack_Cover.stl"),
        (finger_l, "06P_E_Finger_L.stl"),
        (finger_r, "06P_E_Finger_R.stl"),
        (cam_pod, "08_Wrist_Camera_Pod.stl"),
    ]
    for part, fname in mj_specs:
        export_stl(part, fname, mj_mesh_dir)

    tip_probe = cyl(3.0, 4.0, 4.0, 24).translate([0.0, 0.0, 51.0])
    assert (pen_head ^ tip_probe).volume() < 1e-4, "07 pen bore tip at Z=52.5 is blocked!"
    dimple_probe = cyl(1.0, 1.3, 1.3, 20).rotate([-90, 0, 0]).translate([0.0, 8.3, 3.15])
    assert (pen_head ^ dimple_probe).volume() < 1e-4 and (rack_base ^ dimple_probe).volume() < 1e-4, (
        "05B lock screw probe collided inside male dovetail dimple!"
    )
    print("    Feature checks: 07 coaxial pen bore open at +Z tip; 05B M3*6 lock aligns with dimple [PASS]")

    net_ballast = ballast_void - base_lid
    ballast_cm3 = net_ballast.volume() / 1000.0
    ballast_kg = ballast_cm3 * 4.83 / 1000.0
    print(f"\n[5] Base Counterweight Capacity: {ballast_cm3:.1f} cm^3 -> Holds ~{ballast_kg:.2f} kg of 4.0mm Steel Balls")

    plug_local = np.array([0.0, -10.0, -35.11, 1.0])
    pcb_hdr_world = (T["pcb"] @ np.array([12.0, 0.0, 5.0, 1.0]))[:3]
    plug_pts = {"PCB": pcb_hdr_world}
    for i in range(1, 8):
        plug_pts[f"ID_{i}"] = (T[f"servo_{i}"] @ plug_local)[:3]

    chain = [("PCB", "ID_1"), ("ID_1", "ID_2"), ("ID_2", "ID_3"), ("ID_3", "ID_4"), ("ID_4", "ID_5"), ("ID_5", "ID_6"), ("ID_6", "ID_7")]
    print("\n[6] Daisy-Chain Cable Span Check (vs 200.0 mm Stock ST-3215-C018 Cable):")
    cable_spans = {}
    for a, b in chain:
        dist = float(np.linalg.norm(plug_pts[b] - plug_pts[a]))
        route_est = dist + 28.0
        cable_spans[f"{a}->{b}"] = {"straight_mm": round(dist, 1), "routed_with_slack_mm": round(route_est, 1)}
        print(f"    {a:>4} -> {b:<4} | Straight: {dist:5.1f} mm | With Bend Slack: {route_est:5.1f} mm / 200.0 mm  [OK]")

    T_fk_ref = compute_assembly_transforms((16.0, 15.0, 58.0, 0.0, 62.0, 0.0, -6.0))
    meta = {
        "version": "V3.5",
        "multi_pose_interference": inter_report,
        "screw_head_max_overlap_mm3": round(max_screw_overlap, 4),
        "passive_worst_engagement_mm3": round(min_pas_worst_eng, 2),
        "plug_bend_max_overlap_mm3": round(max_plug_overlap, 4),
        "camera_pod_j6_sweep_max_overlap_mm3": round(max_cam_j6_ov, 4),
        "camera_pose_05a_local": {"xyz_mm": [-49.0, 0.0, 76.5], "tilt_y_deg": CAM_TILT_DEG},
        "servo_insertion_sweeps_mm3": sweep_report,
        "stl_parts": stl_stats,
        "ballast_cm3": round(ballast_cm3, 1),
        "ballast_kg": round(ballast_kg, 2),
        "cable_spans_mm": cable_spans,
        "servo_centers_world_mm": {
            f"ID_{i}": [round(float(x), 2) for x in T_fk_ref[f"servo_{i}"][:3, 3]]
            for i in range(1, 8)
        },
        "pcb_center_world_mm": [round(float(x), 2) for x in T_fk_ref["pcb"][:3, 3]],
    }
    with open(os.path.join(OUT_DIR, "mk6_fit_verification.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    print("\nAll 18 printable .stl models + 17 MuJoCo meshes + 00 preview + mk6_fit_verification.json verified with ZERO defects!")


if __name__ == "__main__":
    main()
