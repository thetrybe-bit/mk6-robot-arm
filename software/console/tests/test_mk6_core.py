"""Comprehensive unit tests for MK-VI V3.4 core kinematics, STS3215 protocol, and pen plotter."""

import copy
import json
import math
import os
import sys
from unittest import mock as umock
import unittest
import numpy as np

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(os.path.dirname(APP_DIR))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from mk6_core import (
    PRESETS,
    PhysicsWorld,
    STS3215Bus,
    detect_active_chain,
    forward_kinematics,
    generate_writing_plan,
    solve_dynamic_velocity_step,
    solve_ik,
)
from mk6_core.sts3215 import deg_to_ticks, ticks_to_deg
from mk6_core.config import DEFAULT_CONFIG
from mk6_core.kinematics import _check_desk_and_base_safety, estimate_j2_torque_kgcm
from mk6_core.sts3215 import (
    INST_SYNC_WRITE,
    REG_ACCEL,
    REG_GOAL_POS,
    REG_ID,
    REG_LOCK,
    REG_MAX_ANGLE,
    REG_MAX_TORQUE,
    REG_MIN_ANGLE,
    REG_MODE,
    REG_OFS,
    REG_PRESENT_POS,
    REG_TORQUE_ENABLE,
    REG_TORQUE_LIMIT,
    build_packet,
    deg_to_ticks,
    list_serial_ports,
    parse_status_packet,
    ticks_to_deg,
)


class MockSerialPort:
    """In-memory Feetech STS3215 serial emulator for deterministic protocol verification."""

    def __init__(self) -> None:
        self.is_open = True
        self.written_packets = []
        self.rx_buf = bytearray()
        self.mem = {1: bytearray(80)}
        self.mem[1][REG_ID] = 1
        self.mem[1][REG_LOCK] = 1
        # Present position = 2048 (0x0800 LE), load=0, volt=122 (12.2V), temp=31, curr=20
        self.mem[1][REG_PRESENT_POS] = 0x00
        self.mem[1][REG_PRESENT_POS + 1] = 0x08
        self.mem[1][62] = 122
        self.mem[1][63] = 31
        self.mem[1][69] = 20

    def reset_input_buffer(self) -> None:
        self.rx_buf.clear()

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.is_open = False

    def write(self, data: bytes) -> int:
        self.written_packets.append(bytes(data))
        sid = data[2]
        inst = data[4]
        params = data[5:-1]

        if inst == 0x01 and sid in self.mem:  # PING
            self.rx_buf.extend(build_packet(sid, 0, []))
        elif inst == 0x02 and sid in self.mem:  # READ
            addr, ln = params[0], params[1]
            payload = bytes(self.mem[sid][addr:addr + ln])
            self.rx_buf.extend(build_packet(sid, 0, list(payload)))
        elif inst == 0x03:  # WRITE
            targets = list(self.mem.keys()) if sid == 0xFE else ([sid] if sid in self.mem else [])
            addr = params[0]
            vals = params[1:]
            for t in targets:
                if addr == REG_ID and self.mem[t][REG_LOCK] == 0:
                    new_id = vals[0]
                    self.mem[new_id] = self.mem.pop(t)
                    self.mem[new_id][REG_ID] = new_id
                    t = new_id
                else:
                    for k, v in enumerate(vals):
                        self.mem[t][addr + k] = v
            if sid != 0xFE and (sid in self.mem or (addr == REG_ID and vals[0] in self.mem)):
                reply_id = vals[0] if addr == REG_ID else sid
                self.rx_buf.extend(build_packet(reply_id, 0, []))
        elif inst == INST_SYNC_WRITE:
            addr, item_len = params[0], params[1]
            idx = 2
            while idx + 1 + item_len <= len(params):
                tsid = params[idx]
                vals = params[idx + 1:idx + 1 + item_len]
                if tsid in self.mem:
                    for k, v in enumerate(vals):
                        self.mem[tsid][addr + k] = v
                idx += 1 + item_len
        return len(data)

    def read(self, n: int) -> bytes:
        out = bytes(self.rx_buf[:n])
        del self.rx_buf[:n]
        return out


class TestMK6Core(unittest.TestCase):
    def test_fk_matches_cad_verification_json(self) -> None:
        json_path = os.path.join(REPO_ROOT, "cad", "mk6_fit_verification.json")
        with open(json_path, "r", encoding="utf-8") as f:
            ver = json.load(f)
        fk = forward_kinematics([16.0, 15.0, 58.0, 0.0, 62.0, 0.0, -6.0])
        for k, expected in ver["servo_centers_world_mm"].items():
            diff = np.linalg.norm(np.array(fk["servo_centers"][k]) - np.array(expected))
            self.assertLess(diff, 0.02, f"{k} FK diff {diff}")

    def test_ik_roundtrip_50_targets(self) -> None:
        # Desk writing & manipulation targets across reachable zone
        rng = np.random.default_rng(42)
        tested = 0
        # 25 desk writing targets (pen, pitch=180)
        for _ in range(25):
            x = float(rng.uniform(150.0, 212.0))
            y = float(rng.uniform(-75.0, 75.0))
            z = float(rng.uniform(0.5, 16.0))
            res = solve_ik(x, y, z, pitch_deg=180.0, roll_deg=0.0, tool="pen")
            self.assertTrue(res["ok"], f"Pen target failed ({x:.1f},{y:.1f},{z:.1f}): {res['reason']}")
            self.assertLess(res["error_mm"], 0.05)
            tested += 1

        # 25 reachable above-desk gripper pose targets generated from valid FK samples
        gripper_count = 0
        while gripper_count < 25:
            q = [
                float(rng.uniform(-90, 90)),
                float(rng.uniform(5, 55)),
                float(rng.uniform(25, 95)),
                0.0,
                float(rng.uniform(20, 85)),
                float(rng.uniform(-60, 60)),
                -15.0,
            ]
            fk = forward_kinematics(q, tool="gripper")
            if not _check_desk_and_base_safety(fk)[0]:
                continue
            tx, ty, tz = fk["tip_xyz"]
            pitch_actual = q[1] + q[2] + q[4]
            res = solve_ik(tx, ty, tz, pitch_deg=pitch_actual, roll_deg=q[5], tool="gripper", current_angles=q)
            self.assertTrue(res["ok"], f"Gripper target failed: {res['reason']}")
            self.assertLess(res["error_mm"], 0.05)
            gripper_count += 1
            tested += 1
        self.assertEqual(tested, 50)

    def test_ik_rejects_unreachable_and_base_collision(self) -> None:
        self.assertFalse(solve_ik(600.0, 0.0, 100.0)["ok"])
        self.assertFalse(solve_ik(30.0, 0.0, 20.0, pitch_deg=180.0, tool="pen")["ok"])
        self.assertFalse(solve_ik(170.0, 0.0, -25.0, pitch_deg=180.0, tool="pen")["ok"])

    def test_sts3215_protocol_and_mock_bus(self) -> None:
        pkt = build_packet(1, 0x01)
        self.assertEqual(pkt, bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]))
        parsed = parse_status_packet(b"\x00\xFF\xFF\x01\x02\x00\xFC")
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed[0], 1)

        # Degree <-> ticks round-trip
        self.assertEqual(deg_to_ticks(0.0), 2048)
        self.assertAlmostEqual(ticks_to_deg(deg_to_ticks(45.0, sign=-1, offset_deg=3.0), sign=-1, offset_deg=3.0), 45.0, places=0)

        mock = MockSerialPort()
        bus = STS3215Bus(serial_obj=mock)
        self.assertTrue(bus.ping(1))
        tel = bus.read_telemetry(1)
        self.assertTrue(tel["online"])
        self.assertAlmostEqual(tel["voltage_v"], 12.2, places=1)
        self.assertEqual(tel["temp_c"], 31)

        # Test EEPROM unlock -> set_id -> relock -> ping new id
        self.assertTrue(bus.set_id(1, 4, max_torque=750))
        self.assertTrue(bus.ping(4))
        self.assertFalse(bus.ping(1))
        self.assertEqual(mock.mem[4][REG_LOCK], 1)

        # Sync write & emergency stop
        bus.sync_write_goals([(4, 2200, 500, 25)])
        self.assertEqual(mock.mem[4][42] | (mock.mem[4][43] << 8), 2200)
        bus.set_torque_enable(4, True)
        self.assertEqual(mock.mem[4][40], 1)
        bus.emergency_stop_all()
        self.assertEqual(mock.mem[4][40], 0)

    def test_plotter_plans_100_percent_reachable(self) -> None:
        for mode, val in [("text", "MK-VI"), ("text", "HELLO 2026"), ("shape", "star"), ("shape", "circle"), ("shape", "heart")]:
            plan = generate_writing_plan(mode=mode, content=val)
            self.assertTrue(plan["ok"], f"Plotter plan {val} failed: {plan['errors']}")
            self.assertEqual(plan["reachable_count"], plan["total_waypoints"])
            self.assertGreater(len(plan["trajectory"]), 10)

    def test_physics_gravity_drop_and_settle(self) -> None:
        pw = PhysicsWorld()
        pw.blocks.clear()
        pw.spawn_block("wood", pos_xyz=(175.0, 0.0, 92.0), tilt_deg=(15.0, -12.0, 10.0))
        fk = forward_kinematics(PRESETS["ready"]["angles"], tool="gripper")
        for _ in range(100):  # 2.0s at 50Hz
            pw.step(0.02, fk, PRESETS["ready"]["angles"], PRESETS["ready"]["angles"], "gripper", True)
        b = pw.blocks[0]
        self.assertFalse(b.grasped)
        self.assertAlmostEqual(float(b.pos[2]), 12.0, delta=0.6)
        self.assertLess(float(np.linalg.norm(b.vel)), 10.0)

    def test_physics_grasp_lift_torque_and_release(self) -> None:
        pw = PhysicsWorld()
        steel = [b for b in pw.blocks if b.id == "steel_1"][0]
        # Place IK tip inside steel block (165, -52, 10) with gripper wide open (-36 deg)
        ik_down = solve_ik(165.0, -52.0, 14.0, pitch_deg=180.0, roll_deg=0.0, tool="gripper")
        self.assertTrue(ik_down["ok"], ik_down.get("reason"))
        q_open = list(ik_down["angles_deg"])
        q_open[6] = -95.0
        fk_open = forward_kinematics(q_open, tool="gripper")
        pw.step(0.02, fk_open, q_open, q_open, "gripper", True)
        self.assertIsNone(pw.held_block())

        # Close gripper onto the 20mm steel cube (gap at J7=-15 deg is ~17mm)
        q_close = list(q_open)
        q_close[6] = -44.0
        fk_close = forward_kinematics(q_close, tool="gripper")
        res = pw.step(0.02, fk_close, q_close, q_close, "gripper", True)
        self.assertTrue(steel.grasped)
        self.assertEqual(res["held_mass_g"], 180.0)
        self.assertIsNotNone(res["jaw_stop_deg"])

        # Loaded J2 torque must exceed unloaded torque
        tq_empty = estimate_j2_torque_kgcm(q_close, payload_g=0.0)
        tq_loaded = estimate_j2_torque_kgcm(q_close, payload_g=res["held_mass_g"])
        self.assertGreater(tq_loaded, tq_empty + 1.0)

        # Lift up to Z = 90mm and verify carried block rises with gripper
        ik_up = solve_ik(165.0, -52.0, 90.0, pitch_deg=160.0, roll_deg=0.0, tool="gripper", current_angles=q_close)
        self.assertTrue(ik_up["ok"], ik_up.get("reason"))
        q_up = list(ik_up["angles_deg"])
        q_up[6] = res["jaw_stop_deg"]
        fk_up = forward_kinematics(q_up, tool="gripper")
        pw.step(0.02, fk_up, q_up, q_up, "gripper", True)
        self.assertTrue(steel.grasped)
        self.assertGreater(float(steel.pos[2]), 70.0)

        # Open gripper and verify block detaches and falls back onto desk
        q_rel = list(q_up)
        q_rel[6] = -105.0
        fk_rel = forward_kinematics(q_rel, tool="gripper")
        for _ in range(100):
            pw.step(0.02, fk_rel, q_rel, q_rel, "gripper", True)
        self.assertFalse(steel.grasped)
        self.assertAlmostEqual(float(steel.pos[2]), 10.0, delta=0.6)

    def test_physics_stacking_and_toggle(self) -> None:
        pw = PhysicsWorld()
        pw.blocks.clear()
        pw.spawn_block("wood", pos_xyz=(175.0, 0.0, 12.0), tilt_deg=(0.0, 0.0, 0.0))
        pw.spawn_block("steel", pos_xyz=(175.0, 0.0, 68.0), tilt_deg=(0.0, 0.0, 0.0))
        fk = forward_kinematics(PRESETS["ready"]["angles"], tool="gripper")
        for _ in range(100):
            pw.step(0.02, fk, PRESETS["ready"]["angles"], PRESETS["ready"]["angles"], "gripper", True)
        bottom, top = pw.blocks[0], pw.blocks[1]
        self.assertGreaterEqual(float(top.pos[2]), float(bottom.pos[2]) + 18.0)

        pw.toggle(False)
        self.assertFalse(pw.enabled)
        pw.toggle(True)
        pw.reset_scene()
        self.assertEqual(len(pw.blocks), 3)

    def test_physics_idle_short_circuit(self) -> None:
        pw = PhysicsWorld()
        fk = forward_kinematics(PRESETS["ready"]["angles"], tool="gripper")
        # Tick 0 records _prev_T_tool; subsequent idle ticks short-circuit cleanly
        for _ in range(12):
            pw.step(0.02, fk, PRESETS["ready"]["angles"], PRESETS["ready"]["angles"], "gripper", True)
        self.assertGreaterEqual(pw.idle_skipped_steps, 10)
        prev_skipped = pw.idle_skipped_steps
        pw.spawn_block("wood", pos_xyz=(175.0, 0.0, 92.0))
        pw.step(0.02, fk, PRESETS["ready"]["angles"], PRESETS["ready"]["angles"], "gripper", True)
        self.assertEqual(pw.idle_skipped_steps, prev_skipped)

    def test_plotter_smooth_dwell_and_ink_strokes(self) -> None:
        plan = generate_writing_plan(mode="text", content="HELLO 2026")
        cont_dwells = [wp["dwell_s"] for i, wp in enumerate(plan["trajectory"]) if i > 0 and wp["pen_down"]]
        self.assertIn(0.0, cont_dwells)

        import server as srv
        c = srv.ArmController()
        c.clear_ink()
        # Simulate two separate multi-point writing strokes totaling > 700 points without truncation
        for stroke_idx in range(2):
            c.tool = "pen"
            for k in range(380):
                x = 150.0 + k * 0.12
                y = -20.0 + stroke_idx * 40.0
                if not c._ink_pen_down:
                    c.ink_strokes.append([[x, y, 2.0]])
                    c._ink_pen_down = True
                else:
                    c.ink_strokes[-1].append([x, y, 2.0])
                c._ink_point_count += 1
            c._ink_pen_down = False
        c.set_tool("gripper")
        payload = c.build_state_payload(full=True)
        self.assertEqual(len(payload["ink_strokes"]), 2)
        self.assertEqual(sum(len(s) for s in payload["ink_strokes"]), 760)
        c.clear_ink()
        self.assertEqual(len(c.ink_strokes), 0)

    def test_physics_v33_fingertip_grasp_and_rotated_block_never_sticks(self) -> None:
        pw = PhysicsWorld()
        pw.blocks.clear()
        pw.spawn_block("wood", pos_xyz=(172.0, 0.0, 12.0), tilt_deg=(0.0, 0.0, 45.0))
        b = pw.blocks[0]

        ik_tip = solve_ik(172.0, 0.0, 20.0, pitch_deg=180.0, roll_deg=0.0, tool="gripper")
        self.assertTrue(ik_tip["ok"], ik_tip.get("reason"))
        q_open = list(ik_tip["angles_deg"])
        q_open[6] = -105.0
        fk_open = forward_kinematics(q_open, tool="gripper")
        pw.step(0.02, fk_open, q_open, q_open, "gripper", True)
        self.assertFalse(b.grasped)

        q_cur = list(q_open)
        q_cur[6] = -50.0
        q_goal = list(q_cur)
        q_goal[6] = -40.0
        fk_cur = forward_kinematics(q_cur, tool="gripper")
        pw.step(0.02, fk_cur, q_cur, q_goal, "gripper", True)
        self.assertTrue(b.grasped)

        # Command jaw open even though rotated block's raw diagonal span_x (~33.9mm) > max_open_gap
        q_rel_goal = list(q_cur)
        q_rel_goal[6] = -105.0
        pw.step(0.02, fk_cur, q_cur, q_rel_goal, "gripper", True)
        self.assertFalse(b.grasped)

        fk_rel = forward_kinematics(q_rel_goal, tool="gripper")
        for _ in range(100):
            pw.step(0.02, fk_rel, q_rel_goal, q_rel_goal, "gripper", True)
        self.assertFalse(b.grasped)
        self.assertAlmostEqual(float(b.pos[2]), 12.0, delta=0.8)

    def test_gripper_overclose_releases_immediately_on_open_jog(self) -> None:
        import server as srv

        c = srv.ArmController()
        c.physics.reset_scene()
        ik_down = solve_ik(172.0, 0.0, 14.0, pitch_deg=180.0, roll_deg=0.0, tool="gripper")
        self.assertTrue(ik_down["ok"], ik_down.get("reason"))
        q_start = list(ik_down["angles_deg"])
        q_start[6] = -95.0
        c.sim.force_pose(q_start)
        c.angles = list(q_start)
        c.goal_angles = list(q_start)

        q_overclose = list(q_start)
        q_overclose[6] = 0.0
        c.set_joints(q_overclose, speed=800)
        for _ in range(30):
            c.step_50hz(0.02)

        self.assertIsNotNone(c.physics.held_block())
        self.assertAlmostEqual(c.goal_angles[6], 0.0, delta=0.1)
        self.assertLess(c.angles[6], -40.0)

        # Single open jog must unwind from physical jaw angle and release immediately
        c.apply_gamepad_delta({"d_grip": 8.0})
        self.assertLess(c.goal_angles[6], c.angles[6])
        for _ in range(5):
            c.step_50hz(0.02)
        self.assertIsNone(c.physics.held_block())

    def test_grab_preset_hovers_over_center_wood_block(self) -> None:
        grab = PRESETS["grab"]
        fk = forward_kinematics(grab["angles"], tool=grab["tool"])
        tx, ty, tz = fk["tip_xyz"]
        self.assertLess(math.hypot(tx - 172.0, ty - 0.0), 2.0)
        self.assertGreaterEqual(tz, 35.0)
        self.assertLessEqual(tz, 50.0)
        self.assertAlmostEqual(fk["pitch_deg"], 180.0, delta=1.0)
        self.assertLessEqual(grab["angles"][6], -100.0)

    def test_arm_desk_solid_collision_blocks_penetration_and_raises_load(self) -> None:
        import server as srv
        from mk6_core import evaluate_arm_desk_contacts

        c = srv.ArmController()
        idle_j2_load = float(c.telemetry[1]["load_pct"])
        # Command an extreme downward pose that reaches below Z=0 desk plane
        res = c.set_joints([0.0, 62.0, 82.0, 0.0, 52.0, 0.0, -18.0], speed=1200)
        self.assertTrue(res["ok"])

        for _ in range(90):
            c.step_50hz(0.02)

        dc = c.physics.last_desk_contact
        self.assertTrue(dc["active"], "Arm should detect active desk contact")
        self.assertLessEqual(dc["penetration_mm"], 0.2)
        self.assertGreater(dc["normal_force_n"], 2.0)

        ev = evaluate_arm_desk_contacts(c._current_fk(), tool=c.tool)
        self.assertLessEqual(ev["pen_mm"], 0.2)
        self.assertGreater(float(c.telemetry[1]["load_pct"]), idle_j2_load + 8.0)

        # Lifting back to ready preset should cleanly disengage desk contact
        c.apply_preset("ready")
        for _ in range(90):
            c.step_50hz(0.02)
        self.assertFalse(c.physics.last_desk_contact["active"])
        self.assertEqual(c.physics.last_desk_contact["normal_force_n"], 0.0)

    def test_arm_desk_cartesian_downward_push_generates_resistance(self) -> None:
        import server as srv

        c = srv.ArmController()
        ik_res = c.move_ik(srv.IKReq(x=170.0, y=0.0, z=10.0, pitch_deg=180.0, roll_deg=0.0, speed=1200))
        self.assertTrue(ik_res["ok"], ik_res.get("reason"))
        for _ in range(60):
            c.step_50hz(0.02)

        peak_rumble = 0.0
        for _ in range(18):
            c.apply_gamepad_delta({"dx": 0.0, "dy": 0.0, "dz": -2.5, "speed": 1000})
            c.step_50hz(0.02)
            st = c.build_state_payload()
            peak_rumble = max(peak_rumble, float(st.get("rumble_strength", 0.0)))

        self.assertTrue(c.physics.last_desk_contact["active"])
        self.assertGreaterEqual(c.physics.last_desk_contact["normal_force_n"], 5.0)
        self.assertGreater(peak_rumble, 0.0)

        # Horizontal drag along desk surface must generate tangential friction force
        x_before = float(c.cart_target[0])
        for _ in range(5):
            c.apply_gamepad_delta({"dx": 4.0, "dy": 0.0, "dz": -1.5, "speed": 1000})
            c.step_50hz(0.02)
        x_after = float(c.cart_target[0])
        self.assertGreater(x_after - x_before, 1.0)
        self.assertLess(x_after - x_before, 18.0)
        self.assertGreater(c.physics.last_desk_contact["friction_force_n"], 0.5)

        payload = c.build_state_payload(full=True)
        self.assertIn("desk_bounds", payload["physics"])
        self.assertIn("desk_contact", payload["physics"])
        self.assertTrue(payload["physics"]["desk_contact"]["active"])

    def test_hw_set_torque_writes_present_pos_before_enabling_torque(self) -> None:
        import server as srv
        from mk6_core.sts3215 import REG_TORQUE_ENABLE

        class LoggingMockSerial(MockSerialPort):
            def __init__(self) -> None:
                super().__init__()
                self.op_log = []
                for sid in range(1, 8):
                    self.mem[sid] = bytearray(self.mem[1])
                    self.mem[sid][REG_ID] = sid

            def write(self, data: bytes) -> int:
                sid = data[2]
                inst = data[4]
                params = data[5:-1]
                addr = params[0] if len(params) > 0 else -1
                vals = list(params[1:]) if len(params) > 1 else []
                self.op_log.append((sid, inst, addr, vals))
                return super().write(data)

        mock = LoggingMockSerial()
        c = srv.ArmController()
        c.bus = STS3215Bus(serial_obj=mock)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = False

        # Simulate stale goal (2500) on servo 2 while physical shaft moved to 2180 with torque off
        mock.mem[2][40] = 0
        mock.mem[2][42] = 2500 & 0xFF
        mock.mem[2][43] = (2500 >> 8) & 0xFF
        mock.mem[2][REG_PRESENT_POS] = 2180 & 0xFF
        mock.mem[2][REG_PRESENT_POS + 1] = (2180 >> 8) & 0xFF

        mock.op_log.clear()
        res = c.set_torque(True)
        self.assertTrue(res["ok"])
        self.assertTrue(c.torque_enabled)

        goal2 = mock.mem[2][42] | (mock.mem[2][43] << 8)
        self.assertEqual(goal2, 2180)
        self.assertEqual(mock.mem[2][REG_TORQUE_ENABLE], 1)

        sync_idx = next(idx for idx, op in enumerate(mock.op_log) if op[1] == INST_SYNC_WRITE)
        enable_idxs = [idx for idx, op in enumerate(mock.op_log) if op[1] == 0x03 and op[2] == REG_TORQUE_ENABLE and op[3] == [1]]
        self.assertGreater(len(enable_idxs), 0)
        self.assertLess(sync_idx, min(enable_idxs))

    def test_hw_thermal_single_glitch_ignored_while_confirmed_overheat_estops(self) -> None:
        import server as srv
        from mk6_core.sts3215 import REG_TORQUE_ENABLE

        class GlitchTempMockSerial(MockSerialPort):
            def __init__(self) -> None:
                super().__init__()
                self.temp_seq = [92, 31, 31, 31]
                for sid in range(1, 8):
                    self.mem[sid] = bytearray(self.mem[1])
                    self.mem[sid][REG_ID] = sid
                    self.mem[sid][REG_TORQUE_ENABLE] = 1

            def write(self, data: bytes) -> int:
                sid = data[2]
                inst = data[4]
                params = data[5:-1]
                if inst == 0x02 and sid == 2 and len(params) >= 2 and params[0] == REG_PRESENT_POS:
                    temp_val = self.temp_seq.pop(0) if self.temp_seq else 31
                    self.mem[2][63] = temp_val
                return super().write(data)

        mock = GlitchTempMockSerial()
        c = srv.ArmController()
        c.bus = STS3215Bus(serial_obj=mock)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for t in c.telemetry:
            t["online"] = True

        # Single glitch read (92°C followed by 31°C) must NOT trigger emergency stop
        for _ in range(4):
            c.step_50hz(0.02)
        self.assertTrue(c.torque_enabled)
        self.assertEqual(c.telemetry[1]["temp_c"], 31)
        self.assertFalse(any("过高" in a for a in c.alerts))

        # Two agreeing high temperature reads (75°C, 75°C) MUST trigger emergency stop
        mock.temp_seq = [75] * 10
        for _ in range(4):
            c.step_50hz(0.02)
        self.assertFalse(c.torque_enabled)
        self.assertEqual(mock.mem[2][REG_TORQUE_ENABLE], 0)
        self.assertTrue(any("75°C" in a for a in c.alerts))

    def test_list_serial_ports_filters_macos_system_ports(self) -> None:
        fake_ports = [
            umock.Mock(device="/dev/cu.debug-console", description="n/a", hwid="n/a"),
            umock.Mock(device="/dev/cu.Bluetooth-Incoming-Port", description="BT", hwid="BT"),
            umock.Mock(device="/dev/cu.usbmodem5C931312831", description="USB Single Serial", hwid="USB"),
        ]
        with umock.patch("serial.tools.list_ports.comports", return_value=fake_ports):
            filtered = list_serial_ports()
            self.assertEqual([p["device"] for p in filtered], ["/dev/cu.usbmodem5C931312831"])
            self.assertTrue(filtered[0]["recommended"])

            all_ports = list_serial_ports(include_system=True)
            self.assertEqual(len(all_ports), 3)
            self.assertEqual(all_ports[0]["device"], "/dev/cu.usbmodem5C931312831")

    def test_calibrate_middle_handles_slow_eeprom_reply_and_relocks(self) -> None:
        class SlowCalMockSerial(MockSerialPort):
            def write(self, data: bytes) -> int:
                sid = data[2]
                inst = data[4]
                params = data[5:-1]
                if inst == 0x03 and len(params) >= 2 and params[0] == REG_TORQUE_ENABLE and params[1] == 128:
                    # Simulate EEPROM burn moving center to 2048 while status reply times out
                    self.written_packets.append(bytes(data))
                    self.mem[sid][REG_PRESENT_POS] = 2048 & 0xFF
                    self.mem[sid][REG_PRESENT_POS + 1] = (2048 >> 8) & 0xFF
                    self.mem[sid][REG_OFS] = 174
                    return len(data)
                return super().write(data)

        mock_port = SlowCalMockSerial()
        mock_port.mem[1][REG_PRESENT_POS] = 4093 & 0xFF
        mock_port.mem[1][REG_PRESENT_POS + 1] = (4093 >> 8) & 0xFF
        bus = STS3215Bus(serial_obj=mock_port)

        self.assertTrue(bus.calibrate_middle(1))
        self.assertEqual(mock_port.mem[1][REG_LOCK], 1)
        self.assertEqual(mock_port.mem[1][REG_PRESENT_POS] | (mock_port.mem[1][REG_PRESENT_POS + 1] << 8), 2048)

    def test_connect_auto_repairs_corrupted_eeprom_without_jumping_out_of_limit_servo(self) -> None:
        import server as srv

        mock_port = MockSerialPort()
        for sid in (1, 2):
            mock_port.mem[sid] = bytearray(80)
            mock_port.mem[sid][REG_ID] = sid
            mock_port.mem[sid][REG_PRESENT_POS] = 2048 & 0xFF
            mock_port.mem[sid][REG_PRESENT_POS + 1] = (2048 >> 8) & 0xFF
            mock_port.mem[sid][62] = 125
            mock_port.mem[sid][63] = 28

        # Healthy ID 1
        mock_port.mem[1][REG_MAX_ANGLE] = 4095 & 0xFF
        mock_port.mem[1][REG_MAX_ANGLE + 1] = (4095 >> 8) & 0xFF
        mock_port.mem[1][REG_MAX_TORQUE] = 800 & 0xFF
        mock_port.mem[1][REG_MAX_TORQUE + 1] = (800 >> 8) & 0xFF
        mock_port.mem[1][REG_LOCK] = 1

        # Corrupted + out-of-limit ID 2 (mode=1, min=max=0, max_torque=0, lock=0, ticks=4093)
        mock_port.mem[2][REG_MODE] = 1
        mock_port.mem[2][REG_MIN_ANGLE] = 0
        mock_port.mem[2][REG_MAX_ANGLE] = 0
        mock_port.mem[2][REG_MAX_TORQUE] = 0
        mock_port.mem[2][REG_LOCK] = 0
        mock_port.mem[2][REG_PRESENT_POS] = 4093 & 0xFF
        mock_port.mem[2][REG_PRESENT_POS + 1] = (4093 >> 8) & 0xFF

        c = srv.ArmController()
        def fake_open(port=None, baudrate=None):
            c.bus._ser = mock_port
            c.bus.port_name = port

        with umock.patch.object(c.bus, "open", side_effect=fake_open):
            res = c.connect("/dev/cu.usbmodemTEST")

        self.assertTrue(res["ok"])
        self.assertEqual(res["online_ids"], [1, 2])
        self.assertTrue(c.torque_enabled)
        self.assertEqual(mock_port.mem[2][REG_MODE], 0)
        self.assertEqual(mock_port.mem[2][REG_MAX_ANGLE] | (mock_port.mem[2][REG_MAX_ANGLE + 1] << 8), 4095)
        self.assertEqual(mock_port.mem[2][REG_MAX_TORQUE] | (mock_port.mem[2][REG_MAX_TORQUE + 1] << 8), 800)
        self.assertEqual(mock_port.mem[2][REG_LOCK], 1)
        self.assertEqual(mock_port.mem[2][REG_TORQUE_ENABLE], 1)
        # Out-of-limit angle preserved (~179.74 deg) rather than clamp-jumping to 80 deg
        self.assertGreater(c.goal_angles[1], 175.0)
        self.assertTrue(any("超出安全限位" in a for a in c.alerts))

    def test_single_joint_isolation_and_limp_or_offline_rejection(self) -> None:
        import server as srv

        c = srv.ArmController()
        c.mode = "hardware"
        c.port = "mock"
        for i in range(7):
            c.telemetry[i]["online"] = (i in (0, 1))
        c.goal_angles = [0.0, 179.74, 0.0, 0.0, 0.0, 0.0, -18.0]

        c.torque_enabled = False
        r_limp = c.set_single_joint(0, 12.0)
        self.assertFalse(r_limp["ok"])
        self.assertIn("上力", r_limp["message"])

        r_vel_limp = c.set_vel_joint({"index": 1, "dps": 20.0})
        self.assertFalse(r_vel_limp["ok"])

        c.torque_enabled = True
        r_off = c.set_single_joint(2, 10.0)
        self.assertFalse(r_off["ok"])
        self.assertIn("离线", r_off["message"])

        r_ok = c.set_single_joint(0, 18.5, speed=450)
        self.assertTrue(r_ok["ok"])
        self.assertEqual(c.goal_angles[0], 18.5)
        # Moving J1 must NOT alter J2's goal angle
        self.assertAlmostEqual(c.goal_angles[1], 179.74, places=2)

    def test_online_only_polling_and_three_miss_debounce(self) -> None:
        import server as srv

        class ReadTrackingMockSerial(MockSerialPort):
            def __init__(self) -> None:
                super().__init__()
                self.read_ids = []
                self.drop_id2 = False
                self.mem[2] = bytearray(self.mem[1])
                self.mem[2][REG_ID] = 2

            def write(self, data: bytes) -> int:
                sid = data[2]
                inst = data[4]
                if inst == 0x02:
                    self.read_ids.append(sid)
                    if sid == 2 and self.drop_id2:
                        self.written_packets.append(bytes(data))
                        return len(data)
                return super().write(data)

        mock_port = ReadTrackingMockSerial()
        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in range(7):
            c.telemetry[i] = {"id": i + 1, "online": (i < 2), "pos_ticks": 2048, "deg": 0.0, "load_pct": 0.0, "voltage_v": 12.2, "temp_c": 30, "current_ma": 0}

        for _ in range(10):
            c.step_50hz(0.02)
        # Offline IDs 3..7 must never be polled inside 50Hz fast loop (<50 ticks)
        self.assertEqual(set(mock_port.read_ids), {1, 2})

        # 2 missed reads on ID 2 should be debounced (still online)
        mock_port.drop_id2 = True
        for _ in range(2):
            c.step_50hz(0.02)
        self.assertTrue(c.telemetry[1]["online"])

        # 3rd missed read marks ID 2 offline
        c.step_50hz(0.02)
        self.assertFalse(c.telemetry[1]["online"])

    def test_stall_watchdog_detects_unmoving_servo_and_reports_register_cause(self) -> None:
        import server as srv

        mock_port = MockSerialPort()
        mock_port.mem[2] = bytearray(mock_port.mem[1])
        mock_port.mem[2][REG_ID] = 2
        mock_port.mem[2][REG_MODE] = 2  # Broken non-position mode
        mock_port.mem[2][REG_MAX_ANGLE] = 4095 & 0xFF
        mock_port.mem[2][REG_MAX_ANGLE + 1] = (4095 >> 8) & 0xFF
        mock_port.mem[2][REG_MAX_TORQUE] = 800 & 0xFF
        mock_port.mem[2][REG_MAX_TORQUE + 1] = (800 >> 8) & 0xFF
        mock_port.mem[2][REG_TORQUE_ENABLE] = 0

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in range(7):
            c.telemetry[i] = {"id": i + 1, "online": (i < 2), "pos_ticks": 2048, "deg": 0.0, "load_pct": 0.0, "voltage_v": 12.2, "temp_c": 30, "current_ma": 0}
        c.angles = [0.0] * 7
        c.goal_angles = [0.0] * 7
        c.cmd_angles = [0.0] * 7

        c.set_single_joint(1, 25.0)
        for _ in range(8):
            c.step_50hz(0.25)

        self.assertTrue(any("未按指令转动" in a and "ID 2" in a for a in c.alerts), c.alerts)

    def test_hardware_diagnose_repair_calibrate_middle_and_test_jog(self) -> None:
        import server as srv

        class PhysicsMockSerial(MockSerialPort):
            def write(self, data: bytes) -> int:
                sid = data[2]
                inst = data[4]
                params = data[5:-1]
                res = super().write(data)
                if inst == 0x03 and sid in self.mem:
                    addr = params[0]
                    vals = params[1:]
                    if addr == REG_ACCEL and len(vals) >= 3 and self.mem[sid][REG_TORQUE_ENABLE] == 1 and self.mem[sid][REG_MODE] == 0:
                        self.mem[sid][REG_PRESENT_POS] = vals[1]
                        self.mem[sid][REG_PRESENT_POS + 1] = vals[2]
                    elif addr == REG_TORQUE_ENABLE and vals[0] == 128:
                        self.mem[sid][REG_PRESENT_POS] = 2048 & 0xFF
                        self.mem[sid][REG_PRESENT_POS + 1] = (2048 >> 8) & 0xFF
                return res

        mock_port = PhysicsMockSerial()
        mock_port.mem[2] = bytearray(mock_port.mem[1])
        mock_port.mem[2][REG_ID] = 2
        mock_port.mem[2][REG_MODE] = 1
        mock_port.mem[2][REG_PRESENT_POS] = 4093 & 0xFF
        mock_port.mem[2][REG_PRESENT_POS + 1] = (4093 >> 8) & 0xFF

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in range(7):
            c.telemetry[i] = {"id": i + 1, "online": (i < 2), "pos_ticks": 2048, "deg": 0.0, "load_pct": 0.0, "voltage_v": 12.4, "temp_c": 29, "current_ma": 0}

        diag_res = c.diagnose_servos(2)
        self.assertTrue(diag_res["ok"])
        self.assertFalse(diag_res["servos"][0]["healthy"])

        rep_res = c.repair_servos(2)
        self.assertTrue(rep_res["ok"])
        self.assertEqual(mock_port.mem[2][REG_MODE], 0)
        self.assertEqual(mock_port.mem[2][REG_LOCK], 1)

        cal_res = c.calibrate_middle_servo(2)
        self.assertTrue(cal_res["ok"])
        self.assertEqual(cal_res["after_ticks"], 2048)
        self.assertAlmostEqual(c.angles[1], 0.0, places=1)

        jog_res = c.test_jog_servo(2, delta_deg=5.0)
        self.assertTrue(jog_res["ok"])
        self.assertTrue(jog_res["moved"])
        self.assertGreater(abs(jog_res["delta_ticks"]), 30)

    def test_dynamic_partial_chain_j1_to_j4_moves_pure_up_down_left_right_without_spinning_j4(self) -> None:
        # Only J1..J4 online (like user's partial hardware build)
        mask = [True, True, True, True, False, False]
        chain = detect_active_chain(mask)
        self.assertEqual(chain["tip_key"], "j5")
        self.assertEqual(chain["active_ids"], [1, 2, 3, 4])

        # From a bent forearm pose, verify pure Down / Up / Left / Right on forearm tip j5 & zero coaxial J4 spin
        q = [0.0, 22.0, 48.0, 0.0, 62.0, 0.0, -18.0]
        for dz in (-4.0, 4.0):
            res = solve_dynamic_velocity_step(q, dz=dz, online_mask=mask)
            self.assertTrue(res["ok"], res.get("reason"))
            q_new = res["angles_deg"]
            self.assertAlmostEqual(q_new[3], q[3], places=4)  # J4 coaxial stays still
            self.assertAlmostEqual(q_new[4], q[4], places=4)  # Offline J5 untouched
            self.assertAlmostEqual(q_new[5], q[5], places=4)  # Offline J6 untouched
            p0 = forward_kinematics(q)["joints_xyz"]["j5"]
            p1 = res["tip_xyz"]
            if dz < 0:
                self.assertLess(p1[2], p0[2] - 1.5)
            else:
                self.assertGreater(p1[2], p0[2] + 1.5)
            self.assertLess(abs(p1[1] - p0[1]), 0.5)

        for dy in (4.0, -4.0):
            res = solve_dynamic_velocity_step(q, dy=dy, online_mask=mask)
            self.assertTrue(res["ok"], res.get("reason"))
            p0 = forward_kinematics(q)["joints_xyz"]["j5"]
            p1 = res["tip_xyz"]
            if dy > 0:
                self.assertGreater(p1[1], p0[1] + 1.5)
            else:
                self.assertLess(p1[1], p0[1] - 1.5)
            self.assertAlmostEqual(res["angles_deg"][3], q[3], places=4)

    def test_dynamic_straight_up_singularity_down_and_left_right_escape(self) -> None:
        mask = [True, True, True, True, False, False]
        q_up = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        # Pressing Down (S) from dead-straight upright crouches down immediately without freezing
        res_dn = solve_dynamic_velocity_step(q_up, dz=-4.0, online_mask=mask)
        self.assertTrue(res_dn["ok"], res_dn.get("reason"))
        self.assertEqual(res_dn["singularity_mode"], "crouch_escape")
        p0 = forward_kinematics(q_up)["joints_xyz"]["j5"]
        self.assertLess(res_dn["tip_xyz"][2], p0[2] - 0.1)

        # Holding Left (A, dy > 0) turns J1 toward +90 deg and then tilts forearm cleanly left (+Y)
        q_left = list(q_up)
        for _ in range(25):
            r = solve_dynamic_velocity_step(q_left, dy=4.0, online_mask=mask)
            self.assertTrue(r["ok"], r.get("reason"))
            q_left = r["angles_deg"]
        tip_left = forward_kinematics(q_left)["joints_xyz"]["j5"]
        self.assertGreater(tip_left[1], 12.0)

        # Holding Right (D, dy < 0) from upright goes cleanly right (-Y)
        q_right = list(q_up)
        for _ in range(25):
            r = solve_dynamic_velocity_step(q_right, dy=-4.0, online_mask=mask)
            self.assertTrue(r["ok"], r.get("reason"))
            q_right = r["angles_deg"]
        tip_right = forward_kinematics(q_right)["joints_xyz"]["j5"]
        self.assertLess(tip_right[1], -12.0)

    def test_dynamic_joint_limit_transfers_load_to_other_servos(self) -> None:
        # Place J2 right at its upper limit (+80°) and command forward/down -> J3 must still drive motion
        q_lim = [0.0, 79.8, 10.0, 0.0, 40.0, 0.0, 0.0]
        res = solve_dynamic_velocity_step(q_lim, dx=3.0, dz=-3.0, online_mask=[True, True, True, True, True, True])
        self.assertTrue(res["ok"], res.get("reason"))
        q_new = res["angles_deg"]
        self.assertLessEqual(q_new[1], 80.0 + 1e-6)
        self.assertGreater(abs(q_new[2] - q_lim[2]), 0.1)

    def test_flip_sign_is_zero_jump_and_persists(self) -> None:
        import server as srv

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        mock_port = MockSerialPort()
        mock_port.mem[2] = bytearray(mock_port.mem[1])
        mock_port.mem[2][REG_ID] = 2
        # Simulate J2 currently sitting at physical tick 2015 (-2.9 deg)
        mock_port.mem[2][REG_PRESENT_POS] = 2015 & 0xFF
        mock_port.mem[2][REG_PRESENT_POS + 1] = (2015 >> 8) & 0xFF
        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in range(7):
            c.telemetry[i] = {"id": i + 1, "online": (i < 4), "pos_ticks": 2015 if i == 1 else 2048, "deg": -2.9 if i == 1 else 0.0}
        c.angles[1] = -2.9
        c.goal_angles[1] = -2.9
        c.cmd_angles[1] = -2.9

        with umock.patch.object(srv, "save_servo_config") as m_save:
            res = c.flip_servo_sign(2)
            self.assertTrue(res["ok"])
            self.assertTrue(m_save.called)

        s2 = c.cfg["servos"][1]
        self.assertEqual(s2["sign"], -1)
        # Verify deg_to_ticks at current angle reproduces physical tick 2015 with ZERO jump!
        recomputed_ticks = deg_to_ticks(c.angles[1], sign=s2["sign"], offset_deg=s2["offset_deg"])
        self.assertLessEqual(abs(recomputed_ticks - 2015), 1)
        self.assertAlmostEqual(c.angles[1], -2.9, delta=0.1)

    def test_straighten_reset_wizard_repairs_zeros_and_locks_without_jump(self) -> None:
        import server as srv
        from mk6_core.sts3215 import REG_MAX_TORQUE, REG_MODE, REG_TORQUE_ENABLE, REG_TORQUE_LIMIT

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        mock_port = MockSerialPort()
        for sid in (1, 2, 3):
            mock_port.mem[sid] = bytearray(mock_port.mem[1])
            mock_port.mem[sid][REG_ID] = sid
            mock_port.mem[sid][REG_MODE] = 0
            mock_port.mem[sid][REG_MIN_ANGLE:REG_MIN_ANGLE + 4] = bytes([0, 0, 0xFF, 0x0F])
            mock_port.mem[sid][REG_MAX_TORQUE:REG_MAX_TORQUE + 2] = bytes([800 & 0xFF, 800 >> 8])
            mock_port.mem[sid][REG_TORQUE_LIMIT:REG_TORQUE_LIMIT + 2] = bytes([800 & 0xFF, 800 >> 8])
            mock_port.mem[sid][REG_TORQUE_ENABLE] = 1

        # Mess up ID 2 registers before reset wizard runs (mode=1 wheel, max_torque=0)
        mock_port.mem[2][REG_MODE] = 1
        mock_port.mem[2][REG_MAX_TORQUE] = 0
        mock_port.mem[2][REG_MAX_TORQUE + 1] = 0

        # Physical straight ticks held by user after relaxing torque
        straight_ticks = {1: 2047, 2: 2015, 3: 2058}
        for sid, tk in straight_ticks.items():
            mock_port.mem[sid][REG_PRESENT_POS] = tk & 0xFF
            mock_port.mem[sid][REG_PRESENT_POS + 1] = (tk >> 8) & 0xFF

        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        c.goal_angles = [25.0, -40.0, 60.0, 0.0, 0.0, 0.0, 0.0]

        beg = c.begin_straighten_reset()
        self.assertTrue(beg["ok"])
        self.assertTrue(c.reset_wizard_active)
        self.assertFalse(c.torque_enabled)

        with umock.patch.object(srv, "save_servo_config") as m_save:
            conf = c.confirm_straighten_reset(burn_eeprom=False)
            self.assertTrue(conf["ok"], conf.get("message"))
            self.assertTrue(m_save.called)

        self.assertFalse(c.reset_wizard_active)
        self.assertTrue(c.torque_enabled)
        self.assertEqual(conf["online_ids"], [1, 2, 3])
        self.assertEqual(mock_port.mem[2][REG_MODE], 0)
        for i in range(3):
            self.assertAlmostEqual(c.angles[i], 0.0, delta=0.1)
            self.assertAlmostEqual(c.goal_angles[i], 0.0, delta=0.1)
            self.assertAlmostEqual(c.cmd_angles[i], 0.0, delta=0.1)
            # Goal ticks written must match exact held physical ticks (zero jump!)
            goal_written = mock_port.mem[i + 1][REG_GOAL_POS] | (mock_port.mem[i + 1][REG_GOAL_POS + 1] << 8)
            self.assertEqual(goal_written, straight_ticks[i + 1])

    def test_v34_camera_pod_stl_and_fit_verification(self) -> None:
        import server as srv
        self.assertIn("08", srv.STL_PARTS)
        self.assertTrue(os.path.isfile(srv.STL_PARTS["08"]), f"Missing 08 STL: {srv.STL_PARTS['08']}")
        self.assertIn("01C", srv.STL_PARTS)
        self.assertTrue(os.path.isfile(srv.STL_PARTS["01C"]), f"Missing 01C STL: {srv.STL_PARTS['01C']}")
        json_path = os.path.join(REPO_ROOT, "cad", "mk6_fit_verification.json")
        with open(json_path, "r", encoding="utf-8") as f:
            ver = json.load(f)
        self.assertEqual(ver.get("camera_pod_j6_sweep_max_overlap_mm3", 1.0), 0.0)
        self.assertEqual(ver["servo_insertion_sweeps_mm3"].get("01C_bezel -> 01A_base + PCB (rear -X snap-in)", 1.0), 0.0)

    def test_hw_high_load_triggers_ps5_haptic_rumble(self) -> None:
        import server as srv
        from mk6_core.sts3215 import REG_PRESENT_LOAD

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        mock_port = MockSerialPort()
        for sid in (1, 2, 3):
            mock_port.mem[sid] = bytearray(mock_port.mem[1])
            mock_port.mem[sid][REG_ID] = sid
            mock_port.mem[sid][REG_TORQUE_ENABLE] = 1
        # Low load (15.0% -> raw 150) should NOT trigger rumble
        mock_port.mem[2][REG_PRESENT_LOAD] = 150 & 0xFF
        mock_port.mem[2][REG_PRESENT_LOAD + 1] = (150 >> 8) & 0xFF

        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in range(3):
            c.telemetry[i]["online"] = True
        for i in range(3, 7):
            c.telemetry[i]["online"] = False

        c._hw_poll_idx = 1  # read ID 2 first
        c.step_50hz(0.02)
        p_low = c.build_state_payload()
        self.assertFalse(p_low["limit_rumble"])

        # High load (78.0% -> raw 780) SHOULD trigger proportional PS5 haptic rumble
        mock_port.mem[2][REG_PRESENT_LOAD] = 780 & 0xFF
        mock_port.mem[2][REG_PRESENT_LOAD + 1] = (780 >> 8) & 0xFF
        c._hw_poll_idx = 1
        c.step_50hz(0.02)
        p_high = c.build_state_payload()
        self.assertTrue(p_high["limit_rumble"])
        self.assertGreaterEqual(p_high["rumble_strength"], 0.5)

    def test_dualsense_usb_and_bt_report_parsing_and_output_crc(self) -> None:
        import struct
        import zlib
        from mk6_core.dualsense import build_dualsense_output_report, parse_dualsense_report

        # 1) USB 0x01 64-byte report: L-stick full forward (ly=0), R2 full (255), Cross + L1 pressed
        usb = bytearray(64)
        usb[0] = 0x01
        usb[1], usb[2], usb[3], usb[4] = 128, 0, 128, 128
        usb[5], usb[6] = 0, 255
        usb[8] = 0x08 | 0x20  # neutral dpad + Cross
        usb[9] = 0x01         # L1
        pu = parse_dualsense_report(bytes(usb))
        self.assertIsNotNone(pu)
        self.assertEqual(pu["report_mode"], "usb")
        self.assertLess(pu["ly"], -0.95)
        self.assertAlmostEqual(pu["r2"], 1.0, delta=0.01)
        self.assertTrue(pu["buttons"]["cross"])
        self.assertTrue(pu["buttons"]["l1"])
        self.assertFalse(pu["buttons"]["circle"])

        # 2) BT 0x31 78-byte report: Circle + R1 pressed, D-pad up
        bt = bytearray(78)
        bt[0] = 0x31
        bt[2], bt[3], bt[4], bt[5] = 128, 128, 255, 128
        bt[6], bt[7] = 128, 0
        bt[9] = 0x00 | 0x40   # dpad N + Circle
        bt[10] = 0x02         # R1
        pb = parse_dualsense_report(bytes(bt))
        self.assertIsNotNone(pb)
        self.assertEqual(pb["report_mode"], "bt_full")
        self.assertGreater(pb["rx"], 0.95)
        self.assertTrue(pb["buttons"]["circle"])
        self.assertTrue(pb["buttons"]["r1"])
        self.assertTrue(pb["buttons"]["dpad_up"])

        # 3) Output report: USB (48B) & BT (78B with valid IEEE CRC-32 + R2 adaptive trigger resistance)
        out_usb = build_dualsense_output_report("usb", rumble_weak=0.5, rumble_strong=0.8, rgb=(255, 140, 0), r2_resistance=0.7)
        self.assertEqual(len(out_usb), 48)
        self.assertEqual(out_usb[0], 0x02)
        self.assertEqual(out_usb[11], 0x01)
        self.assertEqual((out_usb[45], out_usb[46], out_usb[47]), (255, 140, 0))

        out_bt = build_dualsense_output_report("bt", rumble_weak=0.2, rumble_strong=0.4, rgb=(0, 210, 80), r2_resistance=0.0)
        self.assertEqual(len(out_bt), 78)
        self.assertEqual(out_bt[0], 0x31)
        self.assertEqual(out_bt[12], 0x05)  # R2 trigger off
        expected_crc = zlib.crc32(b"\xA2" + out_bt[:74]) & 0xFFFFFFFF
        actual_crc = struct.unpack("<I", out_bt[74:78])[0]
        self.assertEqual(actual_crc, expected_crc)

    def test_dualsense_native_backend_drives_arm_and_lightbar_without_double_drop(self) -> None:
        import server as srv
        from mk6_core.dualsense import parse_dualsense_report

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        c.mode = "sim"
        c.torque_enabled = True
        start_x = c.cart_target[0]

        def _make_usb(ly: int = 128, btns0: int = 0x08, btns1: int = 0x00) -> dict:
            pkt = bytearray(64)
            pkt[0] = 0x01
            pkt[1], pkt[2], pkt[3], pkt[4] = 128, ly, 128, 128
            pkt[8], pkt[9] = btns0, btns1
            return parse_dualsense_report(bytes(pkt))

        # Forward push + L1 fine mode -> amber lightbar & forward X motion
        c.ps5.inject_test_state(_make_usb(ly=0, btns1=0x01), transport="usb")
        c.step_50hz(0.05)
        self.assertGreater(c.cart_target[0], start_x)
        self.assertEqual(c._ps5_lightbar_rgb, (255, 140, 0))

        # R1 camera orbit mode -> indigo lightbar & NO robot motion
        prev_x = c.cart_target[0]
        c.ps5.inject_test_state(_make_usb(ly=0, btns1=0x02), transport="usb")
        c.step_50hz(0.05)
        self.assertAlmostEqual(c.cart_target[0], prev_x, delta=1e-4)
        self.assertEqual(c._ps5_lightbar_rgb, (90, 90, 255))

        # Release & press Circle -> E-Stop torque OFF & red lightbar
        c.ps5.inject_test_state(_make_usb(), transport="usb")
        c.step_50hz(0.02)
        c.ps5.inject_test_state(_make_usb(btns0=0x08 | 0x40), transport="usb")
        c.step_50hz(0.02)
        self.assertFalse(c.torque_enabled)
        self.assertEqual(c._ps5_lightbar_rgb, (255, 25, 25))

        # Options while limp -> safely re-enables torque
        c.ps5.inject_test_state(_make_usb(), transport="usb")
        c.step_50hz(0.02)
        c.ps5.inject_test_state(_make_usb(btns1=0x20), transport="usb")
        c.step_50hz(0.02)
        self.assertTrue(c.torque_enabled)

        # Pressing Options AGAIN while torque is ON must NEVER drop torque!
        c.ps5.inject_test_state(_make_usb(), transport="usb")
        c.step_50hz(0.02)
        c.ps5.inject_test_state(_make_usb(btns1=0x20), transport="usb")
        c.step_50hz(0.02)
        self.assertTrue(c.torque_enabled)
        c.ps5.disconnect_test_state()

    def test_straighten_reset_skips_id7_and_caps_gripper_torque(self) -> None:
        import server as srv
        from mk6_core.sts3215 import REG_MAX_TORQUE, REG_MODE, REG_TORQUE_ENABLE, REG_TORQUE_LIMIT

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        c.cfg["servos"][6]["offset_deg"] = -12.5
        mock_port = MockSerialPort()
        for sid in (1, 2, 7):
            mock_port.mem[sid] = bytearray(mock_port.mem[1])
            mock_port.mem[sid][REG_ID] = sid
            mock_port.mem[sid][REG_MODE] = 0
            mock_port.mem[sid][REG_MIN_ANGLE:REG_MIN_ANGLE + 4] = bytes([0, 0, 0xFF, 0x0F])
            mock_port.mem[sid][REG_MAX_TORQUE:REG_MAX_TORQUE + 2] = bytes([800 & 0xFF, 800 >> 8])
            mock_port.mem[sid][REG_TORQUE_LIMIT:REG_TORQUE_LIMIT + 2] = bytes([800 & 0xFF, 800 >> 8])
            mock_port.mem[sid][REG_TORQUE_ENABLE] = 1

        ticks_map = {1: 2040, 2: 2070, 7: 1700}
        for sid, tk in ticks_map.items():
            mock_port.mem[sid][REG_PRESENT_POS] = tk & 0xFF
            mock_port.mem[sid][REG_PRESENT_POS + 1] = (tk >> 8) & 0xFF

        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True

        self.assertTrue(c.begin_straighten_reset()["ok"])
        with umock.patch.object(srv, "save_servo_config"):
            conf = c.confirm_straighten_reset(burn_eeprom=False)
        self.assertTrue(conf["ok"], conf.get("message"))
        self.assertEqual(conf["arm_zeroed_ids"], [1, 2])
        self.assertTrue(conf["skipped_id7"])

        # ID 1 and 2 were zeroed; ID 7 kept its saved offset & held exact 1700 ticks
        self.assertAlmostEqual(c.angles[0], 0.0, delta=0.1)
        self.assertAlmostEqual(c.angles[1], 0.0, delta=0.1)
        self.assertAlmostEqual(c.cfg["servos"][6]["offset_deg"], -12.5, delta=1e-6)
        g7 = mock_port.mem[7][REG_GOAL_POS] | (mock_port.mem[7][REG_GOAL_POS + 1] << 8)
        self.assertEqual(g7, 1700)

        # ID 7 EEPROM MAX_TORQUE and RAM TORQUE_LIMIT must be lowered from 800 to 220!
        id7_max_tq = mock_port.mem[7][REG_MAX_TORQUE] | (mock_port.mem[7][REG_MAX_TORQUE + 1] << 8)
        id7_ram_tq = mock_port.mem[7][REG_TORQUE_LIMIT] | (mock_port.mem[7][REG_TORQUE_LIMIT + 1] << 8)
        self.assertEqual(id7_max_tq, 220)
        self.assertEqual(id7_ram_tq, 220)

    def test_gripper_two_point_calibration_auto_direction_and_scale(self) -> None:
        import server as srv
        from mk6_core.config import gripper_pct_to_j7
        from mk6_core.sts3215 import REG_MAX_TORQUE, REG_MODE, REG_TORQUE_ENABLE, REG_TORQUE_LIMIT

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        mock_port = MockSerialPort()
        for sid in (1, 2, 7):
            mock_port.mem[sid] = bytearray(mock_port.mem[1])
            mock_port.mem[sid][REG_ID] = sid
            mock_port.mem[sid][REG_MODE] = 0
            mock_port.mem[sid][REG_MIN_ANGLE:REG_MIN_ANGLE + 4] = bytes([0, 0, 0xFF, 0x0F])
            mock_port.mem[sid][REG_MAX_TORQUE:REG_MAX_TORQUE + 2] = bytes([220 & 0xFF, 220 >> 8]) if sid == 7 else bytes([800 & 0xFF, 800 >> 8])
            mock_port.mem[sid][REG_TORQUE_LIMIT:REG_TORQUE_LIMIT + 2] = bytes([220 & 0xFF, 220 >> 8]) if sid == 7 else bytes([800 & 0xFF, 800 >> 8])
            mock_port.mem[sid][REG_TORQUE_ENABLE] = 1

        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in (0, 1, 6):
            c.telemetry[i]["online"] = True

        # Begin cal relaxes ONLY ID 7; ID 1 & 2 stay locked
        beg = c.begin_gripper_cal()
        self.assertTrue(beg["ok"])
        self.assertEqual(mock_port.mem[7][REG_TORQUE_ENABLE], 0)
        self.assertEqual(mock_port.mem[1][REG_TORQUE_ENABLE], 1)
        self.assertEqual(mock_port.mem[2][REG_TORQUE_ENABLE], 1)

        # Gentle nudge uses torque 140 and immediately relaxes ID 7 again
        mock_port.mem[7][REG_PRESENT_POS] = 2000 & 0xFF
        mock_port.mem[7][REG_PRESENT_POS + 1] = (2000 >> 8) & 0xFF
        nud = c.nudge_gripper_cal(-3.0)
        self.assertTrue(nud["ok"])
        self.assertEqual(mock_port.mem[7][REG_TORQUE_ENABLE], 0)

        # Record inverted endpoints (open_ticks=2650 > close_ticks=1950)
        mock_port.mem[7][REG_PRESENT_POS] = 2650 & 0xFF
        mock_port.mem[7][REG_PRESENT_POS + 1] = (2650 >> 8) & 0xFF
        self.assertTrue(c.mark_gripper_cal("open")["ok"])

        mock_port.mem[7][REG_PRESENT_POS] = 1950 & 0xFF
        mock_port.mem[7][REG_PRESENT_POS + 1] = (1950 >> 8) & 0xFF
        self.assertTrue(c.mark_gripper_cal("close")["ok"])

        with umock.patch.object(srv, "save_servo_config") as m_save:
            fin = c.finish_gripper_cal()
            self.assertTrue(fin["ok"], fin.get("message"))
            self.assertTrue(m_save.called)

        s7 = c.cfg["servos"][6]
        self.assertEqual(s7["sign"], -1)
        self.assertTrue(c.cfg["gripper_calibrated"])
        # 100% maps back to open tick ~2650; 0% maps to ~1.0° open-side cushion before 1950
        tk_open = deg_to_ticks(gripper_pct_to_j7(100.0, c.cfg), sign=s7["sign"], offset_deg=s7["offset_deg"])
        tk_close = deg_to_ticks(gripper_pct_to_j7(0.0, c.cfg), sign=s7["sign"], offset_deg=s7["offset_deg"])
        self.assertLessEqual(abs(tk_open - 2650), 2)
        self.assertGreater(tk_close, 1950)
        self.assertLessEqual(tk_close - 1950, 20)
        id7_ram_tq = mock_port.mem[7][REG_TORQUE_LIMIT] | (mock_port.mem[7][REG_TORQUE_LIMIT + 1] << 8)
        self.assertEqual(id7_ram_tq, 220)

    def test_gripper_force_feedback_soft_stop_backs_off_on_overload(self) -> None:
        import server as srv
        from mk6_core.sts3215 import REG_PRESENT_LOAD, REG_TORQUE_ENABLE

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        mock_port = MockSerialPort()
        mock_port.mem[7] = bytearray(mock_port.mem[1])
        mock_port.mem[7][REG_ID] = 7
        mock_port.mem[7][REG_TORQUE_ENABLE] = 1
        # Physical position at -20.0° (~1820 ticks)
        tk_now = deg_to_ticks(-20.0, sign=1, offset_deg=0.0)
        mock_port.mem[7][REG_PRESENT_POS] = tk_now & 0xFF
        mock_port.mem[7][REG_PRESENT_POS + 1] = (tk_now >> 8) & 0xFF
        # Overload at 21.0% (raw 210 >= default threshold 18.0%)
        mock_port.mem[7][REG_PRESENT_LOAD] = 210 & 0xFF
        mock_port.mem[7][REG_PRESENT_LOAD + 1] = (210 >> 8) & 0xFF

        c.bus = STS3215Bus(serial_obj=mock_port)
        c.mode = "hardware"
        c.port = "mock"
        c.torque_enabled = True
        for i in range(7):
            c.telemetry[i]["online"] = (i == 6)
        c.angles[6] = -20.0
        c.cmd_angles[6] = -20.0
        c.goal_angles[6] = 2.0  # closing toward 0%
        c.vel_jog.update({"mode": "cart", "v_grip": -20.0, "expires_at": 1e12})

        for _ in range(8):
            c.step_50hz(0.02)

        self.assertTrue(c.gripper_force_stopped)
        # Backed off toward open (-direction) by ~1.2°
        self.assertAlmostEqual(c.goal_angles[6], -21.2, delta=0.25)
        self.assertEqual(c.vel_jog["v_grip"], 0.0)

        # Opening command immediately clears force-stop latch
        c.apply_gamepad_delta({"d_grip": 10.0})
        self.assertFalse(c.gripper_force_stopped)
        self.assertLess(c.goal_angles[6], -21.2)

    def test_hw_preset_preserves_id7_angle(self) -> None:
        import server as srv

        c = srv.ArmController()
        c.cfg = copy.deepcopy(DEFAULT_CONFIG)
        c.mode = "hardware"
        c.torque_enabled = True
        c.goal_angles = [10.0, 20.0, 30.0, 0.0, 0.0, 0.0, -27.5]
        res = c.apply_preset("home")
        self.assertTrue(res["ok"])
        self.assertEqual(c.goal_angles[:6], [0.0] * 6)
        self.assertAlmostEqual(c.goal_angles[6], -27.5, delta=1e-6)


if __name__ == "__main__":
    unittest.main(verbosity=2)
