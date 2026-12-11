"""Comprehensive unit tests for MK-VI V3.3 core kinematics, STS3215 protocol, and pen plotter."""

import json
import math
import os
import sys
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
    forward_kinematics,
    generate_writing_plan,
    solve_ik,
)
from mk6_core.kinematics import _check_desk_and_base_safety, estimate_j2_torque_kgcm
from mk6_core.sts3215 import (
    INST_SYNC_WRITE,
    REG_ID,
    REG_LOCK,
    REG_PRESENT_POS,
    build_packet,
    deg_to_ticks,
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
            x = float(rng.uniform(135.0, 205.0))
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
        q_open[6] = -36.0
        fk_open = forward_kinematics(q_open, tool="gripper")
        pw.step(0.02, fk_open, q_open, q_open, "gripper", True)
        self.assertIsNone(pw.held_block())

        # Close gripper onto the 20mm steel cube (gap at J7=-15 deg is ~17mm)
        q_close = list(q_open)
        q_close[6] = -15.0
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
        q_rel[6] = -38.0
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
        q_open[6] = -38.0
        fk_open = forward_kinematics(q_open, tool="gripper")
        pw.step(0.02, fk_open, q_open, q_open, "gripper", True)
        self.assertFalse(b.grasped)

        q_cur = list(q_open)
        q_cur[6] = -20.0
        q_goal = list(q_cur)
        q_goal[6] = -15.0
        fk_cur = forward_kinematics(q_cur, tool="gripper")
        pw.step(0.02, fk_cur, q_cur, q_goal, "gripper", True)
        self.assertTrue(b.grasped)

        # Command jaw open even though rotated block's raw diagonal span_x (~33.9mm) > max_open_gap
        q_rel_goal = list(q_cur)
        q_rel_goal[6] = -38.0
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
        q_start[6] = -36.0
        c.sim.force_pose(q_start)
        c.angles = list(q_start)
        c.goal_angles = list(q_start)

        q_overclose = list(q_start)
        q_overclose[6] = 2.0
        c.set_joints(q_overclose, speed=800)
        for _ in range(30):
            c.step_50hz(0.02)

        self.assertIsNotNone(c.physics.held_block())
        self.assertAlmostEqual(c.goal_angles[6], 2.0, delta=0.1)
        self.assertLess(c.angles[6], -10.0)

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
        self.assertLessEqual(grab["angles"][6], -35.0)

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


if __name__ == "__main__":
    unittest.main(verbosity=2)
