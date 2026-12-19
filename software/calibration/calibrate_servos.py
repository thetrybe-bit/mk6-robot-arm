#!/usr/bin/env python3
"""
Project MK-VI V3.4 · 飞特 ST-3215-C018 装机前校准向导（设 ID 1~7 / 归中 2048 / 安全扭矩 / 整机体检）
支持：真实微雪串口直连，以及 --sim 模拟练习模式（无需硬件即可提前熟悉流程）
"""

import argparse
import os
import sys
import time
from typing import Dict, List, Optional

SOFTWARE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONSOLE_DIR = os.path.join(SOFTWARE_DIR, "console")
if CONSOLE_DIR not in sys.path:
    sys.path.insert(0, CONSOLE_DIR)

from mk6_core.config import JOINT_NAMES, load_servo_config, save_servo_config
from mk6_core.sts3215 import STS3215Bus, deg_to_ticks, list_serial_ports, ticks_to_deg


JOINT_HINTS = [
    "ID 1 -> 底座内部 · J1 底座旋转轴",
    "ID 2 -> 肩部支架 · J2 大臂俯仰轴（抗重力核心）",
    "ID 3 -> 大臂顶端 · J3 肘部俯仰轴",
    "ID 4 -> 肘部装甲内 · J4 小臂轴向自转轴",
    "ID 5 -> 小臂前端 · J5 手腕俯仰轴",
    "ID 6 -> 手腕装甲内 · J6 末端燕尾旋转轴",
    "ID 7 -> 双指夹爪内 · J7 夹爪开合轴",
]


class SimulatedCalibrationBus:
    """Mock 1-to-7 servo bus for --sim dry-run and --self-test."""

    def __init__(self, initial_ids: Optional[List[int]] = None) -> None:
        ids = initial_ids if initial_ids is not None else [1]
        self.servos: Dict[int, Dict[str, int]] = {
            sid: {"ticks": 2048 + (sid * 45) % 240, "torque": 0, "max_torque": 1000, "mode": 0}
            for sid in ids
        }

    @property
    def is_open(self) -> bool:
        return True

    def close(self) -> None:
        pass

    def ping(self, sid: int) -> bool:
        return sid in self.servos

    def scan_bus(self, id_range=range(1, 20)) -> List[int]:
        return [sid for sid in id_range if sid in self.servos]

    def set_torque_enable(self, sid: int, enabled: bool) -> bool:
        if sid not in self.servos:
            return False
        self.servos[sid]["torque"] = 1 if enabled else 0
        return True

    def emergency_stop_all(self) -> None:
        for s in self.servos.values():
            s["torque"] = 0

    def configure_safe_eeprom(self, sid: int, min_pos: int = 0, max_pos: int = 4095, max_torque: int = 800) -> bool:
        if sid not in self.servos:
            return False
        self.servos[sid]["mode"] = 0
        self.servos[sid]["max_torque"] = max_torque
        return True

    def set_id(self, old_id: int, new_id: int, max_torque: int = 800) -> bool:
        if old_id not in self.servos:
            return False
        data = self.servos.pop(old_id)
        data["max_torque"] = max_torque
        self.servos[new_id] = data
        return True

    def calibrate_middle(self, sid: int) -> bool:
        if sid not in self.servos:
            return False
        self.servos[sid]["ticks"] = 2048
        self.servos[sid]["torque"] = 0
        return True

    def move_servo(self, sid: int, ticks: int, speed: int = 500, accel: int = 25) -> bool:
        if sid not in self.servos:
            return False
        self.servos[sid]["torque"] = 1
        self.servos[sid]["ticks"] = max(0, min(4095, int(ticks)))
        return True

    def sync_write_goals(self, targets) -> None:
        for sid, ticks, _, _ in targets:
            if sid in self.servos:
                self.servos[sid]["ticks"] = max(0, min(4095, int(ticks)))

    def read_telemetry(self, sid: int, sign: int = 1, offset_deg: float = 0.0) -> Dict:
        if sid not in self.servos:
            return {"id": sid, "online": False, "pos_ticks": 2048, "deg": 0.0,
                    "load_pct": 0.0, "voltage_v": 0.0, "temp_c": 0, "current_ma": 0}
        t = self.servos[sid]["ticks"]
        return {
            "id": sid,
            "online": True,
            "pos_ticks": t,
            "deg": round(ticks_to_deg(t, sign=sign, offset_deg=offset_deg), 2),
            "load_pct": 2.4 if self.servos[sid]["torque"] else 0.0,
            "voltage_v": 12.1,
            "temp_c": 29,
            "current_ma": 75 if self.servos[sid]["torque"] else 35,
        }


def assign_single_servo_id(bus, target_id: int, max_torque: int = 800, sleep_scale: float = 1.0) -> bool:
    """Guard against multi-servo bus collision, set ID, lock EEPROM, home to 2048, and nod."""
    found = bus.scan_bus(range(0, 21))
    if not found:
        print("❌ 未检测到任何舵机！请检查：① 12V 电源是否通电 ② 3P 排线是否插紧。")
        return False
    if len(found) > 1:
        print(f"🛑 安全拦截：总线上同时检测到 {len(found)} 颗舵机 {found}！")
        print("   一次只能插 1 颗裸舵机改号，否则会把所有舵机改成同一个 ID！请拔掉多余舵机后重试。")
        return False

    old_id = found[0]
    print(f"  -> 检测到单颗舵机 (当前 ID = {old_id})，正在写入新 ID = {target_id} + 安全参数 (MaxTorque={max_torque})...")
    if not bus.set_id(old_id, target_id, max_torque=max_torque):
        print("❌ 写入 ID 失败，请检查串口连接与 12V 供电。")
        return False

    print("  -> 正在平滑转到机械零位 2048 (0°) 并执行小幅度确认摆动...")
    bus.move_servo(target_id, 2048, speed=300, accel=20)
    time.sleep(0.55 * sleep_scale)
    bus.move_servo(target_id, deg_to_ticks(10.0), speed=350, accel=25)
    time.sleep(0.28 * sleep_scale)
    bus.move_servo(target_id, deg_to_ticks(-10.0), speed=350, accel=25)
    time.sleep(0.28 * sleep_scale)
    bus.move_servo(target_id, 2048, speed=300, accel=20)
    time.sleep(0.45 * sleep_scale)

    tel = bus.read_telemetry(target_id)
    print(f"✅ 成功！已设为 ID {target_id}，当前刻度 {tel['pos_ticks']} ({tel['deg']}°)，电压 {tel['voltage_v']}V。")
    print(f"   👉 请贴上【{target_id}号】小标签后拔下它，再接下一颗！")
    return True


def scan_all_servos(bus, cfg: Dict) -> List[Dict]:
    print("\n--- 整机 1~7 号舵机体检表 ---")
    print(f"{'ID':<4} {'关节名称':<16} {'状态':<6} {'刻度(0~4095)':<13} {'角度':<9} {'电压':<7} {'温度':<6} {'负载'}")
    results = []
    for i, scfg in enumerate(cfg["servos"]):
        sid = int(scfg["id"])
        tel = bus.read_telemetry(sid, sign=int(scfg.get("sign", 1)), offset_deg=float(scfg.get("offset_deg", 0.0)))
        results.append(tel)
        status = "✅在线" if tel["online"] else "❌离线"
        print(
            f"{sid:<4} {JOINT_NAMES[i]:<14} {status:<6} "
            f"{tel['pos_ticks']:<13} {tel['deg']:>6.1f}°  {tel['voltage_v']:>4.1f}V  {tel['temp_c']:>3d}°C  {tel['load_pct']:>4.1f}%"
        )
    return results


def home_all_servos(bus, cfg: Dict, sleep_scale: float = 1.0) -> None:
    targets = []
    for scfg in cfg["servos"]:
        sid = int(scfg["id"])
        if bus.ping(sid):
            bus.set_torque_enable(sid, True)
            ticks = deg_to_ticks(0.0, sign=int(scfg.get("sign", 1)), offset_deg=float(scfg.get("offset_deg", 0.0)))
            targets.append((sid, ticks, 280, 20))
    if not targets:
        print("❌ 未扫描到任何在线舵机。")
        return
    bus.sync_write_goals(targets)
    time.sleep(0.8 * sleep_scale)
    print(f"✅ 已向 {len(targets)} 颗在线舵机发送平滑归零指令 (0° / 2048)。")


def run_self_test() -> int:
    print("[Self-Test] Testing MK-VI V3.2 Calibration Wizard in --sim mode...")
    cfg = load_servo_config()

    # 1. Test multi-servo safety rejection
    multi_bus = SimulatedCalibrationBus(initial_ids=[1, 2])
    assert assign_single_servo_id(multi_bus, 3, sleep_scale=0.0) is False, "Should reject >1 servo!"

    # 2. Test single-servo ID reassignment 1 -> 7 sequentially
    single_bus = SimulatedCalibrationBus(initial_ids=[1])
    assert assign_single_servo_id(single_bus, 5, max_torque=800, sleep_scale=0.0) is True
    assert single_bus.ping(5) and not single_bus.ping(1)
    assert single_bus.servos[5]["ticks"] == 2048

    # 3. Test full 7-servo bus scan + home + torque off
    full_bus = SimulatedCalibrationBus(initial_ids=[1, 2, 3, 4, 5, 6, 7])
    res = scan_all_servos(full_bus, cfg)
    assert all(r["online"] for r in res)
    home_all_servos(full_bus, cfg, sleep_scale=0.0)
    for sid in range(1, 8):
        assert full_bus.servos[sid]["ticks"] == 2048
    full_bus.emergency_stop_all()
    assert all(full_bus.servos[sid]["torque"] == 0 for sid in range(1, 8))
    full_bus.servos[1]["ticks"] = 2350
    assert full_bus.calibrate_middle(1) is True
    assert full_bus.servos[1]["ticks"] == 2048
    print("[Self-Test] All calibration checks PASSED!")
    return 0


def select_bus(sim_mode: bool, port_arg: Optional[str], baudrate: int):
    if sim_mode:
        print("🖥️ 已进入【模拟练习模式】——你可以放心走完改 ID 和体检流程，不会连接真实硬件。")
        return SimulatedCalibrationBus(initial_ids=[1])

    ports = list_serial_ports()
    port = port_arg
    if not port:
        if not ports:
            print("❌ 未发现任何 USB 串口设备！请插好微雪驱动板 Type-C 线，或加 --sim 参数体验模拟模式。")
            sys.exit(1)
        print("\n可用串口列表：")
        for idx, p in enumerate(ports):
            print(f"  [{idx}] {p['device']}  ({p['description']})")
        choice = input("请选择串口编号 [默认 0]: ").strip()
        port = ports[int(choice) if choice else 0]["device"]

    bus = STS3215Bus(baudrate=baudrate)
    bus.open(port=port, baudrate=baudrate)
    print(f"🔌 已连接串口: {port} ({baudrate} bps)")
    return bus


def interactive_wizard(bus, cfg: Dict, sim_mode: bool) -> None:
    try:
        while True:
            print("\n" + "=" * 62)
            print(" 🦾 Project MK-VI V3.2 · 舵机 ID 编程与归零校准向导")
            print("=" * 62)
            print("  [1] 装机前必做：单颗依次设 ID (1→7) 并归中 2048")
            print("  [2] 单独重设某一颗舵机 ID")
            print("  [3] 整机体检：扫描 1~7 号在线/电压/温度/位置")
            print("  [4] 全部在线舵机平滑归零 (2048 / 0°)")
            print("  [5] 全机一键卸力 (断保持力矩，方便手掰测试)")
            print("  [6] 单轴点动测试 (±15°) & 反向/零偏保存到配置")
            print("  [7] 硬件零位标定：把某颗舵机「当前手摆的笔直位置」永久设为 2048 (0°)")
            print("  [0] 退出")
            cmd = input("\n请输入操作编号: ").strip()

            if cmd == "1":
                print("\n⚠️ 注意：请务必【只插 1 颗】裸舵机到微雪板上再按回车！")
                for target_id in range(1, 8):
                    print(f"\n>>> 准备设置第 {target_id} 颗舵机：{JOINT_HINTS[target_id - 1]}")
                    ans = input(f"    请只插这 1 颗舵机，按回车开始设置 ID={target_id}（输入 s 跳过，q 退出）: ").strip().lower()
                    if ans == "q":
                        break
                    if ans == "s":
                        continue
                    if sim_mode:
                        # Reset mock single servo to factory ID=1 before each simulated step
                        bus.servos = {1: {"ticks": 1820, "torque": 0, "max_torque": 1000, "mode": 0}}
                    assign_single_servo_id(bus, target_id, max_torque=int(cfg.get("max_torque", 800)))
                if sim_mode:
                    bus.servos = {i: {"ticks": 2048, "torque": 1, "max_torque": 800, "mode": 0} for i in range(1, 8)}

            elif cmd == "2":
                tid_str = input("请输入要设置的新 ID (1~7): ").strip()
                if tid_str.isdigit() and 1 <= int(tid_str) <= 7:
                    if sim_mode:
                        bus.servos = {1: {"ticks": 1900, "torque": 0, "max_torque": 1000, "mode": 0}}
                    assign_single_servo_id(bus, int(tid_str), max_torque=int(cfg.get("max_torque", 800)))

            elif cmd == "3":
                scan_all_servos(bus, cfg)

            elif cmd == "4":
                confirm = input("⚠️ 确认将全部在线舵机慢速转回 0° (2048)？[y/N]: ").strip().lower()
                if confirm == "y":
                    home_all_servos(bus, cfg)

            elif cmd == "5":
                bus.emergency_stop_all()
                print("🔓 已发送全总线广播卸力指令。")

            elif cmd == "6":
                sid_str = input("请输入要测试的关节 ID (1~7): ").strip()
                if not (sid_str.isdigit() and 1 <= int(sid_str) <= 7):
                    continue
                sid = int(sid_str)
                idx = sid - 1
                scfg = cfg["servos"][idx]
                if not bus.ping(sid):
                    print(f"❌ ID {sid} 不在线。")
                    continue
                sign = int(scfg.get("sign", 1))
                off = float(scfg.get("offset_deg", 0.0))
                bus.move_servo(sid, deg_to_ticks(15.0, sign, off), speed=260, accel=20)
                time.sleep(0.8)
                bus.move_servo(sid, deg_to_ticks(-15.0, sign, off), speed=260, accel=20)
                time.sleep(1.1)
                bus.move_servo(sid, deg_to_ticks(0.0, sign, off), speed=260, accel=20)
                flip = input("方向是否反了？输入 f 反转方向并保存，或直接回车返回: ").strip().lower()
                if flip == "f":
                    scfg["sign"] = -sign
                    save_servo_config(cfg)
                    print(f"💾 已反转 ID {sid} 方向为 {scfg['sign']} 并保存到 servo_config.json")

            elif cmd == "7":
                sid_str = input("请输入要重新标定硬件零位的舵机 ID (1~7): ").strip()
                if not (sid_str.isdigit() and 1 <= int(sid_str) <= 7):
                    continue
                sid = int(sid_str)
                if not bus.ping(sid):
                    print(f"❌ ID {sid} 不在线。")
                    continue
                scfg = cfg["servos"][sid - 1]
                sign = int(scfg.get("sign", 1))
                off = float(scfg.get("offset_deg", 0.0))
                tel_before = bus.read_telemetry(sid, sign=sign, offset_deg=off)
                print(f"  当前 ID {sid} 位置：刻度 {tel_before['pos_ticks']} ({tel_before['deg']}°)")
                confirm = input("⚠️ 请确认现在已把该舵机（或上面的零件）用手摆到完全笔直正位！是否将其永久设为 2048 (0°)？[y/N]: ").strip().lower()
                if confirm == "y":
                    if bus.calibrate_middle(sid):
                        scfg["offset_deg"] = 0.0
                        save_servo_config(cfg)
                        tel_after = bus.read_telemetry(sid, sign=sign, offset_deg=0.0)
                        print(f"✅ 标定成功！ID {sid} 新刻度 = {tel_after['pos_ticks']} ({tel_after['deg']}°)，已同步清零 offset_deg")
                    else:
                        print("❌ 硬件零位写入失败，请检查供电和连线。")

            elif cmd == "0":
                break
    finally:
        bus.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="MK-VI V3.4 飞特 ST3215 校准向导")
    parser.add_argument("--port", default=None, help="串口路径 (如 /dev/cu.usbmodem...)")
    parser.add_argument("--sim", action="store_true", help="使用模拟舵机练习流程")
    parser.add_argument("--self-test", action="store_true", help="运行自动化自检")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    cfg = load_servo_config()
    bus = select_bus(args.sim, args.port, int(cfg.get("baudrate", 1000000)))
    interactive_wizard(bus, cfg, args.sim)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
