"""Pure pyserial driver for Feetech STS3215 / ST-3215-C018 serial bus servos (1Mbps)."""

import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import serial
    import serial.tools.list_ports
    HAS_PYSERIAL = True
except ImportError:
    serial = None
    HAS_PYSERIAL = False


# Feetech STS Protocol Constants
HEADER = (0xFF, 0xFF)
BROADCAST_ID = 0xFE

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_SYNC_WRITE = 0x83

# STS3215 Control Table (Little-Endian)
REG_ID = 5
REG_BAUDRATE = 6
REG_MIN_ANGLE = 9
REG_MAX_ANGLE = 11
REG_MAX_TORQUE = 16
REG_OFS = 31
REG_MODE = 33
REG_TORQUE_ENABLE = 40
REG_ACCEL = 41
REG_GOAL_POS = 42
REG_GOAL_TIME = 44
REG_GOAL_SPEED = 46
REG_TORQUE_LIMIT = 48
REG_LOCK = 55
REG_PRESENT_POS = 56      # 2 bytes
REG_PRESENT_SPEED = 58    # 2 bytes
REG_PRESENT_LOAD = 60     # 2 bytes
REG_PRESENT_VOLT = 62     # 1 byte (0.1V)
REG_PRESENT_TEMP = 63     # 1 byte (deg C)
REG_MOVING = 66           # 1 byte
REG_PRESENT_CURRENT = 69  # 2 bytes (6.5mA/unit)

STATUS_ERROR_BITS: Dict[int, str] = {
    0x01: "电压异常",
    0x02: "编码器异常",
    0x04: "过热保护",
    0x08: "电流异常",
    0x20: "过载保护",
}

_SYSTEM_PORT_SUBSTRS = (
    "debug-console",
    "bluetooth-incoming-port",
    "wlan-debug",
    "iphone",
    "airpods",
    "beats",
)
_RECOMMENDED_PORT_SUBSTRS = (
    "usbmodem",
    "usbserial",
    "wchusbserial",
    "slab_usbtouxart",
    "ttyusb",
    "ttyacm",
)


def decode_status_error(err: int) -> List[str]:
    err_val = int(err) & 0xFF
    if err_val == 0:
        return []
    reasons = [label for bit, label in STATUS_ERROR_BITS.items() if err_val & bit]
    if not reasons:
        reasons.append(f"硬件告警码 0x{err_val:02X}")
    return reasons


def list_serial_ports(include_system: bool = False) -> List[Dict[str, Any]]:
    if not HAS_PYSERIAL:
        return []
    ports: List[Dict[str, Any]] = []
    for p in serial.tools.list_ports.comports():
        dev = str(p.device or "")
        low = dev.lower()
        if not include_system and any(s in low for s in _SYSTEM_PORT_SUBSTRS):
            continue
        recommended = any(s in low for s in _RECOMMENDED_PORT_SUBSTRS) or low.startswith("com")
        ports.append({
            "device": dev,
            "description": p.description or "",
            "hwid": p.hwid or "",
            "recommended": recommended,
        })
    # Prefer usbmodem / usbserial (Waveshare CH343/CP2102) on macOS
    ports.sort(key=lambda x: (0 if x["recommended"] else 1, x["device"]))
    return ports


def calc_checksum(body: Sequence[int]) -> int:
    return (~sum(body)) & 0xFF


def build_packet(sid: int, inst: int, params: Sequence[int] = ()) -> bytes:
    length = len(params) + 2
    body = [sid & 0xFF, length & 0xFF, inst & 0xFF] + [p & 0xFF for p in params]
    chk = calc_checksum(body)
    return bytes([0xFF, 0xFF] + body + [chk])


def parse_status_packet(raw: bytes) -> Optional[Tuple[int, int, bytes]]:
    """Find and validate first Feetech status packet in raw bytes -> (id, error, params)."""
    n = len(raw)
    i = 0
    while i <= n - 6:
        if raw[i] == 0xFF and raw[i + 1] == 0xFF:
            sid = raw[i + 2]
            length = raw[i + 3]
            total = 4 + length
            if length >= 2 and i + total <= n:
                body = raw[i + 2:i + 3 + length]
                chk = raw[i + 3 + length]
                if calc_checksum(body) == chk:
                    err = raw[i + 4]
                    params = raw[i + 5:i + 3 + length]
                    return sid, err, params
        i += 1
    return None


def deg_to_ticks(deg: float, sign: int = 1, offset_deg: float = 0.0) -> int:
    ticks = int(round(2048.0 + sign * (float(deg) + float(offset_deg)) * (4096.0 / 360.0)))
    return max(0, min(4095, ticks))


def ticks_to_deg(ticks: int, sign: int = 1, offset_deg: float = 0.0) -> float:
    return ((float(ticks) - 2048.0) * (360.0 / 4096.0)) * sign - float(offset_deg)


def _decode_sign_mag_15(raw_u16: int) -> int:
    """Feetech speed/load uses bit 10 or bit 15 for sign depending on field; bit 10 for load (0..1023)."""
    mag = raw_u16 & 0x03FF
    return -mag if (raw_u16 & 0x0400) else mag


class STS3215Bus:
    """Thread-safe Feetech STS3215 bus controller (supports real pyserial or injected mock port)."""

    def __init__(self, port: Optional[str] = None, baudrate: int = 1000000, timeout: float = 0.03, serial_obj: Any = None):
        self.port_name = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._lock = threading.Lock()
        self._ser = serial_obj

    @property
    def is_open(self) -> bool:
        return self._ser is not None and getattr(self._ser, "is_open", True)

    def open(self, port: Optional[str] = None, baudrate: Optional[int] = None) -> None:
        if not HAS_PYSERIAL and self._ser is None:
            raise RuntimeError("未安装 pyserial，请运行: pip install pyserial")
        if port:
            self.port_name = port
        if baudrate:
            self.baudrate = baudrate
        if not self.port_name:
            raise ValueError("请指定串口设备路径")
        with self._lock:
            if self._ser is not None and getattr(self._ser, "is_open", False):
                self._ser.close()
            self._ser = serial.Serial(
                port=self.port_name,
                baudrate=self.baudrate,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=self.timeout,
                write_timeout=0.1,
            )
            time.sleep(0.05)
            self._ser.reset_input_buffer()

    def close(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None

    def _sleep(self, seconds: float) -> None:
        if self._ser is not None and hasattr(self._ser, "timeout"):
            time.sleep(seconds)

    def _tx_rx(
        self,
        packet: bytes,
        expect_reply: bool = True,
        reply_len: int = 6,
        timeout: Optional[float] = None,
    ) -> Optional[Tuple[int, int, bytes]]:
        if self._ser is None:
            raise RuntimeError("串口未连接")
        with self._lock:
            prev_timeout = None
            changed_timeout = False
            if timeout is not None and hasattr(self._ser, "timeout"):
                try:
                    prev_timeout = self._ser.timeout
                    self._ser.timeout = float(timeout)
                    changed_timeout = True
                except Exception:
                    changed_timeout = False
            try:
                if hasattr(self._ser, "reset_input_buffer"):
                    self._ser.reset_input_buffer()
                self._ser.write(packet)
                if hasattr(self._ser, "flush"):
                    self._ser.flush()
                if not expect_reply:
                    return None
                raw = self._ser.read(reply_len)
                return parse_status_packet(raw)
            finally:
                if changed_timeout:
                    try:
                        self._ser.timeout = prev_timeout
                    except Exception:
                        pass

    def ping_with_error(self, sid: int, timeout: Optional[float] = None) -> Tuple[bool, int]:
        pkt = build_packet(sid, INST_PING)
        res = self._tx_rx(pkt, expect_reply=(sid != BROADCAST_ID), reply_len=6, timeout=timeout)
        if res is None or res[0] != sid:
            return False, 0
        return True, int(res[1])

    def ping(self, sid: int, timeout: Optional[float] = None) -> bool:
        online, _ = self.ping_with_error(sid, timeout=timeout)
        return online

    def scan_bus(self, id_range: Sequence[int] = tuple(range(1, 20))) -> List[int]:
        found = []
        for sid in id_range:
            if self.ping(sid):
                found.append(sid)
        return found

    def read_bytes_with_error(
        self, sid: int, addr: int, length: int, timeout: Optional[float] = None
    ) -> Tuple[Optional[bytes], int]:
        pkt = build_packet(sid, INST_READ, [addr, length])
        res = self._tx_rx(pkt, expect_reply=True, reply_len=6 + length, timeout=timeout)
        if res is None or res[0] != sid or len(res[2]) < length:
            return None, 0
        return res[2][:length], int(res[1])

    def read_bytes(
        self, sid: int, addr: int, length: int, timeout: Optional[float] = None
    ) -> Optional[bytes]:
        data, _ = self.read_bytes_with_error(sid, addr, length, timeout=timeout)
        return data

    def write_bytes(
        self, sid: int, addr: int, data: Sequence[int], timeout: Optional[float] = None
    ) -> bool:
        pkt = build_packet(sid, INST_WRITE, [addr] + list(data))
        expect = sid != BROADCAST_ID
        res = self._tx_rx(pkt, expect_reply=expect, reply_len=6, timeout=timeout)
        return True if not expect else (res is not None and res[0] == sid)

    def write_u16(self, sid: int, addr: int, val: int) -> bool:
        v = int(val) & 0xFFFF
        return self.write_bytes(sid, addr, [v & 0xFF, (v >> 8) & 0xFF])

    def set_torque_enable(self, sid: int, enabled: bool) -> bool:
        return self.write_bytes(sid, REG_TORQUE_ENABLE, [1 if enabled else 0])

    def emergency_stop_all(self) -> None:
        if self.is_open:
            try:
                self.write_bytes(BROADCAST_ID, REG_TORQUE_ENABLE, [0])
            except Exception:
                pass

    def configure_safe_eeprom(self, sid: int, min_pos: int = 0, max_pos: int = 4095, max_torque: int = 800) -> bool:
        """Torque OFF -> Unlock EEPROM -> set Position Mode (0), Angle Limits, Max Torque -> Always Lock EEPROM."""
        self.write_bytes(sid, REG_TORQUE_ENABLE, [0])
        self._sleep(0.01)
        unlocked = self.write_bytes(sid, REG_LOCK, [0])
        if not unlocked:
            self._sleep(0.01)
            unlocked = self.write_bytes(sid, REG_LOCK, [0])
        self._sleep(0.01)
        ok = unlocked
        try:
            ok = ok and self.write_bytes(sid, REG_MODE, [0])
            ok = ok and self.write_u16(sid, REG_MIN_ANGLE, min_pos)
            ok = ok and self.write_u16(sid, REG_MAX_ANGLE, max_pos)
            ok = ok and self.write_u16(sid, REG_MAX_TORQUE, max_torque)
            self._sleep(0.015)
        finally:
            lock_ok = False
            for _ in range(3):
                if self.write_bytes(sid, REG_LOCK, [1]):
                    lock_ok = True
                    break
                self._sleep(0.01)
        return bool(ok and lock_ok)

    def set_id(self, old_id: int, new_id: int, max_torque: int = 800) -> bool:
        """Safely reassign single servo ID in EEPROM and verify with ping."""
        if not (0 <= new_id <= 253):
            raise ValueError("ID 必须在 0~253 之间")
        if not self.write_bytes(old_id, REG_LOCK, [0]):
            return False
        self._sleep(0.015)
        self.write_bytes(old_id, REG_ID, [new_id])
        self._sleep(0.025)
        # Re-lock & configure safe defaults on the new ID
        self.configure_safe_eeprom(new_id, min_pos=0, max_pos=4095, max_torque=max_torque)
        self._sleep(0.015)
        return self.ping(new_id)

    def calibrate_middle(self, sid: int) -> bool:
        """Permanently set the servo's current physical position as hardware center 2048 (0 deg)."""
        if not self.ping(sid):
            return False
        self.write_bytes(sid, REG_TORQUE_ENABLE, [0])
        self._sleep(0.02)
        unlocked = self.write_bytes(sid, REG_LOCK, [0])
        if not unlocked:
            self._sleep(0.015)
            unlocked = self.write_bytes(sid, REG_LOCK, [0])
        self._sleep(0.02)
        lock_ok = False
        try:
            # Writing 128 triggers internal EEPROM burn which may exceed default 30ms timeout;
            # never skip re-locking EEPROM on a slow status reply.
            self.write_bytes(sid, REG_TORQUE_ENABLE, [128], timeout=0.12)
            self._sleep(0.08)
        finally:
            for _ in range(3):
                if self.write_bytes(sid, REG_LOCK, [1]):
                    lock_ok = True
                    break
                self._sleep(0.02)
        self._sleep(0.02)
        tel = self.read_telemetry(sid)
        return bool(unlocked and lock_ok and tel["online"] and abs(int(tel["pos_ticks"]) - 2048) <= 12)

    def read_servo_diagnostics(self, sid: int, min_torque_ok: Optional[int] = None) -> Dict[str, Any]:
        """Inspect EEPROM limits/mode/torque registers and hardware error status for one servo."""
        tq_floor = (80 if int(sid) == 7 else 200) if min_torque_ok is None else int(min_torque_ok)
        online, ping_err = self.ping_with_error(sid)
        if not online:
            return {
                "id": sid,
                "online": False,
                "healthy": False,
                "error_byte": 0,
                "error_labels": [],
                "issues": ["离线（未响应 PING）"],
            }

        eep_raw, eep_err = self.read_bytes_with_error(sid, REG_MIN_ANGLE, 9)
        ofs_raw, ofs_err = self.read_bytes_with_error(sid, REG_OFS, 3)
        ram_raw, ram_err = self.read_bytes_with_error(sid, REG_TORQUE_ENABLE, 16)
        tel = self.read_telemetry(sid)

        min_angle = (eep_raw[0] | (eep_raw[1] << 8)) if eep_raw and len(eep_raw) >= 9 else None
        max_angle = (eep_raw[2] | (eep_raw[3] << 8)) if eep_raw and len(eep_raw) >= 9 else None
        max_torque = (eep_raw[7] | (eep_raw[8] << 8)) if eep_raw and len(eep_raw) >= 9 else None

        ofs_ticks_raw = (ofs_raw[0] | (ofs_raw[1] << 8)) if ofs_raw and len(ofs_raw) >= 3 else None
        mode = int(ofs_raw[2]) if ofs_raw and len(ofs_raw) >= 3 else None

        torque_enable = int(ram_raw[0]) if ram_raw and len(ram_raw) >= 16 else None
        accel = int(ram_raw[1]) if ram_raw and len(ram_raw) >= 16 else None
        goal_pos = (ram_raw[2] | (ram_raw[3] << 8)) if ram_raw and len(ram_raw) >= 16 else None
        goal_speed = (ram_raw[6] | (ram_raw[7] << 8)) if ram_raw and len(ram_raw) >= 16 else None
        torque_limit = (ram_raw[8] | (ram_raw[9] << 8)) if ram_raw and len(ram_raw) >= 16 else None
        lock = int(ram_raw[15]) if ram_raw and len(ram_raw) >= 16 else None

        err_byte = ping_err or eep_err or ofs_err or ram_err or 0
        error_labels = decode_status_error(err_byte)

        issues: List[str] = []
        if mode is None:
            issues.append("无法读取运行模式 (REG_MODE)")
        elif mode != 0:
            issues.append(f"运行模式={mode}（非位置模式 0）")
        if min_angle is None or max_angle is None:
            issues.append("无法读取角度限位")
        elif min_angle == 0 and max_angle == 0:
            issues.append("EEPROM 角度限位全为 0（会拒转）")
        elif min_angle >= max_angle or min_angle > 50 or max_angle < 4045:
            issues.append(f"角度限位异常 ({min_angle}~{max_angle})")
        if max_torque is None or max_torque < tq_floor:
            issues.append(f"EEPROM 最大扭矩偏低/清零 ({max_torque})")
        if torque_limit is not None and torque_limit < tq_floor:
            issues.append(f"RAM 扭矩限制偏低/清零 ({torque_limit})")
        if torque_enable is not None and torque_enable != 1:
            issues.append(f"未上力 (TORQUE_ENABLE={torque_enable})")
        if lock is not None and lock != 1:
            issues.append("EEPROM 未锁定 (REG_LOCK=0)")
        if err_byte != 0:
            issues.append("硬件报错: " + "/".join(error_labels))
        volt = float(tel.get("voltage_v", 0.0))
        if 0.0 < volt < 10.5:
            issues.append(f"供电偏低 ({volt}V)")

        return {
            "id": sid,
            "online": True,
            "healthy": len(issues) == 0,
            "mode": mode,
            "min_angle": min_angle,
            "max_angle": max_angle,
            "max_torque": max_torque,
            "ofs_raw": ofs_ticks_raw,
            "torque_enable": torque_enable,
            "accel": accel,
            "goal_pos": goal_pos,
            "goal_speed": goal_speed,
            "torque_limit": torque_limit,
            "lock": lock,
            "pos_ticks": tel.get("pos_ticks"),
            "deg": tel.get("deg"),
            "voltage_v": volt,
            "temp_c": tel.get("temp_c"),
            "load_pct": tel.get("load_pct"),
            "current_ma": tel.get("current_ma"),
            "error_byte": err_byte,
            "error_labels": error_labels,
            "issues": issues,
        }

    def ensure_eeprom_ready(self, sid: int, max_torque: int = 800) -> Dict[str, Any]:
        """Verify and repair EEPROM registers (MODE=0, MIN=0, MAX=4095, MAX_TORQUE, LOCK=1) without enabling torque."""
        target_tq = int(max_torque)
        min_ok = min(200, max(80, target_tq - 20))
        diag = self.read_servo_diagnostics(sid, min_torque_ok=min_ok)
        if not diag["online"]:
            return {"ok": False, "id": sid, "repaired": [], "diag": diag}

        repaired: List[str] = []
        need_eeprom = (
            diag["mode"] != 0
            or diag["min_angle"] != 0
            or diag["max_angle"] != 4095
            or diag["max_torque"] is None
            or diag["max_torque"] < min_ok
            or diag["max_torque"] > target_tq + 25
        )
        if need_eeprom:
            if diag["mode"] != 0:
                repaired.append(f"MODE {diag['mode']}->0")
            if diag["min_angle"] != 0 or diag["max_angle"] != 4095:
                repaired.append(f"LIMIT {diag['min_angle']}~{diag['max_angle']}->0~4095")
            if diag["max_torque"] is None or diag["max_torque"] < min_ok or diag["max_torque"] > target_tq + 25:
                repaired.append(f"MAX_TQ {diag['max_torque']}->{target_tq}")
            self.configure_safe_eeprom(sid, min_pos=0, max_pos=4095, max_torque=target_tq)
        elif diag["lock"] != 1:
            repaired.append("LOCK 0->1")
            self.write_bytes(sid, REG_LOCK, [1])

        after_diag = self.read_servo_diagnostics(sid, min_torque_ok=min_ok) if repaired else diag
        ok = (
            after_diag["online"]
            and after_diag["mode"] == 0
            and after_diag["min_angle"] == 0
            and after_diag["max_angle"] == 4095
            and (after_diag["max_torque"] or 0) >= min_ok
            and (after_diag["max_torque"] or 0) <= target_tq + 25
            and after_diag["lock"] == 1
        )
        return {"ok": ok, "id": sid, "repaired": repaired, "diag": after_diag}

    def ensure_position_mode_ready(
        self,
        sid: int,
        max_torque: int = 800,
        enable_torque: bool = True,
        hold_speed: int = 350,
        accel: int = 25,
    ) -> Dict[str, Any]:
        """Ensure EEPROM position-mode registers are valid, optionally soft-start & enable torque, and verify."""
        target_tq = int(max_torque)
        min_ok = min(200, max(80, target_tq - 20))
        eep_res = self.ensure_eeprom_ready(sid, max_torque=target_tq)
        if not eep_res["ok"]:
            return {"ok": False, "id": sid, "repaired": eep_res["repaired"], "diag": eep_res["diag"]}

        repaired = list(eep_res["repaired"])
        diag = eep_res["diag"]
        if enable_torque:
            tel = self.read_telemetry(sid)
            if not tel["online"]:
                return {"ok": False, "id": sid, "repaired": repaired, "diag": diag}
            hold_ticks = max(0, min(4095, int(tel["pos_ticks"])))
            spd = max(0, min(3400, int(hold_speed)))
            acc = max(0, min(254, int(accel)))
            self.write_bytes(
                sid,
                REG_ACCEL,
                [acc, hold_ticks & 0xFF, (hold_ticks >> 8) & 0xFF, 0, 0, spd & 0xFF, (spd >> 8) & 0xFF],
            )
            self.write_u16(sid, REG_TORQUE_LIMIT, target_tq)
            if not self.set_torque_enable(sid, True):
                self._sleep(0.01)
                self.set_torque_enable(sid, True)
            if diag.get("torque_enable") != 1:
                repaired.append("TORQUE_EN->1")
            if diag.get("torque_limit") is None or int(diag.get("torque_limit")) < min_ok or int(diag.get("torque_limit")) > target_tq + 25:
                repaired.append(f"TORQUE_LIM->{target_tq}")
            diag = self.read_servo_diagnostics(sid, min_torque_ok=min_ok)
            ok = bool(diag["online"] and diag["mode"] == 0 and diag["torque_enable"] == 1 and (diag["torque_limit"] or 0) >= min_ok and diag["lock"] == 1)
        else:
            ok = True
        return {"ok": ok, "id": sid, "repaired": repaired, "diag": diag}

    def move_servo(self, sid: int, ticks: int, speed: int = 500, accel: int = 25) -> bool:
        t = max(0, min(4095, int(ticks)))
        spd = max(0, min(3400, int(speed)))
        acc = max(0, min(254, int(accel)))
        payload = [
            acc,
            t & 0xFF, (t >> 8) & 0xFF,
            0, 0,
            spd & 0xFF, (spd >> 8) & 0xFF,
        ]
        ok = self.write_bytes(sid, REG_ACCEL, payload)
        return self.set_torque_enable(sid, True) and ok

    def sync_write_goals(self, targets: Sequence[Tuple[int, int, int, int]]) -> None:
        """
        Synchronized multi-servo goal write using INST_SYNC_WRITE (0x83).
        targets: sequence of (servo_id, goal_ticks, speed, accel) starting at REG_ACCEL (41), 7 bytes each.
        """
        if not targets:
            return
        params: List[int] = [REG_ACCEL, 7]
        for sid, ticks, speed, accel in targets:
            t = max(0, min(4095, int(ticks)))
            spd = max(0, min(3400, int(speed)))
            acc = max(0, min(254, int(accel)))
            params.extend([
                sid & 0xFF,
                acc & 0xFF,
                t & 0xFF, (t >> 8) & 0xFF,
                0, 0,
                spd & 0xFF, (spd >> 8) & 0xFF,
            ])
        pkt = build_packet(BROADCAST_ID, INST_SYNC_WRITE, params)
        self._tx_rx(pkt, expect_reply=False)

    def read_telemetry(self, sid: int, sign: int = 1, offset_deg: float = 0.0) -> Dict[str, Any]:
        """Burst read 15 bytes from REG_PRESENT_POS (56) through REG_PRESENT_CURRENT (69..70)."""
        raw = self.read_bytes(sid, REG_PRESENT_POS, 15)
        if raw is None or len(raw) < 15:
            return {
                "id": sid,
                "online": False,
                "pos_ticks": 2048,
                "deg": 0.0,
                "load_pct": 0.0,
                "voltage_v": 0.0,
                "temp_c": 0,
                "current_ma": 0,
            }
        pos_ticks = raw[0] | (raw[1] << 8)
        load_raw = raw[4] | (raw[5] << 8)
        volt_raw = raw[6]
        temp_c = raw[7]
        curr_raw = raw[13] | (raw[14] << 8)

        load_pct = (_decode_sign_mag_15(load_raw) / 1000.0) * 100.0
        current_ma = (curr_raw & 0x7FFF) * 6.5

        return {
            "id": sid,
            "online": True,
            "pos_ticks": pos_ticks,
            "deg": round(ticks_to_deg(pos_ticks, sign=sign, offset_deg=offset_deg), 2),
            "load_pct": round(load_pct, 1),
            "voltage_v": round(volt_raw * 0.1, 1),
            "temp_c": int(temp_c),
            "current_ma": int(round(current_ma)),
        }
