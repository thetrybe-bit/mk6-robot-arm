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
REG_PRESENT_CURRENT = 69  # 2 bytes (6.5mA/unit)


def list_serial_ports() -> List[Dict[str, str]]:
    if not HAS_PYSERIAL:
        return []
    ports = []
    for p in serial.tools.list_ports.comports():
        ports.append({
            "device": p.device,
            "description": p.description or "",
            "hwid": p.hwid or "",
        })
    # Prefer usbmodem / usbserial (Waveshare CH343/CP2102) on macOS
    ports.sort(key=lambda x: (0 if ("usbmodem" in x["device"].lower() or "usbserial" in x["device"].lower()) else 1, x["device"]))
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

    def _tx_rx(self, packet: bytes, expect_reply: bool = True, reply_len: int = 6) -> Optional[Tuple[int, int, bytes]]:
        if self._ser is None:
            raise RuntimeError("串口未连接")
        with self._lock:
            if hasattr(self._ser, "reset_input_buffer"):
                self._ser.reset_input_buffer()
            self._ser.write(packet)
            if hasattr(self._ser, "flush"):
                self._ser.flush()
            if not expect_reply:
                return None
            raw = self._ser.read(reply_len)
            return parse_status_packet(raw)

    def ping(self, sid: int) -> bool:
        pkt = build_packet(sid, INST_PING)
        res = self._tx_rx(pkt, expect_reply=(sid != BROADCAST_ID), reply_len=6)
        return res is not None and res[0] == sid

    def scan_bus(self, id_range: Sequence[int] = tuple(range(1, 20))) -> List[int]:
        found = []
        for sid in id_range:
            if self.ping(sid):
                found.append(sid)
        return found

    def read_bytes(self, sid: int, addr: int, length: int) -> Optional[bytes]:
        pkt = build_packet(sid, INST_READ, [addr, length])
        res = self._tx_rx(pkt, expect_reply=True, reply_len=6 + length)
        if res is None or res[0] != sid or len(res[2]) < length:
            return None
        return res[2][:length]

    def write_bytes(self, sid: int, addr: int, data: Sequence[int]) -> bool:
        pkt = build_packet(sid, INST_WRITE, [addr] + list(data))
        expect = sid != BROADCAST_ID
        res = self._tx_rx(pkt, expect_reply=expect, reply_len=6)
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
        """Unlock EEPROM -> set Position Mode (0), Angle Limits, Max Torque -> Lock EEPROM."""
        ok = self.write_bytes(sid, REG_LOCK, [0])
        time.sleep(0.01)
        ok = ok and self.write_bytes(sid, REG_MODE, [0])
        ok = ok and self.write_u16(sid, REG_MIN_ANGLE, min_pos)
        ok = ok and self.write_u16(sid, REG_MAX_ANGLE, max_pos)
        ok = ok and self.write_u16(sid, REG_MAX_TORQUE, max_torque)
        time.sleep(0.01)
        ok = ok and self.write_bytes(sid, REG_LOCK, [1])
        return ok

    def set_id(self, old_id: int, new_id: int, max_torque: int = 800) -> bool:
        """Safely reassign single servo ID in EEPROM and verify with ping."""
        if not (0 <= new_id <= 253):
            raise ValueError("ID 必须在 0~253 之间")
        if not self.write_bytes(old_id, REG_LOCK, [0]):
            return False
        time.sleep(0.015)
        self.write_bytes(old_id, REG_ID, [new_id])
        time.sleep(0.025)
        # Re-lock & configure safe defaults on the new ID
        self.configure_safe_eeprom(new_id, min_pos=0, max_pos=4095, max_torque=max_torque)
        time.sleep(0.015)
        return self.ping(new_id)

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
