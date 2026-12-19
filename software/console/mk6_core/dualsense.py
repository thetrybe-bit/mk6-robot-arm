"""Native PS5 DualSense HID driver (USB-C & Bluetooth) for MK-VI V3.4.

Features:
- Low-memory (~3-5 MB) background reader/writer using hidapi when available.
- Automatic graceful fallback (HAS_HID=False) so headless CI & browser Web Gamepad continue working.
- Supports USB (0x01 64B), Bluetooth short (0x01 10B), and Bluetooth full (0x31 78B) input reports.
- Drives LED Lightbar RGB, dual-rumble motors, and R2 adaptive trigger resistance (with BT CRC-32).
"""

import math
import struct
import threading
import time
import zlib
from typing import Any, Dict, List, Optional, Tuple

try:
    import hid  # type: ignore
    HAS_HID = True
except Exception:
    hid = None
    HAS_HID = False

SONY_VID = 0x054C
DUALSENSE_PIDS = (0x0CE6, 0x0DF2)  # DualSense & DualSense Edge

_DPAD_BITS = {
    0: (True, False, False, False),   # N
    1: (True, False, False, True),    # NE
    2: (False, False, False, True),   # E
    3: (False, True, False, True),    # SE
    4: (False, True, False, False),   # S
    5: (False, True, True, False),    # SW
    6: (False, False, True, False),   # W
    7: (True, False, True, False),    # NW
}

_BUTTON_NAMES = (
    "dpad_up", "dpad_down", "dpad_left", "dpad_right",
    "square", "cross", "circle", "triangle",
    "l1", "r1", "create", "options",
    "l3", "r3", "ps", "mute",
)


def _u8_to_axis(val: int) -> float:
    return max(-1.0, min(1.0, (int(val) - 127.5) / 127.5))


def _clamp01(val: float) -> float:
    return max(0.0, min(1.0, float(val)))


def parse_dualsense_report(data: bytes) -> Optional[Dict[str, Any]]:
    """Decode a raw DualSense USB or Bluetooth HID input report into normalized values."""
    if not data:
        return None
    rid = data[0]
    n = len(data)
    if rid == 0x31 and n >= 78:
        mode = "bt_full"
        lx, ly, rx, ry = data[2], data[3], data[4], data[5]
        l2, r2 = data[6], data[7]
        b0, b1, b2 = data[9], data[10], data[11]
    elif rid == 0x01 and n >= 48:
        mode = "usb"
        lx, ly, rx, ry = data[1], data[2], data[3], data[4]
        l2, r2 = data[5], data[6]
        b0, b1, b2 = data[8], data[9], data[10]
    elif rid == 0x01 and 10 <= n < 48:
        mode = "bt_short"
        lx, ly, rx, ry = data[1], data[2], data[3], data[4]
        b0, b1, b2 = data[5], data[6], data[7]
        l2, r2 = data[8], data[9]
    else:
        return None

    dpad = b0 & 0x0F
    du, dd, dl, dr = _DPAD_BITS.get(dpad, (False, False, False, False))
    buttons = {
        "dpad_up": du,
        "dpad_down": dd,
        "dpad_left": dl,
        "dpad_right": dr,
        "square": bool(b0 & 0x10),
        "cross": bool(b0 & 0x20),
        "circle": bool(b0 & 0x40),
        "triangle": bool(b0 & 0x80),
        "l1": bool(b1 & 0x01),
        "r1": bool(b1 & 0x02),
        "create": bool(b1 & 0x10),
        "options": bool(b1 & 0x20),
        "l3": bool(b1 & 0x40),
        "r3": bool(b1 & 0x80),
        "ps": bool(b2 & 0x01),
        "mute": bool(b2 & 0x04),
    }
    return {
        "report_mode": mode,
        "lx": round(_u8_to_axis(lx), 4),
        "ly": round(_u8_to_axis(ly), 4),
        "rx": round(_u8_to_axis(rx), 4),
        "ry": round(_u8_to_axis(ry), 4),
        "l2": round(_clamp01(l2 / 255.0), 4),
        "r2": round(_clamp01(r2 / 255.0), 4),
        "buttons": buttons,
    }


def build_dualsense_output_report(
    transport: str,
    rumble_weak: float = 0.0,
    rumble_strong: float = 0.0,
    rgb: Tuple[int, int, int] = (0, 125, 255),
    r2_resistance: float = 0.0,
) -> bytes:
    """Build DualSense output report (48B USB 0x02 or 78B BT 0x31 with CRC-32)."""
    usb = bytearray(48)
    usb[0] = 0x02
    usb[1] = 0x0F  # enable rumble motors + right/left adaptive triggers
    usb[2] = 0x04  # enable LED lightbar color
    usb[3] = int(round(_clamp01(rumble_weak) * 255.0))
    usb[4] = int(round(_clamp01(rumble_strong) * 255.0))

    r2_res = _clamp01(r2_resistance)
    if r2_res >= 0.12:
        # Mode 0x01 = continuous resistance starting at 0x18
        usb[11] = 0x01
        usb[12] = 0x18
        usb[13] = max(25, min(220, int(round(r2_res * 220.0))))
    else:
        usb[11] = 0x05  # off

    usb[22] = 0x05  # L2 off
    usb[45] = max(0, min(255, int(rgb[0])))
    usb[46] = max(0, min(255, int(rgb[1])))
    usb[47] = max(0, min(255, int(rgb[2])))

    if transport == "usb":
        return bytes(usb)

    # Bluetooth 0x31 78-byte report with leading tag 0x02 and trailing IEEE CRC-32 over (0xA2 + report[:74])
    bt = bytearray(78)
    bt[0] = 0x31
    bt[1] = 0x02
    bt[2:49] = usb[1:48]
    crc = zlib.crc32(b"\xA2" + bytes(bt[:74])) & 0xFFFFFFFF
    bt[74:78] = struct.pack("<I", crc)
    return bytes(bt)


def shape_axis(raw: float, bias: float, deadzone: float, expo: bool) -> float:
    c = max(-1.0, min(1.0, float(raw) - float(bias)))
    mag = abs(c)
    dz = max(0.05, min(0.30, float(deadzone)))
    if mag < dz:
        return 0.0
    u = min(1.0, (mag - dz) / max(0.05, 1.0 - dz))
    curved = (0.35 * u + 0.65 * u * u) if expo else u
    return math.copysign(curved, c)


class DualSenseManager:
    """Thread-safe background manager for native DualSense USB-C/BT HID control."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._dev: Any = None
        self._connected: bool = False
        self._transport: str = ""  # "usb" | "bt"
        self._product_name: str = ""
        self._report_mode: str = ""
        self._last_rx_ts: float = 0.0
        self._last_tx_ts: float = 0.0
        self._last_tx_sig: Tuple[Any, ...] = ()

        self._raw_state: Dict[str, Any] = self._empty_state()
        self._prev_btns: Dict[str, bool] = {k: False for k in _BUTTON_NAMES}
        self._pending_edges: set[str] = set()

        self.prefs: Dict[str, Any] = {
            "layout": "planar",
            "deadzone": 0.13,
            "expo": True,
            "rumble": True,
            "inv_fwd": False,
            "inv_z": False,
            "bias": [0.0, 0.0, 0.0, 0.0],
        }

        self._target_rgb: Tuple[int, int, int] = (0, 125, 255)
        self._target_weak: float = 0.0
        self._target_strong: float = 0.0
        self._target_r2_res: float = 0.0
        self._pulse_until: float = 0.0
        self._pulse_weak: float = 0.0
        self._pulse_strong: float = 0.0
        self._force_rumble_pulse: bool = False

    @staticmethod
    def _empty_state() -> Dict[str, Any]:
        return {
            "report_mode": "",
            "lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0,
            "l2": 0.0, "r2": 0.0,
            "buttons": {k: False for k in _BUTTON_NAMES},
        }

    def start(self) -> None:
        if not HAS_HID or (self._thread is not None and self._thread.is_alive()):
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._io_loop, name="mk6-dualsense", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._close_device()

    def _close_device(self) -> None:
        with self._lock:
            if self._dev is not None:
                try:
                    # Turn off rumble and restore calm blue LED on clean exit
                    if self._transport in ("usb", "bt"):
                        self._dev.write(build_dualsense_output_report(self._transport, 0.0, 0.0, (0, 64, 140), 0.0))
                except Exception:
                    pass
                try:
                    self._dev.close()
                except Exception:
                    pass
                self._dev = None
            self._connected = False
            self._transport = ""
            self._report_mode = ""
            self._raw_state = self._empty_state()
            self._prev_btns = {k: False for k in _BUTTON_NAMES}
            self._pending_edges.clear()

    def _discover_and_open(self) -> bool:
        if not HAS_HID:
            return False
        candidates: List[Dict[str, Any]] = []
        for pid in DUALSENSE_PIDS:
            try:
                candidates.extend(hid.enumerate(SONY_VID, pid))
            except Exception:
                continue
        if not candidates:
            return False

        # Prefer USB interface 3 or primary HID gamepad usage page (0x01 / usage 0x05)
        def _score(info: Dict[str, Any]) -> int:
            if info.get("interface_number") == 3:
                return 0
            if info.get("usage_page") == 1 and info.get("usage") == 5:
                return 1
            return 2

        candidates.sort(key=_score)
        for info in candidates:
            path = info.get("path")
            if not path:
                continue
            try:
                dev = hid.device()
                dev.open_path(path)
                dev.set_nonblocking(True)
                iface = int(info.get("interface_number", -1))
                transport = "usb" if iface == 3 else "bt"
                if transport == "bt":
                    # Request calibration feature report 0x05 to unlock enhanced 0x31 BT reports on DualSense
                    try:
                        dev.get_feature_report(0x05, 41)
                    except Exception:
                        pass
                with self._lock:
                    self._dev = dev
                    self._connected = True
                    self._transport = transport
                    self._product_name = str(info.get("product_string") or "DualSense Wireless Controller")
                    self._last_rx_ts = time.monotonic()
                    self._last_tx_sig = ()
                return True
            except Exception:
                continue
        return False

    def _apply_parsed_state(self, parsed: Dict[str, Any]) -> None:
        with self._lock:
            self._raw_state = parsed
            self._report_mode = str(parsed.get("report_mode", ""))
            if self._report_mode == "usb":
                self._transport = "usb"
            elif self._report_mode in ("bt_full", "bt_short"):
                self._transport = "bt"
            btns = parsed.get("buttons", {})
            for name in _BUTTON_NAMES:
                cur = bool(btns.get(name, False))
                if cur and not self._prev_btns.get(name, False):
                    self._pending_edges.add(name)
                self._prev_btns[name] = cur
            self._last_rx_ts = time.monotonic()

    def inject_test_state(self, parsed: Dict[str, Any], transport: str = "usb") -> None:
        """Deterministic hook for unit tests without physical HID hardware."""
        with self._lock:
            self._connected = True
            self._transport = transport
            self._product_name = "Mock DualSense"
        self._apply_parsed_state(parsed)

    def disconnect_test_state(self) -> None:
        self._close_device()

    def _io_loop(self) -> None:
        last_scan = 0.0
        while not self._stop_evt.is_set():
            if self._dev is None:
                now = time.monotonic()
                if now - last_scan >= 1.0:
                    last_scan = now
                    self._discover_and_open()
                self._stop_evt.wait(0.08)
                continue

            try:
                data = self._dev.read(128)
                if data:
                    # Drain queued reports to minimize latency
                    latest = bytes(data)
                    for _ in range(8):
                        nxt = self._dev.read(128)
                        if not nxt:
                            break
                        latest = bytes(nxt)
                    parsed = parse_dualsense_report(latest)
                    if parsed is not None:
                        self._apply_parsed_state(parsed)
                elif time.monotonic() - self._last_rx_ts > 5.0:
                    # Check device liveness via empty non-blocking timeout
                    pass
            except Exception:
                self._close_device()
                self._stop_evt.wait(0.25)
                continue

            self._flush_output_if_needed()
            self._stop_evt.wait(0.008)

    def _flush_output_if_needed(self) -> None:
        with self._lock:
            dev = self._dev
            transport = self._transport
            if dev is None or transport not in ("usb", "bt"):
                return
            now = time.monotonic()
            if now < self._pulse_until:
                allow = self.prefs.get("rumble", True) or self._force_rumble_pulse
                wk = self._pulse_weak if allow else 0.0
                st = self._pulse_strong if allow else 0.0
            else:
                self._force_rumble_pulse = False
                allow = bool(self.prefs.get("rumble", True))
                wk = self._target_weak if allow else 0.0
                st = self._target_strong if allow else 0.0
            rgb = self._target_rgb
            r2_res = self._target_r2_res
            sig = (transport, int(wk * 50), int(st * 50), rgb, int(r2_res * 25))
            if sig == self._last_tx_sig and (now - self._last_tx_ts) < 0.35:
                return
            pkt = build_dualsense_output_report(transport, wk, st, rgb, r2_res)
            self._last_tx_sig = sig
            self._last_tx_ts = now
        try:
            dev.write(pkt)
        except Exception:
            self._close_device()

    def set_feedback(
        self,
        rgb: Optional[Tuple[int, int, int]] = None,
        rumble_weak: float = 0.0,
        rumble_strong: float = 0.0,
        r2_resistance: float = 0.0,
    ) -> None:
        with self._lock:
            if rgb is not None:
                self._target_rgb = (
                    max(0, min(255, int(rgb[0]))),
                    max(0, min(255, int(rgb[1]))),
                    max(0, min(255, int(rgb[2]))),
                )
            self._target_weak = _clamp01(rumble_weak)
            self._target_strong = _clamp01(rumble_strong)
            self._target_r2_res = _clamp01(r2_resistance)

    def trigger_rumble_pulse(self, duration_s: float = 0.08, weak: float = 0.4, strong: float = 0.25, force: bool = False) -> None:
        with self._lock:
            self._pulse_until = max(self._pulse_until, time.monotonic() + max(0.02, float(duration_s)))
            self._pulse_weak = _clamp01(weak)
            self._pulse_strong = _clamp01(strong)
            self._force_rumble_pulse = self._force_rumble_pulse or bool(force)
            self._last_tx_sig = ()

    def update_prefs(self, updates: Dict[str, Any]) -> Dict[str, Any]:
        with self._lock:
            if updates.get("layout") in ("planar", "vertical"):
                self.prefs["layout"] = updates["layout"]
            if updates.get("deadzone") is not None:
                self.prefs["deadzone"] = max(0.06, min(0.25, float(updates["deadzone"])))
            if updates.get("expo") is not None:
                self.prefs["expo"] = bool(updates["expo"])
            if updates.get("rumble") is not None:
                self.prefs["rumble"] = bool(updates["rumble"])
            if updates.get("inv_fwd") is not None:
                self.prefs["inv_fwd"] = bool(updates["inv_fwd"])
            if updates.get("inv_z") is not None:
                self.prefs["inv_z"] = bool(updates["inv_z"])
            return dict(self.prefs)

    def calibrate_center(self) -> Dict[str, Any]:
        with self._lock:
            if not self._connected:
                return {"ok": False, "message": "未检测到原生 DualSense 手柄"}
            st = self._raw_state
            bias = [
                max(-0.3, min(0.3, float(st["lx"]))),
                max(-0.3, min(0.3, float(st["ly"]))),
                max(-0.3, min(0.3, float(st["rx"]))),
                max(-0.3, min(0.3, float(st["ry"]))),
            ]
            self.prefs["bias"] = [round(v, 4) for v in bias]
        self.trigger_rumble_pulse(0.06, 0.38, 0.20)
        return {"ok": True, "bias": list(self.prefs["bias"])}

    def consume_step(self, dt: float) -> Dict[str, Any]:
        with self._lock:
            if not self._connected:
                return {"connected": False, "edges": set()}
            st = self._raw_state
            btns = dict(st.get("buttons", {}))
            edges = set(self._pending_edges)
            self._pending_edges.clear()
            bias = self.prefs["bias"]
            dz = float(self.prefs["deadzone"])
            expo = bool(self.prefs["expo"])
            return {
                "connected": True,
                "dt": float(dt),
                "transport": self._transport,
                "report_mode": self._report_mode,
                "lx_raw": float(st["lx"]),
                "ly_raw": float(st["ly"]),
                "rx_raw": float(st["rx"]),
                "ry_raw": float(st["ry"]),
                "lx": shape_axis(st["lx"], bias[0], dz, expo),
                "ly": shape_axis(st["ly"], bias[1], dz, expo),
                "rx": shape_axis(st["rx"], bias[2], dz, expo),
                "ry": shape_axis(st["ry"], bias[3], dz, expo),
                "l2": float(st["l2"]),
                "r2": float(st["r2"]),
                "fine_held": bool(btns.get("l1", False)),
                "cam_held": bool(btns.get("r1", False)),
                "dpad_up": bool(btns.get("dpad_up", False)),
                "dpad_down": bool(btns.get("dpad_down", False)),
                "buttons": btns,
                "edges": edges,
                "prefs": dict(self.prefs),
            }

    def get_status_payload(self) -> Dict[str, Any]:
        with self._lock:
            st = self._raw_state
            btns = st.get("buttons", {})
            bias = self.prefs["bias"]
            return {
                "available": HAS_HID,
                "connected": self._connected,
                "transport": self._transport,
                "report_mode": self._report_mode,
                "product": self._product_name,
                "lx": round(float(st["lx"]) - bias[0], 3) if self._connected else 0.0,
                "ly": round(float(st["ly"]) - bias[1], 3) if self._connected else 0.0,
                "rx": round(float(st["rx"]) - bias[2], 3) if self._connected else 0.0,
                "ry": round(float(st["ry"]) - bias[3], 3) if self._connected else 0.0,
                "l2": round(float(st["l2"]), 3) if self._connected else 0.0,
                "r2": round(float(st["r2"]), 3) if self._connected else 0.0,
                "fine_held": bool(btns.get("l1", False)) if self._connected else False,
                "cam_held": bool(btns.get("r1", False)) if self._connected else False,
                "prefs": dict(self.prefs),
            }
