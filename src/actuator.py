"""Abstract actuator interface supporting Enrico's ESP32 Arduino firmware,
Manuel's Zephyr/PCA9685 firmware, and a zero-hardware Mock backend.
"""

from __future__ import annotations

import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

try:
    import serial
except ImportError:
    serial = None


@dataclass
class AckTiming:
    seq: int
    board_ms: int
    rtt_ms: float


def closed_form_ik_deg(
    roll_deg: float,
    pitch_deg: float,
    z_asse_inf_mm: float = -18.0,
    dist_assi_mm: float = 36.0,
    r_attacco_mm: float = 100.0,
    z_attacco_mm: float = 18.0,
    r_albero_mm: float = 80.0,
    z_albero_mm: float = -21.0,
    braccetto_mm: float = 20.0,
    asta_mm: float = 57.0,
) -> Optional[Tuple[float, float]]:
    """Closed-form 2-DOF pushrod inverse kinematics matching Design_e1r0 CAD
    and Labirinto_ESP32.ino. Returns (theta0_deg, theta1_deg) or None if unreachable.
    """
    al = math.radians(roll_deg)
    be = math.radians(pitch_deg)
    ca, sa = math.cos(al), math.sin(al)
    cb, sb = math.cos(be), math.sin(be)

    # R = Ry(pitch) * Rx(roll)
    R = (
        (cb, sb * sa, sb * ca),
        (0.0, ca, -sa),
        (-sb, cb * sa, cb * ca),
    )
    C = (dist_assi_mm * sb, 0.0, z_asse_inf_mm + dist_assi_mm * cb)

    thetas = []
    for i in range(2):
        u = (1.0, 0.0, 0.0) if i == 0 else (0.0, 1.0, 0.0)
        v = (r_attacco_mm * u[0], r_attacco_mm * u[1], z_attacco_mm)
        d = [0.0, 0.0, 0.0]
        for k in range(3):
            B = C[k] + R[k][0] * v[0] + R[k][1] * v[1] + R[k][2] * v[2]
            S = z_albero_mm if k == 2 else r_albero_mm * u[k]
            d[k] = B - S
        a = 2.0 * braccetto_mm * (d[0] * u[0] + d[1] * u[1])
        b = 2.0 * braccetto_mm * d[2]
        c = d[0] ** 2 + d[1] ** 2 + d[2] ** 2 + braccetto_mm**2 - asta_mm**2
        m = math.hypot(a, b)
        if m == 0.0 or abs(c) > m:
            return None
        thetas.append(math.degrees(math.atan2(b, a) - math.acos(c / m)))
    return (thetas[0], thetas[1])


class Actuator(ABC):
    """Unified hardware abstraction for the 2-DOF tilting platform."""

    @abstractmethod
    def connect(self) -> None:
        ...

    @abstractmethod
    def enable(self) -> bool:
        ...

    @abstractmethod
    def send_tilt(self, roll_deg: float, pitch_deg: float, seq: Optional[int] = None) -> None:
        ...

    @abstractmethod
    def center(self) -> None:
        ...

    @abstractmethod
    def stop(self) -> None:
        ...

    @abstractmethod
    def close(self) -> None:
        ...

    def poll_ack(self) -> Optional[AckTiming]:
        return None


class MockActuator(Actuator):
    """No-hardware backend for dry-run vision + PID testing."""

    def __init__(self) -> None:
        self.enabled = False
        self.last_cmd: Tuple[float, float] = (0.0, 0.0)
        self._last_seq: Optional[int] = None

    def connect(self) -> None:
        pass

    def enable(self) -> bool:
        self.enabled = True
        return True

    def send_tilt(self, roll_deg: float, pitch_deg: float, seq: Optional[int] = None) -> None:
        self.last_cmd = (roll_deg, pitch_deg)
        self._last_seq = seq

    def center(self) -> None:
        self.last_cmd = (0.0, 0.0)

    def stop(self) -> None:
        self.enabled = False
        self.last_cmd = (0.0, 0.0)

    def close(self) -> None:
        self.stop()

    def poll_ack(self) -> Optional[AckTiming]:
        if self._last_seq is not None:
            seq = self._last_seq
            self._last_seq = None
            return AckTiming(seq=seq, board_ms=0, rtt_ms=0.0)
        return None


class EnricoESP32Actuator(Actuator):
    """Driver for firmware/enrico_esp32_e0r0/Labirinto_ESP32.ino (115200 8N1).

    Protocol:
      ?                    -> CFG ...
      A                    -> OK A (enable PWM at neutral)
      P                    -> OK P (detach PWM, GPIO LOW)
      T <roll> <pitch> [s] -> onboard IK + limits + ramp (+ optional ACK <s> <t_ms>)
    """

    def __init__(self, port: str = "COM3", baud: int = 115200) -> None:
        self.port = port
        self.baud = baud
        self.ser = None
        self.cfg: Dict[str, str] = {}
        self.last_tel: Dict[str, str] = {}
        self.enabled = False
        self._buf = bytearray()
        self._sent_ts: Dict[int, float] = {}
        self._latest_ack: Optional[AckTiming] = None

    def connect(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run: pip install pyserial")
        self.ser = serial.Serial(self.port, self.baud, timeout=0)
        self._buf.clear()
        t0 = time.monotonic()
        queried = False
        while time.monotonic() - t0 < 4.5:
            self._drain_rx()
            if self.cfg:
                return
            if not queried and (time.monotonic() - t0) > 2.5:
                self._write("?\n")
                queried = True
            time.sleep(0.01)
        raise RuntimeError(f"No CFG received from Labirinto_ESP32 on {self.port}")

    @property
    def tilt_mode_ready(self) -> bool:
        return self.cfg.get("tarato") == "1" and self.cfg.get("ik_ok") == "1"

    def enable(self) -> bool:
        if self.ser is None:
            return False
        self._write("A\n")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            self._drain_rx()
            if self.enabled:
                return True
            time.sleep(0.005)
        return False

    def send_tilt(self, roll_deg: float, pitch_deg: float, seq: Optional[int] = None) -> None:
        if self.ser is None or not self.enabled:
            return
        cmd = f"T {roll_deg + 0.0:.2f} {pitch_deg + 0.0:.2f}"
        if seq is not None:
            cmd += f" {int(seq)}"
            self._sent_ts[int(seq)] = time.perf_counter()
        self._write(cmd + "\n")
        self._drain_rx()

    def send_us(self, us0: int, us1: int, seq: Optional[int] = None) -> None:
        if self.ser is None or not self.enabled:
            return
        cmd = f"S {int(us0)} {int(us1)}"
        if seq is not None:
            cmd += f" {int(seq)}"
            self._sent_ts[int(seq)] = time.perf_counter()
        self._write(cmd + "\n")
        self._drain_rx()

    def center(self) -> None:
        if self.enabled:
            if self.tilt_mode_ready:
                self.send_tilt(0.0, 0.0)
            elif "neutro" in self.cfg:
                n0, n1 = (int(round(float(x))) for x in self.cfg["neutro"].split(","))
                self.send_us(n0, n1)

    def stop(self) -> None:
        self.enabled = False
        self._sent_ts.clear()
        self._latest_ack = None
        if self.ser is not None:
            try:
                self._write("P\n")
                self.ser.flush()
            except OSError:
                pass

    def close(self) -> None:
        self.stop()
        if self.ser is not None:
            try:
                self.ser.close()
            except OSError:
                pass
            self.ser = None

    def poll_ack(self) -> Optional[AckTiming]:
        self._drain_rx()
        ack = self._latest_ack
        self._latest_ack = None
        return ack

    def _write(self, line: str) -> None:
        if self.ser is not None:
            self.ser.write(line.encode("ascii"))

    def _drain_rx(self) -> None:
        if self.ser is None:
            return
        n = self.ser.in_waiting
        if n:
            self._buf += self.ser.read(n)
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                break
            raw = bytes(self._buf[:idx]).decode("utf-8", errors="replace").strip()
            del self._buf[: idx + 1]
            self._parse_line(raw)
        if len(self._buf) > 2048:
            self._buf.clear()

    def _parse_line(self, raw: str) -> None:
        toks = raw.split()
        if not toks:
            return
        tag = toks[0]
        if tag == "CFG":
            self.cfg = dict(t.split("=", 1) for t in toks[1:] if "=" in t)
        elif tag == "TEL":
            self.last_tel = dict(t.split("=", 1) for t in toks[1:] if "=" in t)
        elif tag == "OK" and len(toks) >= 2:
            if toks[1] == "A":
                self.enabled = True
            elif toks[1] == "P":
                self.enabled = False
        elif tag == "ERR" and len(toks) >= 2:
            if toks[1] in ("FERMO", "LEDC"):
                self.enabled = False
        elif tag == "ACK" and len(toks) >= 3:
            try:
                seq = int(toks[1])
                board_ms = int(toks[2])
                t_sent = self._sent_ts.pop(seq, None)
                if t_sent is not None:
                    rtt_ms = (time.perf_counter() - t_sent) * 1000.0
                    self._latest_ack = AckTiming(seq=seq, board_ms=board_ms, rtt_ms=rtt_ms)
                if len(self._sent_ts) > 100:
                    self._sent_ts.clear()
            except ValueError:
                pass


class ZephyrPCA9685Actuator(Actuator):
    """Adapter for Manuel's ESP32 Zephyr shell + PCA9685 firmware.

    Uses closed_form_ik_deg() on the host and transmits a single 'servo all' line
    per control cycle to halve UART latency.
    """

    def __init__(
        self,
        port: str = "COM3",
        baud: int = 115200,
        neutral_deg: Tuple[int, int] = (90, 90),
        direction: Tuple[int, int] = (1, 1),
    ) -> None:
        self.port = port
        self.baud = baud
        self.neutral_deg = neutral_deg
        self.direction = direction
        self.ser = None
        self.enabled = False

    def connect(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run: pip install pyserial")
        self.ser = serial.Serial(self.port, self.baud, timeout=0)
        time.sleep(0.2)
        self.center()

    def enable(self) -> bool:
        self.enabled = self.ser is not None
        return self.enabled

    def send_tilt(self, roll_deg: float, pitch_deg: float, seq: Optional[int] = None) -> None:
        if self.ser is None or not self.enabled:
            return
        ik = closed_form_ik_deg(roll_deg, pitch_deg)
        if ik is None:
            return
        a0 = int(round(self.neutral_deg[0] + self.direction[0] * ik[0]))
        a1 = int(round(self.neutral_deg[1] + self.direction[1] * ik[1]))
        a0 = max(0, min(180, a0))
        a1 = max(0, min(180, a1))
        cmd = f"servo all {a0} {a1} 90 90\n"
        self.ser.write(cmd.encode("ascii"))

    def center(self) -> None:
        if self.ser is not None:
            self.ser.write(b"servo centerall\n")

    def stop(self) -> None:
        self.enabled = False
        self.center()

    def close(self) -> None:
        self.stop()
        if self.ser is not None:
            try:
                self.ser.close()
            except OSError:
                pass
            self.ser = None


def create_actuator(backend: str, port: str, baud: int) -> Actuator:
    name = backend.lower().strip()
    if name == "mock":
        return MockActuator()
    if name == "enrico":
        return EnricoESP32Actuator(port=port, baud=baud)
    if name == "zephyr":
        return ZephyrPCA9685Actuator(port=port, baud=baud)
    raise ValueError(f"Unknown actuator backend: {backend}")


USB_SERIAL_VIDS = {0x303A, 0x10C4, 0x1A86, 0x0403}  # Espressif, CP210x, CH340, FTDI


def candidate_ports(preferred: str) -> List[str]:
    """Serial ports that can be the ESP32, the configured one first."""
    from serial.tools import list_ports

    found = [p.device for p in list_ports.comports() if p.vid in USB_SERIAL_VIDS]
    return sorted(found, key=lambda device: (device.upper() != preferred.upper(), device))


def connect_actuator(backend: str, port: str, baud: int) -> Actuator:
    """Open the board, looking for its serial port if it is not on the configured one."""
    ports = [port] if backend != "enrico" else candidate_ports(port)
    if not ports:
        raise RuntimeError("Connect the ESP32 with its USB cable, then retry.")
    errors = []
    for device in ports:
        actuator = create_actuator(backend, device, baud)
        try:
            actuator.connect()
            return actuator
        except Exception as exc:
            actuator.close()
            errors.append(f"{device}: {exc}")
    raise RuntimeError("The ESP32 does not answer. Close other programs that use it, then retry.\n" + "\n".join(errors))
