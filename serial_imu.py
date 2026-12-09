"""
Serial IMU Reader & Sensor Fusion for Aries v3 (L3GD20 + LSM303DLHC).
Supports both:
  1. Legacy 3-axis accel stream from script_FINAL.ino:
       Acc: ax, ay, az
  2. Full 9-DOF stream (50 Hz):
       IMU: ax, ay, az, gx, gy, gz, mx, my, mz
     (accel in m/s^2, gyro in rad/s, mag in uT)
"""

import math
import re
import threading
import time
from typing import Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports


def _rot_matrix_from_euler(roll_deg: float, pitch_deg: float, yaw_deg: float) -> List[List[float]]:
    """Build ZYX intrinsic rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)

    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ]


def _matmul(A: List[List[float]], B: List[List[float]]) -> List[List[float]]:
    return [
        [sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _transpose(A: List[List[float]]) -> List[List[float]]:
    return [[A[j][i] for j in range(3)] for i in range(3)]


def _euler_from_rot_matrix(R: List[List[float]]) -> Tuple[float, float, float]:
    """Extract (roll, pitch, yaw) in degrees from ZYX rotation matrix."""
    sp = max(-1.0, min(1.0, -R[2][0]))
    pitch = math.asin(sp)
    if abs(abs(sp) - 1.0) > 1e-6:
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-R[0][1], R[1][1])
    return (
        math.degrees(roll),
        math.degrees(pitch),
        (math.degrees(yaw) + 360.0) % 360.0,
    )


def _shortest_angle_diff(current: float, target: float) -> float:
    return ((target - current + 540.0) % 360.0) - 180.0


class SerialIMUManager:
    """Thread-safe serial reader with complementary filter and 3D level tare."""

    _ACC_RE = re.compile(
        r"Acc:\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)"
    )
    _IMU_RE = re.compile(
        r"IMU:\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)"
        r"\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)"
        r"\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)\s*,\s*([-+]?\d*\.?\d+)"
    )

    def __init__(self, default_port: Optional[str] = None, baudrate: int = 115200):
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._baudrate = baudrate
        self._preferred_port = default_port or self._auto_detect_port()
        self._active_port: Optional[str] = None
        self._serial: Optional[serial.Serial] = None

        self._connected = False
        self._last_error: Optional[str] = None
        self._stream_format = "none"
        self._packet_count = 0
        self._last_packet_ts = 0.0
        self._hz = 0.0
        self._hz_window_start = time.time()
        self._hz_window_count = 0

        # Raw orientation (before tare) and filtered state
        self._raw_roll = 0.0
        self._raw_pitch = 0.0
        self._raw_yaw = 0.0
        self._filter_initialized = False
        self._last_update_t = time.time()

        # Latest sensor values
        self._roll_rate = 0.0
        self._pitch_rate = 0.0
        self._yaw_rate = 0.0
        self._accel = (0.0, 0.0, 9.81)
        self._mag = (0.0, 0.0, 0.0)

        # Optional 3D tare rotation matrix (R_zero^T)
        self._tare_inv: Optional[List[List[float]]] = None

    @staticmethod
    def list_ports() -> List[Dict[str, str]]:
        ports = []
        for p in serial.tools.list_ports.comports():
            ports.append({
                "device": p.device,
                "description": p.description or p.device,
            })
        return ports

    @staticmethod
    def _auto_detect_port() -> Optional[str]:
        ports = list(serial.tools.list_ports.comports())
        # Prefer CP210x / USB UART (Aries v3 uses Silicon Labs CP210x)
        for p in ports:
            desc = (p.description or "").lower()
            if "cp210" in desc or "uart" in desc or "usb" in desc:
                return p.device
        for p in ports:
            if p.device != "COM1":
                return p.device
        return ports[0].device if ports else None

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="serial-imu")
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._close_serial()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def connect(self, port: Optional[str] = None, baudrate: int = 115200) -> Dict:
        with self._lock:
            self._preferred_port = port or self._auto_detect_port()
            self._baudrate = baudrate
            self._last_error = None
            self._filter_initialized = False
        self._close_serial()
        return self.get_status()

    def disconnect(self) -> Dict:
        with self._lock:
            self._preferred_port = None
            self._connected = False
            self._active_port = None
        self._close_serial()
        return self.get_status()

    def zero_level(self) -> Dict:
        """Capture current orientation as level (0, 0, 0)."""
        with self._lock:
            r_cur = _rot_matrix_from_euler(self._raw_roll, self._raw_pitch, self._raw_yaw)
            self._tare_inv = _transpose(r_cur)
        return {"zeroed": True}

    def clear_zero(self) -> Dict:
        """Remove level tare offset."""
        with self._lock:
            self._tare_inv = None
        return {"zeroed": False}

    def _close_serial(self) -> None:
        ser = self._serial
        self._serial = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _run(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                port = self._preferred_port or self._auto_detect_port()
                baud = self._baudrate

            if not port:
                with self._lock:
                    self._connected = False
                    self._active_port = None
                    self._last_error = "No serial port detected"
                time.sleep(1.5)
                continue

            try:
                ser = serial.Serial(port, baud, timeout=1.0)
                self._serial = ser
                with self._lock:
                    self._connected = True
                    self._active_port = port
                    self._preferred_port = port
                    self._last_error = None
                    self._hz_window_start = time.time()
                    self._hz_window_count = 0

                while not self._stop_event.is_set() and self._serial is ser:
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode(errors="ignore").strip()
                    if line:
                        self._process_line(line)

            except Exception as exc:
                with self._lock:
                    self._connected = False
                    self._active_port = None
                    self._last_error = str(exc)
                self._close_serial()
                time.sleep(1.5)

    def _process_line(self, line: str) -> None:
        now = time.time()

        imu_match = self._IMU_RE.search(line)
        if imu_match:
            ax, ay, az, gx, gy, gz, mx, my, mz = (float(v) for v in imu_match.groups())
            self._update_9dof(ax, ay, az, gx, gy, gz, mx, my, mz, now)
            return

        acc_match = self._ACC_RE.search(line)
        if acc_match:
            ax, ay, az = (float(v) for v in acc_match.groups())
            self._update_accel_only(ax, ay, az, now)

    def _update_hz(self, now: float, fmt: str) -> None:
        self._stream_format = fmt
        self._packet_count += 1
        self._last_packet_ts = now
        self._hz_window_count += 1
        elapsed = now - self._hz_window_start
        if elapsed >= 1.0:
            self._hz = round(self._hz_window_count / elapsed, 1)
            self._hz_window_start = now
            self._hz_window_count = 0

    def _update_accel_only(self, ax: float, ay: float, az: float, now: float) -> None:
        # Aerospace roll/pitch from gravity vector
        acc_roll = math.degrees(math.atan2(ay, az))
        acc_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))

        with self._lock:
            if not self._filter_initialized:
                self._raw_roll = acc_roll
                self._raw_pitch = acc_pitch
                self._raw_yaw = 0.0
                self._filter_initialized = True
            else:
                # Light low-pass smoothing for jitter reduction
                alpha = 0.45
                self._raw_roll += _shortest_angle_diff(self._raw_roll, acc_roll) * alpha
                self._raw_pitch += (acc_pitch - self._raw_pitch) * alpha

            self._accel = (ax, ay, az)
            self._roll_rate = 0.0
            self._pitch_rate = 0.0
            self._yaw_rate = 0.0
            self._last_update_t = now
            self._update_hz(now, "accel")

    def _update_9dof(
        self,
        ax: float, ay: float, az: float,
        gx: float, gy: float, gz: float,
        mx: float, my: float, mz: float,
        now: float,
    ) -> None:
        # Gyro rates from Adafruit_L3GD20_U are in rad/s -> convert to deg/s
        gx_dps = math.degrees(gx)
        gy_dps = math.degrees(gy)
        gz_dps = math.degrees(gz)

        acc_norm = math.sqrt(ax * ax + ay * ay + az * az)
        acc_roll = math.degrees(math.atan2(ay, az)) if acc_norm > 0.1 else self._raw_roll
        acc_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az))) if acc_norm > 0.1 else self._raw_pitch

        with self._lock:
            dt = max(0.001, min(0.25, now - self._last_update_t))
            self._last_update_t = now

            if not self._filter_initialized:
                roll = acc_roll
                pitch = acc_pitch
            else:
                # Complementary filter (96% gyro integration + 4% accel gravity)
                roll = self._raw_roll + gx_dps * dt
                pitch = self._raw_pitch + gy_dps * dt
                roll = roll + _shortest_angle_diff(roll, acc_roll) * 0.04
                pitch = pitch * 0.96 + acc_pitch * 0.04

            # Tilt-compensated magnetometer heading if mag data is non-zero
            mag_norm = math.sqrt(mx * mx + my * my + mz * mz)
            if mag_norm > 0.1:
                r_rad = math.radians(roll)
                p_rad = math.radians(pitch)
                xh = mx * math.cos(p_rad) + mz * math.sin(p_rad)
                yh = (
                    mx * math.sin(r_rad) * math.sin(p_rad)
                    + my * math.cos(r_rad)
                    - mz * math.sin(r_rad) * math.cos(p_rad)
                )
                mag_yaw = (math.degrees(math.atan2(-yh, xh)) + 360.0) % 360.0
                if not self._filter_initialized:
                    yaw = mag_yaw
                else:
                    yaw_pred = (self._raw_yaw + gz_dps * dt) % 360.0
                    yaw = (yaw_pred + _shortest_angle_diff(yaw_pred, mag_yaw) * 0.05) % 360.0
            else:
                yaw = ((self._raw_yaw if self._filter_initialized else 0.0) + gz_dps * dt) % 360.0

            self._raw_roll = ((roll + 180.0) % 360.0) - 180.0
            self._raw_pitch = max(-89.9, min(89.9, pitch))
            self._raw_yaw = yaw
            self._filter_initialized = True

            self._roll_rate = gx_dps
            self._pitch_rate = gy_dps
            self._yaw_rate = gz_dps
            self._accel = (ax, ay, az)
            self._mag = (mx, my, mz)
            self._update_hz(now, "9dof")

    def has_live_data(self, max_age_sec: float = 3.0) -> bool:
        with self._lock:
            return (
                self._connected
                and self._filter_initialized
                and (time.time() - self._last_packet_ts) <= max_age_sec
            )

    def get_imu_data(self) -> Dict:
        with self._lock:
            roll = self._raw_roll
            pitch = self._raw_pitch
            yaw = self._raw_yaw

            if self._tare_inv is not None:
                r_cur = _rot_matrix_from_euler(roll, pitch, yaw)
                r_rel = _matmul(self._tare_inv, r_cur)
                roll, pitch, yaw = _euler_from_rot_matrix(r_rel)

            return {
                "roll": round(roll, 3),
                "pitch": round(pitch, 3),
                "yaw": round(yaw, 3),
                "roll_rate": round(self._roll_rate, 3),
                "pitch_rate": round(self._pitch_rate, 3),
                "yaw_rate": round(self._yaw_rate, 3),
                "accel_x": round(self._accel[0], 4),
                "accel_y": round(self._accel[1], 4),
                "accel_z": round(self._accel[2], 4),
                "timestamp": round(self._last_packet_ts or time.time(), 3),
                "source": "serial",
                "format": self._stream_format,
                "zeroed": self._tare_inv is not None,
            }

    def get_status(self) -> Dict:
        with self._lock:
            age = round(time.time() - self._last_packet_ts, 2) if self._last_packet_ts else None
            return {
                "connected": self._connected,
                "port": self._active_port,
                "preferred_port": self._preferred_port,
                "baudrate": self._baudrate,
                "stream_format": self._stream_format,
                "packet_count": self._packet_count,
                "hz": self._hz,
                "last_packet_age": age,
                "zeroed": self._tare_inv is not None,
                "error": self._last_error,
            }
