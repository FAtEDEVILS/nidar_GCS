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

try:
    import serial
    import serial.tools.list_ports as serial_list_ports
except ImportError:  # pragma: no cover - allow simulated mode without pyserial
    serial = None
    serial_list_ports = None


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
    _HB_RE = re.compile(
        r"HB:\s*(\d+)\s*,\s*(\d+)\s*,\s*([^,\s]+)\s*,\s*([^,\s]+)(?:\s*,\s*([01]{3}))?"
    )
    _FW_RE = re.compile(r"NIDAR_FW:\s*([^,\s]+)\s*,\s*([^,\s]+)")

    HEARTBEAT_TIMEOUT_SEC = 4.5
    HANDSHAKE_TIMEOUT_SEC = 3.5

    def __init__(self, default_port: Optional[str] = None, baudrate: int = 115200):
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._baudrate = baudrate
        self._preferred_port = default_port or self._auto_detect_port()
        self._active_port: Optional[str] = None
        self._serial: Optional[object] = None

        self._connected = False
        self._link_enabled = False
        self._last_error: Optional[str] = None
        self._firmware_valid = False
        self._heartbeat_ok = False
        self._board_id: Optional[str] = None
        self._firmware_version: Optional[str] = None
        self._sensor_flags: Optional[str] = None
        self._heartbeat_seq = 0
        self._heartbeat_count = 0
        self._last_heartbeat_ts = 0.0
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

        # Sensor calibration biases/offsets
        self._gyro_bias: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._accel_bias: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._mag_offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    @staticmethod
    def list_ports() -> List[Dict[str, str]]:
        if serial_list_ports is None:
            return []
        ports = []
        for p in serial_list_ports.comports():
            ports.append({
                "device": p.device,
                "description": p.description or p.device,
            })
        return ports

    @staticmethod
    def _auto_detect_port() -> Optional[str]:
        if serial_list_ports is None:
            return None
        ports = list(serial_list_ports.comports())
        # Prefer CP210x / USB UART (Aries v3 uses Silicon Labs CP210x)
        usb_keywords = ("cp210", "slab", "uart", "usb", "ftdi", "ch340", "ttyusb", "ttyacm", "usbmodem", "usbserial")
        for p in ports:
            hay = f"{p.device} {p.description or ''}".lower()
            if any(k in hay for k in usb_keywords):
                return p.device
        # On Windows, fall back to non-COM1 hardware COM ports (skipping Bluetooth/virtual macOS ports)
        for p in ports:
            dev = p.device.lower()
            if dev.startswith("com") and p.device != "COM1":
                return p.device
        return None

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

    def _reset_link_state(self, error: Optional[str] = None) -> None:
        self._link_enabled = False
        self._connected = False
        self._active_port = None
        self._firmware_valid = False
        self._heartbeat_ok = False
        self._board_id = None
        self._firmware_version = None
        self._sensor_flags = None
        self._heartbeat_seq = 0
        self._last_heartbeat_ts = 0.0
        self._stream_format = "none"
        self._hz = 0.0
        self._filter_initialized = False
        self._last_error = error

    def connect(
        self,
        port: Optional[str] = None,
        baudrate: int = 115200,
        timeout_sec: Optional[float] = None,
    ) -> Dict:
        """Open USB serial port and validate NIDAR firmware + heartbeat before accepting link."""
        with self._lock:
            self._reset_link_state(error=None)
            target_port = port or self._preferred_port or self._auto_detect_port()
            self._preferred_port = target_port
            self._baudrate = baudrate
        self._close_serial()

        if serial is None:
            with self._lock:
                self._reset_link_state(
                    "pyserial is not installed; cannot validate ARIES board over USB"
                )
            return self.get_status()

        if not target_port:
            with self._lock:
                self._reset_link_state(
                    "No ARIES USB serial port detected. Connect the board over USB and try again."
                )
            return self.get_status()

        try:
            ser = serial.Serial(target_port, baudrate, timeout=0.2)
        except Exception as exc:
            with self._lock:
                self._reset_link_state(f"Failed to open USB port {target_port}: {exc}")
            return self.get_status()

        wait_sec = self.HANDSHAKE_TIMEOUT_SEC if timeout_sec is None else timeout_sec
        deadline = time.time() + wait_sec
        saw_other_data = False
        ping_sent_second = False

        try:
            if hasattr(ser, "reset_input_buffer"):
                ser.reset_input_buffer()
        except Exception:
            pass

        def _send_ping() -> None:
            try:
                ser.write(b"PING\n")
                if hasattr(ser, "flush"):
                    ser.flush()
            except Exception:
                pass

        _send_ping()
        start_ts = time.time()

        try:
            while not self._stop_event.is_set() and time.time() < deadline:
                if not ping_sent_second and (time.time() - start_ts) >= 2.1:
                    ping_sent_second = True
                    _send_ping()

                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode(errors="ignore").strip()
                if not line:
                    continue

                if self._process_line(line):
                    with self._lock:
                        self._serial = ser
                        self._link_enabled = True
                        self._connected = True
                        self._active_port = target_port
                        self._preferred_port = target_port
                        self._firmware_valid = True
                        self._heartbeat_ok = True
                        self._last_error = None
                        self._hz_window_start = time.time()
                        self._hz_window_count = 0
                    return self.get_status()
                saw_other_data = True
        except Exception as exc:
            try:
                ser.close()
            except Exception:
                pass
            with self._lock:
                self._reset_link_state(f"USB communication error on {target_port}: {exc}")
            return self.get_status()

        try:
            ser.close()
        except Exception:
            pass

        msg = (
            f"Firmware validation failed on {target_port}: USB device responded but did not "
            f"produce a NIDAR heartbeat (HB:...). Flash NIDAR firmware onto the ARIES board."
            if saw_other_data
            else f"Firmware validation failed on {target_port}: no NIDAR heartbeat received "
            f"within {wait_sec:.1f}s. Ensure NIDAR firmware is flashed onto the ARIES board."
        )
        with self._lock:
            self._reset_link_state(msg)
        return self.get_status()

    def disconnect(self) -> Dict:
        with self._lock:
            self._reset_link_state(error=None)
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

    def set_gyro_bias(self, bx: float, by: float, bz: float) -> Dict:
        """Store gyroscope zero-rate bias offsets in deg/s."""
        with self._lock:
            self._gyro_bias = (round(bx, 4), round(by, 4), round(bz, 4))
        return self.get_calibration()

    def set_accel_bias(self, bx: float, by: float, bz: float) -> Dict:
        """Store accelerometer bias offsets in m/s^2."""
        with self._lock:
            self._accel_bias = (round(bx, 4), round(by, 4), round(bz, 4))
        return self.get_calibration()

    def set_mag_offset(self, ox: float, oy: float, oz: float) -> Dict:
        """Store magnetometer hard-iron offsets in uT."""
        with self._lock:
            self._mag_offset = (round(ox, 4), round(oy, 4), round(oz, 4))
        return self.get_calibration()

    def reset_calibration(self) -> Dict:
        """Clear all IMU calibration offsets and level tare."""
        with self._lock:
            self._tare_inv = None
            self._gyro_bias = (0.0, 0.0, 0.0)
            self._accel_bias = (0.0, 0.0, 0.0)
            self._mag_offset = (0.0, 0.0, 0.0)
        return self.get_calibration()

    def get_calibration(self) -> Dict:
        """Return current calibration offsets and tare state."""
        with self._lock:
            return {
                "zeroed": self._tare_inv is not None,
                "gyro_bias": list(self._gyro_bias),
                "accel_bias": list(self._accel_bias),
                "mag_offset": list(self._mag_offset),
            }

    def _close_serial(self) -> None:
        ser = self._serial
        self._serial = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _run(self) -> None:
        if serial is None:
            with self._lock:
                self._connected = False
                self._active_port = None
                self._last_error = "pyserial is not installed; cannot validate ARIES board over USB"
            return

        while not self._stop_event.is_set():
            with self._lock:
                enabled = self._link_enabled
                ser = self._serial
                last_hb = self._last_heartbeat_ts

            if not enabled or ser is None:
                time.sleep(0.2)
                continue

            try:
                raw = ser.readline()
                now = time.time()
                if not raw:
                    with self._lock:
                        hb_age = now - self._last_heartbeat_ts if self._last_heartbeat_ts else 0.0
                        still_enabled = self._link_enabled and self._serial is ser
                    if still_enabled and hb_age > self.HEARTBEAT_TIMEOUT_SEC:
                        self._close_serial()
                        with self._lock:
                            self._reset_link_state(
                                f"Heartbeat lost from ARIES board (no HB for {hb_age:.1f}s)"
                            )
                    continue

                line = raw.decode(errors="ignore").strip()
                if line:
                    self._process_line(line)

            except Exception as exc:
                with self._lock:
                    was_enabled = self._link_enabled
                    if was_enabled:
                        self._reset_link_state(f"USB link disconnected: {exc}")
                self._close_serial()
                time.sleep(0.25)

    def _process_line(self, line: str) -> bool:
        """Parse incoming serial line. Returns True when a valid HB heartbeat packet is handled."""
        now = time.time()

        fw_match = self._FW_RE.search(line)
        if fw_match:
            board_id, fw_ver = fw_match.groups()
            with self._lock:
                self._board_id = board_id
                self._firmware_version = fw_ver

        hb_match = self._HB_RE.search(line)
        if hb_match:
            seq_s, _uptime_s, board_id, fw_ver, flags = hb_match.groups()
            with self._lock:
                self._heartbeat_seq = int(seq_s)
                self._heartbeat_count += 1
                self._last_heartbeat_ts = now
                self._board_id = board_id
                self._firmware_version = fw_ver
                self._sensor_flags = flags
                self._firmware_valid = True
                self._heartbeat_ok = True
            return True

        imu_match = self._IMU_RE.search(line)
        if imu_match:
            ax, ay, az, gx, gy, gz, mx, my, mz = (float(v) for v in imu_match.groups())
            self._update_9dof(ax, ay, az, gx, gy, gz, mx, my, mz, now)
            return False

        acc_match = self._ACC_RE.search(line)
        if acc_match:
            ax, ay, az = (float(v) for v in acc_match.groups())
            self._update_accel_only(ax, ay, az, now)
        return False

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
        with self._lock:
            abx, aby, abz = self._accel_bias
        ax -= abx
        ay -= aby
        az -= abz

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
        with self._lock:
            abx, aby, abz = self._accel_bias
            gbx, gby, gbz = self._gyro_bias
            mox, moy, moz = self._mag_offset

        ax -= abx
        ay -= aby
        az -= abz
        mx -= mox
        my -= moy
        mz -= moz

        # Gyro rates from Adafruit_L3GD20_U are in rad/s -> convert to deg/s
        gx_dps = math.degrees(gx) - gbx
        gy_dps = math.degrees(gy) - gby
        gz_dps = math.degrees(gz) - gbz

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
                "mag_x": round(self._mag[0], 3),
                "mag_y": round(self._mag[1], 3),
                "mag_z": round(self._mag[2], 3),
                "timestamp": round(self._last_packet_ts or time.time(), 3),
                "source": "serial",
                "format": self._stream_format,
                "zeroed": self._tare_inv is not None,
            }

    def get_status(self) -> Dict:
        with self._lock:
            now = time.time()
            age = round(now - self._last_packet_ts, 2) if self._last_packet_ts else None
            hb_age = round(now - self._last_heartbeat_ts, 2) if self._last_heartbeat_ts else None
            return {
                "connected": self._connected,
                "link_enabled": self._link_enabled,
                "firmware_valid": self._firmware_valid,
                "heartbeat_ok": self._heartbeat_ok,
                "board_id": self._board_id,
                "firmware_version": self._firmware_version,
                "sensor_flags": self._sensor_flags,
                "heartbeat_seq": self._heartbeat_seq,
                "heartbeat_count": self._heartbeat_count,
                "last_heartbeat_age": hb_age,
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
