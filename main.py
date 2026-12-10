from contextlib import asynccontextmanager
import math
import os
from pathlib import Path
import random
import time
from typing import Optional

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from serial_imu import SerialIMUManager


def _load_env_file(env_path: Path) -> None:
    """Load key=value pairs from a local .env file without overriding existing env vars."""
    if not env_path.is_file():
        return
    for raw_line in env_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[len("export "):].strip()
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
            value = value[1:-1]
        if key:
            os.environ.setdefault(key, value)


_load_env_file(Path(__file__).resolve().parent / ".env")

imu_manager = SerialIMUManager(baudrate=115200)


@asynccontextmanager
async def lifespan(app: FastAPI):
    imu_manager.start()
    try:
        yield
    finally:
        imu_manager.stop()


app = FastAPI(title="NIDAR API", version="1.1.0", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

_start_time = time.time()

_GPS_PATH = [
    (12.9716, 77.5946),
    (12.9726, 77.5970),
    (12.9748, 77.5980),
    (12.9760, 77.5960),
    (12.9752, 77.5938),
    (12.9736, 77.5928),
    (12.9716, 77.5946),
]


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _get_gps_position():
    elapsed = time.time() - _start_time
    total_points = len(_GPS_PATH)
    segment_duration = 5.0
    total_duration = segment_duration * (total_points - 1)
    t_global = (elapsed % total_duration) / total_duration
    t_scaled = t_global * (total_points - 1)
    seg = min(int(t_scaled), total_points - 2)
    t_local = t_scaled - seg
    lat = _lerp(_GPS_PATH[seg][0], _GPS_PATH[seg + 1][0], t_local)
    lon = _lerp(_GPS_PATH[seg][1], _GPS_PATH[seg + 1][1], t_local)
    lat += random.uniform(-0.00001, 0.00001)
    lon += random.uniform(-0.00001, 0.00001)
    return lat, lon


def _get_simulated_imu():
    t = time.time() - _start_time
    roll = 15.0 * math.sin(t * 0.4)
    pitch = 10.0 * math.sin(t * 0.3 + 1.0)
    yaw = (t * 20.0) % 360.0
    roll_rate = 15.0 * 0.4 * math.cos(t * 0.4)
    pitch_rate = 10.0 * 0.3 * math.cos(t * 0.3 + 1.0)
    yaw_rate = 20.0
    accel_x = math.sin(math.radians(pitch)) * 9.81 + random.gauss(0, 0.05)
    accel_y = -math.sin(math.radians(roll)) * 9.81 + random.gauss(0, 0.05)
    accel_z = math.cos(math.radians(roll)) * math.cos(math.radians(pitch)) * 9.81 + random.gauss(0, 0.05)
    mag_x = 38.0 * math.cos(math.radians(yaw)) + random.gauss(0, 0.25)
    mag_y = -38.0 * math.sin(math.radians(yaw)) + random.gauss(0, 0.25)
    mag_z = -18.0 + random.gauss(0, 0.25)
    return {
        "roll": round(roll, 3),
        "pitch": round(pitch, 3),
        "yaw": round(yaw, 3),
        "roll_rate": round(roll_rate, 3),
        "pitch_rate": round(pitch_rate, 3),
        "yaw_rate": round(yaw_rate, 3),
        "accel_x": round(accel_x, 4),
        "accel_y": round(accel_y, 4),
        "accel_z": round(accel_z, 4),
        "mag_x": round(mag_x, 3),
        "mag_y": round(mag_y, 3),
        "mag_z": round(mag_z, 3),
        "timestamp": round(time.time(), 3),
        "source": "simulated",
        "format": "sim",
        "zeroed": False,
    }


def _get_active_imu():
    if imu_manager.has_live_data():
        return imu_manager.get_imu_data()
    return _get_simulated_imu()



class SerialConnectRequest(BaseModel):
    port: Optional[str] = None
    baudrate: int = 115200


class CalibrationVectorRequest(BaseModel):
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0



@app.get("/api/imu", tags=["IMU"])
def get_imu():
    """Returns live IMU readings from serial if connected, otherwise simulated."""
    return _get_active_imu()


@app.post("/api/imu/zero", tags=["IMU"])
def zero_imu():
    """Set the current IMU orientation as level (0, 0, 0)."""
    return imu_manager.zero_level()


@app.post("/api/imu/unzero", tags=["IMU"])
def unzero_imu():
    """Clear the level tare offset."""
    return imu_manager.clear_zero()


@app.get("/api/calibration", tags=["Calibration"])
def get_calibration():
    """Return current IMU calibration offsets and level tare state."""
    return imu_manager.get_calibration()


@app.post("/api/calibration/gyro", tags=["Calibration"])
def set_gyro_calibration(req: CalibrationVectorRequest):
    """Set gyroscope bias offsets in deg/s."""
    return imu_manager.set_gyro_bias(req.x, req.y, req.z)


@app.post("/api/calibration/accel", tags=["Calibration"])
def set_accel_calibration(req: CalibrationVectorRequest):
    """Set accelerometer bias offsets in m/s^2."""
    return imu_manager.set_accel_bias(req.x, req.y, req.z)


@app.post("/api/calibration/mag", tags=["Calibration"])
def set_mag_calibration(req: CalibrationVectorRequest):
    """Set magnetometer hard-iron offsets in uT."""
    return imu_manager.set_mag_offset(req.x, req.y, req.z)


@app.post("/api/calibration/reset", tags=["Calibration"])
def reset_calibration():
    """Reset all IMU calibration offsets and level tare."""
    return imu_manager.reset_calibration()


@app.get("/api/serial/status", tags=["Serial"])
def get_serial_status():
    """Return current serial / telemetry radio link status."""
    return imu_manager.get_status()


@app.get("/api/serial/ports", tags=["Serial"])
def list_serial_ports():
    """List available serial COM ports."""
    return {"ports": imu_manager.list_ports(), "status": imu_manager.get_status()}


@app.post("/api/serial/connect", tags=["Serial"])
def connect_serial(req: SerialConnectRequest):
    """Connect to the ARIES board over USB and validate NIDAR firmware + heartbeat."""
    status = imu_manager.connect(port=req.port, baudrate=req.baudrate)
    if not status.get("connected") or not status.get("firmware_valid") or not status.get("heartbeat_ok"):
        return JSONResponse(
            status_code=400,
            content={
                "detail": status.get("error") or "ARIES firmware heartbeat validation failed.",
                "status": status,
            },
        )
    return status


@app.post("/api/serial/disconnect", tags=["Serial"])
def disconnect_serial():
    """Disconnect from serial IMU port."""
    return imu_manager.disconnect()


@app.get("/api/gps", tags=["GPS"])
def get_gps(imu_data: Optional[dict] = None):
    """Returns simulated GPS position."""
    lat, lon = _get_gps_position()
    t = time.time() - _start_time
    altitude = 50.0 + 10.0 * math.sin(t * 0.1)
    speed = 5.0 + 2.0 * math.sin(t * 0.2)
    hdop = round(random.uniform(0.8, 1.5), 2)
    sats = random.randint(8, 14)
    imu = imu_data or _get_active_imu()
    return {
        "latitude": round(lat, 7),
        "longitude": round(lon, 7),
        "altitude": round(altitude, 2),
        "speed": round(speed, 2),
        "heading": round(imu["yaw"] % 360, 2),
        "hdop": hdop,
        "satellites": sats,
        "fix_type": "3D",
        "timestamp": round(time.time(), 3),
    }


@app.get("/api/status", tags=["System"])
def get_status():
    """Returns overall vehicle and serial sensor status."""
    t = time.time() - _start_time
    battery_v = 11.1 + random.uniform(-0.1, 0.1)
    return {
        "armed": True,
        "mode": "AUTO",
        "battery_voltage": round(battery_v, 2),
        "battery_percent": max(0, min(100, int(85 - t * 0.05))),
        "uptime_seconds": round(t, 1),
        "rssi": random.randint(-75, -55),
        "serial": imu_manager.get_status(),
    }


@app.get("/api/config", tags=["System"])
def get_config():
    """Returns public frontend configuration loaded from environment variables."""
    return {
        "mapbox_access_token": os.getenv("MAPBOX_ACCESS_TOKEN", ""),
    }


@app.get("/api/all", tags=["System"])
def get_all():
    """Returns IMU + GPS + status in one call."""
    imu = _get_active_imu()
    return {
        "imu": imu,
        "gps": get_gps(imu_data=imu),
        "status": get_status(),
    }


app.mount("/static", StaticFiles(directory="static"), name="static")


@app.get("/", include_in_schema=False)
def root():
    return FileResponse("static/index.html")


if __name__ == "__main__":
    import uvicorn
    uvicorn.run("main:app", host="127.0.0.1", port=8000, reload=False)
