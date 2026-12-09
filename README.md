# NIDAR Ground Control Station

A lightweight local Ground Control Station (GCS) web application inspired by ArduPilot Mission Planner. It features a 2D rectangular attitude HUD driven by live IMU sensor readings from a VEGA ARIES v3 board (`L3GD20` + `LSM303DLHC`) over serial (with simulated fallback when unplugged) and a live Mapbox GL JS flight map.

## Features

- **2D Mission Planner-style Attitude HUD**: Smooth 60 FPS rectangular artificial horizon with pitch ladder, roll arc/pointer, sliding compass heading tape, speed/altitude readouts, and `Level` / `Reset Level` orientation tare.
- **Live Hardware IMU Integration**: Auto-detects the ARIES v3 USB-UART (`115200` baud) and runs a complementary filter on incoming `9-DOF` packets (`IMU: ax,ay,az,gx,gy,gz,mx,my,mz`) or `3-axis` accelerometer packets (`Acc: ax, ay, az`).
- **Simulated Fallback Mode**: Automatically provides smooth simulated IMU and GPS telemetry when no hardware sensor is connected.
- **Mapbox GL JS Flight Map**: Live vehicle marker, flight trail, center/clear-trail controls, and switchable vector styles (`Dark`, `Streets`, `Navigation`).
- **REST API**: FastAPI backend with interactive Swagger docs at `/docs`.

## Project Structure

```text
mission-planner/
├── main.py                              # FastAPI server & REST endpoints
├── serial_imu.py                        # Serial reader, complementary filter & 3D level tare
├── requirements.txt                     # Python dependencies
├── static/
│   └── index.html                       # Frontend dashboard (2D HUD + Mapbox map)
└── firmware/
    └── script_FINAL/
        └── script_FINAL.ino             # ARIES v3 50 Hz 9-DOF Arduino sketch (L3GD20 + LSM303DLHC)
```

## Prerequisites

- **Python 3.10+**
- **Mapbox Public Access Token** (free at [mapbox.com](https://account.mapbox.com/access-tokens))
- *(Optional, for live hardware IMU)* **VEGA ARIES v3** board with **L3GD20** and **LSM303DLHC** sensors and the **Arduino IDE** with Adafruit Unified Sensor, LSM303, and L3GD20 libraries.

## Installation & Running Locally

1. **Clone the repository**
   ```bash
   git clone <your-repo-url>
   cd mission-planner
   ```

2. **Create and activate a virtual environment** *(recommended)*

   On Windows (PowerShell):
   ```powershell
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   ```

   On macOS / Linux:
   ```bash
   python3 -m venv .venv
   source .venv/bin/activate
   ```

3. **Install Python dependencies**
   ```bash
   pip install -r requirements.txt
   ```

4. **Configure your Mapbox token**
   Create a `.env` file in the project root (ignored by `.gitignore`) and set `MAPBOX_ACCESS_TOKEN` to your public token (`pk.eyJ1...`) from your Mapbox account:
   ```env
   MAPBOX_ACCESS_TOKEN=pk.eyJ1...
   ```

5. **Start the local server**
   ```bash
   python -m uvicorn main:app --host 127.0.0.1 --port 8000
   ```
   *(Or run `python main.py` directly.)*

6. **Open the dashboard**
   Visit **http://127.0.0.1:8000** in your browser.
   - Swagger API documentation is available at **http://127.0.0.1:8000/docs**.

## Hardware Setup (ARIES v3 + L3GD20 + LSM303DLHC)

1. **Install the ARIES v3 Board in Arduino IDE**:
   - Open **Arduino IDE** -> **File** -> **Preferences**.
   - Paste this URL into **Additional Boards Manager URLs**:
     ```text
     https://gitlab.com/riscv-vega/vega-arduino/-/raw/main/package_vega_index.json
     ```
   - Go to **Tools** -> **Board** -> **Boards Manager...**, search for **VEGA** (or **Aries**), and install **VEGA ARIES Boards**.
   - Select **Tools** -> **Board** -> **VEGA Processor: ARIES Boards** -> **ARIES v3**.
2. **Install USB-UART Driver** *(Windows, if COM port is missing)*:
   - Install the **Silicon Labs CP210x USB to UART Bridge** VCP driver.
3. **Install Required Arduino Libraries** (**Tools** -> **Manage Libraries...**):
   - `Adafruit Unified Sensor` (`Adafruit_Sensor.h`)
   - `Adafruit LSM303DLHC` (`Adafruit_LSM303_U.h`)
   - `Adafruit L3GD20 U` (`Adafruit_L3GD20_U.h`)
4. **Upload the Sketch**:
   - Open `firmware/script_FINAL/script_FINAL.ino` in the Arduino IDE, select your ARIES v3 COM port, and upload (`115200` baud).
   - *Note:* If the NIDAR server is already running, stop it or call `POST /api/serial/disconnect` before uploading so the COM port is not busy.
5. **Connect & Level**:
   - Reconnect the board and start the server. The backend automatically scans for USB-UART (`CP210x`) ports at `115200` baud and switches the header pill from `SIMULATED` to the active port (e.g. `COM18`).
   - Place the sensor flat and click **Level** above the HUD to zero any mounting offset.

## API Endpoints

| Method | Endpoint | Description |
|--------|----------|-------------|
| `GET` | `/` | Serves the NIDAR web dashboard |
| `GET` | `/api/config` | Returns frontend configuration (e.g. `mapbox_access_token` from `.env`) |
| `GET` | `/api/all` | Combined IMU, GPS, and system/serial status |
| `GET` | `/api/imu` | Current IMU orientation, rates, and accelerometer data |
| `POST` | `/api/imu/zero` | Zero current orientation as level (`0°, 0°, 0°`) |
| `POST` | `/api/imu/unzero` | Clear the level tare offset |
| `GET` | `/api/gps` | Simulated GPS coordinates, altitude, speed, and fix info |
| `GET` | `/api/status` | Vehicle status and serial port connection details |
| `GET` | `/api/serial/ports` | List available serial ports |
| `POST` | `/api/serial/connect` | Connect to a specific serial port (`{"port": "COM18", "baudrate": 115200}`) |
| `POST` | `/api/serial/disconnect` | Disconnect the active serial port |
