#include <Wire.h>
TwoWire Wire(0);

#include <Adafruit_Sensor.h>
#include <Adafruit_LSM303_U.h>
#include <Adafruit_L3GD20_U.h>

Adafruit_LSM303_Accel_Unified accel = Adafruit_LSM303_Accel_Unified(54321);
Adafruit_LSM303_Mag_Unified   mag   = Adafruit_LSM303_Mag_Unified(12345);
Adafruit_L3GD20_Unified       gyro  = Adafruit_L3GD20_Unified(20);

#define NIDAR_BOARD_ID   "ARIES_V3"
#define NIDAR_FW_VERSION "1.2.0"
#define HEARTBEAT_MS     1000UL

bool hasAccel = false;
bool hasMag   = false;
bool hasGyro  = false;

unsigned long lastHeartbeatMs = 0;
unsigned long heartbeatSeq    = 0;
String cmdBuffer = "";

void emitHeartbeat() {
  heartbeatSeq++;
  Serial.print("HB:");
  Serial.print(heartbeatSeq);
  Serial.print(",");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(NIDAR_BOARD_ID);
  Serial.print(",");
  Serial.print(NIDAR_FW_VERSION);
  Serial.print(",");
  Serial.print(hasAccel ? "1" : "0");
  Serial.print(hasMag ? "1" : "0");
  Serial.println(hasGyro ? "1" : "0");
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      cmdBuffer.trim();
      if (cmdBuffer == "PING" || cmdBuffer == "NIDAR_PING") {
        Serial.print("NIDAR_FW:");
        Serial.print(NIDAR_BOARD_ID);
        Serial.print(",");
        Serial.println(NIDAR_FW_VERSION);
        emitHeartbeat();
      }
      cmdBuffer = "";
    } else if (cmdBuffer.length() < 64) {
      cmdBuffer += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("STEP 1: Serial OK");

  Wire.begin();
  Wire.setClock(100000);
  Serial.println("STEP 2: Wire.begin() OK");

  hasAccel = accel.begin();
  Serial.println(hasAccel ? "STEP 3: Accel (0x19) OK" : "STEP 3: Accel (0x19) FAIL");

  hasMag = mag.begin();
  Serial.println(hasMag ? "STEP 4: Mag (0x1E) OK" : "STEP 4: Mag (0x1E) FAIL");

  hasGyro = gyro.begin();
  Serial.println(hasGyro ? "STEP 5: Gyro L3GD20 OK" : "STEP 5: Gyro L3GD20 FAIL");

  Serial.print("NIDAR_FW:");
  Serial.print(NIDAR_BOARD_ID);
  Serial.print(",");
  Serial.println(NIDAR_FW_VERSION);
  emitHeartbeat();
  lastHeartbeatMs = millis();
}

void loop() {
  handleSerialCommands();

  unsigned long now = millis();
  if (now - lastHeartbeatMs >= HEARTBEAT_MS) {
    lastHeartbeatMs = now;
    emitHeartbeat();
  }
  sensors_event_t a, g, m;
  float ax = 0, ay = 0, az = 9.81;
  float gx = 0, gy = 0, gz = 0;
  float mx = 0, my = 0, mz = 0;

  if (hasAccel) {
    accel.getEvent(&a);
    ax = a.acceleration.x;
    ay = a.acceleration.y;
    az = a.acceleration.z;
  }
  if (hasGyro) {
    gyro.getEvent(&g);
    gx = g.gyro.x;
    gy = g.gyro.y;
    gz = g.gyro.z;
  }
  if (hasMag) {
    mag.getEvent(&m);
    mx = m.magnetic.x;
    my = m.magnetic.y;
    mz = m.magnetic.z;
  }

  // Stream 9-DOF packet at ~50 Hz for NIDAR backend sensor fusion
  Serial.print("IMU:");
  Serial.print(ax, 3); Serial.print(",");
  Serial.print(ay, 3); Serial.print(",");
  Serial.print(az, 3); Serial.print(",");
  Serial.print(gx, 4); Serial.print(",");
  Serial.print(gy, 4); Serial.print(",");
  Serial.print(gz, 4); Serial.print(",");
  Serial.print(mx, 2); Serial.print(",");
  Serial.print(my, 2); Serial.print(",");
  Serial.println(mz, 2);

  delay(20);
}
