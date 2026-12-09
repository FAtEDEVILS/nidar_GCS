#include <Wire.h>
TwoWire Wire(0);

#include <Adafruit_Sensor.h>
#include <Adafruit_LSM303_U.h>
#include <Adafruit_L3GD20_U.h>

Adafruit_LSM303_Accel_Unified accel = Adafruit_LSM303_Accel_Unified(54321);
Adafruit_LSM303_Mag_Unified   mag   = Adafruit_LSM303_Mag_Unified(12345);
Adafruit_L3GD20_Unified       gyro  = Adafruit_L3GD20_Unified(20);

bool hasAccel = false;
bool hasMag   = false;
bool hasGyro  = false;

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
}

void loop() {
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
