// To see Responsive Ness to the complimentry filter
#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

const float alpha = 0.85;
const float GYRO_SENS = 131.0;
const float theta0 = -0.025;
bool inverse_pendulum = false;
float thetaComp = 0;
unsigned long lastTime = 0;

// Plotting reference lines
const float upperLim = 1.7;
const float lowerLim = -1.7;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    while (1);
  }

  Serial.println("MPU6050 connected.");
  lastTime = millis();
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  float thetaAccel;
  if (inverse_pendulum)
    thetaAccel = atan2((float)ay, -1 * (float)ax) - theta0;
  else
    thetaAccel = atan2((float)ay, (float)ax) - theta0;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  float gyroRate = (float)gz / GYRO_SENS * DEG_TO_RAD;
  thetaComp = alpha * (thetaComp + gyroRate * dt) + (1 - alpha) * thetaAccel;

  // Serial Plotter output with labeled values and timestamp
  Serial.print("timestamp:"); Serial.print(now); Serial.print(", ");
  Serial.print("thetaComp:"); Serial.print(thetaComp, 4); Serial.print(", ");
  Serial.print("thetaAccel:"); Serial.print(thetaAccel, 4); Serial.print(", ");
  Serial.print("upperLim:"); Serial.print(upperLim, 4); Serial.print(", ");
  Serial.print("lowerLim:"); Serial.println(lowerLim, 4);

  delayMicroseconds(100);
}
