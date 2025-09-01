// Live Tuneable Controller design
#include <Wire.h>
#include <MPU6050.h>
const float upperlim = 0.2;
const float lowerlim = -0.4;

bool inverse_pendulum = true;
const int IN1 = 10;
const int IN2 = 11;
MPU6050 mpu;
const float thetha0 = -0.0250;
const float alpha = 0.85;
const float GYRO_SENS = 131.0;
const int N = 100;

float thetaComp = 0;
float thetaHistory[N];
int historyIndex = 0;
int samplesCollected = 0;

// PID variables
float setpoint = 0.0;
float Kp = 1200.0;
float Ki = 50.0;
float Kd = 930.00;
float errorSum = 0;
float lastError = 0;

unsigned long lastTime = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    while (1);
  }

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  Serial.println("MPU6050 connected.");
  lastTime = millis();

  for (int i = 0; i < N; i++) thetaHistory[i] = 0;
}

void turnMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(IN1, speed);
    analogWrite(IN2, 0);
  } else {
    analogWrite(IN1, 0);
    analogWrite(IN2, -speed);
  }
}

float computeMovingAverage() {
  float sum = 0;
  int count = min(samplesCollected, N);
  for (int i = 0; i < count; i++) sum += thetaHistory[i];
  return sum / count;
}

void handleSerialInput() {
  if (Serial.available()) {
    char command = Serial.read();
    switch (command) {
      case 'a':
        Kd += 25;
        Serial.print("Kd increased to: "); Serial.println(Kd);
        break;
      case 'd':
        Kd -= 25;
        if (Kd < 0) Kd = 0;
        Serial.print("Kd decreased to: "); Serial.println(Kd);
        break;
      case 'w':
        Kp += 100;
        Serial.print("Kp increased to: "); Serial.println(Kp);
        break;
      case 's':
        Kp -= 100;
        if (Kp < 0) Kp = 0;
        Serial.print("Kp decreased to: "); Serial.println(Kp);
        break;
      case 'e':
        Ki += 10;
        Serial.print("Ki increased to: "); Serial.println(Ki);
        break;
      case 'q':
        Ki -= 10;
        if (Ki < 0) Ki = 0;
        Serial.print("Ki decreased to: "); Serial.println(Ki);
        break;
    }
  }
}

void loop() {
  handleSerialInput();

  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  float thetaAccel ;
  if(inverse_pendulum) thetaAccel= atan2((float)ay, -1*(float)ax) - thetha0;
  else thetaAccel = atan2((float)ay, (float)ax) - thetha0;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  float gyroRate = (float)gz / GYRO_SENS * DEG_TO_RAD;

  thetaComp = alpha * (thetaComp + gyroRate * dt) + (1 - alpha) * thetaAccel;

  thetaHistory[historyIndex] = thetaComp;
  historyIndex = (historyIndex + 1) % N;
  if (samplesCollected < N) samplesCollected++;

  float thetaAvg = computeMovingAverage();

  // === PID Controller ===
  float error = setpoint - thetaAvg;
  errorSum += error * dt;
  float dError = (error - lastError) / dt;
  float output = Kp * error + Ki * errorSum + Kd * dError;
  if(!inverse_pendulum) output = - output;
  lastError = error;

  // === Motor Control ===
  turnMotor((int)output);

  // === Debug Serial Output ===
 Serial.print("Kp:"); Serial.print(Kp / 1000.0); Serial.print(", ");
Serial.print("Kd:"); Serial.print(Kd / 1000.0); Serial.print(", ");
Serial.print("Ki:"); Serial.print(Ki / 100.0); Serial.print(", ");
Serial.print("theta:"); Serial.print(thetaAvg, 4); Serial.print(", ");
Serial.print("error:"); Serial.print(error * 10); Serial.print(", ");
Serial.print("output:"); Serial.println(output / 100.0, 2);
Serial.print("lower:"); Serial.print(lowerlim); Serial.print(", ");
Serial.print("upper:"); Serial.print(upperlim); Serial.print(", ");

  // Serial.print("error:"); Serial.print(error * 10); Serial.print(", ");
  // Serial.print("output:"); Serial.println(output / 100, 2);


  delayMicroseconds(10);
}
