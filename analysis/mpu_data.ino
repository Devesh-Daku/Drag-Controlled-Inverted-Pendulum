// For converting MPU's Raw Data to Useful one
#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    
    Serial.println("Initializing MPU6050...");
    mpu.initialize();

    // Check if connection is successful
    if (!mpu.testConnection()) {
        Serial.println("MPU6050 connection failed!");
        while (1);
    }
    
    Serial.println("MPU6050 successfully connected!");
}

void loop() {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    // Read accelerometer and gyroscope data
    mpu.getAcceleration(&ax, &ay, &az);
    mpu.getRotation(&gx, &gy, &gz);

    // Print Accelerometer Data
    Serial.print("Accel (X,Y,Z): ");
    Serial.print(ax); Serial.print(", ");
    Serial.print(ay); Serial.print(", ");
    Serial.println(az);

    // Print Gyroscope Data
    Serial.print("Gyro (X,Y,Z): ");
    Serial.print(gx); Serial.print(", ");
    Serial.print(gy); Serial.print(", ");
    Serial.println(gz);

    Serial.println("-------------------------------");
    delay(500); // 0.5-second delay
}
