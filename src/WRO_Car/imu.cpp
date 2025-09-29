/*
Code Descreption: 
part of WRO_car code for arduino, Specifically for IMU and space detection

Code_Purpose:
get the data from the IMU through I2C communication (A4, A5)
*/

/*
📦 1. 3-Axis Accelerometer → Measures Acceleration (in g or m/s²)
X-axis: Side-to-side acceleration (left/right)
Y-axis: Forward-backward acceleration
Z-axis: Up-down acceleration (gravity affects this too)

📦 2. 3-Axis Gyroscope → Measures Angular Velocity (in °/s or rad/s)
X-axis (Roll): Rotation around the side-to-side axis (like tilting your head sideways)
Y-axis (Pitch): Rotation around the front-back axis (like nodding "yes")
Z-axis (Yaw): Rotation around the vertical axis (like shaking your head "no")
*/

#include "imu.h"

void IMU_setup(Adafruit_MPU6050 &imu, float *gyro_bias_z_dps, unsigned long *last_ms = 0)
{
  Wire.begin();

  // Init IMU
  if (!imu.begin()) {
    Serial.println("MPU6050 not found!");
    while (1) { delay(10); }
  }

  // Basic, safe defaults
  imu.setAccelerometerRange(MPU6050_RANGE_2_G);
  imu.setGyroRange(MPU6050_RANGE_250_DEG);
  imu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // ---- Simple gyro Z bias calibration (keep the board still) ----
  Serial.println("Calibrating... don't move the sensor (about 1s)");
  sensors_event_t a, g, temp;
  const int N = 500;               // ~1 second if delay(5)
  double sum = 0.0;
  for (int i = 0; i < N; i++) {
    imu.getEvent(&a, &g, &temp);
    sum += (g.gyro.z * 57.2958);   // rad/s -> deg/s
    delay(5);
  }
  
  *gyro_bias_z_dps = sum / N;
  Serial.print("Bias Z (deg/s): ");
  Serial.println(*gyro_bias_z_dps, 4);
  // ---------------------------------------------------------------

  *last_ms = millis();
}
