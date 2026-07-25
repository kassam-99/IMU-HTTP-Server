/*
 * MPU-Viewer.ino
 *
 * Streams MPU6050 readings over USB serial for Sensor_imu_server.py.
 * Every ~700 ms one reading block is printed. The order and line prefixes
 * matter: the Python parser and the web dashboard match on them exactly.
 *
 *   Acceleration X: <x>, Y: <y>, Z: <z>     (m/s^2)
 *   Rotation X: <x>, Y: <y>, Z: <z>         (rad/s)
 *   Rotation X: <x>, Y: <y>, Z: <z>         (deg/s)
 *   Estimated Roll: <roll> °
 *   Estimated Pitch: <pitch> °
 *   Temperature: <t>                        (deg C)
 *   ---
 *
 * Serial commands (newline-terminated):
 *   "imu:on"  - resume streaming
 *   "imu:off" - pause streaming
 *
 * Calibration offsets are measured on first boot (keep the sensor flat and
 * still, Z-axis up) and stored in EEPROM so later boots reuse them.
 */

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <EEPROM.h>

Adafruit_MPU6050 mpu;

// Calibration offsets
float accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
bool isCalibrated = false;

// Streaming state (toggled by "imu:on" / "imu:off" serial commands)
bool streamEnabled = true;

// Complementary filter variables
float roll = 0, pitch = 0;
const float alpha = 0.98; // Complementary filter weight (0.98 for gyro, 0.02 for accel)

// Moving average filter variables
const int WINDOW_SIZE = 5;
float accelXBuffer[WINDOW_SIZE], accelYBuffer[WINDOW_SIZE], accelZBuffer[WINDOW_SIZE];
float gyroXBuffer[WINDOW_SIZE], gyroYBuffer[WINDOW_SIZE], gyroZBuffer[WINDOW_SIZE];
int bufferIndex = 0;

// EEPROM addresses for storing calibration data
#define EEPROM_CALIB_FLAG 0
#define EEPROM_ACCEL_X 4
#define EEPROM_ACCEL_Y 8
#define EEPROM_ACCEL_Z 12
#define EEPROM_GYRO_X 16
#define EEPROM_GYRO_Y 20
#define EEPROM_GYRO_Z 24

void loadCalibration() {
  // Check if calibration data exists in EEPROM
  if (EEPROM.read(EEPROM_CALIB_FLAG) == 1) {
    EEPROM.get(EEPROM_ACCEL_X, accelOffsetX);
    EEPROM.get(EEPROM_ACCEL_Y, accelOffsetY);
    EEPROM.get(EEPROM_ACCEL_Z, accelOffsetZ);
    EEPROM.get(EEPROM_GYRO_X, gyroOffsetX);
    EEPROM.get(EEPROM_GYRO_Y, gyroOffsetY);
    EEPROM.get(EEPROM_GYRO_Z, gyroOffsetZ);
    isCalibrated = true;
    Serial.println("Loaded calibration from EEPROM");
  }
}

void saveCalibration() {
  EEPROM.write(EEPROM_CALIB_FLAG, 1);
  EEPROM.put(EEPROM_ACCEL_X, accelOffsetX);
  EEPROM.put(EEPROM_ACCEL_Y, accelOffsetY);
  EEPROM.put(EEPROM_ACCEL_Z, accelOffsetZ);
  EEPROM.put(EEPROM_GYRO_X, gyroOffsetX);
  EEPROM.put(EEPROM_GYRO_Y, gyroOffsetY);
  EEPROM.put(EEPROM_GYRO_Z, gyroOffsetZ);
  Serial.println("Saved calibration to EEPROM");
}

void calibrateIMU() {
  const int numSamples = 1000;
  float accelXSum = 0, accelYSum = 0, accelZSum = 0;
  float gyroXSum = 0, gyroYSum = 0, gyroZSum = 0;

  Serial.println("Calibrating IMU... Keep sensor stationary.");
  for (int i = 0; i < numSamples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    accelXSum += a.acceleration.x;
    accelYSum += a.acceleration.y;
    accelZSum += a.acceleration.z - 9.8; // Adjust for gravity (Z up)
    gyroXSum += g.gyro.x;
    gyroYSum += g.gyro.y;
    gyroZSum += g.gyro.z;
    delay(2);
  }

  accelOffsetX = accelXSum / numSamples;
  accelOffsetY = accelYSum / numSamples;
  accelOffsetZ = accelZSum / numSamples;
  gyroOffsetX = gyroXSum / numSamples;
  gyroOffsetY = gyroYSum / numSamples;
  gyroOffsetZ = gyroZSum / numSamples;

  saveCalibration();
  isCalibrated = true;

  Serial.println("Calibration complete!");
  Serial.print("Accel Offsets (X, Y, Z): ");
  Serial.print(accelOffsetX, 2); Serial.print(", ");
  Serial.print(accelOffsetY, 2); Serial.print(", ");
  Serial.print(accelOffsetZ, 2); Serial.println(" m/s^2");
  Serial.print("Gyro Offsets (X, Y, Z): ");
  Serial.print(gyroOffsetX, 2); Serial.print(", ");
  Serial.print(gyroOffsetY, 2); Serial.print(", ");
  Serial.print(gyroOffsetZ, 2); Serial.println(" rad/s");
}

float movingAverage(float* buffer, float newValue) {
  buffer[bufferIndex % WINDOW_SIZE] = newValue;
  float sum = 0;
  for (int i = 0; i < WINDOW_SIZE; i++) {
    sum += buffer[i];
  }
  return sum / WINDOW_SIZE;
}

bool checkCalibrationNeeded() {
  // Check if sensor is stationary by comparing variance over a few samples
  const int checkSamples = 50;
  float accelXSum = 0, accelYSum = 0, accelZSum = 0;
  float accelXSumSq = 0, accelYSumSq = 0, accelZSumSq = 0;

  for (int i = 0; i < checkSamples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    accelXSum += a.acceleration.x;
    accelYSum += a.acceleration.y;
    accelZSum += a.acceleration.z;
    accelXSumSq += a.acceleration.x * a.acceleration.x;
    accelYSumSq += a.acceleration.y * a.acceleration.y;
    accelZSumSq += a.acceleration.z * a.acceleration.z;
    delay(2);
  }

  float meanX = accelXSum / checkSamples;
  float meanY = accelYSum / checkSamples;
  float meanZ = accelZSum / checkSamples;

  float varianceX = (accelXSumSq / checkSamples) - pow(meanX, 2);
  float varianceY = (accelYSumSq / checkSamples) - pow(meanY, 2);
  float varianceZ = (accelZSumSq / checkSamples) - pow(meanZ, 2);

  // If variance is low, sensor is likely stationary
  const float varianceThreshold = 0.01;
  bool stationary = (varianceX < varianceThreshold &&
                     varianceY < varianceThreshold &&
                     varianceZ < varianceThreshold);

  // calibrateIMU() assumes the board is flat and Z-up (it subtracts +9.8 from
  // accelZ only). Auto-recalibrating at any other orientation would store a
  // wrong gravity reference and bias every later reading, so only allow it
  // when the measured gravity vector actually matches that assumption.
  const float GRAVITY = 9.8;
  const float orientTol = 0.5; // m/s^2
  bool flatZUp = (fabs(meanX) < orientTol &&
                  fabs(meanY) < orientTol &&
                  fabs(meanZ - GRAVITY) < orientTol);

  return (stationary && flatZUp);
}

// Handle commands sent by the server ("imu:on" / "imu:off")
void handleSerialCommands() {
  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "imu:on") {
      streamEnabled = true;
      Serial.println("IMU streaming enabled");
    } else if (cmd == "imu:off") {
      streamEnabled = false;
      Serial.println("IMU streaming disabled");
    } else if (cmd.length() > 0) {
      Serial.print("Unknown command: ");
      Serial.println(cmd);
    }
  }
}

void setup(void) {
  Serial.begin(115200);
  Serial.setTimeout(100); // Don't block long while reading commands
  while (!Serial) delay(10);

  Serial.println("Adafruit MPU6050 Advanced Demo!");

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }
  Serial.println("MPU6050 Found!");

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // Initialize moving average buffers
  for (int i = 0; i < WINDOW_SIZE; i++) {
    accelXBuffer[i] = accelYBuffer[i] = accelZBuffer[i] = 0;
    gyroXBuffer[i] = gyroYBuffer[i] = gyroZBuffer[i] = 0;
  }

  // Load calibration from EEPROM
  loadCalibration();

  // Perform calibration if not loaded or invalid
  if (!isCalibrated) {
    calibrateIMU();
  }

  Serial.println("Setup complete!");
}

void loop() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();

  handleSerialCommands();
  if (!streamEnabled) {
    lastUpdate = now; // Keep dt small when streaming resumes
    delay(100);
    return;
  }

  float dt = (lastUpdate > 0) ? (now - lastUpdate) / 1000.0 : 0;
  lastUpdate = now;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  if (isnan(a.acceleration.x) || isnan(a.acceleration.y) || isnan(a.acceleration.z) ||
      isnan(g.gyro.x) || isnan(g.gyro.y) || isnan(g.gyro.z) ||
      isnan(temp.temperature)) {
    Serial.println("Error: Invalid sensor data");
    delay(100);
    return;
  }

  // Apply calibration offsets
  float accelX = a.acceleration.x - accelOffsetX;
  float accelY = a.acceleration.y - accelOffsetY;
  float accelZ = a.acceleration.z - accelOffsetZ;
  float gyroX = g.gyro.x - gyroOffsetX;
  float gyroY = g.gyro.y - gyroOffsetY;
  float gyroZ = g.gyro.z - gyroOffsetZ;

  // Apply moving average filter
  accelX = movingAverage(accelXBuffer, accelX);
  accelY = movingAverage(accelYBuffer, accelY);
  accelZ = movingAverage(accelZBuffer, accelZ);
  gyroX = movingAverage(gyroXBuffer, gyroX);
  gyroY = movingAverage(gyroYBuffer, gyroY);
  gyroZ = movingAverage(gyroZBuffer, gyroZ);
  bufferIndex = (bufferIndex + 1) % WINDOW_SIZE; // Modulo here so it can never overflow

  // Complementary filter for orientation
  float accelRoll = atan2(accelY, accelZ) * 180 / PI;
  // atan2 avoids a 0/0 division when the sensor is in free fall
  float accelPitch = atan2(-accelX, sqrt(accelY * accelY + accelZ * accelZ)) * 180 / PI;
  roll = alpha * (roll + gyroX * dt * 180 / PI) + (1 - alpha) * accelRoll;
  pitch = alpha * (pitch + gyroY * dt * 180 / PI) + (1 - alpha) * accelPitch;

  // Check if recalibration is needed (every 5 minutes)
  static unsigned long lastCalibrationCheck = 0;
  if (now - lastCalibrationCheck > 300000) {
    if (checkCalibrationNeeded()) {
      Serial.println("Sensor appears stationary. Recalibrating...");
      calibrateIMU();
    }
    lastCalibrationCheck = now;
  }

  // Print accelerometer data in the format expected by Python
  Serial.print("Acceleration X: ");
  Serial.print(accelX, 2);
  Serial.print(", Y: ");
  Serial.print(accelY, 2);
  Serial.print(", Z: ");
  Serial.print(accelZ, 2);
  Serial.println();

  // Print gyroscope data rad/s
  Serial.print("Rotation X: ");
  Serial.print(gyroX, 2);
  Serial.print(", Y: ");
  Serial.print(gyroY, 2);
  Serial.print(", Z: ");
  Serial.print(gyroZ, 2);
  Serial.println();

  // Print gyroscope data °/s
  Serial.print("Rotation X: ");
  Serial.print(gyroX * 180 / PI, 2);
  Serial.print(", Y: ");
  Serial.print(gyroY * 180 / PI, 2);
  Serial.print(", Z: ");
  Serial.print(gyroZ * 180 / PI, 2);
  Serial.println();

  Serial.print("Estimated Roll: ");
  Serial.print(roll, 2);
  Serial.println(" °");

  Serial.print("Estimated Pitch: ");
  Serial.print(pitch, 2);
  Serial.println(" °");

  // Print temperature
  Serial.print("Temperature: ");
  Serial.print(temp.temperature, 2);
  Serial.println();

  Serial.println("---");

  delay(700); // Update every 700ms
}
