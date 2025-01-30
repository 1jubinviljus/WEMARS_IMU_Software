#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050_6axis_MotionApps20.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebSocketsServer.h>


// Wi-Fi credentials
const char* ssid = "LAPTOP-4GNS0NVF 8926";         // Replace with your Wi-Fi SSID
const char* password = "z23-V146!"; // Replace with your Wi-Fi password


// Pin definitions for I2C
const int pinSDA = 13; // Update these pins based on your wiring
const int pinSCL = 12;


// MPU variables
bool dmpReady = false;
uint8_t devStatus;
uint8_t packetSize;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];
int16_t ax, ay, az;
const float ACCEL_SENSITIVITY = 16384.0;
MPU6050 mpu;


// WebSocket server
WebSocketsServer webSocket = WebSocketsServer(81);


// Size of the moving average window for the MPU readings
const int MOVING_AVG_WINDOW = 1; // Change to alter result accuracy

// Variable to keep track of the current index for the circular buffer
int bufferIndex = 0;

// Arrays to store the last N values for each measurement
float accelXValues[MOVING_AVG_WINDOW], accelYValues[MOVING_AVG_WINDOW], accelZValues[MOVING_AVG_WINDOW];
float angleXValues[MOVING_AVG_WINDOW], angleYValues[MOVING_AVG_WINDOW], angleZValues[MOVING_AVG_WINDOW];

// Variables for running sums to calculate the moving averages
long accelXSum = 0, accelYSum = 0, accelZSum = 0;
long angleXSum = 0, angleYSum = 0, angleZSum = 0;

// Smoothed MPU Readings
float movingAvgAccelX = 0, movingAvgAccelY = 0, movingAvgAccelZ = 0;
float movingAvgAngleX = 0, movingAvgAngleY = 0, movingAvgAngleZ = 0;


void setup() {
  // Initialize Serial for debugging
  Serial.begin(115200);
  while (!Serial);

  // Initialize I2C with custom SDA and SCL pins
  Wire.begin(pinSDA, pinSCL);
  Wire.setClock(400000);

  // Initialize MPU6050
  Serial.println(F("Initializing MPU6050..."));
  mpu.initialize();

  // Test connection
  if (mpu.testConnection()) {
    Serial.println(F("MPU6050 connection successful"));
  } else {
    Serial.println(F("MPU6050 connection failed"));
    while (1);
  }

  // Initialize DMP
  Serial.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  // Set offsets
  mpu.setXGyroOffset(220);
  mpu.setYGyroOffset(76);
  mpu.setZGyroOffset(-85);
  //mpu.setZAccelOffset(-15300);

  if (devStatus == 0) {
    mpu.CalibrateGyro(6);
    mpu.PrintActiveOffsets();

    Serial.println(F("Enabling DMP..."));
    mpu.setDMPEnabled(true);
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
    Serial.print(F("DMP Initialization failed (code "));
    Serial.print(devStatus);
    Serial.println(F(")"));
    while (1);
  }

  // Initialize Wi-Fi
  WiFi.begin(ssid, password);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWi-Fi connected");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  // Start WebSocket server
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  Serial.println("WebSocket server started");
}


void loop() {
  if (!dmpReady) return;

  uint16_t fifoCount = mpu.getFIFOCount();
  if (fifoCount == 1024) {
    mpu.resetFIFO();
    return;
  }

  if (fifoCount >= packetSize) {
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    float angleX = ypr[1] * 180 / M_PI;
    float angleY = ypr[2] * 180 / M_PI;
    float angleZ = ypr[0] * 180 / M_PI;

    mpu.getAcceleration(&ax, &ay, &az);
    float accelX = (float)ax / ACCEL_SENSITIVITY * 9.80665;
    float accelY = (float)ay / ACCEL_SENSITIVITY * 9.80665;
    float accelZ = (float)az / ACCEL_SENSITIVITY * 9.80665;

    // Smooth the data to avoid noise fluctuations
    smoothData(accelX, accelY, accelZ, angleX, angleY, angleZ);

    // Format data as a string
    String data = String(angleZ, 2) + "," + String(angleX, 2) + "," + String(angleY, 2) + "," +
                  String(accelX, 2) + "," + String(accelY, 2) + "," + String(accelZ, 2);

    // Send data via WebSocket
    webSocket.broadcastTXT(data);
  }

  // Handle WebSocket connections
  webSocket.loop();
}


void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.printf("WebSocket client #%u connected\n", num);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("WebSocket client #%u disconnected\n", num);
  }
}


// Method to update the moving averages
void smoothData(float accelX, float accelY, float accelZ, float angleX, float angleY, float angleZ) {
  // Update moving averages for accelerometer values
  accelXSum -= accelXValues[bufferIndex];
  accelYSum -= accelYValues[bufferIndex];
  accelZSum -= accelZValues[bufferIndex];
  angleXSum -= angleXValues[bufferIndex];
  angleYSum -= angleYValues[bufferIndex];
  angleZSum -= angleZValues[bufferIndex];

  //Store new values in the circular buffer
  accelXValues[bufferIndex] = accelX;
  accelYValues[bufferIndex] = accelY;
  accelZValues[bufferIndex] = accelZ;
  angleXValues[bufferIndex] = angleX;
  angleYValues[bufferIndex] = angleY;
  angleZValues[bufferIndex] = angleZ;

  // Update the running sums
  accelXSum += accelX;
  accelYSum += accelY;
  accelZSum += accelZ;
  angleXSum += angleX;
  angleYSum += angleY;
  angleZSum += angleZ;

  // Calculate the moving average for each value
  movingAvgAccelX = accelXSum / MOVING_AVG_WINDOW;
  movingAvgAccelY = accelYSum / MOVING_AVG_WINDOW;
  movingAvgAccelZ = accelZSum / MOVING_AVG_WINDOW;
  movingAvgAngleX = angleXSum / MOVING_AVG_WINDOW;
  movingAvgAngleY = angleYSum / MOVING_AVG_WINDOW;
  movingAvgAngleZ = angleZSum / MOVING_AVG_WINDOW;

  // Move to the next index in the circular buffer
  bufferIndex = (bufferIndex + 1) % MOVING_AVG_WINDOW;
}

