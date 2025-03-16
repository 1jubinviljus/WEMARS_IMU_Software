#include <Arduino.h>
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050_6axis_MotionApps20.h>
#include <MPU6050.h>

//IMU SETUP (
const int pinSDA = 13; //FIX THESE, PROBABLY WRONG
const int pinSCL = 12;

bool dmpReady = false;
uint8_t devStatus;
uint8_t packetSize;
uint8_t fifoCount;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];

int16_t ax, ay, az; // Define acceleration variables
#define ACCEL_SENSITIVITY 16384.0 // Sensitivity for ±2g scale

MPU6050 mpu;

//IMU SETUP )


void setup() {

  //CAN SETUP (
  Serial.begin(921600);


  //IMU SETUP(
  
  Wire.begin(pinSDA, pinSCL); // Join I2C bus with custom SDA and SCL pins
  Wire.setClock(400000); // 400kHz I2C clock

  Serial2.begin(9600);  // Set baud rate to 9600
  while (!Serial);

  mpu.setDLPFMode(1); //set dlpf mode to 1  (184 Hz Bandwidth)
  mpu.setRate(19); //Sample rate divider set to 19 for 50Hz sample rate (1000Hz/1+19 = 50Hz)

  Serial2.println(F("Initializing I2C devices..."));
  mpu.initialize();

  uint8_t sampleRateDivider = mpu.getRate();
  uint8_t dlpfMode = mpu.getDLPFMode();

  //FOR DOUBLE CHECKING SAMPLE RATE AND DLPF MODE
  //float gyroOutputRate = (dlpfMode == 0) ? 8000.0 : 1000.0;
  //float sampleRate = gyroOutputRate / (1 + sampleRateDivider);
  //Serial.print("Sample Rate Divider: ");
  //Serial.println(sampleRateDivider);
  //Serial.print("DLPF Mode: ");
  //Serial.println(dlpfMode);
  //Serial.print("Sample Rate: ");
  //Serial.print(sampleRate);
  //Serial.println(" Hz");

  Serial2.println(F("Testing device connections..."));
  if (mpu.testConnection()) {
      Serial.println(F("MPU6050 connection successful"));
  } else {
      Serial.println(F("MPU6050 connection failed"));
      while (1);
  }

  Serial2.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  // Min sensitivity gyro Offets, can be better calibrated in future
  mpu.setXGyroOffset(220);
  mpu.setYGyroOffset(76);
  mpu.setZGyroOffset(-85);
  //mpu.setZAccelOffset(1788);

  // Perform manual gyro calibration
  mpu.CalibrateGyro(20); //Averages the past n terms to reduce drifting

  if (devStatus == 0) {
      //mpu.CalibrateAccel(6);
      mpu.CalibrateGyro(6);
      mpu.PrintActiveOffsets();

      Serial2.println(F("Enabling DMP..."));
      mpu.setDMPEnabled(true);
      
      Serial2.println(F("DMP ready!"));
      dmpReady = true;

      packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
      Serial2.print(F("DMP Initialization failed (code "));
      Serial2.print(devStatus);
      Serial2.println(F(")"));
  }
  //IMU SETUP )

}




void loop() {


  if (!dmpReady) return;

  // Check for new data
  fifoCount = mpu.getFIFOCount();

  if (fifoCount == 1024) {
      mpu.resetFIFO();
      Serial2.println("FIFO overflow!"); //If this appears, need to read packets faster for no overflow
  } else if (fifoCount >= packetSize) {
      // Read a packet from FIFO
      mpu.getFIFOBytes(fifoBuffer, packetSize);

      mpu.dmpGetQuaternion(&q, fifoBuffer);
      mpu.dmpGetGravity(&gravity, &q);
      mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

      // Calculate angles
      float angleX = ypr[1] * 180 / M_PI; // Yaw
      float angleY = ypr[2] * 180 / M_PI; // Pitch
      float angleZ = ypr[0] * 180 / M_PI; // Roll

      // Calculate Accelerations
      mpu.getAcceleration(&ax, &ay, &az);
      float accelX = ((float)ax / ACCEL_SENSITIVITY) * 9.80665;
      float accelY = ((float)ay / ACCEL_SENSITIVITY) * 9.80665;
      float accelZ = ((float)az / ACCEL_SENSITIVITY) * 9.80665;

      // Print Data 
        Serial.printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", angleX, angleY, angleZ, accelX, accelY, accelZ);

    }
  }