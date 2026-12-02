// =============================================================================
// 1. MASTER BOARD CODE (ESP32-S3 | ID: 0x100 | TX: GPIO 48, RX: GPIO 47)
// =============================================================================
#include <Arduino.h>
#include "driver/twai.h"
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

#define LED 21
#define CAN_TX_PIN 48
#define CAN_RX_PIN 47

// MPU6050 I2C Pins
#define SDA 38
#define SCL 39
Adafruit_MPU6050 mpu;
bool mpu_connected = false;
float gyro_z_offset = 0.0;
float gyro_z_rad    = 0.0;

// --- Gyro Deadband: Kills sensor jitter while robot is parked ---
const float GYRO_DEADBAND = 0.0025; // In rad/s (~0.14 deg/s). Anything lower snaps to 0.0000!

// --- Physical Robot Parameters ---
const float WHEEL_RADIUS = 0.065; // 65mm radius in meters
const float WHEEL_BASE   = 0.260; // 260mm track width in meters

// --- Global Telemetry States ---
float base_left_rpm  = 0.0;
float base_right_rpm = 0.0;
float v_left_mps     = 0.0;
float v_right_mps    = 0.0;
float v_robot_linear = 0.0;

// --- Target RPM Command States for Base Board ---
int16_t target_left_rpm_scaled  = 0;
int16_t target_right_rpm_scaled = 0;
unsigned long last_cmd_time = 0;

// Serial transmit interval (50ms = 20 Hz)
unsigned long lastSerialTime = 0;
const int serialInterval = 50; 

// ==================== Frame ID Central ====================
#define MASTER_BOARD_ID 0x100
#define ARM_BOARD_ID    0x200
#define BASE_BOARD_ID   0x300

#define MOTOR_NODE_TX   0x601
#define MOTOR_NODE_RX   0x581

unsigned long lastTransmitTime = 0;
const int transmitInterval = 50;

unsigned long lastBlinkTime = 0;
const int blinkInterval = 500;
bool ledState = LOW;

// =============================================================================
// CONVERSION: RPM to Linear Velocity (m/s)
// =============================================================================
void rpmToLinearVel(float leftRPM, float rightRPM, float &vLeft, float &vRight, float &vLinear) {
  vLeft   = (leftRPM  * 2.0f * M_PI / 60.0f) * WHEEL_RADIUS;
  vRight  = (rightRPM * 2.0f * M_PI / 60.0f) * WHEEL_RADIUS;
  vLinear = (vRight + vLeft) / 2.0f;
}

// =============================================================================
// SERIAL TO ROS: Locked-Width, Clean Aligned Output
// =============================================================================
void sendVelocitiesToROS() {
  // Uses fixed-width %+8.4f so numbers, signs (+/-), and decimals never jump around!
  Serial.printf("$WHEEL, %+8.4f, %+8.4f, %+8.4f, %+8.4f\n", 
                v_left_mps, 
                v_right_mps, 
                v_robot_linear,
                gyro_z_rad);
}

void initCAN() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_config.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("System: Failed to install CAN driver");
    while (1);
  }

  if (twai_start() != ESP_OK) {
    Serial.println("System: Failed to start CAN driver");
    while (1);
  }

  Serial.println("System: Master CAN Running at 500kbps.");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED, OUTPUT);

  Serial.println("\n=======================================================");
  Serial.println("          Master Board - Velocity & IMU Node           ");
  Serial.println("=======================================================");

  initCAN();

  // --- INITIALIZE MPU6050 IMU ---
  Wire.begin(SDA, SCL);
  Wire.setClock(400000); // 400kHz Fast I2C

  if (!mpu.begin()) {
    Serial.println("System: WARNING! MPU6050 not detected. Continuing with encoders only.");
    mpu_connected = false;
  } else {
    mpu_connected = true;
    Serial.println("System: MPU6050 Found!");

    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    // High-Precision 300-Sample Calibration while robot is stationary
    Serial.println("System: Calibrating Gyro Z (Keep robot completely still)...");
    float sum = 0.0;
    const int SAMPLES = 300;
    for (int i = 0; i < SAMPLES; i++) {
      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);
      sum += g.gyro.z;
      delay(4);
    }
    gyro_z_offset = sum / (float)SAMPLES;
    Serial.printf("System: Gyro Z Calibrated! Offset: %+.5f rad/s\n", gyro_z_offset);
  }

  // --- PRINT TABLE HEADER ---
  Serial.println("\n=======================================================");
  Serial.println(" PREFIX |  V_LEFT  |  V_RIGHT | V_LINEAR |  GYRO_Z  |");
  Serial.println("        |  (m/s)   |  (m/s)   |  (m/s)   |  (rad/s) |");
  Serial.println("=======================================================");
}

void loop() {
  // 1. Heartbeat LED
  if (millis() - lastBlinkTime >= blinkInterval) {
    lastBlinkTime = millis();
    ledState = !ledState;
    digitalWrite(LED, ledState);
  }

  // 2. Bus-Off Check & Auto-Recovery
  twai_status_info_t status;
  twai_get_status_info(&status);
  if (status.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
    delay(50);
    twai_start();
  }

  // 3. Receive Packets from Base Board & Convert RPM to m/s
  twai_message_t rx_msg;
  while (twai_receive(&rx_msg, 0) == ESP_OK) {
    if (rx_msg.identifier == BASE_BOARD_ID) {
      int16_t raw_left  = (int16_t)((rx_msg.data[1] << 8) | rx_msg.data[0]);
      int16_t raw_right = (int16_t)((rx_msg.data[3] << 8) | rx_msg.data[2]);

      base_left_rpm  = raw_left / 10.0f;
      base_right_rpm = raw_right / 10.0f;

      rpmToLinearVel(base_left_rpm, base_right_rpm, v_left_mps, v_right_mps, v_robot_linear); 
    }
  }

  // 4. Receive Speed Commands from ROS 2 (USB Serial -> S3)
  if (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();

    if (line.startsWith("$CMD,")) {
      int comma = line.indexOf(',', 5);
      if (comma > 0) {
        float vx  = line.substring(5, comma).toFloat();
        float vth = line.substring(comma + 1).toFloat();

        float v_left  = vx - (vth * WHEEL_BASE / 2.0f);
        float v_right = vx + (vth * WHEEL_BASE / 2.0f);

        float circumference = 2.0f * M_PI * WHEEL_RADIUS;
        float rpm_l = (v_left / circumference) * 60.0f;
        float rpm_r = (v_right / circumference) * 60.0f;

        target_left_rpm_scaled  = (int16_t)(rpm_l * 10.0f);
        target_right_rpm_scaled = (int16_t)(rpm_r * 10.0f);

        last_cmd_time = millis();
      }
    }
  }

  // 500ms Failsafe: Zero targets if no command
  if (millis() - last_cmd_time > 500) {
    target_left_rpm_scaled  = 0;
    target_right_rpm_scaled = 0;
  }
  
  // 5. CAN Command Frame (Sends 6-byte packet to Base Board ID 0x100)
  if (millis() - lastTransmitTime > transmitInterval) {
    if (status.state == TWAI_STATE_RUNNING) {   
      twai_message_t tx_msg = {0};
      tx_msg.identifier = MASTER_BOARD_ID;
      tx_msg.extd = 0;
      tx_msg.rtr = 0;
      tx_msg.data_length_code = 6;
      
      tx_msg.data[0] = 0xAA;
      tx_msg.data[1] = 0x55;

      tx_msg.data[2] = (uint8_t)(target_left_rpm_scaled & 0xFF);
      tx_msg.data[3] = (uint8_t)((target_left_rpm_scaled >> 8) & 0xFF);

      tx_msg.data[4] = (uint8_t)(target_right_rpm_scaled & 0xFF);
      tx_msg.data[5] = (uint8_t)((target_right_rpm_scaled >> 8) & 0xFF);

      twai_transmit(&tx_msg, pdMS_TO_TICKS(2));
    }
    lastTransmitTime = millis();
  }

  // 6. Read Gyro Z with Deadband Filter & Send to ROS 2 (20Hz)
  if (millis() - lastSerialTime >= serialInterval) {
    if (mpu_connected) {
      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);

      // Raw angular rate minus calibration offset
      float raw_z = g.gyro.z - gyro_z_offset;

      // --- DEADBAND FILTER ---
      // If noise is below threshold, snap strictly to 0.0000!
      if (fabs(raw_z) < GYRO_DEADBAND) {
        gyro_z_rad = 0.0f;
      } else {
        gyro_z_rad = raw_z;
      }
    } else {
      gyro_z_rad = 0.0f;
    }

    sendVelocitiesToROS();                                               
    lastSerialTime = millis();
  }
}