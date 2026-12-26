#include <ESP32.h>
#include <SimpleFOC.h>
#include "MPU6050_6Axis_MotionApps612.h"
#include <EEPROM.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;
#define Serial SerialBT   // Serial >>> SerialBT

MPU6050 mpu;
Quaternion q;           // [w, x, y, z]         quaternion container
VectorInt16 gy;         // [x, y, z]            gyro sensor measurements
VectorFloat gravity;    // [x, y, z]            gravity vector

MagneticSensorI2C steering_sensor = MagneticSensorI2C(AS5600_I2C);
Encoder drive_enc = Encoder(16, 17, 1024);

BLDCMotor steering_motor = BLDCMotor(7);
BLDCDriver3PWM steering_driver = BLDCDriver3PWM(26,14,27,4);
BLDCMotor drive_motor = BLDCMotor(7);
BLDCDriver3PWM drive_driver = BLDCDriver3PWM(32,13,25,4);

void doA() {drive_enc.handleA();}
void doB() {drive_enc.handleB();}

void setup() {

  pinMode(BUZZER, OUTPUT);

  Serial.begin(115200);
  SerialBT.begin("ESP32-Bike");

  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, offsets);

  if (offsets.ID == 37) calibrated = true;
  else calibrated = false;

  Wire.begin();  
  Wire.setClock(400000);

  _delay(500);

  mpu.initialize();
  Serial.println(F("Testing device connections..."));
  Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));
  Serial.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  if (devStatus == 0) {
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
    mpu.CalibrateGyro(6);
    Serial.println(F("Enabling DMP..."));
    mpu.setDMPEnabled(true);
    packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
    Serial.print(F("DMP Initialization failed (code "));
    Serial.print(devStatus); Serial.println(F(")"));
    beep(60);
    beep(1000);
    while(1);
  }

  steering_sensor.init();
  steering_motor.linkSensor(&steering_sensor);

  drive_enc.quadrature = Quadrature::ON;
  drive_enc.init();
  drive_enc.enableInterrupts(doA, doB);
  drive_motor.linkSensor(&drive_enc);

  steering_driver.voltage_power_supply = 15;  
  drive_driver.voltage_power_supply = 15;
  steering_driver.init();
  drive_driver.init();

  steering_motor.linkDriver(&steering_driver);
  drive_motor.linkDriver(&drive_driver);
  
  steering_motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  drive_motor.foc_modulation = FOCModulationType::SpaceVectorPWM;

  steering_motor.voltage_sensor_align = 3;
  drive_motor.voltage_sensor_align = 3;
  steering_motor.sensor_offset = -0.1;

  drive_motor.controller = MotionControlType::velocity;
  steering_motor.controller = MotionControlType::angle;

  steering_motor.PID_velocity.P = 0.6;
  steering_motor.PID_velocity.I = 12.0;
  steering_motor.PID_velocity.D = 0.002;

  drive_motor.PID_velocity.P = 0.5;
  drive_motor.PID_velocity.I = 0.0;
  drive_motor.PID_velocity.D = 0;

  steering_motor.P_angle.P = 20;
  
  steering_motor.voltage_limit = 5;  
  drive_motor.voltage_limit = 12;                 
  
  steering_motor.LPF_velocity.Tf = 0.01;
  drive_motor.LPF_velocity.Tf = 0.01;

  steering_motor.velocity_limit = 20;
  drive_motor.velocity_limit = 50;
  
  steering_motor.PID_velocity.output_ramp = 1000;
  drive_motor.PID_velocity.output_ramp = 1000;

  steering_motor.useMonitoring(Serial);
  drive_motor.useMonitoring(Serial);

  steering_motor.init();
  drive_motor.init();

  steering_motor.sensor_direction = Direction::CW;
  steering_motor.zero_electric_angle = 6.05;
  steering_motor.initFOC();
  
  drive_motor.initFOC();

  _delay(500);

  EEPROM.get(0, offsets);
  if (offsets.ID == 37) 
    calibrated = true;
  else 
    calibrated = false;
  _delay(2000);
  beep(100);

}

void loop() {

  steering_motor.loopFOC();
  drive_motor.loopFOC();

  currentT = millis();

  if (currentT - previousT_1 >= loop_time) {

    Tuning();

    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) { 
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        mpu.dmpGetGyro(&gy, fifoBuffer);
    }
    gyro = gy.x / 16.4;
    gyrofilt = alpha * gyro + (1 - alpha) * gyrofilt;
    gyro_z = gy.z / 16.4;
    gyro_z_filt = gama * gyro_z + (1 - gama) * gyro_z_filt;

    float raw_angle = ypr[2] * 180 / M_PI;
    current_yaw = ypr[0] * 180.0 / M_PI;

    balancing_angle = raw_angle;

    if (drive_mode_now) 
      corrected_balancing_angle = balancing_angle - offsets.drive_angle;
    else
      corrected_balancing_angle = balancing_angle - offsets.bal_angle;
    
    if (abs(corrected_balancing_angle) > turn_off_angle) vertical = false;
    if (abs(corrected_balancing_angle) < 0.8) vertical = true;

    if (!drive_mode && !drive_mode_now && !calibrating && calibrated && !manual_control && vertical) { // in place
      
      float controll_output = balancing_controller(corrected_balancing_angle, gyrofilt, robot_speed, robot_position);
      robot_speed = drive_enc.getVelocity();
      robot_position += robot_speed / 10;
      robot_position = constrain(robot_position, -pos_limit, pos_limit);
      steering = steer_pos;
      bike_speed = controll_output;
      
    } else if ((drive_mode || drive_mode_now) && !calibrating && calibrated && !manual_control && vertical) { // drive

      if (!is_zero_set) {
        yaw_offset = current_yaw;
        is_zero_set = true;
      }

      updateFigure8();

      if (!figure8_enabled) {

        if (target_yaw_destination != 0) {  // -1 or 1

          if (!was_turning_remote) {
            remote_initial_speed = manual_speed;
            was_turning_remote = true;
          }
          if (current_turn_step < MAX_TURN_STEP) {
            current_turn_step += STEP_RAMP;
            manual_speed = remote_initial_speed; 
          } else {
            current_turn_step = MAX_TURN_STEP;
            manual_speed = remote_initial_speed * TURN_SPEED_FACTOR; 
          }
          if (target_yaw_destination > 0) {
            yaw_offset += current_turn_step;
          } else if (target_yaw_destination < 0) {
            yaw_offset -= current_turn_step;
          }
        } else {  // 0
          if (current_turn_step > 0.0) {
            current_turn_step -= STEP_RAMP;
            if (current_turn_step < 0.0) current_turn_step = 0.0;
          }
          if (was_turning_remote) {
            manual_speed = remote_initial_speed;
            if (current_turn_step == 0.0) {
              was_turning_remote = false;
            }
          }
        }
      }

      if (yaw_offset > 180.0)  yaw_offset -= 360.0;
      if (yaw_offset < -180.0) yaw_offset += 360.0;

      float raw_error_rad = (current_yaw - yaw_offset) * DEG_TO_RAD;
      float normalized_error_rad = atan2(sin(raw_error_rad), cos(raw_error_rad));
      yaw_error = normalized_error_rad * RAD_TO_DEG;

      target_angle_offset = yaw_error * stGain;
      turn_rate = fabs(gyro_z); 

      if (drive_mode_now) {
        if (motor_start_count < 150) 
          motor_start_count++;
        if (motor_start_count >= 150) {
          bike_speed = manual_speed + (turn_rate * K_turn_Gain);
          bike_speed = constrain(bike_speed, manual_speed, 25);
        }
      } 

      float pitch_compensation = gyro_z * K_pitch_Gain; 
      target_angle_offset = constrain(target_angle_offset, -3, 3); 

      float desired_angle = corrected_balancing_angle + target_angle_offset + pitch_compensation;
      steering = steering_controller(desired_angle) + steering_cor;
      steering = constrain(steering, -1.1, 1.1);

    } else if (!manual_control) { 
      bike_speed = 0;
      if (!calibrating) steering = 0;
      motor_start_count = 0;
      robot_position = 0;
      is_zero_set = false;
      figure8_enabled = false;
      manual_speed = 10;
      target_yaw_destination = 0;
    }
    previousT_1 = currentT;
  }

  steering_motor.move(steering);
  drive_motor.move(bike_speed);

  if (currentT - previousT_2 >= 1000) {
    bat_voltage = battVoltage((double)analogRead(VBAT) / bat_divider);
    if (!calibrated && !calibrating) {
      Serial.println("first you need to calibrate the balancing point...");
    }
    previousT_2 = currentT;
  }

}
