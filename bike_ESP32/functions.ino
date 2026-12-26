void updateFigure8() {
  if (!figure8_enabled || !vertical) {
    figure8_enabled = false; 
    if (was_figure8_enabled) {
      if (initial_manual_speed > 0) {
        manual_speed = initial_manual_speed;
      }
      current_turn_step = 0.0;
      stage_accumulated_angle = 0.0;
      target_yaw_destination = 0;
      figure8_state = TURN_RIGHT;
      was_figure8_enabled = false;
    }
    return;
  }
  if (!was_figure8_enabled) {
    initial_manual_speed = manual_speed;
    was_figure8_enabled = true;
  }
  
  switch (figure8_state) {
    case TURN_RIGHT:
      target_yaw_destination = 1.0;
      if (current_turn_step < MAX_TURN_STEP) {
        current_turn_step += STEP_RAMP;
        manual_speed = initial_manual_speed;
      } else {
        manual_speed = initial_manual_speed * TURN_SPEED_FACTOR;
      }
      if (stage_accumulated_angle >= 360.0) { 
        stage_accumulated_angle = 0.0;
        figure8_state = TRANSITION_1;
      }
      break;
    case TRANSITION_1:
      target_yaw_destination = 0;
      manual_speed = initial_manual_speed;
      if (current_turn_step > 0.0) {
        current_turn_step -= STEP_RAMP;
      } else {
        current_turn_step = 0.0;
        stage_accumulated_angle = 0.0;
        figure8_state = TURN_LEFT;
      }
      break;
    case TURN_LEFT:
      target_yaw_destination = -1.0; 
      if (current_turn_step < MAX_TURN_STEP) {
        current_turn_step += STEP_RAMP;
        manual_speed = initial_manual_speed;
      } else {
        manual_speed = initial_manual_speed * TURN_SPEED_FACTOR;
      }
      if (stage_accumulated_angle >= 360.0) {
        stage_accumulated_angle = 0.0;
        figure8_state = TRANSITION_2;
      }
      break;
    case TRANSITION_2:
      target_yaw_destination = 0;
      manual_speed = initial_manual_speed;
      if (current_turn_step > 0.0) {
        current_turn_step -= STEP_RAMP;
      } else {
        current_turn_step = 0.0;
        stage_accumulated_angle = 0.0;
        figure8_state = TURN_RIGHT;
      }
      break;
  }

  if (target_yaw_destination > 0) {
    yaw_offset += current_turn_step; 
    stage_accumulated_angle += current_turn_step;
  } else if (target_yaw_destination < 0) {
    yaw_offset -= current_turn_step;
    stage_accumulated_angle += current_turn_step;
  }

}

double battVoltage(double voltage) {
  //if (voltage > 8 && voltage <= 9.55) {   // 3S batt
  if (voltage > 12 && voltage <= 13.3) {    // 4S batt
    digitalWrite(BUZZER, HIGH);
  } else {
    digitalWrite(BUZZER, LOW);
  }
  return voltage;
}

void save() {
    offsets.ID = 37;
    EEPROM.put(0, offsets);
    EEPROM.commit();
    delay(100);
    EEPROM.get(0, offsets);
    if (offsets.ID == 37) { 
      calibrated = true;
      calibrating = false;
    }
    Serial.println("calibrating off");
    calibrating_step = 0;
    beep(100);
}

void beep(int btime) {
  digitalWrite(BUZZER, HIGH);
  delay(btime);
  digitalWrite(BUZZER, LOW);
  delay(80);
}

int sign(int x) {
  if (x > 0) return 1;
  if (x < 0) return -1;
  if (x = 0) return 0;
}

float balancing_controller(float p_angle, float p_vel, float s_vel, float a_vel) {
  float u =  pGain * p_angle + dGain * p_vel + sGain * s_vel + aGain * a_vel;
  return constrain(u, -30, 30);
}

float steering_controller(float p_angle) {
  float u =  psGain * p_angle;
  return u;
}

int Tuning() {
  if (!Serial.available())  return 0;
  char param = Serial.read(); 
  if (!Serial.available()) return 0;
  char cmd = Serial.read(); 
  switch (param) {
    case 't':
      if (cmd == '+')    target_yaw_destination += 1;
      if (cmd == '-')    target_yaw_destination -= 1;
      Serial.print("t: "); Serial.println(target_yaw_destination);
      break;    
    case 'z':
      if (cmd == '+')    { 
        drive_mode_now = true; 
        Serial.println("drive mode on"); 
      }
      if (cmd == '-')    { 
        drive_mode_now = false; 
        Serial.println("drive mode off"); 
      }
      break;    
    case 'r':
      if (cmd == '+')    { 
        figure8_enabled = true; 
        Serial.println("8 on"); 
      }
      if (cmd == '-')    { 
        figure8_enabled = false;
        Serial.println("8 off"); 
      }
      break;        
    case 'c':
      if (cmd == '+' && !calibrating) {
        calibrating = true;
        calibrating_step = 1;
        Serial.println("Calibrating on");
        Serial.println("Drive angle calibration");
      }
      if (cmd == '-' && calibrating)  {
          calibrating_step++;
          if (calibrating_step == 3) {
            offsets.bal_angle = balancing_angle;
            Serial.print("Angle: "); Serial.println(balancing_angle);
            save();
            steering = 0;
          } else if (calibrating_step == 2) {
            offsets.drive_angle = balancing_angle;
            Serial.print("Angle: "); Serial.println(balancing_angle);
            Serial.println("Balancing angle calibration");
            delay(200);
            steering = steer_pos;
          } 
      }
      break;                
   }
   return 1;
}
