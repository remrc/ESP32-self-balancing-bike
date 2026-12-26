#define BUZZER                  2
#define VBAT                    39 
#define EEPROM_SIZE             64

uint8_t   devStatus;        // return status after each device operation (0 = success, !0 = error)
uint16_t  packetSize;       // expected DMP packet size (default is 42 bytes)
uint8_t   fifoBuffer[64];   // FIFO storage buffer
float     ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

long currentT, previousT_1, previousT_2, previousT_3, previousT_4; 
int  bat_divider = 198;
double bat_voltage;

float   gyro, gyro_z, gyrofilt, gyro_z_filt, turn_rate;
float   balancing_angle, corrected_balancing_angle;
float   steer_pos = 0.70; 
float   turn_off_angle = 30.0;
int     motor_start_count;
float   bike_speed = 0, steering = 0;
float   steering_cor = 0.00;
int     manual_speed = 10;
float   robot_speed = 0, robot_position = 0;
float   manual_turn = 0;

struct OffsetsObj {
  int ID;
  float bal_angle;
  float drive_angle;
};
OffsetsObj offsets;

bool vertical = false;  
bool calibrating = false;
bool calibrated = false;
int  calibrating_step = 0; 

bool manual_control;
bool drive_mode = false;  
bool drive_mode_now = false; 
bool is_zero_set = false; 

float pGain = 3.57;  
float dGain = 0.39; 
float sGain = 2.60;  
float aGain = 0.03; 
int pos_limit = 2;

float psGain = 0.18; 
float stGain = 0.14; 
float K_turn_Gain = 0.08; 
float K_pitch_Gain = 0.00; 
float current_yaw;
float yaw_offset, target_yaw_destination;
float yaw_error;
float target_angle_offset;

float alpha = 0.2; 
float gama = 0.4; 

int loop_time = 8;
float angle_c = 0.00; 

bool figure8_enabled = false; 
bool was_figure8_enabled = false;

enum Figure8State { TURN_RIGHT, TRANSITION_1, TURN_LEFT, TRANSITION_2 };
Figure8State figure8_state = TURN_RIGHT;

float initial_manual_speed = 0.0; 
const float TURN_SPEED_FACTOR = 0.75;
float current_turn_step = 0.0;
const float MAX_TURN_STEP = 0.5;
const float STEP_RAMP = 0.007;
float stage_accumulated_angle = 0.0;

float remote_initial_speed = 0.0;
bool was_turning_remote = false;
