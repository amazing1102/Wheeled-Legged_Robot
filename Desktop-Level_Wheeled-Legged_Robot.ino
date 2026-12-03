#include <SimpleFOC.h>
#include <MPU6050_tockn.h>
#include <myServo.h>
#include "myBluetooth.h"
#include "OLED_Display.h"
#include "OLED_Images.h"
#include "PS2X_lib.h"
#include "Voice_Module.h"
#include "WebConfig.h"
#include "KalmanFilter.h"

WebConfig webConfig;
RobotConfig robotConfig;

// VOFA+ FireWater 50Hz 串口曲线开关（1=曲线，0=调试日志）
#define ENABLE_VOFA_PLOT 1
#define VOFA_SEND_INTERVAL_MS 20

// 运行时可调参数（由 WebConfig 从 NVS 加载）
int SERVO_L_INIT_ANGLE = 90;
int SERVO_R_INIT_ANGLE = 90;
float ANGLE_ZEROPOINT_LOW;
float ANGLE_ZEROPOINT_HIGH;
int DEADZONE_THRESHOLD;
#define CENTER_VALUE 127
float SPEED_RATIO_LOW;
float SPEED_RATIO_HIGH;
float RC_1T0_SMOOTH_FACTOR_LOW;
float RC_1T0_SMOOTH_FACTOR_HIGH;
float RC_0T1_SMOOTH_FACTOR_LOW;
float RC_0T1_SMOOTH_FACTOR_HIGH;
float RC_HIGH_1T0_SMOOTH_FACTOR;
float RC_HIGH_0T1_SMOOTH_FACTOR;
float JOY_Y_SCALE;
float JOY_X_SCALE;
int PEEK_ANGLE_DELTA_L;
int PEEK_ANGLE_DELTA_R;
int SPIN_SPEED_RETIO;
// 硬件引脚定义
#define PIN_SDA_I2CONE 6
#define PIN_SCL_I2CONE 5
#define PIN_SDA_I2CTWO 47
#define PIN_SCL_I2CTWO 21
#define PIN_BATTERY 8

#define PIN_MOTOR_POLE_PAIRS 7
#define PIN_MOTORL_U 16
#define PIN_MOTORL_V 15
#define PIN_MOTORL_W 7
#define PIN_MOTORR_U 14
#define PIN_MOTORR_V 13
#define PIN_MOTORR_W 12

#define SERVO_L_PIN 4
#define SERVO_R_PIN 11

#define PIN_SPEECH_RX 18
#define PIN_SPEECH_TX 17

#define PS2_DAT 10
#define PS2_CMD 9
#define PS2_SEL 46
#define PS2_CLK 3

// 外设与控制器实例
BLDCMotor motorL = BLDCMotor(PIN_MOTOR_POLE_PAIRS);
BLDCDriver3PWM driverL = BLDCDriver3PWM(PIN_MOTORL_U, PIN_MOTORL_V, PIN_MOTORL_W);
BLDCMotor motorR = BLDCMotor(PIN_MOTOR_POLE_PAIRS);
BLDCDriver3PWM driverR = BLDCDriver3PWM(PIN_MOTORR_U, PIN_MOTORR_V, PIN_MOTORR_W);

TwoWire I2Cone = TwoWire(0);
TwoWire I2Ctwo = TwoWire(1);

MagneticSensorI2C sensorL = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensorR = MagneticSensorI2C(AS5600_I2C);
MPU6050 mpu6050(I2Ctwo);
PitchKalmanFilter pitchKF;
bool useKalmanPitch = true;
float comp_angle_y = 0.0f;

// 实际 PID 增益在 HeightMode_Params() 中按腿高模式加载
PIDController pid_angle(0.2, 0, 0, 100000, 8);
PIDController pid_gyro(0.01, 0, 0, 100000, 8);
PIDController pid_distance(0.2, 0, 0, 100000, 8);
PIDController pid_speed(0.2, 0, 0, 100000, 8);
PIDController pid_yaw_angle(0.1, 0, 0, 100000, 8);
PIDController pid_yaw_gyro(0.01, 0, 0, 100000, 8);
PIDController pid_lqr_u(1, 0, 0, 100000, 8);

LowPassFilter lpf_battery(0.1);
OLED_Display oled(PIN_SDA_I2CONE, PIN_SCL_I2CONE);
HardwareSerial SerialTwo(1);
VoiceModule voiceModule(SerialTwo, PIN_SPEECH_RX, PIN_SPEECH_TX, 115200);
PS2X remote;
Commander command = Commander(Serial);
MyServo servoL(SERVO_L_PIN, SERVO_L_INIT_ANGLE, 0, 180);
MyServo servoR(SERVO_R_PIN, SERVO_R_INIT_ANGLE, 0, 180);

int remoteErrorFlag = 0;
unsigned long RemoteRunTime_prev = 0;
unsigned long webTime_prev = 0;

typedef struct {
  float angle_zeropoint;
  float pid_p[7];  // [angle, gyro, distance, speed, yaw_angle, yaw_gyro, lqr_u]
  float pid_i[7];
  float pid_d[7];
} HeightModeParams;

HeightModeParams height_mode_params[2];  // 0: 低腿, 1: 高腿
char voice_command = 0;

// Pseudo-LQR 状态
float LQR_angle = 0;
float LQR_gyro = 0;
float LQR_speed = 0;
float LQR_distance = 0;
float angle_control = 0;
float gyro_control = 0;
float speed_control = 0;
float distance_control = 0;
float LQR_u = 0;
float angle_zeropoint = ANGLE_ZEROPOINT_LOW;
float angle_zero_trim = 0;
float distance_zeropoint = 0;

// 偏航融合状态（GyroZ + 双轮 AS5600 差分角）
float YAW_gyro = 0;
float YAW_gyro_bias = 0;
float YAW_angle = 0;
float YAW_angle_last = 0;
float YAW_angle_total = 0;
float YAW_angle_zero_point = 0;
float YAW_output = 0;
float wheel_diff_ref = 0;
bool yawSteerWasActive = false;
const float WHEEL_YAW_DEG_PER_RAD = 25.0f;

float robot_speed_curr = 0;
float robot_speed_prev = 0;
bool angleMonitorMode = false;
bool robotFallen = false;
unsigned long fallDetectMs = 0;
unsigned long uprightDetectMs = 0;
unsigned long lastCtrlMicros = 0;

// 非阻塞双腿平滑插值状态
int current_Angle_servoL = SERVO_L_INIT_ANGLE;
int current_Angle_servoR = SERVO_R_INIT_ANGLE;
float servoL_cmd = SERVO_L_INIT_ANGLE;
float servoR_cmd = SERVO_R_INIT_ANGLE;
float servoL_target = SERVO_L_INIT_ANGLE;
float servoR_target = SERVO_R_INIT_ANGLE;
float angle_zeropoint_target = ANGLE_ZEROPOINT_LOW;

float target_speed;
unsigned long lastTime_speed = 0;
unsigned long motion_start_time = 0;
uint8_t motion_flag = 0;
uint8_t battery_status_flag = 0;  // 1=满电, 2=半电, 3=低电
int lastBatteryAdc = 0;

// Core 0 -> Core 1 无线/语音平滑运动邮箱
static WirelessCmd pendingWifiCmd = {};
static volatile bool hasPendingWifiCmd = false;
static bool wifiMotionActive = false;
static float wifiTargetY = 0.0f;
static float wifiTargetX = 0.0f;
static unsigned long wifiCmdEndMs = 0;

// 动态眼睛与语音互动状态
static bool robotSleeping = false;
static int8_t activePeekDir = 0;  // -1=左探头, 0=居中, +1=右探头
static int8_t voicePeekDir = 0;
static unsigned long voicePeekEndMs = 0;
static bool danceActive = false;
static uint8_t danceMode = 0;     // 1=夸奖撒娇, 2=跳支舞
static unsigned long danceStartMs = 0;
static float lastSteerRateDegS = 0.0f;
static unsigned long spinHoldStartMs = 0;
static unsigned long lastDizzyAlertMs = 0;
static unsigned long lastHalfBatVoiceMs = 0;
static unsigned long lastLowBatVoiceMs = 0;
static bool bootGreeted = false;
static float pitchGyroStillAvg = 0.0f;
static unsigned long pitchGyroStillMs = 0;

typedef struct {
  int rotation_factor = 0;
  uint8_t height_mode = 0;
  uint8_t speed_mode = 0;
  float speed_factor = 1;
  uint8_t speed_mode_prev = 0;
  float saved_speed_factor = 1;
  int roll = 0;
  float joy_y_curr = 0;
  float joy_y_prev = 0;
  float joy_y_smooth = 0;
  float joy_x_curr = 0;
  float joy_x_prev = 0;
  float joy_x_smooth = 0;
} ZHXRob;

ZHXRob ZHXrob;
float getCurrentAngle() {
  return LQR_angle;
}

void setAngleMonitorMode(bool enabled) {
  angleMonitorMode = enabled;
  Serial.print("Angle Monitor Mode: ");
  Serial.println(enabled ? "ON" : "OFF");
}

TelemetrySnapshot getTelemetrySnapshot() {
  TelemetrySnapshot s = {};
  s.angle = LQR_angle;
  s.zero = angle_zeropoint;
  s.trim = angle_zero_trim;
  s.gyro = LQR_gyro;
  s.speed = LQR_speed;
  s.dist = LQR_distance;
  s.u = LQR_u;
  s.yaw = YAW_angle_total;
  s.yawSp = YAW_angle_zero_point;
  s.yawOut = YAW_output;
  s.angL = motorL.shaft_angle;
  s.angR = motorR.shaft_angle;
  s.kfAngle = pitchKF.getAngle();
  s.compAngle = comp_angle_y;
  s.kfBias = pitchKF.getBias();
  s.kfRScale = pitchKF.getAdaptiveScale();
  s.kfOn = useKalmanPitch ? 1 : 0;
  s.heightMode = ZHXrob.height_mode;
  s.fallen = robotFallen ? 1 : 0;
  s.batFlag = battery_status_flag;
  s.batAdc = lastBatteryAdc;
  s.ps2Ok = (remoteErrorFlag == 0) ? 1 : 0;
  return s;
}

void onWirelessCmd(WirelessCmd cmd) {
  pendingWifiCmd = cmd;
  hasPendingWifiCmd = true;
}

static uint8_t readAS5600Reg8(TwoWire &wire, uint8_t reg, uint8_t &err) {
  wire.beginTransmission(0x36);
  wire.write(reg);
  err = wire.endTransmission(false);
  if (err != 0) return 0;
  wire.requestFrom((uint8_t)0x36, (uint8_t)1);
  return wire.available() ? wire.read() : 0;
}

static uint16_t readAS5600Reg12(TwoWire &wire, uint8_t reg, uint8_t &err) {
  wire.beginTransmission(0x36);
  wire.write(reg);
  err = wire.endTransmission(false);
  if (err != 0) return 0;
  wire.requestFrom((uint8_t)0x36, (uint8_t)2);
  uint8_t msb = wire.available() ? wire.read() : 0;
  uint8_t lsb = wire.available() ? wire.read() : 0;
  return ((uint16_t)(msb & 0x0F) << 8) | lsb;
}

static void printAS5600Diag(const char *label, TwoWire &wire) {
  uint8_t e1 = 0, e2 = 0, e3 = 0, e4 = 0;
  uint8_t status = readAS5600Reg8(wire, 0x0B, e1);
  uint8_t agc = readAS5600Reg8(wire, 0x1A, e2);
  uint16_t mag = readAS5600Reg12(wire, 0x1B, e3);
  uint16_t raw = readAS5600Reg12(wire, 0x0C, e4);
  Serial.printf("[%s] i2cErr=%d MD=%d ML=%d MH=%d AGC=%d MAG=%d RAW=%d\n",
                label, e1 | e2 | e3 | e4,
                (status >> 5) & 1, (status >> 4) & 1, (status >> 3) & 1,
                agc, mag, raw);
}

void setup() {
  Serial.begin(115200);
  
  webConfig.begin();
  webConfig.setAngleCallback(getCurrentAngle);
  webConfig.setMonitorModeCallback(setAngleMonitorMode);
  webConfig.setTelemetryCallback(getTelemetrySnapshot);
  webConfig.setWirelessCmdCallback(onWirelessCmd);
  webConfig.startWebTask();
  robotConfig = webConfig.getConfig();
  
  SERVO_L_INIT_ANGLE = robotConfig.servo_l_init_angle;
  current_Angle_servoL = SERVO_L_INIT_ANGLE;
  SERVO_R_INIT_ANGLE = robotConfig.servo_r_init_angle;
  current_Angle_servoR = SERVO_R_INIT_ANGLE;
  ANGLE_ZEROPOINT_LOW = robotConfig.angle_zeropoint_low;
  ANGLE_ZEROPOINT_HIGH = robotConfig.angle_zeropoint_high;
  DEADZONE_THRESHOLD = robotConfig.deadzone_threshold;
  SPEED_RATIO_LOW = robotConfig.speed_ratio_low;
  SPEED_RATIO_HIGH = robotConfig.speed_ratio_high;
  RC_1T0_SMOOTH_FACTOR_LOW = robotConfig.rc_1t0_smooth_low;
  RC_1T0_SMOOTH_FACTOR_HIGH = robotConfig.rc_1t0_smooth_high;
  RC_0T1_SMOOTH_FACTOR_LOW = robotConfig.rc_0t1_smooth_low;
  RC_0T1_SMOOTH_FACTOR_HIGH = robotConfig.rc_0t1_smooth_high;
  RC_HIGH_1T0_SMOOTH_FACTOR = robotConfig.rc_high_1t0_smooth;
  RC_HIGH_0T1_SMOOTH_FACTOR = robotConfig.rc_high_0t1_smooth;
  JOY_Y_SCALE = robotConfig.joy_y_scale;
  JOY_X_SCALE = robotConfig.joy_x_scale;
  PEEK_ANGLE_DELTA_L = robotConfig.peek_angle_delta_l;
  PEEK_ANGLE_DELTA_R = robotConfig.peek_angle_delta_r;
  SPIN_SPEED_RETIO = robotConfig.spin_speed_ratio;
  
  Serial.println("WiFi名称: ZHX_Robot");
  Serial.println("密码: 12345678");
  Serial.println("IP地址: 192.168.4.1");

  voiceModule.begin();
  delay(300);

  I2Cone.begin(PIN_SDA_I2CONE, PIN_SCL_I2CONE, 400000UL);
  I2Ctwo.begin(PIN_SDA_I2CTWO, PIN_SCL_I2CTWO, 400000UL);

  servoL.init();
  servoR.init();
  servoL_cmd = servoL_target = SERVO_L_INIT_ANGLE;
  servoR_cmd = servoR_target = SERVO_R_INIT_ANGLE;
  servoL.setAngle(SERVO_L_INIT_ANGLE, 0);
  servoR.setAngle(SERVO_R_INIT_ANGLE, 0);
  oled.init(&I2Cone);
  mpu6050.begin();
  // 等待机身真正静止后再校准陀螺仪，杜绝开机轻微晃动导致零偏错算
  for (int waitTry = 0; waitTry < 25; waitTry++) {
    float gMin = 1e6f, gMax = -1e6f;
    for (int k = 0; k < 20; k++) {
      mpu6050.update();
      float gy = mpu6050.getGyroY();
      if (gy < gMin) gMin = gy;
      if (gy > gMax) gMax = gy;
      delay(10);
    }
    if ((gMax - gMin) < 1.5f) break;
    Serial.println("[IMU] Waiting for robot to be still before gyro calibration...");
  }
  bool gyroCalOk = false;
  for (int gTry = 0; gTry < 3; gTry++) {
    mpu6050.calcGyroOffsets(true, 450, 250);
    if (fabsf(mpu6050.getGyroXoffset()) < 6.0f &&
        fabsf(mpu6050.getGyroYoffset()) < 6.0f &&
        fabsf(mpu6050.getGyroZoffset()) < 6.0f) {
      gyroCalOk = true;
      break;
    }
    Serial.println("[IMU] Gyro offset out of range, retrying...");
    delay(350);
  }
  if (!gyroCalOk) {
    Serial.println("[IMU] Still moving at boot, resetting gyro offsets to 0.");
    mpu6050.setGyroOffsets(0.0f, 0.0f, 0.0f);
  }

  sensorL.init(&I2Cone);
  sensorR.init(&I2Ctwo);
  printAS5600Diag("AS5600-L", I2Cone);
  printAS5600Diag("AS5600-R", I2Ctwo);

  motorL.linkSensor(&sensorL);
  motorR.linkSensor(&sensorR);

  // 采用 SVPWM 空间矢量调制（母线利用率+15%，低速力矩更圆润）；6V对齐电压确保平地着地也能可靠克服摩擦完成自检
  motorL.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motorR.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motorL.LPF_velocity.Tf = 0.01f;
  motorR.LPF_velocity.Tf = 0.01f;
  motorL.voltage_sensor_align = 6.0f;
  motorR.voltage_sensor_align = 6.0f;
  driverL.voltage_power_supply = 7.4;
  driverR.voltage_power_supply = 7.4;
  driverL.init();
  driverR.init();

  motorL.linkDriver(&driverL);
  motorR.linkDriver(&driverR);

  motorL.torque_controller = TorqueControlType::voltage;
  motorR.torque_controller = TorqueControlType::voltage;
  motorL.controller = MotionControlType::torque;
  motorR.controller = MotionControlType::torque;

  motorL.PID_velocity.P = 0.2;
  motorL.PID_velocity.I = 5;
  motorL.PID_velocity.D = 0;
  motorR.PID_velocity.P = 0.2;
  motorR.PID_velocity.I = 5;
  motorR.PID_velocity.D = 0;

  motorL.useMonitoring(Serial);
  motorR.useMonitoring(Serial);
  motorL.init();
  for (int fTry = 0; fTry < 3; fTry++) {
    motorL.sensor_direction = Direction::UNKNOWN;
    motorL.zero_electric_angle = NOT_SET;
    if (motorL.initFOC()) break;
    Serial.println("[FOC-L] initFOC failed, retrying...");
    motorL.init();
  }
  motorR.init();
  for (int fTry = 0; fTry < 3; fTry++) {
    motorR.sensor_direction = Direction::UNKNOWN;
    motorR.zero_electric_angle = NOT_SET;
    if (motorR.initFOC()) break;
    Serial.println("[FOC-R] initFOC failed, retrying...");
    motorR.init();
  }

  while (millis() < 1000) {
    while (voiceModule.available() > 0) {
      char incomingChar = voiceModule.readCommand();
    }
  }

  // PS2手柄配置：config_gamepad返回0表示成功，1/2/3均为失败，失败时重试
  remoteErrorFlag = 1;
  for (int retry = 0; retry < 5 && remoteErrorFlag != 0; retry++) {
    remoteErrorFlag = remote.config_gamepad(PS2_CLK, PS2_CMD, PS2_SEL, PS2_DAT);
    if (remoteErrorFlag != 0) {
      Serial.print("PS2 config failed, err=");
      Serial.println(remoteErrorFlag);
      delay(300);
    }
  }
  Serial.print("PS2 config result (0=OK): ");
  Serial.println(remoteErrorFlag);

  delay(500);

  height_mode_params[0].angle_zeropoint = ANGLE_ZEROPOINT_LOW;
  memcpy(height_mode_params[0].pid_p, robotConfig.low_pid_p, sizeof(robotConfig.low_pid_p));
  memcpy(height_mode_params[0].pid_i, robotConfig.low_pid_i, sizeof(robotConfig.low_pid_i));
  memcpy(height_mode_params[0].pid_d, robotConfig.low_pid_d, sizeof(robotConfig.low_pid_d));

  height_mode_params[1].angle_zeropoint = ANGLE_ZEROPOINT_HIGH;
  memcpy(height_mode_params[1].pid_p, robotConfig.high_pid_p, sizeof(robotConfig.high_pid_p));
  memcpy(height_mode_params[1].pid_i, robotConfig.high_pid_i, sizeof(robotConfig.high_pid_i));
  memcpy(height_mode_params[1].pid_d, robotConfig.high_pid_d, sizeof(robotConfig.high_pid_d));

  HeightMode_Params(ZHXrob.height_mode);
  angle_zeropoint = height_mode_params[ZHXrob.height_mode].angle_zeropoint;
  angle_zeropoint_target = angle_zeropoint;

  // 重置MPU6050滤波时间戳与初始倾角（保留已校准的gyro offsets），并对齐卡尔曼滤波器初值
  mpu6050.begin();
  pitchKF.init((float)mpu6050.getAccAngleY(), 0.0f);
  LQR_angle = pitchKF.getAngle();
  comp_angle_y = (float)mpu6050.getAngleY();
  // 对齐开机初始轮部位移与偏航锚点，避免AS5600绝对角度初值不为0引起开机拉偏
  motorL.loopFOC();
  motorR.loopFOC();
  motorL.move(0);
  motorR.move(0);
  distance_zeropoint = (0.5f) * (-motorL.shaft_angle + motorR.shaft_angle);
  wheel_diff_ref = (0.5f) * (motorL.shaft_angle + motorR.shaft_angle);
  YAW_angle_total = 0.0f;
  YAW_angle_zero_point = 0.0f;
  YAW_gyro_bias = 0.0f;
  angle_zero_trim = 0.0f;
  lastCtrlMicros = micros();

  RemoteRunTime_prev = millis();
}

// 统一左右探头舵机目标角（dir<0=左探头 □/0x1A，dir>0=右探头 ○/0x1B）
static void applyPeekTargets(int8_t dir) {
  activePeekDir = dir;
  if (dir < 0) {  // 向左探头
    if (ZHXrob.height_mode == 0) {
      servoL_target = current_Angle_servoL - PEEK_ANGLE_DELTA_L;
      servoR_target = current_Angle_servoR;
    } else {
      servoL_target = current_Angle_servoL;
      servoR_target = current_Angle_servoR - PEEK_ANGLE_DELTA_R;
    }
  } else if (dir > 0) {  // 向右探头
    if (ZHXrob.height_mode == 0) {
      servoL_target = current_Angle_servoL;
      servoR_target = current_Angle_servoR + PEEK_ANGLE_DELTA_R;
    } else {
      servoL_target = current_Angle_servoL + PEEK_ANGLE_DELTA_L;
      servoR_target = current_Angle_servoR;
    }
  } else {
    servoL_target = current_Angle_servoL;
    servoR_target = current_Angle_servoR;
  }
}

static void startSmoothMotion(float y, float x, uint32_t durMs) {
  wifiTargetY = constrain(y, -8.0f, 8.0f);
  wifiTargetX = constrain(x, -1.0f, 1.0f);
  wifiCmdEndMs = millis() + durMs;
  wifiMotionActive = true;
}

static void stopAllAutoMotion() {
  wifiMotionActive = false;
  wifiTargetY = 0.0f;
  wifiTargetX = 0.0f;
  danceActive = false;
  danceMode = 0;
  voicePeekDir = 0;
  voicePeekEndMs = 0;
  motion_flag = 0;
  ZHXrob.joy_y_smooth = 0.0f;
  ZHXrob.joy_x_smooth = 0.0f;
  ZHXrob.joy_y_curr = 0.0f;
  ZHXrob.joy_x_curr = 0.0f;
  ZHXrob.rotation_factor = 0;
  distance_zeropoint = LQR_distance;
}

// 互补滤波模式下的俯仰陀螺仪慢速零偏收敛（卡尔曼模式由状态向量 bias_ 自动最优估计）
static void UpdatePitchGyroBias(float dt) {
  float gy = (float)mpu6050.getGyroY();
  unsigned long nowMs = millis();
  bool wheelStill = (fabsf(LQR_speed) < 0.35f) && (fabsf(ZHXrob.joy_y_curr) < 0.05f);
  if (wheelStill) {
    pitchGyroStillAvg += (gy - pitchGyroStillAvg) * min(1.0f, 6.0f * dt);
    if (fabsf(gy - pitchGyroStillAvg) < 1.8f) {
      if (pitchGyroStillMs == 0) pitchGyroStillMs = nowMs;
      if (nowMs - pitchGyroStillMs >= 300) {
        float ox = mpu6050.getGyroXoffset();
        float oy = mpu6050.getGyroYoffset();
        float oz = mpu6050.getGyroZoffset();
        float newOy = constrain(oy + 0.40f * dt * gy, -30.0f, 30.0f);
        mpu6050.setGyroOffsets(ox, newOy, oz);
      }
    } else {
      pitchGyroStillMs = 0;
    }
  } else {
    pitchGyroStillMs = 0;
    pitchGyroStillAvg = gy;
  }
}

// 统一俯仰姿态更新：同步运行二阶自适应卡尔曼滤波与互补滤波，支持无线无扰切换与双曲线录波对比
static void UpdatePitchAttitude(float dt) {
  mpu6050.update();
  const float accAngle = (float)mpu6050.getAccAngleY();
  const float rawGyroY = (float)mpu6050.getGyroY();
  const float ax = mpu6050.getAccX();
  const float ay = mpu6050.getAccY();
  const float az = mpu6050.getAccZ();
  const float accNormG = sqrtf(ax * ax + ay * ay + az * az);

  pitchKF.update(accAngle, rawGyroY, accNormG, dt);
  comp_angle_y = (float)mpu6050.getAngleY();

  if (useKalmanPitch) {
    LQR_angle = pitchKF.getAngle();
    LQR_gyro = pitchKF.getRate();
  } else {
    LQR_angle = comp_angle_y;
    LQR_gyro = rawGyroY;
    UpdatePitchGyroBias(dt);
  }
}

static void Eyes_Tick() {
  oled.updateEyes(robotFallen, battery_status_flag, lastBatteryAdc, robotSleeping,
                  ZHXrob.joy_y_curr, lastSteerRateDegS, activePeekDir);
  oled.flushStep();
}

// 非阻塞语音舞蹈/夸奖撒娇编舞推进
static void Dance_Update() {
  if (!danceActive) return;
  unsigned long elapsed = millis() - danceStartMs;
  if (danceMode == 1) {  // 夸奖撒娇（1.8s 左右俏皮歪头）
    if (elapsed < 550) {
      applyPeekTargets(-1);
    } else if (elapsed < 1150) {
      applyPeekTargets(1);
    } else if (elapsed < 1650) {
      applyPeekTargets(-1);
    } else {
      applyPeekTargets(0);
      danceActive = false;
      danceMode = 0;
    }
  } else if (danceMode == 2) {  // 跳支舞（3.2s 左右扭摆+探头）
    if (elapsed < 750) {
      applyPeekTargets(-1);
      wifiTargetY = 0.0f; wifiTargetX = -0.55f; wifiMotionActive = true; wifiCmdEndMs = millis() + 200;
    } else if (elapsed < 1550) {
      applyPeekTargets(1);
      wifiTargetY = 0.0f; wifiTargetX = 0.55f; wifiMotionActive = true; wifiCmdEndMs = millis() + 200;
    } else if (elapsed < 2350) {
      applyPeekTargets(-1);
      wifiTargetY = 0.0f; wifiTargetX = -0.55f; wifiMotionActive = true; wifiCmdEndMs = millis() + 200;
    } else if (elapsed < 3100) {
      applyPeekTargets(1);
      wifiTargetY = 0.0f; wifiTargetX = 0.55f; wifiMotionActive = true; wifiCmdEndMs = millis() + 200;
    } else {
      applyPeekTargets(0);
      wifiTargetY = 0.0f; wifiTargetX = 0.0f; wifiCmdEndMs = millis();
      danceActive = false;
      danceMode = 0;
    }
  }
}

// 非阻塞双腿同步平滑插值：升腿/探头 120°/s，高腿下蹲 45°/s（柔缓下蹲，轮胎不离地砸地、无峰值压降重启）
static void Servo_SmoothUpdate() {
  static unsigned long lastServoMs = 0;
  unsigned long now = millis();
  if (now - lastServoMs < 10) return;
  lastServoMs = now;

  bool isCrouching = (ZHXrob.height_mode == 0 && activePeekDir == 0 &&
                      (fabsf(servoL_target - servoL_cmd) > 1.0f || fabsf(servoR_target - servoR_cmd) > 1.0f));
  const float maxStep = isCrouching ? 0.45f : 1.2f;  // 下蹲 45°/s，起身/探头 120°/s
  const float zStep   = isCrouching ? 0.06f : 0.15f;

  float diffL = servoL_target - servoL_cmd;
  if (fabsf(diffL) > 0.1f) {
    servoL_cmd += constrain(diffL, -maxStep, maxStep);
    servoL.setAngle(servoL_cmd, 0);
  }

  float diffR = servoR_target - servoR_cmd;
  if (fabsf(diffR) > 0.1f) {
    servoR_cmd += constrain(diffR, -maxStep, maxStep);
    servoR.setAngle(servoR_cmd, 0);
  }

  // 腿高变化时同步平滑过渡平衡零点
  float zDiff = angle_zeropoint_target - angle_zeropoint;
  if (fabsf(zDiff) > 0.01f) {
    angle_zeropoint += constrain(zDiff, -zStep, zStep);
  }
}

static void ResetBalanceAnchors() {
  distance_zeropoint = (0.5f) * (-motorL.shaft_angle + motorR.shaft_angle);
  wheel_diff_ref = (0.5f) * (motorL.shaft_angle + motorR.shaft_angle);
  YAW_angle_total = 0.0f;
  YAW_angle_zero_point = 0.0f;
  angle_zero_trim = 0.0f;
  yawSteerWasActive = false;
}

// 统一 50Hz 遥测节拍：同时服务板端无线50Hz内存录波(/record)与串口VOFA+曲线
static void Telemetry_Tick() {
  static unsigned long lastSampleMs = 0;
  unsigned long now = millis();
  if (now - lastSampleMs >= VOFA_SEND_INTERVAL_MS) {
    lastSampleMs = now;
    if (webConfig.isRecording()) {
      TelemetrySample s;
      s.t_ms = 0;  // pushTelemetrySample 内部按录制起点计算相对毫秒
      s.angle = LQR_angle;
      s.zero = angle_zeropoint + angle_zero_trim;
      s.gyro = LQR_gyro;
      s.speed = LQR_speed;
      s.u = LQR_u;
      s.yaw = YAW_angle_total;
      s.yawSp = YAW_angle_zero_point;
      s.compAngle = comp_angle_y;
      s.kfBias = pitchKF.getBias();
      webConfig.pushTelemetrySample(s);
    }
#if ENABLE_VOFA_PLOT
    Serial.printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                  LQR_angle,
                  angle_zeropoint + angle_zero_trim,
                  LQR_gyro,
                  LQR_speed,
                  LQR_u,
                  YAW_angle_total,
                  YAW_angle_zero_point);
#endif
  }
}

// 处理来自Core 0的无线HTTP控制指令（在Core 1主循环安全执行）
static void WirelessCmd_Process() {
  if (hasPendingWifiCmd) {
    WirelessCmd cmd = pendingWifiCmd;
    hasPendingWifiCmd = false;
    robotSleeping = false;

    if (cmd.stop) {
      stopAllAutoMotion();
      applyPeekTargets(0);
    }
    if (cmd.resetAnchors) {
      ResetBalanceAnchors();
    }
    if (cmd.kfEnable == 0 || cmd.kfEnable == 1) {
      useKalmanPitch = (cmd.kfEnable == 1);
    }
    if (cmd.height == 0 || cmd.height == 1) {
      if (ZHXrob.height_mode != (uint8_t)cmd.height) {
        HeightMode_Switch();
        if (ZHXrob.height_mode == 1) {
          oled.setTemporaryMood(EYE_HAPPY, 2000);
        }
      }
    }
    if (cmd.hasMotion && !cmd.stop) {
      danceActive = false;
      danceMode = 0;
      startSmoothMotion(cmd.y, cmd.x, cmd.durMs);
    }
  }

  // 每50ms平滑推进无线/语音运动指令，超时自动按缓刹曲线回0
  static unsigned long lastWifiStepMs = 0;
  unsigned long now = millis();
  if (now - lastWifiStepMs < 50) return;
  lastWifiStepMs = now;

  if (wifiMotionActive) {
    bool expired = (long)(now - wifiCmdEndMs) >= 0;
    float tgtY = expired ? 0.0f : wifiTargetY;
    float tgtX = expired ? 0.0f : wifiTargetX;
    float yAlpha = expired ? 0.25f : 0.20f;
    float xAlpha = expired ? 0.35f : 0.25f;

    ZHXrob.joy_y_smooth = ZHXrob.joy_y_smooth * (1.0f - yAlpha) + tgtY * yAlpha;
    ZHXrob.joy_x_smooth = ZHXrob.joy_x_smooth * (1.0f - xAlpha) + tgtX * xAlpha;
    if (expired && fabsf(ZHXrob.joy_y_smooth) < 0.05f && fabsf(ZHXrob.joy_x_smooth) < 0.02f) {
      ZHXrob.joy_y_smooth = 0.0f;
      ZHXrob.joy_x_smooth = 0.0f;
      wifiMotionActive = false;
    }
    ZHXrob.joy_y_curr = ZHXrob.joy_y_smooth;
    ZHXrob.joy_x_curr = ZHXrob.joy_x_smooth;
  }
}

void loop() {
  unsigned long nowUs = micros();
  float dt = (nowUs - lastCtrlMicros) * 1e-6f;
  if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;
  lastCtrlMicros = nowUs;

  if (webConfig.hasUpdate()) {
#if !ENABLE_VOFA_PLOT
    Serial.println("=== PARAM UPDATE RECEIVED!");
#endif
    robotConfig = webConfig.getConfig();
    applyConfigUpdate();
    webConfig.clearUpdateFlag();
  }
  
  if (battery_status_flag == 3 || angleMonitorMode) {  //低电状态||实时角度监控模式，关停输出
    motorL.loopFOC();
    motorR.loopFOC();
    motorL.move(0);
    motorR.move(0);
    LQR_speed = (0.5f) * (-motorL.shaft_velocity + motorR.shaft_velocity);
    UpdatePitchAttitude(dt);
    Voltage_Detection();
    ResetBalanceAnchors();
    stopAllAutoMotion();
    activePeekDir = 0;
    servoL_target = SERVO_L_INIT_ANGLE;
    servoR_target = SERVO_R_INIT_ANGLE;
    Servo_SmoothUpdate();
    LQR_u = 0;
    YAW_output = 0;
    lastSteerRateDegS = 0.0f;
    robotFallen = false;
    // 低电时仍响应语音查电量(0x1F)
    if (voiceModule.available() > 0) {
      char c = 0;
      while (voiceModule.available() > 0) c = voiceModule.readCommand();
      if (c == 0x1F) {
        voiceModule.sendCommand(8, 0x01);  // 消息号8: 低电告警
      }
    }
    Eyes_Tick();
    Telemetry_Tick();
#if !ENABLE_VOFA_PLOT
    static unsigned long lastBlockedPrint = 0;
    if (millis() - lastBlockedPrint >= 1000) {
      lastBlockedPrint = millis();
      Serial.printf("[BLOCK] motors disabled: monitor=%d battery=%d | angle=%.1f angL=%.2f angR=%.2f\n",
                    angleMonitorMode ? 1 : 0, battery_status_flag,
                    LQR_angle, motorL.shaft_angle, motorR.shaft_angle);
    }
#endif
    return;
  }
  
  UpdatePitchAttitude(dt);  // IMU采样 + 二阶自适应卡尔曼俯仰角估计
  Voltage_Detection();  // 电压检测（内部已降频到100ms，绝不阻塞OLED）
  Servo_SmoothUpdate(); // 非阻塞双腿同步平滑插值
  WirelessCmd_Process(); // 无线HTTP与平滑语音运动指令处理
  Dance_Update();        // 非阻塞语音舞蹈/夸奖撒娇动作推进

  // 倾倒自动保护（倾角超48°持续150ms自动卸力并呼救，扶正回±15°持续250ms自动恢复并开心道谢）
  float tiltErr = fabsf(LQR_angle - angle_zeropoint);
  unsigned long nowMs = millis();
  if (!robotFallen) {
    if (tiltErr > 48.0f) {
      if (fallDetectMs == 0) fallDetectMs = nowMs;
      if (nowMs - fallDetectMs > 150) {
        robotFallen = true;
        uprightDetectMs = 0;
        robotSleeping = false;
        stopAllAutoMotion();
        applyPeekTargets(0);
        voiceModule.sendCommand(9, 0x01);  // 消息号9: 哎呀我摔倒了，快扶我起来呀！
      }
    } else {
      fallDetectMs = 0;
    }
  } else {
    motorL.loopFOC();
    motorR.loopFOC();
    motorL.move(0);
    motorR.move(0);
    LQR_speed = (0.5f) * (-motorL.shaft_velocity + motorR.shaft_velocity);
    ResetBalanceAnchors();
    LQR_u = 0;
    YAW_output = 0;
    lastSteerRateDegS = 0.0f;
    if (tiltErr < 15.0f) {
      if (uprightDetectMs == 0) uprightDetectMs = nowMs;
      if (nowMs - uprightDetectMs > 250) {
        robotFallen = false;
        fallDetectMs = 0;
        voiceModule.sendCommand(10, 0x01);  // 消息号10: 谢谢主人，满血复活啦！
        oled.setTemporaryMood(EYE_HAPPY, 2200);
      }
    } else {
      uprightDetectMs = 0;
    }
    if (millis() - RemoteRunTime_prev >= 50) {
      RemoteCmd_Update();
      RemoteRunTime_prev = millis();
    }
    Eyes_Tick();
    Telemetry_Tick();
    return;
  }

  // 开机初次站稳 600ms 后发一次欢迎问候 + 开心眨眼
  if (!bootGreeted) {
    static unsigned long bootUprightMs = 0;
    if (tiltErr < 18.0f) {
      if (bootUprightMs == 0) bootUprightMs = nowMs;
      if (nowMs - bootUprightMs > 600) {
        bootGreeted = true;
        voiceModule.sendCommand(11, 0x01);  // 消息号11: 主人好，我已经站稳啦！
        oled.setTemporaryMood(EYE_HAPPY, 1800);
      }
    } else {
      bootUprightMs = 0;
    }
  }

  Pseudo_LQR_Update(dt);  // LQR自平衡控制
  YawSteer_Update(dt);    // 融合无漂移偏航角控制
  VoiceCmd_Update();      // 语音指令更新

  motorL.target = (-0.5f) * (LQR_u + YAW_output);
  motorR.target = (0.5f) * (LQR_u - YAW_output);
  ZHXrob.joy_y_prev = ZHXrob.joy_y_curr;
  ZHXrob.joy_x_prev = ZHXrob.joy_x_curr;
  motorL.loopFOC();
  motorR.loopFOC();
  motorL.move();
  motorR.move();

  if (millis() - RemoteRunTime_prev >= 50) {
    // 注意：不要在这里再调用 remote.read_gamepad()，RemoteCmd_Update()内部会读一次。
    // 连续读两次会让 last_buttons==buttons，导致ButtonPressed()/ButtonReleased()永远为false。
    RemoteCmd_Update();
    RemoteRunTime_prev = millis();
  }

  Eyes_Tick();
  Telemetry_Tick();
}
// Pseudo-LQR 自平衡控制：u = K1*(angle-zero) + K2*gyro + K3*(dist-dist0) + K4*(speed-v_tgt)
void Pseudo_LQR_Update(float dt) {
  LQR_distance = (0.5f) * (-motorL.shaft_angle + motorR.shaft_angle);  //给负值是因为按照当前的电机接线，正转矩会向后转
  LQR_speed = (0.5f) * (-motorL.shaft_velocity + motorR.shaft_velocity);

  // 当遥控信号有效时，按精确dt积分位移零点，并加±4rad防积分饱和限幅
  bool yActive = (fabsf(ZHXrob.joy_y_curr) > 0.01f);
  bool yWasActive = (fabsf(ZHXrob.joy_y_prev) > 0.01f);
  if (yActive) {
    target_speed = ZHXrob.joy_y_curr * ZHXrob.speed_factor;
    distance_zeropoint += target_speed * dt;
    distance_zeropoint = constrain(distance_zeropoint, LQR_distance - 4.0f, LQR_distance + 4.0f);
    pid_lqr_u.error_prev = 0;
  } else {
    target_speed = 0.0f;
  }

  // 摇杆Y轴平滑归零完成瞬间，对齐位移零点
  if (!yActive && yWasActive) {
    distance_zeropoint = LQR_distance;
    pid_lqr_u.error_prev = 0;
  }
  // 被快速推动时的原地停车处理
  if (fabsf(LQR_speed) > 30.0f) {
    distance_zeropoint = LQR_distance;
  }

  // 离地判定
  robot_speed_prev = robot_speed_curr;
  robot_speed_curr = LQR_speed;
  bool offGround = (fabsf(robot_speed_curr - robot_speed_prev) > 10.0f ||
                    fabsf(robot_speed_curr) > 50.0f ||
                    fabsf(robot_speed_prev) > 50.0f);

  // 原地静止时的极慢在线重心零点自适应：仅根据真实溜车轮速(死区0.15 rad/s)微调，杜绝静止摩擦下误积分飘移
  if (!yActive && !offGround && fabsf(LQR_angle - angle_zeropoint) < 8.0f &&
      fabsf(LQR_speed) > 0.15f && fabsf(LQR_speed) < 6.0f) {
    float driftSpd = (LQR_speed > 0.0f) ? (LQR_speed - 0.15f) : (LQR_speed + 0.15f);
    angle_zero_trim -= 0.12f * driftSpd * dt;
    angle_zero_trim = constrain(angle_zero_trim, -2.5f, 2.5f);
  }

  // 计算自平衡输出
  float effective_zeropoint = angle_zeropoint + angle_zero_trim;
  angle_control = pid_angle(LQR_angle - effective_zeropoint);
  gyro_control = pid_gyro(LQR_gyro);
  speed_control = pid_speed(LQR_speed - target_speed);
  distance_control = pid_distance(LQR_distance - distance_zeropoint);

  if (offGround) {
    distance_zeropoint = LQR_distance;
    LQR_u = angle_control + gyro_control;
    pid_lqr_u.error_prev = 0;
  } else {  // 正常状态下完整输出平衡转矩
    LQR_u = angle_control + gyro_control + distance_control + speed_control;
  }
}

// 融合偏航控制：高频 GyroZ + 低频双轮 AS5600 差分角互补融合
void YawSteer_Update(float dt) {
  float rawGyroZ = (float)mpu6050.getGyroZ();
  float wheel_diff = 0.5f * (motorL.shaft_angle + motorR.shaft_angle);
  float wheel_diff_vel = 0.5f * (motorL.shaft_velocity + motorR.shaft_velocity);

  // 转向速率指令（度/秒）：兼容摇杆比例转向与L1/L2原地自转，与主循环帧率解耦
  float steer_rate_deg_s = (ZHXrob.joy_x_curr * 90.0f * ZHXrob.speed_factor) + (ZHXrob.rotation_factor * 35.0f);
  lastSteerRateDegS = steer_rate_deg_s;
  bool steerActive = (fabsf(steer_rate_deg_s) > 0.5f);

  // 连续高速原地自转超过 2 秒触发“转晕啦”表情 + 语音提示（5秒冷却）
  unsigned long nowMs = millis();
  if (fabsf(steer_rate_deg_s) > 65.0f) {
    if (spinHoldStartMs == 0) spinHoldStartMs = nowMs;
    if ((nowMs - spinHoldStartMs > 2000) && (nowMs - lastDizzyAlertMs > 5000)) {
      lastDizzyAlertMs = nowMs;
      voiceModule.sendCommand(12, 0x01);  // 消息号12: 哎呀，转晕啦！
      oled.setTemporaryMood(EYE_DIZZY, 2500);
    }
  } else {
    spinHoldStartMs = 0;
  }

  // 静态在线估计并扣除Z轴陀螺仪温漂零偏
  if (!steerActive && fabsf(wheel_diff_vel) < 0.25f && fabsf(rawGyroZ) < 4.0f) {
    YAW_gyro_bias += 0.5f * dt * (rawGyroZ - YAW_gyro_bias);
    YAW_gyro_bias = constrain(YAW_gyro_bias, -4.0f, 4.0f);
  }
  YAW_gyro = rawGyroZ - YAW_gyro_bias;
  YAW_angle = (float)mpu6050.getAngleZ();

  if (steerActive) {
    // 主动转向时：陀螺仪积分实时跟踪，同步推进编码器锚点避免抵抗转向
    YAW_angle_total += YAW_gyro * dt;
    YAW_angle_zero_point -= steer_rate_deg_s * dt;
    // 防目标航向超前累积过冲（限幅±25°），松手即精准刹停
    YAW_angle_zero_point = constrain(YAW_angle_zero_point, YAW_angle_total - 25.0f, YAW_angle_total + 25.0f);
    wheel_diff_ref = wheel_diff - (YAW_angle_total / WHEEL_YAW_DEG_PER_RAD);
  } else {
    if (yawSteerWasActive) {
      // 松开转向瞬间：立即锁定当前实际航向，零回弹、零过冲
      YAW_angle_zero_point = YAW_angle_total;
      wheel_diff_ref = wheel_diff - (YAW_angle_total / WHEEL_YAW_DEG_PER_RAD);
    }
    // 互补融合：高频靠陀螺仪Z轴，低频/静态锚定到无漂移的AS5600双轮差分角
    float wheel_yaw_deg = (wheel_diff - wheel_diff_ref) * WHEEL_YAW_DEG_PER_RAD;
    float alpha = expf(-dt / 0.35f);  // 0.35s 融合时间常数
    YAW_angle_total = alpha * (YAW_angle_total + YAW_gyro * dt) + (1.0f - alpha) * wheel_yaw_deg;
  }
  yawSteerWasActive = steerActive;

  float yaw_angle_control = pid_yaw_angle(YAW_angle_total - YAW_angle_zero_point);
  float yaw_gyro_control = pid_yaw_gyro(YAW_gyro);
  YAW_output = yaw_angle_control + yaw_gyro_control;
}

void HeightMode_Params(uint8_t mode) {
  angle_zeropoint_target = height_mode_params[mode].angle_zeropoint;
  angle_zero_trim = 0.0f;

  pid_angle.P = height_mode_params[mode].pid_p[0];
  pid_angle.I = height_mode_params[mode].pid_i[0];
  pid_angle.D = height_mode_params[mode].pid_d[0];

  pid_gyro.P = height_mode_params[mode].pid_p[1];
  pid_gyro.I = height_mode_params[mode].pid_i[1];
  pid_gyro.D = height_mode_params[mode].pid_d[1];

  pid_distance.P = height_mode_params[mode].pid_p[2];
  pid_distance.I = height_mode_params[mode].pid_i[2];
  pid_distance.D = height_mode_params[mode].pid_d[2];

  pid_speed.P = height_mode_params[mode].pid_p[3];
  pid_speed.I = height_mode_params[mode].pid_i[3];
  pid_speed.D = height_mode_params[mode].pid_d[3];

  pid_yaw_angle.P = height_mode_params[mode].pid_p[4];
  pid_yaw_angle.I = height_mode_params[mode].pid_i[4];
  pid_yaw_angle.D = height_mode_params[mode].pid_d[4];

  pid_yaw_gyro.P = height_mode_params[mode].pid_p[5];
  pid_yaw_gyro.I = height_mode_params[mode].pid_i[5];
  pid_yaw_gyro.D = height_mode_params[mode].pid_d[5];

  pid_lqr_u.P = height_mode_params[mode].pid_p[6];
  pid_lqr_u.I = height_mode_params[mode].pid_i[6];
  pid_lqr_u.D = height_mode_params[mode].pid_d[6];
}

void applyConfigUpdate() {
  SERVO_L_INIT_ANGLE = robotConfig.servo_l_init_angle;
  SERVO_R_INIT_ANGLE = robotConfig.servo_r_init_angle;
  ANGLE_ZEROPOINT_LOW = robotConfig.angle_zeropoint_low;
  ANGLE_ZEROPOINT_HIGH = robotConfig.angle_zeropoint_high;
  DEADZONE_THRESHOLD = robotConfig.deadzone_threshold;
  SPEED_RATIO_LOW = robotConfig.speed_ratio_low;
  SPEED_RATIO_HIGH = robotConfig.speed_ratio_high;
  RC_1T0_SMOOTH_FACTOR_LOW = robotConfig.rc_1t0_smooth_low;
  RC_1T0_SMOOTH_FACTOR_HIGH = robotConfig.rc_1t0_smooth_high;
  RC_0T1_SMOOTH_FACTOR_LOW = robotConfig.rc_0t1_smooth_low;
  RC_0T1_SMOOTH_FACTOR_HIGH = robotConfig.rc_0t1_smooth_high;
  RC_HIGH_1T0_SMOOTH_FACTOR = robotConfig.rc_high_1t0_smooth;
  RC_HIGH_0T1_SMOOTH_FACTOR = robotConfig.rc_high_0t1_smooth;
  JOY_Y_SCALE = robotConfig.joy_y_scale;
  JOY_X_SCALE = robotConfig.joy_x_scale;
  PEEK_ANGLE_DELTA_L = robotConfig.peek_angle_delta_l;
  PEEK_ANGLE_DELTA_R = robotConfig.peek_angle_delta_r;
  SPIN_SPEED_RETIO = robotConfig.spin_speed_ratio;

  // 按当前腿高模式同步更新舵机目标角，避免高腿模式下点击网页“应用配置”误打回低腿角
  current_Angle_servoL = SERVO_L_INIT_ANGLE - (PEEK_ANGLE_DELTA_L * ZHXrob.height_mode);
  current_Angle_servoR = SERVO_R_INIT_ANGLE + (PEEK_ANGLE_DELTA_R * ZHXrob.height_mode);
  servoL_target = current_Angle_servoL;
  servoR_target = current_Angle_servoR;
  
  height_mode_params[0].angle_zeropoint = ANGLE_ZEROPOINT_LOW;
  memcpy(height_mode_params[0].pid_p, robotConfig.low_pid_p, sizeof(robotConfig.low_pid_p));
  memcpy(height_mode_params[0].pid_i, robotConfig.low_pid_i, sizeof(robotConfig.low_pid_i));
  memcpy(height_mode_params[0].pid_d, robotConfig.low_pid_d, sizeof(robotConfig.low_pid_d));
  
  height_mode_params[1].angle_zeropoint = ANGLE_ZEROPOINT_HIGH;
  memcpy(height_mode_params[1].pid_p, robotConfig.high_pid_p, sizeof(robotConfig.high_pid_p));
  memcpy(height_mode_params[1].pid_i, robotConfig.high_pid_i, sizeof(robotConfig.high_pid_i));
  memcpy(height_mode_params[1].pid_d, robotConfig.high_pid_d, sizeof(robotConfig.high_pid_d));
  
  HeightMode_Params(ZHXrob.height_mode);
  angle_zeropoint = angle_zeropoint_target;  // 网页调零点立即生效
}

void Emergency_Handle() {
  stopAllAutoMotion();
  robotSleeping = false;
  oled.clearTemporaryMood();
  motorL.loopFOC();
  motorR.loopFOC();
  motorL.move(0);
  motorR.move(0);
  ResetBalanceAnchors();
  ZHXrob.height_mode = 0;
  current_Angle_servoL = SERVO_L_INIT_ANGLE;
  current_Angle_servoR = SERVO_R_INIT_ANGLE;
  applyPeekTargets(0);
  HeightMode_Params(0);
  angle_zeropoint = angle_zeropoint_target;
  robotFallen = false;
}

// 电池电压检测（100ms 采样，1=满电, 2=半电, 3=低电断力保护）
void Voltage_Detection() {
  static unsigned long bootTime = 0;
  static unsigned long lastSampleMs = 0;
  unsigned long now = millis();
  if (bootTime == 0) {
    bootTime = now;
  }
  if (now - lastSampleMs < 100) {  // 每100ms检测一次即可，避免每毫秒analogRead拖慢FOC
    return;
  }
  lastSampleMs = now;
  int batteryValue = analogRead(PIN_BATTERY);
  lastBatteryAdc = batteryValue;
  if (now - bootTime < 20000) {  // 开机20s内不触发低电关停，但持续刷新 lastBatteryAdc
    return;
  }
  float filteredBatteryValue = lpf_battery(batteryValue);
  if (battery_status_flag == 1) {
    if (filteredBatteryValue < 2360) {  // 切换到半电
      battery_status_flag = 2;
      if (lastHalfBatVoiceMs == 0 || (now - lastHalfBatVoiceMs > 60000)) {
        lastHalfBatVoiceMs = now;
        voiceModule.sendCommand(7, 0x01);  // 消息号7: 电量还剩一半哦~
        oled.setTemporaryMood(EYE_BATTERY_SHOW, 2500, 50);
      }
    }
  } else if (battery_status_flag == 2) {
    if (filteredBatteryValue > 2410) {  // 切换到满电
      battery_status_flag = 1;
    } else if (filteredBatteryValue < 2000) {  // 切换到低电断力保护
      motorL.move(0);
      motorR.move(0);
      motorL.loopFOC();
      motorR.loopFOC();
      battery_status_flag = 3;
      lastLowBatVoiceMs = now;
      voiceModule.sendCommand(8, 0x01);  // 消息号8: 电量不足啦，快给我充电吧，我要睡着了……
    }
  } else if (battery_status_flag == 3) {
    if (filteredBatteryValue > 2140) {  // 恢复到半电
      battery_status_flag = 2;
    } else if (now - lastLowBatVoiceMs > 30000) {  // 低电持续时每30秒提醒一次
      lastLowBatVoiceMs = now;
      voiceModule.sendCommand(8, 0x01);
    }
  } else {  // 开机20s首次判定（放宽半电门槛到 2080，避免 7.4V 半电重启误锁低电）
    if (filteredBatteryValue > 2410) {
      battery_status_flag = 1;
    } else if (filteredBatteryValue > 2080) {
      battery_status_flag = 2;
    } else {
      motorL.move(0);
      motorR.move(0);
      motorL.loopFOC();
      motorR.loopFOC();
      battery_status_flag = 3;
      lastLowBatVoiceMs = now;
      voiceModule.sendCommand(8, 0x01);
    }
  }
}

void HeightMode_Switch() {
  if (ZHXrob.height_mode == 0) {
    ZHXrob.speed_mode_prev = ZHXrob.speed_mode;
    ZHXrob.saved_speed_factor = ZHXrob.speed_factor;
    ZHXrob.speed_mode = 0;
    ZHXrob.speed_factor = 1;
  } else {
    ZHXrob.speed_mode = ZHXrob.speed_mode_prev;
    ZHXrob.speed_factor = ZHXrob.saved_speed_factor;
  }

  ZHXrob.height_mode = (ZHXrob.height_mode + 1) % 2;

  HeightMode_Params(ZHXrob.height_mode);
  current_Angle_servoL = SERVO_L_INIT_ANGLE - (PEEK_ANGLE_DELTA_L * ZHXrob.height_mode);
  current_Angle_servoR = SERVO_R_INIT_ANGLE + (PEEK_ANGLE_DELTA_R * ZHXrob.height_mode);

  // 非阻塞同步目标下发，由 Servo_SmoothUpdate() 同步丝滑插值，不再阻塞平衡主循环
  servoL_target = current_Angle_servoL;
  servoR_target = current_Angle_servoR;
}

void SpeedMode_Switch() {
  if (ZHXrob.height_mode == 0) {
    ZHXrob.speed_mode = (ZHXrob.speed_mode + 1) % 2;
  } else {
    ZHXrob.speed_mode = 0;
  }
  if (ZHXrob.speed_mode == 0) {
    ZHXrob.speed_factor = SPEED_RATIO_LOW;
  } else {
    ZHXrob.speed_factor = SPEED_RATIO_HIGH;
  }
}

/*
 * @brief 平滑处理Y轴摇杆值的函数（全浮点高精度 + 死区边缘连续0起步 + 真正生效的松手缓刹）
 */
float smooth_Joystick_Y(int rawAdc, float smoothingFactor = -1) {
  int offset = CENTER_VALUE - rawAdc;  // 前推为正，后拉为负
  bool currentInDeadzone = abs(offset) <= DEADZONE_THRESHOLD;
  bool previousInDeadzone = (fabsf(ZHXrob.joy_y_smooth) < 0.05f);

  if (smoothingFactor < 0) {
    if (ZHXrob.height_mode == 1) {
      smoothingFactor = (!previousInDeadzone && currentInDeadzone) ? RC_HIGH_1T0_SMOOTH_FACTOR : RC_HIGH_0T1_SMOOTH_FACTOR;
    } else {
      if (!previousInDeadzone && currentInDeadzone) {
        smoothingFactor = (ZHXrob.speed_mode == 0) ? RC_1T0_SMOOTH_FACTOR_LOW : RC_1T0_SMOOTH_FACTOR_HIGH;
      } else if (previousInDeadzone && !currentInDeadzone) {
        smoothingFactor = (ZHXrob.speed_mode == 0) ? RC_0T1_SMOOTH_FACTOR_LOW : RC_0T1_SMOOTH_FACTOR_HIGH;
      } else {
        smoothingFactor = (ZHXrob.speed_mode == 0) ? RC_0T1_SMOOTH_FACTOR_LOW : RC_0T1_SMOOTH_FACTOR_HIGH;
      }
    }
  }
  smoothingFactor = constrain(smoothingFactor, 0.02f, 1.0f);

  float targetValue = 0.0f;
  if (!currentInDeadzone) {
    // 从死区边缘平滑0起步，并把 JOY_Y_SCALE 作用在偏移量上（不再破坏中位127）
    float effective = (offset > 0) ? (float)(offset - DEADZONE_THRESHOLD) : (float)(offset + DEADZONE_THRESHOLD);
    float denom = max(1.0f, 127.0f - (float)DEADZONE_THRESHOLD);
    targetValue = effective * (12.7f / denom) * JOY_Y_SCALE;
  }

  ZHXrob.joy_y_smooth = ZHXrob.joy_y_smooth * (1.0f - smoothingFactor) + targetValue * smoothingFactor;
  // 真正按 RC_1T0 指数平滑刹停到接近0再归零，消除松手急刹点头
  if (currentInDeadzone && fabsf(ZHXrob.joy_y_smooth) < 0.05f) {
    ZHXrob.joy_y_smooth = 0.0f;
  }
  return ZHXrob.joy_y_smooth;
}

/*
 * @brief 平滑处理X轴摇杆值的函数（全浮点比例转向，从死区边缘0连续起步）
 */
float smooth_Joystick_X(int rawAdc) {
  int offset = rawAdc - CENTER_VALUE;
  bool currentInDeadzone = abs(offset) <= DEADZONE_THRESHOLD;
  float targetValue = 0.0f;
  if (!currentInDeadzone) {
    float effective = (offset > 0) ? (float)(offset - DEADZONE_THRESHOLD) : (float)(offset + DEADZONE_THRESHOLD);
    float denom = max(1.0f, 127.0f - (float)DEADZONE_THRESHOLD);
    targetValue = (effective / denom) * JOY_X_SCALE;  // 连续 [-1.0, +1.0] * JOY_X_SCALE
    if (ZHXrob.joy_y_curr < -0.2f) {
      targetValue = -targetValue;
    }
  }
  const float xSmooth = currentInDeadzone ? 0.35f : 0.25f;
  ZHXrob.joy_x_smooth = ZHXrob.joy_x_smooth * (1.0f - xSmooth) + targetValue * xSmooth;
  if (currentInDeadzone && fabsf(ZHXrob.joy_x_smooth) < 0.02f) {
    ZHXrob.joy_x_smooth = 0.0f;
  }
  return ZHXrob.joy_x_smooth;
}

void RemoteCmd_Update() {
  if (remoteErrorFlag != 0) {  // 手柄未识别/配置失败：定期重试，避免需要重启机器人
    static unsigned long lastRetry = 0;
    if (millis() - lastRetry >= 2000) {
      lastRetry = millis();
      remoteErrorFlag = remote.config_gamepad(PS2_CLK, PS2_CMD, PS2_SEL, PS2_DAT);
      if (remoteErrorFlag == 0) {
        Serial.println("PS2 reconnected");
      }
    }
    return;
  }
  bool ps2ReadOk = remote.read_gamepad(false, 0x00);

  // 连续多次读取失败则强制重新初始化手柄
  static uint8_t ps2FailCount = 0;
  if (!ps2ReadOk) {
    if (++ps2FailCount >= 20) {
      ps2FailCount = 0;
      remoteErrorFlag = 1;
      Serial.println("PS2 read failed, need reconfig");
      return;
    }
  } else {
    ps2FailCount = 0;
  }

#if !ENABLE_VOFA_PLOT
  static unsigned long lastPs2Debug = 0;
  if (millis() - lastPs2Debug >= 500) {
    lastPs2Debug = millis();
    Serial.printf("[PS2] ok=%d err=%d LY=%d LX=%d btn=%04X | joyY=%.2f joyX=%.2f | mon=%d bat=%d mv=%d angle=%.1f zero=%.2f yaw=%.1f u=%.2f\n",
                  ps2ReadOk ? 1 : 0, remoteErrorFlag,
                  remote.Analog(PSS_LY), remote.Analog(PSS_LX), remote.ButtonDataByte(),
                  ZHXrob.joy_y_curr, ZHXrob.joy_x_curr,
                  angleMonitorMode ? 1 : 0, battery_status_flag, motion_flag,
                  LQR_angle, angle_zeropoint + angle_zero_trim, YAW_angle_total, LQR_u);
  }
#endif

  // 底盘控制（全浮点比例摇杆；实体PS2推杆优先于无线HTTP/语音自动指令，确保随时安全接管）
  {
    int lyAdc = remote.Analog(PSS_LY);
    int lxAdc = remote.Analog(PSS_LX);
    bool ps2StickMoved = (abs(lyAdc - CENTER_VALUE) > DEADZONE_THRESHOLD) ||
                         (abs(lxAdc - CENTER_VALUE) > DEADZONE_THRESHOLD);
    if (ps2StickMoved) {
      robotSleeping = false;
      if (wifiMotionActive || danceActive || voicePeekDir != 0) {
        wifiMotionActive = false;
        danceActive = false;
        danceMode = 0;
        voicePeekDir = 0;
      }
    }
    if (!wifiMotionActive) {
      ZHXrob.joy_y_curr = smooth_Joystick_Y(lyAdc);
      ZHXrob.joy_x_curr = smooth_Joystick_X(lxAdc);
    }
  }
  // 腿高模式控制
  if (remote.ButtonPressed(PSB_R1)) {
    robotSleeping = false;
    danceActive = false;
    voicePeekDir = 0;
    if (ZHXrob.height_mode == 0) {
      if (fabsf(ZHXrob.joy_y_curr) < 0.1f && fabsf(ZHXrob.joy_x_curr) < 0.1f) {
        voiceModule.sendCommand(1, 0X01);
        HeightMode_Switch();
        oled.setTemporaryMood(EYE_HAPPY, 2000);
      }
    } else {
      voiceModule.sendCommand(1, 0X01);
      HeightMode_Switch();
    }
  }
  // 速度模式控制
  if (remote.ButtonPressed(PSB_R2)) {
    robotSleeping = false;
    voiceModule.sendCommand(2, 0X02);
    SpeedMode_Switch();
    if (ZHXrob.speed_mode == 1) {
      oled.setTemporaryMood(EYE_FORWARD, 1200);
    }
  }
  // 重启按键控制（消息号13: 已复位）
  if (remote.ButtonPressed(PSB_L3)) {
    voiceModule.sendCommand(13, 0x01);
    Emergency_Handle();
  }
  // 左/右探头（已按实测物理方向修复：□=向左探头+消息号3，○=向右探头+消息号4）
  if (remote.ButtonPressed(PSB_SQUARE)) { voiceModule.sendCommand(3, 0x03); }
  if (remote.ButtonPressed(PSB_CIRCLE)) { voiceModule.sendCommand(4, 0x04); }
  if (remote.Button(PSB_SQUARE)) {
    robotSleeping = false;
    danceActive = false;
    voicePeekDir = 0;
    applyPeekTargets(-1);  // □ 向左探头 + Wink
  } else if (remote.Button(PSB_CIRCLE)) {
    robotSleeping = false;
    danceActive = false;
    voicePeekDir = 0;
    applyPeekTargets(1);   // ○ 向右探头 + Wink
  } else if (!danceActive && voicePeekDir == 0) {
    applyPeekTargets(0);
  }
  // 自转控制（已按实测偏航极性修复：L1=左自转，L2=右自转；开始自转播消息号5）
  if ((remote.ButtonPressed(PSB_L1) || remote.ButtonPressed(PSB_L2)) &&
      fabsf(ZHXrob.joy_y_curr) < 0.1f && fabsf(ZHXrob.joy_x_curr) < 0.1f) {
    voiceModule.sendCommand(5, 0x05);
  }
  if (remote.Button(PSB_L1) && fabsf(ZHXrob.joy_y_curr) < 0.1f && fabsf(ZHXrob.joy_x_curr) < 0.1f) {  //左自转
    robotSleeping = false;
    ZHXrob.rotation_factor = -SPIN_SPEED_RETIO;
  } else if (remote.Button(PSB_L2) && fabsf(ZHXrob.joy_y_curr) < 0.1f && fabsf(ZHXrob.joy_x_curr) < 0.1f) {  //右自转
    robotSleeping = false;
    ZHXrob.rotation_factor = SPIN_SPEED_RETIO;
  } else if (remote.ButtonReleased(PSB_L1) || remote.ButtonReleased(PSB_L2)) {
    ZHXrob.rotation_factor = 0;
  }
}

// CI-73T2 离线语音指令解析（单字节指令 -> 平滑运动/表情联动）
void VoiceCmd_Update() {
  unsigned long now = millis();

  // 语音歪头定时回正
  if (voicePeekDir != 0 && (long)(now - voicePeekEndMs) >= 0) {
    voicePeekDir = 0;
    if (!danceActive) {
      applyPeekTargets(0);
    }
  }

  if (voiceModule.available() <= 0) {
    return;
  }
  while (voiceModule.available() > 0) {
    voice_command = voiceModule.readCommand();
  }
  motion_start_time = now;

  // 除“睡觉”外，任何有效语音指令都会唤醒休眠眼
  if (voice_command != 0x1E) {
    robotSleeping = false;
  }

  switch ((uint8_t)voice_command) {
    case 0x51:  // 唤醒词：双眼睁大聚焦倾听
      oled.setTemporaryMood(EYE_WAKE, 3500);
      break;

    case 0x11:  // 起立（升起高腿 + 开心眼）
      danceActive = false;
      voicePeekDir = 0;
      if (ZHXrob.height_mode == 0) {
        HeightMode_Switch();
      }
      oled.setTemporaryMood(EYE_HAPPY, 2200);
      break;

    case 0x12:  // 坐下（柔缓蹲回低腿）
      danceActive = false;
      voicePeekDir = 0;
      if (ZHXrob.height_mode == 1) {
        HeightMode_Switch();
      }
      oled.clearTemporaryMood();
      break;

    case 0x13:  // 前进（平滑前走 ~25cm 后缓刹停稳）
      danceActive = false;
      startSmoothMotion(3.5f * ZHXrob.speed_factor, 0.0f, 1200);
      break;

    case 0x14:  // 后退（平滑后退 ~25cm 后缓刹停稳）
      danceActive = false;
      startSmoothMotion(-3.5f * ZHXrob.speed_factor, 0.0f, 1200);
      break;

    case 0x15:  // 左转（逆时针左转约 60°~80°）
      danceActive = false;
      startSmoothMotion(0.0f, -0.65f, 900);
      break;

    case 0x16:  // 右转（顺时针右转约 60°~80°）
      danceActive = false;
      startSmoothMotion(0.0f, 0.65f, 900);
      break;

    case 0x17:  // 停下 / 别动 / 刹车
      stopAllAutoMotion();
      applyPeekTargets(0);
      oled.clearTemporaryMood();
      break;

    case 0x18:  // 原地左转圈（约一圈，同时触发转晕互动）
      danceActive = false;
      startSmoothMotion(0.0f, -1.0f, 2600);
      break;

    case 0x19:  // 原地右转圈（约一圈，同时触发转晕互动）
      danceActive = false;
      startSmoothMotion(0.0f, 1.0f, 2600);
      break;

    case 0x1A:  // 向左歪头 / 卖萌（1.8s + Wink）
      danceActive = false;
      voicePeekDir = -1;
      voicePeekEndMs = now + 1800;
      applyPeekTargets(-1);
      break;

    case 0x1B:  // 向右歪头 / 卖萌（1.8s + Wink）
      danceActive = false;
      voicePeekDir = 1;
      voicePeekEndMs = now + 1800;
      applyPeekTargets(1);
      break;

    case 0x1C:  // 夸奖 / 开心撒娇（弯月笑眼 + 左右歪头摇摆）
      voicePeekDir = 0;
      danceActive = true;
      danceMode = 1;
      danceStartMs = now;
      oled.setTemporaryMood(EYE_HAPPY, 2500);
      break;

    case 0x1E:  // 睡觉 / 休息一下（缓蹲低腿 + 闭眼飘 Z z）
      stopAllAutoMotion();
      if (ZHXrob.height_mode == 1) {
        HeightMode_Switch();
      }
      applyPeekTargets(0);
      robotSleeping = true;
      oled.clearTemporaryMood();
      break;

    case 0x1F:  // 查电量 / 电量报告（按实测 ADC 主动回复 CI-03T 语音消息号 6/7/8 + 屏幕亮电量格）
      if (lastBatteryAdc > 2360) {
        voiceModule.sendCommand(6, 0x01);  // 消息号6: 电量满满的，精力充沛！
        oled.setTemporaryMood(EYE_BATTERY_SHOW, 2500, 100);
      } else if (lastBatteryAdc >= 2060) {
        voiceModule.sendCommand(7, 0x01);  // 消息号7: 电量还剩一半哦~
        oled.setTemporaryMood(EYE_BATTERY_SHOW, 2500, 50);
      } else {
        voiceModule.sendCommand(8, 0x01);  // 消息号8: 电量不足啦，快给我充电吧！
        oled.setTemporaryMood(EYE_BATTERY_SHOW, 2500, 15);
      }
      break;

    case 0x20:  // 高速模式（低腿下切换到 1.8x）
      if (ZHXrob.height_mode == 0) {
        ZHXrob.speed_mode = 1;
        ZHXrob.speed_factor = SPEED_RATIO_HIGH;
      }
      oled.setTemporaryMood(EYE_FORWARD, 1500);
      break;

    case 0x21:  // 低速模式（切回 1.0x）
      ZHXrob.speed_mode = 0;
      ZHXrob.speed_factor = SPEED_RATIO_LOW;
      oled.clearTemporaryMood();
      break;

    case 0x22:  // 跳支舞（3.2s 左右扭摆 + 歪头 + 开心笑眼）
      voicePeekDir = 0;
      danceActive = true;
      danceMode = 2;
      danceStartMs = now;
      oled.setTemporaryMood(EYE_HAPPY, 3500);
      break;

    default:
      break;
  }
}
