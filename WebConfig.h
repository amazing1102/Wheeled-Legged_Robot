#ifndef WEBCONFIG_H
#define WEBCONFIG_H

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

typedef struct {
  int servo_l_init_angle;
  int servo_r_init_angle;
  float angle_zeropoint_low;
  float angle_zeropoint_high;
  int deadzone_threshold;
  float speed_ratio_low;
  float speed_ratio_high;
  float rc_1t0_smooth_low;
  float rc_1t0_smooth_high;
  float rc_0t1_smooth_low;
  float rc_0t1_smooth_high;
  float rc_high_1t0_smooth;
  float rc_high_0t1_smooth;
  float joy_y_scale;
  float joy_x_scale;
  int peek_angle_delta_l;
  int peek_angle_delta_r;
  int spin_speed_ratio;
  
  float low_pid_p[7];
  float low_pid_i[7];
  float low_pid_d[7];
  float high_pid_p[7];
  float high_pid_i[7];
  float high_pid_d[7];
} RobotConfig;

typedef struct {
  float angle;
  float zero;
  float trim;
  float gyro;
  float speed;
  float dist;
  float u;
  float yaw;
  float yawSp;
  float yawOut;
  float angL;
  float angR;
  float kfAngle;
  float compAngle;
  float kfBias;
  float kfRScale;
  uint8_t kfOn;
  uint8_t heightMode;
  uint8_t fallen;
  uint8_t batFlag;
  int batAdc;
  uint8_t ps2Ok;
} TelemetrySnapshot;

typedef struct {
  float y;
  float x;
  uint32_t durMs;
  int8_t height;        // -1=不变, 0=低腿, 1=高腿
  int8_t kfEnable;      // -1=不变, 0=互补滤波, 1=卡尔曼滤波
  bool hasMotion;
  bool stop;
  bool resetAnchors;
} WirelessCmd;

typedef struct {
  uint32_t t_ms;
  float angle;
  float zero;
  float gyro;
  float speed;
  float u;
  float yaw;
  float yawSp;
  float compAngle;
  float kfBias;
} TelemetrySample;

#define MAX_RECORD_SAMPLES 600  // 50Hz * 12s = 600帧 (~24KB RAM)

class WebConfig {
public:
  WebConfig();
  void begin();
  void startWebTask();
  RobotConfig getConfig();
  void saveConfig(RobotConfig config);
  void loadDefaultConfig();
  bool hasUpdate();
  void clearUpdateFlag();
  void setAngleCallback(float (*callback)());
  void setMonitorModeCallback(void (*callback)(bool));
  void setTelemetryCallback(TelemetrySnapshot (*callback)());
  void setWirelessCmdCallback(void (*callback)(WirelessCmd));
  void pushTelemetrySample(const TelemetrySample &sample);
  bool isRecording();
  uint16_t getRecordCount();
  
private:
  WebServer *server;
  Preferences preferences;
  RobotConfig config;
  bool updateFlag;
  float (*getAngleCallback)();
  void (*monitorModeCallback)(bool);
  TelemetrySnapshot (*getTelemetryCallback)();
  void (*wirelessCmdCallback)(WirelessCmd);
  
  SemaphoreHandle_t configMutex;
  TaskHandle_t webTaskHandle;

  unsigned long lastAnglePollMs;  // 最近一次网页角度轮询的时间
  bool monitorPollActive;         // 网页实时角度监控是否处于开启状态

  TelemetrySample recordBuf[MAX_RECORD_SAMPLES];
  volatile bool recordActive;
  volatile uint16_t recordCount;
  volatile uint16_t recordTarget;
  unsigned long recordStartMs;
  
  static void webTask(void *pvParameters);
  void handleRoot();
  void handleSave();
  void handleUpdate();
  void handleReset();
  void handleGetConfig();
  void handleGetAngle();
  void handleSetMonitorMode();
  void handleTelemetry();
  void handleCmd();
  void handleRecord();
  void handleGetLog();
  String generateHTML();
  void loadConfig();
};

#endif
