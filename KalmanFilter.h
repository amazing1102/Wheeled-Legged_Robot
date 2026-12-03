#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Arduino.h>

// 二阶自适应卡尔曼滤波器（俯仰角 Pitch 姿态估计）
// 状态向量 x = [theta, bias]^T：同时最优估计俯仰角(deg)与陀螺仪残余零偏(deg/s)
// 特性：
//   1. 连续时间等效离散化（Q*dt, R/dt），滤波带宽严格独立于主循环帧率 dt
//   2. 约瑟夫形式(Joseph form)协方差更新，保证32位浮点长期运行正定对称不发散
//   3. 加速度计模长 + 新息双重自适应观测噪声 R，抑制急加减速/下蹲冲击对重力向量的拉偏
class PitchKalmanFilter {
public:
  PitchKalmanFilter(float qAngle = 0.30f, float qBias = 0.004f, float rMeasure = 0.03f);

  void init(float initAngle, float initBias = 0.0f);
  float update(float accAngle, float gyroRate, float accNormG, float dt);

  void setNoiseParams(float qAngle, float qBias, float rMeasure);
  float getAngle() const { return angle_; }
  float getRate() const { return rate_; }
  float getBias() const { return bias_; }
  float getGainAngle() const { return k0_; }
  float getAdaptiveScale() const { return rAdaptScale_; }

private:
  float qAngle_;       // 角度过程噪声谱密度 (deg^2/s)
  float qBias_;        // 零偏过程噪声谱密度 ((deg/s)^2/s)
  float rMeasure_;     // 连续时间等效观测噪声谱密度 (deg^2*s)，离散化 R_k = rMeasure_ / dt

  float angle_;        // 后验俯仰角估计 (deg)
  float bias_;         // 后验陀螺仪零偏估计 (deg/s)
  float rate_;         // 去零偏后的真实角速度 (deg/s)

  float P_[2][2];      // 2x2 误差协方差矩阵
  float k0_;           // 当前角度卡尔曼增益
  float rAdaptScale_;  // 当前自适应 R 放大倍数 (1.0 ~ 25.0)
};

#endif
