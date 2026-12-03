#include "KalmanFilter.h"
#include <math.h>

PitchKalmanFilter::PitchKalmanFilter(float qAngle, float qBias, float rMeasure)
    : qAngle_(qAngle),
      qBias_(qBias),
      rMeasure_(rMeasure),
      angle_(0.0f),
      bias_(0.0f),
      rate_(0.0f),
      k0_(0.0f),
      rAdaptScale_(1.0f) {
  init(0.0f, 0.0f);
}

void PitchKalmanFilter::init(float initAngle, float initBias) {
  angle_ = initAngle;
  bias_ = constrain(initBias, -15.0f, 15.0f);
  rate_ = 0.0f;
  k0_ = 0.0f;
  rAdaptScale_ = 1.0f;

  // 初始协方差：给予一定零偏不确定度，使开机前2~3秒可快速收敛残余零偏
  P_[0][0] = 2.0f;
  P_[0][1] = 0.0f;
  P_[1][0] = 0.0f;
  P_[1][1] = 2.0f;
}

void PitchKalmanFilter::setNoiseParams(float qAngle, float qBias, float rMeasure) {
  if (qAngle > 0.0f) qAngle_ = qAngle;
  if (qBias > 0.0f) qBias_ = qBias;
  if (rMeasure > 0.0f) rMeasure_ = rMeasure;
}

float PitchKalmanFilter::update(float accAngle, float gyroRate, float accNormG, float dt) {
  if (dt <= 1e-5f || dt > 0.05f) dt = 0.002f;

  // 1. 状态预测 (Time Update): x_k|k-1 = F * x_k-1 + B * u_k
  rate_ = gyroRate - bias_;
  angle_ += rate_ * dt;

  // 2. 协方差预测: P_k|k-1 = F * P_k-1 * F^T + Q * dt
  const float p00 = P_[0][0];
  const float p01 = P_[0][1];
  const float p10 = P_[1][0];
  const float p11 = P_[1][1];

  float pp00 = p00 + dt * (dt * p11 - p01 - p10) + qAngle_ * dt;
  float pp01 = p01 - dt * p11;
  float pp11 = p11 + qBias_ * dt;

  // 3. 计算新息与自适应观测噪声 R_k
  const float innovation = accAngle - angle_;

  float scaleNorm = 1.0f;
  const float normErr = fabsf(accNormG - 1.0f);
  if (normErr > 0.08f) {
    float ex = (normErr - 0.08f) / 0.20f;
    scaleNorm = 1.0f + 24.0f * ex * ex;
  }

  float scaleInnov = 1.0f;
  const float absInnov = fabsf(innovation);
  if (absInnov > 4.0f) {
    float ex = (absInnov - 4.0f) / 8.0f;
    scaleInnov = 1.0f + 8.0f * ex * ex;
  }

  rAdaptScale_ = (scaleNorm > scaleInnov) ? scaleNorm : scaleInnov;
  if (rAdaptScale_ > 25.0f) rAdaptScale_ = 25.0f;

  // 离散化观测噪声 R_k = (rMeasure_ / dt) * rAdaptScale_，保持带宽与 dt 无关
  const float Rk = (rMeasure_ / dt) * rAdaptScale_;

  // 4. 卡尔曼增益: K = P_k|k-1 * H^T * S^-1, H = [1, 0]
  const float S = pp00 + Rk;
  const float invS = 1.0f / S;
  const float K0 = pp00 * invS;
  const float K1 = pp01 * invS;
  k0_ = K0;

  // 5. 状态量测更新 (Measurement Update)
  angle_ += K0 * innovation;
  bias_ = constrain(bias_ + K1 * innovation, -15.0f, 15.0f);
  rate_ = gyroRate - bias_;

  // 6. Joseph 形式协方差更新，保证 32 位浮点长期对称正定
  const float oneMinusK0 = 1.0f - K0;
  P_[0][0] = oneMinusK0 * oneMinusK0 * pp00 + K0 * K0 * Rk;
  P_[0][1] = oneMinusK0 * pp01;
  P_[1][0] = P_[0][1];
  P_[1][1] = pp11 - 2.0f * K1 * pp01 + K1 * K1 * S;
  if (P_[0][0] < 1e-6f) P_[0][0] = 1e-6f;
  if (P_[1][1] < 1e-6f) P_[1][1] = 1e-6f;

  return angle_;
}
