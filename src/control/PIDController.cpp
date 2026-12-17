#include "PIDController.h"

PIDController::PIDController(float kp, float ki, float kd, float integralLimit)
    : kp_(kp), ki_(ki), kd_(kd), integralLimit_(integralLimit),
      integral_(0.0f), previousError_(0.0f), previousMs_(0), hasPrevious_(false) {}

float PIDController::update(float error, unsigned long nowMs) {
    float derivative = 0.0f;
    if (hasPrevious_) {
        const unsigned long elapsedMs = nowMs - previousMs_;
        if (elapsedMs > 0) {
            const float dt = elapsedMs / 1000.0f;
            integral_ = constrain(integral_ + error * dt, -integralLimit_, integralLimit_);
            derivative = (error - previousError_) / dt;
        }
    }
    previousError_ = error;
    previousMs_ = nowMs;
    hasPrevious_ = true;
    return kp_ * error + ki_ * integral_ + kd_ * derivative;
}

void PIDController::reset() {
    integral_ = 0.0f;
    previousError_ = 0.0f;
    previousMs_ = 0;
    hasPrevious_ = false;
}
