#ifndef CART_PID_CONTROLLER_H
#define CART_PID_CONTROLLER_H

#include <Arduino.h>

class PIDController {
public:
    PIDController(float kp, float ki, float kd, float integralLimit);
    float update(float error, unsigned long nowMs);
    void reset();

private:
    const float kp_, ki_, kd_, integralLimit_;
    float integral_;
    float previousError_;
    unsigned long previousMs_;
    bool hasPrevious_;
};

#endif
