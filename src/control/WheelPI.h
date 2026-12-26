#pragma once
#include <Arduino.h>
#include "Config.h"

// All speeds in ticks/s. Positive targets only for these two forward tests.
class WheelPI {
    float integral = 0;
    long progressTicks = 0;
    long previous = 0;
    unsigned long progressTime = 0;
public:
    float measured = 0;
    float target = 0;
    int pwm = 0;

    void reset(long ticks, unsigned long now) {
        previous = progressTicks = ticks;
        progressTime = now;
        integral = measured = target = 0;
        pwm = 0;
    }

    bool sample(long ticks, unsigned long now, unsigned long ms, bool measureOnly) {
        long delta = ticks - previous;
        previous = ticks;
        // A disconnected B channel can alternate +1/-1 indefinitely.
        if (ticks - progressTicks >= CartConfig::progressTicks) {
            progressTicks = ticks;
            progressTime = now;
        }
        if (delta < -1 || now - progressTime >= CartConfig::stallMs) return false;
        float raw = delta * 1000.0f / ms;
        measured += CartConfig::filterAlpha * (raw - measured);

        if (measureOnly) {
            pwm = CartConfig::measurePWM;
            return true;
        }
        if (target <= 0) return false;
        const float error = (target - measured) / target;
        // Feedforward scales with target: PWM per tick/s.
        const float base = CartConfig::feedforward * target + CartConfig::speedKp * error;
        const float next = integral + CartConfig::speedKi * error * ms / 1000;
        if ((base + next <= CartConfig::maxPWM || error < 0) && (base + next >= CartConfig::minPWM || error > 0))
            integral = constrain(next, -CartConfig::integralLimit, CartConfig::integralLimit);
        // Negative PWM reverses the motor briefly to brake a wheel that runs
        // faster than its target (inner wheel in a turn) instead of coasting.
        pwm = constrain(int(base + integral), CartConfig::minPWM, CartConfig::maxPWM);
        return true;
    }
};
