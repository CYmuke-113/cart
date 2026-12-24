#pragma once
#include <Arduino.h>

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
        if (ticks - progressTicks >= 3) {
            progressTicks = ticks;
            progressTime = now;
        }
        if (delta < -1 || now - progressTime >= 350) return false;
        float raw = delta * 1000.0f / ms;
        measured += 0.4f * (raw - measured);

        if (measureOnly) {
            pwm = 150;
            return true;
        }
        if (target <= 0) return false;
        const float error = (target - measured) / target;
        // Feedforward scales with target: ~90 PWM at 500 ticks/s.
        const float base = 0.18f * target + 45 * error;
        const float next = integral + 110.0f * error * ms / 1000;
        if ((base + next <= 165 || error < 0) && (base + next >= 0 || error > 0))
            integral = constrain(next, -80.0f, 80.0f);
        pwm = constrain(int(base + integral), 0, 165);
        return true;
    }
};
