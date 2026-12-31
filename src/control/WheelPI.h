#pragma once
#include <Arduino.h>
#include "Config.h"

// Targets are positive speed magnitudes. The caller handles pivot direction.
class WheelPI {
public:
    enum Side { Left, Right };
    explicit WheelPI(Side side) : side(side) {}

    float feedforward(float speed) const {
        if (speed <= 0) return 0;
        // Below the first measured point, interpolate from rest.
        int lastSpeed = 0, lastPWM = 0;
        for (const auto& point : CartConfig::wheelCurve) {
            const int nextSpeed = side == Left ? point.left : point.right;
            if (speed <= nextSpeed) {
                const float fraction = (speed - lastSpeed) / (nextSpeed - lastSpeed);
                return lastPWM + fraction * (point.pwm - lastPWM);
            }
            lastSpeed = nextSpeed;
            lastPWM = point.pwm;
        }
        return lastPWM;
    }

private:
    const Side side;
    bool starting = false;
    float integral = 0;
    float previousTarget = 0;
    unsigned long startedAt = 0;
    long progressTicks = 0;
    long previous = 0;
    unsigned long progressTime = 0;
public:
    float measured = 0;
    float target = 0;
    int pwm = 0;
    float raw = 0, ff = 0, proportional = 0;
    float integralPWM() const { return integral; }
    long sampleTicks() const { return previous; }

    void reset(long ticks, unsigned long now) {
        starting = true;
        previous = progressTicks = ticks;
        startedAt = progressTime = now;
        previousTarget = integral = measured = target = 0;
        raw = ff = proportional = 0;
        pwm = 0;
    }

    long measure(long ticks, unsigned long ms) {
        long delta = ticks - previous;
        previous = ticks;
        raw = delta * 1000.0f / ms;
        measured += CartConfig::filterAlpha * (raw - measured);
        return delta;
    }

    bool sample(long ticks, unsigned long now, unsigned long ms, int openLoopPWM) {
        long delta = measure(ticks, ms);
        // A disconnected B channel can alternate +1/-1 indefinitely.
        if (ticks - progressTicks >= CartConfig::progressTicks) {
            starting = false;
            progressTicks = ticks;
            progressTime = now;
        }
        if (delta < -1 || now - progressTime >= CartConfig::stallMs) return false;

        if (openLoopPWM > 0) {
            pwm = openLoopPWM;
            return true;
        }
        if (target <= 0) return false;
        if (previousTarget > 0 && abs(target - previousTarget) >= CartConfig::targetStepThreshold)
            integral *= CartConfig::stepIntegralKeep;
        previousTarget = target;
        const float error = target - measured;
        ff = feedforward(target);
        proportional = CartConfig::speedKp * error;
        const float base = ff + proportional;
        if (now - progressTime >= CartConfig::startMs) starting = false;
        // Do not integrate while overriding the requested output.
        if (starting && error > 0 && base + integral < CartConfig::startPWM) {
            pwm = CartConfig::startPWM;
            return true;
        }
        // Hold I during launch. Once moving, large errors still get bounded correction.
        if (now - startedAt >= CartConfig::startMs) {
            const float iError = constrain(error, -CartConfig::integralErrorLimit, CartConfig::integralErrorLimit);
            const float next = integral + CartConfig::speedKi * iError * ms / 1000.0f;
            // At either rail, only allow integration back toward the usable range.
            if ((base + next <= CartConfig::maxPWM || error < 0) &&
                (base + next >= CartConfig::minPWM || error > 0))
                integral = constrain(next, -CartConfig::integralLimit, CartConfig::integralLimit);
        }
        // Negative PWM reverses the motor briefly to brake a wheel that runs
        // faster than its target (inner wheel in a turn) instead of coasting.
        pwm = int(constrain(base + integral, CartConfig::minPWM, CartConfig::maxPWM));
        return true;
    }
};
