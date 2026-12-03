#include "LineSensor.h"

LineSensor::LineSensor(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4)
    : pins_{x1, x2, x3, x4} {}

void LineSensor::init() {
    for (uint8_t i = 0; i < 4; ++i) {
        pinMode(pins_[i], INPUT);
    }
}

LineReading LineSensor::read() const {
    // X1 在最右，X4 在最左；黑线偏左时误差为正。
    const int8_t weights[4] = {-6, -1, 1, 6};
    LineReading result = {0, false, 0.0f};
    int16_t weightedSum = 0;
    uint8_t blackCount = 0;

    for (uint8_t i = 0; i < 4; ++i) {
        if (digitalRead(pins_[i]) == HIGH) {
            result.levels |= static_cast<uint8_t>(1U << i);
        } else {
            weightedSum += weights[i];
            ++blackCount;
        }
    }

    if (blackCount > 0) {
        result.lineFound = true;
        result.error = static_cast<float>(weightedSum) / blackCount;
    }

    return result;
}
