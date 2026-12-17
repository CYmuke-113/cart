#ifndef CART_LINE_SENSOR_H
#define CART_LINE_SENSOR_H

#include <Arduino.h>

struct LineReading {
    // bit 0..3 对应 X1..X4（从右到左）；0 是黑色，1 是白色。
    uint8_t levels;
    bool lineFound;
    float error;
};

class LineSensor {
private:
    const uint8_t _pins[4];

public:
    // 参数按 X1..X4 顺序传入，即从车的右侧到左侧。
    LineSensor(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4);
    void init();
    LineReading read() const;
};

#endif
