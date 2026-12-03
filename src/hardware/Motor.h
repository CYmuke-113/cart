#ifndef CART_MOTOR_H
#define CART_MOTOR_H

#include <Arduino.h>

class Motor {
private:
    const uint8_t EN, IN1, IN2;
    int speed;

public:
    Motor(uint8_t en, uint8_t in1, uint8_t in2);
    void init();
    void setSpeed(int s);
    void brake();
    int getSpeed() const;
};

#endif
