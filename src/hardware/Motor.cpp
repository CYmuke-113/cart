#include "Motor.h"

Motor::Motor(uint8_t en, uint8_t in1, uint8_t in2)
    : EN(en), IN1(in1), IN2(in2), speed(0) {}

void Motor::init() {
    pinMode(EN, OUTPUT);
    digitalWrite(EN, LOW);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    setSpeed(0);
}

void Motor::setSpeed(int s) {
    s = constrain(s, -255, 255);

    // 改变方向之前先关闭驱动通道。
    digitalWrite(EN, LOW);

    if (s > 0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    } else if (s < 0) {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    } else {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, LOW);
    }

    analogWrite(EN, abs(s));
    speed = s;
}

void Motor::brake() {
    digitalWrite(EN, LOW);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(EN, HIGH);
    speed = 0;
}

int Motor::getSpeed() const {
    return speed;
}
