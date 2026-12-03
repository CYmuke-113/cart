#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>

class Encoder {
private:
    // 编码器引脚
    const uint8_t LEFT_A, LEFT_B;
    const uint8_t RIGHT_A, RIGHT_B;

    // 方向修正系数
    const int8_t LEFT_SIGN, RIGHT_SIGN;

    // 累计脉冲数
    static volatile long leftTicks;
    static volatile long rightTicks;

    // 中断服务程序需要使用的引脚
    static uint8_t leftAPinISR;
    static uint8_t leftBPinISR;
    static uint8_t rightAPinISR;
    static uint8_t rightBPinISR;

    static int8_t leftSignISR;
    static int8_t rightSignISR;

    // 中断服务函数
    static void leftISR();
    static void rightISR();

public:
    // 构造函数
    Encoder(
        uint8_t leftA, uint8_t leftB,
        uint8_t rightA, uint8_t rightB,
        bool invertLeft = false,
        bool invertRight = false
    );

    // 初始化
    void init();

    // 获取累计脉冲
    long getLeftTicks() const;
    long getRightTicks() const;

    // 获取小车中心累计行驶距离（mm）
    float getDistance(
        float wheelDiameterMm,
        float leftTicksPerRev,
        float rightTicksPerRev
    ) const;

    // 清零计数
    void reset();
};

#endif
