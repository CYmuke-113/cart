#include "Encoder.h"
#include <util/atomic.h>


// 静态成员变量定义
volatile long Encoder::leftTicks = 0;
volatile long Encoder::rightTicks = 0;

uint8_t Encoder::leftAPinISR = 0;
uint8_t Encoder::leftBPinISR = 0;
uint8_t Encoder::rightAPinISR = 0;
uint8_t Encoder::rightBPinISR = 0;

int8_t Encoder::leftSignISR = 1;
int8_t Encoder::rightSignISR = 1;


// 构造函数
Encoder::Encoder(
    uint8_t leftA, uint8_t leftB,
    uint8_t rightA, uint8_t rightB,
    bool invertLeft,
    bool invertRight
)
    : LEFT_A(leftA),
      LEFT_B(leftB),
      RIGHT_A(rightA),
      RIGHT_B(rightB),
      LEFT_SIGN(invertLeft ? -1 : 1),
      RIGHT_SIGN(invertRight ? -1 : 1) {}


// 初始化
void Encoder::init() {
    pinMode(LEFT_A, INPUT_PULLUP);
    pinMode(LEFT_B, INPUT_PULLUP);

    pinMode(RIGHT_A, INPUT_PULLUP);
    pinMode(RIGHT_B, INPUT_PULLUP);

    // 设置中断服务程序需要的参数
    leftAPinISR = LEFT_A;
    leftBPinISR = LEFT_B;

    rightAPinISR = RIGHT_A;
    rightBPinISR = RIGHT_B;

    leftSignISR = LEFT_SIGN;
    rightSignISR = RIGHT_SIGN;

    reset();

    // A 相发生任意边沿变化时触发中断
    attachInterrupt(
        digitalPinToInterrupt(LEFT_A),
        leftISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(RIGHT_A),
        rightISR,
        CHANGE
    );
}


// 左编码器中断服务程序
void Encoder::leftISR() {
    bool a = digitalRead(leftAPinISR);
    bool b = digitalRead(leftBPinISR);

    int8_t direction = (a == b) ? 1 : -1;

    leftTicks += direction * leftSignISR;
}


// 右编码器中断服务程序
void Encoder::rightISR() {
    bool a = digitalRead(rightAPinISR);
    bool b = digitalRead(rightBPinISR);

    int8_t direction = (a == b) ? 1 : -1;

    rightTicks += direction * rightSignISR;
}


// 获取左轮累计脉冲
long Encoder::getLeftTicks() const {
    long result;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        result = leftTicks;
    }

    return result;
}


// 获取右轮累计脉冲
long Encoder::getRightTicks() const {
    long result;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        result = rightTicks;
    }

    return result;
}


// 获取小车中心累计行驶距离
float Encoder::getDistance(
    float wheelDiameterMm,
    float leftTicksPerRev,
    float rightTicksPerRev
) const {
    if (wheelDiameterMm <= 0 ||
        leftTicksPerRev <= 0 ||
        rightTicksPerRev <= 0) {
        return 0.0f;
    }

    long left, right;

    // 同时读取两个计数器，避免读取过程中发生中断
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        left = leftTicks;
        right = rightTicks;
    }

    // 计算车轮周长
    float circumference = PI * wheelDiameterMm;

    // 分别计算左右轮行驶距离
    float leftDistance =
        left * circumference / leftTicksPerRev;

    float rightDistance =
        right * circumference / rightTicksPerRev;

    // 取平均值
    return (leftDistance + rightDistance) / 2.0f;
}


// 清零编码器
void Encoder::reset() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        leftTicks = 0;
        rightTicks = 0;
    }
}
