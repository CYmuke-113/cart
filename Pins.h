#ifndef CART_PINS_H
#define CART_PINS_H

#include <Arduino.h>

// 两个驱动轮
constexpr uint8_t EN_L = 5;
constexpr uint8_t IN1_L = 8;
constexpr uint8_t IN2_L = 4;

constexpr uint8_t EN_R = 6;
constexpr uint8_t IN1_R = 9;
constexpr uint8_t IN2_R = 7;

// 投放电机：D2、D3 留给编码器 A 相中断
constexpr uint8_t EN_P = 11;
constexpr uint8_t IN1_P = 10;
constexpr uint8_t IN2_P = 12;

// 按小车前进方向看，从左到右为 X4、X3、X2、X1。
constexpr uint8_t X1 = A1;
constexpr uint8_t X2 = A2;
constexpr uint8_t X3 = A3;
constexpr uint8_t X4 = A4;

constexpr uint8_t ENC_L_A = 2;
constexpr uint8_t ENC_L_B = A0;
constexpr uint8_t ENC_R_A = 3;
constexpr uint8_t ENC_R_B = A5;


#endif
