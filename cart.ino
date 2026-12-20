#include "Pins.h"
#include "src/control/PIDController.h"
#include "src/hardware/Encoder.h"
#include "src/hardware/LineSensor.h"
#include "src/hardware/Motor.h"

// 确认投放电机已改接 D11/D10/D12、编码器已接 D2/D3 后改为 1。
#define ENABLE_ENCODER_DIAGNOSTICS 1

// Set to 1 only for an attended, low-speed line-following test.
#define ENABLE_LINE_FOLLOW_TEST 0

#define ENABLE_MOTOR_TEST 0

// 直行测试：上电 3 秒后左右轮以相同 PWM 前进，用于检查左右轮是否一致。
#define ENABLE_STRAIGHT_TEST 0

#define ENABLE_CLOSED_LOOP 1
#if ENABLE_CLOSED_LOOP && !ENABLE_ENCODER_DIAGNOSTICS
#error "Closed loop requires encoder diagnostics"
#endif

#if (ENABLE_MOTOR_TEST + ENABLE_LINE_FOLLOW_TEST + ENABLE_STRAIGHT_TEST + ENABLE_CLOSED_LOOP) > 1
#error "Only one test mode can be enabled"
#endif

Motor leftMotor(EN_L, IN1_L, IN2_L);
Motor rightMotor(EN_R, IN1_R, IN2_R);
Motor pushMotor(EN_P, IN1_P, IN2_P);
#if ENABLE_ENCODER_DIAGNOSTICS
Encoder encoder(ENC_L_A, ENC_L_B, ENC_R_A, ENC_R_B, false, true);
#endif

LineSensor lineSensor(X1, X2, X3, X4);

void setSpeed(int left, int right) {
    leftMotor.setSpeed(left);
    rightMotor.setSpeed(right);
}

void brake() {
    leftMotor.brake();
    rightMotor.brake();
}

void setup() {
    Serial.begin(115200);

    leftMotor.init();
    rightMotor.init();
    pushMotor.init();

    lineSensor.init();

#if ENABLE_ENCODER_DIAGNOSTICS
    encoder.init();
#endif

#if ENABLE_MOTOR_TEST
    runMotorTest();
#endif
}

void loop() {
    unsigned long now = millis();
    LineReading reading = lineSensor.read();

#if ENABLE_LINE_FOLLOW_TEST
    followLine(reading, now);
#endif

#if ENABLE_STRAIGHT_TEST
    runStraight(now);
#endif

#if ENABLE_CLOSED_LOOP
    runClosedLoop(reading, now);
#else
    printDiagnostics(reading, now);
#endif
}
