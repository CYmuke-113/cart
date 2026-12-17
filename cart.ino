#include "Pins.h"
#include "src/control/PIDController.h"
#include "src/hardware/Encoder.h"
#include "src/hardware/LineSensor.h"
#include "src/hardware/Motor.h"

// 确认投放电机已改接 D11/D10/D12、编码器已接 D2/D3 后改为 1。
#define ENABLE_ENCODER_DIAGNOSTICS 0

// Set to 1 only for an attended, low-speed line-following test.
#define ENABLE_LINE_FOLLOW_TEST 0

#if ENABLE_LINE_FOLLOW_TEST
constexpr int BASE_SPEED = 110;
constexpr int MAX_TEST_SPEED = 180;
constexpr unsigned long CONTROL_INTERVAL_MS = 10;
PIDController linePid(14.0f, 0.0f, 0.0f, 10.0f);
#endif

Motor leftMotor(EN_L, IN1_L, IN2_L);
Motor rightMotor(EN_R, IN1_R, IN2_R);
Motor pushMotor(EN_P, IN1_P, IN2_P);
#if ENABLE_ENCODER_DIAGNOSTICS
Encoder encoder(ENC_L_A, ENC_L_B, ENC_R_A, ENC_R_B);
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
}

void loop() {
    unsigned long now = millis();
    LineReading reading = lineSensor.read();

#if ENABLE_LINE_FOLLOW_TEST
    static unsigned long lastControlMs = 0;
    static bool sawNormalLine = false;
    static bool stoppedAtCross = false;
    if (now - lastControlMs >= CONTROL_INTERVAL_MS) {
        lastControlMs = now;
        const bool atCross = reading.levels == 0;
        if (stoppedAtCross || (atCross && sawNormalLine)) {
            stoppedAtCross = true;
            brake();
            linePid.reset();
        } else if (!reading.lineFound || atCross) {
            // No line, or still on the starting black area: do not guess a direction.
            brake();
            linePid.reset();
        } else {
            sawNormalLine = true;
            // X1 is on the right; a negative error means turn right.
            const float correction = linePid.update(reading.error, now);
            const int left = constrain(static_cast<int>(BASE_SPEED - correction), 0, MAX_TEST_SPEED);
            const int right = constrain(static_cast<int>(BASE_SPEED + correction), 0, MAX_TEST_SPEED);
            setSpeed(left, right);
        }
    }
#endif

    // 只读诊断：移动探头观察黑白状态。上传前仍需核对实际接线。
    static unsigned long lastReportMs = 0;
    if (now - lastReportMs < 250) {
        return;
    }
    lastReportMs = now;

    Serial.print("X4..X1=");
    for (uint8_t i = 4; i > 0; --i) {
        Serial.print((reading.levels & (1U << (i - 1))) ? '1' : '0');
    }
    Serial.print(" e=");
    if (reading.lineFound) {
        Serial.print(reading.error, 2);
    } else {
        Serial.print("lost");
    }
    if (reading.levels == 0) {
        Serial.print(" cross");
    }
#if ENABLE_ENCODER_DIAGNOSTICS
    Serial.print(" L=");
    Serial.print(encoder.getLeftTicks());
    Serial.print(" R=");
    Serial.println(encoder.getRightTicks());
#else
    Serial.println();
#endif
}
