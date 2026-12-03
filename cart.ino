#include "Pins.h"
#include "src/hardware/Encoder.h"
#include "src/hardware/LineSensor.h"
#include "src/hardware/Motor.h"

// 确认投放电机已改接 D11/D10/D12、编码器已接 D2/D3 后改为 1。
#define ENABLE_ENCODER_DIAGNOSTICS 0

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
    // 只读诊断：移动探头观察黑白状态。上传前仍需核对实际接线。
    static unsigned long lastReportMs = 0;
    unsigned long now = millis();
    if (now - lastReportMs < 250) {
        return;
    }
    lastReportMs = now;

    LineReading reading = lineSensor.read();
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
