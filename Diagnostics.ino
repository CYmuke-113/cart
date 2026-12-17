// 串口诊断：每 250ms 打印一次循迹状态；编码器开关打开时，同时打印左右轮计数。
void printDiagnostics(const LineReading& reading, unsigned long now) {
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
