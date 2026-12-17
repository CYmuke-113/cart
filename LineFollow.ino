// 循迹控制。由 cart.ino 里的 ENABLE_LINE_FOLLOW_TEST 开关控制是否编译。
#if ENABLE_LINE_FOLLOW_TEST

constexpr int BASE_SPEED = 110;
constexpr int MAX_TEST_SPEED = 180;
constexpr unsigned long CONTROL_INTERVAL_MS = 10;
PIDController linePid(14.0f, 0.0f, 0.0f, 10.0f);

void followLine(const LineReading& reading, unsigned long now) {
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
}

#endif
