// 直行测试。由 cart.ino 中的 ENABLE_STRAIGHT_TEST 开关控制是否编译。
#if ENABLE_STRAIGHT_TEST

constexpr int STRAIGHT_SPEED = 120;
constexpr unsigned long START_DELAY_MS = 3000;

void runStraight(unsigned long now) {
    static bool started = false;
    if (!started && now >= START_DELAY_MS) {
        setSpeed(STRAIGHT_SPEED, STRAIGHT_SPEED);
        started = true;
    }
}

#endif
