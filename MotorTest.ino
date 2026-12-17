// 驱动电机测试程序。由 cart.ino 中的 ENABLE_MOTOR_TEST 开关控制是否编译。
#if ENABLE_MOTOR_TEST

constexpr int TEST_SPEED = 120;

void testMotor(const char* name, Motor& motor, int speed) {
    Serial.println(name);
    motor.setSpeed(speed);
    delay(1000);
    motor.brake();
    delay(1000);
}

void runMotorTest() {
    Serial.println("Motor test starts in 3s");
    delay(3000);

    testMotor("left forward", leftMotor, TEST_SPEED);
    testMotor("left backward", leftMotor, -TEST_SPEED);
    testMotor("right forward", rightMotor, TEST_SPEED);
    testMotor("right backward", rightMotor, -TEST_SPEED);

    Serial.println("Motor test done");
}

#endif