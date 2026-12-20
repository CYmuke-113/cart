#if ENABLE_CLOSED_LOOP
#include "src/control/WheelPI.h"

// Set a common ticks/s target with decimal digits followed by Enter.
unsigned long requested = 0;
float baseSpeed = 0;
WheelPI wheelL, wheelR;
PIDController steering(24, 0, 0.12f, 0);
char activeTest = 0;
bool entering = false;
unsigned long testStart, lastSpeed, lastSteer;

void stopTest(const __FlashStringHelper* reason) {
    brake();
    activeTest = 0;
    steering.reset();
    Serial.println(reason);
}

void runClosedLoop(const LineReading& line, unsigned long now) {
    static unsigned long report = 0;
    char cmd = Serial.available() ? Serial.read() : 0;
    if (cmd == 'x') {
        entering = false;
        stopTest(F("STOP"));
        return;
    }
    if (!activeTest) {
        if (cmd >= '0' && cmd <= '9') {
            if (!entering) requested = 0;
            entering = true;
            if (requested < 100000UL) requested = requested * 10 + cmd - '0';
        } else if (entering && (cmd == '\n' || cmd == '\r')) {
            entering = false;
            baseSpeed = requested >= 10 && requested <= 30000 ? requested : 0;
            Serial.print(F("ticks/s=")); Serial.println(baseSpeed, 0);
        } else if (cmd == 's' || cmd == 'f' || cmd == 'm') {
            if (entering || (cmd != 'm' && baseSpeed == 0)) {
                Serial.println(F("Send ticks/s + Enter first"));
                return;
            }
            activeTest = cmd;
            encoder.reset();
            wheelL.reset(0, now);
            wheelR.reset(0, now);
            testStart = lastSpeed = now;
            lastSteer = now - 20;
            Serial.println(F("ms,L,R,bits,targetL,targetR,vL,vR,pwmL,pwmR"));
        }
    }
    if (activeTest) {
        if (now - testStart >= (activeTest == 'f' ? 5000UL : 2000UL)) {
            stopTest(F("DONE"));
            return;
        }
        if (activeTest == 'f' && (!line.lineFound || line.levels == 0)) {
            stopTest(F("Lost line or cross"));
            return;
        }
        if (now - lastSteer >= 20) {
            lastSteer = now;
            float trim = activeTest == 'f' ? steering.update(line.error, now) : 0;
            trim = constrain(trim, -140.0f, 140.0f);
            wheelL.target = activeTest == 'm' ? 0 : baseSpeed * (1 - trim / 250);
            wheelR.target = activeTest == 'm' ? 0 : baseSpeed * (1 + trim / 250);
        }
        unsigned long dt = now - lastSpeed;
        if (dt >= 10) {
            lastSpeed = now;
            if (dt > 100 || !wheelL.sample(encoder.getLeftTicks(), now, dt, activeTest == 'm')
                || !wheelR.sample(encoder.getRightTicks(), now, dt, activeTest == 'm')) {
                stopTest(F("Check timing, encoder direction or stall"));
                return;
            }
            setSpeed(wheelL.pwm, wheelR.pwm);
        }
    }
    if (now - report >= (activeTest ? 100UL : 500UL)) {
        report = now;
        if (activeTest) {
            Serial.print(now - testStart); Serial.print(',');
        } else Serial.print(F("idle L="));
        Serial.print(encoder.getLeftTicks());
        if (activeTest) Serial.print(','); else Serial.print(F(" R="));
        Serial.print(encoder.getRightTicks());
        Serial.print(',');
        for (int i = 3; i >= 0; --i) Serial.print(bitRead(line.levels, i));
        if (activeTest) {
            Serial.print(','); Serial.print(wheelL.target, 0);
            Serial.print(','); Serial.print(wheelR.target, 0);
            Serial.print(','); Serial.print(wheelL.measured, 0);
            Serial.print(','); Serial.print(wheelR.measured, 0);
            Serial.print(','); Serial.print(wheelL.pwm);
            Serial.print(','); Serial.print(wheelR.pwm);
        }
        Serial.println();
    }
}
#endif
