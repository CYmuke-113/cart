#if ENABLE_CLOSED_LOOP
#include "src/control/Config.h"
#include "src/control/WheelPI.h"
#include "src/control/MissionController.h"

// Configure before using 'g'. Distances are encoder counts, times in ms.
// 300 mm offset, half turn, box entry, signed push PWM, one revolution (ms).
const MissionConfig route = {
    CartConfig::alignTicks, CartConfig::turnTicks, CartConfig::boxTicks,
    CartConfig::pushPWM, CartConfig::pushMs
};
MissionController mission;

// Set a common ticks/s target with decimal digits followed by Enter.
unsigned long requested = 0;
float baseSpeed = 0;
WheelPI wheelL(WheelPI::Left), wheelR(WheelPI::Right);
PIDController steering(CartConfig::steerKp, 0, CartConfig::steerKd, 0);
char activeTest = 0;
float lastTrim = 0; // steering held while all sensors read white
bool entering = false;
bool readingPWM = false;
int openLoopPWM = 0;
unsigned long lostAt;
bool lineLost = false;

// Sample before braking and use actual elapsed times.
struct SpeedWindow {
    unsigned long time;
    long left, right;
    void capture(unsigned long now) {
        time = now;
        left = encoder.getLeftTicks();
        right = encoder.getRightTicks();
    }
    void printRates(const SpeedWindow& end) const {
        const float scale = 1000.0f / (end.time - time);
        Serial.print(','); Serial.print((end.left - left) * scale, 1);
        Serial.print(','); Serial.print((end.right - right) * scale, 1);
    }
};
SpeedWindow windows[3];
uint8_t captured = 0;
unsigned long testStart, lastSpeed, lastSteer;

void stopTest(const __FlashStringHelper* reason) {
    brake();
    pushMotor.brake();
    activeTest = 0;
    steering.reset();
    lastTrim = 0;
    Serial.println(reason);
}

// Step tests bypass steering and position sync, keeping the same wheel PI.
unsigned long stepReport, brakeStart;
bool observingBrake;

void stepField(long value) {
    Serial.print(',');
    Serial.print(value);
}

void logStep(unsigned long elapsed, unsigned long dt) {
    Serial.print(elapsed);
    stepField(dt);
    stepField(wheelL.sampleTicks()); stepField(wheelR.sampleTicks());
    stepField(wheelL.target); stepField(wheelR.target);
    stepField(round(wheelL.raw)); stepField(round(wheelR.raw));
    stepField(round(wheelL.measured)); stepField(round(wheelR.measured));
    stepField(round(wheelL.ff)); stepField(round(wheelR.ff));
    stepField(round(wheelL.proportional)); stepField(round(wheelR.proportional));
    stepField(round(wheelL.integralPWM())); stepField(round(wheelR.integralPWM()));
    stepField(wheelL.pwm); stepField(wheelR.pwm);
    stepField(observingBrake);
    Serial.println();
}

void runStepTest(unsigned long now) {
    using namespace CartConfig;
    const unsigned long elapsed = now - testStart;
    const StepPoint* steps = activeTest == 'r' ? straightSteps : differentialSteps;
    const size_t count = activeTest == 'r' ? sizeof(straightSteps)/sizeof(StepPoint)
                                          : sizeof(differentialSteps)/sizeof(StepPoint);
    size_t i = 0;
    while (i < count && elapsed >= steps[i].untilMs) ++i;
    if (i == count && !observingBrake) {
        brake();
        brakeStart = now;
        observingBrake = true;
        // Keep the speed filter running, clear only the drive commands.
        wheelL.target = wheelR.target = 0;
        wheelL.ff = wheelR.ff = wheelL.proportional = wheelR.proportional = 0;
        wheelL.pwm = wheelR.pwm = 0;
        stepReport = now - stepReportMs;
    }
    const unsigned long dt = now - lastSpeed;
    if (dt < speedMs) return;
    lastSpeed = now;
    const long l = encoder.getLeftTicks(), r = encoder.getRightTicks();
    if (dt > 100) {
        stopTest(F("Step timing fault"));
        return;
    }
    if (observingBrake) {
        wheelL.measure(l, dt);
        wheelR.measure(r, dt);
    } else {
        if (wheelL.target != steps[i].left || wheelR.target != steps[i].right)
            stepReport = now - stepReportMs;
        wheelL.target = steps[i].left;
        wheelR.target = steps[i].right;
        if (!wheelL.sample(l, now, dt, 0) || !wheelR.sample(r, now, dt, 0)) {
            stopTest(F("Check encoder direction or stall"));
            return;
        }
        setSpeed(wheelL.pwm, wheelR.pwm);
    }
    if (now - stepReport >= stepReportMs) {
        stepReport = now;
        logStep(elapsed, dt);
    }
    if (observingBrake && now - brakeStart >= brakeObserveMs) stopTest(F("DONE"));
}

void runClosedLoop(const LineReading& line, unsigned long now) {
    static unsigned long report = 0;
    char cmd = Serial.available() ? Serial.read() : 0;
    if (cmd == 'x') {
        readingPWM = false;
        entering = false;
        stopTest(F("STOP"));
        return;
    }
    if (!activeTest) {
        // c<PWM> + Enter: one calibration, leaving the closed-loop target intact.
        if (readingPWM) {
            if (!cmd) return;
            if (cmd >= '0' && cmd <= '9') {
                if (requested < 1000) requested = requested * 10 + cmd - '0';
                return;
            }
            if (cmd != '\n' && cmd != '\r') {
                requested = 1000; // reject malformed input at end of line
                return;
            }
            readingPWM = false;
            if (requested < CartConfig::minCalibrationPWM || requested > CartConfig::maxPWM) {
                Serial.println(F("Invalid calibration PWM"));
                return;
            }
            openLoopPWM = requested;
            cmd = 'c';
        } else if (cmd == 'c' && !entering) {
            readingPWM = true;
            requested = 0;
            return;
        }
        if (cmd >= '0' && cmd <= '9') {
            if (!entering) requested = 0;
            entering = true;
            if (requested < 100000UL) requested = requested * 10 + cmd - '0';
        } else if (entering && (cmd == '\n' || cmd == '\r')) {
            entering = false;
            baseSpeed = requested >= 10 && requested <= 30000 ? requested : 0;
            Serial.print(F("ticks/s=")); Serial.println(baseSpeed, 0);
        } else if (cmd == 'p' && !entering) {
            if (!route.dispenserReady()) {
                Serial.println(F("Set pushPWM and pushMs first"));
                return;
            }
            brake();
            activeTest = 'p';
            testStart = now;
            pushMotor.setSpeed(route.pushPWM);
        } else if (cmd == 'c' || cmd == 's' || cmd == 'f' || cmd == 'm' || cmd == 'g' || cmd == 't' || cmd == 'r' || cmd == 'd') {
            const bool stepTest = cmd == 'r' || cmd == 'd';
            if (entering || (!stepTest && cmd != 'm' && cmd != 'c' && baseSpeed == 0)) {
                Serial.println(F("Send ticks/s + Enter first"));
                return;
            }
            if (cmd == 't' && route.turnTicks <= 0) {
                Serial.println(F("Set turnTicks first"));
                return;
            }
            if (cmd == 'g' && (line.levels != 0 || !mission.start(now, route))) {
                Serial.println(F("Check route calibration and start line"));
                return;
            }
            if (cmd == 'f' && (!line.lineFound || line.levels == 0)) {
                Serial.println(F("Start f on a normal line"));
                return;
            }
            if (cmd != 'c') openLoopPWM = cmd == 'm' ? CartConfig::measurePWM : 0;
            captured = 0;
            lineLost = false;
            activeTest = cmd;
            steering.reset();
            lastTrim = 0;
            encoder.reset();
            wheelL.reset(0, now);
            wheelR.reset(0, now);
            testStart = lastSpeed = now;
            lastSteer = now - CartConfig::steerMs;
            if (stepTest) {
                observingBrake = false;
                Serial.println(F("ms,dt,L,R,targetL,targetR,rawL,rawR,vL,vR,ffL,ffR,pL,pR,iL,iR,pwmL,pwmR,brake"));
                return;
            }
            Serial.println(F("ms,L,R,bits,targetL,targetR,vL,vR,pwmL,pwmR"));
        }
    }
    if (activeTest) {
        if (activeTest == 'r' || activeTest == 'd') {
            runStepTest(now);
            return;
        }
        if (activeTest == 'p') {
            if (now - testStart >= route.pushMs) stopTest(F("Push pulse complete"));
            return;
        }
        bool follow = activeTest == 'f';
        bool pivot = activeTest == 't';
        if (activeTest == 'g') {
            using M = MissionController;
            const M::State old = mission.state;
            const long l = encoder.getLeftTicks(), r = encoder.getRightTicks();
            mission.update(now, l, r, line.levels, route);
            const M::State state = mission.state;
            if (state == M::Fault || state == M::Done) {
                stopTest(state == M::Done ? F("FINISH") : F("Route fault"));
                return;
            }
            follow = mission.following();
            pivot = state == M::Turn;
            const bool moving = follow || pivot || state == M::Box;
            if (old != state) {
                Serial.print(F("state=")); Serial.print(int(state));
                Serial.print(F(" outbound=")); Serial.print(mission.outbound);
                Serial.print(F(" drops=")); Serial.println(mission.drops);
                if (state == M::Push) pushMotor.setSpeed(route.pushPWM);
                else pushMotor.brake();
                if (!moving) brake();
                if (moving && old != M::Back) {
                    wheelL.reset(pivot ? -l : l, now);
                    wheelR.reset(r, now);
                    lastSpeed = now;
                }
                steering.reset();
                lastTrim = 0;
                lastSteer = now - CartConfig::steerMs;
            }
            if (!moving) return;
        }
        if (activeTest == 't') {
            const long travel = (encoder.getRightTicks() - encoder.getLeftTicks()) / 2;
            if (travel >= route.turnTicks) {
                stopTest(F("Turn complete"));
                Serial.print(F("travel=")); Serial.println(travel);
                return;
            }
        }
        const unsigned long elapsed = now - testStart;
        if (activeTest == 'c') {
            if (now - lastSpeed > 100) {
                stopTest(F("Calibration timing fault"));
                return;
            }
            if (elapsed >= CartConfig::calibrationMs - (2 - captured) * CartConfig::windowMs) {
                windows[captured++].capture(now);
                if (captured == 3) {
                    stopTest(F("DONE"));
                    Serial.println(F("CAL,pwm,L1,R1,L2,R2"));
                    Serial.print(F("CAL,")); Serial.print(openLoopPWM);
                    windows[0].printRates(windows[1]);
                    windows[1].printRates(windows[2]);
                    Serial.println();
                    return;
                }
            }
        } else if (activeTest != 'g' && elapsed >= (activeTest == 'm' ? CartConfig::measureMs : CartConfig::testMs)) {
            stopTest(F("DONE"));
            return;
        }
        if (activeTest == 'f') {
            if (!line.lineFound && !lineLost) lostAt = now;
            lineLost = !line.lineFound;
            if (line.levels == 0 || (lineLost && now - lostAt >= CartConfig::lostLineMs)) {
                stopTest(F("Lost line or cross"));
                return;
            }
        }
        if (now - lastSteer >= CartConfig::steerMs) {
            lastSteer = now;
            if (line.levels == 0) steering.reset();
            float trim = 0;
            if (follow && line.levels != 0) {
                // All white: keep turning the way we last turned to find the line again.
                trim = line.lineFound ? steering.update(line.error, now) : lastTrim;
            }
            trim = constrain(trim, -CartConfig::trimLimit, CartConfig::trimLimit);
            if (follow && line.lineFound && line.levels != 0) lastTrim = trim;
            if (activeTest == 's' && CartConfig::enablePositionSync) {
                // Both counts were reset on start. Positive lead means left is ahead.
                const long lead = encoder.getLeftTicks() - encoder.getRightTicks();
                const float limit = baseSpeed * CartConfig::syncLimit;
                const float correction = constrain(CartConfig::syncKp * lead, -limit, limit);
                wheelL.target = baseSpeed - correction;
                wheelR.target = baseSpeed + correction;
            } else {
                wheelL.target = openLoopPWM ? 0 : baseSpeed * (1 - trim / CartConfig::trimScale);
                wheelR.target = openLoopPWM ? 0 : baseSpeed * (1 + trim / CartConfig::trimScale);
            }
        }
        unsigned long dt = now - lastSpeed;
        if (dt >= CartConfig::speedMs) {
            lastSpeed = now;
            if (dt > 100 || !wheelL.sample((pivot ? -1L : 1L) * encoder.getLeftTicks(), now, dt, openLoopPWM)
                || !wheelR.sample(encoder.getRightTicks(), now, dt, openLoopPWM)) {
                stopTest(F("Check timing, encoder direction or stall"));
                return;
            }
            setSpeed(pivot ? -wheelL.pwm : wheelL.pwm, wheelR.pwm);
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
