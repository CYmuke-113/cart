#include "MissionController.h"
#include "Config.h"

bool MissionConfig::valid() const {
    return alignTicks > 0 && turnTicks > 0 && boxTicks > 0 && dispenserReady();
}

bool MissionConfig::dispenserReady() const {
    return pushPWM != 0 && pushPWM >= -255 && pushPWM <= 255 &&
        pushMs > 0 && pushMs <= 5000;
}

void MissionController::enter(State next, unsigned long now, long position) {
    state = next;
    lost = false;
    since = now;
    origin = position;
}

bool MissionController::start(unsigned long now, const MissionConfig& c) {
    if (!c.valid()) return false;
    started = changed = now;
    black = armed = lost = false;
    outbound = drops = 0;
    enter(Out, now, 0);
    return true;
}

void MissionController::update(unsigned long now, long l, long r, uint8_t bits,
                               const MissionConfig& c) {
    if (state == Idle || state == Done || state == Fault) return;
    const long pos = (l + r) / 2;
    const unsigned long age = now - since;
    if (now - started >= 90000UL || age >= 30000UL) {
        state = Fault;
        return;
    }
    if (following()) {
        // Tolerate brief all-white readings, e.g. the line passing between sensors.
        if (bits == 15) {
            if (!lost) {
                lost = true;
                lostSince = now;
            } else if (now - lostSince >= CartConfig::lostLineMs) {
                state = Fault;
                return;
            }
        } else {
            lost = false;
        }
        // Start at S0 or on the line just beyond it. Rearm on stable ordinary line.
        if ((bits == 0) != black) {
            black = bits == 0;
            changed = now;
        }
        if (!black && now - changed >= 40) armed = true;
        if (black && now - changed >= 300) { state = Fault; return; }
        if (armed && black && now - changed >= 10) {
            armed = false;
            if (state == Out) {
                if (++outbound == 4) enter(BeforeTurn, now, pos);
            } else if (state == Back) {
                enter(drops < 3 ? Align : Box, now, pos);
            } else {
                state = Fault; // unexpected second marker before alignment
            }
        }
        if (state == Align && pos - origin >= c.alignTicks) enter(Settle, now, pos);
        return;
    }
    switch (state) {
    case BeforeTurn:
        if (age >= 200) enter(Turn, now, (r - l) / 2);
        break;
    case Turn: {
        const long travel = (r - l) / 2 - origin;
        if (age >= 5000 || travel > c.turnTicks * 12 / 10) state = Fault;
        else if (travel >= c.turnTicks * 9 / 10 &&
                 (bits == 9 || bits == 11 || bits == 13))
            enter(AfterTurn, now, pos);
        break;
    }
    case AfterTurn:
        if (age >= 200) {
            armed = black = false;
            changed = now;
            enter(Back, now, pos);
        }
        break;
    case Settle: if (age >= 200) enter(Push, now, pos); break;
    case Push: if (age >= c.pushMs) enter(Pause, now, pos); break;
    case Pause:
        if (age >= 150) {
            ++drops;
            enter(Back, now, pos);
        }
        break;
    case Box:
        if (pos - origin >= c.boxTicks) state = Done;
        else if (age >= 5000) state = Fault;
        break;
    default: state = Fault;
    }
}
