#pragma once
#include <Arduino.h>

struct MissionConfig {
    long alignTicks;   // sensor to outlet, approx. 300 mm
    long turnTicks;    // magnitude per wheel for a pivot through 180 degrees
    long boxTicks;     // S0 to final stop
    int pushPWM;
    unsigned long pushMs; // loaded duration of one crank revolution
    bool dispenserReady() const;
    bool valid() const;
};

class MissionController {
public:
    enum State { Idle, Out, BeforeTurn, Turn, AfterTurn, Back, Align,
                 Settle, Push, Pause, Box, Done, Fault };
    State state = Idle;
    uint8_t outbound = 0, drops = 0;
    bool start(unsigned long now, const MissionConfig& config);
    void update(unsigned long now, long left, long right, uint8_t bits,
                const MissionConfig& config);
    bool following() const { return state == Out || state == Back || state == Align; }
private:
    unsigned long started, since, changed, lostSince;
    long origin;
    bool black, armed, lost;
    void enter(State next, unsigned long now, long position);
};
