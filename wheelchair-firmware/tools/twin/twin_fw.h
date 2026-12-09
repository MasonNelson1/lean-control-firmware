#pragma once
// The firmware side of the twin (twin_fw.cpp includes src/main.cpp unchanged).
#include <cstdint>
#include <string>

namespace twinfw
{
// What the firmware sent one VESC on a control tick (decoded from its CAN frame).
struct Command
{
    enum Kind { Rpm, Brake, Current, Duty } kind = Current;
    float value = 0.0f; // wheel RPM (Rpm), amps (Brake, Current), duty (Duty)
    int32_t erpm = 0;   // the integer ERPM actually sent (Rpm)
    bool fresh = false; // a frame for this VESC went out this tick
};

// Firmware internals after a tick, for logs and plots (same meaning as the SD log columns).
struct Internals
{
    float speed = 0, turn = 0, targetL = 0, targetR = 0, sentL = 0, sentR = 0, pivot = 0, brakeLevel = 0;
    float copX = 0, copY = 0, copDx = 0, copDy = 0;
    bool stopped = true, guardL = false, guardR = false, seated = false;
    int mode = 2;
};

// setup() with a blank EEPROM (a first boot), then the speed knob at knobMS.
void boot(float knobMS);
// A setting by short name (see twin_fw.cpp), registry id, or its display name.
// Returns "" or what went wrong.
std::string set(const std::string &name, const std::string &value);
bool get(const std::string &name, float &out);
// 0 LEAN, 1 REMOTE, 2 DISARM, 3 ASSIST.
void setMode(int mode, uint32_t now);
// A short CAL press with the seat reading raw (F, B, L, R).
void calibrate(uint32_t now, const int raw[4]);
// A STATUS_1 frame from one VESC (0 left, 1 right): wheel RPM, motor current, duty.
void vescStatus(int side, float wheelRpm, float current, float duty, uint32_t now);
// The VESC IMUs' turn rate (rad/s, positive = left), throttled to 20 Hz inside.
void imuYaw(float leftTurnRadS, uint32_t now);
// One control tick (main.cpp updateDrive) with the seat reading raw.
void tick(uint32_t now, const int raw[4], Command out[2], Internals *in);
// The seat counts whose firmware CoP is (x, y) inches with `load` counts on the plate.
bool rawForCop(float x, float y, float load, int raw[4]);

float erpmPerWheelRpm();
float wheelCircumference();
uint32_t controlPeriodMs();
} // namespace twinfw
