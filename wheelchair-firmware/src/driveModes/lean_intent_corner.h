#pragma once

// One tick of the corner-layout lean command with the rider intent estimator on
// (lean_intent.h). Pure: LeanDriveMode::intentCornerCommand calls it on the chair,
// tools/intent_replay.cpp calls it on SD logs, and a simulator (the chair twin)
// can call it with its own rider model, so all three run the same code.
//
// Order: take the predicted thrown body off the measured CoP offsets (through the
// safety rule), hold a braking back lean, move the forward neutral forward in a far
// side lean, the usual corner math and forward curve, the back lean's own reach
// and straight line, then the standstill gate.

#include "lean_layout.h"
#include "../lean_intent.h"
#include <cmath>

namespace intent
{
// dx, dy: the measured CoP offsets from the calibrated neutral, inches (x right,
// y forward). neutral: that neutral, plate inches. zone/reach: as for
// lean::cornerCommand. speedExponent/turnExponent: the response curves
// (lean::responseExponent). forwardLeanIn receives the forward offset the command
// used (corrected), for the pivot drift.
inline lean::Command cornerStep(Estimator &estimator, float dt, float dx, float dy, const Motion &motion,
                                lean::Point neutral, const lean::NeutralZone &zone, const lean::Reach &reach,
                                float speedExponent, float turnExponent, float &forwardLeanIn)
{
    float cx = dx, cy = dy;
    estimator.correct(dt, dx, dy, motion, zone.xDeadzone, zone.yDeadzone, cx, cy);
    cy = estimator.holdBack(dt, cy, zone.yDeadzone, motion);
    const lean::Point steerFrom{neutral.x + cx, neutral.y + cy};
    forwardLeanIn = cy;
    lean::NeutralZone z = zone;
    z.yForward += estimator.sideForwardShift(cx, motion.valid ? motion.speedMS : 0.0f);
    const auto raw = lean::cornerCommand(steerFrom, z, reach);
    // No reverse flip (lean::CornerReverseFlipEnabled is false; -1e9 never trips).
    lean::Command command = lean::shapeCommand(raw, 0.0f, speedExponent, turnExponent, -1.0e9f);
    if (raw.speed < 0.0f)
        command.speed = estimator.backCommand((z.yBack - steerFrom.y) - z.yDeadzone, z.yDeadzone);
    estimator.gate(command.speed, command.turn, static_cast<uint32_t>(std::lround(dt * 1000.0f)), motion);
    return command;
}
} // namespace intent
