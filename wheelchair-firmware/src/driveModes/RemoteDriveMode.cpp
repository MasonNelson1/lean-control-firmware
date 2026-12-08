#include "RemoteDriveMode.h"
#include "lean_layout.h"
#include "Arduino.h"
#include "../config/DriveSettings.h"
#include "../drive_constants.h"
#include "../telemetry/Telemetry.h"
#include <cstring>

void RemoteDriveMode::onPacketReceived(const uint8_t *buffer, size_t size)
{
    if (buffer == nullptr || size < 1)
        return;

    switch (buffer[0])
    {
    case PACKET_DRIVE:
    {
        if (size != 1 + 2 * sizeof(int16_t))
            return;

        int16_t leftInt, rightInt;
        memcpy(&leftInt, buffer + 1, sizeof(leftInt));
        memcpy(&rightInt, buffer + 1 + sizeof(leftInt), sizeof(rightInt));
        if (leftInt == INT16_MIN || rightInt == INT16_MIN)
            return;

        lastPacketMillis = millis();
        if (!softStopLatched)
        {
            requestedLeftPower = leftInt / 32767.0;
            requestedRightPower = rightInt / 32767.0;
        }
        break;
    }

    case PACKET_SOFT_STOP:
        if (size != 1)
            return;
        telemetry::Telemetry::logf("Soft stopping because of soft stop packet\n");
        softStopLatched = true;
        requestedLeftPower = 0.0f;
        requestedRightPower = 0.0f;
        lastPacketMillis = millis(); // needed so it doesn't think it disconnected
        break;

    case PACKET_SOFT_STOP_CLEAR:
        if (size != 1)
            return;
        telemetry::Telemetry::logf("Clearing soft stop\n");
        softStopLatched = false;
        lastPacketMillis = millis(); // needed so it doesn't think it disconnected
        break;
    }
}

MotorTargets RemoteDriveMode::getTargets()
{
    const bool timedOut = millis() - lastPacketMillis >= settings::controllerTimeout.get();
    telemetry.stopped = timedOut || softStopLatched;
    if (timedOut)
    {
        requestedLeftPower = 0.0;
        requestedRightPower = 0.0;
    }

    return {static_cast<float>(requestedLeftPower), static_cast<float>(requestedRightPower)};
}

void RemoteDriveMode::updateResponseCurve()
{
    const auto &speedKnee = settings::leanForewardBackResponse.get();
    const auto &turnKnee = settings::leanSideToSideResponse.get();
    speedResponseExponent = lean::responseExponent(speedKnee[0], speedKnee[1]);
    turnResponseExponent = lean::responseExponent(turnKnee[0], turnKnee[1]);
}

MotorTargets RemoteDriveMode::getShapedTargets(float rollingFraction)
{
    const MotorTargets wheels = getTargets();
    // The handset already mixes and clips its axes. Recover the mean and half
    // difference of the transmitted wheels, preserving the steering sign.
    const lean::Command command = lean::applyResponseCurves(
        {0.5f * (wheels.left + wheels.right), 0.5f * (wheels.left - wheels.right)},
        speedResponseExponent, turnResponseExponent);
    const float turn = command.turn * lean::turnAuthority(lean::turnAuthorityFade(rollingFraction)) *
                       lean::TurnReferenceKnobFraction;
    // Wheel-target shaping applies the speed cap proportionally after mixing.
    return {common::CONTROLLER_MAX_SPEED * (command.speed + turn),
            common::CONTROLLER_MAX_SPEED * (command.speed - turn)};
}

void RemoteDriveMode::reset()
{
    // Discard the previous drive command while preserving any latched soft stop.
    telemetry.stopped = true;
    lastPacketMillis = 0;
    requestedLeftPower = 0.0;
    requestedRightPower = 0.0;
}
