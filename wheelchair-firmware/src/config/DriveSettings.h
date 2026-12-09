#pragma once

#include "Protocol.h"
#include "../common.h"
#include "../driveModes/lean_layout.h"
#include "../bench_test.h"
#include "../brake_lean_comp.h"

namespace settings
{

    /**
     * Wheelchair-specific declarations built on the generic config framework.
     * Read current RAM values with get(). Add fields here for shared access, or
     * declare them in their owning subsystem and register with registry().
     *
     * IDs, defaults, groups, descriptions, and bounds live in DriveSettings.cpp.
     * See docs/CONFIGURATION.md for examples of extending the schema.
     */
    config::Registry &registry();
    extern config::Persistence persistence;
    extern config::Protocol protocol;

    extern config::EnumField<common::mode, 4> defaultMode;
    extern config::ConfigField<float> deadband;
    extern config::ConfigField<float> frontGain, rearGain, leftGain, rightGain; // plus layout only

    // Which seat sensor layout the lean math assumes (lean_layout.h).
    extern config::EnumField<lean::SensorLayout, 2> sensorLayout;
    // Corner layout: rider-facing tuning, in inches of centre-of-pressure travel.
    extern config::ConfigField<float> cornerDeadzone, reachForward, reachBack, reachLeft, reachRight, passiveMargin;
    // Corner layout: CoP inches taken off per m/s² of measured deceleration
    // (brake_lean_comp.h). 0 = off.
    extern config::ConfigField<float> brakeLeanComp;
    // Corner layout: fraction of the turn taken away at full braking
    // (brake_lean_comp.h, braking turn fade). 0 = off.
    extern config::ConfigField<float> brakeTurnFade;
    // Corner layout: per-channel empty-plate baseline (raw counts) and force gain.
    extern config::ConfigField<uint16_t> emptyPlateF, emptyPlateB, emptyPlateL, emptyPlateR;
    extern config::ConfigField<float> cornerGainF, cornerGainB, cornerGainL, cornerGainR;
    extern config::ProfileField<2> leanForewardBackResponse;
    extern config::ProfileField<2> leanSideToSideResponse;
    extern config::ProfileField<2> assistResponse;
    extern config::ProfileField<6> leanTurnMix;
    extern config::ConfigField<float> assistMaxBoostAmps, assistSlowdownRPM, assistSlowdownBoostFraction;

    extern config::ConfigField<unsigned long> controllerTimeout;
    extern config::ConfigField<uint32_t> controlPeriod;
    extern config::ConfigField<int> calibrationSamples, defaultFloor;
    extern config::ConfigField<uint8_t> leftVesc, rightVesc;
    extern config::ConfigField<float> wheelCircumference;
    // Wheels-off bench test trigger (bench_test.h). RAM only: never saved to EEPROM
    // or a profile, 0 at every boot, and set back to 0 when the routine ends.
    extern config::EnumField<bench::Request, 2> benchTest;
    // Regen limit test (regen_limit.h): battery regen current per VESC, amps, as a
    // positive magnitude. RAM only, 3 A at every boot; raises of at most 2.5 A per set.
    extern config::RaiseLimitedField regenLimit;
    // Wheel hold brake (drive_constants.h STOP_GUARD_BRAKE_*): the most brake
    // current a wheel held by the stop-band guard gets, amps. 0 = off (the old
    // floor setpoint). RAM only: its default at every boot (no room left in a
    // stored profile for another saved setting).
    extern config::ConfigField<float> wheelHoldBrake;
    // Reverse steering (lean_layout.h reverseSteerFor). RAM only, off at every boot.
    extern config::ConfigField<bool> reverseSteer;
    // Live tuning for the lean feel (drive_constants.h LEAN_TURN_*, LEAN_FILTER_*,
    // LAUNCH_COMP_*). RAM only: defaults at every boot.
    extern config::ConfigField<float> turnResponseTime, turnMaxRate, leanFilterTime, launchLeanComp;
    extern config::ConfigField<float> turnLeanComp, turnCarrySpeed, crawlPivotSpeed, pivotSpinSpeed, pivotTurnRate, pivotLeadLimit, pivotDriftGain, pivotDriftSetPoint,
        reverseBrake, standstillBreakaway;
    // Amps of brake per RPM of distance from the rider's ask, for a held wheel
    // (drive_constants.h STOP_GUARD_BRAKE_*). RAM only.
    extern config::ConfigField<float> wheelHoldBrakeGain;
    // Option D's body model (lean_intent.h intent::Params), live, IDs 135-139.
    // Read only on a D build. Never saved: not in a profile and not in the live
    // tuning store (main.cpp tuningField), so the defaults at every power-on.
    extern config::ConfigField<float> intentForwardGain, intentSideGain, intentYawGain, intentBodyHz, intentBodyDamping;
    // True for those five, which the live tuning store skips.
    inline bool isIntentBodySetting(uint16_t id) { return id >= intentForwardGain.id && id <= intentBodyDamping.id; }

    // Each profile owns six consecutive stable field IDs beginning at firstId.
    // tuning() builds a controller tuning object while retaining hard acceleration caps.
    struct PidProfile
    {
        PidProfile(config::Group &group, uint16_t firstId, float lowTauDefault);
        RPMSetpointPID::Tuning tuning() const;

        config::ConfigField<float> lowTau, highTau, ki, kd, filter, maxJerk;

    private:
        // PID preview v1 roles are low/high tau, Ki, Kd, derivative filter, jerk,
        // control period, and circumference. Constants are maximum speed/acceleration.
        uint16_t previewFields[8];
        float previewLimits[2];
        config::GroupPreview preview;
    };

    extern PidProfile normalPid, transitionPid; // Transition tuning is reserved for future integration.

} // namespace settings
