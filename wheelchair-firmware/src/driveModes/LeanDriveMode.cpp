#include "LeanDriveMode.h"
#include "Arduino.h"
#include "common.h"
#include "../config/DriveSettings.h"
#include "../telemetry/Telemetry.h"
#include "../brake_lean_comp.h"
#include "lean_intent_corner.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

static int aboveFloor(int raw, int floor) { return raw - floor; }

static bool atRail(int raw) { return raw <= LeanDriveMode::SensorRailLow || raw >= LeanDriveMode::SensorRailHigh; }

lean::SensorLayout LeanDriveMode::layout() { return settings::sensorLayout.get(); }

static lean::Counts configuredEmptyPlate()
{
    return {{settings::emptyPlateF.get(), settings::emptyPlateB.get(),
             settings::emptyPlateL.get(), settings::emptyPlateR.get()}};
}

lean::Counts LeanDriveMode::emptyPlate() const { return emptyTracker.baseline(configuredEmptyPlate()); }

static lean::Gains cornerGains()
{
    return {{settings::cornerGainF.get(), settings::cornerGainB.get(),
             settings::cornerGainL.get(), settings::cornerGainR.get()}};
}

lean::CentreOfPressure LeanDriveMode::cornerCop(const lean::Counts &raw) const
{
    return lean::centreOfPressure(lean::cornerForces(raw, emptyPlate(), cornerGains()));
}

// Average of `samples` reads per channel 2 ms apart, rounded half up.
static lean::Counts averageRaw(int samples)
{
    long sumF = 0, sumB = 0, sumL = 0, sumR = 0;
    for (int i = 0; i < samples; i++)
    {
        sumF += analogRead(common::PIN_F);
        sumB += analogRead(common::PIN_B);
        sumL += analogRead(common::PIN_L);
        sumR += analogRead(common::PIN_R);
        delay(2);
    }
    return {{static_cast<int>((sumF + samples / 2) / samples), static_cast<int>((sumB + samples / 2) / samples),
             static_cast<int>((sumL + samples / 2) / samples), static_cast<int>((sumR + samples / 2) / samples)}};
}

lean::NeutralZone LeanDriveMode::neutralZone() const
{
    return lean::neutralZone(neutral.at, passive.valid ? &passive.at : nullptr,
                             settings::cornerDeadzone.get(), settings::passiveMargin.get());
}

bool LeanDriveMode::cornerCalibrated() const
{
    return initiallyCalibrated && calibratedLayout == lean::SensorLayout::Corner && neutral.valid;
}

// Calibrated for the live layout. On the corner layout that also needs a usable
// neutral (enough load, every channel carrying some of it).
bool LeanDriveMode::calibrated() const
{
    if (!initiallyCalibrated || layout() != calibratedLayout)
        return false;
    return calibratedLayout != lean::SensorLayout::Corner || neutral.valid;
}

bool LeanDriveMode::readyToDrive() const
{
    return calibrated() && !calibrationActive();
}

static lean::Reach configuredReach()
{
    return {settings::reachForward.get(), settings::reachBack.get(),
            settings::reachLeft.get(), settings::reachRight.get()};
}

// A hold-calibrated reach stands until a reach setting changes, the seat has
// been empty for ForgetReachEmptyMs (a new rider), or the profile changes.
bool LeanDriveMode::reachFromCalibration() const
{
    return reachCalibrated && configuredReach() == reachConfigAtCalibration;
}

void LeanDriveMode::settingsChanged()
{
    if (reachCalibrated && !(configuredReach() == reachConfigAtCalibration))
    {
        reachCalibrated = false;
        telemetry::Telemetry::logf("Reach setting changed: hold-calibrated reach cleared.\n");
    }
}

lean::Reach LeanDriveMode::activeReach() const
{
    return reachFromCalibration() ? calibratedReach : configuredReach();
}

void LeanDriveMode::updateResponseCurve()
{
    const auto &speedKnee = settings::leanForewardBackResponse.get();
    speedResponseExponent = lean::responseExponent(speedKnee[0], speedKnee[1]);
    const auto &turnKnee = settings::leanSideToSideResponse.get();
    turnResponseExponent = lean::responseExponent(turnKnee[0], turnKnee[1]);
}

void LeanDriveMode::sampleSensors(bool seatOnly)
{
    // Median of the last 3 samples per channel (Charles/Mason live, 2026-12-01):
    // with the motors under load, single control ticks read garbage (e.g.
    // 697/550/603/831 -> 496/607/1073/644 -> back), 0.3% of ticks idle but ~40%
    // above 15 A, and each spike moved the CoP by ~2.8" for one tick, which the
    // lean math turned into left/right lurches. A single-tick outlier never
    // survives a median of 3. Costs one tick (5 ms) of lag. Suspected cause:
    // motor noise on the analog sensor lines; check the wiring/grounding later.
    static int hist[4][3] = {};
    static uint8_t histN = 0, histAt = 0;
    const int now4[4] = {analogRead(common::PIN_F), analogRead(common::PIN_B), analogRead(common::PIN_L),
                         analogRead(common::PIN_R)};
    for (int c = 0; c < 4; ++c)
        hist[c][histAt] = now4[c];
    histAt = (histAt + 1) % 3;
    if (histN < 3)
        ++histN;
    const auto med = [&](int c) {
#ifndef TEENSYDUINO
        return now4[c]; // host tests feed one reading per call and expect it at once
#endif
        if (histN < 3)
            return now4[c];
        const int a = hist[c][0], b = hist[c][1], d = hist[c][2];
        return std::max(std::min(a, b), std::min(std::max(a, b), d));
    };
    const int rawF = med(0);
    const int rawB = med(1);
    const int rawL = med(2);
    const int rawR = med(3);
    railed = atRail(rawF) || atRail(rawB) || atRail(rawL) || atRail(rawR);
    rawReadings = {{rawF, rawB, rawL, rawR}};
    const int defaultFloor = settings::defaultFloor.get();
    seatLoad = (rawF - defaultFloor) + (rawB - defaultFloor) +
               (rawL - defaultFloor) + (rawR - defaultFloor);
    if (seatOnly)
        return;
    if (layout() == lean::SensorLayout::Corner)
    {
        sampleCorner();
        return;
    }
    cop = {};

    int f = aboveFloor(rawF, initiallyCalibrated ? floorF : defaultFloor);
    int b = aboveFloor(rawB, initiallyCalibrated ? floorB : defaultFloor);
    int l = aboveFloor(rawL, initiallyCalibrated ? floorL : defaultFloor);
    int r = aboveFloor(rawR, initiallyCalibrated ? floorR : defaultFloor);

    flooredReadings = {{f, b, l, r}};
    f = static_cast<int>(f * dynamicGains[0]);
    b = static_cast<int>(b * dynamicGains[1]);
    l = static_cast<int>(l * dynamicGains[2]);
    r = static_cast<int>(r * dynamicGains[3]);

    telemetry = {f, b, l, r, 0.0f, 0.0f, !readyToDrive()};
}

void LeanDriveMode::sampleCorner()
{
    const auto forces = lean::cornerForces(rawReadings, emptyPlate(), cornerGains());
    cop = lean::centreOfPressure(forces);
    // The telemetry F/B/L/R columns carry each channel's gain-scaled force above
    // the empty plate, the same numbers the centre of pressure is built from.
    telemetry = {static_cast<int>(forces[lean::F] + 0.5f), static_cast<int>(forces[lean::B] + 0.5f),
                 static_cast<int>(forces[lean::L] + 0.5f), static_cast<int>(forces[lean::R] + 0.5f),
                 0.0f, 0.0f, !readyToDrive()};
}

MotorTargets LeanDriveMode::getTargets()
{
    sampleSensors();
    return getTargetsFromSample();
}

MotorTargets LeanDriveMode::getTargetsFromSample()
{
    copJumped = false;
    if (!readyToDrive())
    {
        lastDrivenCop = {}; // the jump check only compares consecutive driving ticks
        if (intentOn)
            intentEstimator.reset(); // starts over, in Still, when driving resumes
        return {0, 0};
    }

    const int f = telemetry.front, b = telemetry.back;
    const int l = telemetry.left, r = telemetry.right;

    // Each layout produces speed and turn from -1 to 1; shapeCommand then applies
    // the shared deadband, response curves and reverse-turn flip.
    lean::Command command;
    if (calibratedLayout == lean::SensorLayout::Corner)
    {
        // A sensor dropping out moves the CoP further in one tick than a body
        // can (lean::MaxCopStep). main.cpp disarms on copJumped.
        forwardLeanIn = 0.0f;
        copJumped = cop.valid && lastDrivenCop.valid &&
                    hypotf(cop.at.x - lastDrivenCop.at.x, cop.at.y - lastDrivenCop.at.y) > lean::MaxCopStep;
        lastDrivenCop = cop;
        if (!cop.valid || copJumped)
        {
            if (intentOn)
                intentEstimator.reset();
            telemetry.speed = telemetry.turn = 0.0f;
            telemetry.stopped = true;
            return {0, 0};
        }
    }
    if (calibratedLayout == lean::SensorLayout::Corner && intentOn)
    {
        // Rider intent estimator (lean_intent.h). Replaces the compensation
        // shifts, the reverse flip, the reverse curve and the side-lean forward
        // smoothing below; everything after them (lean filter, turn mixing and
        // authority, reverse steering, braking turn fade) is shared.
        command = intentCornerCommand(neutralZone());
    }
    else if (calibratedLayout == lean::SensorLayout::Corner)
    {
        // The corner deadzone is in inches inside cornerCommand, with the output
        // ramping from its edge, so the normalised deadband is skipped (0).
        // Braking lean compensation (brake_lean_comp.h, 2026-12-01): a forward lean
        // is y above the neutral zone, and slowing down throws the rider's weight
        // forward (y up), so the expected shift comes OFF y. Only this command
        // uses the moved point; cop itself (jump check above, DBG COP,
        // calibration) stays as measured. 0 leaves the point untouched.
        // Negative while braking out of a reverse roll (2026-12-09,
        // brakecomp::reverseShiftFor): the body is thrown back, so y goes UP.
        lean::Point steerFrom = cop.at;
        if (brakeLeanShift != 0.0f)
            steerFrom.y -= brakeLeanShift;
        if (launchLeanShift > 0.0f)
            steerFrom.y += launchLeanShift;
        const auto zone = neutralZone();
        // Side lean suppresses the forward reading at low speed
        // (drive_constants.h SIDE_FWD_COUPLING_IN_PER_IN, 2026-12-09): a right
        // lean dragged the CoP ~2.7 in forward and set the pivot point forward.
        // Off until main.cpp has set the rolling speed. The pivot drift sees the
        // suppressed lean too (forwardLeanIn below).
        if (rollingFraction >= 0.0f)
            steerFrom.y -= lean::sideForwardSuppressionLatched(
                sideForwardLatch, steerFrom.y - zone.yForward, cop.at.x - zone.x0, common::SIDE_FWD_SIDE_START_IN,
                common::SIDE_FWD_COUPLING_IN_PER_IN, rollingFraction * common::MAX_SPEED * common::LINEAR_TO_RPM,
                settings::crawlPivotSpeed.get(), tickSeconds > 0.0f ? tickSeconds : 0.005f,
                common::SIDE_FWD_HOLD_DECAY_IN_PER_S, common::SIDE_FWD_RELEASE_CAP_IN, common::SIDE_FWD_RELEASE_S);
        forwardLeanIn = steerFrom.y - neutral.at.y;
        // Turn lean compensation: only toward the side the rider is leaning.
        steerFrom.x += brakecomp::lateralShiftApplied(lateralLeanShift, cop.at.x - zone.x0);
        const auto raw = lean::cornerCommand(steerFrom, zone, activeReach());
        // Shape first with no flip, then apply the reverse-turn flip with hysteresis
        // on the SHAPED speed (court 2026-11-22). A single threshold at -0.1 chattered
        // while turning on the spot with a slight back lean; and the raw speed is the
        // wrong signal: a pure full side lean drifts the CoP back to raw -0.16
        // (shaped ~-0.06), which must not count as reversing. Flip once clearly
        // reversing; un-flip only near standstill AND with the turn near neutral.
        command = lean::shapeCommand(raw, 0.0f, speedResponseExponent, turnResponseExponent, -1.0e9f);
        if (!lean::CornerReverseFlipEnabled)
            reverseFlipped = false;
        else if (!reverseFlipped && command.speed < lean::CornerReverseEngage)
            reverseFlipped = true;
        else if (reverseFlipped && command.speed > lean::CornerReverseRelease &&
                 fabsf(command.turn) < lean::CornerReverseReleaseTurn)
            reverseFlipped = false;
        if (reverseFlipped)
            command.turn = -command.turn;
    }
    else
    {
        command = lean::shapeCommand(lean::plusCommand(f - b, r - l, userWeightEstimate),
                                     settings::deadband.get(), speedResponseExponent, turnResponseExponent);
    }
    // Reverse curve (drive_constants.h LEAN_REVERSE_EXPONENT): a back lean gets a
    // straighter curve than a forward one. The forward curve is undone and the
    // reverse one applied, so the dead zone and full lean stay where they are.
    // (Off with the intent estimator on: it has its own back reach and line.)
    if (settings::sensorLayout.get() == lean::SensorLayout::Corner && !intentOn && command.speed < 0.0f &&
        speedResponseExponent > common::LEAN_REVERSE_EXPONENT)
        command.speed = -powf(powf(-command.speed, 1.0f / speedResponseExponent), common::LEAN_REVERSE_EXPONENT);
    // Forward command in a far side lean (drive_constants.h LEAN_SIDE_FORWARD_*):
    // smoothed, more the further over the rider is. Under START it passes through
    // bit for bit. (Off with the intent estimator on: its forward neutral moves
    // forward with the side lean instead, which adds no delay.)
    if (settings::sensorLayout.get() == lean::SensorLayout::Corner && !intentOn)
    {
        const float over = (fabsf(command.turn) - common::LEAN_SIDE_FORWARD_START) /
                           (common::LEAN_SIDE_FORWARD_FULL - common::LEAN_SIDE_FORWARD_START);
        const float weight = over > 0.0f ? (over < 1.0f ? over : 1.0f) : 0.0f;
        if (weight > 0.0f && tickSeconds > 0.0f)
        {
            sideForward += tickSeconds / (weight * common::LEAN_SIDE_FORWARD_TAU_S + tickSeconds) * (command.speed - sideForward);
            command.speed = sideForward;
        }
        else
            sideForward = command.speed;
    }
    // Lean filter (drive_constants.h LEAN_FILTER_*). With alpha at 1 (the filter
    // off, or never set) the commands pass through bit for bit.
    if (leanFilterAlpha < 1.0f && leanFilterAlpha > 0.0f)
    {
        filteredSpeed += leanFilterAlpha * (command.speed - filteredSpeed);
        filteredTurn += leanFilterAlpha * (command.turn - filteredTurn);
        command.speed = filteredSpeed;
        command.turn = filteredTurn;
    }
    const float speed = command.speed, turn = command.turn;

    telemetry = {f, b, l, r, speed, turn, false};
    const auto &mix = settings::leanTurnMix.get();
    const float speedMagnitude = fabsf(speed);
    const int segment = speedMagnitude < mix[2] ? 0 : 2;
    const float ratio = (speedMagnitude - mix[segment]) / (mix[segment + 2] - mix[segment]);
    const float turnGain = mix[segment + 1] + ratio * (mix[segment + 3] - mix[segment + 1]);
    float mixedTurn = turnGain * turn;
    // Corner layout: turning is snappy at low speed and tame at speed (court
    // 2026-11-22: reversing at half speed with a full side lean put one wheel at
    // full reverse and the chair into a spin it couldn't brake out of). The turn
    // authority fades from TurnAuthorityStopped to TurnAuthorityFast by
    // TurnAuthorityFadeSpeed, forward or reverse. Plus layout unchanged.
    if (settings::sensorLayout.get() == lean::SensorLayout::Corner)
    {
        const float fade = rollingFraction >= 0.0f ? lean::turnAuthorityFade(rollingFraction)
                                                   : std::min(speedMagnitude / lean::TurnAuthorityFadeSpeed, 1.0f);
        const float authority = lean::turnAuthority(fade);
        // Turning must feel the same on every speed-knob position (Charles, court
        // 2026-11-22). Since 2026-12-02 the wheel targets are fractions of
        // MAX_SPEED on every position (the knob only caps the top speed, in
        // main.cpp setMotorPower), so turnKnobScale is the constant reference
        // fraction (lean::TurnReferenceKnobFraction).
        mixedTurn = constrain(turn, -1.0f, 1.0f) * authority * turnKnobScale;
        // Braking turn fade (brake_lean_comp.h, court 2026-12-01): in a hard stop
        // the rider throws their body back, a small sideways imbalance turns the
        // chair, the turn flings them the other way, and it oscillates. So the
        // turn counts for less the harder the chair is braking. The scale is
        // exactly 1 with the setting at 0 (the default) or when not braking, and
        // then the turn is left alone, bit for bit.
        // Reverse steering (lean_layout.h reverseSteerFor): 1 unless the setting is
        // on and the chair is rolling backward, and then the turn is left alone.
        if (reverseSteer != 1.0f)
            mixedTurn *= reverseSteer;
        const float brakeTurnScale = brakecomp::turnScaleFor(settings::brakeTurnFade.get(), brakeLevel);
        if (brakeTurnScale < 1.0f)
            mixedTurn *= brakeTurnScale;
    }
    return {constrain(speed + mixedTurn, -1.0f, 1.0f),
            constrain(speed - mixedTurn, -1.0f, 1.0f)};
}

// Corner command with the rider intent estimator on (lean_intent_corner.h has the
// steps). Called only with a valid CoP and a corner neutral.
lean::Command LeanDriveMode::intentCornerCommand(const lean::NeutralZone &zone)
{
    // tickSeconds is set by main.cpp every tick; 5 ms (the control period) if a
    // caller never set it, as the older tests don't.
    const float dt = tickSeconds > 0.0f ? tickSeconds : 0.005f;
    // The rider's body, from the live settings 135-139 (DriveSettings.cpp), every
    // tick, so a Bluetooth write acts on the next one. Their defaults are
    // intent::Params' own, so at the defaults nothing changes.
    intent::Params &p = intentEstimator.params;
    p.forwardGainInPerMS2 = settings::intentForwardGain.get();
    p.lateralGainInPerMS2 = settings::intentSideGain.get();
    p.yawGainInPerRadS = settings::intentYawGain.get();
    p.bodyHz = settings::intentBodyHz.get();
    p.bodyDamping = settings::intentBodyDamping.get();
    return intent::cornerStep(intentEstimator, dt, cop.at.x - neutral.at.x, cop.at.y - neutral.at.y, intentMotion,
                              neutral.at, zone, activeReach(), speedResponseExponent, turnResponseExponent,
                              forwardLeanIn);
}

void LeanDriveMode::calibrate()
{

    const int samples = settings::calibrationSamples.get();
    const auto average = averageRaw(samples);
    floorF = average[lean::F];
    floorB = average[lean::B];
    floorL = average[lean::L];
    floorR = average[lean::R];
    userWeightEstimate = (floorF + floorB + floorL + floorR) / 4; // integer division ok here.

    initiallyCalibrated = true;
    calibratedLayout = layout();

    telemetry::Telemetry::logf("** Calibrated (%d samples): floor F=%d B=%d L=%d R=%d **\n",
                               samples, floorF, floorB, floorL, floorR);
    neutral = {};
    passive = {}; // a new neutral starts without a relaxed posture
    if (calibratedLayout != lean::SensorLayout::Corner)
        return;
    // The same averaged readings set the rider's neutral centre of pressure. The
    // rider should sit upright and engaged (active neutral) when pressing.
    neutral = cornerCop(average);
    if (!neutral.valid)
    {
        telemetry::Telemetry::logf("Calibration rejected: plate load %.0f is too low for a centre of pressure; LEAN stays stopped.\n",
                                   neutral.total);
        return;
    }
    // Sitting still, every corner carries part of the rider. One that doesn't is
    // a dead or unplugged sensor, and steering from it would be wrong.
    for (size_t i = 0; i < lean::Channels; ++i)
        if (average[i] < lean::DeadChannelRawMax)
        {
            telemetry::Telemetry::logf("Calibration rejected: channel %c (%s) reads raw %d (dead or unplugged reads about 372); check that sensor. LEAN stays stopped.\n",
                                       lean::ChannelLetters[i], lean::CornerNames[i], average[i]);
            neutral.valid = false;
        }
    if (neutral.valid)
        telemetry::Telemetry::logf("** Neutral centre of pressure x=%.2f y=%.2f in (load %.0f) **\n",
                                   neutral.at.x, neutral.at.y, neutral.total);
}

bool LeanDriveMode::relaxedPressDue(uint32_t pressedAt) const
{
    return passiveWindowOpen && cornerCalibrated() && layout() == lean::SensorLayout::Corner &&
           pressedAt - neutralPressedAt <= lean::PassiveWindowMs;
}

// Calibrate button, corner layout: the first press (upright and engaged) takes
// neutral. A second press within PassiveWindowMs, made while relaxed, records
// the relaxed posture instead and closes the window; a later press starts over
// with a new neutral. Holding either press also runs the dynamic reach
// calibration. The plus layout ignores the window: every press is neutral.
void LeanDriveMode::beginCalibration(uint32_t pressedAt)
{
    if (relaxedPressDue(pressedAt))
    {
        capturePassive();
        calibrationAccepted = passive.valid;
        passiveWindowOpen = false;
    }
    else
    {
        calibrate();
        calibrationAccepted = calibrated();
        neutralPressedAt = pressedAt;
        passiveWindowOpen = cornerCalibrated();
    }
    calibrationPressedAt = pressedAt;
    lastDrivenCop = {}; // the rider may have moved while the button was down
    calibrationPeaks.fill(0);
    oppositeAtPeak.fill(0);
    reachPeaks = {};
    calibrationState = CalibrationState::Waiting;
}

bool LeanDriveMode::updateCalibration(uint32_t now, bool buttonHeld)
{
    if (!calibrationActive())
        return false;
    if (!buttonHeld)
    {
        const bool dynamicFinished = calibrationState == CalibrationState::Collecting;
        if (dynamicFinished)
            finishDynamicCalibration();
        calibrationState = CalibrationState::Idle;
        return dynamicFinished;
    }
    // Dynamic (reach) calibration: CAL held on past CAL_REACH_HOLD_MS from first
    // touch (it was 300 ms; drive_constants.h says why it moved).
    if (calibrationState == CalibrationState::Waiting && now - calibrationPressedAt >= common::CAL_REACH_HOLD_MS)
    {
        calibrationState = CalibrationState::Collecting;
        collectionStartedAt = now;
        telemetry::Telemetry::logf("Dynamic calibration started; lean in all four directions, then release.\n");
    }
    if (calibrationState == CalibrationState::Collecting && calibratedLayout == lean::SensorLayout::Corner)
    {
        // Furthest centre-of-pressure travel beyond the neutral zone in each
        // direction, measured the way cornerCommand measures reach.
        if (cop.valid && neutral.valid)
        {
            const auto zone = neutralZone();
            reachPeaks.forward = std::max(reachPeaks.forward, cop.at.y - zone.yForward);
            reachPeaks.back = std::max(reachPeaks.back, zone.yBack - cop.at.y);
            reachPeaks.right = std::max(reachPeaks.right, cop.at.x - zone.x0);
            reachPeaks.left = std::max(reachPeaks.left, zone.x0 - cop.at.x);
        }
    }
    else if (calibrationState == CalibrationState::Collecting)
    {
        const size_t opposite[] = {1, 0, 3, 2};
        for (size_t i = 0; i < calibrationPeaks.size(); ++i)
            if (flooredReadings[i] > calibrationPeaks[i])
            {
                calibrationPeaks[i] = flooredReadings[i];
                oppositeAtPeak[i] = flooredReadings[opposite[i]];
            }
    }
    return false;
}

void LeanDriveMode::finishDynamicCalibration()
{
    calibrationAccepted = false; // a valid neutral does not imply a successful reach
    // A finished hold always ends in DISARM (main.cpp), so no relaxed press follows.
    passiveWindowOpen = false;
    if (calibratedLayout == lean::SensorLayout::Corner)
    {
        finishReachCalibration();
        return;
    }
    const float threshold = 0.1f * userWeightEstimate;
    const char *names[] = {"front", "back", "left", "right"};
    std::array<int, 4> differences{};
    bool valid = userWeightEstimate > 0;
    if (!valid)
        telemetry::Telemetry::logf("Dynamic calibration rejected: weight estimate must be positive.\n");
    for (size_t i = 0; i < calibrationPeaks.size(); ++i)
    {
        differences[i] = calibrationPeaks[i] - oppositeAtPeak[i];
        if (calibrationPeaks[i] < threshold || calibrationPeaks[i] == 0)
        {
            valid = false;
            telemetry::Telemetry::logf("Dynamic calibration rejected: %s maximum %d, required %.1f.\n",
                                       names[i], calibrationPeaks[i], threshold);
        }
        if (differences[i] <= 0)
        {
            valid = false;
            telemetry::Telemetry::logf("Dynamic calibration rejected: %s difference at peak %d must be positive.\n",
                                       names[i], differences[i]);
        }
    }
    if (!valid)
        return;
    for (size_t i = 0; i < dynamicGains.size(); ++i)
        dynamicGains[i] = static_cast<float>(userWeightEstimate) / differences[i];
    calibrationAccepted = true;
    telemetry::Telemetry::logf("Dynamic calibration complete: differences at peaks F=%d B=%d L=%d R=%d.\n",
                               differences[0], differences[1], differences[2], differences[3]);
    publishDynamicGains();
}

// Corner counterpart of the plus gains: each direction's furthest travel becomes
// that direction's full lean. As with the plus layout, one weak direction rejects
// all four and the previous reach stays.
void LeanDriveMode::finishReachCalibration()
{
    const float peaks[] = {reachPeaks.forward, reachPeaks.back, reachPeaks.left, reachPeaks.right};
    const char *names[] = {"forward", "back", "left", "right"};
    bool valid = neutral.valid;
    if (!valid)
        telemetry::Telemetry::logf("Reach calibration rejected: no neutral centre of pressure.\n");
    for (size_t i = 0; i < 4; ++i)
        if (peaks[i] < lean::MinReach)
        {
            valid = false;
            telemetry::Telemetry::logf("Reach calibration rejected: %s reached %.2f in, required %.2f.\n",
                                       names[i], peaks[i], lean::MinReach);
        }
    if (!valid)
        return;
    // Full output comes at ReachUseFraction of the rider's calibration peak, and the
    // two turn directions share the smaller side, so turning feels the same both ways
    // (court test 2026-11-22: right reach calibrated 2.7-2.9" vs left 2.3-2.4", and
    // riding never got past 0.71 turn to the right).
    const float f = lean::ReachUseFraction;
    const float side = std::min(peaks[2], peaks[3]) * f;
    calibratedReach = {std::min(peaks[0] * f, lean::MaxReach), std::min(peaks[1] * f, lean::MaxReach),
                       std::min(side, lean::MaxReach), std::min(side, lean::MaxReach)};
    // Charles, court 2026-11-22: e-stops power-cycle the chair, so the reach is
    // written into the reach settings and main.cpp saves them into the active
    // profile. After a power cycle only the short (neutral) press is needed.
    auto setReach = [](config::ConfigField<float> &field, float value) {
        value = std::max(lean::MinReach, std::min(value, lean::MaxReach));
        uint8_t bytes[sizeof(float)];
        memcpy(bytes, &value, sizeof(value));
        field.update(bytes, sizeof(bytes));
    };
    setReach(settings::reachForward, calibratedReach.forward);
    setReach(settings::reachBack, calibratedReach.back);
    setReach(settings::reachLeft, calibratedReach.left);
    setReach(settings::reachRight, calibratedReach.right);
    calibrationAccepted = true;
    reachSavePending = true;
    reachCalibrated = true;
    reachConfigAtCalibration = configuredReach();
    telemetry::Telemetry::logf("Reach calibration complete: forward %.2f back %.2f left %.2f right %.2f in (peaks %.2f/%.2f/%.2f/%.2f).\n",
                               calibratedReach.forward, calibratedReach.back, calibratedReach.left, calibratedReach.right,
                               peaks[0], peaks[1], peaks[2], peaks[3]);
}

void LeanDriveMode::capturePassive()
{
    const auto relaxed = cornerCop(averageRaw(settings::calibrationSamples.get()));
    if (!relaxed.valid)
    {
        telemetry::Telemetry::logf("Relaxed posture rejected: plate load %.0f is too low.\n", relaxed.total);
        return;
    }
    const float dx = relaxed.at.x - neutral.at.x, dy = relaxed.at.y - neutral.at.y;
    if (fabsf(dx) > lean::MaxPassiveOffset || fabsf(dy) > lean::MaxPassiveOffset)
    {
        telemetry::Telemetry::logf("Relaxed posture rejected: %+.2f/%+.2f in from neutral is a lean (limit %.2f); keeping neutral only.\n",
                                   dx, dy, lean::MaxPassiveOffset);
        return;
    }
    passive = relaxed;
    const auto dead = lean::deadBox(neutralZone());
    telemetry::Telemetry::logf("** Relaxed posture x=%.2f y=%.2f in (%+.2f in from neutral); no speed from y=%.2f to %.2f **\n",
                               passive.at.x, passive.at.y, dy, dead.back, dead.front);
}

void LeanDriveMode::trackEmptyPlate(uint32_t now, bool disarmed)
{
    // A seat empty for a few seconds means the rider got out: their
    // hold-calibrated reach no longer applies.
    if (isSeated())
        seatEmptySince = now;
    else if (now - seatEmptySince >= lean::ForgetReachEmptyMs && reachCalibrated)
    {
        reachCalibrated = false;
        telemetry::Telemetry::logf("Seat empty: hold-calibrated reach cleared; using the configured reach.\n");
    }

    const auto configured = configuredEmptyPlate();
    const bool eligible = disarmed && layout() == lean::SensorLayout::Corner && !isSeated() && !railed;
    if (!emptyTracker.update(rawReadings, now, eligible, configured))
        return;
    // Re-zeroes every few seconds while the seat stays empty; only report real moves.
    const auto adopted = emptyTracker.baseline(configured);
    bool moved = false;
    for (size_t i = 0; i < lean::Channels; ++i)
        moved = moved || adopted[i] - lastReportedEmpty[i] >= 3 || lastReportedEmpty[i] - adopted[i] >= 3;
    if (!moved)
        return;
    lastReportedEmpty = adopted;
    telemetry::Telemetry::logf("Empty plate re-zeroed: F=%d B=%d L=%d R=%d (configured %d/%d/%d/%d).\n",
                               adopted[0], adopted[1], adopted[2], adopted[3],
                               configured[0], configured[1], configured[2], configured[3]);
}

void LeanDriveMode::cancelCalibration()
{
    if (calibrationActive())
        telemetry::Telemetry::logf("Dynamic calibration cancelled; keeping active gains.\n");
    calibrationState = CalibrationState::Idle;
}

bool LeanDriveMode::calibrationLEDOn(uint32_t now) const
{
    if (calibrationState == CalibrationState::Collecting)
        return ((now - collectionStartedAt) / 100) % 2 == 0;
    // Slow blink while a second press would record the relaxed posture.
    if (passiveWindowOpen && cornerCalibrated() && now - neutralPressedAt <= lean::PassiveWindowMs)
        return ((now - neutralPressedAt) / 500) % 2 == 1;
    // On until a calibration that can drive: a rejected corner neutral stays lit.
    return !calibrated();
}

void LeanDriveMode::resetDynamicGains()
{
    dynamicGains = {{settings::frontGain.get(), settings::rearGain.get(),
                     settings::leftGain.get(), settings::rightGain.get()}};
    reachCalibrated = false;
    publishDynamicGains();
}

void LeanDriveMode::publishDynamicGains() const
{
    // The dashboard shows these next to each channel as its active gain.
    const auto gains = layout() == lean::SensorLayout::Corner ? cornerGains() : dynamicGains;
    telemetry::Telemetry::logf("DYNAMIC_GAINS F=%.4f B=%.4f L=%.4f R=%.4f\n",
                               gains[0], gains[1], gains[2], gains[3]);
}

void LeanDriveMode::publishSensorStatus() const
{
    telemetry::Telemetry::logf("DBG SENSORS raw=%d/%d/%d/%d floors=%d/%d/%d/%d W=%d seatLoad=%d seated=%d calibrated=%d calActive=%d railed=%d layout=%s\n",
                               rawReadings[0], rawReadings[1], rawReadings[2], rawReadings[3],
                               floorF, floorB, floorL, floorR, userWeightEstimate, seatLoad,
                               isSeated() ? 1 : 0, initiallyCalibrated ? 1 : 0, calibrationActive() ? 1 : 0, railed ? 1 : 0,
                               lean::layoutName(layout()));
}

void LeanDriveMode::publishCornerStatus() const
{
    if (layout() != lean::SensorLayout::Corner)
        return;
    // Plate inches. dead and full are {left x, right x, back y, front y}: the box
    // where output is zero and the box where it reaches full. nan until a corner
    // calibration. reachCal = 1 when a dynamic calibration set the reach; empty
    // is the baseline in use (auto = 1 when the empty-seat zero set it).
    const bool zoned = cornerCalibrated();
    const auto zone = neutralZone();
    const auto dead = lean::deadBox(zone);
    const auto full = lean::fullLeanBox(zone, activeReach());
    const auto empty = emptyPlate();
    const auto z = [zoned](float v) { return zoned ? v : NAN; };
    const auto p = [this](float v) { return passive.valid ? v : NAN; };
    telemetry::Telemetry::logf("DBG CORNER neutral=%.2f/%.2f passive=%.2f/%.2f dead=%.2f/%.2f/%.2f/%.2f "
                               "full=%.2f/%.2f/%.2f/%.2f reachCal=%d empty=%d/%d/%d/%d auto=%d\n",
                               z(neutral.at.x), z(neutral.at.y), p(passive.at.x), p(passive.at.y),
                               z(dead.left), z(dead.right), z(dead.back), z(dead.front),
                               z(full.left), z(full.right), z(full.back), z(full.front),
                               reachFromCalibration() ? 1 : 0, empty[0], empty[1], empty[2], empty[3],
                               emptyTracker.adopted(configuredEmptyPlate()) ? 1 : 0);
}

bool LeanDriveMode::centreOfPressureOffsetKnown() const
{
    return layout() == lean::SensorLayout::Corner && cop.valid && neutral.valid && initiallyCalibrated &&
           calibratedLayout == lean::SensorLayout::Corner;
}

void LeanDriveMode::publishCentreOfPressure(uint32_t now) const
{
    if (layout() != lean::SensorLayout::Corner)
        return;
    // ms, CoP x and y (inches, plate coordinates), offset from the calibrated
    // neutral (nan until calibrated), total load (gain-scaled counts above the
    // empty plate). x and y are nan when the load is too small to locate.
    const bool located = cop.valid;
    const bool offset = located && neutral.valid && initiallyCalibrated && calibratedLayout == lean::SensorLayout::Corner;
    telemetry::Telemetry::logf("DBG COP %lu %.2f %.2f %.2f %.2f %.0f\n", static_cast<unsigned long>(now),
                               located ? cop.at.x : NAN, located ? cop.at.y : NAN,
                               offset ? cop.at.x - neutral.at.x : NAN, offset ? cop.at.y - neutral.at.y : NAN,
                               cop.total);
}

void LeanDriveMode::publishBrakeLeanComp(uint32_t now, float accel, float lateral) const
{
    if (layout() != lean::SensorLayout::Corner)
        return;
    // ms, filtered acceleration from the wheel speeds (m/s², negative = slowing),
    // inches taken off the CoP's y, y as measured and y as the lean command saw
    // it (nan when the load is too small to locate). Then, added 2026-12-01 for
    // the braking turn fade: the chair's lateral acceleration (m/s², positive =
    // toward the rider's left, which throws the body right, toward +x), the CoP
    // x as measured (inches, positive right; nan when not located) and the brake
    // level (0..1). Since 2026-12-09 the shift (field 3) is NEGATIVE while
    // braking out of a reverse roll: the CoP moved forward. New fields go on the end: chair_sql.py reads the first four
    // by position. Bare numbers like DBG COP: 20 Hz on a link that already clips lines.
    const bool located = cop.valid;
    telemetry::Telemetry::logf("DBG BLC %lu %.2f %.2f %.2f %.2f %.2f %.2f %.2f\n", static_cast<unsigned long>(now),
                               accel, brakeLeanShift, located ? cop.at.y : NAN,
                               located ? cop.at.y - brakeLeanShift : NAN, lateral, located ? cop.at.x : NAN,
                               brakeLevel);
}
