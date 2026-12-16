
#pragma once

#include "DriveMode.h"
#include "lean_layout.h"
#include "../drive_constants.h"
#include "../lean_intent.h"
#include "../telemetry/TelemetryTypes.h"
#include <array>

// Lean steering. The sensor layout setting (settings::sensorLayout) picks how a
// sample becomes speed and turn; see lean_layout.h for the math.
//
// Plus layout: floors are the rider's neutral readings, speed is (F−B)/W and
//   turn is (R−L)/W after per-sensor gains. Dynamic calibration sets the gains.
// Corner layout: speed and turn come from the rider's centre of pressure (CoP),
//   measured from where it sat at calibration (and, after a second press, from
//   the relaxed posture too). Dynamic calibration sets how far the rider can
//   reach in each direction. The empty-plate baseline re-zeroes itself while
//   the chair is disarmed and the seat is empty.
//
// Both layouts share everything after that: the response curves, reverse-turn
// flip and turn mixing here, then the mode state machine, RPM PID and clamps
// in main.cpp. Seat detection (Σ raw − default floor vs W) is layout-independent.
class LeanDriveMode : public DriveMode
{
public:
    // main.cpp sets this each tick: reference speed / speed-knob cap (corner layout turn).
    void setTurnKnobScale(float scale) { turnKnobScale = scale; }
    // main.cpp sets this each LEAN tick, before getTargetsFromSample(): inches to
    // take off the CoP's forward (y) coordinate for the corner lean command only
    // (brake_lean_comp.h). 0 = none; negative (2026-12-09) = braking out of a
    // reverse roll, the point moves forward. The jump check, DBG COP and calibration keep
    // the measured CoP.
    void setBrakeLeanShift(float inches) { brakeLeanShift = inches; }
    float getBrakeLeanShift() const { return brakeLeanShift; }
    // main.cpp sets this each LEAN tick too: how hard the chair is braking, 0..1
    // (brakecomp::Compensator::level). The corner layout's turn is multiplied by
    // 1 - "Braking turn fade" x this; with that setting at 0 it changes nothing.
    void setBrakeLevel(float level) { brakeLevel = level; }
    // Reverse steering factor for the corner layout's turn, +1..-1
    // (lean_layout.h reverseSteerFor). main.cpp sets it every LEAN tick.
    void setReverseSteer(float factor) { reverseSteer = factor; }
    // Launch compensation: inches ADDED to CoP y for the corner command (>= 0).
    void setLaunchLeanShift(float inches) { launchLeanShift = inches; }
    // Turn lean compensation: inches to add to the CoP's x for the corner lean
    // command only (brakecomp::lateralShiftFor). Applied only while the measured
    // lean is on the same side (brakecomp::lateralShiftApplied). 0 = none.
    void setLateralLeanShift(float inches) { lateralLeanShift = inches; }
    // How far forward of the calibrated neutral the point the lean command uses
    // is, inches (negative = back; the braking and launch shifts included). 0 when
    // there is no usable centre of pressure. For the pivot drift in main.cpp.
    float getForwardLeanInches() const { return forwardLeanIn; }
    // Lean filter (drive_constants.h LEAN_FILTER_*): the share of each new
    // sample taken per tick, dt / (tau + dt); 1 = no filter, and then the
    // commands are untouched. clearLeanFilter() when LEAN is not driving.
    void setLeanFilterAlpha(float alpha) { leanFilterAlpha = alpha; }
    void clearLeanFilter()
    {
        filteredSpeed = filteredTurn = sideForward = 0.0f;
        sideForwardLatch = {};
    }
    // The control tick's length, for the side-lean forward smoothing.
    void setTickSeconds(float seconds) { tickSeconds = seconds; }
    // The chair's rolling speed as a fraction of MAX_SPEED, for the turn
    // authority fade (lean_layout.h turnAuthorityFade). main.cpp sets it every
    // LEAN tick. Never set (negative): the fade goes by the lean command as it
    // did before 2026-12-02, which is what the older tests drive.
    void setRollingFraction(float fraction) { rollingFraction = fraction < 0.0f ? -fraction : fraction; }
    float getBrakeLevel() const { return brakeLevel; }
    // Rider intent estimator (lean_intent.h, Option D). On only when
    // common::LEAN_INTENT_ESTIMATOR is true (default false); off, none of the
    // calls below change anything. setIntentEnabled is for the tests and the
    // replay tool. main.cpp sets the chair's motion every tick and resets the
    // estimator outside LEAN.
    void setIntentEnabled(bool on) { intentOn = on; }
    bool intentEnabled() const { return intentOn; }
    void setIntentMotion(const intent::Motion &m) { intentMotion = m; }
    void resetIntent() { intentEstimator.reset(); }
    const intent::Estimator &getIntent() const { return intentEstimator; }
    // The five body fields (gains, bodyHz, bodyDamping) are overwritten from
    // settings 135-139 on every estimator tick; set those settings instead.
    intent::Params &intentParams() { return intentEstimator.params; }
    // True once after a hold calibration wrote new reach settings (main.cpp saves them to the active profile).
    bool takeReachSave() { const bool p = reachSavePending; reachSavePending = false; return p; }
    // Raw 12-bit counts outside [SensorRailLow, SensorRailHigh] mean a shorted,
    // open or unplugged channel (both layouts; main.cpp disarms LEAN on it). An
    // unloaded amplifier reads ≈372 and the lowest seated reading in E9 was 369,
    // so 340 leaves room for offset spread while catching anything well below
    // zero force. Raised from 100 on 2026-11-22.
    static constexpr int SensorRailLow = 340, SensorRailHigh = 4000;

private:
    bool initiallyCalibrated = false;
    // Layout the current calibration was taken with. Floors and neutral only mean
    // something for that layout, so a different live layout keeps LEAN stopped.
    lean::SensorLayout calibratedLayout = lean::SensorLayout::Plus;
    telemetry::SensorTelemetry telemetry{};

    int floorF = 0;
    int floorB = 0;
    int floorL = 0;
    int floorR = 0;

    int seatLoad = 0;
    bool railed = false;
    std::array<int, 4> rawReadings{}; // last raw ADC counts, front/back/left/right
    int userWeightEstimate = 370; // Unloaded sensor estimate until calibration.

    float speedResponseExponent = 2.0f; // default initializer for response curve, should be overwritten before its ever used.
    float turnResponseExponent = 2.0f;

    // Corner layout state.
    lean::CentreOfPressure cop{};     // last sample; invalid on the plus layout
    lean::CentreOfPressure neutral{}; // the rider's active neutral, from calibrate()
    lean::CentreOfPressure passive{}; // relaxed posture from a second press; invalid if none
    uint32_t neutralPressedAt = 0;
    bool passiveWindowOpen = false;   // a press now would record the relaxed posture
    lean::EmptyPlateTracker emptyTracker;
    lean::Counts lastReportedEmpty{};
    lean::Reach calibratedReach{};    // from a dynamic calibration, when reachCalibrated
    bool reachCalibrated = false;
    lean::Reach reachConfigAtCalibration{}; // configured reach when it was taken
    uint32_t seatEmptySince = 0;
    lean::CentreOfPressure lastDrivenCop{}; // CoP at the previous driving tick
    bool copJumped = false;
    lean::Reach reachPeaks{};         // furthest travel seen during dynamic calibration

    enum class CalibrationState { Idle, Waiting, Collecting };
    CalibrationState calibrationState = CalibrationState::Idle;
    uint32_t calibrationPressedAt = 0;
    uint32_t collectionStartedAt = 0;
    bool calibrationAccepted = false;
    // Sensor order is front, back, left, right throughout calibration.
    std::array<float, 4> dynamicGains{{1, 1, 1, 1}};
    std::array<int, 4> flooredReadings{};
    std::array<int, 4> calibrationPeaks{};
    std::array<int, 4> oppositeAtPeak{};
    void finishDynamicCalibration();
    void finishReachCalibration();
    void sampleCorner();
    void capturePassive();
    bool readyToDrive() const;
    bool calibrated() const;
    bool reachFromCalibration() const;
    bool cornerCalibrated() const;
    bool relaxedPressDue(uint32_t pressedAt) const;
    lean::Counts emptyPlate() const;
    lean::CentreOfPressure cornerCop(const lean::Counts &raw) const;

public:
    void reset() { initiallyCalibrated = false; passiveWindowOpen = false; cancelCalibration(); }
    MotorTargets getTargets() override;
    MotorTargets getTargetsFromSample();
    bool isSeated() const { return 2 * seatLoad > userWeightEstimate; }
    // True when the last sample had any raw reading at an ADC rail (shorted or open sensor).
    bool sensorAtRail() const { return railed; }
    // Corner layout: true when the last getTargetsFromSample() saw the centre of
    // pressure move further than lean::MaxCopStep since the previous driving tick.
    bool centreOfPressureJumped() const { return copJumped; }
    // Refresh the seat reading and optionally refresh lean telemetry.
    void sampleSensors(bool seatOnly = false);
    void calibrate();
    // A calibrate-button press. Corner layout: neutral, or the relaxed posture if
    // it comes within PassiveWindowMs of the neutral press (see the .cpp).
    void beginCalibration(uint32_t pressedAt);
    // Returns true when releasing the button finishes a dynamic calibration attempt.
    bool updateCalibration(uint32_t now, bool buttonHeld);
    void cancelCalibration();
    bool calibrationActive() const { return calibrationState != CalibrationState::Idle; }
    bool calibrationLEDOn(uint32_t now) const;
    bool lastCalibrationAccepted() const { return calibrationAccepted; }
    // Drops the dynamic calibration: plus gains back to the configured gains,
    // corner reach back to the configured reach. Called at startup and on a
    // profile change.
    void resetDynamicGains();
    // DYNAMIC_GAINS line: the gains the active layout applies per channel.
    void publishDynamicGains() const;
    // Once-a-second debug lines: raw ADC counts and calibration state.
    void publishSensorStatus() const;
    // 20 Hz DBG COP line on the corner layout; nothing on the plus layout.
    void publishCentreOfPressure(uint32_t now) const;
    // 20 Hz DBG BLC line (braking lean compensation) on the corner layout; main.cpp
    // calls it only in LEAN while rolling. accel = the filtered estimate, m/s²;
    // lateral = the chair's lateral acceleration, m/s², positive toward the
    // rider's left (brakecomp::lateralAccelFor).
    void publishBrakeLeanComp(uint32_t now, float accel, float lateral) const;
    // Once-a-second DBG CORNER line (neutral zone, reach boxes, baseline) on the
    // corner layout; nothing on the plus layout.
    void publishCornerStatus() const;
    // Call on every fresh 20 Hz sample. While disarmed with an empty seat, keeps
    // the corner empty-plate baseline zeroed in RAM (lean::EmptyPlateTracker).
    void trackEmptyPlate(uint32_t now, bool disarmed);
    const std::array<int, 4> &getRawReadings() const { return rawReadings; }
    const std::array<float, 4> &getDynamicGains() const { return dynamicGains; }
    void updateResponseCurve();
    // After any settings change (main.cpp applyRuntimeSettings): an edited reach
    // setting drops the hold-calibrated reach for good.
    void settingsChanged();
    const telemetry::SensorTelemetry &getTelemetry() const { return telemetry; }
    int getUserWeightEstimate() const { return userWeightEstimate; }

    static lean::SensorLayout layout();
    const lean::CentreOfPressure &getCentreOfPressure() const { return cop; }
    const lean::CentreOfPressure &getNeutral() const { return neutral; }
    // The centre of pressure is located and a corner-layout neutral has been
    // calibrated, so its offset from neutral means something (as in DBG COP).
    bool centreOfPressureOffsetKnown() const;
    const lean::CentreOfPressure &getPassive() const { return passive; }
    lean::NeutralZone neutralZone() const;
    lean::Counts emptyPlateInUse() const { return emptyPlate(); }
    // Dynamic-calibration reach if one was taken, otherwise the configured reach.
    lean::Reach activeReach() const;
    bool reachSavePending = false;
    bool reverseFlipped = false; // corner reverse-turn flip latch (see getTargetsFromSample)
    float turnKnobScale = 1.0f;
    float brakeLeanShift = 0.0f; // inches off CoP y for the corner command (setBrakeLeanShift)
    float brakeLevel = 0.0f;     // 0..1, how hard the chair is braking (setBrakeLevel)
    float reverseSteer = 1.0f;   // +1..-1, multiplies the corner turn (setReverseSteer)
    float launchLeanShift = 0.0f; // inches added to CoP y (setLaunchLeanShift)
    float lateralLeanShift = 0.0f; // inches added to CoP x while leaning that way (setLateralLeanShift)
    float forwardLeanIn = 0.0f;    // see getForwardLeanInches()
    float leanFilterAlpha = 1.0f; // 1 = no lean filter (setLeanFilterAlpha)
    float filteredSpeed = 0.0f, filteredTurn = 0.0f;
    float sideForward = 0.0f, tickSeconds = 0.0f; // LEAN_SIDE_FORWARD_*
    lean::SideForwardLatch sideForwardLatch;      // SIDE_FWD_HOLD_DECAY_IN_PER_S
    float rollingFraction = -1.0f; // |rolling speed| / MAX_SPEED; negative = never set
    bool intentOn = common::LEAN_INTENT_ESTIMATOR;
    intent::Motion intentMotion{};
    intent::Estimator intentEstimator{};
    // The corner command with the intent estimator on (getTargetsFromSample).
    lean::Command intentCornerCommand(const lean::NeutralZone &zone);
};
