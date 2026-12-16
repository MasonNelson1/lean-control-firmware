#include <Arduino.h>
#include "vesc_can.h"
#include "vesc_probe.h"
#include "vesc_apply.h"
#include "vesc_monitor.h"
#include "regen_limit.h"
#include "rpm_setpoint_pid.h"
#include "stop_band_guard.h"
#include "torque_loop.h"
#include "torque_bench.h"
#include "lean_wheel_targets.h"
#include "turn_brake_hold.h"
#include "spin_exit.h"
#include "yaw_turn.h"
#include "brake_lean_comp.h"
#include "gyro_yaw.h"
#include "settings_line.h"
#include "sd_store.h"
#include "alldata.h"
#include "button_guard.h"
#include "calibration_feedback.h"
#include "common.h"
#include "driveModes/DriveMode.h"
#include "driveModes/LeanDriveMode.h"
#include "driveModes/RemoteDriveMode.h"
#include "driveModes/DisarmDriveMode.h"
#include "driveModes/AssistDriveMode.h"
#include "PacketSerial.h"
#include "config/DriveSettings.h"
#include "drive_knobs.h"
#include "ModeStateMachine.h"
#include "telemetry/Telemetry.h"
#include "build_stamp.h"
#include <EEPROM.h>

using namespace common;

// Safety brake (Charles, court 2026-11-22): an AUTOMATIC disarm (sensor fault,
// CoP jump, empty seat) used to send zero current, so a moving chair coasted while
// the rider thought he was still in LEAN. Now an automatic disarm latches this
// brake: the DISARM LED blinks and both VESCs get brake current (which slows the
// wheel toward zero and can't reverse it) until the rider presses DISARM (then the
// wheels are free, as before) or selects another mode.
static bool safetyBrake = false;
// All four mode LEDs blink for a moment whenever a setting changes over Bluetooth
// (dashboard or Claude's CLI), so the riders can see a change land (Charles, 2026-11-22).
static uint32_t settingsFlashUntil = 0;
// A live settings change is saved into the active profile 2 s after the last one,
// because the profile the knob is on is reloaded at power-on (court 2026-11-22).
static uint32_t settingsChangedAt = 0;
constexpr uint32_t SETTINGS_FLASH_MS = 1200; // ~4 blinks at 150 ms
constexpr float SAFETY_BRAKE_MOVING_A = 15.0f; // VESC braking current limit is 20 A
constexpr float SAFETY_BRAKE_HOLD_A = 5.0f;    // once both wheels are below SAFETY_BRAKE_STILL_RPM
constexpr float SAFETY_BRAKE_STILL_RPM = 3.0f;
static void latchSafetyBrake(const char *why)
{
    if (!safetyBrake)
        telemetry::Telemetry::logf("DBG EVT %lu brake-latch on why=%s\n", static_cast<unsigned long>(millis()), why);
    safetyBrake = true;
}
static void releaseSafetyBrake(const char *why)
{
    if (safetyBrake)
        telemetry::Telemetry::logf("DBG EVT %lu brake-latch off why=%s\n", static_cast<unsigned long>(millis()), why);
    safetyBrake = false;
}


// Runtime knob selections, set by updateKnobs(). Start at the gentlest
// position until the knobs are read in setup().
knobs::RotarySwitch speedKnob;
knobs::RotarySwitch profileKnob;
static int lastProfilePosition = knobs::Invalid;
static int pendingProfile = knobs::Invalid;
static int activeProfile = knobs::Invalid;
float userMaxSpeedMS = knobs::speedLimitMS(0);
// TODO: a stop/fault should bypass smoothing and reset BOTH PID instances.

// MISC CONSTANTS and vars
static uint32_t calibrationPressedAt = 0;

RPMSetpointPID leftRPMSetpointPID(RPMSetpointPID::defaultTuning());
RPMSetpointPID rightRPMSetpointPID(RPMSetpointPID::defaultTuning());

VescBus can1;

// Cached motor addressing.
struct MotorSetup
{
    uint8_t leftId;
    uint8_t rightId;
};

static MotorSetup motors;
static VescStatus measuredMotors[2]{};

// Read-only VESC firmware-version probe (see vesc_probe.h).
static vescprobe::Reply probeReply;
static vescapply::Applier vescApplier; // one-shot approved VESC settings write (vesc_apply.h; retired)
static vescapply::Patcher vescPatcher; // VESC settings writes/reads over Bluetooth (tools/vesc_set.py)
static vescmon::Monitor vescMonitor;   // read-only GET_VALUES poll + fault watch (vesc_monitor.h)
static regen::Controller regenControl(regen::BaselineA); // battery regen limit (regen_limit.h): 7.5 A from power-on
static bool vescJobActive() { return vescApplier.active() || vescPatcher.active(); }
static config::Status vescPatchCommand(uint8_t command, const uint8_t *body, size_t size, bool, config::Writer &out);
// Config-protocol extension commands: 0x50-0x52 the Bluetooth ride log (bt_log.h,
// sd_store.cpp; LOG ONLY, it decides for itself when a dump may run), the rest
// the VESC commands as before.
static config::Status extensionCommand(uint8_t command, const uint8_t *body, size_t size, bool disarmed,
                                       config::Writer &out)
{
    if (command < btlog::CmdFirst || command > btlog::CmdLast)
        return vescPatchCommand(command, body, size, disarmed, out);
    uint8_t reply[btlog::ReplyMax];
    const int n = sdstore::btCommand(command, body, size, reply, sizeof(reply));
    if (n < 0)
        return config::Status::Malformed;
    out.bytes(reply, static_cast<size_t>(n));
    return config::Status::Ok;
}

// Wheels-off bench test (bench_test.h), started by the RAM-only "Bench test"
// setting. Buttons are logged into it, never acted on (see bench_test.h).
static bench::Routine benchRoutine;

// Button lines (button_guard.h, 2026-12-01: noise on the CAL line after a
// rewire). CHANGE interrupts timestamp every LOW pulse on all four lines; loop()
// qualifies presses (LOW without a break for drive_constants.h's times),
// classifies each pulse (press / bounce / glitch) and logs it as DBG BTN.
// Line order everywhere: lean, remote, disarm, cal.
static const uint8_t buttonPins[btnguard::Lines] = {PIN_LEAN_BUTTON, PIN_REMOTE_BUTTON, PIN_DISARM_BUTTON, PIN_CAL_BUTTON};
static btnguard::Capture buttonCapture; // written by the interrupts; read with interrupts off
static btnguard::Context buttonContext; // what the chair is doing; refreshed every loop, read by the interrupts
static btnguard::Guard buttonGuard;
static btnguard::CalHold calHold;
static CalibrationFeedback calFeedback;
static btnguard::RateLimiter buttonLog(common::BUTTON_LOG_PER_S, common::BUTTON_LOG_PER_S);

static telemetry::MotorCommands motorTelemetry{};
static telemetry::Telemetry telemetryOutput;
static MotorTargets assistBoostCurrent{};

// Timing and link counters for the once-a-second DBG SYS line (telemetry only).
static struct
{
    uint32_t loops = 0, loopMaxUs = 0;        // since the last DBG SYS
    uint32_t ctrlMaxMs = 0, ctrlMinMs = ~0u;  // control tick spacing since the last DBG SYS
    uint32_t canRx = 0;                       // CAN frames read since boot
} sysStats;
static uint32_t configReplyBytes = 0; // configuration replies sent over Bluetooth since boot

// The same counters for the all-data log's TEENSY record (alldata.h), reset by
// it rather than by DBG SYS; and the control ticks, so a CTRL record goes with each.
static struct
{
    uint32_t loops = 0, loopMaxUs = 0, ctrlMaxMs = 0, ctrlMinMs = ~0u;
    uint32_t controlTicks = 0;
} allLogStats;

static void noteControlTick(uint32_t gapMs)
{
    sysStats.ctrlMaxMs = max(sysStats.ctrlMaxMs, gapMs);
    sysStats.ctrlMinMs = min(sysStats.ctrlMinMs, gapMs);
    allLogStats.ctrlMaxMs = max(allLogStats.ctrlMaxMs, gapMs);
    allLogStats.ctrlMinMs = min(allLogStats.ctrlMinMs, gapMs);
    ++allLogStats.controlTicks;
}

// This function takes doubles from -1 to 1 for the left and right motors and sets their speeds to those values
// where the value is the percentage of the speed-knob max speed (full input = selected top speed).
// PID smoothing is applied prior to using the setpoints.
// Speed cap after the slew below (m/s); file scope only so DBG M can log it.
static float speedLimitMS = 0.0f;

// Stop-band guard per wheel (stop_band_guard.h), on the final RPM command only.
static stopguard::Wheel stopGuard[2];
static stopguard::LogGate stopGuardLog[2];
// STATUS_1 arrives at 50 Hz; older than this and the guard doesn't arm.
constexpr uint32_t STOP_GUARD_FRESH_MS = 100;

// DBG EVT <ms> stop-guard <L|R> on|off meas=<wheel RPM> cmd=<RPM before the guard> n=<engagements since boot>
static void logStopGuard(int side, float measured, float command, uint32_t now)
{
    const stopguard::Wheel &g = stopGuard[side];
    if (stopGuardLog[side].due(g.engaged(), now))
        telemetry::Telemetry::logf("DBG EVT %lu stop-guard %c %s meas=%.1f cmd=%.1f n=%lu\n",
                                   static_cast<unsigned long>(now), side ? 'R' : 'L', g.engaged() ? "on" : "off",
                                   measured, command, static_cast<unsigned long>(g.engagements()));
}

static leantargets::TurnSmoother turnSmoother;
static spinexit::SpinExit spinExit; // spin exit into a forward ask (spin_exit.h)
static yawturn::Layer yawLayer_; // the yaw turn layer's state (YAW_TURN_LAYER, below)

// Ride log on the microSD card in the Teensy's own slot (sd_log.h, 2026-12-05:
// Bluetooth lost whole rides). LOG ONLY. false = the card is never touched,
// nothing is buffered and the card thread is not started; DBG SD then says
// st=off. (The TeensyThreads library is linked either way: its 1 kHz GPT1 tick
// then runs with nothing to switch to.)
constexpr bool SD_LOG_ENABLED = true;
// For that log only, nothing in the firmware reads it: the pivot weight (0..1)
// leantargets::shape gave on the last RPM-drive tick, 0 on a tick without one.
static float sdLogPivotWeight = 0.0f;

// Option B (docs/tuning-options/OPTION-B-torque.md, 2026-12-08): in LEAN and
// REMOTE the Teensy closes the wheel speed loop itself and sends each VESC a
// motor CURRENT (torque_loop.h), instead of an RPM setpoint behind the stop-band
// guard and hold brake. At standstill (park), on lost status frames (fallback)
// and in every other mode the wheels stay on today's RPM path. The wheels-off
// bench runs a current sign check (torque_bench.h) before its steps, which then
// go through the loop with bench gains.
// false = today's firmware exactly: every line it guards is dead code.
// Bring the chair up with the doc's "Bring-up" sequence; never ride it first.
constexpr bool TORQUE_LOOP_ENABLED = options::B_TORQUE; // chosen in src/options.h
static torque::Loop torqueLoop;                             // LEAN / REMOTE
static torque::Loop torqueBenchLoop(torque::benchTuning()); // the bench's RPM steps, wheels off
static torque::SignCheck torqueSignCheck;
static bool sdLogTorque = false; // the wheels were on current control on the last tick (SD flag)

// One tick's inputs for a torque loop: the references and both VESCs' latest STATUS_1.
static torque::Inputs torqueInputs(float refL, float refR, float dt, uint32_t now)
{
    torque::Inputs in;
    in.dt = dt;
    in.nowMs = now;
    in.ref[0] = refL;
    in.ref[1] = refR;
    for (int i = 0; i < 2; ++i)
    {
        const VescStatus &m = measuredMotors[i];
        in.meas[i] = m.erpm / VESC_ERPM_PER_WHEEL_RPM;
        in.age[i] = m.rpmFrames ? now - m.lastRpmMs : 1000;
        in.frames[i] = m.rpmFrames;
        in.motorA[i] = m.current;
    }
    return in;
}

// DBG EVT lines for the torque loop (log only):
//   DBG EVT <ms> torque mode=<torque|park|hold|fallback> estL= estR= intM= intD= glitches= parks= fallbacks=
//     on a change of mode, at most one per 100 ms;
//   DBG EVT <ms> torque-sign-suspect wheel=<L|R> n=<since boot>   (a wheel speeding up against its current)
//   DBG EVT <ms> torque-diverge mode=<mean|diff> n=<since boot>   (saturated, error over 25 RPM and growing)
//   DBG EVT <ms> torque-vesc-limited on|off n=<episodes> vinL= vinR= (a VESC delivering under half the ask:
//     bus voltage out of range, regen cut; the loop holds its integrators meanwhile)
static void logTorque(const torque::Loop &loop, uint32_t now)
{
    static torque::Mode logged = torque::Mode::Park;
    static uint32_t lastMs = 0, sus = 0, div = 0;
    static bool limited = false;
    if (loop.vescLimited() != limited)
    {
        limited = loop.vescLimited();
        telemetry::Telemetry::logf("DBG EVT %lu torque-vesc-limited %s n=%lu vinL=%.1f vinR=%.1f\n",
                                   static_cast<unsigned long>(now), limited ? "on" : "off",
                                   static_cast<unsigned long>(loop.vescLimits()), measuredMotors[0].inputVoltage,
                                   measuredMotors[1].inputVoltage);
    }
    if (loop.mode() != logged && now - lastMs >= 100)
    {
        logged = loop.mode();
        lastMs = now;
        telemetry::Telemetry::logf(
            "DBG EVT %lu torque mode=%s estL=%.1f estR=%.1f intM=%.2f intD=%.2f glitches=%lu parks=%lu fallbacks=%lu\n",
            static_cast<unsigned long>(now), torque::modeName(logged), loop.estimate(0), loop.estimate(1),
            loop.integratorMean(), loop.integratorDiff(), static_cast<unsigned long>(loop.glitches()),
            static_cast<unsigned long>(loop.parks()), static_cast<unsigned long>(loop.fallbacks()));
    }
    if (loop.signSuspects() != sus)
    {
        sus = loop.signSuspects();
        telemetry::Telemetry::logf("DBG EVT %lu torque-sign-suspect wheel=%c n=%lu\n", static_cast<unsigned long>(now),
                                   loop.lastSignSuspectWheel() ? 'R' : 'L', static_cast<unsigned long>(sus));
    }
    if (loop.diverges() != div)
    {
        div = loop.diverges();
        telemetry::Telemetry::logf("DBG EVT %lu torque-diverge mode=%s n=%lu\n", static_cast<unsigned long>(now),
                                   loop.lastDivergeMode() ? "diff" : "mean", static_cast<unsigned long>(div));
    }
}

// Clear RPM-drive state when there is no RPM command.
static void idleRpmDrive(uint32_t now)
{
    turnSmoother = {};
    spinExit = {};
    yawLayer_.reset();
    sdLogPivotWeight = 0.0f;
    if (TORQUE_LOOP_ENABLED)
    {
        torqueLoop.reset(); // the next LEAN/REMOTE tick starts parked, on today's path
        sdLogTorque = false;
    }
    for (int side = 0; side < 2; ++side)
    {
        stopGuard[side].reset();
        logStopGuard(side, measuredMotors[side].erpm / VESC_ERPM_PER_WHEEL_RPM, 0.0f, now);
    }
}

// Braking lean compensation (brake_lean_comp.h): deceleration from the wheel
// speeds -> inches taken off the CoP's forward coordinate in LEAN.
static brakecomp::Compensator brakeComp;

// Wheel-slip log (gyro_yaw.h, 2026-12-05): the turn rate each VESC's IMU
// measures, next to the one the wheel speeds imply. LOG ONLY. false stops the
// IMU polling and the DBG SLIP line; nothing else changes either way.
constexpr bool VESC_IMU_SLIP_LOG = true;
static gyroyaw::Estimator gyroYaw[2]; // 0 = left VESC's IMU, 1 = right

// Yaw turn layer (yaw_turn.h; design docs/tuning-options/OPTION-C-yaw.md). THE
// switch for Option C: false = the turn exactly as on charles/mason-fixes-6
// (shape -> turn smoother -> pivot lead limit); true = in LEAN only, the turn
// smoother and pivot lead limit are replaced by the yaw layer. REMOTE always
// keeps the old path. NEVER RIDDEN as of 2026-12-08.
constexpr bool YAW_TURN_LAYER = options::C_YAW; // chosen in src/options.h
static_assert(yawturn::TrackM == brakecomp::TrackWidthEstimateM, "one track width for yaw from wheels");
static yawturn::Params yawParams{}; // tauS and fastRateRpmS follow the live turn settings (setMotorPower)

// DBG EVT <ms> yaw-src gyro|wheels|gyro-distrusted: where the yaw layer's measured
// yaw comes from, on each change, at most one line per 500 ms (a gyro that
// flickers fresh/stale would otherwise fill the link). gyro-distrusted = the
// sign check in yaw_turn.h tripped: the wheels until power-off. Log only.
static void logYawSource(yawturn::YawSource source, uint32_t now)
{
    static yawturn::YawSource logged = yawturn::YawSource::Wheels;
    static bool any = false;
    static uint32_t lastMs = 0;
    if ((any && source == logged) || (any && now - lastMs < 500))
        return;
    any = true;
    logged = source;
    lastMs = now;
    static const char *const names[] = {"wheels", "gyro", "gyro-distrusted"};
    telemetry::Telemetry::logf("DBG EVT %lu yaw-src %s\n", static_cast<unsigned long>(now),
                               names[static_cast<int>(source)]);
}

// Both modes request fractions of MAX_SPEED. The knob caps the shaped targets.
// yawLayer: run the yaw turn layer (YAW_TURN_LAYER in LEAN), else the old turn.
static void setMotorPower(MotorTargets targets, float dt, float leanForwardInches, float pivotDriftGain,
                          bool yawLayer = false)
{
    // Turning the speed knob up takes effect at once (the PID still limits
    // acceleration). Turning it down lowers the cap at the design braking rate.
    speedLimitMS = knobs::slewDown(speedLimitMS, userMaxSpeedMS, MAX_ACCEL, dt);

    const float fullRPM = MAX_SPEED * LINEAR_TO_RPM;
    const float maxRPM = speedLimitMS * LINEAR_TO_RPM;
    const float leftMeasuredRPM = measuredMotors[0].erpm / VESC_ERPM_PER_WHEEL_RPM;
    const float rightMeasuredRPM = measuredMotors[1].erpm / VESC_ERPM_PER_WHEEL_RPM;
    const float measuredMean = 0.5f * (leftMeasuredRPM + rightMeasuredRPM);
    const float shapingMean = 0.5f * (measuredMotors[0].erpm + measuredMotors[1].erpm) / VESC_ERPM_PER_WHEEL_RPM;
    const leantargets::Wheels wheels = leantargets::shape(targets.left * fullRPM, targets.right * fullRPM,
                                                         shapingMean, fmaxf(maxRPM, 1.0f),
                                                         settings::turnCarrySpeed.get(), settings::crawlPivotSpeed.get(),
                                                         settings::pivotSpinSpeed.get(), leanForwardInches, pivotDriftGain,
                                                         settings::pivotDriftSetPoint.get());

    float leftRpms, rightRpms, halfDiff;
    if (!yawLayer)
    {
        // Shape the mean with the acceleration- and jerk-limited RPM smoother and
        // give the half difference its own response time and turn rate limit.
        const float forwardTarget = 0.5f * (wheels.left + wheels.right);
        // Spin exit into a forward ask (spin_exit.h, ride 7 on 2026-12-09): carry
        // the forward wheel's command into the forward channel, turn to zero.
        const float prevForward = 0.5f * (leftRPMSetpointPID.rpm() + rightRPMSetpointPID.rpm());
        const float prevTurn = turnSmoother.current(millis());
        const float reseat = spinExit.reseatAt(prevForward + prevTurn, prevForward - prevTurn, leftMeasuredRPM,
                                               rightMeasuredRPM, wheels.left, wheels.right);
        if (!isnan(reseat))
        {
            leftRPMSetpointPID.reseat(reseat);
            rightRPMSetpointPID.reseat(reseat);
            turnSmoother.set(0.0f);
        }
        float forward = 0.5f * (leftRPMSetpointPID.smoothRPM(forwardTarget, dt, MAX_SPEED, MAX_ACCEL) +
                                rightRPMSetpointPID.smoothRPM(forwardTarget, dt, MAX_SPEED, MAX_ACCEL));
        // ...but tethered to the backward wheel until the rotation dies (spin_exit.h).
        const float tethered = spinExit.tether(forward, leftMeasuredRPM, rightMeasuredRPM, dt,
                                               common::SPIN_EXIT_YAW_DECAY_RPM_S, common::SPIN_EXIT_TETHER_FLOOR_RPM);
        if (!isnan(tethered))
        {
            leftRPMSetpointPID.reseat(tethered);
            rightRPMSetpointPID.reseat(tethered);
            forward = tethered;
        }
        const float turnRate = settings::turnMaxRate.get() +
                               wheels.pivot * fmaxf(settings::pivotTurnRate.get() - settings::turnMaxRate.get(), 0.0f);
        const float turn = turnSmoother.update(0.5f * (wheels.left - wheels.right), dt, millis(),
                                               settings::turnResponseTime.get(), turnRate);
        float leftSmoothed = forward + turn;
        float rightSmoothed = forward - turn;
        // Steering while braking (court 2026-11-22): clamping each wheel to its own
        // measured RPM +- MAX_RPM_COMMAND_DIFF pinned both wheels at "measured - 50"
        // while slowing down and erased the turn. Clamp only the forward (mean) part
        // to the measured mean +- the limit, then put the commanded turn (half the
        // difference) back on top, so leaning to turn works while braking.
        // Exception: just after a spin exit each wheel is clamped to its own
        // measured RPM (spin_exit.h), as the mean of a spin sits near zero.
        const bool perWheel = spinExit.clampPerWheel(leftSmoothed, rightSmoothed, leftMeasuredRPM, rightMeasuredRPM,
                                                     common::MAX_RPM_COMMAND_DIFF);
        const float mean = perWheel ? 0.5f * (leftSmoothed + rightSmoothed)
                                    : constrain(0.5f * (leftSmoothed + rightSmoothed),
                                                measuredMean - common::MAX_RPM_COMMAND_DIFF,
                                                measuredMean + common::MAX_RPM_COMMAND_DIFF);
        halfDiff = 0.5f * (leftSmoothed - rightSmoothed);
        // In a pivot the wheel that is ahead waits for the other wheel.
        const leantargets::Wheels balanced = leantargets::balancePivot(
            constrain(mean + halfDiff, -maxRPM, maxRPM), constrain(mean - halfDiff, -maxRPM, maxRPM),
            leftMeasuredRPM, rightMeasuredRPM, settings::pivotLeadLimit.get(), wheels.left, wheels.right);
        leftRpms = balanced.left;
        rightRpms = balanced.right;
    }
    else
    {
        // Yaw turn layer (yaw_turn.h, YAW_TURN_LAYER). The same ask from shape();
        // the turn smoother and the pivot lead limit are replaced by a yaw-rate
        // reference, lead, gyro feedback and middle feedback. Everything from
        // here down (the outside-wheel hold, the stop guard, the hold and reverse
        // brakes) is unchanged. tools/yaw_sim mirrors these lines.
        const uint32_t nowMs = millis();
        const float metresPerRpm = 1.0f / LINEAR_TO_RPM;
        // At speed the reference is today's turn smoother: the same live settings.
        yawParams.tauS = settings::turnResponseTime.get();
        yawParams.fastRateRpmS = settings::turnMaxRate.get();
        const float ref = yawLayer_.reference(0.5f * (wheels.left - wheels.right), shapingMean, dt, nowMs, yawParams,
                                              metresPerRpm);
        const float forwardTarget = yawturn::flickForward(0.5f * (wheels.left + wheels.right),
                                                          0.5f * (targets.left + targets.right) * fullRPM, shapingMean,
                                                          ref, wheels.pivot, metresPerRpm, yawParams);
        const float forward = 0.5f * (leftRPMSetpointPID.smoothRPM(forwardTarget, dt, MAX_SPEED, MAX_ACCEL) +
                                      rightRPMSetpointPID.smoothRPM(forwardTarget, dt, MAX_SPEED, MAX_ACCEL));
        const float gyroLeft = VESC_IMU_SLIP_LOG ? gyroYaw[0].yaw(nowMs) : NAN;
        const float gyroRight = VESC_IMU_SLIP_LOG ? gyroYaw[1].yaw(nowMs) : NAN;
        const yawturn::Output out = yawLayer_.wheels(forward, leftMeasuredRPM, rightMeasuredRPM, gyroLeft, gyroRight,
                                                     dt, nowMs, yawParams, metresPerRpm);
        // The same clamp of the forward part as above (steering while braking).
        const float mean = constrain(0.5f * (out.left + out.right), measuredMean - common::MAX_RPM_COMMAND_DIFF,
                                     measuredMean + common::MAX_RPM_COMMAND_DIFF);
        halfDiff = out.half;
        leftRpms = constrain(mean + halfDiff, -maxRPM, maxRPM);
        rightRpms = constrain(mean - halfDiff, -maxRPM, maxRPM);
        logYawSource(out.source, nowMs);
    }
    // Court 2026-11-22 18:03: (1) slowing from speed, both wheels sit on the
    // battery's regen limit, so commanding the inside wheel even lower can't make
    // it slow more: the chair just went straight. While turning and slowing, the
    // OUTSIDE wheel isn't braked (its command is held at its measured speed), so
    // the inside wheel's braking turns the chair. (2) A wheel still rolling one way
    // must not be commanded the other way, nor to zero: either puts the setpoint
    // under the VESC's min ERPM, which shorts the motor and tripped ABS_OVER_CURRENT.
    // The stop-band guard below handles that (it replaced "command 0 above
    // NO_PLUG_RPM", which was the same short).
    constexpr float TURN_BRAKE_MIN_DIFF_RPM = 5.0f;
    constexpr float NO_PLUG_RPM = 15.0f;
    // turn_brake_hold.h: only while both wheels roll the same way, and never above
    // last tick's command (2026-12-01 runaway in a spin / reverse request).
    static float lastSent[2] = {0.0f, 0.0f};
    if (fabsf(halfDiff) > TURN_BRAKE_MIN_DIFF_RPM)
    {
        const bool leftOutside = halfDiff > 0.0f; // left faster = turning right = left is outside
        float &outside = leftOutside ? leftRpms : rightRpms;
        const float outsideMeasured = leftOutside ? leftMeasuredRPM : rightMeasuredRPM;
        const float insideMeasured = leftOutside ? rightMeasuredRPM : leftMeasuredRPM;
        outside = turnbrake::holdOutside(outside, outsideMeasured, insideMeasured, lastSent[leftOutside ? 0 : 1],
                                         NO_PLUG_RPM, maxRPM);
    }
    // Last step before CAN: a wheel still rolling gets +-STOP_GUARD_FLOOR_RPM in its
    // own direction instead of a near-zero or reversed command (stop_band_guard.h).
    const uint32_t now = millis();
    const float leftWanted = leftRpms, rightWanted = rightRpms;
    // Option B: these are the loop's references. On current control the guard,
    // hold brake and reverse brake below have nothing to do: a current command
    // never shorts the motor (torque_loop.h), which is all the guard prevents.
    if (TORQUE_LOOP_ENABLED)
    {
        const torque::Output o = torqueLoop.update(torqueInputs(leftWanted, rightWanted, dt, now));
        logTorque(torqueLoop, now);
        sdLogTorque = o.torque();
        if (o.torque())
        {
            for (int side = 0; side < 2; ++side)
            {
                stopGuard[side].reset();
                logStopGuard(side, side ? rightMeasuredRPM : leftMeasuredRPM, side ? rightWanted : leftWanted, now);
            }
            vescSetCurrent(can1, motors.leftId, o.amps[0]);
            vescSetCurrent(can1, motors.rightId, o.amps[1]);
            lastSent[0] = leftWanted;
            lastSent[1] = rightWanted;
            motorTelemetry = {wheels.left, wheels.right, leftWanted, rightWanted};
            sdLogPivotWeight = wheels.pivot;
            return;
        }
    }
    const auto fresh = [now](const VescStatus &m) { return m.rpmFrames != 0 && now - m.lastRpmMs <= STOP_GUARD_FRESH_MS; };
    leftRpms = stopGuard[0].apply(leftRpms, leftMeasuredRPM, fresh(measuredMotors[0]));
    rightRpms = stopGuard[1].apply(rightRpms, rightMeasuredRPM, fresh(measuredMotors[1]));
    logStopGuard(0, leftMeasuredRPM, leftWanted, now);
    logStopGuard(1, rightMeasuredRPM, rightWanted, now);
    // Wheel hold brake (drive_constants.h STOP_GUARD_BRAKE_*): a wheel the guard is
    // holding is braked by current, sized from how far it is from what the rider
    // asked for, instead of being sent the floor setpoint. Everything else in this
    // function (lastSent, the telemetry, the guard's own state) still sees the
    // floor command, so with the setting at 0 nothing changes.
    const float holdMaxA = settings::wheelHoldBrake.get();
    // Both wheels asked the same way: backing up or stopping, not a pivot. Only
    // then the reverse brake (inside a pivot the lead limit decides who is held).
    const bool sameWay = leftWanted * rightWanted > 0.0f;
    // Reverse brake on the ASK (Mason, 21:00 on 2026-12-08, after the first build
    // with the reverse brake: "going forward to backwards is delayed still"). The
    // brake above only starts once the smoothed command has come down to the
    // wheel, and near standstill the smoother takes its time: in the game the
    // command took 0.55 s to go negative from a slow roll. So when the rider's own
    // targets ask BOTH rolling wheels to go the other way, they are braked by
    // current at once, in proportion to how hard he asks: all of the reverse brake
    // from REVERSE_BRAKE_FULL_ASK of full speed, so a lean a hair past neutral
    // does not slam it. The smoother runs on underneath and is waiting at
    // "measured - 50 RPM" when the wheels are slow enough to be driven back.
    const float askMean = 0.5f * (wheels.left + wheels.right);
    const bool askReverse = wheels.left * wheels.right > 0.0f && wheels.left * leftMeasuredRPM < 0.0f &&
                            wheels.right * rightMeasuredRPM < 0.0f && stopGuard[0].rolling() && stopGuard[1].rolling();
    const float askAmps = askReverse ? fminf(settings::reverseBrake.get(), holdMaxA) *
                                           fminf(fabsf(askMean) / (common::REVERSE_BRAKE_FULL_ASK * fullRPM), 1.0f)
                                     : 0.0f;
    const auto sendWheel = [holdMaxA, sameWay, askAmps](int side, uint8_t id, float guarded, float wanted, float measured) {
        float amps = stopGuard[side].engaged()
                         ? stopguard::holdBrakeAmps(wanted, measured, settings::wheelHoldBrakeGain.get(), holdMaxA)
                         : 0.0f;
        // Reverse brake (drive_constants.h REVERSE_BRAKE_*): asked to go the other
        // way, the wheel gets the whole current, not a share that fades as it slows.
        if (stopGuard[side].engaged() && holdMaxA > 0.0f && sameWay)
            amps = stopguard::reverseBrakeAmps(amps, wanted, measured, settings::reverseBrake.get(), holdMaxA);
        if (askAmps > amps)
            amps = askAmps;
        if (amps > 0.0f)
            vescSetBrakeCurrent(can1, id, amps);
        else
            vescSetWheelRPM(can1, id, guarded);
    };
    sendWheel(0, motors.leftId, leftRpms, leftWanted, leftMeasuredRPM);
    sendWheel(1, motors.rightId, rightRpms, rightWanted, rightMeasuredRPM);
    lastSent[0] = leftRpms;
    lastSent[1] = rightRpms;
    motorTelemetry = {wheels.left, wheels.right, leftRpms, rightRpms};
    sdLogPivotWeight = wheels.pivot;
}

// Standstill hold (drive_constants.h STANDSTILL_*). LEAN only.
static MotorTargets standstillHold(MotorTargets t, uint32_t now)
{
    static uint32_t movedAt = 0;
    static bool held = false;
    const float need = settings::standstillBreakaway.get();
    if (!(need > 0.0f))
    {
        held = false;
        return t;
    }
    const float l = fabsf(measuredMotors[0].erpm) / VESC_ERPM_PER_WHEEL_RPM;
    const float r = fabsf(measuredMotors[1].erpm) / VESC_ERPM_PER_WHEEL_RPM;
    if (l > common::STANDSTILL_STILL_RPM || r > common::STANDSTILL_STILL_RPM)
    {
        movedAt = now;
        held = false;
    }
    else if (now - movedAt >= common::STANDSTILL_HOLD_MS)
        held = true;
    if (!held)
        return t;
    if (fmaxf(fabsf(t.left), fabsf(t.right)) >= need)
    {
        held = false; // a deliberate ask: let go, and give the wheels time to start
        movedAt = now;
        return t;
    }
    return {0.0f, 0.0f};
}

ModeStateMachine modeState;
LeanDriveMode leanMode;
AssistDriveMode assistMode;

PacketSerial packetSerial;
RemoteDriveMode remoteMode;
DisarmDriveMode disarmMode;

// Laptop stop (Charles, showcase 2026-12-10: "middle click sends a stop while a
// visitor rides"). Five bytes 0x0E 'S' 'T' 'O' 'P', sent by Pit Wall through the
// tap's bridge, a few times over half a second. In any mode it takes the same
// path as an automatic disarm (rail, CoP jump): the safety brake latches (15 A
// while moving, 5 A hold, DISARM LED blinks) and the chair goes to DISARM.
// Pressing DISARM on the chair frees the wheels. A software stop: it needs the
// Teensy running and the laptop on the HC-06. It is not the hardware e-stop.
constexpr uint8_t BT_STOP_PACKET[] = {0x0E, 'S', 'T', 'O', 'P'};
static uint32_t btStopLoggedAt = 0;

static void onBluetoothPacket(const uint8_t *buffer, size_t size)
{
    if (size == sizeof(BT_STOP_PACKET) && memcmp(buffer, BT_STOP_PACKET, size) == 0)
    {
        const uint32_t now = millis();
        if (now - btStopLoggedAt > 1000)
        {
            btStopLoggedAt = now;
            telemetry::Telemetry::logf("DBG EVT %lu bt-stop mode=%s\n", static_cast<unsigned long>(now),
                                       modeName(modeState.current()));
        }
        latchSafetyBrake("bt-stop");
        modeState.requestDisarm();
        return;
    }
    // PacketSerial calls this with decoded bytes. Configuration packets enter
    // their own request slot, and ordinary remote packets keep their handler.
    if (!settings::protocol.queue(buffer, size))
        remoteMode.onPacketReceived(buffer, size);
}

static void applyRuntimeSettings()
{
    // Refresh values cached outside the registry after a successful mutation.
    // setTuning() preserves the existing PID motion and error history.
    LINEAR_TO_RPM = 60.0f / settings::wheelCircumference.get();
    motors = {settings::leftVesc.get(), settings::rightVesc.get()};
    // Buttons qualify on fixed times (button_guard.h); the debounce setting (ID 41) is retired.
    leanMode.updateResponseCurve();
    remoteMode.updateResponseCurve();
    leanMode.settingsChanged();
    const auto tuning = settings::normalPid.tuning();
    leftRPMSetpointPID.setTuning(tuning);
    rightRPMSetpointPID.setTuning(tuning);
}

// CHANGE interrupts only timestamp the line (micros() and the level read now).
// Never print, decide or command motors from an interrupt handler.
template <uint8_t Line, uint8_t Pin>
static void onButtonChange()
{
    buttonCapture.onEdge(Line, digitalReadFast(Pin) == LOW, micros(), buttonContext);
}
// Apply the knobs' current positions and report them as one text line.
// Non-CSV lines show up as console text in the debug viewer.
static void applyKnobs()
{
    userMaxSpeedMS = knobs::speedLimitMS(speedKnob.position());

    // this only prints when the knobs are moved, not all the time.
    telemetry::Telemetry::logf(
        "Knobs: speed %d/%d (%.2f m/s, raw %u)%s, profile %d/%d (raw %u)%s\n",
        speedKnob.position() + 1, knobs::Positions, userMaxSpeedMS,
        static_cast<unsigned>(speedKnob.lastRaw()), speedKnob.faulted() ? " FAULT->slowest" : "",
        profileKnob.position() + 1, knobs::Positions,
        static_cast<unsigned>(profileKnob.lastRaw()), profileKnob.faulted() ? " FAULT" : "");
}

// Save the current settings (including a freshly calibrated reach) into the
// active profile and the main bank, so they survive e-stops (Charles, 2026-11-22).
static bool saveSettingsToActiveProfile(const char *why)
{
    // Known issue 1 in docs/CONTROL-SYSTEM.md, fixed 2026-12-09 (Option A, rung 1 of
    // the ladder): Persistence::save() writes only when the store is marked dirty,
    // and only a Bluetooth change (Protocol::changed) marked it. A value set here in
    // the firmware (a flash's seed, a reach calibration) was changed in RAM, the save
    // logged mainOk=1 and wrote nothing, and the next power-on brought the old value
    // back: on 2026-12-08 the back reach 1.35 in and smoothing 0.08 s of build
    // d655fff7 were never ridden. Comparing RAM against what was last saved first
    // makes every save here real. Behaviour change: a reach calibration now survives
    // a power-off, as the comment in finishReachCalibration always said it should.
    settings::persistence.refreshDirty();
    static uint8_t payload[config::Persistence::ProfileCapacity];
    static uint8_t existing[config::Persistence::ProfileCapacity];
    uint8_t name[config::Persistence::ProfileNameSize] = {};
    bool profileOk = false;
    const size_t length = config::snapshot(settings::registry(), payload, sizeof(payload));
    if (length && activeProfile >= 0 && activeProfile < static_cast<int>(config::Persistence::ProfileCount))
    {
        if (!settings::persistence.readProfile(activeProfile, name, existing))
            snprintf(reinterpret_cast<char *>(name), sizeof(name), "Rider %d", activeProfile + 1);
        profileOk = settings::persistence.writeProfile(activeProfile, name, payload, length);
    }
    const bool mainOk = settings::persistence.save();
    telemetry::Telemetry::logf("DBG EVT %lu settings-saved why=%s profile=%d profileOk=%d mainOk=%d bytes=%u\n",
                               static_cast<unsigned long>(millis()), why, activeProfile + 1, profileOk, mainOk,
                               static_cast<unsigned>(length));
    settingsFlashUntil = millis() + SETTINGS_FLASH_MS; // the four-LED blink: saved
    return profileOk && mainOk;
}

// Live tuning store (Charles, court 2026-12-05 15:00: "every time we make a
// change to the config it needs to save to the Teensy; if we power cycle it
// must not reset"). The profile slots are full (408 of 415 bytes), so the
// settings added since 2026-12-02 were RAM only: a restart, and a profile
// selection, put them back to their defaults. At 14:22 that switched a feature
// off under a ride that was meant to test it.
//
// They now have their own small block in the EEPROM bytes between the profile
// storage and the build stamp: 'T' 'N', length, then id (2) width (1) value for
// each, then a CRC. Every RAM-only field is kept except the two that must start
// from a known state at power-on: the bench-test trigger and the regen limit.
// It is written a second after a change, in DISARM or in LEAN with both wheels
// under 3 RPM (an EEPROM write can stall the loop), and read back at boot and
// after every profile selection. A value that no longer fits its limits, or a
// block that fails its CRC, is ignored and the default stands.
//
// So from here on the chair keeps what was last SET, across restarts and across
// firmware uploads: a new default in the code only reaches a chair whose block
// is empty. To bring a default in, set it.
constexpr int TUNING_ADDR = static_cast<int>(config::Persistence::StorageSize) + 2;
constexpr size_t TUNING_MAX = 120; // 116 until 2026-12-08; the 17 fields now take 116 bytes, and 120 is the most that fits
static_assert(TUNING_ADDR + 3 + static_cast<int>(TUNING_MAX) + 2 <= E2END - 3, "tuning store overlaps the build stamp");
static uint32_t tuningChangedAt = 0;
// Charles, 16:00: Bluetooth kept dropping, so changes now go in by USB: the value
// becomes the default in the code and the firmware is flashed. For that default
// to win over what the chair has stored, raise this number in the same commit:
// a store written under another number is ignored (and overwritten at the next
// change), so the chair starts from the code's defaults.
// 5: pivot lead limit 30 (2026-12-08 21:30). From 2026-12-09 (Option A) it is 10 +
// the ladder rung (drive_constants.h OPTION_A_RUNG), so flashing another rung puts
// every stored tuning value back to that rung's defaults; 11-14 never collide with
// the 1-5 used before. With Option A off (src/options.h A_RUNG -1) it stays 5, as on
// charles/mason-fixes-6: a store written by a rung build (11-14) is then ignored
// once, and the chair starts from mason-fixes-6's defaults.
// KNOB_REV: bump on every tuning-store default change on a knob build (2026-12-09: 1 = lead 20;
// 2 = crawl pivot 15, pivot spin 70).
constexpr uint8_t KNOB_REV = 2;
constexpr uint8_t TUNING_GENERATION = (common::OPTION_A_OFF ? 5 : 10 + common::OPTION_A_RUNG) + 20 * KNOB_REV;

// Also left out: Option D's body settings (135-139, DriveSettings.cpp). Never
// saved by design, and five more floats (35 bytes) do not fit TUNING_MAX: the
// snapshot would come back empty and no tuning value would be saved at all.
static bool tuningField(const config::Field &f)
{
    return !f.info.persistent && f.id != settings::benchTest.id && f.id != settings::regenLimit.id &&
           !settings::isIntentBodySetting(f.id);
}

static size_t tuningSnapshot(uint8_t *buffer, size_t capacity)
{
    config::Writer out(buffer, capacity);
    for (const config::Field *f = settings::registry().fields(); f; f = f->next())
    {
        if (!tuningField(*f))
            continue;
        out.put(static_cast<uint16_t>(f->id));
        out.put(static_cast<uint8_t>(f->width()));
        f->value(out);
    }
    return out.good() ? out.size() : 0;
}

static void saveTuning()
{
    uint8_t block[3 + TUNING_MAX + 2] = {'T', static_cast<uint8_t>('N' + TUNING_GENERATION), 0};
    const size_t length = tuningSnapshot(block + 3, TUNING_MAX);
    if (!length)
    {
        telemetry::Telemetry::logf("DBG EVT %lu tuning-save-failed why=too-large\n", static_cast<unsigned long>(millis()));
        return;
    }
    block[2] = static_cast<uint8_t>(length);
    const uint16_t crc = config::crc16(block, 3 + length);
    memcpy(block + 3 + length, &crc, sizeof(crc));
    for (size_t i = 0; i < 3 + length + 2; ++i)
        EEPROM.update(TUNING_ADDR + static_cast<int>(i), block[i]); // only bytes that changed are written
    telemetry::Telemetry::logf("DBG EVT %lu tuning-saved bytes=%u\n", static_cast<unsigned long>(millis()),
                               static_cast<unsigned>(length));
}

// Returns how many settings were taken from the store.
static int loadTuning()
{
    uint8_t block[3 + TUNING_MAX + 2];
    for (int i = 0; i < 3; ++i)
        block[i] = EEPROM.read(TUNING_ADDR + i);
    const size_t length = block[2];
    if (block[0] != 'T' || block[1] != static_cast<uint8_t>('N' + TUNING_GENERATION) || length == 0 || length > TUNING_MAX)
        return 0;
    for (size_t i = 3; i < 3 + length + 2; ++i)
        block[i] = EEPROM.read(TUNING_ADDR + static_cast<int>(i));
    uint16_t crc;
    memcpy(&crc, block + 3 + length, sizeof(crc));
    if (crc != config::crc16(block, 3 + length))
        return 0;
    int taken = 0;
    for (size_t at = 3; at + 3 <= 3 + length;)
    {
        uint16_t id;
        memcpy(&id, block + at, sizeof(id));
        const uint8_t width = block[at + 2];
        at += 3;
        if (at + width > 3 + length)
            break;
        config::Field *f = settings::registry().find(id);
        if (f && tuningField(*f) && f->width() == width && f->update(block + at, width))
            ++taken;
        at += width;
    }
    return taken;
}

// LOG ONLY (Option A, 2026-12-09). The values the ride actually runs on, at boot
// and after every profile selection, so each SD log says whether a flash's
// settings arrived. On 2026-12-08 the forward smoothing and back reach a flash
// was meant to set never did, and that could only be worked out afterwards by
// replaying the logs. One line, about 230 bytes.
//   DBG TUNE <ms> why=<boot|profile|periodic> rung=<OPTION_A_RUNG> gen=<TUNING_GENERATION>
//     lowTau kd jerk dz reachF reachB reachL reachR brakeComp launchComp turnComp
//     holdA holdGain revBrake breakaway lead drift driftSet carry crawl spin pivRate turnTau turnRate
// Also why=periodic, 10 s after the last one (logSettingsInForce, 2026-12-09).
// When the last long log line (DBG BOOT/options, SET, TUNE) went out. The
// periodic SET and TUNE wait until this is LongLineGapMs old, so they never
// go out in the same loop as each other or the 5 s boot line. Shorter than
// the 200 ms a SET change line needs, so a burst of changes can't starve them.
static uint32_t lastLongLineMs = 0;
constexpr uint32_t LongLineGapMs = 100;
constexpr uint32_t PeriodicTuneMs = 10000;
static uint32_t lastTuneLineMs = 0;
static void logTuning(const char *why)
{
    lastTuneLineMs = lastLongLineMs = millis();
    telemetry::Telemetry::logf("DBG TUNE %lu why=%s rung=%d gen=%u lowTau=%.3f kd=%.2f jerk=%.0f dz=%.2f reach=%.2f/%.2f/%.2f/%.2f "
                               "comp=%.3f/%.3f/%.3f hold=%.1f/%.2f rev=%.1f brk=%.2f lead=%.0f drift=%.0f/%.2f carry=%.2f "
                               "crawl=%.0f spin=%.0f pivRate=%.0f turn=%.3f/%.0f\n",
                               static_cast<unsigned long>(millis()), why, common::OPTION_A_RUNG,
                               static_cast<unsigned>(TUNING_GENERATION), settings::normalPid.lowTau.get(),
                               settings::normalPid.kd.get(), settings::normalPid.maxJerk.get(), settings::cornerDeadzone.get(),
                               settings::reachForward.get(), settings::reachBack.get(), settings::reachLeft.get(),
                               settings::reachRight.get(), settings::brakeLeanComp.get(), settings::launchLeanComp.get(),
                               settings::turnLeanComp.get(), settings::wheelHoldBrake.get(), settings::wheelHoldBrakeGain.get(),
                               settings::reverseBrake.get(), settings::standstillBreakaway.get(), settings::pivotLeadLimit.get(),
                               settings::pivotDriftGain.get(), settings::pivotDriftSetPoint.get(), settings::turnCarrySpeed.get(),
                               settings::crawlPivotSpeed.get(), settings::pivotSpinSpeed.get(), settings::pivotTurnRate.get(),
                               settings::turnResponseTime.get(), settings::turnMaxRate.get());
}

// LOG ONLY (2026-12-09): DBG SET, the compensation values in force (settings_line.h
// has the format). Called every loop: a line at the first call (boot), on every
// entry to LEAN, once a change to any of them has settled for 200 ms, and 10 s
// after the last line (why=periodic, 2026-12-09: Bluetooth connects ~15 s after
// power-on and drops ~20% of lines, so boot and LEAN-entry lines went missing).
// Then the DBG TUNE line on the same footing.
static void logSettingsInForce()
{
    static setline::Tracker tracker;
    static common::mode lastMode = DISARM;
    const common::mode mode = modeState.current();
    const bool enteredLean = mode == LEAN && lastMode != LEAN;
    lastMode = mode;
    const float v[setline::Count] = {
        settings::brakeLeanComp.get(),    settings::brakeTurnFade.get(),  settings::launchLeanComp.get(),
        settings::turnLeanComp.get(),     settings::reachForward.get(),   settings::reachBack.get(),
        settings::reachLeft.get(),        settings::reachRight.get(),     settings::intentForwardGain.get(),
        settings::intentSideGain.get(),   settings::intentYawGain.get(),  settings::intentBodyHz.get(),
        settings::intentBodyDamping.get()};
    const uint32_t now = millis();
    const char *why = tracker.update(v, now, enteredLean, now - lastLongLineMs >= LongLineGapMs);
    if (why)
    {
        char line[200];
        const int length = setline::format(line, sizeof(line), now, why, v, options::D_INTENT);
        if (length > 0 && static_cast<size_t>(length) < sizeof(line))
        {
            telemetry::Telemetry::logf("%s", line);
            lastLongLineMs = now;
        }
        return;
    }
    if (now - lastTuneLineMs >= PeriodicTuneMs && now - lastLongLineMs >= LongLineGapMs)
        logTuning("periodic");
}

static bool activateProfile(int slot)
{
    if (!settings::protocol.selectProfile(slot))
        return false;
    activeProfile = slot;
    loadTuning(); // a profile selection puts the RAM-only settings back to defaults: bring the stored ones back
    applyRuntimeSettings();
    leanMode.reset();
    leanMode.resetDynamicGains();
    assistMode.reset();
    leftRPMSetpointPID.reset();
    rightRPMSetpointPID.reset();
    motorTelemetry = {};
    for (auto &motor : measuredMotors)
        motor = {};
    telemetry::Telemetry::logf("DBG EVT %lu profile slot=%d\n", static_cast<unsigned long>(millis()), slot + 1);
    logTuning("profile");
    return true;
}

static void updateProfileLED()
{
    constexpr uint32_t pulseMs = 200;
    constexpr uint32_t gapMs = 2000;
    static bool wasSelecting = false;
    static int displayedProfile = knobs::Invalid;
    static uint32_t cycleStart = 0;
    const uint32_t now = millis();
    const bool selecting = pendingProfile != knobs::Invalid;
    if (displayedProfile != activeProfile || (wasSelecting && !selecting))
    {
        displayedProfile = activeProfile;
        cycleStart = now;
    }
    wasSelecting = selecting;

    bool ledOn = selecting;
    if (!selecting && activeProfile != knobs::Invalid)
    {
        const uint32_t burstMs = (2 * (activeProfile + 1) - 1) * pulseMs;
        const uint32_t phase = (now - cycleStart) % (burstMs + gapMs);
        cycleStart = now - phase;
        ledOn = phase < burstMs && phase % (2 * pulseMs) < pulseMs;
    }
    digitalWrite(PIN_CONNECTED_LED, ledOn ? HIGH : LOW);
}

static void updateKnobs()
{
    static uint32_t lastSampleMs = 0;
    const uint32_t now = millis();
    if (now - lastSampleMs < knobs::SampleMs)
        return;
    lastSampleMs = now;

    const bool speedChanged = speedKnob.update(analogRead(PIN_SPEED), now);
    const bool profileChanged = profileKnob.update(analogRead(PIN_ACCEL), now);
    if (profileKnob.settled() && profileKnob.position() != lastProfilePosition)
    {
        lastProfilePosition = profileKnob.position();
        pendingProfile = lastProfilePosition;
    }
    if (speedChanged || profileChanged)
        applyKnobs();
}
// After an upload the chair chases its four mode LEDs three times, so the riders
// can see the new firmware took (Charles, 2026-11-22). An ordinary power-on with
// the same firmware doesn't. The build stamp (a hash of src/, tools/build_stamp.py)
// is kept in the last 4 EEPROM bytes, past the settings storage.
static bool firmwareIsNew = false;
static void newFirmwareSignal()
{
    constexpr int addr = E2END - 3;
    static_assert(E2END - 3 >= static_cast<int>(config::Persistence::StorageSize), "build stamp overlaps settings");
    uint32_t stored = 0;
    for (int i = 0; i < 4; ++i)
        stored |= static_cast<uint32_t>(EEPROM.read(addr + i)) << (8 * i);
    firmwareIsNew = stored != BUILD_STAMP;
    if (!firmwareIsNew)
        return;
    const uint8_t pins[] = {common::PIN_LEAN_LED, common::PIN_DISARM_LED, common::PIN_REMOTE_LED, common::PIN_CAL_LED};
    for (int round = 0; round < 3; ++round)
        for (uint8_t pin : pins)
        {
            digitalWrite(pin, HIGH);
            delay(70);
            digitalWrite(pin, LOW);
        }
    for (int i = 0; i < 4; ++i)
        EEPROM.update(addr + i, (BUILD_STAMP >> (8 * i)) & 0xFF);
}

void setup()
{
    // Once-a-second lines each have their own 20 Hz tick (publishTelemetry), so
    // the largest single tick is a 20 Hz group (CSV ≈95, DBG R ≈30, COP ≈35,
    // M ≈75) plus DBG VVAL ≈260: ≈ 500 bytes. A 50 ms tick drains ≈ 576 bytes
    // at 115200 baud. Telemetry drops whole lines rather than block when this is
    // full and counts them (DBG SYS drop=).
    static uint8_t bluetoothTxBuffer[1024];

    // set up serial and telemetry stuff
    Serial.begin(115200);
    Serial1.begin(115200);
    Serial1.addMemoryForWrite(bluetoothTxBuffer, sizeof(bluetoothTxBuffer));
    // A VESC patch request is up to ≈106 framed bytes; the default 64-byte RX
    // buffer would overflow if one arrived during a slow loop (an EEPROM save).
    static uint8_t bluetoothRxBuffer[256];
    Serial1.addMemoryForRead(bluetoothRxBuffer, sizeof(bluetoothRxBuffer));
    // From the first line on: events are kept in RAM until the card is open.
    if (SD_LOG_ENABLED)
        telemetry::Telemetry::setSink(sdstore::addLine);
    settings::protocol.setExtension(extensionCommand);
    packetSerial.setStream(&Serial1);
    packetSerial.setPacketHandler(onBluetoothPacket);

    // setup led's
    pinMode(common::PIN_CAL_LED, OUTPUT);
    pinMode(common::PIN_REMOTE_LED, OUTPUT);
    pinMode(common::PIN_LEAN_LED, OUTPUT);
    pinMode(common::PIN_DISARM_LED, OUTPUT);
    pinMode(common::PIN_CONNECTED_LED, OUTPUT);
    newFirmwareSignal();

    settings::persistence.load();
    // First boot of a Teensy that has never run this firmware (2026-12-05: the
    // chair's Teensy died, its 5 V input shorted after the battery was cut with
    // the wheels still turning, and a new one went in with an empty EEPROM).
    // The SAVED settings the old one held are put in once, so the new one drives
    // like it with nothing to re-enter; after that they are ordinary saved
    // settings again. One marker byte between the profile storage and the
    // tuning store says it has been done. The defaults in DriveSettings.cpp and
    // lean_layout.h stay as they are (tests and replay tools read them).
    {
        constexpr int SEED_ADDR = static_cast<int>(config::Persistence::StorageSize) + 1;
        constexpr uint8_t SEED_DONE = 0xA5;
        // Saved settings changed by a flash (Charles 2026-12-05: changes go in by
        // USB). A second marker value: applied once, on the first boot of the
        // first build that carries it, then they are ordinary saved settings.
        constexpr uint8_t SEED_DONE_2 = 0xA6;
        // Option A (2026-12-09): one marker per ladder rung, 0xB0 + OPTION_A_RUNG.
        // The second seed above (0xA6, 2026-12-08 21:00: lowTau 0.08, reachBack
        // 1.35) never reached a ride. It changed the values in RAM and asked for a
        // save, but Persistence::save() writes only when the store is marked dirty,
        // and only a Bluetooth change marks it (Protocol::changed). So the save
        // logged mainOk=1 and wrote nothing, and from the next power-on the chair
        // was back on 0.15 s and 1.59 in: the SD replay of every later ride fits
        // lowTau 0.15 and reach 1.88/1.59. saveSettingsToActiveProfile now calls
        // refreshDirty() itself (known issue 1); the calls here say so where it matters.
        // reachBack 1.35 is dropped: with the reverse curve at 1.2 the leans Mason
        // made already ask 0.9-1.5 m/s at 1.59 (docs/tuning-options/OPTION-A-refine.md).
        // Option A off (src/options.h A_RUNG -1): the two seeds exactly as on
        // charles/mason-fixes-6, with one exception. A Teensy that has run an Option
        // A rung (marker 0xB0-0xB9) counts as seeded: mason-fixes-6's code would
        // take that marker for an empty EEPROM and re-run the 12/05 seed over the
        // rider's reach and empty-plate calibration (2026-12-09, options-integrated).
        // With the save fix the 0xA6 seed now persists; on the chair as it stood on
        // 2026-12-08 (d655fff7 had already written 0xA6) neither seed runs.
        const uint8_t markNow = EEPROM.read(SEED_ADDR);
        if (common::OPTION_A_OFF && markNow == SEED_DONE)
        {
            const auto setFloat = [](config::Field &f, float v) { f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); };
            // Mason, 21:00 on 2026-12-08: backing up is still delayed, and he wants
            // to "zip back a little faster".
            setFloat(settings::normalPid.lowTau, 0.08f); // forward smoothing near standstill: 0.15 s since 12/05; 0.07 was ridden on 12/02
            setFloat(settings::reachBack, 1.35f);        // 1.59 in: the same lean back now asks about a fifth more
            EEPROM.update(SEED_ADDR, SEED_DONE_2);
            settingsChangedAt = millis();
            telemetry::Telemetry::logf("DBG EVT %lu settings-seeded gen=2 lowTau=0.08 reachBack=1.35\n", static_cast<unsigned long>(millis()));
        }
        else if (common::OPTION_A_OFF && markNow != SEED_DONE_2 && !(markNow >= 0xB0 && markNow <= 0xB9))
        {
            const auto setFloat = [](config::Field &f, float v) { f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); };
            const auto setCount = [](config::Field &f, uint16_t v) { f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); };
            setFloat(settings::reachForward, 1.88f); // the ride Mason liked on 12/02, pinned all of 12/05
            setFloat(settings::reachBack, 1.59f);
            setFloat(settings::reachLeft, 1.90f);
            setFloat(settings::reachRight, 1.90f);
            setCount(settings::emptyPlateF, 391);
            setCount(settings::emptyPlateB, 406);
            setCount(settings::emptyPlateL, 427);
            setCount(settings::emptyPlateR, 400);
            setFloat(settings::normalPid.kd, 0.5f);         // NORMAL wheel smoother, as saved on the old Teensy
            setFloat(settings::normalPid.maxJerk, 2500.0f); // (the code defaults are 2 and 500)
            EEPROM.update(SEED_ADDR, SEED_DONE);
            settingsChangedAt = millis(); // saved to EEPROM two seconds into DISARM, like any change
            telemetry::Telemetry::logf("DBG EVT %lu settings-seeded\n", static_cast<unsigned long>(millis()));
        }
        // Option A on: Option A's own seeds below. With A off, seedMark is pinned so
        // that neither block below runs.
        constexpr uint8_t SEED_RUNG = 0xB0 + (common::OPTION_A_OFF ? 0 : common::OPTION_A_RUNG);
        const uint8_t seedMark = common::OPTION_A_OFF ? SEED_DONE : EEPROM.read(SEED_ADDR);
        const bool seededBefore = seedMark == SEED_DONE || seedMark == SEED_DONE_2 || (seedMark >= 0xB0 && seedMark <= 0xB9);
        if (!seededBefore)
        {
            const auto setFloat = [](config::Field &f, float v) { f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); };
            const auto setCount = [](config::Field &f, uint16_t v) { f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); };
            setFloat(settings::reachForward, 1.88f); // the ride Mason liked on 12/02, pinned all of 12/05
            setFloat(settings::reachBack, 1.59f);
            setFloat(settings::reachLeft, 1.90f);
            setFloat(settings::reachRight, 1.90f);
            setCount(settings::emptyPlateF, 391);
            setCount(settings::emptyPlateB, 406);
            setCount(settings::emptyPlateL, 427);
            setCount(settings::emptyPlateR, 400);
            setFloat(settings::normalPid.kd, 0.5f);         // NORMAL wheel smoother, as saved on the old Teensy
            setFloat(settings::normalPid.maxJerk, 2500.0f); // (the code defaults are 2 and 500)
            EEPROM.update(SEED_ADDR, SEED_DONE);
            settingsChangedAt = millis(); // saved to EEPROM two seconds into DISARM, like any change
            settings::persistence.refreshDirty(); // without this the save writes nothing (see the rung seed below)
            telemetry::Telemetry::logf("DBG EVT %lu settings-seeded\n", static_cast<unsigned long>(millis()));
        }
        if (!common::OPTION_A_OFF && EEPROM.read(SEED_ADDR) != SEED_RUNG)
        {
            const auto setFloat = [](config::Field &f, float v) { f.update(reinterpret_cast<const uint8_t *>(&v), sizeof(v)); };
            setFloat(settings::normalPid.lowTau, common::LEAN_FORWARD_LOW_TAU_RUNG_S);
            setFloat(settings::normalPid.kd, common::LEAN_FORWARD_KD_SAVED);
            setFloat(settings::normalPid.maxJerk, common::LEAN_FORWARD_JERK_SAVED);
            EEPROM.update(SEED_ADDR, SEED_RUNG);
            settingsChangedAt = millis();         // saved two seconds into DISARM
            settings::persistence.refreshDirty(); // marks the store changed, so that save writes
            telemetry::Telemetry::logf("DBG EVT %lu settings-seeded rung=%d lowTau=%.3f kd=%.2f jerk=%.0f\n",
                                       static_cast<unsigned long>(millis()), common::OPTION_A_RUNG,
                                       common::LEAN_FORWARD_LOW_TAU_RUNG_S, common::LEAN_FORWARD_KD_SAVED,
                                       common::LEAN_FORWARD_JERK_SAVED);
        }
    }
    const int tuningTaken = loadTuning();
    telemetry::Telemetry::logf("DBG EVT %lu tuning-loaded n=%d\n", static_cast<unsigned long>(millis()), tuningTaken);
    modeState.begin(settings::defaultMode.get());
    if (modeState.selected() == LEAN)
        leanMode.reset();
    applyRuntimeSettings();

    leanMode.resetDynamicGains();

    // user input
    analogReadResolution(12);
    analogReadAveraging(4);
    // Take the knobs' power-on positions before the first drive tick. An
    // invalid reading leaves that knob at its slowest position.
    speedKnob.seed(analogRead(PIN_SPEED), millis());
    const auto profileRaw = analogRead(PIN_ACCEL);
    profileKnob.seed(profileRaw, millis());
    lastProfilePosition = knobs::classify(profileRaw);
    if (lastProfilePosition != knobs::Invalid)
        activateProfile(lastProfilePosition);
    logTuning("boot");
    applyKnobs();
    // Buttons pull their line to GND. A line already LOW at power-on counts as
    // held, not as a press.
    for (int l = 0; l < btnguard::Lines; ++l)
        pinMode(buttonPins[l], INPUT_PULLUP);
    delayMicroseconds(50); // let the pull-ups charge the lines
    noInterrupts();
    for (int l = 0; l < btnguard::Lines; ++l)
    {
        const bool low = digitalRead(buttonPins[l]) == LOW;
        buttonCapture.seed(l, low, micros());
        if (low)
            buttonGuard.seedHeld(l, buttonCapture.line(l).startUs);
        if (low && l == btnguard::Cal)
            calHold.seedHeld();
    }
    interrupts();
    attachInterrupt(digitalPinToInterrupt(PIN_LEAN_BUTTON), onButtonChange<btnguard::Lean, PIN_LEAN_BUTTON>, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_REMOTE_BUTTON), onButtonChange<btnguard::Remote, PIN_REMOTE_BUTTON>, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_DISARM_BUTTON), onButtonChange<btnguard::Disarm, PIN_DISARM_BUTTON>, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_CAL_BUTTON), onButtonChange<btnguard::Cal, PIN_CAL_BUTTON>, CHANGE);

    // The SD card log: starts its thread, which mounts the card and opens this
    // boot's file on its own time (sd_store.h). Nothing here waits for the card.
    sdstore::begin(BUILD_STAMP, SD_LOG_ENABLED);

    // motors
    vescBegin(can1);
    delay(200);
    telemetry::Telemetry::logf("Mode: %s\n", modeName(modeState.current()));
    telemetry::Telemetry::logf("Setup successful, ready to drive.\n");
}

// The latest VESC status, for the DBG BTN context and the CAL stopped-check.
static float wheelRPM(int side) { return measuredMotors[side].erpm / VESC_ERPM_PER_WHEEL_RPM; }
static float batteryVolts()
{
    // STATUS_5 when the VESC sends it (can_status_msgs_r2), else the last GET_VALUES reply.
    for (int i = 0; i < 2; ++i)
        if (measuredMotors[i].inputVoltage > 0.0f)
            return measuredMotors[i].inputVoltage;
    for (int i = 0; i < 2; ++i)
        if (vescMonitor.side(i).have)
            return vescMonitor.side(i).values.inputVoltage;
    return 0.0f;
}

static btnguard::Motion chairMotion(uint32_t now)
{
    btnguard::Motion m;
    const auto fresh = [now](const VescStatus &v) {
        return v.rpmFrames != 0 && now - v.lastRpmMs <= common::CAL_STATUS_FRESH_MS;
    };
    m.fresh = fresh(measuredMotors[0]) && fresh(measuredMotors[1]);
    m.rpmL = wheelRPM(0);
    m.rpmR = wheelRPM(1);
    // Commanded: the larger of the target and the RPM last sent (0 outside LEAN/REMOTE).
    m.cmdL = max(fabsf(motorTelemetry.leftTargetRPM), fabsf(motorTelemetry.leftSmoothedRPM));
    m.cmdR = max(fabsf(motorTelemetry.rightTargetRPM), fabsf(motorTelemetry.rightSmoothedRPM));
    return m;
}

// One DBG BTN line per finished LOW pulse, at most BUTTON_LOG_PER_S a second:
//   DBG BTN <ms> src=<line> us=<µs LOW> q=<1 the qualified press itself|0> k=<p press|b bounce|g glitch>
//           mode=<mode> imL= imR= (motor A) iinL= iinR= (battery A) rpmL= rpmR= vin=
// <ms> is when the pulse started; the context is the latest VESC status at that moment.
// The rest are counted per line (DBG IO bd=). During a bench run each pulse also
// goes into the run's log (DBG BENCH btn).
static void logButtonPulses(uint32_t nowMs, uint32_t nowUs)
{
    btnguard::Classified c;
    while (buttonGuard.pop(c))
    {
        const btnguard::Pulse &p = c.pulse;
        const bool press = c.kind == btnguard::Kind::Press;
        benchRoutine.noteButton(nowMs, btnguard::lineName(p.line), p.us(), press);
        if (!buttonLog.allow(nowMs))
        {
            buttonGuard.noteDropped(p.line);
            continue;
        }
        const btnguard::Context &x = p.ctx;
        char line[176];
        snprintf(line, sizeof(line),
                 "DBG BTN %lu src=%s us=%lu q=%d k=%c mode=%s imL=%.1f imR=%.1f iinL=%.1f iinR=%.1f rpmL=%.1f "
                 "rpmR=%.1f vin=%.1f\n",
                 static_cast<unsigned long>(nowMs - (nowUs - p.startUs) / 1000), btnguard::lineName(p.line),
                 static_cast<unsigned long>(p.us()), press ? 1 : 0, btnguard::kindLetter(c.kind),
                 modeName(static_cast<mode>(x.mode)), x.imL, x.imR, x.iinL, x.iinR, x.rpmL, x.rpmR, x.vin);
        // Leave room for a whole 20 Hz tick (≈ 500 bytes, see setup()): a noisy
        // line must never crowd out the telemetry rows. ~110 bytes x 20/s is ~40%
        // of the HC-06's practical ~5.8 kB/s, so under load DBG BTN yields (bd=).
        constexpr size_t TickHeadroom = 512;
        if (!telemetry::Telemetry::hasRoom(strlen(line) + TickHeadroom))
        {
            buttonGuard.noteDropped(p.line);
            continue;
        }
        telemetry::Telemetry::logf("%s", line);
    }
}

// Interrupt timestamps -> qualified presses and releases (button_guard.h).
// Returns micros() at the sample; fills the raw levels and the lines' states.
static uint32_t updateButtonGuard(bool rawLow[btnguard::Lines], btnguard::Capture::LineState lines[btnguard::Lines])
{
    static btnguard::Pulse done[btnguard::Capture::RingSize];
    btnguard::Context context;
    context.mode = static_cast<uint8_t>(modeState.current());
    context.imL = measuredMotors[0].current;
    context.imR = measuredMotors[1].current;
    context.iinL = measuredMotors[0].inputCurrent;
    context.iinR = measuredMotors[1].inputCurrent;
    context.rpmL = wheelRPM(0);
    context.rpmR = wheelRPM(1);
    context.vin = batteryVolts();
    size_t count = 0;
    noInterrupts();
    buttonContext = context;
    while (count < btnguard::Capture::RingSize && buttonCapture.pop(done[count]))
        ++count;
    for (int l = 0; l < btnguard::Lines; ++l)
    {
        lines[l] = buttonCapture.line(l);
        rawLow[l] = digitalReadFast(buttonPins[l]) == LOW;
    }
    const uint32_t nowUs = micros();
    interrupts();
    buttonGuard.update(nowUs, lines, rawLow, done, count);
    return nowUs;
}

// The CAL rule (drive_constants.h CAL_HOLD_MS): a calibration starts once the
// CAL press qualifies while LEAN is active and the
// chair is stopped. Returns true when it should start now.
static bool updateCalHold(uint32_t nowMs, uint32_t nowUs, bool rawLow, const btnguard::Capture::LineState &line)
{
    const bool held = buttonGuard.held(btnguard::Cal);
    const uint32_t lowMs = held && line.low && rawLow ? (nowUs - line.startUs) / 1000 : 0;
    // How long the press was down (at its release), for the log.
    const uint32_t heldMs = (line.endUs - buttonGuard.pressStartUs(btnguard::Cal)) / 1000;
    const bool armed = modeState.selected() == LEAN && modeState.current() == LEAN;
    const btnguard::Motion motion = chairMotion(nowMs);
    const auto result = calHold.update(held, buttonGuard.released(btnguard::Cal), lowMs, armed, motion);
    using R = btnguard::CalHold::Result;
    if (result == R::Start)
    {
        calibrationPressedAt = nowMs - lowMs; // when this unbroken LOW began
        telemetry::Telemetry::logf("DBG EVT %lu cal-hold-start held_ms=%lu rpmL=%.1f rpmR=%.1f\n",
                                   static_cast<unsigned long>(nowMs), static_cast<unsigned long>(lowMs), motion.rpmL,
                                   motion.rpmR);
    }
    else if (result != R::None)
        // DBG EVT <ms> cal-ignored why=short|moving|stale held_ms= rpmL= rpmR= (stale: no fresh VESC status)
        telemetry::Telemetry::logf("DBG EVT %lu cal-ignored why=%s held_ms=%lu rpmL=%.1f rpmR=%.1f\n",
                                   static_cast<unsigned long>(nowMs), btnguard::resultName(result),
                                   static_cast<unsigned long>(result == R::Short ? heldMs : lowMs), motion.rpmL,
                                   motion.rpmR);
    if (result == R::Start)
        calFeedback.clear();
    else if (result != R::None)
        calFeedback.show(nowMs, false);
    return result == R::Start;
}

// Hardware adapter: the state machine owns all pending presses and timers.
// Its Button.edge used to be the raw FALLING-edge interrupt, latched as a
// "pending" press until ezButton's 50 ms debounce confirmed it. Now edge and
// pressed are both the qualified press, so nothing latches on a spike.
static void updateModeInputs()
{
    bool rawLow[btnguard::Lines];
    btnguard::Capture::LineState lines[btnguard::Lines];
    const uint32_t nowUs = updateButtonGuard(rawLow, lines);
    const uint32_t nowMs = millis();
    // DBG EVT btn <line> down|up for every qualified press and release.
    for (int l = 0; l < btnguard::Lines; ++l)
        if (buttonGuard.pressed(l) || buttonGuard.released(l))
            telemetry::Telemetry::logf("DBG EVT %lu btn %s %s\n", static_cast<unsigned long>(nowMs),
                                       btnguard::lineName(l), buttonGuard.pressed(l) ? "down" : "up");
    const bool calStart = updateCalHold(nowMs, nowUs, rawLow[btnguard::Cal], lines[btnguard::Cal]);
    logButtonPulses(nowMs, nowUs);

    ModeStateMachine::Inputs input;
    const auto button = [](int l) {
        ModeStateMachine::Button b;
        b.edge = b.pressed = buttonGuard.pressed(l);
        b.released = buttonGuard.released(l);
        return b;
    };
    input.lean = button(btnguard::Lean);
    input.remote = button(btnguard::Remote);
    input.disarm = button(btnguard::Disarm);
    if (input.disarm.pressed && modeState.current() == DISARM)
        releaseSafetyBrake("disarm-press");
    input.calibrate.pressed = calStart;
    input.calibrate.released = buttonGuard.released(btnguard::Cal);
    input.leanHeld = rawLow[btnguard::Lean];
    input.profileSettled = profileKnob.settled();
    input.pendingProfile = pendingProfile;
    // No power-on button hold for the regen limit any more (2026-12-15): it is
    // raised to the 7.5 A baseline in any mode as soon as both VESCs have been
    // read (updateRegen), so arming early no longer leaves the rider at 3 A.
    input.calibrationActive = leanMode.calibrationActive();
    const mode selectedBefore = modeState.selected();
    // Refresh only the seat reading, leaving the control/telemetry sample intact.
    if (modeState.needsSeatSample(input))
        leanMode.sampleSensors(/*seatOnly=*/true);
    input.seated = leanMode.isSeated();
    const auto actions = modeState.update(input, millis());
    if (modeState.selected() != selectedBefore)
        telemetry::Telemetry::logf("DBG EVT %lu select %s->%s cur=%s seated=%d\n", static_cast<unsigned long>(millis()),
                                   modeName(selectedBefore), modeName(modeState.selected()),
                                   modeName(modeState.current()), input.seated ? 1 : 0);
    if (actions.resetRemote)
        remoteMode.reset();
    if (actions.resetAssist)
        assistMode.reset();
    if (actions.activateProfile != ModeStateMachine::NoProfile)
    {
        if (!activateProfile(actions.activateProfile))
            telemetry::Telemetry::logf("Profile %d unavailable; keeping current settings.\n", actions.activateProfile + 1);
        pendingProfile = knobs::Invalid;
    }
}

static void updateModeLEDs()
{
    const uint32_t now = millis();
    const bool feedback = calFeedback.displaying(now) && !benchRoutine.active();
    const bool panelFailure = feedback && calFeedback.panelFailure(modeState.current() == DISARM, safetyBrake);
    if (panelFailure || (!feedback && static_cast<int32_t>(settingsFlashUntil - now) > 0))
    {
        const uint8_t on = (panelFailure ? calFeedback.on(now) : (now / 150) % 2) ? HIGH : LOW;
        digitalWrite(common::PIN_LEAN_LED, on);
        digitalWrite(common::PIN_DISARM_LED, on);
        digitalWrite(common::PIN_REMOTE_LED, on);
        digitalWrite(common::PIN_CAL_LED, on);
        return;
    }
    switch (modeState.current())
    {
    case LEAN:
        digitalWrite(common::PIN_LEAN_LED, HIGH);
        digitalWrite(common::PIN_DISARM_LED, LOW);
        digitalWrite(common::PIN_REMOTE_LED, LOW);
        digitalWrite(common::PIN_CAL_LED, (feedback ? calFeedback.on(now) : leanMode.calibrationLEDOn(now)) ? HIGH : LOW);
        break;

    case REMOTE:
        digitalWrite(common::PIN_LEAN_LED, LOW);
        digitalWrite(common::PIN_DISARM_LED, LOW);
        digitalWrite(common::PIN_REMOTE_LED, HIGH);
        digitalWrite(common::PIN_CAL_LED, LOW);
        break;
    case DISARM:
        digitalWrite(common::PIN_LEAN_LED, LOW);
        // Blinking = the safety brake is holding the wheels; steady = wheels free.
        digitalWrite(common::PIN_DISARM_LED, safetyBrake ? ((millis() / 200) % 2 ? HIGH : LOW) : HIGH);
        digitalWrite(common::PIN_REMOTE_LED, LOW);
        // Fast CAL blink: the bench test is driving the motors.
        digitalWrite(common::PIN_CAL_LED, (feedback ? calFeedback.on(now) : benchRoutine.active() && (now / 100) % 2) ? HIGH : LOW);
        break;
    case ASSIST:
        digitalWrite(common::PIN_LEAN_LED, LOW);
        digitalWrite(common::PIN_DISARM_LED,
                     modeState.assistLEDOn(millis()) ? HIGH : LOW);
        digitalWrite(common::PIN_REMOTE_LED, LOW);
        digitalWrite(common::PIN_CAL_LED, LOW);
        break;
    default:
        break;
    }
}

static void applySeatedLatch()
{
    // Charles 2026-12-01 (riders are seatbelted, e-stop in hand): an empty seat
    // while armed only logs (DBG EVT would-disarm why=seat-empty, at most 1/s); the
    // chair stays in its mode. LEAN itself commands nothing without a valid seat
    // load. REMOTE is available with an empty seat.
    bool seated = leanMode.isSeated();
    static uint32_t lastWouldSeat = 0;
    if (!seated && common::SENSOR_FAULTS_LOG_ONLY &&
        modeState.current() != DISARM && modeState.current() != REMOTE)
    {
        if (millis() - lastWouldSeat >= 1000)
        {
            lastWouldSeat = millis();
            telemetry::Telemetry::logf("DBG EVT %lu would-disarm why=seat-empty mode=%s\n",
                                       static_cast<unsigned long>(lastWouldSeat), modeName(modeState.current()));
        }
        seated = true;
    }
    const auto transition = modeState.applySeat(seated, millis());
    if (!transition.changed)
        return;
    calFeedback.clear();
    // Clear old motion on every entry to Disarm, including the mode button.
    if (modeState.current() == DISARM)
    {
        leanMode.cancelCalibration();
        leftRPMSetpointPID.reset();
        rightRPMSetpointPID.reset();
        assistMode.reset();
    }
    if (transition.resetLean)
        leanMode.reset();
    if (transition.seatDisarm)
        latchSafetyBrake("seat-empty");
    if (modeState.current() != DISARM)
        releaseSafetyBrake("mode");
    telemetry::Telemetry::logf("Mode: %s\n", modeName(modeState.current()));
    telemetry::Telemetry::logf("DBG EVT %lu mode %s sel=%s why=%s\n", static_cast<unsigned long>(millis()),
                               modeName(modeState.current()), modeName(modeState.selected()),
                               transition.seatDisarm ? "seat-empty" : "selected");
}

// One bench-test tick (bench_test.h): its gates and abort checks see the mode,
// seat, buttons, safety brake and both VESCs. Clears the setting when it ends.
static bench::Output updateBench(uint32_t now)
{
    bench::Inputs in;
    in.nowMs = now;
    in.requested = settings::benchTest.get() != bench::Request::Off;
    in.mode = modeState.current();
    in.seated = leanMode.isSeated();
    in.safetyBrake = safetyBrake;
    in.vescBusy = vescJobActive();
    for (int i = 0; i < 2; ++i)
    {
        const VescStatus &m = measuredMotors[i];
        in.fresh[i] = m.rpmFrames != 0 && now - m.lastRpmMs <= bench::VescSilentMs;
        const vescmon::Side &values = vescMonitor.side(i);
        in.fault[i] = values.have ? values.values.fault : 0;
        in.faultEpisodes[i] = values.faults;
        in.rpm[i] = m.erpm / VESC_ERPM_PER_WHEEL_RPM;
        in.current[i] = m.current;
    }
    if (TORQUE_LOOP_ENABLED)
    {
        // Option B: the current sign check (torque_bench.h) runs first; the bench
        // steps start only once it has passed for this request.
        if (!in.requested)
            torqueSignCheck.clear();
        else if (!torqueSignCheck.passed() && !benchRoutine.active())
        {
            if (!torqueSignCheck.active() && !torqueSignCheck.failed())
                torqueSignCheck.start(in);
            const torque::SignCheck::Output sc = torqueSignCheck.update(in);
            if (torqueSignCheck.failed())
                settings::benchTest.reset();
            bench::Output out;
            out.cmd = sc.cmd == torque::SignCheck::Cmd::Current   ? bench::Cmd::Current
                      : sc.cmd == torque::SignCheck::Cmd::Brake   ? bench::Cmd::Brake
                      : sc.cmd == torque::SignCheck::Cmd::Release ? bench::Cmd::Release
                                                                  : bench::Cmd::None;
            out.value = sc.value;
            return out;
        }
    }
    const bench::Output out = benchRoutine.update(in);
    if (out.clearRequest)
        settings::benchTest.reset(); // RAM only; the dashboard shows OFF on its next read
    return out;
}

static void updateDrive()
{
    // rate limit the loop.
    // this is placed right before the motor communication and pid smoothing because pid needs to run at a fixed rate.
    static uint32_t tSend = 0;
    const uint32_t now = millis();
    const uint32_t period = settings::controlPeriod.get();
    if (now - tSend < period)
    {
        return;
    }
    noteControlTick(now - tSend);
    tSend = now;

    const bool calibrationRequested = modeState.takeCalibrationRequest();
    if (modeState.requiresSeat())
        leanMode.sampleSensors();
    // On (Charles, 2026-11-21): normal readings peak far below the rails (max ~1300 of 4095).
    // Rail hits are also reported in the DBG SENSORS line as railed=1 (issue #18).
    constexpr bool SENSOR_RAIL_DISARM = true;
    static uint32_t lastWouldRail = 0;
    if (SENSOR_RAIL_DISARM && common::SENSOR_FAULTS_LOG_ONLY && modeState.current() == LEAN &&
        leanMode.sensorAtRail())
    {
        if (now - lastWouldRail >= 1000)
        {
            lastWouldRail = now;
            const auto &raw = leanMode.getRawReadings();
            telemetry::Telemetry::logf("DBG EVT %lu would-disarm why=rail raw=%d/%d/%d/%d\n",
                                       static_cast<unsigned long>(now), raw[0], raw[1], raw[2], raw[3]);
        }
    }
    else if (SENSOR_RAIL_DISARM && modeState.current() == LEAN && leanMode.sensorAtRail())
    {
        telemetry::Telemetry::logf("Sensor reading at ADC rail; disarming.\n");
        const auto &raw = leanMode.getRawReadings();
        telemetry::Telemetry::logf("DBG EVT %lu rail-disarm raw=%d/%d/%d/%d\n", static_cast<unsigned long>(now),
                                   raw[0], raw[1], raw[2], raw[3]);
        latchSafetyBrake("rail");
        modeState.requestDisarm();
    }
    applySeatedLatch();
    // Before the calibration block's early return, so a bench run (DISARM only)
    // always sees a mode change and aborts.
    const bench::Output benchCommand = updateBench(now);
    if (calibrationRequested && modeState.current() == LEAN && !leanMode.isSeated())
        calFeedback.show(now, false);
    if (modeState.current() == LEAN && leanMode.isSeated() && calibrationRequested)
    {
        vescSetCurrent(can1, motors.leftId, 0.0f);
        vescSetCurrent(can1, motors.rightId, 0.0f);
        leftRPMSetpointPID.reset();
        rightRPMSetpointPID.reset();
        motorTelemetry = {};
        telemetry::Telemetry::logf("DBG EVT %lu cal-press held=%lu\n", static_cast<unsigned long>(now),
                                   static_cast<unsigned long>(now - calibrationPressedAt));
        leanMode.beginCalibration(calibrationPressedAt);
        leanMode.sampleSensors();
        // Calibration updates the seat threshold as well as the neutral floors.
        applySeatedLatch();
    }
    if (leanMode.calibrationActive())
    {
        if (leanMode.updateCalibration(millis(), buttonGuard.held(btnguard::Cal)))
        {
            telemetry::Telemetry::logf("DBG EVT %lu cal-end disarm\n", static_cast<unsigned long>(millis()));
            modeState.requestDisarm();
            applySeatedLatch();
            bool accepted = leanMode.lastCalibrationAccepted();
            if (leanMode.takeReachSave())
                accepted = saveSettingsToActiveProfile("reach-calibrated");
            calFeedback.show(millis(), accepted);
        }
        else if (!leanMode.calibrationActive())
            calFeedback.show(millis(), leanMode.lastCalibrationAccepted());
        leanMode.sampleSensors();
        vescSetCurrent(can1, motors.leftId, 0.0f);
        vescSetCurrent(can1, motors.rightId, 0.0f);
        assistBoostCurrent = {};
        idleRpmDrive(now);
        return;
    }

    const float dt = period / 1000.0f;
    // Braking lean compensation: runs every drive tick so it starts over outside
    // LEAN. Ticks skipped by the calibration return above leave a gap in the
    // status times, which it treats as stale. 0 with the setting at 0.
    {
        const auto wheel = [](const VescStatus &m) {
            return brakecomp::WheelStatus{m.erpm / VESC_ERPM_PER_WHEEL_RPM, m.rpmFrames, m.lastRpmMs};
        };
        // The reverse mirror (2026-12-09, backing up then stopping lurched Mason)
        // takes the same setting 97, scaled by REVERSE_BRAKE_COMP_SCALE.
        leanMode.setBrakeLeanShift(brakeComp.update(
            wheel(measuredMotors[0]), wheel(measuredMotors[1]), settings::wheelCircumference.get(), now,
            modeState.current() == LEAN, settings::brakeLeanComp.get(),
            settings::brakeLeanComp.get() * common::REVERSE_BRAKE_COMP_SCALE));
        // Braking turn fade: how hard the chair is braking, 0..1 (0 outside LEAN).
        leanMode.setBrakeLevel(brakeComp.level());
        // Launch compensation (drive_constants.h LAUNCH_COMP_*): the same
        // acceleration estimate, when the chair is speeding up forward.
        // No reverse mirror (checked 2026-12-09): this acts from rest (> -0.1 m/s),
        // and the mirror would have to as well (< 0.1 m/s, accel < 0). The filtered
        // deceleration lags 90 ms, so at the tail of EVERY forward stop it would
        // move the CoP back by up to 0.4 in and could start a reverse; and it feeds
        // itself on the small back reach of a rider against a backrest, where
        // backing up is already fast enough.
        const float launchAccel = brakeComp.valid() && brakeComp.speed() > -0.1f ? brakeComp.accel() : 0.0f;
        leanMode.setLaunchLeanShift(
            launchAccel > 0.0f ? fminf(settings::launchLeanComp.get() * fminf(launchAccel, common::LAUNCH_COMP_MAX_ACCEL),
                                       common::LAUNCH_COMP_MAX_SHIFT_IN)
                               : 0.0f);
        // Turn lean compensation (brake_lean_comp.h): the outward throw of the
        // rider's body in a turn, put back on the CoP's x. 0 with the setting at 0.
        // From the VESC gyros when either has a fresh reading (gyro_yaw.h),
        // else from the wheel speeds. 2026-12-05 12:39: with the inside wheel
        // skidding the wheels claimed 2.0-2.2 rad/s while the chair turned at
        // 1.4-1.5, so the wheel-fed shift surged just as the turn peaked.
        {
            float yawSum = 0.0f;
            int yawCount = 0;
            if (VESC_IMU_SLIP_LOG)
                for (const gyroyaw::Estimator &g : gyroYaw)
                {
                    const float y = g.yaw(now);
                    if (!isnan(y))
                    {
                        yawSum += y;
                        ++yawCount;
                    }
                }
            const float gain = settings::turnLeanComp.get();
            leanMode.setLateralLeanShift(yawCount ? brakeComp.lateralShiftFromYaw(gain, yawSum / yawCount)
                                                  : brakeComp.lateralShift(gain));
        }
        // Lean filter: cleared outside LEAN, so it starts from zero on the next entry.
        const float filterTau = settings::leanFilterTime.get();
        leanMode.setLeanFilterAlpha(filterTau > 0.0f ? dt / (filterTau + dt) : 1.0f);
        leanMode.setTickSeconds(dt);
        if (modeState.current() != LEAN)
            leanMode.clearLeanFilter();
        // Rider intent estimator (lean_intent.h; common::LEAN_INTENT_ESTIMATOR,
        // default off, and then nothing here is used). The chair's motion: the
        // same filtered speed and acceleration as the compensation above, the turn
        // rate from the VESC gyros when either is fresh, else from the wheels.
        if (leanMode.intentEnabled())
        {
            intent::Motion motion;
            motion.valid = brakeComp.valid();
            motion.speedMS = brakeComp.speed();
            motion.accelMS2 = brakeComp.accel();
            const float leftRpm = measuredMotors[0].erpm / VESC_ERPM_PER_WHEEL_RPM;
            const float rightRpm = measuredMotors[1].erpm / VESC_ERPM_PER_WHEEL_RPM;
            motion.maxWheelRpm = fmaxf(fabsf(leftRpm), fabsf(rightRpm));
            float yawSum = 0.0f;
            int yawCount = 0;
            if (VESC_IMU_SLIP_LOG)
                for (const gyroyaw::Estimator &g : gyroYaw)
                {
                    const float y = g.yaw(now);
                    if (!isnan(y))
                    {
                        yawSum += y;
                        ++yawCount;
                    }
                }
            motion.yawRate = yawCount ? yawSum / yawCount
                                      : (rightRpm - leftRpm) * settings::wheelCircumference.get() / 60.0f /
                                            brakecomp::TrackWidthEstimateM;
            leanMode.setIntentMotion(motion);
            if (modeState.current() != LEAN)
                leanMode.resetIntent();
        }
    }
    // The lean pivot drift uses the previous tick's forward lean.
    const bool leanDriving = modeState.current() == LEAN;
    const float leanForwardInches = leanDriving ? leanMode.getForwardLeanInches() : 0.0f;
    const float rollingMS =
        0.5f * (measuredMotors[0].erpm + measuredMotors[1].erpm) / VESC_ERPM_PER_WHEEL_RPM / LINEAR_TO_RPM;
    MotorTargets targets;
    switch (modeState.current())
    {
    case LEAN:
        leanMode.setTurnKnobScale(lean::TurnReferenceKnobFraction);
        leanMode.setReverseSteer(lean::reverseSteerFor(rollingMS, settings::reverseSteer.get()));
        leanMode.setRollingFraction(rollingMS / MAX_SPEED);
        targets = leanMode.getTargetsFromSample();
        // Corner layout: a CoP step no body can make in one tick is a sensor
        // dropping out (lean::MaxCopStep). getTargetsFromSample already returned
        // zero; disarm like a rail fault.
        // 2026-12-01 (Charles, live on the chair): the jump fired three times in five
        // minutes with all four sensors healthy (e.g. 19:51:36 raw=799/872/604/743,
        // back-right unloading ~500 counts in ~100 ms; plate rocking on a diagonal is
        // suspected). A dead or unplugged channel reads at the amplifier zero
        // (lean::DeadChannelRawMax), so only a jump with such a channel disarms. A
        // jump with every channel live is logged; that tick's command was already
        // zero, and driving continues on the next one.
        if (SENSOR_RAIL_DISARM && leanMode.centreOfPressureJumped())
        {
            const auto &raw = leanMode.getRawReadings();
            bool deadChannel = false;
            for (const int r : raw)
                deadChannel |= r <= lean::DeadChannelRawMax;
            static uint32_t lastWouldJump = 0;
            if (deadChannel && common::SENSOR_FAULTS_LOG_ONLY)
            {
                if (now - lastWouldJump >= 1000)
                {
                    lastWouldJump = now;
                    telemetry::Telemetry::logf("DBG EVT %lu would-disarm why=cop-jump raw=%d/%d/%d/%d\n",
                                               static_cast<unsigned long>(now), raw[0], raw[1], raw[2], raw[3]);
                }
            }
            else if (deadChannel)
            {
                telemetry::Telemetry::logf("Centre of pressure jumped with a dead channel; sensor fault; disarming.\n");
                telemetry::Telemetry::logf("DBG EVT %lu cop-jump raw=%d/%d/%d/%d\n", static_cast<unsigned long>(now),
                                           raw[0], raw[1], raw[2], raw[3]);
                latchSafetyBrake("cop-jump");
                modeState.requestDisarm();
            }
            else
                telemetry::Telemetry::logf("DBG EVT %lu cop-jump-live raw=%d/%d/%d/%d\n", static_cast<unsigned long>(now),
                                           raw[0], raw[1], raw[2], raw[3]);
        }
        break;

    case REMOTE:
        targets = remoteMode.getShapedTargets(rollingMS / MAX_SPEED);
        break;
    case DISARM:
        targets = disarmMode.getTargets();
        break;
    case ASSIST:
        assistMode.loop(measuredMotors[0].erpm / VESC_ERPM_PER_WHEEL_RPM,
                        measuredMotors[1].erpm / VESC_ERPM_PER_WHEEL_RPM,
                        userMaxSpeedMS * LINEAR_TO_RPM);
        targets = assistMode.getTargets();
        break;
    default:
        targets = {0.0f, 0.0f};
        telemetry::Telemetry::logf("Unknown mode detected, setting motor power to 0, this should never happen\n");
        break;
    }
    assistBoostCurrent = modeState.current() == ASSIST ? targets : MotorTargets{};
    bool rpmDrive = false; // setMotorPower ran (the stop-band guard is live)
    if (modeState.current() == DISARM && benchCommand.cmd != bench::Cmd::None)
    {
        // The same command to both wheels, so the sides can be compared.
        switch (benchCommand.cmd)
        {
        case bench::Cmd::Rpm:
            if (TORQUE_LOOP_ENABLED)
            {
                // Option B: the bench's RPM steps through the torque loop, wheels-off gains.
                const torque::Output o =
                    torqueBenchLoop.update(torqueInputs(benchCommand.value, benchCommand.value, dt, now));
                logTorque(torqueBenchLoop, now);
                if (o.torque())
                {
                    vescSetCurrent(can1, motors.leftId, o.amps[0]);
                    vescSetCurrent(can1, motors.rightId, o.amps[1]);
                    break;
                }
            }
            vescSetWheelRPM(can1, motors.leftId, static_cast<int32_t>(lroundf(benchCommand.value)));
            vescSetWheelRPM(can1, motors.rightId, static_cast<int32_t>(lroundf(benchCommand.value)));
            break;
        case bench::Cmd::Current: // Option B sign check only
            vescSetCurrent(can1, motors.leftId, benchCommand.value);
            vescSetCurrent(can1, motors.rightId, benchCommand.value);
            break;
        case bench::Cmd::Brake:
            vescSetBrakeCurrent(can1, motors.leftId, benchCommand.value);
            vescSetBrakeCurrent(can1, motors.rightId, benchCommand.value);
            break;
        default:
            vescSetCurrent(can1, motors.leftId, 0.0f);
            vescSetCurrent(can1, motors.rightId, 0.0f);
            break;
        }
    }
    else if (modeState.current() == LEAN || modeState.current() == REMOTE)
    {
        // With the intent estimator on, its own gate is the standstill hold.
        if (leanDriving && !leanMode.intentEnabled())
            targets = standstillHold(targets, now);
        setMotorPower(targets, dt, leanForwardInches,
                      leanDriving ? settings::pivotDriftGain.get() : 0.0f, YAW_TURN_LAYER && leanDriving);
        rpmDrive = true;
    }
    else if (modeState.current() == DISARM && safetyBrake)
    {
        const bool still = fabsf(measuredMotors[0].erpm / VESC_ERPM_PER_WHEEL_RPM) < SAFETY_BRAKE_STILL_RPM &&
                           fabsf(measuredMotors[1].erpm / VESC_ERPM_PER_WHEEL_RPM) < SAFETY_BRAKE_STILL_RPM;
        const float amps = still ? SAFETY_BRAKE_HOLD_A : SAFETY_BRAKE_MOVING_A;
        vescSetBrakeCurrent(can1, motors.leftId, amps);
        vescSetBrakeCurrent(can1, motors.rightId, amps);
    }
    else if (modeState.current() == DISARM)
    {
        vescSetCurrent(can1, motors.leftId, 0.0f);
        vescSetCurrent(can1, motors.rightId, 0.0f);
    }
    else
    {
        vescSetCurrent(can1, motors.leftId, targets.left);
        vescSetCurrent(can1, motors.rightId, targets.right);
    }
    if (!rpmDrive)
        idleRpmDrive(now);
}

// Regen limit test (regen_limit.h), every loop: the setting, and per VESC whether
// it's talking, its input voltage, battery current and fault code. Sends the
// limits frames and asks for the read-backs the controller wants.
// - Voltage: the newer of STATUS_5 (5 Hz) and COMM_GET_VALUES (each VESC every
//   200 ms); a reading older than REGEN_SAMPLE_MS counts as none.
// - Battery current: STATUS_4 (50 Hz), dropped after 100 ms (5 frames missed).
// - "Talking": any status frame within REGEN_FRESH_MS (STATUS_1 alone is 50 Hz),
//   long enough not to fire on a busy bus, short next to a VESC reboot (> 1 s).
constexpr uint32_t REGEN_SAMPLE_MS = 500;
constexpr uint32_t REGEN_FRESH_MS = 500;
static void updateRegen(uint32_t now)
{
    regen::Inputs in;
    in.nowMs = now;
    in.disarmed = modeState.current() == DISARM;
    // ...and never while a Bluetooth VESC write runs: it stores the whole live mcconf.
    in.applyDone = (!vescapply::VESC_APPLY_ENABLED || vescApplier.finished()) && !vescPatcher.active();
    in.ids[0] = motors.leftId;
    in.ids[1] = motors.rightId;
    for (int i = 0; i < 2; ++i)
    {
        const VescStatus &m = measuredMotors[i];
        const vescmon::Side &v = vescMonitor.side(i);
        in.fresh[i] = vescFresh(m, REGEN_FRESH_MS);
        const bool status5 = m.typeFrames[4] && now - m.typeMs[4] <= REGEN_SAMPLE_MS;
        const bool values = v.have && now - v.lastMs <= REGEN_SAMPLE_MS;
        if (status5 && (!values || static_cast<int32_t>(m.typeMs[4] - v.lastMs) >= 0))
            in.vin[i] = m.inputVoltage;
        else if (values)
            in.vin[i] = v.values.inputVoltage;
        if (m.typeFrames[3] && now - m.typeMs[3] <= 100)
            in.iin[i] = m.inputCurrent;
        if (values)
            in.fault[i] = v.values.fault;
    }
    // The setting starts at the 7.5 A baseline at power-on (drive_constants.h),
    // before either VESC has been heard from, and the controller refuses a raise
    // it can't make yet and resets the setting to 3 A. So a raise is only passed
    // on once it would be accepted (regen::Controller::raiseAllowed: no VESC
    // write running, both VESCs talking, their limits known and no read-back
    // outstanding, in any mode up to the baseline, DISARM above it); until then
    // the controller is asked for what is already in force. Logged once per raise.
    const float asked = settings::regenLimit.get();
    const bool raiseAllowed = regenControl.raiseAllowed(in, asked);
    const bool raise = asked > regenControl.target() + regen::MatchA;
    in.requestedA = (raise && !raiseAllowed) ? regenControl.target() : asked;
    if (raise && raiseAllowed)
        telemetry::Telemetry::logf("DBG EVT %lu regen-raise from=%.1f to=%.1f\n", static_cast<unsigned long>(now),
                                   regenControl.target(), asked);
    const regen::Output out = regenControl.update(in);
    for (int i = 0; i < 2; ++i)
    {
        if (!out.send[i].due)
            continue;
        uint8_t payload[8];
        regen::encodeLimitsIn(out.send[i].minA, out.send[i].maxA, payload);
        vescSendBytes(can1, in.ids[i], regen::CAN_PACKET_CONF_CURRENT_LIMITS_IN, payload, sizeof(payload));
    }
    if (out.read >= 0)
        vescMonitor.queueUrgent(in.ids[out.read], vescprobe::COMM_GET_MCCONF);
    if (out.resetField)
        // The controller changed the limit itself: 3 A after a real trip, a
        // silent VESC or a read-back mismatch (it stays there until the next
        // power-on or a deliberate raise), or the soft fall-back / recovery
        // value on a cold pack (regen_limit.h). RAM only; the dashboard shows
        // it on its next read.
        settings::regenLimit.set(out.resetToA);
    // DBG REGEN / regen-trip lines: queued, never dropped by a busy link.
    while (regenControl.hasLine() && telemetry::Telemetry::hasRoom(strlen(regenControl.line())))
    {
        telemetry::Telemetry::logf("%s", regenControl.line());
        regenControl.popLine();
    }
}

// The chair state a Bluetooth VESC write or read is checked against (vesc_patch.h gate()).
static vescpatch::Gate vescPatchGate()
{
    vescpatch::Gate g;
    const uint32_t now = millis();
    g.disarmed = modeState.current() == DISARM;
    g.safetyBrake = safetyBrake;
    g.benchActive = benchRoutine.active();
    g.writerBusy = vescJobActive();
    // Above the 7.5 A baseline only: a write stores the live limit on the VESC,
    // and the baseline is what the team wants stored (REGEN_LIMIT_BASELINE_A).
    // The -8.5 A both VESCs still hold in flash counts as above it.
    g.regenRaised = !regenControl.atOrBelow(common::REGEN_LIMIT_BASELINE_A);
    for (int i = 0; i < 2; ++i)
        g.fresh[i] = measuredMotors[i].rpmFrames != 0 && now - measuredMotors[i].lastRpmMs <= vescpatch::FreshMs;
    g.rpmLeft = measuredMotors[0].erpm / VESC_ERPM_PER_WHEEL_RPM;
    g.rpmRight = measuredMotors[1].erpm / VESC_ERPM_PER_WHEEL_RPM;
    return g;
}

// Config-protocol commands 0x40-0x42 (vesc_patch.h): start a VESC write or read,
// or report the current job. The result code travels in the body, so the laptop
// can tell "refused: moving" from a lost reply.
static config::Status vescPatchCommand(uint8_t command, const uint8_t *body, size_t size, bool, config::Writer &out)
{
    if (command == vescpatch::CmdStatus)
    {
        if (size)
            return config::Status::Malformed;
        vescPatcher.status(out);
        return config::Status::Ok;
    }
    if (command != vescpatch::CmdPatch && command != vescpatch::CmdRead)
        return config::Status::Unknown;
    vescpatch::Request request;
    if (!vescpatch::parse(body, size, command == vescpatch::CmdRead, request))
        return config::Status::Malformed;
    const vescpatch::Result result = vescPatcher.start(request, vescPatchGate(), motors.leftId, motors.rightId);
    out.put(static_cast<uint8_t>(result));
    out.put(vescPatcher.token());
    return config::Status::Ok;
}

static void replyToConfiguration()
{
    constexpr size_t MaxPacketBytes = config::MaxResponseSize + config::MaxResponseSize / 254 + 3;
    settings::protocol.tick(millis(), modeState.current() == DISARM);
    if (!settings::protocol.pending() || Serial1.availableForWrite() < static_cast<int>(MaxPacketBytes))
        return;

    uint8_t response[config::MaxResponseSize];
    // What would be saved, before and after this request: a change to a RAM-only
    // field (the bench-test trigger) alone leaves it identical and isn't auto-saved.
    static uint8_t savedBefore[config::Persistence::PayloadCapacity], savedAfter[config::Persistence::PayloadCapacity];
    const size_t beforeLength = config::snapshot(settings::registry(), savedBefore, sizeof(savedBefore));
    // Configuration writes are permitted only while the current mode is DISARM.
    // Only successful runtime mutations require refreshing derived settings.
    const uint32_t revision = settings::protocol.revision();
    // Also in LEAN, moving or not (Charles, court 2026-12-05 14:35: "you should
    // write over bluetooth while he is riding, it is fine, we will know when you
    // are doing it"). Going to DISARM for every change, then LEAN and calibrating
    // again, cost a minute a time. The new value takes effect on the next control
    // tick through the same smoothers as the lean itself. Other modes refuse as
    // before, and saving to EEPROM (which stalls the loop for up to 121 ms) still
    // waits for DISARM, see loop().
    const bool writable = modeState.current() == DISARM || modeState.current() == LEAN;
    const size_t length = settings::protocol.reply(response, writable);
    if (settings::protocol.revision() != revision)
    {
        applyRuntimeSettings();
        settingsFlashUntil = millis() + SETTINGS_FLASH_MS;
        const size_t afterLength = config::snapshot(settings::registry(), savedAfter, sizeof(savedAfter));
        if (afterLength != beforeLength || memcmp(savedBefore, savedAfter, afterLength) != 0)
            settingsChangedAt = millis(); // auto-saved into the active profile shortly (see loop)
        tuningChangedAt = millis();       // the RAM-only settings: to their own store shortly (see loop)
        telemetry::Telemetry::logf("DBG EVT %lu settings rev=%lu\n", static_cast<unsigned long>(millis()),
                                   static_cast<unsigned long>(settings::protocol.revision()));
    }
    // The leading zero distinguishes PacketSerial responses from legacy CSV.
    Serial1.write(static_cast<uint8_t>(0));
    packetSerial.send(response, length);
    configReplyBytes += length + length / 254 + 3; // COBS-framed, approximately
}

static uint32_t probeAsked = 0, probeFrames = 0, probeReplies = 0;
// A config reply being streamed out as hex, a chunk per telemetry tick.
static uint8_t confDump[1024];
static uint16_t confDumpLen = 0, confDumpOff = 0;
static uint8_t confDumpId = 0;

static void logProbeReply()
{
    const auto &r = probeReply;
    if (r.len >= 3 && r.data[0] == vescprobe::COMM_FW_VERSION)
    {
        char hw[33] = {0};
        for (uint16_t i = 3, j = 0; i < r.len && j < sizeof(hw) - 1 && r.data[i]; ++i, ++j)
            hw[j] = static_cast<char>(r.data[i]);
        telemetry::Telemetry::logf("DBG VESCFW id=%u fw=%u.%02u hw=%s len=%u crc=%d\n", r.fromId, r.data[1], r.data[2], hw, r.len, r.crcOk);
    }
    else if (r.crcOk && r.len > 0 && (r.data[0] == vescprobe::COMM_GET_MCCONF || r.data[0] == vescprobe::COMM_GET_APPCONF) &&
             confDumpOff >= confDumpLen && r.len <= sizeof(confDump))
    {
        memcpy(confDump, r.data, r.len);
        confDumpLen = r.len;
        confDumpOff = 0;
        confDumpId = r.fromId;
    }
    else
        telemetry::Telemetry::logf("DBG VESCFW id=%u cmd=%u len=%u crc=%d\n", r.fromId, r.len ? r.data[0] : 255, r.len, r.crcOk);
}

// One 24-byte hex chunk of the pending config dump (decoded by tools/vesc_conf.py).
static void streamConfDump()
{
    if (confDumpOff >= confDumpLen)
        return;
    char hex[49];
    const uint16_t n = min<uint16_t>(24, confDumpLen - confDumpOff);
    for (uint16_t i = 0; i < n; ++i)
        snprintf(hex + 2 * i, 3, "%02x", confDump[confDumpOff + i]);
    hex[2 * n] = 0;
    telemetry::Telemetry::logf("DBG VCONF id=%u cmd=%u len=%u off=%u %s\n", confDumpId, confDump[0], confDumpLen, confDumpOff, hex);
    confDumpOff += n;
}

// 20 Hz: what each VESC reports and what the RPM smoother is doing.
//   DBG M ms curL curR dutyL dutyR iinL iinR pidL pidR accL accR rateL rateR intL intR limit vinL vinR
// cur/duty/iin from STATUS_1/STATUS_4 (A, A). pid = the smoother's own RPM
// before the clamp to measured ± MAX_RPM_COMMAND_DIFF (the CSV's smoothed RPM
// is after it), acc and rate in RPM/s, int in RPM·s, limit = slewed speed cap m/s.
// vin = battery voltage (STATUS_5): the highest since the previous DBG M line, so
// a regen surge into a battery whose protection board opened shows up even
// between samples. Battery current is iin (STATUS_4). ≈10 bytes more than
// before, rather than a new line: the Bluetooth link is the tight budget.
static void publishMotorLine(uint32_t now)
{
    VescStatus &l = measuredMotors[0], &r = measuredMotors[1];
    const RPMSetpointPID &pl = leftRPMSetpointPID, &pr = rightRPMSetpointPID;
    telemetry::Telemetry::logf("DBG M %lu %.1f %.1f %.3f %.3f %.1f %.1f %.1f %.1f %.0f %.0f %.0f %.0f %.1f %.1f %.2f %.1f %.1f\n",
                               static_cast<unsigned long>(now), l.current, r.current, l.duty, r.duty,
                               l.inputCurrent, r.inputCurrent, pl.rpm(), pr.rpm(), pl.acceleration(),
                               pr.acceleration(), pl.filteredRate(), pr.filteredRate(), pl.integral(),
                               pr.integral(), speedLimitMS, l.inputVoltageMax, r.inputVoltageMax);
    l.inputVoltageMax = l.inputVoltage;
    r.inputVoltageMax = r.inputVoltage;
}

// 1 Hz: the Teensy itself. loopMax µs and loops since the last line; ctrl =
// control tick spacing min/max ms; cpuC = die temperature; canRx frames and
// canTxFail refused command frames since boot; tec/rec = CAN error counters;
// bt = Bluetooth bytes/lines written since boot, drop = bytes/lines dropped
// for lack of TX space, btFree = least TX space seen this second, cfg =
// configuration reply bytes.
static void publishSystemLine(uint32_t now)
{
    const auto &link = telemetry::Telemetry::link();
    const uint32_t ecr = FLEXCAN1_ECR; // read-only error counters
    telemetry::Telemetry::logf("DBG SYS up=%lu loops=%lu loopMax=%lu ctrl=%lu/%lu cpuC=%.1f canRx=%lu canTxFail=%lu "
                               "tec=%lu rec=%lu bt=%lu/%lu drop=%lu/%lu btFree=%d cfg=%lu\n",
                               static_cast<unsigned long>(now / 1000), static_cast<unsigned long>(sysStats.loops),
                               static_cast<unsigned long>(sysStats.loopMaxUs),
                               static_cast<unsigned long>(sysStats.ctrlMinMs == ~0u ? 0 : sysStats.ctrlMinMs),
                               static_cast<unsigned long>(sysStats.ctrlMaxMs), tempmonGetTemp(),
                               static_cast<unsigned long>(sysStats.canRx), static_cast<unsigned long>(vescTxFailures()),
                               static_cast<unsigned long>(ecr & 0xFF), static_cast<unsigned long>((ecr >> 8) & 0xFF),
                               static_cast<unsigned long>(link.bytes), static_cast<unsigned long>(link.lines),
                               static_cast<unsigned long>(link.droppedBytes), static_cast<unsigned long>(link.droppedLines),
                               telemetry::Telemetry::takeMinFree(), static_cast<unsigned long>(configReplyBytes));
    sysStats.loops = sysStats.loopMaxUs = sysStats.ctrlMaxMs = 0;
    sysStats.ctrlMinMs = ~0u;
}

// 1 Hz: knobs (position 1-4 / raw ADC / S settled, F faulted, - settling),
// buttons as raw levels (1 = held: lean remote disarm cal), the profile knob's
// pending and active slots (0 = none), selected and current mode, seat. Then the
// button lines since boot, each as lean/remote/disarm/cal (button_guard.h):
// gl = glitches (LOW pulses that were neither a press nor its bounce), glMaxUs =
// the longest glitch (µs), pr = qualified presses, bn = bounce pulses, bd = pulses
// with no DBG BTN line (rate limit or full link), bl = pulses lost before the
// loop saw them (interrupt ring full, all lines).
static void publishInputsLine()
{
    const auto knob = [](const knobs::RotarySwitch &k) { return k.faulted() ? 'F' : k.settled() ? 'S' : '-'; };
    const auto held = [](int l) { return digitalReadFast(buttonPins[l]) == LOW ? 1 : 0; };
    char counts[5][48];
    for (int c = 0; c < 5; ++c)
    {
        uint32_t v[btnguard::Lines];
        for (int l = 0; l < btnguard::Lines; ++l)
        {
            const btnguard::LineStats &st = buttonGuard.stats(l);
            v[l] = c == 0 ? st.glitches : c == 1 ? st.glitchMaxUs : c == 2 ? st.presses : c == 3 ? st.bounces : st.dropped;
        }
        snprintf(counts[c], sizeof(counts[c]), "%lu/%lu/%lu/%lu", static_cast<unsigned long>(v[0]),
                 static_cast<unsigned long>(v[1]), static_cast<unsigned long>(v[2]), static_cast<unsigned long>(v[3]));
    }
    noInterrupts();
    const uint32_t lost = buttonCapture.lost();
    interrupts();
    telemetry::Telemetry::logf("DBG IO spd=%d/%u/%c prof=%d/%u/%c btn=%d%d%d%d pend=%d act=%d sel=%s cur=%s seated=%d "
                               "gl=%s glMaxUs=%s pr=%s bn=%s bd=%s bl=%lu\n",
                               speedKnob.position() + 1, static_cast<unsigned>(speedKnob.lastRaw()), knob(speedKnob),
                               profileKnob.position() + 1, static_cast<unsigned>(profileKnob.lastRaw()), knob(profileKnob),
                               held(btnguard::Lean), held(btnguard::Remote), held(btnguard::Disarm), held(btnguard::Cal),
                               pendingProfile + 1, activeProfile + 1, modeName(modeState.selected()),
                               modeName(modeState.current()), leanMode.isSeated() ? 1 : 0, counts[0], counts[1],
                               counts[2], counts[3], counts[4], static_cast<unsigned long>(lost));
}

// Every loop: hand each new VESC IMU reply to its yaw estimate. Whether the
// chair is standing still (when gravity and the gyro offset are learned) comes
// from the wheel speeds.
static void updateGyroYaw(uint32_t now)
{
    static uint32_t taken[2] = {0, 0};
    const VescStatus &l = measuredMotors[0], &r = measuredMotors[1];
    const auto fresh = [now](const VescStatus &m) { return m.rpmFrames != 0 && now - m.lastRpmMs <= brakecomp::StaleMs; };
    const bool still = gyroyaw::wheelsStill(l.erpm / VESC_ERPM_PER_WHEEL_RPM, r.erpm / VESC_ERPM_PER_WHEEL_RPM,
                                            fresh(l) && fresh(r));
    for (int i = 0; i < 2; ++i)
    {
        const vescmon::ImuSide &imu = vescMonitor.imu(i);
        if (imu.seq == taken[i])
            continue;
        taken[i] = imu.seq;
        gyroYaw[i].take(imu.imu.acc, imu.imu.gyro, imu.lastMs, still);
    }
}

// 20 Hz DBG SLIP (format and fields: gyro_yaw.h formatSlipLine). The track width
// is the same unmeasured 0.60 m estimate as DBG BLC's alat uses.
//
// It is the line that gives way. Rolling in LEAN the Teensy already wrote a
// median 10.5 kB/s into the 11.5 kB/s Bluetooth UART (12/02 session: 8.0 kB/s
// of 20 Hz and 1 Hz lines, the rest DBG BTN glitch lines, which hold back when
// the buffer is filling). This adds about 1.1 kB/s. So it goes out after every
// other line of the tick, and only if it fits what is left of the TX buffer: it
// can never be the reason a telemetry row or DBG M is dropped. A skipped line is
// not counted in DBG SYS drop=, which keeps meaning "a line that matters was
// lost"; a gap shows as a missing 50 ms step in its own <ms> column.
static void publishSlipLine(uint32_t now)
{
    const float metresPerSecondPerRpm = settings::wheelCircumference.get() / 60.0f / VESC_ERPM_PER_WHEEL_RPM;
    const VescStatus &l = measuredMotors[0], &r = measuredMotors[1];
    char line[96];
    gyroyaw::formatSlipLine(line, sizeof(line), now,
                            gyroyaw::yawFromWheels(l.erpm * metresPerSecondPerRpm, r.erpm * metresPerSecondPerRpm,
                                                   brakecomp::TrackWidthEstimateM),
                            gyroYaw[0].yaw(now), gyroYaw[1].yaw(now), gyroYaw[0].ageMs(now), gyroYaw[1].ageMs(now),
                            brakeComp.wheelAccel(0), brakeComp.wheelAccel(1), l.current, r.current);
    if (telemetry::Telemetry::hasRoom(strlen(line)))
        telemetry::Telemetry::logf("%s", line);
}

// Once-a-second lines go out on their own 20 Hz tick (slot = tick % 20) so no
// tick sends more than ≈ 500 bytes. Sent together (≈ 700 bytes in one burst)
// the HC-06 lost the tail of the burst: in the 2026-11-22 tap the last line of
// it (DBG VESC) arrived intact only 82-88% of the time against ≈ 99.6% for the
// 20 Hz lines. The config dump streams on odd ticks, which carry no slot line.
static void publishTelemetry()
{
    const uint32_t now = millis();
    if (!telemetryOutput.due(now))
        return;
    static uint32_t tick = 0;
    const uint32_t slot = tick++ % 20;
    switch (slot)
    {
    case 0:
        leanMode.publishDynamicGains();
        leanMode.publishSensorStatus();
        break;
    case 2:
        leanMode.publishCornerStatus();
        break;
    case 4:
    {
        // Every 5 s one read-only GET to one VESC, cycling: firmware version,
        // motor config, app config; left then right. A full cycle takes 30 s.
        // The monitor sends it when no other reply is in flight.
        static uint8_t probeTick = 0;
        if (++probeTick % 5 == 0 && !vescJobActive())
        {
            static const uint8_t comms[3] = {vescprobe::COMM_FW_VERSION, vescprobe::COMM_GET_MCCONF, vescprobe::COMM_GET_APPCONF};
            const uint8_t probeSlot = (probeTick / 5) % 6;
            vescMonitor.queueProbe(probeSlot < 3 ? motors.leftId : motors.rightId, comms[probeSlot % 3]);
            ++probeAsked;
        }
        telemetry::Telemetry::logf("DBG VESCPROBE asked=%lu frames=%lu replies=%lu\n", static_cast<unsigned long>(probeAsked),
                                   static_cast<unsigned long>(probeFrames), static_cast<unsigned long>(probeReplies));
        publishSystemLine(now);
        break;
    }
    case 6:
    case 8:
        // Motor controller health from the CAN status frames (vesc_monitor.h).
        vescmon::logStatus(measuredMotors[slot == 6 ? 0 : 1], slot == 6 ? motors.leftId : motors.rightId,
                           slot == 6 ? 'L' : 'R', now);
        break;
    case 10:
    case 12:
        vescMonitor.logValues(slot == 10 ? 0 : 1, now); // COMM_GET_VALUES, fault code included
        break;
    case 14:
        publishInputsLine();
        break;
    case 16:
    {
        // DBG BATT: regen limit in force, read-backs, per-side peak regen current and
        // highest voltage this second (regen_limit.h), from every STATUS_4/5 frame.
        // DBG M samples iinL/iinR at 20 Hz (between frames), DBG VESC's iinpk is the
        // largest magnitude either way (an acceleration in the same second hides the
        // stop), and its vin is one 1 Hz sample: none keeps the regen peak.
        char line[220];
        regenControl.statusLine(line, sizeof(line), now);
        telemetry::Telemetry::logf("%s", line);
        break;
    }
    case 18:
    {
        // DBG SD: the card log's health (sd_store.h statusLine).
        char line[400];
        if (sdstore::statusLine(line, sizeof(line), now))
            telemetry::Telemetry::logf("%s", line);
        break;
    }
    default:
        if (slot % 2)
            streamConfDump();
        break;
    }
    // Lean samples on each control tick; other modes sample for display only.
    if (modeState.current() != LEAN)
        leanMode.sampleSensors();
    // Corner layout: re-zero the empty-plate baseline (RAM only) while disarmed
    // with nobody seated. Never runs in LEAN, and entering LEAN forces a new
    // neutral calibration, so a baseline never changes under a live neutral.
    constexpr bool EMPTY_SEAT_AUTO_ZERO = true;
    leanMode.trackEmptyPlate(now, EMPTY_SEAT_AUTO_ZERO && modeState.current() == DISARM);
    {
        // 20 Hz raw ADC counts (front/back/left/right) for lean-transition analysis.
        const auto &raw = leanMode.getRawReadings();
        telemetry::Telemetry::logf("DBG R %lu %d %d %d %d\n", static_cast<unsigned long>(now), raw[0], raw[1], raw[2], raw[3]);
        // 20 Hz centre of pressure in inches (corner layout only).
        leanMode.publishCentreOfPressure(now);
        // 20 Hz braking lean compensation, only in LEAN while rolling (about 55
        // bytes; nothing at rest or in other modes, so the link is no busier there).
        if (modeState.current() == LEAN && brakeComp.moving())
            leanMode.publishBrakeLeanComp(now, brakeComp.accel(), brakeComp.lateralAccel());
        // 20 Hz rider intent estimator line, only with it on and in LEAN: ms,
        // state (0 still, 1 drive, 2 brake hold), predicted thrown body x and y
        // (inches, + = right / forward), the corrected CoP offsets from neutral the
        // command used (inches), and the held back offset (inches, 0 unless
        // holding). The measured offsets are in DBG COP. About 50 bytes.
        if (leanMode.intentEnabled() && modeState.current() == LEAN)
        {
            const intent::Estimator &est = leanMode.getIntent();
            telemetry::Telemetry::logf("DBG INT %lu %d %.2f %.2f %.2f %.2f %.2f\n", static_cast<unsigned long>(now),
                                       static_cast<int>(est.state()), est.throwX(), est.throwY(), est.correctedX(),
                                       est.correctedY(), est.held());
        }
    }
    publishMotorLine(now);
    telemetry::TelemetryFrame frame;
    frame.timeMs = now;
    frame.mode = modeState.current();
    frame.lean = leanMode.getTelemetry();
    frame.userWeight = leanMode.getUserWeightEstimate();
    frame.remoteStopped = remoteMode.getTelemetry().stopped;
    frame.commands = motorTelemetry;
    const auto feedback = [](const VescStatus &motor)
    {
        return telemetry::MotorFeedback{motor.erpm / VESC_ERPM_PER_WHEEL_RPM,
                                        motor.lastRpmMs, motor.rpmFrames != 0};
    };
    frame.left = feedback(measuredMotors[0]);
    frame.right = feedback(measuredMotors[1]);
    frame.boostCurrent = assistBoostCurrent;
    telemetryOutput.publish(frame);
    // 20 Hz wheel-slip log, under the same condition as DBG BLC (LEAN, rolling;
    // on either sensor layout, it needs no centre of pressure). Last in the tick
    // on purpose, see publishSlipLine.
    if (VESC_IMU_SLIP_LOG && modeState.current() == LEAN && brakeComp.moving())
        publishSlipLine(now);
}

// ---------------------------------------------------------------- ALL-DATA LOG
// alldata.h has what and why; sd_log.h records 4-9 the fields. LOG ONLY: every
// line below reads state the firmware already holds and writes it into the ride
// log's RAM buffer. Nothing here is read back by the drive, the modes or a guard.
//
// The one thing outside the log it touches is the CAN bus, through the monitor
// (vesc_monitor.h LogConfig): at Full, riding in LEAN, about 2040 frames/s on
// the bus instead of about 1180 (IMU 2 x 40 polls/s x 12 frames, SELECTIVE
// 10/s x 14, on top of the status frames, commands and fault poll): about 55%
// of the 500 kbit/s bus instead of 31%. Command frames (packet types 1-3) win
// arbitration over every reply frame (5-8) and status frame (9+), so a command
// still waits for at most the one frame on the wire; a STATUS_1 can now queue
// behind an 11-frame IMU reply, about 3 ms instead of 1 ms, against the 100 ms
// it is trusted for. The Teensy receives about 1540 of those frames a second
// (730 before), so its 256-frame receive queue holds 166 ms (350 ms before):
// more than the 121 ms worst loop logged (a settings save, DISARM only, where
// the log polls at the DISARM rates: about 1100 frames/s, 233 ms).
// MEASURE ON THE FIRST RIDE: DBG SYS loopMax / canTxFail / tec / rec, and the
// TEENSY record's loopMaxUs, against a ride on the previous build.
static bool allLogQuiet = true; // the last pass's sdlog::quietMoment

static vescmon::LogConfig allDataMonitorConfig()
{
    const alldata::Rates r = alldata::rates(alldata::PROFILE);
    vescmon::LogConfig c;
    c.on = SD_LOG_ENABLED && r.on;
    c.quiet = allLogQuiet;
    c.imuFastMs = r.imuFastPolls ? 25 : vescmon::IMU_FAST_MS;
    c.imuIdleMs = r.imuFastPolls ? 50 : vescmon::IMU_IDLE_MS;
    c.selectiveMs = r.selectiveMs;
    return c;
}

static void logAllData(uint32_t now, bool quiet, bool sampled)
{
    allLogQuiet = quiet;
    constexpr alldata::Profile profile = alldata::PROFILE;
    const alldata::Rates r = quiet ? alldata::quietRates(profile) : alldata::rates(profile);
    sdstore::setRichText(r.richText);
    // A Bluetooth dump runs only when parked: the records pause so it always
    // outruns the newest sectors (alldata.h).
    if (!r.on || sdstore::dumpActive())
        return;
    const mode current = modeState.current();
    const uint8_t ids[2] = {motors.leftId, motors.rightId};
    uint8_t rec[2 + sdlog::ValuesHead + sdlog::ValuesRawMax];

    // CTRL: one per control tick.
    static uint32_t ticksSeen = 0;
    static alldata::Every ctrlEvery;
    if (allLogStats.controlTicks != ticksSeen)
    {
        ticksSeen = allLogStats.controlTicks;
        const bool driving = current != DISARM || benchRoutine.active() || safetyBrake;
        if (ctrlEvery.due(driving ? r.ctrlEvery : r.ctrlEveryDisarm))
        {
            static uint32_t cmdSeen[2] = {0, 0};
            sdlog::Ctrl c;
            c.ms = now;
            c.mode = static_cast<uint8_t>(current);
            c.flags = (stopGuard[0].engaged() ? sdlog::CtrlGuardL : 0) | (stopGuard[1].engaged() ? sdlog::CtrlGuardR : 0) |
                      (stopGuard[0].rolling() ? sdlog::CtrlRollingL : 0) |
                      (stopGuard[1].rolling() ? sdlog::CtrlRollingR : 0) |
                      (leanMode.reverseFlipped ? sdlog::CtrlReverseFlip : 0) |
                      (leanMode.isSeated() ? sdlog::CtrlSeated : 0) | (safetyBrake ? sdlog::CtrlSafetyBrake : 0) |
                      (sdLogTorque ? sdlog::CtrlTorque : 0);
            for (int i = 0; i < 2; ++i)
            {
                const VescCommandTap *tap = vescCommandTap(ids[i]);
                const uint8_t type = !tap ? sdlog::CmdNone : tap->type > 14 ? 14 : tap->type;
                const uint32_t n = tap ? tap->count - cmdSeen[i] : 0;
                if (tap)
                    cmdSeen[i] = tap->count;
                (i ? c.cmdTypeR : c.cmdTypeL) = type;
                (i ? c.cmdCountR : c.cmdCountL) = static_cast<uint8_t>(n > 15 ? 15 : n);
                (i ? c.cmdR : c.cmdL) = tap ? tap->value : 0;
            }
            const auto &lean = leanMode.getTelemetry();
            c.speed = lean.speed;
            c.turn = lean.turn;
            c.targetL = motorTelemetry.leftTargetRPM;
            c.targetR = motorTelemetry.rightTargetRPM;
            c.sentL = motorTelemetry.leftSmoothedRPM;
            c.sentR = motorTelemetry.rightSmoothedRPM;
            c.pidL = leftRPMSetpointPID.rpm();
            c.pidR = rightRPMSetpointPID.rpm();
            const auto &raw = leanMode.getRawReadings();
            for (int i = 0; i < 4; ++i)
                c.raw[i] = static_cast<uint16_t>(constrain(raw[i], 0, 65535));
            sdstore::addRecord(rec, sdlog::encodeCtrl(c, rec));
        }
    }

    // INTERNALS: with the 50 Hz sample.
    static alldata::Every internalsEvery;
    if (sampled && internalsEvery.due(r.internalsEvery))
    {
        sdlog::Internals s;
        s.ms = now;
        s.pidAccL = leftRPMSetpointPID.acceleration();
        s.pidAccR = rightRPMSetpointPID.acceleration();
        s.pidRateL = leftRPMSetpointPID.filteredRate();
        s.pidRateR = rightRPMSetpointPID.filteredRate();
        s.pidIntL = leftRPMSetpointPID.integral();
        s.pidIntR = rightRPMSetpointPID.integral();
        s.speedLimit = speedLimitMS;
        s.userMax = userMaxSpeedMS;
        s.filteredSpeed = leanMode.filteredSpeed;
        s.filteredTurn = leanMode.filteredTurn;
        s.sideForward = leanMode.sideForward;
        s.brakeShift = leanMode.getBrakeLeanShift();
        s.launchShift = leanMode.launchLeanShift;
        s.lateralShift = leanMode.lateralLeanShift;
        s.forwardLean = leanMode.getForwardLeanInches();
        const lean::CentreOfPressure &cop = leanMode.getCentreOfPressure();
        // Side-forward suppression is not kept by LeanDriveMode; it is what is
        // left of forwardLeanIn once the shifts are put back (LeanDriveMode.cpp,
        // corner branch). Only meaningful where that branch ran.
        if (current == LEAN && LeanDriveMode::layout() == lean::SensorLayout::Corner && !leanMode.intentEnabled() &&
            cop.valid && leanMode.centreOfPressureOffsetKnown())
            s.sideFwdCut = cop.at.y - s.brakeShift + (s.launchShift > 0.0f ? s.launchShift : 0.0f) -
                           leanMode.getNeutral().at.y - s.forwardLean;
        s.sideHeld = leanMode.sideForwardLatch.heldIn;
        s.sideResidual = leanMode.sideForwardLatch.residualIn;
        s.reverseSteer = leanMode.reverseSteer;
        s.rollingFraction = leanMode.rollingFraction;
        s.bcSpeed = brakeComp.speed();
        s.bcAccel = brakeComp.accel();
        s.bcLateral = brakeComp.lateralAccel();
        s.bcLateralFiltered = brakeComp.lateralAccelFiltered();
        s.wheelAccL = brakeComp.wheelAccel(0);
        s.wheelAccR = brakeComp.wheelAccel(1);
        s.flags = (brakeComp.valid() ? sdlog::InBrakeValid : 0) | (brakeComp.moving() ? sdlog::InBrakeMoving : 0) |
                  (leanMode.intentEnabled() ? sdlog::InIntentOn : 0) |
                  (leanMode.calibrationActive() ? sdlog::InCalibrating : 0) | (cop.valid ? sdlog::InCopValid : 0) |
                  (leanMode.centreOfPressureOffsetKnown() ? sdlog::InNeutralKnown : 0) |
                  (benchRoutine.active() ? sdlog::InBench : 0) | (vescJobActive() ? sdlog::InVescJob : 0);
        if (leanMode.intentEnabled())
        {
            const intent::Estimator &est = leanMode.getIntent();
            s.intentState = static_cast<uint8_t>(est.state());
            s.throwX = est.throwX();
            s.throwY = est.throwY();
            s.corrX = est.correctedX();
            s.corrY = est.correctedY();
            s.held = est.held();
        }
        s.copTotal = cop.total;
        sdstore::addRecord(rec, sdlog::encodeInternals(s, rec));
    }

    for (int i = 0; i < 2; ++i)
    {
        // IMU: every reply (the monitor's seq counts each one).
        static uint32_t imuSeen[2] = {0, 0};
        static alldata::Every imuEvery[2];
        const vescmon::ImuSide &m = vescMonitor.imu(i);
        if (m.logSeq != imuSeen[i])
        {
            imuSeen[i] = m.logSeq;
            if (imuEvery[i].due(r.imuEvery))
            {
                sdlog::Imu u;
                u.ms = m.logMs;
                u.side = static_cast<uint8_t>(i);
                u.fed = m.logFed;
                u.latencyMs = m.logLatencyMs;
                u.mask = m.logImu.mask;
                u.rpy[0] = m.logImu.roll;
                u.rpy[1] = m.logImu.pitch;
                u.rpy[2] = m.logImu.yaw;
                for (int k = 0; k < 3; ++k)
                {
                    u.acc[k] = m.logImu.acc[k];
                    u.gyro[k] = m.logImu.gyro[k];
                    u.mag[k] = m.logImu.mag[k];
                }
                for (int k = 0; k < 4; ++k)
                    u.q[k] = m.logImu.q[k];
                sdstore::addRecord(rec, sdlog::encodeImu(u, rec));
            }
        }
        // VALUES: every fault-poll reply and every SELECTIVE reply, as received.
        static uint32_t valuesSeen[2] = {0, 0}, selSeen[2] = {0, 0};
        const vescmon::Side &v = vescMonitor.side(i);
        if (v.replies != valuesSeen[i])
        {
            valuesSeen[i] = v.replies;
            if (r.values)
                sdstore::addRecord(rec, sdlog::encodeValues(v.lastMs, static_cast<uint8_t>(i), false, v.latencyMs,
                                                            v.raw, v.rawLen, rec));
        }
        const vescmon::Sel &sel = vescMonitor.sel(i);
        if (sel.replies != selSeen[i])
        {
            selSeen[i] = sel.replies;
            sdstore::addRecord(rec, sdlog::encodeValues(sel.lastMs, static_cast<uint8_t>(i), true, sel.latencyMs,
                                                        sel.raw, sel.rawLen, rec));
        }
        // VSTATUS: the CAN status frames as last received.
        static alldata::Interval statusClock[2];
        if (statusClock[i].due(now, r.vescStatusMs))
        {
            const VescStatus &st = measuredMotors[i];
            sdlog::VescFrames f;
            f.ms = now;
            f.side = static_cast<uint8_t>(i);
            for (int k = 0; k < VESC_STATUS_TYPES; ++k)
                f.age[k] = alldata::age8(st.typeFrames[k] != 0, now, st.typeMs[k]);
            memcpy(f.raw, st.raw, sizeof(f.raw));
            sdstore::addRecord(rec, sdlog::encodeVescFrames(f, rec));
        }
    }

    // TEENSY.
    static alldata::Interval teensyClock;
    if (teensyClock.due(now, r.teensyMs))
    {
        sdlog::Teensy t;
        t.ms = now;
        t.loops = allLogStats.loops;
        t.loopMaxUs = allLogStats.loopMaxUs;
        t.ctrlMinMs = allLogStats.ctrlMinMs == ~0u ? 0 : allLogStats.ctrlMinMs;
        t.ctrlMaxMs = allLogStats.ctrlMaxMs;
        allLogStats.loops = allLogStats.loopMaxUs = allLogStats.ctrlMaxMs = 0;
        allLogStats.ctrlMinMs = ~0u;
        t.cpuC = tempmonGetTemp();
        t.canRx = sysStats.canRx;
        t.canTxFail = vescTxFailures();
        const uint32_t ecr = FLEXCAN1_ECR; // read-only error counters
        t.tec = static_cast<uint8_t>(ecr & 0xFF);
        t.rec = static_cast<uint8_t>((ecr >> 8) & 0xFF);
        t.speedKnobRaw = static_cast<uint16_t>(speedKnob.lastRaw());
        t.profileKnobRaw = static_cast<uint16_t>(profileKnob.lastRaw());
        const auto knob = [](const knobs::RotarySwitch &k) {
            return static_cast<uint8_t>((k.position() & 0x0F) | (k.settled() ? 0x10 : 0) | (k.faulted() ? 0x20 : 0));
        };
        t.speedKnob = knob(speedKnob);
        t.profileKnob = knob(profileKnob);
        for (int l = 0; l < btnguard::Lines; ++l)
            t.buttons |= static_cast<uint8_t>((digitalReadFast(buttonPins[l]) == LOW ? 1 : 0) << l);
        t.selected = static_cast<uint8_t>(modeState.selected());
        t.pendingProfile = static_cast<uint8_t>(pendingProfile + 1);
        t.activeProfile = static_cast<uint8_t>(activeProfile + 1);
        t.battery = batteryVolts();
        t.userWeight = static_cast<uint16_t>(constrain(leanMode.getUserWeightEstimate(), 0, 65535));
        const auto &link = telemetry::Telemetry::link();
        t.btBytes = link.bytes;
        t.btDroppedLines = link.droppedLines;
        t.regenA = regenControl.target();
        t.flags = (leanMode.isSeated() ? sdlog::TnSeated : 0) | (safetyBrake ? sdlog::TnSafetyBrake : 0) |
                  (benchRoutine.active() ? sdlog::TnBench : 0) | (sdstore::dumpActive() ? sdlog::TnBtDump : 0) |
                  (quiet ? sdlog::TnQuiet : 0) | (vescJobActive() ? sdlog::TnVescJob : 0);
        sdstore::addRecord(rec, sdlog::encodeTeensy(t, rec));
    }
}

// The SD card log, every loop (sd_log.h). A sample of what is already in RAM
// goes into the log's buffer about 50 times a second; then the card layer gets
// its turn, with what the chair is doing (sdlog::quietMoment: when the laptop
// may fetch files). It never waits for the card: the card has its own thread
// (sd_store.cpp). Called last in loop(). Reads only; the one thing it changes
// outside the log is the USB serial input, which nothing else reads (the SD
// commands, sd_store.cpp).
static void updateSdLog()
{
    const uint32_t now = millis();
    const VescStatus &l = measuredMotors[0], &r = measuredMotors[1];
    const mode current = modeState.current();
    static sdlog::SampleClock clock;
    bool sampled = false;
    if (SD_LOG_ENABLED && clock.due(now, l.rpmFrames, r.rpmFrames))
    {
        sampled = true;
        sdlog::Sample s;
        s.ms = now;
        s.mode = static_cast<uint8_t>(current);
        const auto &lean = leanMode.getTelemetry();
        const bool rpmDrive = current == LEAN || current == REMOTE;
        const bool stopped = current == DISARM || (current == LEAN ? lean.stopped : remoteMode.getTelemetry().stopped);
        s.flags = (stopGuard[0].engaged() ? sdlog::FlagGuardL : 0) | (stopGuard[1].engaged() ? sdlog::FlagGuardR : 0) |
                  (leanMode.isSeated() ? sdlog::FlagSeated : 0) | (safetyBrake ? sdlog::FlagSafetyBrake : 0) |
                  (stopped ? sdlog::FlagStopped : 0) | (rpmDrive ? sdlog::FlagRpmDrive : 0) |
                  (TORQUE_LOOP_ENABLED && rpmDrive && sdLogTorque ? sdlog::FlagTorque : 0);
        s.ageL = l.rpmFrames ? now - l.lastRpmMs : 255;
        s.ageR = r.rpmFrames ? now - r.lastRpmMs : 255;
        s.speed = lean.speed;
        s.turn = lean.turn;
        s.targetL = motorTelemetry.leftTargetRPM;
        s.targetR = motorTelemetry.rightTargetRPM;
        s.sentL = motorTelemetry.leftSmoothedRPM;
        s.sentR = motorTelemetry.rightSmoothedRPM;
        s.rpmL = wheelRPM(0);
        s.rpmR = wheelRPM(1);
        s.motorL = l.current;
        s.motorR = r.current;
        s.batteryL = l.inputCurrent;
        s.batteryR = r.inputCurrent;
        s.vinL = l.inputVoltage;
        s.vinR = r.inputVoltage;
        s.dutyL = l.duty;
        s.dutyR = r.duty;
        const lean::CentreOfPressure &cop = leanMode.getCentreOfPressure();
        if (LeanDriveMode::layout() == lean::SensorLayout::Corner && cop.valid)
        {
            s.copX = cop.at.x;
            s.copY = cop.at.y;
            if (leanMode.centreOfPressureOffsetKnown())
            {
                s.copDx = cop.at.x - leanMode.getNeutral().at.x;
                s.copDy = cop.at.y - leanMode.getNeutral().at.y;
            }
        }
        const auto &raw = leanMode.getRawReadings();
        for (int i = 0; i < 4; ++i)
            s.raw[i] = static_cast<uint16_t>(constrain(raw[i], 0, 65535));
        if (VESC_IMU_SLIP_LOG)
        {
            s.yawL = gyroYaw[0].yaw(now);
            s.yawR = gyroYaw[1].yaw(now);
        }
        s.pivot = sdLogPivotWeight;
        s.brakeLevel = leanMode.getBrakeLevel();
        sdstore::add(s);
    }
    sdlog::Motion m;
    m.disarmed = current == DISARM;
    m.benchActive = benchRoutine.active();
    m.safetyBrake = safetyBrake;
    const auto fresh = [now](const VescStatus &v) {
        return v.rpmFrames != 0 && now - v.lastRpmMs <= common::CAL_STATUS_FRESH_MS;
    };
    m.freshL = fresh(l);
    m.freshR = fresh(r);
    m.rpmL = wheelRPM(0);
    m.rpmR = wheelRPM(1);
    if (SD_LOG_ENABLED)
        logAllData(now, sdlog::quietMoment(m), sampled);
    sdstore::service(now, m);
}

void loop()
{
    // The live tuning store: a second after the last change, standing still.
    if (tuningChangedAt && millis() - tuningChangedAt > 1000)
    {
        const auto still = [](const VescStatus &m) { return fabsf(m.erpm / VESC_ERPM_PER_WHEEL_RPM) < 3.0f; };
        if (modeState.current() == DISARM ||
            (modeState.current() == LEAN && still(measuredMotors[0]) && still(measuredMotors[1])))
        {
            tuningChangedAt = 0;
            saveTuning();
        }
    }
    if (settingsChangedAt && millis() - settingsChangedAt > 2000 && modeState.current() == DISARM)
    {
        settingsChangedAt = 0;
        saveSettingsToActiveProfile("settings-changed");
    }
    {
        // Which firmware is running, every 5 s, so the laptop can confirm an upload
        // took (tools/upload_on_plug.sh prints the stamp it just built).
        static uint32_t lastBootLine = 0;
        if (millis() - lastBootLine >= 5000)
        {
            lastBootLine = lastLongLineMs = millis();
            telemetry::Telemetry::logf("DBG BOOT stamp=%08lx new=%d up=%lu\n", static_cast<unsigned long>(BUILD_STAMP),
                                       firmwareIsNew, static_cast<unsigned long>(millis() / 1000));
            // Which control options this build has (src/options.h), with every boot
            // line, so each SD ride file says what was ridden. LOG ONLY. About 50 bytes
            // every 5 s. A = Option A's rung (-1 off); B, C, D = 1 when built in.
            telemetry::Telemetry::logf("DBG EVT %lu options A=%d B=%d C=%d D=%d name=%s\n",
                                       static_cast<unsigned long>(millis()), options::A_RUNG, options::B_TORQUE ? 1 : 0,
                                       options::C_YAW ? 1 : 0, options::D_INTENT ? 1 : 0, options::name());
        }
    }
    logSettingsInForce();
    static uint32_t loopStartUs = micros();
    const uint32_t loopUs = micros() - loopStartUs; // the previous loop, start to start
    loopStartUs += loopUs;
    sysStats.loopMaxUs = max(sysStats.loopMaxUs, loopUs);
    ++sysStats.loops;
    allLogStats.loopMaxUs = max(allLogStats.loopMaxUs, loopUs);
    ++allLogStats.loops;

    updateKnobs();
    updateModeInputs();
    packetSerial.update();
    CAN_message_t feedback;
    for (int i = 0; i < 32 && can1.read(feedback); ++i)
    {
        ++sysStats.canRx;
        vescHandleFrame(feedback, motors.leftId, measuredMotors[0]);
        vescHandleFrame(feedback, motors.rightId, measuredMotors[1]);
        if (feedback.flags.extended && (feedback.id & 0xFF) == vescprobe::PROBE_CAN_ID)
            ++probeFrames;
        if (vescprobe::handleFrame(feedback, probeReply))
        {
            ++probeReplies;
            if (vescApplier.active())
                vescApplier.onReply(probeReply);
            else if (vescPatcher.active() && vescPatcher.onReply(probeReply))
            {
                // Stream the config it just read as DBG VCONF too, so the
                // laptop's view of that VESC is fresh after a write.
                if (probeReply.data[0] == vescprobe::COMM_GET_MCCONF || probeReply.data[0] == vescprobe::COMM_GET_APPCONF)
                    logProbeReply();
            }
            else if (!vescMonitor.onReply(probeReply, millis()))
            {
                // Every motor config read (the regen read-backs and the periodic probe)
                // also tells the regen limit test what each VESC holds.
                const int side = probeReply.fromId == motors.leftId ? 0 : probeReply.fromId == motors.rightId ? 1 : -1;
                if (probeReply.crcOk)
                    regenControl.onMcconf(side, probeReply.data, probeReply.len, millis());
                logProbeReply();
            }
            probeReply.done = false;
        }
    }
    updateGyroYaw(millis());
    vescMonitor.flushFaults(); // a DBG VFAULT goes out as soon as there is room
    // DBG BENCH lines likewise: queued, never dropped by a busy link.
    while (benchRoutine.hasLine() && telemetry::Telemetry::hasRoom(strlen(benchRoutine.line())))
    {
        telemetry::Telemetry::logf("%s", benchRoutine.line());
        benchRoutine.popLine();
    }
    if (TORQUE_LOOP_ENABLED && torqueSignCheck.hasLine() &&
        telemetry::Telemetry::hasRoom(strlen(torqueSignCheck.line())))
    {
        telemetry::Telemetry::logf("%s", torqueSignCheck.line());
        torqueSignCheck.popLine();
    }
    {
        const bool disarmed = modeState.current() == DISARM;
        // The applier starts only when no monitor/probe reply is in flight; while it
        // runs, the monitor asks nothing (both share the reply path to PROBE_CAN_ID).
        // Never starts a VESC settings write while the bench test spins the motors.
        vescApplier.maybeStart(vescFresh(measuredMotors[0], 500) && vescFresh(measuredMotors[1], 500) &&
                                   !vescMonitor.busy(millis()) && !benchRoutine.active() && !vescPatcher.active(),
                               disarmed, motors.leftId, motors.rightId);
        vescApplier.update(can1, disarmed);
        vescApplier.repeatSummary();
        updateRegen(millis()); // before the monitor, so a read-back it asks for goes out this loop
        // A Bluetooth VESC write may go out only while still in DISARM with both
        // wheels still (it aborts, unwritten, otherwise). Same freshness and speed
        // rules as when it was accepted (vescPatchGate).
        const vescpatch::Gate g = vescPatchGate();
        const bool writeOk = g.disarmed && !g.safetyBrake && g.fresh[0] && g.fresh[1] &&
                             fabsf(g.rpmLeft) < vescpatch::StillRpm && fabsf(g.rpmRight) < vescpatch::StillRpm;
        vescPatcher.update(can1, writeOk, !vescMonitor.busy(millis()));
        vescPatcher.flushLog();
        if (vescPatcher.takeWritten())
            settingsFlashUntil = millis() + SETTINGS_FLASH_MS; // the four-LED blink: a VESC setting landed
        // IMU polls for the slip log: 50 Hz per VESC in LEAN, 5 Hz otherwise.
        vescMonitor.enableImu(VESC_IMU_SLIP_LOG);
        vescMonitor.setImuFast(modeState.current() == LEAN);
        vescMonitor.setLog(allDataMonitorConfig()); // all-data log extras (alldata.h); log only
        vescMonitor.update(can1, millis(), motors.leftId, motors.rightId, !vescJobActive());
    }
    updateDrive();
    updateModeLEDs();
    updateProfileLED();
    replyToConfiguration();

    publishTelemetry();
    updateSdLog();
}
