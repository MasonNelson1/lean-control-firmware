#include "DriveSettings.h"

#include "../lean_intent.h"

#include <EEPROM.h>

namespace settings
{
    using namespace config;

    Registry &registry()
    {
        // A function-local instance is ready when any translation unit registers a
        // global field, regardless of global initialization order between files.
        static Registry fields;
        return fields;
    }

    namespace
    {
        // Construct roots before child groups, and all groups before their fields.
        Group drive(registry(), 1, "Drive behavior");
        Group lean(registry(), 2, "Lean control");
        Group gains(registry(), 3, "Plus layout gains", false, &lean);
        // Group ID 4 is retired with the directional saturation factors.
        Group response(registry(), 5, "Response curves", false, &lean);
        Group timing(registry(), 6, "Communication and timing", true);
        Group calibration(registry(), 7, "Calibration", true);
        Group motor(registry(), 8, "Motor configuration", true);
        Group pid(registry(), 9, "Wheel RPM PID", true);
        Group normal(registry(), 10, "Normal operation", true, &pid);
        Group transition(registry(), 11, "Transitions (reserved)", true, &pid);
        Group corner(registry(), 12, "Corner layout reach", false, &lean);
        Group cornerSensors(registry(), 13, "Corner layout sensors", true);
        Group benchGroup(registry(), 14, "Bench test (wheels off)", true);
        Group regenGroup(registry(), 15, "Battery regen test", true);

        constexpr Choice Modes[] = {{common::LEAN, "LEAN"}, {common::REMOTE, "REMOTE"}, {common::DISARM, "DISARM"}, {common::ASSIST, "ASSIST"}};
        constexpr Choice BenchChoices[] = {{static_cast<uint8_t>(bench::Request::Off), "OFF"},
                                           {static_cast<uint8_t>(bench::Request::Run), "RUN"}};
        constexpr Choice Layouts[] = {{static_cast<uint8_t>(lean::SensorLayout::Plus), "PLUS"},
                                      {static_cast<uint8_t>(lean::SensorLayout::Corner), "CORNER"}};
        // 0.5,0.25 is a square law (speed = lean^2): fine control near
        // standstill, full speed at full lean. Set on the chair 2026-12-02
        // 19:57 and ridden for the rest of that session (E16); 0.21,0.09
        // before that.
        constexpr float DefaultForewardBackKnee[] = {0.5f, 0.25f};
        constexpr float DefaultAssistKnee[] = {0.44f, 0.61f};
        constexpr float DefaultLeftRightKnee[] = {0.35f, 0.20f};
        // Fit two segments to (speed + 0.1)^0.47 over positive speed.
        constexpr float FullSpeedTurnGain = 1.0458f;
        constexpr float DefaultTurnMix[] = {0.0f, 0.3388f, 0.293f, 0.6447f, 1.0f, FullSpeedTurnGain};
        constexpr Parameter TurnMixBounds[] = {
            {"Zero speed", 0.0f, 0.0f}, {"Turn gain at zero speed", 0.0f, FullSpeedTurnGain},
            {"Knee speed", 0.001f, 0.999f}, {"Knee gain", 0.0f, FullSpeedTurnGain},
            {"Full speed", 1.0f, 1.0f}, {"Full-speed gain", FullSpeedTurnGain, FullSpeedTurnGain}
        };
        constexpr Parameter KneeBounds[] = {{"Knee input", 0.001f, 0.999f}, {"Knee output", 0.001f, 0.999f}};
        constexpr auto DefaultPid = RPMSetpointPID::defaultTuning();

        // EEPROM.update avoids programming an unchanged byte. Persistence controls
        // bank selection, integrity checking, and the final commit marker.
        class EepromStorage : public Storage
        {
            uint8_t read(size_t address) const override { return EEPROM.read(address); }
            void update(size_t address, uint8_t value) override { EEPROM.update(address, value); }
        } eeprom;
        static_assert(E2END + 1 >= Persistence::StorageSize, "Configuration slots exceed EEPROM capacity");
    } // namespace

    // IDs are part of the storage format. Keep them stable when moving or renaming a
    // field, and never reuse a retired ID. Add a declaration and consume its get()
    // value to expose a setting through discovery. Cached consumers also need their
    // derived values refreshed in main.cpp's applyRuntimeSettings().
    EnumField<common::mode, 4> defaultMode(registry(), 1,
                                           {drive, "Startup drive mode", "Drive mode selected at power-on. LEAN requires calibration and REMOTE requires a fresh controller command.", "", true},
                                           common::DISARM, Modes);
    ConfigField<float> deadband(registry(), 2,
                                {drive, "Lean deadband", "Normalized lean input below this magnitude is treated as zero before shaping. Plus layout only; the corner layout has its own deadzone in inches."},
                                0.05f, 0.01f, 1.0f);

    ConfigField<float> frontGain(registry(), 10,
                                 {gains, "Front gain", "Multiplier applied to the front sensor after subtracting its calibrated floor. Plus layout only.", "×"}, 2, 0.01f, 100);
    ConfigField<float> rearGain(registry(), 11,
                                {gains, "Rear gain", "Multiplier applied to the rear sensor after subtracting its calibrated floor. Plus layout only.", "×"}, 3, 0.01f, 100);
    ConfigField<float> leftGain(registry(), 12,
                                {gains, "Left gain", "Multiplier applied to the left sensor after subtracting its calibrated floor. Plus layout only.", "×"}, 1, 0.01f, 100);
    ConfigField<float> rightGain(registry(), 13,
                                 {gains, "Right gain", "Multiplier applied to the right sensor after subtracting its calibrated floor. Plus layout only.", "×"}, 1, 0.01f, 100);

    // Field IDs 20-23 are retired; normalize lean differences by rider weight.

    // Sensor layout and the corner layout's settings (IDs 90-107). The math is in
    // driveModes/lean_layout.h, which also holds the defaults and the sensor
    // positions. These 20 fields take 125 bytes of each saved profile. Two
    // budgets, each guarded by a test in drive_settings_test.cpp:
    //  - stored: a saved profile holds the persistent fields only, 408 of 415
    //    bytes on the Teensy (Persistence::ProfileCapacity; "fits one saved
    //    profile"). 7 bytes are left, so the next float (8 bytes) does not fit:
    //    it needs a storage-format change or a retired field.
    //  - upload: the dashboard sends every field, the RAM-only ones included,
    //    594 of 640 bytes on 2026-12-09 (config::ProfileUploadCapacity;
    //    "dashboard profile upload").
    EnumField<lean::SensorLayout, 2> sensorLayout(registry(), 90,
                                                  {lean, "Sensor layout", "PLUS: one sensor in front of, behind, left and right of centre, steering from front-minus-back and right-minus-left. CORNER: one sensor at each corner, steering from the rider's centre of pressure. Takes effect at the next calibration."},
                                                  lean::SensorLayout::Corner, Layouts);
    ConfigField<float> cornerDeadzone(registry(), 91,
                                      {corner, "Deadzone", "Centre-of-pressure travel from neutral, per axis, that is ignored. Output ramps up from zero at its edge.", "in"},
                                      lean::DefaultDeadzone, 0.0f, lean::MaxDeadzone);
    ConfigField<float> reachForward(registry(), 92,
                                    {corner, "Full lean forward", "Centre-of-pressure travel forward of neutral (of the relaxed posture, when one is captured) that gives full forward speed. A dynamic calibration overrides this for the current rider.", "in"},
                                    lean::DefaultReachForward, lean::MinReach, lean::MaxReach);
    ConfigField<float> reachBack(registry(), 93,
                                 {corner, "Full lean back", "Distance behind neutral (a positive number) that gives full reverse. A dynamic calibration overrides this for the current rider.", "in"},
                                 lean::DefaultReachBack, lean::MinReach, lean::MaxReach);
    ConfigField<float> reachLeft(registry(), 94,
                                 {corner, "Full lean left", "Distance left of neutral (a positive number) that gives a full left turn. A dynamic calibration overrides this for the current rider.", "in"},
                                 lean::DefaultReachLeft, lean::MinReach, lean::MaxReach);
    ConfigField<float> reachRight(registry(), 95,
                                  {corner, "Full lean right", "Distance right of neutral that gives a full right turn. A dynamic calibration overrides this for the current rider.", "in"},
                                  lean::DefaultReachRight, lean::MinReach, lean::MaxReach);
    ConfigField<float> passiveMargin(registry(), 96,
                                     {corner, "Relaxed posture margin", "After a second calibrate press captures the relaxed posture, speed stays zero from the upright to the relaxed posture plus this margin at each end. Replaces the deadzone on the forward/back axis.", "in"},
                                     lean::DefaultPassiveMargin, 0.0f, lean::MaxDeadzone);
    // Braking lean compensation (brake_lean_comp.h, 2026-12-01). 0 = off.
    ConfigField<float> brakeLeanComp(registry(), 97,
                                     {corner, "Braking lean compensation", "Slowing down throws the rider's upper body forward, which reads as a forward lean and eases off the brake. This moves the centre of pressure back by this much per m/s² of measured deceleration while rolling forward. 0 = off. Raise in small steps.", "in per m/s²"},
                                     common::BRAKE_LEAN_COMP_DEFAULT, 0.0f, brakecomp::MaxGain);
    // Braking turn fade (brake_lean_comp.h, 2026-12-01). 0 = off: the turn is untouched.
    ConfigField<float> brakeTurnFade(registry(), 98,
                                     {corner, "Braking turn fade", "Fraction of the turn taken away while braking hard, so a sideways wobble in a hard stop doesn't swing the chair. Fades in from 0.5 to 2 m/s² of deceleration and returns over about a second. 0 = off; 0.9 leaves 10% of the turn."},
                                     0.0f, 0.0f, brakecomp::MaxTurnFade);

    // Channel names are the ADC pins'. Since 2026-12-01 F = front-left, B = back-left,
    // L = back-right, R = front-right (lean::CornerPositions).
    ConfigField<uint16_t> emptyPlateF(registry(), 100,
                                      {cornerSensors, "Empty plate F (front-left)", "Raw reading of channel F with the plate on and nobody seated. Force is counted above this.", "ADC counts"},
                                      lean::DefaultEmptyPlateF, 0, 4095);
    ConfigField<uint16_t> emptyPlateB(registry(), 101,
                                      {cornerSensors, "Empty plate B (back-left)", "Raw reading of channel B with the plate on and nobody seated. Force is counted above this.", "ADC counts"},
                                      lean::DefaultEmptyPlateB, 0, 4095);
    ConfigField<uint16_t> emptyPlateL(registry(), 102,
                                      {cornerSensors, "Empty plate L (back-right)", "Raw reading of channel L with the plate on and nobody seated. Force is counted above this.", "ADC counts"},
                                      lean::DefaultEmptyPlateL, 0, 4095);
    ConfigField<uint16_t> emptyPlateR(registry(), 103,
                                      {cornerSensors, "Empty plate R (front-right)", "Raw reading of channel R with the plate on and nobody seated. Force is counted above this.", "ADC counts"},
                                      lean::DefaultEmptyPlateR, 0, 4095);
    // Gains default to 1. E10's bare-sensor test hinted back-right read about half,
    // but the plate-on known-weight check (E11) located 28.2 lb within 0.4" with all
    // gains at 1, so the system needs no correction today.
    ConfigField<float> cornerGainF(registry(), 104,
                                   {cornerSensors, "Gain F (front-left)", "Multiplier on channel F's force above the empty plate, to even out sensor sensitivity.", "×"}, 1.0f, 0.1f, 10.0f);
    ConfigField<float> cornerGainB(registry(), 105,
                                   {cornerSensors, "Gain B (back-left)", "Multiplier on channel B's force above the empty plate, to even out sensor sensitivity.", "×"}, 1.0f, 0.1f, 10.0f);
    ConfigField<float> cornerGainL(registry(), 106,
                                   {cornerSensors, "Gain L (back-right)", "Multiplier on channel L's force above the empty plate, to even out sensor sensitivity.", "×"}, 1.0f, 0.1f, 10.0f);
    ConfigField<float> cornerGainR(registry(), 107,
                                   {cornerSensors, "Gain R (front-right)", "Multiplier on channel R's force above the empty plate, to even out sensor sensitivity.", "×"}, 1.0f, 0.1f, 10.0f);


    // The knee is one atomic value, so input/output constraints can be checked
    // together. LeanDriveMode derives its exponent from the accepted coordinates.
    ProfileField<2> leanForewardBackResponse(registry(), 30,
                                             {response, "Lean foreward response", "Signed power curve for normalized speed after the deadband. Lower knee output softens small inputs."},
                                             Editor::SignedPower, DefaultForewardBackKnee, KneeBounds);
    ProfileField<2> leanSideToSideResponse(registry(), 31,
                                           {response, "Lean turning response", "Signed power curve for normalized turn after the deadband. Lower knee output softens small inputs."},
                                           Editor::SignedPower, DefaultLeftRightKnee, KneeBounds);
    ProfileField<2> assistResponse(registry(), 32,
                                   {response, "Assist response", "Signed power curve for normalized assist power "},
                                   Editor::SignedPower, DefaultAssistKnee, KneeBounds);
    ConfigField<float> assistMaxBoostAmps(registry(), 33,
                                         {drive, "Assist max boost", "Maximum requested boost current per motor.", "A"},
                                         25.0f, 5.0f, 30.0f);
    ConfigField<float> assistSlowdownRPM(registry(), 34,
                                        {drive, "Assist slowdown threshold", "Drop below the filtered wheel speed that triggers reduced boost on that wheel.", "RPM"},
                                        4.0f, 1.0f, 5.0f);
    ConfigField<float> assistSlowdownBoostFraction(registry(), 35,
                                                  {drive, "Assist slowdown boost fraction", "Fraction of normal boost delivered to a slowing wheel. 0.3 delivers 30% of normal boost."},
                                                  0.3f, 0.1f, 0.5f);

    ProfileField<6> leanTurnMix(registry(), 36,
                               {response, "Lean turn mixing", "Turn multiplier versus absolute shaped speed. The point on the vertical axis sets the turn gain at zero speed."},
                               Editor::PiecewiseLinear, DefaultTurnMix, TurnMixBounds);

    // These bounds keep the watchdog at or below its original timeout and the
    // control loop at 100 Hz or faster. Hard propulsion limits stay in drive_constants.h.
    ConfigField<unsigned long> controllerTimeout(registry(), 40,
                                                 {timing, "Controller timeout", "Maximum time since the last accepted controller packet before remote targets go to zero.", "ms"}, 100, 30, 500);
    // Field ID 41 ("Button debounce", ms) is retired (2026-12-01). It was unused
    // since buttons qualify on fixed times (button_guard.h) and its 8 bytes per
    // saved profile were needed for ID 97: a dashboard profile upload was at 413
    // of 415 bytes (the upload now has its own, larger limit; see the corner
    // settings above). Saved settings and profiles that still carry a record for 41
    // load as before; unknown IDs are skipped (Persistence.cpp applyTlvs).
    ConfigField<uint32_t> controlPeriod(registry(), 42,
                                        {timing, "Control period", "Interval between wheel command / PID updates. ", "ms"}, 5, 2, 15);

    ConfigField<int> calibrationSamples(registry(), 50,
                                        {calibration, "Calibration samples", "Number of readings averaged per sensor when the calibration button is pressed.", "samples"}, 20, 5, 500);
    ConfigField<int> defaultFloor(registry(), 51,
                                  {calibration, "Default sensor floor", "ADC baseline used for sensor telemetry until a successful calibration. Calibration is still required to drive in LEAN.", "ADC counts"}, 400, 0, 1024);

    // Left = 2, right = 26: the real IDs on the chair (confirmed by Mason 2026-11-21). Don't swap.
    ConfigField<uint8_t> leftVesc(registry(), 60,
                                  {motor, "Left VESC ID", "CAN address of the left motor controller. The two addresses must differ."}, 2, 0, 253);
    ConfigField<uint8_t> rightVesc(registry(), 61,
                                   {motor, "Right VESC ID", "CAN address of the right motor controller. The two addresses must differ."}, 26, 0, 253);
    ConfigField<float> wheelCircumference(registry(), 62,
                                          {motor, "Wheel circumference", "Measured rolling circumference. Updates LINEAR_TO_RPM for wheel speed and acceleration conversion.", "m"},
                                          common::WHEEL_CIRCUMFERENCE_M, 1.80f, 2.00f);

    // RAM only (persistent = false): left out of every EEPROM save and profile, so
    // it costs no profile bytes and is OFF at every power-on. Setting it marks no
    // unsaved change. main.cpp starts the bench routine when it reads RUN.
    EnumField<bench::Request, 2> benchTest(registry(), 110,
                                           {benchGroup, "Bench test",
                                            "WHEELS OFF. RUN spins both motors through a ~60 s test and logs DBG BENCH lines. "
                                            "DISARM, empty seat and still wheels only; any button, sitting down, a VESC "
                                            "fault or OFF aborts. Never saved.",
                                            "", false, /*persistent=*/false},
                                           bench::Request::Off, BenchChoices);

    // Regen limit (regen_limit.h). RAM only like the bench trigger: it starts at
    // the 7.5 A baseline (drive_constants.h REGEN_LIMIT_BASELINE_A) at every
    // power-on even after Save, and is never in a profile. main.cpp sends it to
    // both VESCs once a raise is allowed and sets it back to 3 A itself on a
    // suspected battery protection trip, a VESC going silent, or a read-back mismatch.
    RaiseLimitedField regenLimit(registry(), 111,
                                 {regenGroup, "Regen limit per side",
                                  "Battery charge current each VESC may push back during braking (l_in_current_min, "
                                  "sent live). Starts at 7.5 A at every power-on. Raise by at most 2.5 A per set; lowering "
                                  "is unlimited. Falls back to 3 A by itself on a suspected battery trip. Never saved.",
                                  "A", false, /*persistent=*/false},
                                 common::REGEN_LIMIT_BASELINE_A, common::REGEN_LIMIT_DEFAULT_A,
                                 common::REGEN_LIMIT_MAX_A, common::REGEN_LIMIT_MAX_RAISE_A);

    ConfigField<float> wheelHoldBrake(registry(), 112,
                                      {drive, "Wheel hold brake",
                                       "A wheel still rolling one way while the rider asks for a stop or the other way is "
                                       "braked with up to this much current, more the further it is from the ask. 0 = off "
                                       "(the wheel coasts down under the speed loop, slowly). Never saved.",
                                       "A", false, /*persistent=*/false},
                                      common::STOP_GUARD_BRAKE_MAX_A, 0.0f, common::STOP_GUARD_BRAKE_MAX_A);

    ConfigField<bool> reverseSteer(registry(), 113,
                                   {lean, "Reverse steering flip",
                                    "ON: while the chair rolls backward the turn is reversed, so leaning back-left backs "
                                    "the chair to the left. It follows the measured wheel speed and fades through zero, "
                                    "never a jump. OFF: a side lean always turns the same way. Never saved.",
                                    "", false, /*persistent=*/false},
                                   // Off: ON was live for 21:58-22:00, 22:03-22:12 and 22:34-22:51 on
                                   // 2026-12-02 and nobody was asked how reversing felt (E16). It
                                   // gets its own run, with the rider told it is on.
                                   false);

    ConfigField<float> turnResponseTime(registry(), 120,
                                        {lean, "Turn response time",
                                         "How quickly the turn follows a side lean. Smaller is closer to one-to-one and passes "
                                         "more of the wobble in the lean. Never saved.",
                                         "s", false, /*persistent=*/false},
                                        common::LEAN_TURN_TAU_S, 0.01f, 0.5f);
    ConfigField<float> turnMaxRate(registry(), 121,
                                   {lean, "Turn max rate",
                                    "The fastest the commanded wheel difference may change (half difference, RPM per second). "
                                    "Never saved.",
                                    "RPM/s", false, /*persistent=*/false},
                                   common::LEAN_TURN_MAX_RATE_RPM_S, 50.0f, 1000.0f);
    ConfigField<float> leanFilterTime(registry(), 122,
                                      {lean, "Lean filter time",
                                       "Smoothing of the speed and turn commands from the lean, to stop the chair and the "
                                       "rider rocking each other. 0 = off. Larger is smoother and slower. Never saved.",
                                       "s", false, /*persistent=*/false},
                                      common::LEAN_FILTER_TAU_S, 0.0f, 0.5f);
    ConfigField<float> launchLeanComp(registry(), 123,
                                      {lean, "Launch lean compensation",
                                       "Speeding up leaves the upper body behind, which reads as a back lean. This moves "
                                       "the centre of pressure forward by this much per m/s2 of measured acceleration. "
                                       "0 = off. Raise in steps of 0.1: too much feeds itself. Never saved.",
                                       "in per m/s2", false, /*persistent=*/false},
                                      common::LAUNCH_COMP_DEFAULT, 0.0f, 1.5f);

    // Turn lean compensation (brake_lean_comp.h, 2026-12-05). 0 = off.
    ConfigField<float> turnLeanComp(registry(), 125,
                                    {lean, "Turn lean compensation",
                                     "Turning throws the upper body outward, which reads as leaning out of the turn. This "
                                     "moves the centre of pressure back toward the turn per m/s2 of sideways acceleration. "
                                     "0 = off. Steps of 0.05. Never saved.",
                                     "in per m/s2", false, /*persistent=*/false},
                                    // 0.235 = the 0.15 Mason called "feels great" (2026-12-05), which was set
                                    // while the track width was still the 0.60 m guess: x 0.94 / 0.60.
                                    0.235f, 0.0f, brakecomp::MaxLateralGain);

    // Turn carry speed (lean_wheel_targets.h, 2026-12-05). 0 = the 12/02 rule.
    ConfigField<float> turnCarrySpeed(registry(), 126,
                                      {lean, "Turn carry speed",
                                       "Fraction of the measured speed the chair keeps when the rider leans sideways with "
                                       "little forward lean. 0 = as before: it slows to what the turn needs. Never saved.",
                                       "", false, /*persistent=*/false},
                                      // 0.8: ridden 2026-12-05 13:36, "slightly better", Charles: make it the default.
                                      0.8f, 0.0f, common::LEAN_CARRY_MAX_FRACTION);
    // Crawl pivot speed (lean_wheel_targets.h, 2026-12-05). 0 = as before.
    ConfigField<float> crawlPivotSpeed(registry(), 127,
                                       {lean, "Crawl pivot speed",
                                        "Rolling speed up to which the inside wheel may run backward in a turn, so slow "
                                        "turns pivot about the chair. 0 = as on 12/02. Never saved.",
                                        "RPM", false, /*persistent=*/false},
                                       // 17 at power-on (2026-12-05 14:30): the ride of 14:22 was meant to
                                       // test the pivot and had it OFF, because a profile selection 2.5 min
                                       // after boot put every unsaved setting back to its default. Sent by
                                       // hand it does not survive that; as the default it does.
                                       // 45 with the continuous rule of 14:50 (lean_wheel_targets.h): the whole asked turn
                                       // is allowed up to 1.4 m/s. Above about 1.6 m/s the turn asked is smaller
                                       // than the forward part anyway, so nothing changes there.
                                       // 15 with Option A off (2026-12-09): at 45 the pivot logic engaged
                                       // while rolling at 33-53 RPM and turned circles into polygons: the
                                       // inner wheel flipped backward, the lead limit cut the outer wheel,
                                       // the rider was thrown, about every 1.3 s. 15 keeps it to crawling.
                                       // Rung builds keep 45.
                                       common::OPTION_A_OFF ? 15.0f : 45.0f, 0.0f, common::LEAN_PIVOT_HOLD_MAX_RPM);
    ConfigField<float> pivotSpinSpeed(registry(), 128,
                                      {lean, "Pivot spin speed",
                                       "Each wheel's speed in a spin at full side lean and low speed. 52 = no extra. "
                                       "Smaller leans are not changed. Never saved.",
                                       "RPM", false, /*persistent=*/false},
                                      common::LEAN_PIVOT_SPIN_DEFAULT_RPM, 30.0f, 90.0f);
    ConfigField<float> pivotTurnRate(registry(), 129,
                                     {lean, "Pivot turn rate",
                                      "The fastest the wheel difference may change in a pivot turn (half difference). "
                                      "Never below Turn max rate. Never saved.",
                                      "RPM/s", false, /*persistent=*/false},
                                     common::LEAN_PIVOT_RATE_DEFAULT_RPM_S, 50.0f, 1000.0f);
    ConfigField<float> pivotLeadLimit(registry(), 130,
                                      {lean, "Pivot lead limit",
                                       "In a pivot, how far one wheel may run ahead of the other. Smaller keeps the "
                                       "chair on the spot (or backing, if leaning back) and spins up later. 0 = off.",
                                       "RPM", false, /*persistent=*/false},
                                      // 20: ridden 2026-12-05 15:21, "much, much better", but he still cut into
                                      // the defender a little. 10 from 16:10: the wheel that is ahead may lead by
                                      // half as much, so the chair's middle creeps half as far, and the spin
                                      // waits that much more on the wheel that has to reverse.
                                      // 20 again from 2026-12-08: at 10 a 180 entered while rolling at 30-38 RPM
                                      // took 0.55-1.05 s from full side lean to turning (0.2-0.45 s from a
                                      // standstill). Both wheels were braked to the 8 RPM floor for about 0.6 s,
                                      // the outside one from 45 RPM when it needed 54 (18:21:26). Riders: "the
                                      // 180s feel like they have a delay". 20 was flashed at 18:27 and never ridden
                                      // in a 180; back to 10 the same evening, because 10 is what stopped the
                                      // chair cutting into the defender on 12/05 and the delay is to be fixed in
                                      // how fast the chair sheds its speed, not by letting it creep.
                                      // 30 from 2026-12-08 21:30, on the team's own hands: spun by hand in
                                      // DISARM (SD log LEAN0025), a 180 from a 0.8-1.4 m/s roll took 0.95-1.25 s
                                      // and the chair travelled 0.5-1.6 m forward while it turned; they do not
                                      // stop first. On the spot it took 0.9-1.0 s and drifted 0.15 m. The chair
                                      // at 10 took 1.4-1.8 s and, from a roll, carved for metres at 100-140
                                      // deg/s where the hands did 205-255. Not ridden at 30.
                                      // Option A (2026-12-09): 30 from rung 2, together with the pivot drift
                                      // gain at 10 (drive_constants.h PIVOT_LEAD_LIMIT_DEFAULT_RPM says why).
                                      common::PIVOT_LEAD_LIMIT_DEFAULT_RPM, 0.0f, 80.0f);
    ConfigField<float> pivotDriftGain(registry(), 131,
                                      {lean, "Pivot drift gain",
                                       "In a slow far-over turn, how fast the chair backs off (or creeps forward) per "
                                       "inch of back (or forward) lean. 0 = off. Never saved.",
                                       "RPM/in", false, /*persistent=*/false},
                                      // Off from 16:00 to 16:15: three versions of the back-off each made the
                                      // pivot worse (the last cut the spin from 158 to 36-56 deg/s).
                                      // 25 from 16:15, with the one-sided lead limit (lean_wheel_targets.h):
                                      // a flick straight to the side backs off at about 12 RPM (0.4 m/s).
                                      // Option A (2026-12-09): 10 from rung 2. At 25 a spin on the spot with
                                      // Mason sitting as he does asked -14 RPM of backing and held the forward
                                      // wheel back for 0.16 s (drive_constants.h PIVOT_DRIFT_GAIN_DEFAULT_RPM_IN).
                                      common::PIVOT_DRIFT_GAIN_DEFAULT_RPM_IN, 0.0f, 120.0f);
    ConfigField<float> pivotDriftSetPoint(registry(), 132,
                                          {lean, "Pivot drift set point",
                                           "Forward lean, inches from neutral, at which a slow far-over turn stays on "
                                           "the spot. Less forward than this backs off. Never saved.",
                                           "in", false, /*persistent=*/false},
                                          common::LEAN_PIVOT_DRIFT_OFFSET_IN, -1.0f, 1.5f);
    ConfigField<float> reverseBrake(registry(), 133,
                                    {drive, "Reverse brake",
                                     "Brake current for a rolling wheel the rider asks to go the other way (backing "
                                     "up, the inside wheel of a 180). 0 = as before: in proportion to how far the "
                                     "wheel is from the ask. Never saved.",
                                     "A", false, /*persistent=*/false},
                                    common::REVERSE_BRAKE_DEFAULT_A, 0.0f, common::STOP_GUARD_BRAKE_MAX_A);
    ConfigField<float> standstillBreakaway(registry(), 134,
                                           {lean, "Standstill breakaway",
                                            "Stopped, the chair moves off only when the lean asks for at least this "
                                            "fraction of full speed, so body movement on a shot does not drive it. "
                                            "0 = off. Never saved.",
                                            "", false, /*persistent=*/false},
                                           common::STANDSTILL_BREAKAWAY_DEFAULT, 0.0f, 0.4f);

    ConfigField<float> wheelHoldBrakeGain(registry(), 124,
                                          {drive, "Wheel hold brake gain",
                                           "How hard a held wheel is braked per RPM it is away from what the rider asked "
                                           "for, up to the Wheel hold brake limit. Higher stops the inside wheel sooner in a "
                                           "turn. Never saved.",
                                           "A/RPM", false, /*persistent=*/false},
                                          common::STOP_GUARD_BRAKE_A_PER_RPM_DEFAULT, 0.1f, 3.0f);

    // Option D's body model, live (IDs 135-139, 2026-12-09, for the auto-tune
    // routine in docs/AUTO-TUNE-ROUTINE.md: the laptop steps these over Bluetooth
    // between reps, as it does 97/123/125). They feed intent::Params
    // (lean_intent.h) on every estimator tick (LeanDriveMode::intentCornerCommand),
    // so they act ONLY on a build with options::D_INTENT on; with D off nothing
    // reads them. The defaults ARE intent::Params' defaults (Mason's fit), taken
    // from the struct so the two can never differ: at their defaults a D build is
    // bit for bit what it was. The protocol refuses a value outside the limits.
    //
    // NEVER SAVED, and that is stronger than the other RAM-only settings: they are
    // also left out of the live tuning store (main.cpp tuningField), which is at
    // 116 of its 120 bytes and would refuse every save with five more floats. So
    // they are the defaults at every power-on and after a profile selection; the
    // tuner sets them again before each set. Not in a profile either (the dashboard
    // upload carries them and the firmware drops them, Protocol.h).
    //
    // Gains: 0 switches that part of the model off. Forward 1.5 is five times
    // Mason's 0.30 and the same cap as Launch lean compensation (123): the 12/08
    // fits for any rider so far were under 0.4. Sideways 2.0: the 12/08 big rider
    // fitted about 1.5 sideways (docs/AUTO-TUNE-ROUTINE.md, search step 5), and a
    // search that is to find him needs room above his number, or it pins at the
    // cap. Yaw 1.5: about four times Mason's 0.34, the same headroom. An
    // over-estimated body cannot latch the chair into a turn or a run
    // (intent::limitCorrection) and the prediction is capped at 1.2 in
    // (Params::maxThrowIn), which is why these may go further than 97/123/125.
    ConfigField<float> intentForwardGain(registry(), 135,
                                         {lean, "Intent forward gain",
                                          "Option D builds only. How far the rider's body is thrown fore-aft per m/s2 of "
                                          "the chair's acceleration, in the intent estimator's body model. 0 = off. "
                                          "Never saved.",
                                          "in per m/s2", false, /*persistent=*/false},
                                         intent::Params{}.forwardGainInPerMS2, 0.0f, 1.5f);
    ConfigField<float> intentSideGain(registry(), 136,
                                      {lean, "Intent side gain",
                                       "Option D builds only. How far the rider's body is thrown sideways per m/s2 of the "
                                       "chair's sideways acceleration, in the intent estimator's body model. 0 = off. "
                                       "Never saved.",
                                       "in per m/s2", false, /*persistent=*/false},
                                      intent::Params{}.lateralGainInPerMS2, 0.0f, 2.0f);
    ConfigField<float> intentYawGain(registry(), 137,
                                     {lean, "Intent yaw gain",
                                      "Option D builds only. How far a change in turn rate twists the rider's body "
                                      "sideways, in the intent estimator's body model. 0 = off. Never saved.",
                                      "in per rad/s", false, /*persistent=*/false},
                                     intent::Params{}.yawGainInPerRadS, 0.0f, 1.5f);
    // Frequency 0.3-3 Hz. The 12/08 fits put Mason at 0.6-1.0 Hz and the twin's
    // fitted body at 2.2 Hz (AUTO-TUNE-ROUTINE.md, probe_d.py); 0.3 is half the
    // slowest fit, for a rider who cannot brace (Parker), and 3 is above the twin.
    // The pendulum's integrator is stable for w*dt well under 2: 3 Hz at the 5 ms
    // control period is 0.09, at a 20 ms replay 0.38.
    ConfigField<float> intentBodyHz(registry(), 138,
                                    {lean, "Intent body frequency",
                                     "Option D builds only. How quickly the rider's body swings back after a jolt, in "
                                     "the intent estimator's body model. Lower is a slower, looser body. Never saved.",
                                     "Hz", false, /*persistent=*/false},
                                    intent::Params{}.bodyHz, 0.3f, 3.0f);
    // Damping 0.1-1.5: 0.3-0.7 is the fitted range; 0.1 rings for many swings, 1
    // is critically damped (no overshoot) and 1.5 an over-damped, sluggish body.
    // Under 0.1 the model would ring on long after any rider has stopped swinging.
    ConfigField<float> intentBodyDamping(registry(), 139,
                                         {lean, "Intent body damping",
                                          "Option D builds only. How quickly the rider's body stops swinging after a "
                                          "jolt, in the intent estimator's body model. 1 = no overshoot; lower rings "
                                          "longer. Never saved.",
                                          "", false, /*persistent=*/false},
                                         intent::Params{}.bodyDamping, 0.1f, 1.5f);

    PidProfile::PidProfile(Group &group, uint16_t firstId, float lowTauDefault)
        : lowTau(registry(), firstId,
                 {group, "Low-speed time constant", "Response time near zero wheel speed. A larger value makes the command respond more gradually.", "s"}, lowTauDefault, 0.005f, 0.5f),
          highTau(registry(), firstId + 1,
                  {group, "High-speed time constant", "Response time near the wheel speed limit. The smoother blends between the two time constants.", "s"}, DefaultPid.highSpeedTauS, 0.03f, 1.50f),
          ki(registry(), firstId + 2,
             {group, "Integral gain", "Weight of accumulated RPM error. Zero disables the integral term.", "1/s²"}, DefaultPid.ki, 0, 5),
          kd(registry(), firstId + 3,
             {group, "Derivative gain", "Damping applied to the rate of change of smoothed wheel RPM."}, DefaultPid.kd, 0, 3),
          filter(registry(), firstId + 4,
                 {group, "Derivative filter", "Time constant of the derivative low-pass filter.", "s"}, DefaultPid.derivativeFilterS, 0.0f, 3),
          maxJerk(registry(), firstId + 5,
                  {group, "Maximum jerk", "Maximum rate of change of wheel acceleration during ordinary smoothing.", "RPM/s²"}, DefaultPid.maxJerkRPMPerS2, 10, 3000),
          previewFields{lowTau.id, highTau.id, ki.id, kd.id, filter.id, maxJerk.id, controlPeriod.id, wheelCircumference.id},
          previewLimits{common::MAX_SPEED, common::MAX_ACCEL},
          preview{1, previewFields, 8, previewLimits, 2}
    {
        group.preview = &preview;
    }

    RPMSetpointPID::Tuning PidProfile::tuning() const
    {
        // Only tuning parameters are editable. Linear acceleration limits remain
        // derived from the firmware's fixed design cap for both speed regions.
        return {lowTau.get(), highTau.get(), ki.get(), kd.get(), filter.get(),
                common::MAX_ACCEL, common::MAX_ACCEL, maxJerk.get()};
    }

    PidProfile normalPid(normal, 70, common::LEAN_FORWARD_LOW_TAU_DEFAULT_S);
    PidProfile transitionPid(transition, 80, DefaultPid.lowSpeedTauS);

    static bool validDriveSettings() { return leftVesc.get() != rightVesc.get(); }

    static void repairDriveSettings()
    {
        // Each saved CAN ID may be individually valid but conflict with the other.
        // Repair this pair after load so unrelated migrated settings are preserved.
        if (!validDriveSettings())
        {
            leftVesc.reset();
            rightVesc.reset();
        }
    }

    // Persistence repairs migrated values on load. Protocol uses the same invariant
    // to reject conflicting live edits and rolls them back before acknowledging.
    Persistence persistence(registry(), eeprom, repairDriveSettings);
    Protocol protocol(registry(), persistence, validDriveSettings);

} // namespace settings
