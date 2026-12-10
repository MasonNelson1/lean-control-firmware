#pragma once

// Seat sensor layouts and the math that turns each one into a lean command.
//
// Pure functions, no hardware and no settings: LeanDriveMode feeds them ADC
// counts and configuration, and the host tests call them directly.
//
// Channel order everywhere is F, B, L, R: the ADC pins' historical names
// (common::PIN_F/B/L/R). On the plus layout the names are the directions. On
// the corner layout they are just channel names; CornerPositions says where
// each one sits.
//
// experiments/tools/replay_cop.py reads the Default* constants and
// CornerPositions from this file, so keep each one a plain literal on one line.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace lean
{
    // Byte values are stored in EEPROM and on the config wire. Never renumber.
    enum class SensorLayout : uint8_t
    {
        Plus = 0,   // one sensor front, back, left and right of centre (until 2026-11-22)
        Corner = 1, // one sensor at each corner of a rectangle (from 2026-11-22)
    };

    constexpr size_t Channels = 4;
    enum Channel : size_t { F = 0, B = 1, L = 2, R = 3 };
    using Counts = std::array<int, Channels>;
    using Gains = std::array<float, Channels>;

    // Plate coordinates in inches: origin at the old plus centre, x to the
    // rider's right, y forward.
    struct Point
    {
        float x, y;
    };

    // Speed and turn from -1 to 1. Positive speed is forward, positive turn is
    // to the rider's right (the left wheel speeds up).
    struct Command
    {
        float speed, turn;
    };

    // ---- Corner layout ------------------------------------------------------

    // Where each channel's sensor sits, measured on the chair 2026-11-22.
    // These are hardware geometry, not tuning, so they are compile-time: moving
    // a sensor means re-drilling the plate, and a reflash goes with that. They
    // also would not fit: the per-profile EEPROM budget (415 bytes) has room for
    // the corner tuning fields below but not eight more floats.
    //
    // Plate-on check (2026-11-22): 28.2 lb set at four known spots, gains 1.0,
    // located within 0.4" (typically 0.25"):
    //   true (0, −2.19) → (−0.15, −1.95)    true (−2.375, 0) → (−2.43, +0.19)
    //   true (0, +2.25) → (+0.40, +2.37)    true (+2.125, 0) → (+2.38, +0.31)
    // debugViewer/plate-view.js keeps a copy for drawing; a dashboard test
    // checks the two match.
    //
    // Channel → corner re-mapped 2026-12-01: the team had rewired the sensors,
    // and a press test (one corner at a time, front-left, front-right,
    // back-left, back-right) lit F, R, B, L in that order, with the spill-over
    // on each press landing on an adjacent corner. The corner coordinates are
    // unchanged; only which channel sits at each one moved. (Until then:
    // F back-left, B back-right, L front-left, R front-right.)
    constexpr std::array<Point, Channels> CornerPositions = {{
        {-5.75f, 3.0f},     // F channel: front-left corner
        {-5.75f, -4.1875f}, // B channel: back-left corner
        {5.3125f, -4.25f},  // L channel: back-right corner
        {5.375f, 2.9375f},  // R channel: front-right corner
    }};

    // Empty-plate readings on the chair 2026-11-22 (seat and plate on, nobody
    // sitting). The amplifiers alone read ≈372; the rest is the plate's preload
    // on each sensor. Measured per corner (front-left 427, back-left 391,
    // back-right 406, front-right 400) and assigned to channels by the
    // 2026-12-01 map above. Fallbacks only: the firmware re-zeroes on the empty
    // seat by itself.
    constexpr int DefaultEmptyPlateF = 427;
    constexpr int DefaultEmptyPlateB = 391;
    constexpr int DefaultEmptyPlateL = 406;
    constexpr int DefaultEmptyPlateR = 400;

    // Full lean in each direction, inches of centre-of-pressure travel from the
    // rider's neutral zone (see NeutralZone). Mason's E9 holds (2026-11-22),
    // from active neutral: forward +2.06, back −1.89, left −1.73, right +1.61.
    // With a relaxed posture captured, forward is measured from it instead
    // (E9: +1.32 from passive). Starting points, not tuned values; a dynamic
    // calibration (hold the button, lean all four ways) replaces them for the
    // current rider.
    constexpr float DefaultReachForward = 2.0f;
    constexpr float DefaultReachBack = 1.9f;
    constexpr float DefaultReachLeft = 1.7f;
    constexpr float DefaultReachRight = 1.6f;

    // Centre-of-pressure travel from neutral that is ignored, per axis, in
    // inches. In E9's active-neutral hold the CoP stayed within 0.15" of neutral
    // 95% of the time (worst sample 0.25"), so 0.25" keeps a still rider at zero
    // (replay_cop.py prints this). Output ramps from zero at the deadzone edge,
    // so there is no step.
    constexpr float DefaultDeadzone = 0.25f;

    // Margin around the active-to-relaxed span on the forward/back axis, used
    // instead of the deadzone once a relaxed posture is captured. In E9 a still
    // rider's CoP stayed within 0.13–0.15" of either posture 95% of the time.
    constexpr float DefaultPassiveMargin = 0.15f;

    // A second calibrate press within this long of the neutral press records the
    // relaxed (passive) posture instead of re-taking neutral.
    constexpr uint32_t PassiveWindowMs = 10000;
    // A "relaxed" posture further than this from neutral, either way, is a lean,
    // not a slump, and is rejected. E9 passive sat 0.74" forward of active; E7
    // (Charles, feet on footrest) ≈0.6".
    constexpr float MaxPassiveOffset = 1.5f;

    // Reach bounds. The minimum stays above the deadzone and margin maximum, so
    // every accepted setting leaves a usable range in each direction.
    constexpr float MaxDeadzone = 0.5f;
    // 1.2": a lazy hold calibration must not turn a slump into full speed (E9's
    // passive slump was 0.74" forward of active). E9's real leans were 1.3–2.1".
    constexpr float MinReach = 1.2f;
    constexpr float MaxReach = 6.0f;
    // Hold calibration: full output at this fraction of the rider's peak lean, so full
    // speed/turn doesn't need a maximal lean (court test 2026-11-22).
    constexpr float ReachUseFraction = 0.85f;

    // Neutral calibration on the corner layout is rejected unless every channel
    // carries at least this load: a dead or unplugged sensor reads ≈372, below
    // its empty-plate baseline, so it shows up as ~0. In E9's active neutral the
    // lightest corner carried 230 counts (13% of 1,725). On the court (2026-11-22)
    // Mason sitting back put only 72-77 of ~2,050 counts on front-left, and the old
    // 50-count-and-5% rule rejected every press. A dead channel reads <= 0 here, so
    // an absolute floor of 30 counts is enough; the share rule is gone.
    constexpr float MinNeutralChannelLoad = 30.0f;  // (no longer used at calibration; kept for reference)
    // Court 2026-11-22 18:04: a rider sitting back-right put only 11-28 counts on
    // front-left and the 30-count rule rejected every press. What actually marks a
    // dead or unplugged channel is its raw reading sitting at the amplifier zero
    // (~372), below every corner's empty-plate baseline (391-427). Reject below this.
    constexpr int DeadChannelRawMax = 382;

    // Largest believable centre-of-pressure move between two control ticks
    // (2–15 ms apart), in inches. Healthy E9 riding peaked at 0.54" per 50 ms
    // (11.7 in/s); getting out of the seat at 1.17" per 50 ms (24 in/s), i.e.
    // ≤0.36" per tick even at a 15 ms period. A channel that drops out moves the
    // CoP at once: in E9's sweep (11/22 channel map: F back-left, B back-right, R front-right, L front-left) F by ≥1.96", B by ≥1.07", R by ≥0.53" (1.06" in
    // 95% of postures) and L by ≥0.22" (1.13" median). A lightly loaded channel
    // dying is hard to see and, for that moment, does little harm.
    // Raised 0.75 -> 2.5 on 2026-11-22 after it misfired during normal riding on the
    // court (16:50:02, all four sensors healthy). Real riding in LEAN reached 1.75"
    // per 20 Hz sample (p99.9 1.02"). At 2.5" it only catches gross glitches, not a
    // single dead channel (those step the CoP 0.22-1.96"); that needs a better detector.
    constexpr float MaxCopStep = 2.5f;
    // Corner layout: reverse turning flips as soon as the chair is clearly reversing.
    // Was -0.3 (plus tuning); on the court slow reversing stayed above it. Charles, 2026-11-22.
    constexpr float CornerReverseFlipAt = -0.1f;      // kept for the shapeCommand tests
    // OFF for now (Charles, court 2026-11-22 ~18:12): reversing is rare and the flip
    // kept surprising the rider mid-manoeuvre. Leaning left always turns the chair
    // the same way, forward or backward. Set true to bring the latched flip back.
    constexpr bool CornerReverseFlipEnabled = false;

    // Reverse steering, second try (Charles/Mason, 2026-12-02). Without a flip,
    // leaning back-left backs the chair to the right, which nobody expects. The
    // latched flip above went by the rider's LEAN, and a lean is exactly what a
    // lurch changes: backing left, the chair jerked, the body was thrown, the lean
    // crossed the threshold, the turn reversed, and that threw the body again (the
    // "death spiral"). So this one goes by how the chair is actually ROLLING (the
    // mean of the two measured wheel speeds), which a body lurch cannot change in an
    // instant, and it has no step: the turn is multiplied by a factor that goes
    // smoothly from +1 to -1 as the chair backs up faster.
    //  - +1 (turn as when going forward) at standstill and down to 0.10 m/s
    //    backward (about 3 wheel RPM): spinning on the spot and tiny roll-backs
    //    steer exactly as they do now.
    //  - -1 (flipped) from 0.40 m/s backward (about 12.5 wheel RPM), a clear,
    //    deliberate reverse.
    //  - Between them a straight line through 0 at 0.25 m/s: for a moment while
    //    speeding up backward there is little steering, in exchange for never
    //    having the turn jump from one side to the other.
    // Both speeds are first guesses, not yet ridden.
    constexpr float ReverseSteerStartMS = 0.10f;
    constexpr float ReverseSteerFullMS = 0.40f;
    // What the turn is multiplied by for a rolling speed (m/s, forward positive).
    // Exactly 1 when the setting is off or the speed isn't a number.
    inline float reverseSteerFor(float speedMS, bool enabled)
    {
        if (!enabled || !(speedMS < -ReverseSteerStartMS))
            return 1.0f;
        if (speedMS <= -ReverseSteerFullMS)
            return -1.0f;
        return 1.0f - 2.0f * (-speedMS - ReverseSteerStartMS) / (ReverseSteerFullMS - ReverseSteerStartMS);
    }
    // Side lean suppresses the forward reading at low speed (drive_constants.h
    // SIDE_FWD_COUPLING_IN_PER_IN, 2026-12-09). Inches to take off the CoP's y.
    // forwardBeyondIn: y past the neutral zone's forward edge (<= 0: nothing,
    // a back lean is never touched). sideIn: x from the zone's x0; only the part
    // past sideDeadzoneIn (SIDE_FWD_SIDE_START_IN) counts, so a straight
    // forward lean that wanders a little sideways is untouched. Full at or below crawlRpm of rolling, none
    // at 2 x crawlRpm and above; crawlRpm <= 0, coupling <= 0 or a NaN speed: 0.
    // Never more than forwardBeyondIn.
    inline float sideForwardSuppression(float forwardBeyondIn, float sideIn, float sideDeadzoneIn, float coupling,
                                        float rollingRpm, float crawlRpm)
    {
        if (!(forwardBeyondIn > 0.0f) || !(coupling > 0.0f) || !(crawlRpm > 0.0f) || !(rollingRpm == rollingRpm))
            return 0.0f;
        const float w = std::fmin(1.0f, std::fmax(0.0f, 2.0f - std::fabs(rollingRpm) / crawlRpm));
        const float side = std::fmax(0.0f, std::fabs(sideIn) - sideDeadzoneIn);
        return std::fmin(forwardBeyondIn, coupling * side * w);
    }
    // Per-manoeuvre latch on top of sideForwardSuppression (drive_constants.h
    // SIDE_FWD_HOLD_DECAY_IN_PER_S, SIDE_FWD_RELEASE_*, 2026-12-09 ride 5).
    // heldIn > 0 = latched: the inches of side lean past the start being held.
    // It latches when a side lean past the start begins at or below crawlRpm of
    // rolling, then ignores the chair's speed (no feedback through the fade),
    // follows the side lean up at once and down no faster than decayInPerS, so
    // a CoP that swings through the middle does not let the whole forward
    // reading through for a tick. When the side lean is back under the start
    // (the end of the 180) only a small residual is kept: min(cap, the cut
    // then), ramping to 0 over releaseS. It soaks up a forward reading up to
    // the residual (180 then hold still: the chair stays put), gives it back
    // twice as fast above it, and lets one of twice the residual or more
    // through untouched at once (180 into a sprint). A side lean past the start
    // re-latches only at or below crawl. Unlatched (a side lean that began
    // rolling faster than crawl): exactly sideForwardSuppression.
    struct SideForwardLatch
    {
        float heldIn = 0.0f;        // side lean past the start, latched
        float residualIn = 0.0f;    // release residual (inches of y), ramping out
        float releaseInPerS = 0.0f; // its ramp rate
    };
    // Cut for a forward reading under a residual r: all of it up to r, then
    // 2r - y, then nothing from 2r. Continuous, and y - cut never goes down.
    inline float sideForwardResidualCut(float forwardBeyondIn, float residualIn)
    {
        if (!(forwardBeyondIn > 0.0f) || !(residualIn > 0.0f))
            return 0.0f;
        if (forwardBeyondIn <= residualIn)
            return forwardBeyondIn;
        return std::fmax(0.0f, 2.0f * residualIn - forwardBeyondIn);
    }
    inline float sideForwardSuppressionLatched(SideForwardLatch &latch, float forwardBeyondIn, float sideIn,
                                               float sideDeadzoneIn, float coupling, float rollingRpm, float crawlRpm,
                                               float dtS, float decayInPerS, float releaseCapIn, float releaseS)
    {
        if (!(coupling > 0.0f) || !(crawlRpm > 0.0f) || !(rollingRpm == rollingRpm) || !(sideIn == sideIn))
        {
            latch = {};
            return 0.0f;
        }
        const float side = std::fmax(0.0f, std::fabs(sideIn) - sideDeadzoneIn);
        const float dt = std::fmax(0.0f, dtS);
        if (latch.heldIn > 0.0f && side > 0.0f)
            latch.heldIn = std::fmax(side, latch.heldIn - std::fmax(0.0f, decayInPerS) * dt);
        else if (side > 0.0f && std::fabs(rollingRpm) <= crawlRpm)
        {
            latch = {};
            latch.heldIn = side;
        }
        else if (latch.heldIn > 0.0f)
        {
            // Side lean back under the start: keep only the capped residual.
            latch.residualIn = std::fmin(std::fmax(0.0f, releaseCapIn), coupling * latch.heldIn);
            latch.releaseInPerS = releaseS > 0.0f ? latch.residualIn / releaseS : 0.0f;
            latch.heldIn = 0.0f;
            if (!(releaseS > 0.0f))
                latch.residualIn = 0.0f;
        }
        else if (latch.residualIn > 0.0f)
        {
            latch.residualIn = std::fmax(0.0f, latch.residualIn - latch.releaseInPerS * dt);
            if (latch.residualIn == 0.0f)
                latch.releaseInPerS = 0.0f;
        }
        if (latch.heldIn > 0.0f)
            return forwardBeyondIn > 0.0f ? std::fmin(forwardBeyondIn, coupling * latch.heldIn) : 0.0f;
        return std::fmax(sideForwardResidualCut(forwardBeyondIn, latch.residualIn),
                         sideForwardSuppression(forwardBeyondIn, sideIn, sideDeadzoneIn, coupling, rollingRpm, crawlRpm));
    }
    constexpr float CornerReverseEngage = -0.15f;     // flip reverse turning below this speed
    constexpr float CornerReverseRelease = -0.02f;    // un-flip only above this speed...
    constexpr float CornerReverseReleaseTurn = 0.15f; // ...and with |turn| below this
    // Corner layout turn authority (fraction of the speed cap given to the wheel
    // difference), replacing the plus-era turn mix that grew with speed.
    constexpr float TurnAuthorityStopped = 0.45f;  // spins in place and slow S-turns
    constexpr float TurnAuthorityFast = 0.25f;     // at and above the fade speed
    constexpr float TurnAuthorityFadeSpeed = 0.5f; // |speed| where it reaches TurnAuthorityFast
    // Since 2026-12-02 the fade goes by how fast the chair is actually ROLLING
    // (mean measured wheel speed / MAX_SPEED), not by how far the rider leans
    // forward. Logged 19:58-20:03 on speed position 1: the rider leans well past
    // the knob's cap, so the lean said "fast" while the chair did 1.2 m/s, and the
    // same side lean gave 29 RPM of wheel difference per unit of turn while
    // rolling against 43 from standstill. The riders felt it as "turning from
    // still and turning while moving are different".
    // And the fade now starts only above TurnAuthorityFlatSpeed: 0.2 of MAX_SPEED
    // is about 1.0 m/s, the speeds used in a crowd under the hoop, where turning
    // should be the same whether the chair is still or rolling. From there it
    // fades in a straight line to TurnAuthorityFast at TurnAuthorityFadeSpeed
    // (about 2.5 m/s), so it is as tame as before at a sprint. A first guess.
    constexpr float TurnAuthorityFlatSpeed = 0.2f;
    // How far along the fade (0..1) for a rolling speed as a fraction of MAX_SPEED.
    inline float turnAuthorityFade(float rollingFraction)
    {
        const float f = (std::fabs(rollingFraction) - TurnAuthorityFlatSpeed) / (TurnAuthorityFadeSpeed - TurnAuthorityFlatSpeed);
        return f > 0.0f ? (f < 1.0f ? f : 1.0f) : 0.0f; // a nan gives 0: full authority
    }
    inline float turnAuthority(float fade)
    {
        return TurnAuthorityStopped + fade * (TurnAuthorityFast - TurnAuthorityStopped);
    }

    // Turning is scaled to this fraction of MAX_SPEED whatever the speed knob says
    // (the court tuning was done on knob 3 = 75%).
    constexpr float TurnReferenceKnobFraction = 0.75f;

    // Below this many counts of total load the centre of pressure is noise. A
    // seated rider loads the plate by ≈1,300–2,600 counts, and the seat gate
    // disarms long before the total gets this low; this only guards the division.
    constexpr float MinCopTotal = 50.0f;

    // Automatic empty-seat zero: while disarmed with nobody seated, a window of
    // this long with every channel steady adopts the window's mean as the
    // empty-plate baseline (RAM only). E9/E10 empty plate: σ ≈ 1–2 counts, and a
    // 3 s window typically spans 5–12 counts per channel.
    constexpr uint32_t EmptyZeroWindowMs = 3000;
    constexpr int EmptySteadyCounts = 12; // max − min per channel within the window
    // Refuse a zero this far from the configured baseline on any channel: that is
    // something resting on the seat (or the plate off), not drift. Re-seating the
    // plate moved readings ≤10 counts (391/406/427/400 → 383/396/420/404).
    constexpr int EmptyMaxShift = 30;

    // The seat must be empty this long before a hold-calibrated reach is dropped
    // as belonging to the previous rider.
    constexpr uint32_t ForgetReachEmptyMs = 3000;

    // Corner each channel sits at, for messages and the dashboard.
    constexpr const char *CornerNames[Channels] = {"front-left", "back-left", "back-right", "front-right"};
    constexpr const char ChannelLetters[Channels + 1] = "FBLR";

    struct Reach
    {
        float forward, back, left, right; // all positive distances in inches
        bool operator==(const Reach &o) const
        {
            return forward == o.forward && back == o.back && left == o.left && right == o.right;
        }
    };

    // Where the rider counts as "not leaning", in plate inches. Speed is zero
    // while the CoP's y sits in [yBack − yDeadzone, yForward + yDeadzone]; turn
    // is zero while |x − x0| ≤ xDeadzone. Forward reach is measured from
    // yForward, back reach from yBack.
    struct NeutralZone
    {
        float x0, yBack, yForward;
        float xDeadzone, yDeadzone;
    };

    // Active neutral alone: yBack = yForward = active.y and both deadzones are
    // `deadzone` (the original corner behaviour). With a relaxed posture, the
    // forward/back span runs from one posture to the other and the y deadzone
    // becomes `passiveMargin`; turning keeps the active x and `deadzone`.
    NeutralZone neutralZone(Point active, const Point *passive, float deadzone, float passiveMargin);

    struct CentreOfPressure
    {
        Point at{0, 0};
        float total = 0; // Σ force in gain-scaled counts above the empty plate
        bool valid = false;
    };

    // Force on each channel in gain-scaled counts: (raw − emptyPlate) × gain,
    // floored at zero. A corner reading below its empty-plate baseline carries no
    // load; letting it go negative would let baseline drift push the centre of
    // pressure outside the plate.
    std::array<float, Channels> cornerForces(const Counts &raw, const Counts &emptyPlate, const Gains &gains);

    // x = Σ(fᵢ·xᵢ)/Σfᵢ, y = Σ(fᵢ·yᵢ)/Σfᵢ. Invalid when the total is below MinCopTotal.
    CentreOfPressure centreOfPressure(const std::array<float, Channels> &forces,
                                      const std::array<Point, Channels> &positions = CornerPositions);

    // One axis: zero inside the deadzone, then a straight ramp to ±1 at full
    // reach, clamped beyond it. positiveReach applies to offsets above zero.
    float axisLean(float offset, float positiveReach, float negativeReach, float deadzone);

    // Speed from the CoP's forward/back distance outside the neutral zone, turn
    // from its right/left distance from x0.
    Command cornerCommand(Point cop, const NeutralZone &zone, const Reach &reach);

    // The edges of the dead box and the full-lean box, for telemetry and drawing:
    // {left x, right x, back y, front y}.
    struct Box
    {
        float left, right, back, front;
    };
    Box deadBox(const NeutralZone &zone);
    Box fullLeanBox(const NeutralZone &zone, const Reach &reach);

    // Feeds on 20 Hz samples while the chair is disarmed and nobody is seated,
    // and adopts a fresh empty-plate baseline after EmptyZeroWindowMs of steady
    // readings. The adopted baseline only applies while the configured baseline
    // it was measured against is unchanged, so a dashboard edit wins.
    class EmptyPlateTracker
    {
    public:
        // Returns true when this sample completed a window and a baseline was adopted.
        bool update(const Counts &raw, uint32_t now, bool eligible, const Counts &configured);
        // The baseline to use: the adopted one, or `configured` if none applies.
        Counts baseline(const Counts &configured) const;
        bool adopted(const Counts &configured) const { return hasAdopted && adoptedAgainst == configured; }

    private:
        void start(const Counts &raw, uint32_t now);
        bool collecting = false;
        uint32_t startedAt = 0;
        int samples = 0;
        Counts low{}, high{};
        std::array<long, Channels> sum{};
        bool hasAdopted = false;
        Counts adoptedBaseline{}, adoptedAgainst{};
    };

    // ---- Plus layout (the original math, unchanged) ---------------------------

    // F−B and R−L after floor subtraction and per-sensor gains, each divided by
    // the rider weight estimate and clamped to ±1.
    Command plusCommand(int frontMinusBack, int rightMinusLeft, int userWeightEstimate);

    // ---- Shared by every layout -----------------------------------------------

    inline float responseExponent(float input, float output)
    {
        return std::log(output) / std::log(input);
    }

    Command applyResponseCurves(Command command, float speedExponent, float turnExponent);

    // Deadband, response curves and the reverse-turn flip, in that order.
    // deadband is in normalised units; pass 0 to skip it.
    Command shapeCommand(Command command, float deadband, float speedExponent, float turnExponent, float reverseFlipAt = -0.3f);

    const char *layoutName(SensorLayout layout);

} // namespace lean
