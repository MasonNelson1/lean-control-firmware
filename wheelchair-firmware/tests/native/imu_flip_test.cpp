// Host test for the flip stop's pure logic (no hardware):
//   src/imu_tilt.h    gravity from the VESC AHRS, tilt from a captured level at any
//                     mounting rotation, noise, level capture rules, stale / suspect IMUs;
//   src/flip_detect.h threshold, dwell, rate trigger, agreement, one-IMU fallback,
//                     re-arm rules, and no trigger on a hard stop or a bump.
#include "flip_detect.h"
#include "imu_tilt.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

using imutilt::Vec3;

namespace
{
constexpr float Deg = 3.14159265f / 180.0f;

struct Mat
{
    float m[3][3];
    Vec3 operator*(const Vec3 &v) const
    {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    Mat operator*(const Mat &o) const
    {
        Mat r{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k)
                    r.m[i][j] += m[i][k] * o.m[k][j];
        return r;
    }
    Mat t() const
    {
        Mat r{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.m[i][j] = m[j][i];
        return r;
    }
};

// Rotation by angle (rad) about an axis (Rodrigues).
Mat rot(Vec3 axis, float angle)
{
    axis = imutilt::normalized(axis);
    const float c = std::cos(angle), s = std::sin(angle), C = 1 - c;
    const float x = axis.x, y = axis.y, z = axis.z;
    return {{{c + x * x * C, x * y * C - z * s, x * z * C + y * s},
             {y * x * C + z * s, c + y * y * C, y * z * C - x * s},
             {z * x * C - y * s, z * y * C + x * s, c + z * z * C}}};
}

// Deterministic pseudo-random numbers in [-1, 1].
uint32_t seed = 12345;
float rnd()
{
    seed = seed * 1664525u + 1013904223u;
    return ((seed >> 8) & 0xFFFF) / 32767.5f - 1.0f;
}

// What one VESC would report: its AHRS roll/pitch (ahrs.c 6.06 formulas applied to the
// gravity direction), its accelerometer (gravity plus any linear acceleration) and gyro,
// for a chair attitude A (chair -> world), a mount M (sensor -> chair), world angular
// velocity w (deg/s) and an extra accelerometer reading (g, sensor frame).
imutilt::Sample report(const Mat &A, const Mat &M, Vec3 wWorldDps = {}, Vec3 extraAcc = {}, float noiseDeg = 0.0f)
{
    const Mat R = A * M; // sensor -> world
    Vec3 g = R.t() * Vec3{0, 0, 1};
    if (noiseDeg > 0.0f)
        g = rot({rnd(), rnd(), rnd()}, noiseDeg * Deg * rnd()) * g;
    imutilt::Sample s;
    s.roll = -std::atan2(g.y, g.z);
    s.pitch = std::asin(std::fmax(-1.0f, std::fmin(1.0f, -g.x)));
    s.acc = {g.x + extraAcc.x, g.y + extraAcc.y, g.z + extraAcc.z};
    s.gyro = R.t() * wWorldDps;
    return s;
}

// Feed still samples every 100 ms until the side captures its level.
uint32_t settle(imutilt::Side &side, const Mat &A, const Mat &M, uint32_t t, float noiseDeg = 0.0f)
{
    for (int i = 0; i < 30 && !side.hasReference(); ++i, t += 100)
        side.onSample(report(A, M, {}, {}, noiseDeg), t, true);
    assert(side.hasReference());
    return t;
}

const Mat I = rot({0, 0, 1}, 0.0f);

flip::Inputs in2(uint32_t t, float tL, float tR, float rL = 0, float rR = 0, bool uL = true, bool uR = true)
{
    flip::Inputs in;
    in.nowMs = t;
    in.side[0] = {uL, tL, rL};
    in.side[1] = {uR, tR, rR};
    return in;
}

flip::Inputs fromSides(const imutilt::Side &L, const imutilt::Side &R, uint32_t now)
{
    flip::Inputs in;
    in.nowMs = now;
    in.side[0] = {L.usable(now), L.tiltDeg(), L.rateDps()};
    in.side[1] = {R.usable(now), R.tiltDeg(), R.rateDps()};
    return in;
}

// A tip-back about the chair's left-right axis at rateDps, VESCs mounted ML / MR,
// each IMU sampled every 100 ms (staggered 50 ms), detector every 5 ms. Returns the
// ms of the trip (0 = none) and whether the rate rule fired.
uint32_t tipBack(float rateDps, const Mat &ML, const Mat &MR, bool &byRate, float &angleAtTrip)
{
    imutilt::Side L, R;
    settle(L, I, ML, 0);
    settle(R, I, MR, 50);
    flip::Detector d;
    const Vec3 axis = {0, 1, 0};
    for (uint32_t t = 0; t < 3000; t += 5)
    {
        const float angle = std::fmin(90.0f, rateDps * t / 1000.0f);
        const Mat A = rot(axis, -angle * Deg);
        const Vec3 w = angle < 90.0f ? Vec3{0, -rateDps, 0} : Vec3{};
        const uint32_t now = 10000 + t;
        if (t % 100 == 0)
            L.onSample(report(A, ML, w), now, false);
        if (t % 100 == 50)
            R.onSample(report(A, MR, w), now, false);
        const flip::Output o = d.update(fromSides(L, R, now));
        if (o.trip)
        {
            byRate = o.rateTrigger;
            angleAtTrip = angle;
            return t;
        }
    }
    return 0;
}
} // namespace

// DBG IMU prints whole numbers: thousandths of a g, tenths of a degree per second,
// tenths of a degree. Raw axes, nothing rotated.
static void rawLineUnits()
{
    const float acc[3] = {0.012f, -0.0345f, 0.9984f}, gyro[3] = {0.52f, -12.34f, 143.26f};
    const imutilt::RawLine r = imutilt::rawLine(acc, gyro, 0.0209f, -1.5708f);
    assert(r.acc[0] == 12 && r.acc[1] == -35 && r.acc[2] == 998);
    assert(r.gyro[0] == 5 && r.gyro[1] == -123 && r.gyro[2] == 1433);
    assert(r.roll == 12 && r.pitch == -900); // 1.2 deg, -90.0 deg
    char line[96];
    const int n = snprintf(line, sizeof(line), "DBG IMU %lu %c %ld %ld %ld %ld %ld %ld %ld %ld\n", 1234567UL, 'L', r.acc[0],
                           r.acc[1], r.acc[2], r.gyro[0], r.gyro[1], r.gyro[2], r.roll, r.pitch);
    assert(std::string(line) == "DBG IMU 1234567 L 12 -35 998 5 -123 1433 12 -900\n" && n == 49);
    // The longest it gets: the sensor's full scale (16 g, 2000 deg/s) on every axis, a long uptime.
    const float accMax[3] = {-16.0f, -16.0f, -16.0f}, gyroMax[3] = {-2000.0f, -2000.0f, -2000.0f};
    const imutilt::RawLine m = imutilt::rawLine(accMax, gyroMax, -3.1416f, -1.5708f);
    const int longest = snprintf(line, sizeof(line), "DBG IMU %lu %c %ld %ld %ld %ld %ld %ld %ld %ld\n", 4294967295UL, 'R',
                                 m.acc[0], m.acc[1], m.acc[2], m.gyro[0], m.gyro[1], m.gyro[2], m.roll, m.pitch);
    assert(longest == 74);
}

// An IMU switched off in the VESC's app config answers with all zeros: state z, never
// usable, never a level reference, no tilt; back to normal with the first real reading.
static void imuSwitchedOff()
{
    imutilt::Side side;
    imutilt::Sample zero;
    for (uint32_t t = 1000; t < 4000; t += 100)
        assert(side.onSample(zero, t, true) == imutilt::Side::Capture::None);
    assert(side.off() && side.state(4000) == 'z' && !side.usable(4000) && !side.hasReference());
    assert(side.tiltDeg() == -1.0f && side.rateDps() == 0.0f && !side.suspect());
    imutilt::Sample flat;
    flat.acc = {0.0f, 0.0f, 1.0f};
    imutilt::Side::Capture got = imutilt::Side::Capture::None;
    for (uint32_t t = 4000; t < 6000 && got == imutilt::Side::Capture::None; t += 100)
        got = side.onSample(flat, t, true);
    assert(got == imutilt::Side::Capture::Boot && !side.off() && side.state(side.lastMs()) == 'o');
    // Off again mid-session: the level reference is kept, but it is not usable while off.
    side.onSample(zero, side.lastMs() + 100, true);
    assert(side.off() && side.hasReference() && !side.usable(side.lastMs()) && side.state(side.lastMs()) == 'z');
}

// The chair runs log-only (Charles 2026-12-02): the constant that would let a detected
// flip stop the motors is off. Turning it on is a deliberate change that has to edit
// this test too.
static void flipStopIsLogOnly()
{
    static_assert(!common::FLIP_STOP_ENABLED, "the flip detector must only log for now");
}

int main()
{
    rawLineUnits();
    imuSwitchedOff();
    flipStopIsLogOnly();

    // ---- gravityFromRollPitch inverts the VESC's own roll/pitch (ahrs.c:299-306)
    // for Madgwick's gravity (ahrs.c:235-238), at random attitudes.
    for (int n = 0; n < 2000; ++n)
    {
        float q0 = rnd(), q1 = rnd(), q2 = rnd(), q3 = rnd();
        const float k = 1.0f / std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= k, q1 *= k, q2 *= k, q3 *= k;
        const Vec3 g = {2 * (q1 * q3 - q0 * q2), 2 * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3};
        const float roll = -std::atan2(q0 * q1 + q2 * q3, 0.5f - (q1 * q1 + q2 * q2));
        const float pitch = std::asin(std::fmax(-1.0f, std::fmin(1.0f, -2.0f * (q1 * q3 - q0 * q2))));
        assert(imutilt::angleDeg(imutilt::gravityFromRollPitch(roll, pitch), g) < 0.05f);
    }
    assert(imutilt::angleDeg(imutilt::gravityFromRollPitch(0, 0), {0, 0, 1}) < 1e-4f);
    assert(std::fabs(imutilt::angleDeg({1, 0, 0}, {-1, 0, 0}) - 180.0f) < 1e-3f);
    assert(std::fabs(imutilt::angleDeg({1, 0, 0}, {1, 1e-4f, 0}) - 0.0057f) < 1e-3f); // precise near 0

    // ---- Tilt is the chair's tilt whatever the mounting: random mounts, random tilt
    // axes (any horizontal direction: forward, back, sideways), and heading changes.
    for (int n = 0; n < 300; ++n)
    {
        const Mat M = rot({rnd(), rnd(), rnd()}, 3.14159f * rnd());
        const Mat start = rot({0, 0, 1}, 3.14159f * rnd()); // any heading at capture
        imutilt::Side side;
        const uint32_t t = settle(side, start, M, 1000);
        const float theta = 90.0f * (rnd() + 1.0f);       // 0..180 deg
        const Vec3 axis = {rnd(), rnd(), 0.0f};           // horizontal
        const Mat yaw = rot({0, 0, 1}, 3.14159f * rnd()); // and a new heading
        side.onSample(report(yaw * rot(axis, theta * Deg) * start, M), t, false);
        assert(std::fabs(side.tiltDeg() - theta) < 0.1f);
        // Turning alone never tilts.
        side.onSample(report(yaw * start, M), t + 100, false);
        assert(side.tiltDeg() < 0.1f);
        // Spinning in place at 600 deg/s: no tilt rate.
        side.onSample(report(start, M, {0, 0, 600}), t + 200, false);
        assert(side.rateDps() < 0.5f);
        // Pitching at 120 deg/s about a horizontal axis: all of it is tilt rate.
        side.onSample(report(start, M, {120, 0, 0}), t + 300, false);
        assert(std::fabs(side.rateDps() - 120.0f) < 0.5f);
    }

    // ---- Noise: +-0.5 deg AHRS jitter; the 1 s average makes a clean reference and
    // tilt stays within ~1 deg.
    {
        const Mat M = rot({0.3f, -1.0f, 0.2f}, 1.9f);
        imutilt::Side side;
        uint32_t t = settle(side, I, M, 0, 0.5f);
        float worst = 0;
        for (int i = 0; i < 200; ++i, t += 100)
        {
            side.onSample(report(rot({1, 0, 0}, 30 * Deg), M, {}, {}, 0.5f), t, false);
            worst = std::fmax(worst, std::fabs(side.tiltDeg() - 30.0f));
        }
        assert(worst < 1.2f);
    }

    // ---- Level capture rules: chair still, IMU still, |accel| ~ 1 g, AHRS settled, for 1 s.
    {
        const Mat M = rot({1, 1, 0}, 0.7f);
        imutilt::Side side;
        assert(side.state(0) == 's' && side.tiltDeg() == -1.0f);
        uint32_t t = 100;
        for (int i = 0; i < 30; ++i, t += 100) // wheels turning: never
            side.onSample(report(I, M), t, false);
        assert(!side.hasReference() && side.state(t - 100) == 'n' && !side.usable(t - 100));
        for (int i = 0; i < 30; ++i, t += 100) // gyro above IMU_STILL_DPS
            side.onSample(report(I, M, {0, 9, 0}), t, true);
        assert(!side.hasReference());
        for (int i = 0; i < 30; ++i, t += 100) // 0.1 g of linear acceleration
            side.onSample(report(I, M, {}, {0.1f, 0, 0}), t, true);
        assert(!side.hasReference());
        // AHRS not settled yet (VESC just booted: AHRS reads flat, the accelerometer doesn't).
        for (int i = 0; i < 30; ++i, t += 100)
        {
            imutilt::Sample s = report(I, M);
            s.roll = s.pitch = 0.0f;
            side.onSample(s, t, true);
        }
        assert(!side.hasReference());
        // Still for 900 ms, then a jolt: the window restarts.
        for (int i = 0; i < 10; ++i, t += 100)
            assert(side.onSample(report(I, M), t, true) == imutilt::Side::Capture::None);
        side.onSample(report(I, M, {0, 0, 50}), t, true);
        t += 100;
        imutilt::Side::Capture got = imutilt::Side::Capture::None;
        const uint32_t first = t;
        for (; got == imutilt::Side::Capture::None; t += 100)
            got = side.onSample(report(I, M), t, true);
        assert(got == imutilt::Side::Capture::Boot && t - 100 - first >= common::IMU_LEVEL_MS);
        assert(side.usable(t - 100) && side.state(t - 100) == 'o' && side.tiltDeg() < 0.01f);
        // Already referenced: still time alone doesn't recapture.
        const Vec3 before = side.reference();
        for (int i = 0; i < 30; ++i, t += 100)
            side.onSample(report(rot({1, 0, 0}, 10 * Deg), M), t, true);
        assert(imutilt::angleDeg(side.reference(), before) < 1e-4f && std::fabs(side.tiltDeg() - 10) < 0.1f);
        // A request recaptures at the next still second and reports the old tilt.
        side.requestCapture();
        got = imutilt::Side::Capture::None;
        for (int i = 0; i < 30 && got == imutilt::Side::Capture::None; ++i, t += 100)
            got = side.onSample(report(rot({1, 0, 0}, 10 * Deg), M), t, true);
        assert(got == imutilt::Side::Capture::Request && std::fabs(side.tiltBeforeCapture() - 10) < 0.1f);
        assert(side.tiltDeg() < 0.01f && !side.captureRequested());
    }

    // ---- Stale and suspect IMUs drop out of detection.
    {
        imutilt::Side side;
        const uint32_t t = settle(side, I, I, 0);
        const uint32_t last = t - 100;
        assert(side.usable(last + common::IMU_STALE_MS) && !side.usable(last + common::IMU_STALE_MS + 1));
        assert(side.state(last + common::IMU_STALE_MS + 1) == 's');
        // At rest, AHRS 40 deg away from its accelerometer (the VESC rebooted): suspect.
        imutilt::Sample s = report(I, I);
        s.roll = 40 * Deg;
        side.onSample(s, t, false);
        assert(side.suspect() && side.state(t) == 'x' && !side.usable(t));
        // Hard braking: 0.3 g horizontal, AHRS steady: never suspect.
        side.onSample(report(I, I, {}, {0.3f, 0, 0}), t + 100, false);
        assert(!side.suspect() && side.usable(t + 100));
        // Tumbling (gyro high): AHRS and accelerometer may disagree; not suspect.
        s = report(rot({0, 1, 0}, 60 * Deg), I, {0, 200, 0});
        s.acc = {0.2f, 0, 0.3f};
        side.onSample(s, t + 200, false);
        assert(!side.suspect() && std::fabs(side.tiltDeg() - 60) < 0.1f);
    }

    // ---- Flip detector: threshold and dwell.
    {
        flip::Detector d;
        uint32_t t = 1000;
        for (; t < 3000; t += 5) // 44.9 deg forever: nothing
            assert(!d.update(in2(t, 44.9f, 44.9f)).trip);
        for (const uint32_t t0 = t; t < t0 + common::FLIP_DWELL_MS; t += 5)
            assert(!d.update(in2(t, 45.0f, 46.0f)).trip);
        const flip::Output o = d.update(in2(t, 45.0f, 46.0f, 3, 4));
        assert(o.trip && !o.rateTrigger && o.src == flip::Source::Both && o.tiltDeg == 45.0f && o.rateDps == 3.0f);
        assert(d.latched() && d.trips() == 1);
        assert(!d.update(in2(t + 5, 90, 90)).trip); // latched: one trip per episode
    }
    {
        flip::Detector d; // a dip below the threshold restarts the dwell
        uint32_t t = 0;
        for (; t < 150; t += 5)
            d.update(in2(t, 50, 50));
        d.update(in2(t, 40, 50));
        t += 5;
        for (const uint32_t t0 = t; t < t0 + common::FLIP_DWELL_MS; t += 5)
            assert(!d.update(in2(t, 50, 50)).trip);
        assert(d.update(in2(t, 50, 50)).trip);
    }

    // ---- Rate trigger: immediate with both agreeing and tilt past FLIP_RATE_TILT_DEG.
    {
        flip::Detector d;
        assert(!d.update(in2(0, 29.9f, 29.9f, 400, 400)).trip); // fast but not tilted far enough
        assert(!d.update(in2(5, 31, 31, 99, 150)).trip);        // one side under the rate
        const flip::Output o = d.update(in2(10, 31, 32, 120, 130));
        assert(o.trip && o.rateTrigger && o.src == flip::Source::Both);
    }

    // ---- Agreement: one IMU alone can't stop the chair while the other reads upright.
    {
        flip::Detector d;
        flip::Output o;
        for (uint32_t t = 0; t < 2000; t += 5)
        {
            o = d.update(in2(t, 90, 3, 300, 2));
            assert(!o.trip);
        }
        assert(o.disagree && !d.latched());
        assert(!d.update(in2(2000, 3, 3)).disagree);
    }

    // ---- One IMU stale (or unreferenced, or suspect): the other decides alone.
    {
        flip::Detector d;
        uint32_t t = 0;
        flip::Output o;
        for (; t <= common::FLIP_DWELL_MS; t += 5)
            o = d.update(in2(t, 60, 0, 0, 0, true, false));
        assert(o.trip && o.src == flip::Source::Left);
        flip::Detector r;
        o = r.update(in2(0, 0, 40, 0, 200, false, true));
        assert(o.trip && o.rateTrigger && o.src == flip::Source::Right);
        // Neither usable: nothing, ever.
        flip::Detector none;
        for (t = 0; t < 2000; t += 5)
            assert(!none.update(in2(t, 180, 180, 500, 500, false, false)).trip);
        assert(none.update(in2(t, 0, 0, 0, 0, false, false)).src == flip::Source::None);
    }

    // ---- Re-arm: only near level, judged by every usable IMU, and never blind.
    {
        flip::Detector d;
        assert(!d.tryClear(in2(0, 0, 0))); // nothing latched
        d.update(in2(0, 50, 50, 200, 200));
        assert(d.latched());
        assert(!d.tryClear(in2(10, 20, 20)));                   // still tilted
        assert(!d.tryClear(in2(20, 10, 16)));                   // one side still over 15
        assert(!d.tryClear(in2(30, 0, 0, 0, 0, false, false))); // no IMU: can't tell
        assert(d.latched());
        assert(d.tryClear(in2(40, 10, 0, 0, 0, true, false))); // the reporting one is level
        assert(!d.latched());
        // Re-armed: a new flip trips again.
        assert(d.update(in2(50, 50, 50, 200, 200)).trip && d.trips() == 2);
        d.clear();
        assert(!d.latched());
    }

    // ---- No trigger on a hard stop or a bump.
    {
        flip::Detector d;
        uint32_t t = 0;
        // Hard stop: the chair pitches forward a few degrees and the AHRS drifts toward
        // the braking accelerometer (at most ~11 deg/s for ~1.3 s). 18 deg, 40 deg/s, 2 s.
        for (; t < 2000; t += 5)
            assert(!d.update(in2(t, 18, 17, 40, 40)).trip);
        // Curb bump: a gyro spike of 400 deg/s for one sample at 12 deg.
        assert(!d.update(in2(t, 12, 12, 400, 400)).trip);
        // A jolt that reads 50 deg for 100 ms on both IMUs, then back.
        for (const uint32_t t0 = t; t < t0 + 100; t += 5)
            assert(!d.update(in2(t, 50, 50, 60, 60)).trip);
        for (const uint32_t t0 = t; t < t0 + 500; t += 5)
            assert(!d.update(in2(t, 5, 5)).trip);
        assert(!d.latched());
        // The same through the tilt math: braking at 0.38 g with the AHRS held level reads
        // no tilt at all (the accelerometer's 21 deg never reaches the tilt).
        imutilt::Side L, R;
        const Mat ML = rot({1, 2, 3}, 1.0f), MR = rot({-3, 1, 0}, 2.0f);
        settle(L, I, ML, 0);
        settle(R, I, MR, 0);
        for (uint32_t s = 0; s < 1500; s += 50)
        {
            L.onSample(report(I, ML, {}, ML.t() * Vec3{0.38f, 0, 0}), 5000 + s, false);
            R.onSample(report(I, MR, {}, MR.t() * Vec3{0.38f, 0, 0}), 5000 + s, false);
            assert(!d.update(fromSides(L, R, 5000 + s)).trip);
            assert(L.tiltDeg() < 0.1f && L.usable(5000 + s) && R.usable(5000 + s));
        }
    }

    // ---- End to end: two VESCs at different odd mounts, tip-backs.
    {
        const Mat ML = rot({0.2f, 1.0f, -0.4f}, 2.3f), MR = rot({-0.9f, 0.1f, 0.5f}, -1.1f);
        bool byRate = false;
        float angle = 0;
        // 60 deg/s is under FLIP_RATE_DPS: trips on tilt + dwell. 45 deg at 750 ms, both
        // IMUs past it by 800 ms, plus the 200 ms dwell.
        uint32_t at = tipBack(60.0f, ML, MR, byRate, angle);
        assert(at >= 900 && at <= 1050 && !byRate);
        printf("tip-back at 60 deg/s: stopped at %u ms, %.0f deg (tilt + dwell)\n", at, angle);
        // 150 deg/s: the rate rule, shortly after 30 deg (200 ms) on both IMUs.
        at = tipBack(150.0f, ML, MR, byRate, angle);
        assert(at > 0 && at <= 350 && byRate);
        printf("tip-back at 150 deg/s: stopped at %u ms, %.0f deg (rate rule)\n", at, angle);
    }

    printf("imu flip: AHRS gravity, mount-agnostic tilt, noise, capture, stale/suspect, detector, re-arm\n");
    return 0;
}
