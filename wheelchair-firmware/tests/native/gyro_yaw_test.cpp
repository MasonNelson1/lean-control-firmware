// Turn rate from a VESC's IMU for the wheel-slip log (src/gyro_yaw.h): the
// vertical and the gyro offset learned at standstill, the projection, its sign,
// and the DBG SLIP line. Pure logic; does not command hardware.
#include "gyro_yaw.h"
#include "brake_lean_comp.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

namespace
{
using gyroyaw::Estimator;

bool near(float a, float b, float tolerance) { return std::fabs(a - b) <= tolerance; }

// How a VESC sits in the chair: the columns are the chair's forward, left and up
// directions written in the IMU's own axes. Chair axes are right-handed (x
// forward, y left, z up), so turning left is a positive rate about z.
struct Mounting
{
    float m[3][3];

    void toImu(const float chair[3], float imu[3]) const
    {
        for (int r = 0; r < 3; ++r)
            imu[r] = m[r][0] * chair[0] + m[r][1] * chair[1] + m[r][2] * chair[2];
    }
};

const Mounting Flat{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
// Board upside down (turned over about the chair's forward axis).
const Mounting UpsideDown{{{1, 0, 0}, {0, -1, 0}, {0, 0, -1}}};
// Standing on its edge, connector up: the IMU's x points up.
const Mounting OnEdge{{{0, 0, 1}, {1, 0, 0}, {0, 1, 0}}};
// Anything: 30 degrees about z, then 40 about x. Still a proper rotation.
Mounting tilted()
{
    const float a = 30.0f * gyroyaw::DegToRad, b = 40.0f * gyroyaw::DegToRad;
    const float ca = std::cos(a), sa = std::sin(a), cb = std::cos(b), sb = std::sin(b);
    return {{{ca, -sa, 0}, {cb * sa, cb * ca, -sb}, {sb * sa, sb * ca, cb}}};
}
// One axis flipped for accel and gyro alike (a left-handed set of axes), as a
// VESC's board-specific code might do.
const Mounting Mirrored{{{1, 0, 0}, {0, 1, 0}, {0, 0, -1}}};

// One IMU on a chair: samples at a steady rate, a gyro offset, a mounting.
struct Imu
{
    Estimator est;
    Mounting mounting;
    float offset[3] = {0, 0, 0}; // deg/s, in the IMU's axes
    uint32_t now = 10000;
    uint32_t periodMs = 20; // 50 Hz, the LEAN poll rate

    explicit Imu(const Mounting &m) : mounting(m) {}

    // One sample. rate = the chair's roll, pitch and yaw rate in deg/s (chair
    // axes); specific = what the accelerometer feels in g (chair axes; at rest
    // 1 g up).
    void sample(float roll, float pitch, float yaw, bool wheelsStill, float ax = 0, float ay = 0, float az = 1)
    {
        now += periodMs;
        const float rate[3] = {roll, pitch, yaw}, specific[3] = {ax, ay, az};
        float gyro[3], acc[3];
        mounting.toImu(rate, gyro);
        mounting.toImu(specific, acc);
        for (int i = 0; i < 3; ++i)
            gyro[i] += offset[i];
        est.take(acc, gyro, now, wheelsStill);
    }

    void rest(uint32_t ms)
    {
        for (uint32_t t = 0; t < ms; t += periodMs)
            sample(0, 0, 0, true);
    }
};
} // namespace

int main()
{
    // ---- The wheel-speed turn rate and its sign.
    {
        using gyroyaw::yawFromWheels;
        // Right wheel faster: turning left, positive. 0.6 m/s difference over a 0.60 m track = 1 rad/s.
        assert(near(yawFromWheels(1.0f, 1.6f, brakecomp::TrackWidthEstimateM), 1.0f, 1e-6f));
        assert(yawFromWheels(1.6f, 1.0f, 0.60f) < 0.0f);
        assert(yawFromWheels(2.0f, 2.0f, 0.60f) == 0.0f);
        // Spinning on the spot to the left: left wheel backwards, right forwards.
        assert(near(yawFromWheels(-0.3f, 0.3f, 0.60f), 1.0f, 1e-6f));
        // The same way round as DBG BLC's lateral acceleration: rolling forward and
        // turning left, both are positive.
        assert(brakecomp::lateralAccelFor(1.0f, 1.6f, 0.60f) > 0.0f);
        // In reverse the chair still yaws the same way for the same wheel difference.
        assert(yawFromWheels(-1.6f, -1.0f, 0.60f) > 0.0f);
    }

    // ---- "Standing still" from the wheels.
    {
        using gyroyaw::wheelsStill;
        assert(wheelsStill(0.0f, 0.0f, true));
        assert(wheelsStill(1.9f, -1.9f, true));
        assert(!wheelsStill(2.0f, 0.0f, true) && !wheelsStill(0.0f, -2.0f, true));
        assert(!wheelsStill(0.0f, 0.0f, false)); // a silent VESC proves nothing
        assert(!wheelsStill(NAN, 0.0f, true));
    }

    // ---- Nothing before it has stood still: no sample, then samples but no vertical.
    {
        Imu imu(Flat);
        assert(std::isnan(imu.est.yaw(imu.now)) && imu.est.ageMs(imu.now) == -1 && !imu.est.ready());
        // Rolling from the first sample on (the Teensy restarted mid-ride).
        for (int i = 0; i < 200; ++i)
            imu.sample(0, 0, 60, false);
        assert(!imu.est.ready() && std::isnan(imu.est.yaw(imu.now)));
        assert(imu.est.ageMs(imu.now) == 0 && imu.est.ageMs(imu.now + 7) == 7);
    }

    // ---- Standstill: the first SettleMs do not count, then ReadyMs of it make it ready.
    {
        Imu imu(Flat);
        imu.rest(gyroyaw::SettleMs + gyroyaw::ReadyMs - 20);
        assert(!imu.est.ready());
        imu.rest(40);
        assert(imu.est.ready());
        assert(near(imu.est.up(0), 0, 1e-6f) && near(imu.est.up(1), 0, 1e-6f) && near(imu.est.up(2), 1, 1e-6f));
        assert(imu.est.yaw(imu.now) == 0.0f);

        // A short stop does not count: 400 ms still, then off again, three times.
        Imu brief(Flat);
        for (int n = 0; n < 3; ++n)
        {
            brief.rest(400);
            brief.sample(0, 0, 20, false);
        }
        assert(!brief.est.ready());
    }

    // ---- However the VESC is mounted, a left turn reads positive and the same size.
    {
        const Mounting mountings[] = {Flat, UpsideDown, OnEdge, tilted()};
        for (const Mounting &m : mountings)
        {
            Imu imu(m);
            imu.rest(2000);
            assert(imu.est.ready());
            imu.sample(0, 0, 90, false); // 90 deg/s to the left
            assert(near(imu.est.yaw(imu.now), 90.0f * gyroyaw::DegToRad, 1e-4f));
            imu.sample(0, 0, -45, false); // to the right
            assert(near(imu.est.yaw(imu.now), -45.0f * gyroyaw::DegToRad, 1e-4f));
            // Pitching (braking dive) and rolling are not turning.
            imu.sample(40, -70, 0, false);
            assert(near(imu.est.yaw(imu.now), 0.0f, 1e-4f));
            imu.sample(40, -70, 30, false);
            assert(near(imu.est.yaw(imu.now), 30.0f * gyroyaw::DegToRad, 1e-4f));
        }
        // A mirrored set of axes changes nothing either, as long as accel and gyro share it.
        Imu mirrored(Mirrored);
        mirrored.rest(2000);
        mirrored.sample(0, 0, 90, false);
        assert(near(mirrored.est.yaw(mirrored.now), 90.0f * gyroyaw::DegToRad, 1e-4f));
        // But a VESC that reports gravity's pull (-1 g on the axis pointing up)
        // with an ordinary gyro reads the other way round: why each VESC's sign
        // has to be checked on the chair.
        Estimator flipped;
        const float down[3] = {0, 0, -1}, none[3] = {0, 0, 0}, left[3] = {0, 0, 90};
        for (uint32_t t = 1000; t < 3000; t += 20)
            flipped.take(down, none, t, true);
        assert(flipped.ready());
        flipped.take(down, left, 3000, false);
        assert(near(flipped.yaw(3000), -90.0f * gyroyaw::DegToRad, 1e-4f));
    }

    // ---- The gyro's offset is measured at standstill and taken off.
    {
        Imu imu(tilted());
        imu.offset[0] = 1.5f;
        imu.offset[1] = -2.0f;
        imu.offset[2] = 0.7f;
        imu.rest(3000);
        assert(near(imu.est.offset(0), 1.5f, 1e-3f) && near(imu.est.offset(1), -2.0f, 1e-3f) &&
               near(imu.est.offset(2), 0.7f, 1e-3f));
        assert(near(imu.est.yaw(imu.now), 0.0f, 1e-4f));
        imu.sample(0, 0, 120, false);
        assert(near(imu.est.yaw(imu.now), 120.0f * gyroyaw::DegToRad, 1e-4f));
    }

    // ---- Nothing is learned while rolling: a long hard turn leaves the vertical
    // and the offset where the last standstill put them.
    {
        Imu imu(tilted());
        imu.rest(2000);
        const float up[3] = {imu.est.up(0), imu.est.up(1), imu.est.up(2)};
        // 3 m/s round a 2 m circle: 86 deg/s, 0.46 g sideways on the accelerometer.
        for (int i = 0; i < 500; ++i)
            imu.sample(0, 0, 86, false, 0, 0.46f, 1);
        for (int i = 0; i < 3; ++i)
            assert(imu.est.up(i) == up[i] && imu.est.offset(i) == 0.0f);
        assert(near(imu.est.yaw(imu.now), 86.0f * gyroyaw::DegToRad, 1e-4f));
    }

    // ---- Wheels still but the chair is not: being turned by hand (gyro too
    // large), or shaken (not 1 g). Neither is learned from.
    {
        Imu imu(Flat);
        imu.rest(2000);
        for (int i = 0; i < 200; ++i)
            imu.sample(0, 0, 25, true); // wheels held, chair dragged round
        assert(imu.est.offset(2) == 0.0f);
        assert(near(imu.est.yaw(imu.now), 25.0f * gyroyaw::DegToRad, 1e-4f)); // and it is reported as a turn
        for (int i = 0; i < 200; ++i)
            imu.sample(0, 0, 0, true, 0.5f, 0, 1.3f);
        assert(near(imu.est.up(0), 0, 1e-6f) && near(imu.est.up(2), 1, 1e-6f));
        // A slow turn under the gyro limit while "still" is learned as offset; that
        // is the price of measuring the offset at all, and the next real
        // standstill undoes it.
        for (int i = 0; i < 400; ++i)
            imu.sample(0, 0, 5, true);
        assert(imu.est.offset(2) > 4.5f);
        imu.rest(8000);
        assert(near(imu.est.offset(2), 0.0f, 0.01f));
    }

    // ---- The vertical follows a new standstill (the chair parked on a slope),
    // at the idle poll rate too (5 Hz outside LEAN).
    {
        Imu imu(Flat);
        imu.periodMs = 200;
        imu.rest(gyroyaw::SettleMs + gyroyaw::ReadyMs + 400);
        assert(imu.est.ready() && near(imu.est.up(2), 1, 1e-6f));
        const float tilt = 10.0f * gyroyaw::DegToRad;
        for (int i = 0; i < 60; ++i) // 12 s nose-up by 10 degrees
            imu.sample(0, 0, 0, true, std::sin(tilt), 0, std::cos(tilt));
        assert(near(imu.est.up(0), std::sin(tilt), 1e-3f) && near(imu.est.up(2), std::cos(tilt), 1e-3f));
    }

    // ---- An IMU that is switched off answers with zeros: never ready, never a
    // number, but its age shows that it does answer.
    {
        Estimator est;
        const float zero[3] = {0, 0, 0};
        for (uint32_t t = 1000; t < 20000; t += 2000)
            est.take(zero, zero, t, true);
        assert(!est.ready() && std::isnan(est.yaw(19000)) && est.ageMs(19500) == 500);
        // Garbage in is never learned from either.
        const float bad[3] = {NAN, 0, 1}, level[3] = {0, 0, 1};
        Estimator garbage;
        for (uint32_t t = 1000; t < 5000; t += 20)
            garbage.take(bad, zero, t, true);
        for (uint32_t t = 5000; t < 9000; t += 20)
            garbage.take(level, bad, t, true);
        assert(!garbage.ready());
    }

    // ---- A sample over StaleMs old is not reported; the next one is.
    {
        Imu imu(Flat);
        imu.rest(2000);
        imu.sample(0, 0, 50, false);
        assert(near(imu.est.yaw(imu.now + gyroyaw::StaleMs), 50.0f * gyroyaw::DegToRad, 1e-4f));
        assert(std::isnan(imu.est.yaw(imu.now + gyroyaw::StaleMs + 1)));
        assert(imu.est.ageMs(imu.now + 3000) == 3000);
        imu.now += 3000;
        imu.sample(0, 0, 50, false);
        assert(near(imu.est.yaw(imu.now), 50.0f * gyroyaw::DegToRad, 1e-4f));
    }

    // ---- DBG SLIP: ms, yawWheels, yawGyroL, yawGyroR, ageL, ageR, accL, accR, curL, curR.
    {
        char line[96];
        int n = gyroyaw::formatSlipLine(line, sizeof(line), 6000, -1.234f, -1.2f, -1.249f, 12, 3, -0.5f, 2.345f, 14.25f,
                                        -3.0f);
        assert(std::string(line) == "DBG SLIP 6000 -1.23 -1.20 -1.25 12 3 -0.50 2.35 14.2 -3.0\n" ||
               std::string(line) == "DBG SLIP 6000 -1.23 -1.20 -1.25 12 3 -0.50 2.35 14.3 -3.0\n");
        assert(n == static_cast<int>(strlen(line)) && n < 60);
        const size_t typical = n;
        // No gyro on one side, an old sample on the other: nan, -1, and the age stops at 9999.
        gyroyaw::formatSlipLine(line, sizeof(line), 7000, 0.5f, NAN, NAN, -1, 123456, 0.0f, 0.0f, 0.0f, 0.0f);
        assert(std::string(line) == "DBG SLIP 7000 0.50 nan nan -1 9999 0.00 0.00 0.0 0.0\n");
        // The longest it gets (49 days up, everything negative and large) still
        // fits the buffer main.cpp gives it.
        n = gyroyaw::formatSlipLine(line, sizeof(line), 4294967295u, -34.91f, -34.91f, -34.91f, 9999, 9999, -10.0f,
                                    -10.0f, -120.0f, -120.0f);
        assert(n == static_cast<int>(strlen(line)) && n < 96 && line[n - 1] == '\n');
        printf("DBG SLIP typical %zu bytes, worst %d bytes\n", typical, n);
    }

    printf("gyro yaw: wheel turn rate, standstill learning, mounting, offset, stale, DBG SLIP\n");
    return 0;
}
