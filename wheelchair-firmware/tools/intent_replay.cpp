// Open-loop replay of the rider intent estimator (src/lean_intent.h) over a
// decoded SD ride log (tools/sd_decode.py CSV). Built and run by
// tools/intent_replay.py; see there for the options. Uses the firmware's own
// code: lean_intent_corner.h (the same step LeanDriveMode runs), lean_layout.cpp
// (corner math and curves) and brake_lean_comp.h (the speed and acceleration
// estimate main.cpp feeds it).
//
// OPEN LOOP: the chair's motion in the log is what the firmware's OWN commands
// produced, and the rider reacted to that chair. The estimator's output is what it
// would have asked for at that moment, not what would have happened next.
//
// Output, one CSV row per LEAN row: t (s), the firmware's logged speed and turn,
// the estimator's speed and turn, its state, predicted throw x/y (in), measured
// offsets dx/dy and corrected cx/cy (in), wheel speed v (m/s), accel (m/s^2),
// yaw rate (rad/s).
#include "brake_lean_comp.h"
#include "driveModes/lean_intent_corner.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <sstream>
#include <string>
#include <vector>

static std::vector<std::string> split(const std::string &line)
{
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ','))
        out.push_back(cell);
    return out;
}

static float num(const std::string &s)
{
    if (s.empty() || s == "nan")
        return NAN;
    return std::strtof(s.c_str(), nullptr);
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: intent_replay LOG.csv [key=value ...]\n");
        return 2;
    }
    std::map<std::string, float> opt = {
        {"fwd", 1.7f}, {"back", 1.65f}, {"side", 1.9f}, {"speedexp", 2.0f}, {"turnexp", 1.5f}, {"dead", 0.25f},
        {"circ", 74.75f * 0.0254f},
    };
    intent::Estimator est;
    for (int i = 2; i < argc; ++i)
    {
        const char *eq = std::strchr(argv[i], '=');
        if (!eq)
            continue;
        const std::string k(argv[i], eq - argv[i]);
        const float v = std::strtof(eq + 1, nullptr);
        if (k == "gfwd") est.params.forwardGainInPerMS2 = v;
        else if (k == "glat") est.params.lateralGainInPerMS2 = v;
        else if (k == "gyaw") est.params.yawGainInPerRadS = v;
        else if (k == "hz") est.params.bodyHz = v;
        else if (k == "zeta") est.params.bodyDamping = v;
        else if (k == "backfull") est.params.backFullIn = v;
        else if (k == "sideslope") est.params.sideSlope = v;
        else if (k == "startspeed") est.params.startSpeed = v;
        else if (k == "holdtau") est.params.holdTauS = v;
        else if (k == "holdflat") est.params.holdFlatS = v;
        else if (k == "startback") est.params.startBack = v;
        else if (k == "sidestart") est.params.sideStartIn = v;
        else if (k == "sidemax") est.params.sideMaxExtraIn = v;
        else if (k == "sideslow") est.params.sideSlowMS = v;
        else if (k == "sidefast") est.params.sideFastMS = v;
        else opt[k] = v;
    }
    FILE *f = std::fopen(argv[1], "r");
    if (!f)
    {
        std::perror(argv[1]);
        return 1;
    }
    std::string line;
    char buf[4096];
    std::map<std::string, size_t> col;
    bool header = true;
    brakecomp::Compensator comp;
    uint32_t frames = 0;
    float lastYaw = 0.0f;
    uint32_t lastYawMs = 0;
    uint32_t lastMs = 0;
    std::printf("t,mode,fwSpeed,fwTurn,estSpeed,estTurn,state,throwX,throwY,dx,dy,cx,cy,v,accel,yaw\n");
    const lean::NeutralZone zone{0.0f, 0.0f, 0.0f, opt["dead"], opt["dead"]};
    const lean::Reach reach{opt["fwd"], opt["back"], opt["side"], opt["side"]};
    est.reset();
    while (std::fgets(buf, sizeof(buf), f))
    {
        line = buf;
        while (!line.empty() && (line.back() == '\n' || line.back() == '\r'))
            line.pop_back();
        const auto cells = split(line);
        if (header)
        {
            for (size_t i = 0; i < cells.size(); ++i)
                col[cells[i]] = i;
            header = false;
            continue;
        }
        const auto get = [&](const char *name) { return num(cells.at(col.at(name))); };
        const uint32_t now = static_cast<uint32_t>(get("time_ms"));
        const std::string mode = cells.at(col.at("mode"));
        const bool lean = mode == "LEAN";
        const float rpmL = get("rpmL"), rpmR = get("rpmR");
        const float ageL = get("ageL"), ageR = get("ageR");
        ++frames;
        const auto status = [&](float rpm, float age) {
            const uint32_t at = (age >= 0.0f && age < 255.0f) ? now - static_cast<uint32_t>(age) : now;
            return brakecomp::WheelStatus{std::isnan(rpm) ? 0.0f : rpm, frames, at};
        };
        comp.update(status(rpmL, ageL), status(rpmR, ageR), opt["circ"], now, lean, 0.0f);
        const float yawL = get("yawL"), yawR = get("yawR");
        int n = 0;
        float s = 0.0f;
        if (!std::isnan(yawL)) s += yawL, ++n;
        if (!std::isnan(yawR)) s += yawR, ++n;
        if (n)
        {
            lastYaw = s / n;
            lastYawMs = now;
        }
        intent::Motion m;
        m.valid = comp.valid();
        m.speedMS = comp.speed();
        m.accelMS2 = comp.accel();
        m.maxWheelRpm = std::fmax(std::fabs(rpmL), std::fabs(rpmR));
        m.yawRate = (now - lastYawMs <= 100) ? lastYaw
                                             : (rpmR - rpmL) * opt["circ"] / 60.0f / brakecomp::TrackWidthEstimateM;
        const float dx = get("copDx"), dy = get("copDy");
        const float dt = lastMs && now > lastMs ? (now - lastMs) / 1000.0f : 0.02f;
        lastMs = now;
        if (!lean || std::isnan(dx) || std::isnan(dy))
        {
            est.reset();
            continue;
        }
        float fwd = 0.0f;
        const lean::Command c = intent::cornerStep(est, dt, dx, dy, m, {0.0f, 0.0f}, zone, reach, opt["speedexp"],
                                                   opt["turnexp"], fwd);
        std::printf("%.3f,%s,%.4f,%.4f,%.4f,%.4f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", now / 1000.0,
                    mode.c_str(), get("speed"), get("turn"), c.speed, c.turn, static_cast<int>(est.state()),
                    est.throwX(), est.throwY(), dx, dy, est.correctedX(), est.correctedY(), m.speedMS, m.accelMS2,
                    m.yawRate);
    }
    std::fclose(f);
    return 0;
}
