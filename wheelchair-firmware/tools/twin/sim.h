#pragma once
// Closed loop: rider -> seat sensors -> the real firmware (twin_fw: main.cpp's
// updateDrive) -> CAN commands -> the plant's VESCs, motors and chair -> wheel
// speeds back to the firmware as STATUS_1 frames (50 Hz) and to the rider's body.
//
// Scenario file (tools/twin.py writes these):
//   K,knob_m_s                 speed knob (default 3.69, the 3/4 position all of 12/08 ran)
//   P,name,value               a firmware setting (twin_fw.cpp set())
//   A,name,value               a plant parameter (plant_fit.h setParam names)
//   B,name,value               the rider: Kx wx zx Ky wy zy d (see fit_rider.py), neutralX
//                              neutralY (in), load (counts above the empty plate), noise (counts sd)
//   L,lead_dy,target_m_s,timeout_s   before t=0: lean forward lead_dy (in) until rolling at target
//   S,target_m_s,turn_dx       ... or hold this side lean during the lead-in too
//   I,t_s,dx,dy                the rider's intent, CoP offset from neutral (in), linear between points
//   E,duration_s               how long after t=0 to run
//   R,seed                     sensor noise seed
// Output CSV, one row per control tick (5 ms) from the start of the lead-in;
// t is seconds from the start of the scripted intent (negative = lead-in).
#include "plant.h"
#include "plant_fit.h"
#include "twin_fw.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace sim
{
struct Rider
{
    double Kx = 0.52, wx = 13.8, zx = 0.57, Ky = 0.28, wy = 6.2, zy = 0.27, d = 0.0;
    double neutralX = 0.0, neutralY = -2.65, load = 1000, noise = 2.0;
    double sx = 0, sxv = 0, sy = 0, syv = 0;

    // One step of the body (1 ms) under the chair's motion.
    void step(double dt, const plant::Chair &c)
    {
        const double px = c.v * c.yawRate + d * c.yawAccel;
        const double py = -c.accel + d * c.yawRate * c.yawRate;
        sxv += (wx * wx * (Kx * px - sx) - 2 * zx * wx * sxv) * dt;
        sx += sxv * dt;
        syv += (wy * wy * (Ky * py - sy) - 2 * zy * wy * syv) * dt;
        sy += syv * dt;
    }

    bool set(const std::string &k, double v)
    {
        if (k == "Kx") Kx = v;
        else if (k == "wx") wx = v;
        else if (k == "zx") zx = v;
        else if (k == "Ky") Ky = v;
        else if (k == "wy") wy = v;
        else if (k == "zy") zy = v;
        else if (k == "d") d = v;
        else if (k == "neutralX") neutralX = v;
        else if (k == "neutralY") neutralY = v;
        else if (k == "load") load = v;
        else if (k == "noise") noise = v;
        else return false;
        return true;
    }
};

inline std::vector<std::string> split(const std::string &s)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
        out.push_back(item);
    return out;
}

inline int run(const char *scenarioPath, const char *outPath, const std::vector<std::string> &overrides)
{
    std::ifstream in(scenarioPath);
    if (!in)
    {
        std::fprintf(stderr, "twin sim: cannot read %s\n", scenarioPath);
        return 2;
    }
    std::vector<std::vector<std::string>> lines;
    std::string line;
    float knob = 3.69f;
    while (std::getline(in, line))
        if (!line.empty())
        {
            lines.push_back(split(line));
            if (lines.back()[0] == "K")
                knob = std::strtof(lines.back()[1].c_str(), nullptr);
        }
    twinfw::boot(knob);
    plant::Chair chair;
    Rider rider;
    struct Pt
    {
        double t, dx, dy;
    };
    std::vector<Pt> intent;
    double duration = 4.0, leadDy = 0, leadTarget = 0, leadTimeout = 6, leadDx = 0;
    unsigned seed = 1;
    for (const auto &f : lines)
    {
        const std::string &k = f[0];
        if (k == "P")
        {
            std::string v = f[2];
            for (size_t i = 3; i < f.size(); ++i)
                v += "," + f[i];
            const std::string err = twinfw::set(f[1], v);
            if (!err.empty())
            {
                std::fprintf(stderr, "twin sim: %s\n", err.c_str());
                return 2;
            }
        }
        else if (k == "A" && !plantfit::Fit::setParam(chair.p, f[1], std::strtod(f[2].c_str(), nullptr)))
        {
            std::fprintf(stderr, "twin sim: unknown plant parameter %s\n", f[1].c_str());
            return 2;
        }
        else if (k == "B" && !rider.set(f[1], std::strtod(f[2].c_str(), nullptr)))
        {
            std::fprintf(stderr, "twin sim: unknown rider parameter %s\n", f[1].c_str());
            return 2;
        }
        else if (k == "L")
        {
            leadDy = std::strtod(f[1].c_str(), nullptr);
            leadTarget = std::strtod(f[2].c_str(), nullptr);
            leadTimeout = std::strtod(f[3].c_str(), nullptr);
        }
        else if (k == "S")
            leadDx = std::strtod(f[2].c_str(), nullptr);
        else if (k == "I")
            intent.push_back({std::strtod(f[1].c_str(), nullptr), std::strtod(f[2].c_str(), nullptr),
                              std::strtod(f[3].c_str(), nullptr)});
        else if (k == "E")
            duration = std::strtod(f[1].c_str(), nullptr);
        else if (k == "R")
            seed = static_cast<unsigned>(std::strtoul(f[1].c_str(), nullptr, 10));
    }
    for (const auto &o : overrides)
    {
        const auto eq = o.find('=');
        if (eq == std::string::npos)
            return 2;
        const std::string name = o.substr(0, eq), value = o.substr(eq + 1);
        if (name.rfind("plant.", 0) == 0)
            plantfit::Fit::setParam(chair.p, name.substr(6), std::strtod(value.c_str(), nullptr));
        else if (name.rfind("rider.", 0) == 0)
            rider.set(name.substr(6), std::strtod(value.c_str(), nullptr));
        else
        {
            const std::string err = twinfw::set(name, value);
            if (!err.empty())
            {
                std::fprintf(stderr, "twin sim: %s\n", err.c_str());
                return 2;
            }
        }
    }
    const auto intentAt = [&](double t, double &dx, double &dy) {
        dx = dy = 0;
        if (intent.empty())
            return;
        if (t <= intent.front().t)
        {
            dx = intent.front().dx;
            dy = intent.front().dy;
            return;
        }
        for (size_t i = 1; i < intent.size(); ++i)
            if (t <= intent[i].t)
            {
                const double u = (t - intent[i - 1].t) / std::fmax(intent[i].t - intent[i - 1].t, 1e-9);
                dx = intent[i - 1].dx + u * (intent[i].dx - intent[i - 1].dx);
                dy = intent[i - 1].dy + u * (intent[i].dy - intent[i - 1].dy);
                return;
            }
        dx = intent.back().dx;
        dy = intent.back().dy;
    };

    std::mt19937 rng(seed);
    std::normal_distribution<double> gauss(0.0, 1.0);
    const auto seat = [&](double dx, double dy, int raw[4]) {
        twinfw::rawForCop(static_cast<float>(rider.neutralX + dx), static_cast<float>(rider.neutralY + dy),
                          static_cast<float>(rider.load), raw);
        for (int i = 0; i < 4; ++i)
            raw[i] += static_cast<int>(std::lround(rider.noise * gauss(rng)));
    };

    FILE *out = std::fopen(outPath, "w");
    if (!out)
        return 2;
    std::fprintf(out, "t,v,yawRate,heading,x,y,rpmL,rpmR,measL,measR,curL,curR,kindL,cmdL,kindR,cmdR,speed,turn,"
                      "targetL,targetR,sentL,sentR,copDx,copDy,intentDx,intentDy,bodyX,bodyY,stopped,guardL,guardR\n");

    // Power-on: DISARM, frames flowing, 1.5 s still (the IMU learns its offset); then LEAN
    // and a CAL press with the rider at neutral; 1 s more at rest (the standstill hold engages).
    const double dt = 1e-4;
    const uint32_t period = twinfw::controlPeriodMs();
    uint32_t ms = 0;
    double simT = 0;
    const uint32_t leanAt = 1500, calAt = 1600, readyAt = 2600;
    bool leadDone = leadTarget <= 0, started = false;
    uint32_t startMs = 0;
    const uint32_t leadLimit = readyAt + static_cast<uint32_t>(leadTimeout * 1000);
    twinfw::Command cmd[2];
    twinfw::Internals st;
    double idx = 0, idy = 0;
    int raw[4];
    while (true)
    {
        // 1 ms of plant and body.
        for (int k = 0; k < 10; ++k)
            chair.step(dt);
        rider.step(0.001, chair);
        simT += 0.001;
        ++ms;
        // STATUS_1 at 50 Hz per VESC, the right 10 ms after the left (logged ages: L 2-17 ms behind R).
        for (int s = 0; s < 2; ++s)
            if ((ms + (s ? 10 : 0)) % 20 == 0)
                twinfw::vescStatus(s, static_cast<float>(chair.vesc[s].rpmEstimate(chair.p)),
                                   static_cast<float>(chair.vesc[s].reported),
                                   static_cast<float>(chair.wheelRpm(s) * chair.p.dutyPerRpm), ms);
        twinfw::imuYaw(static_cast<float>(chair.yawRate), ms);
        if (ms == leanAt)
            twinfw::setMode(0, ms);
        if (ms == calAt)
        {
            seat(0, 0, raw);
            twinfw::calibrate(ms, raw);
        }
        if (ms % period != 0)
            continue;
        // The rider's intent: still before ready, then the lead-in, then the script.
        if (ms < readyAt)
            idx = idy = 0;
        else if (!leadDone)
        {
            idx = leadDx;
            idy = leadDy;
            if (std::fabs(chair.v) >= leadTarget || ms >= leadLimit)
                leadDone = true;
        }
        if (ms >= readyAt && leadDone && !started)
        {
            started = true;
            startMs = ms;
        }
        const double t = started ? (ms - startMs) / 1000.0 : -((ms < readyAt ? readyAt : ms) - ms) / 1000.0 - 1e-3;
        if (started)
            intentAt(t, idx, idy);
        seat(idx + rider.sx, idy + rider.sy, raw);
        for (auto &c : cmd)
            c.fresh = false;
        twinfw::tick(ms, raw, cmd, &st);
        for (int s = 0; s < 2; ++s)
            if (cmd[s].fresh)
            {
                plant::Command &pc = chair.vesc[s].cmd;
                pc.kind = cmd[s].kind == twinfw::Command::Rpm     ? plant::Command::Rpm
                          : cmd[s].kind == twinfw::Command::Brake ? plant::Command::Brake
                                                                  : plant::Command::Current;
                pc.value = cmd[s].kind == twinfw::Command::Rpm ? cmd[s].erpm / chair.p.erpmPerRpm : cmd[s].value;
            }
        if (ms >= readyAt)
        {
            // Lead-in rows get negative times (how long since the lead-in began, negated).
            const double tt = started ? t : -0.001 - (double)(ms - readyAt) / 1000.0;
            const auto kind = [](const twinfw::Command &c) { return c.kind == twinfw::Command::Rpm ? 'R' : c.kind == twinfw::Command::Brake ? 'B' : 'C'; };
            std::fprintf(out,
                         "%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%c,%.2f,%c,%.2f,%.4f,%.4f,%.2f,%.2f,"
                         "%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d\n",
                         tt, chair.v, chair.yawRate, chair.heading, chair.x, chair.y, chair.wheelRpm(0), chair.wheelRpm(1),
                         chair.vesc[0].rpmEstimate(chair.p), chair.vesc[1].rpmEstimate(chair.p), chair.vesc[0].reported,
                         chair.vesc[1].reported, kind(cmd[0]), cmd[0].value, kind(cmd[1]), cmd[1].value, st.speed, st.turn,
                         st.targetL, st.targetR, st.sentL, st.sentR, st.copDx, st.copDy, idx, idy, rider.sx, rider.sy,
                         st.stopped, st.guardL, st.guardR);
        }
        if (started && (ms - startMs) / 1000.0 >= duration)
            break;
        if (ms > 600000)
            break;
    }
    std::fclose(out);
    return 0;
}
} // namespace sim
