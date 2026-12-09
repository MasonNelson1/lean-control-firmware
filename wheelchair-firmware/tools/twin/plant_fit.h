#pragma once
// Plant fit server: the recorded VESC commands (from the open-loop replay of a
// ride through the real firmware) drive the plant; the plant's reported wheel
// speeds are compared with the logged ones. tools/twin/fit_plant.py runs the
// optimiser and talks to this over stdin/stdout.
//
// Segments file:
//   W,id,startMs,endMs,rider          one window (simulated from its own start: multiple shooting)
//   C,t,kindL,valueL,kindR,valueR     a control tick's commands (kind 0 RPM, 1 brake A, 2 current A)
//   F,t,side,rpm,current              a STATUS_1 frame as logged (arrival time)
// Commands on stdin, one per line:
//   SET name=value ...   plant parameters (see apply below; accelPerAmp.<rider>, yawPerAmp.<rider>)
//   RUN                  prints "LOSS total n" then "WIN id sse n maxerr" per window
//   DUMP path            writes t,id,side,meas,sim,simCurrent,measCurrent for every frame
//   QUIT
#include "plant.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace plantfit
{
struct Tick
{
    double t;
    int kind[2];
    double value[2];
};
struct Frame
{
    double t;
    int side;
    double rpm, current;
};
struct Window
{
    int id;
    double start, end;
    int rider;
    size_t tick0 = 0, frame0 = 0;
};

struct Data
{
    std::vector<Tick> ticks;
    std::vector<Frame> frames;
    std::vector<Window> windows;
};

inline bool load(const char *path, Data &d)
{
    std::ifstream in(path);
    if (!in)
        return false;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.size() < 2)
            continue;
        std::vector<double> v;
        std::stringstream ss(line.substr(2));
        std::string item;
        while (std::getline(ss, item, ','))
            v.push_back(std::strtod(item.c_str(), nullptr));
        if (line[0] == 'W')
            d.windows.push_back({static_cast<int>(v[0]), v[1], v[2], static_cast<int>(v[3])});
        else if (line[0] == 'C')
            d.ticks.push_back({v[0], {static_cast<int>(v[1]), static_cast<int>(v[3])}, {v[2], v[4]}});
        else if (line[0] == 'F')
            d.frames.push_back({v[0], static_cast<int>(v[1]), v[2], v[3]});
    }
    std::sort(d.ticks.begin(), d.ticks.end(), [](const Tick &a, const Tick &b) { return a.t < b.t; });
    std::sort(d.frames.begin(), d.frames.end(), [](const Frame &a, const Frame &b) { return a.t < b.t; });
    for (Window &w : d.windows)
    {
        w.tick0 = std::lower_bound(d.ticks.begin(), d.ticks.end(), w.start, [](const Tick &a, double t) { return a.t < t; }) -
                  d.ticks.begin();
        w.frame0 = std::lower_bound(d.frames.begin(), d.frames.end(), w.start,
                                    [](const Frame &a, double t) { return a.t < t; }) -
                   d.frames.begin();
    }
    return true;
}

struct Fit
{
    plant::Params base;
    std::map<int, double> accelPerAmp, yawPerAmp;

    bool apply(const std::string &kv)
    {
        const auto eq = kv.find('=');
        if (eq == std::string::npos)
            return false;
        const std::string k = kv.substr(0, eq);
        const double v = std::strtod(kv.c_str() + eq + 1, nullptr);
        if (k.rfind("accelPerAmp.", 0) == 0)
            accelPerAmp[std::atoi(k.c_str() + 12)] = v;
        else if (k.rfind("yawPerAmp.", 0) == 0)
            yawPerAmp[std::atoi(k.c_str() + 10)] = v;
        else
            return setParam(base, k, v);
        return true;
    }

    static bool setParam(plant::Params &p, const std::string &k, double v)
    {
        if (k == "accelPerAmp") p.accelPerAmp = v;
        else if (k == "yawPerAmp") p.yawPerAmp = v;
        else if (k == "side") p.side = v;
        else if (k == "dragL") p.dragA[0] = v;
        else if (k == "dragR") p.dragA[1] = v;
        else if (k == "viscL") p.viscA[0] = v;
        else if (k == "viscR") p.viscA[1] = v;
        else if (k == "stictionAccel") p.stictionAccel = v;
        else if (k == "stictionYaw") p.stictionYaw = v;
        else if (k == "scrubYaw") p.scrubYaw = v;
        else if (k == "currentTau") p.currentTau = v;
        else if (k == "reportTau") p.reportTau = v;
        else if (k == "dutyPerRpm") p.dutyPerRpm = v;
        else return false;
        return true;
    }

    plant::Params forRider(int rider) const
    {
        plant::Params p = base;
        auto a = accelPerAmp.find(rider);
        if (a != accelPerAmp.end())
            p.accelPerAmp = a->second;
        auto y = yawPerAmp.find(rider);
        if (y != yawPerAmp.end())
            p.yawPerAmp = y->second;
        return p;
    }
};

// Low speeds weigh more: that is where the chair is hard to predict and where it matters.
inline double weight(double measRpm) { return 1.0 + 3.0 * std::exp(-std::fabs(measRpm) / 15.0); }

struct WinResult
{
    double sse = 0, maxErr = 0;
    int n = 0;
};

// Simulates one window; calls out(frame, simRpm, simCurrent) for each logged frame in it.
template <class Out> WinResult simulate(const Data &d, const Window &w, const plant::Params &p, Out out)
{
    plant::Chair chair;
    chair.p = p;
    // Start from the first logged frame of each wheel in the window.
    double start[2] = {NAN, NAN}, cur[2] = {0, 0};
    for (size_t i = w.frame0; i < d.frames.size() && d.frames[i].t < w.end; ++i)
    {
        const Frame &f = d.frames[i];
        if (std::isnan(start[f.side]))
        {
            start[f.side] = f.rpm;
            cur[f.side] = f.current;
        }
        if (!std::isnan(start[0]) && !std::isnan(start[1]))
            break;
    }
    WinResult r;
    if (std::isnan(start[0]) || std::isnan(start[1]))
        return r;
    chair.setWheelSpeeds(start[0], start[1]);
    for (int s = 0; s < 2; ++s)
    {
        // A motor already pulling: the VESC's integrator and current where the log says.
        const double dir = start[s] >= 0 ? 1.0 : -1.0;
        chair.vesc[s].iq = cur[s] * dir;
        chair.vesc[s].iTerm = std::fmax(-1.0, std::fmin(1.0, cur[s] * dir / chair.vesc[s].conf.currentMax));
        chair.vesc[s].reported = cur[s];
    }
    const double dt = 1e-4; // 10 kHz: the PLL (kp 2000 x dt = 0.2) is stable and the hall sectors resolved
    size_t ti = w.tick0, fi = w.frame0;
    double t = w.start;
    bool skipFirst[2] = {true, true};
    while (t < w.end && fi < d.frames.size())
    {
        while (ti < d.ticks.size() && d.ticks[ti].t <= t)
        {
            for (int s = 0; s < 2; ++s)
            {
                const int k = d.ticks[ti].kind[s];
                chair.vesc[s].cmd.kind = k == 0 ? plant::Command::Rpm : k == 1 ? plant::Command::Brake : plant::Command::Current;
                chair.vesc[s].cmd.value = d.ticks[ti].value[s];
            }
            ++ti;
        }
        while (fi < d.frames.size() && d.frames[fi].t <= t)
        {
            const Frame &f = d.frames[fi++];
            if (f.t >= w.end)
                break;
            if (skipFirst[f.side])
            {
                skipFirst[f.side] = false;
                continue;
            }
            const double sim = chair.vesc[f.side].rpmEstimate(chair.p);
            const double e = sim - f.rpm;
            r.sse += weight(f.rpm) * e * e;
            r.maxErr = std::fmax(r.maxErr, std::fabs(e));
            ++r.n;
            out(f, sim, chair.vesc[f.side].reported);
        }
        chair.step(dt);
        t += dt * 1000.0;
    }
    return r;
}

inline int serve(const char *path)
{
    Data d;
    if (!load(path, d))
    {
        std::fprintf(stderr, "twin plant: cannot read %s\n", path);
        return 2;
    }
    Fit fit;
    std::string line;
    while (std::getline(std::cin, line))
    {
        std::stringstream ss(line);
        std::string cmd;
        ss >> cmd;
        if (cmd == "SET")
        {
            std::string kv;
            bool ok = true;
            while (ss >> kv)
                ok &= fit.apply(kv);
            std::printf(ok ? "OK\n" : "ERR unknown parameter\n");
        }
        else if (cmd == "RUN")
        {
            std::vector<WinResult> res(d.windows.size());
            double total = 0;
            int n = 0;
            for (size_t i = 0; i < d.windows.size(); ++i)
            {
                res[i] = simulate(d, d.windows[i], fit.forRider(d.windows[i].rider), [](const Frame &, double, double) {});
                total += res[i].sse;
                n += res[i].n;
            }
            std::printf("LOSS %.6g %d\n", total, n);
            for (size_t i = 0; i < d.windows.size(); ++i)
                std::printf("WIN %d %.6g %d %.4g\n", d.windows[i].id, res[i].sse, res[i].n, res[i].maxErr);
            std::printf("END\n");
        }
        else if (cmd == "DUMP")
        {
            std::string out;
            ss >> out;
            FILE *f = std::fopen(out.c_str(), "w");
            std::fprintf(f, "t,id,side,meas,sim,measCurrent,simCurrent\n");
            for (const Window &w : d.windows)
                simulate(d, w, fit.forRider(w.rider), [&](const Frame &fr, double sim, double simCur) {
                    std::fprintf(f, "%.1f,%d,%d,%.3f,%.3f,%.2f,%.2f\n", fr.t, w.id, fr.side, fr.rpm, sim, fr.current, simCur);
                });
            std::fclose(f);
            std::printf("END\n");
        }
        else if (cmd == "QUIT")
            break;
        std::fflush(stdout);
    }
    return 0;
}
} // namespace plantfit
