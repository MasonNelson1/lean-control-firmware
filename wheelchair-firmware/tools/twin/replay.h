#pragma once
// Open-loop replay: a recorded ride's seat counts and VESC frames through the
// real firmware (twin_fw), giving the exact VESC commands it would send. Used
// (1) to check the twin's firmware harness against the logged sent RPM, and
// (2) to recover the true command stream (RPM setpoint or brake current) the
// plant is fitted on: the SD log keeps only the RPM, not which one went out.
//
// Input lines (times are the chair's millis()):
//   P,name,value                     a setting
//   K,knob_m_s                       the speed knob (before the first S line)
//   M,t,mode                         0 LEAN, 1 REMOTE, 2 DISARM, 3 ASSIST
//   C,t,F,B,L,R                      a short CAL press with the seat at these counts
//   Q,t,name,value                   a setting changed at t (a reach calibration)
//   S,t,F,B,L,R,rpmL,rpmR,ageL,ageR,curL,curR,dutyL,dutyR,yawL,yawR   one logged row
// Output: one CSV row per S line, the firmware's state after its last tick at or before t.
#include "twin_fw.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace replay
{
inline std::vector<std::string> split(const std::string &s)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
        out.push_back(item);
    return out;
}

// Fields from i on, joined back with commas (a value like emptyPlate=F,B,L,R).
inline std::string rest(const std::vector<std::string> &f, size_t i)
{
    std::string out;
    for (; i < f.size(); ++i)
        out += (out.empty() ? "" : ",") + f[i];
    return out;
}

inline int run(const char *inPath, const char *outPath, const std::vector<std::string> &overrides, float frameLagMs)
{
    std::ifstream in(inPath);
    if (!in)
    {
        std::fprintf(stderr, "twin replay: cannot read %s\n", inPath);
        return 2;
    }
    std::vector<std::vector<std::string>> lines;
    std::string line;
    float knob = 3.69f;
    while (std::getline(in, line))
    {
        if (line.empty())
            continue;
        auto f = split(line);
        if (f[0] == "K")
            knob = std::strtof(f[1].c_str(), nullptr);
        lines.push_back(f);
    }
    twinfw::boot(knob);
    for (const auto &f : lines)
        if (f[0] == "P")
        {
            const std::string err = twinfw::set(f[1], rest(f, 2));
            // A ride's setting this build does not have yet (breakaway on the game build) is skipped.
            if (err.rfind("no setting", 0) == 0)
                continue;
            if (!err.empty())
            {
                std::fprintf(stderr, "twin replay: %s\n", err.c_str());
                return 2;
            }
        }
    for (const auto &o : overrides)
    {
        const auto eq = o.find('=');
        const std::string err = eq == std::string::npos ? "bad override " + o : twinfw::set(o.substr(0, eq), o.substr(eq + 1));
        if (!err.empty())
        {
            std::fprintf(stderr, "twin replay: %s\n", err.c_str());
            return 2;
        }
    }
    FILE *out = std::fopen(outPath, "w");
    if (!out)
        return 2;
    // Every control tick's commands too (the plant is fitted on these).
    FILE *ticks = std::fopen((std::string(outPath) + ".ticks").c_str(), "w");
    std::fprintf(out, "t,kindL,cmdL,kindR,cmdR,speed,turn,targetL,targetR,sentL,sentR,guardL,guardR,stopped,mode,copDx,copDy,brakeLevel\n");
    const uint32_t period = twinfw::controlPeriodMs();
    uint32_t nextTick = 0;
    int raw[4] = {0, 0, 0, 0};
    long lastFrame[2] = {-1, -1};
    // Frames wait here until the control tick that would have seen them.
    struct Pending
    {
        double at;
        float rpm, cur, duty;
    };
    std::deque<Pending> pending[2];
    float yaw = NAN;
    twinfw::Command cmd[2];
    twinfw::Internals st;
    bool started = false;
    for (const auto &f : lines)
    {
        const char k = f[0][0];
        if (k == 'P' || k == 'K')
            continue;
        const uint32_t t = static_cast<uint32_t>(std::strtoul(f[1].c_str(), nullptr, 10));
        if (!started)
        {
            nextTick = t - t % period;
            started = true;
        }
        // Control ticks up to (not including) this line's time, with what was known then.
        const auto runTo = [&](uint32_t until) {
            while (nextTick <= until)
            {
                for (int s = 0; s < 2; ++s)
                    while (!pending[s].empty() && pending[s].front().at <= nextTick)
                    {
                        const Pending &p = pending[s].front();
                        twinfw::vescStatus(s, p.rpm, p.cur, p.duty, static_cast<uint32_t>(p.at - frameLagMs));
                        pending[s].pop_front();
                    }
                if (!std::isnan(yaw))
                    twinfw::imuYaw(yaw, nextTick);
                for (auto &c : cmd)
                    c.fresh = false;
                twinfw::tick(nextTick, raw, cmd, &st);
                if (ticks)
                    std::fprintf(ticks, "%u,%d,%.3f,%d,%.3f\n", nextTick, static_cast<int>(cmd[0].kind), cmd[0].value,
                                 static_cast<int>(cmd[1].kind), cmd[1].value);
                nextTick += period;
            }
        };
        if (k == 'M')
        {
            runTo(t > 0 ? t - 1 : 0);
            twinfw::setMode(std::atoi(f[2].c_str()), t);
        }
        else if (k == 'Q')
        {
            // A setting changed mid-ride (a reach calibration wrote the reaches).
            runTo(t > 0 ? t - 1 : 0);
            twinfw::set(f[2], rest(f, 3));
        }
        else if (k == 'C')
        {
            runTo(t > 0 ? t - 1 : 0);
            for (int i = 0; i < 4; ++i)
                raw[i] = std::atoi(f[2 + i].c_str());
            twinfw::calibrate(t, raw);
        }
        else if (k == 'S')
        {
            // New frames: a row's age says when its STATUS_1 arrived.
            for (int s = 0; s < 2; ++s)
            {
                const int age = std::atoi(f[8 + s].c_str());
                const float rpm = std::strtof(f[6 + s].c_str(), nullptr);
                if (age >= 255 || std::isnan(rpm))
                    continue;
                const long arrived = static_cast<long>(t) - age;
                if (arrived != lastFrame[s])
                {
                    lastFrame[s] = arrived;
                    pending[s].push_back({arrived + frameLagMs, rpm, std::strtof(f[10 + s].c_str(), nullptr),
                                          std::strtof(f[12 + s].c_str(), nullptr)});
                }
            }
            // The row's seat counts are what its own tick sampled; the ticks since the
            // previous row (not logged) are given the same counts.
            for (int i = 0; i < 4; ++i)
                raw[i] = std::atoi(f[2 + i].c_str());
            const float yl = std::strtof(f[14].c_str(), nullptr), yr = std::strtof(f[15].c_str(), nullptr);
            yaw = std::isnan(yl) ? yr : std::isnan(yr) ? yl : 0.5f * (yl + yr);
            runTo(t);
            const auto kind = [](const twinfw::Command &c) {
                return c.kind == twinfw::Command::Rpm ? 'R' : c.kind == twinfw::Command::Brake ? 'B' : c.kind == twinfw::Command::Current ? 'C' : 'D';
            };
            std::fprintf(out, "%u,%c,%.3f,%c,%.3f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%.4f,%.4f,%.3f\n", t, kind(cmd[0]),
                         cmd[0].value, kind(cmd[1]), cmd[1].value, st.speed, st.turn, st.targetL, st.targetR, st.sentL,
                         st.sentR, st.guardL, st.guardR, st.stopped, st.mode, st.copDx, st.copDy, st.brakeLevel);
        }
    }
    std::fclose(out);
    if (ticks)
        std::fclose(ticks);
    return 0;
}
} // namespace replay
