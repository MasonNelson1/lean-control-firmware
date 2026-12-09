#pragma once

// Option B bring-up, step 1 (docs/tuning-options/OPTION-B-torque.md): a
// wheels-off SIGN CHECK of the current commands, run before anything closes a
// loop on them. Only built into the bench when main.cpp's TORQUE_LOOP_ENABLED
// is true; then "bench" RUN runs this first and the usual bench steps (routed
// through the torque loop with torque::benchTuning) only if it passes.
//
// Each direction: both wheels get the same open-loop current (+3 A, then -3 A)
// until both spin past SpinRpm or TimeoutMs, then the bench's own stop brake
// (8 A brake current) until both are still. Per wheel and direction it logs
// the RPM reached, the time, and k = RPM/s per amp (the wheels-off plant gain
// benchTuning assumes is 50). Pass: all four in the commanded direction.
//
//   DBG TQBENCH <ms> pos L rpm=<> ms=<> k=<> ok=<0|1> R rpm=<> ms=<> k=<> ok=<0|1>
//   DBG TQBENCH <ms> neg ...
//   DBG TQBENCH <ms> result pass=<0|1>       (or: abort why=<bench refusal reason>)
//
// A wrong sign would make the torque loop push a wheel away from its target;
// this is the check that it cannot reach the chair that way. Re-run it after
// any VESC configuration write (m_invert_direction lives there).
//
// Pure logic, no Arduino. Tests: tests/native/torque_loop_test.cpp.

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "bench_test.h"

namespace torque
{
class SignCheck
{
public:
    static constexpr float TestA = 3.0f;       // about 150 RPM/s on a free wheel: a clear answer in 0.2 s
    static constexpr float SpinRpm = 20.0f;    // far above noise and the stop band
    static constexpr float OkRpm = 10.0f;      // a right-signed wheel must pass this
    static constexpr uint32_t TimeoutMs = 600; // 3 A on a free wheel gets there in well under that
    static constexpr uint32_t StopMs = 3000;   // bench StopBrakeA stops a free wheel from 20 RPM in well under this

    enum class Cmd : uint8_t
    {
        None,
        Current, // vescSetCurrent(value) on both
        Brake,   // vescSetBrakeCurrent(value) on both
        Release  // vescSetCurrent(0) on both
    };
    struct Output
    {
        Cmd cmd = Cmd::None;
        float value = 0.0f;
    };

    // Starts a run (from Idle). Returns false and logs why if the bench gates refuse.
    bool start(const bench::Inputs &in)
    {
        if (const char *why = bench::Routine::refusal(in))
        {
            logLine(in.nowMs, "abort why=%s", why);
            result_ = Result::Fail;
            return false;
        }
        phase_ = Phase::Pos;
        phaseMs_ = in.nowMs;
        result_ = Result::Running;
        return true;
    }

    Output update(const bench::Inputs &in)
    {
        Output out;
        if (phase_ == Phase::Idle)
            return out;
        if (const char *why = abortReason(in))
        {
            logLine(in.nowMs, "abort why=%s", why);
            result_ = Result::Fail;
            phase_ = Phase::Idle;
            out.cmd = in.mode == common::DISARM ? Cmd::Brake : Cmd::None;
            out.value = bench::AbortBrakeA;
            return out;
        }
        const uint32_t elapsed = in.nowMs - phaseMs_;
        switch (phase_)
        {
        case Phase::Pos:
        case Phase::Neg:
        {
            const float amps = phase_ == Phase::Pos ? TestA : -TestA;
            const bool spun = std::fabs(in.rpm[0]) >= SpinRpm && std::fabs(in.rpm[1]) >= SpinRpm;
            if (spun || elapsed >= TimeoutMs)
            {
                const char *name = phase_ == Phase::Pos ? "pos" : "neg";
                bool ok[2];
                float k[2];
                for (int w = 0; w < 2; ++w)
                {
                    ok[w] = in.rpm[w] * amps > 0.0f && std::fabs(in.rpm[w]) >= OkRpm;
                    k[w] = elapsed > 0 ? in.rpm[w] / (elapsed / 1000.0f) / amps : 0.0f;
                    pass_ = pass_ && ok[w];
                }
                logLine(in.nowMs, "%s L rpm=%.1f ms=%lu k=%.1f ok=%d R rpm=%.1f ms=%lu k=%.1f ok=%d", name, in.rpm[0],
                        static_cast<unsigned long>(elapsed), k[0], ok[0], in.rpm[1], static_cast<unsigned long>(elapsed),
                        k[1], ok[1]);
                phase_ = phase_ == Phase::Pos ? Phase::StopPos : Phase::StopNeg;
                phaseMs_ = in.nowMs;
                out.cmd = Cmd::Brake;
                out.value = bench::StopBrakeA;
                return out;
            }
            out.cmd = Cmd::Current;
            out.value = amps;
            return out;
        }
        case Phase::StopPos:
        case Phase::StopNeg:
        {
            const bool still = std::fabs(in.rpm[0]) < bench::StillRPM && std::fabs(in.rpm[1]) < bench::StillRPM;
            if (still || elapsed >= StopMs)
            {
                if (phase_ == Phase::StopPos && pass_)
                {
                    phase_ = Phase::Neg;
                    phaseMs_ = in.nowMs;
                    out.cmd = Cmd::Release;
                    return out;
                }
                logLine(in.nowMs, "result pass=%d", pass_ && still ? 1 : 0);
                result_ = pass_ && still ? Result::Pass : Result::Fail;
                phase_ = Phase::Idle;
                out.cmd = Cmd::Release;
                return out;
            }
            out.cmd = Cmd::Brake;
            out.value = bench::StopBrakeA;
            return out;
        }
        case Phase::Idle:
            break;
        }
        return out;
    }

    bool active() const { return phase_ != Phase::Idle; }
    bool passed() const { return result_ == Result::Pass; }
    bool failed() const { return result_ == Result::Fail; }
    // Forget the last result (a new bench request starts from scratch).
    void clear()
    {
        if (!active())
        {
            result_ = Result::None;
            pass_ = true;
        }
    }

    bool hasLine() const { return haveLine_; }
    const char *line() const { return line_; }
    void popLine() { haveLine_ = false; }

private:
    enum class Phase : uint8_t
    {
        Idle,
        Pos,
        StopPos,
        Neg,
        StopNeg
    };
    enum class Result : uint8_t
    {
        None,
        Running,
        Pass,
        Fail
    };

    static const char *abortReason(const bench::Inputs &in)
    {
        if (in.mode != common::DISARM) return "mode";
        if (in.seated) return "seated";
        if (in.safetyBrake) return "safety-brake";
        if (!in.fresh[0]) return "vesc-silent-L";
        if (!in.fresh[1]) return "vesc-silent-R";
        if (in.fault[0]) return "fault-L";
        if (in.fault[1]) return "fault-R";
        if (!in.requested) return "cancelled";
        return nullptr;
    }

    // One line at a time (main.cpp sends it on the next loop); a second line
    // before then replaces nothing: the run is slow enough (one line per phase).
    void logLine(uint32_t now, const char *format, ...) __attribute__((format(printf, 3, 4)))
    {
        int n = snprintf(line_, sizeof(line_), "DBG TQBENCH %lu ", static_cast<unsigned long>(now));
        va_list args;
        va_start(args, format);
        if (n > 0 && static_cast<size_t>(n) < sizeof(line_))
            n += vsnprintf(line_ + n, sizeof(line_) - n, format, args);
        va_end(args);
        const size_t length = strnlen(line_, sizeof(line_) - 2);
        line_[length] = '\n';
        line_[length + 1] = 0;
        haveLine_ = true;
    }

    Phase phase_ = Phase::Idle;
    Result result_ = Result::None;
    bool pass_ = true;
    uint32_t phaseMs_ = 0;
    char line_[200] = {};
    bool haveLine_ = false;
};
} // namespace torque
