#pragma once
#include <stdint.h>

// A short dark gap separates the result from the preceding steady/collecting light.
// Display only: no delays or changes to drive state.
class CalibrationFeedback
{
public:
    void show(uint32_t now, bool accepted)
    {
        active = true;
        start = now;
        success = accepted;
    }
    void clear() { active = false; }
    bool displaying(uint32_t now)
    {
        if (active && now - start >= (success ? 2000u : 3200u))
            clear();
        return active;
    }
    bool on(uint32_t now) const
    {
        const uint32_t elapsed = now - start;
        if (!active || elapsed < 200u) return false;
        const uint32_t t = elapsed - 200u;
        if (success) return t < 350u || (t >= 600u && t < 950u);
        const uint32_t phase = t % 1000u;
        return t < 3000u && phase < 600u && phase % 200u < 100u;
    }
private:
    uint32_t start = 0;
    bool active = false;
    bool success = false;
};
