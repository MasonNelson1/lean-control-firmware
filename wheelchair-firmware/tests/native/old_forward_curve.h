// The forward response curve these tests' expected numbers were worked out with.
//
// The firmware default became 0.5,0.25 on 2026-12-03 (the curve the chair was
// ridden with on 2026-12-02, experiments/README.md E16). The numbers in the
// corner-layout tests and the plus-layout golden hashes were computed with the
// old default, 0.21,0.09, and they check the lean maths, not the default. So
// those tests set the old curve first, and the maths stays pinned bit for bit.
#pragma once
#include "config/DriveSettings.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

inline void useOldForwardCurve()
{
    auto &field = settings::leanForewardBackResponse;
    const float knee[] = {0.21f, 0.09f};
    // Reuse the field's own encoding so the editor tag byte is right.
    uint8_t data[config::MaxValueSize];
    config::Writer out(data, sizeof(data));
    field.value(out);
    std::memcpy(data + 1, knee, sizeof(knee));
    if (!field.update(data, out.size()))
    {
        puts("old forward curve rejected");
        std::exit(2);
    }
}
