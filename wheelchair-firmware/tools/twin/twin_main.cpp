// The chair twin's command line. Built and driven by tools/twin.py; run it
// directly only to debug it.
//
//   twin replay IN.txt OUT.csv [lagMs] [name=value ...]   open loop, see replay.h
//   twin plant  SEGMENTS.txt                               plant fit server, see plant_fit.h
//   twin sim    SCENARIO.txt OUT.csv [name=value ...]      closed loop, see sim.h
#include "plant_fit.h"
#include "replay.h"
#include "sim.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

int main(int argc, char **argv)
{
    if (argc < 3)
    {
        std::fprintf(stderr, "usage: twin replay|plant|sim ...\n");
        return 2;
    }
    const std::string mode = argv[1];
    if (mode == "replay" && argc >= 4)
    {
        float lag = 2.5f;
        int first = 4;
        if (argc > 4 && std::strchr(argv[4], '=') == nullptr)
        {
            lag = std::strtof(argv[4], nullptr);
            first = 5;
        }
        std::vector<std::string> overrides(argv + first, argv + argc);
        return replay::run(argv[2], argv[3], overrides, lag);
    }
    if (mode == "plant")
        return plantfit::serve(argv[2]);
    if (mode == "sim" && argc >= 4)
    {
        std::vector<std::string> overrides(argv + 4, argv + argc);
        return sim::run(argv[2], argv[3], overrides);
    }
    std::fprintf(stderr, "twin: unknown mode %s\n", argv[1]);
    return 2;
}
