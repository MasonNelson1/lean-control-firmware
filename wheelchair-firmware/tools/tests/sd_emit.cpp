// Writes an SD card log file with the firmware's own code (src/sd_log.h): the
// records go through the RAM ring and the sector writer exactly as on the chair,
// only the card is a file. test_sd_log.py decodes it, and compares it byte for
// byte with what its Python encoder makes of the same scenario, so the decoder,
// the test encoder and the firmware cannot drift apart unnoticed.
//   g++ -std=c++17 -I src tools/tests/sd_emit.cpp -o sd_emit && ./sd_emit out.BIN [ringBytes]
// A small ringBytes (e.g. 8192) makes the buffer overflow, as on a long ride
// with no standstill: the oldest records go and a DROP record marks the gap.
#include "sd_log.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace sdlog;

static Ring *ring;

static void text(uint32_t ms, const std::string &line)
{
    uint8_t r[RecordMax];
    ring->push(r, encodeText(ms, line.data(), line.size(), r));
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    const size_t ringBytes = argc > 2 ? static_cast<size_t>(atol(argv[2])) : 1024 * 1024;
    std::vector<uint8_t> storage(ringBytes);
    Ring theRing(storage.data(), storage.size());
    ring = &theRing;

    // The scenario test_sd_log.py's scenario() repeats line for line.
    text(1000, "DBG EVT 1000 sd-open st=ok file=7 stamp=0badf00d took=180 err=0");
    for (int i = 0; i < 600; ++i)
    {
        const uint32_t ms = 1000 + 20 * i;
        const bool lean = i >= 100;
        Sample s;
        s.ms = ms;
        s.mode = lean ? 0 : 2;
        s.flags = (lean ? FlagRpmDrive | FlagSeated : FlagStopped) | (i % 97 == 0 ? FlagGuardL : 0);
        s.ageL = i % 20;
        s.ageR = i < 5 ? 255 : 3;
        s.speed = ((i % 200) - 100) / 100.0f;
        s.turn = ((i % 50) - 25) / 50.0f;
        s.targetL = i * 0.25f;
        s.targetR = i * 0.25f - 10;
        s.sentL = i * 0.25f - 1;
        s.sentR = i * 0.25f - 11;
        s.rpmL = i * 0.25f - 2;
        s.rpmR = i * 0.25f - 12;
        s.motorL = (i % 80) * 0.5f - 20;
        s.motorR = -s.motorL;
        s.batteryL = (i % 40) * 0.25f - 5;
        s.batteryR = 1.5f;
        s.vinL = 50 + (i % 16) * 0.25f;
        s.vinR = 51.5f;
        s.dutyL = (i % 100) / 100.0f;
        s.dutyR = -s.dutyL;
        if (lean)
        {
            s.copX = (i % 50) / 100.0f - 0.25f;
            s.copY = (i % 30) / 20.0f - 0.5f;
        }
        if (i >= 150)
        {
            s.copDx = s.copX - 0.125f;
            s.copDy = s.copY + 0.25f;
        }
        s.raw[0] = static_cast<uint16_t>(372 + i % 500);
        s.raw[1] = static_cast<uint16_t>(400 + i % 300);
        s.raw[2] = static_cast<uint16_t>(4095 - i % 100);
        s.raw[3] = 380;
        if (i >= 120)
            s.yawL = (i % 60) / 20.0f - 1.5f;
        if (i % 7 != 0)
            s.yawR = 0.25f;
        s.pivot = (i % 5) / 4.0f;
        s.brakeLevel = i % 33 == 0 ? 1.0f : 0.0f;
        uint8_t r[2 + SampleSize];
        ring->push(r, encodeSample(s, r));

        if (i % 50 == 0)
            text(ms, "DBG SYS up=" + std::to_string(ms / 1000) +
                         " loops=48000 loopMax=850 ctrl=5/6 cpuC=48.2 canRx=" + std::to_string(i) +
                         " canTxFail=0 tec=0 rec=0 bt=400000/9000 drop=0/0 btFree=600 cfg=0\n");
        if (i % 50 == 10)
            text(ms, "DBG BATT " + std::to_string(ms) +
                         " lim=8.5 rbL=8.5 rbR=8.5 iinMinL=-3.2 iinMinR=-3.0 vinMaxL=54.1 vinMaxR=54.0 vmin2s=51.9 trips=0\n");
        if (i == 100)
            text(ms, "DBG EVT " + std::to_string(ms) + " mode LEAN sel=LEAN why=selected\n");
        if (i == 300)
        {
            text(ms, "DBG EVT " + std::to_string(ms) + " stop-guard L on meas=9.0 cmd=0.0 n=1\n");
            text(ms, "DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=7000 imot=-48.70 iin=-3.21 erpm=-8123 duty=-0.456 "
                     "vin=52.3 fetC=25.4 n=1 side=L\n");
        }
    }

    FILE *out = fopen(argv[1], "wb");
    if (!out)
        return 1;
    uint8_t header[SectorSize];
    buildFileHeader(header, 0x0BADF00D, 7, 7, 0);
    fwrite(header, 1, SectorSize, out);
    Writer writer;
    writer.begin(7, 100000);
    uint32_t now = 100000;
    while (ring->pending())
    {
        now += PartialMs; // every pass may write, part sectors too
        Writer::Step step = writer.next(now, false, *ring);
        if (step == Writer::Step::Commit)
        {
            writer.committed(true, 5, now);
            step = writer.next(now, false, *ring);
        }
        if (step != Writer::Step::Write)
            return 1;
        fwrite(writer.sector(*ring), 1, SectorSize, out);
        writer.wrote(true, 5, now);
    }
    fclose(out);
    return 0;
}
