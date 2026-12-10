// Writes an SD card log file with the firmware's own code (src/sd_log.h): the
// records go through the RAM ring and the sector writer exactly as on the chair,
// only the card is a file. test_sd_log.py decodes it, and compares it byte for
// byte with what its Python encoder makes of the same scenario, so the decoder,
// the test encoder and the firmware cannot drift apart unnoticed.
//   g++ -std=c++17 -I src tools/tests/sd_emit.cpp -o sd_emit && ./sd_emit out.BIN [ringBytes|0] [alldata]
// "alldata": the all-data records (4-9) scenario instead of the samples one.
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

// The all-data records (sd_log.h 4-9); test_sd_log.py alldata_scenario() repeats it line for line.
static void allData()
{
    uint8_t r[2 + ValuesHead + ValuesRawMax];
    text(900, "DBG EVT 900 options A=-1 B=0 C=0 D=0 name=off");
    for (int i = 0; i < 200; ++i)
    {
        const uint32_t ms = 1000 + 5 * i;
        Ctrl c;
        c.ms = ms;
        c.mode = 0;
        c.flags = static_cast<uint8_t>((i * 37) & 0xFF);
        c.cmdTypeL = 3;
        c.cmdTypeR = i % 10 == 0 ? 2 : 3;
        c.cmdCountL = 1;
        c.cmdCountR = static_cast<uint8_t>(i % 20);
        c.cmdL = -581816 + i * 1000;
        c.cmdR = i % 10 == 0 ? 7500 : 1000 * i;
        c.speed = ((i % 100) - 50) / 100.0f;
        c.turn = ((i % 40) - 20) / 40.0f;
        c.targetL = i * 0.25f;
        c.targetR = i * 0.25f - 10;
        c.sentL = i * 0.25f - 1;
        c.sentR = i * 0.25f - 11;
        c.pidL = i * 0.5f;
        c.pidR = -i * 0.5f;
        c.raw[0] = static_cast<uint16_t>(372 + i);
        c.raw[1] = static_cast<uint16_t>(400 + i);
        c.raw[2] = static_cast<uint16_t>(4095 - i);
        c.raw[3] = 380;
        ring->push(r, encodeCtrl(c, r));
        if (i % 4 == 0)
        {
            Internals s;
            s.ms = ms;
            float *v[26] = {&s.pidAccL,     &s.pidAccR,     &s.pidRateL,     &s.pidRateR,        &s.pidIntL,
                            &s.pidIntR,     &s.speedLimit,  &s.userMax,      &s.filteredSpeed,   &s.filteredTurn,
                            &s.sideForward, &s.brakeShift,  &s.launchShift,  &s.lateralShift,    &s.forwardLean,
                            &s.sideFwdCut,  &s.sideHeld,    &s.sideResidual, &s.reverseSteer,    &s.rollingFraction,
                            &s.bcSpeed,     &s.bcAccel,     &s.bcLateral,    &s.bcLateralFiltered, &s.wheelAccL,
                            &s.wheelAccR};
            for (int k = 0; k < 26; ++k)
                *v[k] = (k + 1) * 0.125f * (i % 2 == 0 ? 1.0f : -1.0f) * (i % 8 == 4 ? -1.0f : 1.0f);
            if (i % 8 == 0)
                s.sideFwdCut = NAN;
            s.flags = static_cast<uint8_t>(i & 0xFF);
            s.intentState = static_cast<uint8_t>(i % 3);
            if (i % 8)
            {
                s.throwX = 0.5f;
                s.throwY = -0.5f;
                s.corrX = 0.25f;
                s.corrY = -0.25f;
                s.held = 0.0f;
            }
            s.copTotal = 1234.0f + i;
            ring->push(r, encodeInternals(s, r));
        }
        if (i % 2 == 0)
        {
            Imu m;
            m.ms = ms + 1;
            m.side = static_cast<uint8_t>((i % 4) / 2);
            m.fed = i % 4 == 0;
            m.latencyMs = 3;
            m.mask = i % 8 == 2 ? 0x01F8 : 0xFFFF;
            const float vals[16] = {0.5f, -0.25f, 3.0f, 0.0f, 0.0f, 1.0f, 12.5f, -3.0625f,
                                    100.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.5f, -0.5f, 0.5f};
            for (int k = 0; k < 3; ++k)
            {
                m.rpy[k] = vals[k];
                m.acc[k] = vals[3 + k];
                m.gyro[k] = vals[6 + k];
                m.mag[k] = vals[9 + k];
            }
            for (int k = 0; k < 4; ++k)
                m.q[k] = vals[12 + k];
            ring->push(r, encodeImu(m, r));
        }
        if (i % 10 == 0)
        {
            uint8_t reply[ValuesRawMax + 4] = {};
            reply[0] = 4;
            for (int j = 0; j < 73; ++j)
                reply[1 + j] = static_cast<uint8_t>((j * 7 + i) & 0xFF);
            ring->push(r, encodeValues(ms, static_cast<uint8_t>(i % 20 == 0 ? 0 : 1), false, 4, reply, 74, r));
            const uint8_t head[5] = {50, 0x00, 0x3F, 0xFF, 0xFF};
            memcpy(reply, head, 5);
            for (int j = 0; j < 73; ++j)
                reply[5 + j] = static_cast<uint8_t>((j * 3 + i) & 0xFF);
            ring->push(r, encodeValues(ms + 2, 1, true, 255, reply, 84, r)); // cut to 80
        }
        if (i % 20 == 0)
        {
            for (uint8_t side = 0; side < 2; ++side)
            {
                VescFrames f;
                f.ms = ms;
                f.side = side;
                const uint8_t ages[6] = {0, 1, 2, 3, 254, 255};
                memcpy(f.age, ages, 6);
                for (int k = 0; k < 6; ++k)
                    for (int j = 0; j < 8; ++j)
                        f.raw[k][j] = static_cast<uint8_t>(k * 8 + j + side + i);
                ring->push(r, encodeVescFrames(f, r));
            }
            Teensy t;
            t.ms = ms;
            t.loops = 70000 + static_cast<uint32_t>(i); // capped at 65535
            t.loopMaxUs = 850;
            t.ctrlMinMs = 5;
            t.ctrlMaxMs = 6;
            t.cpuC = 48.5f;
            t.canRx = 123456u + static_cast<uint32_t>(i);
            t.canTxFail = 2;
            t.tec = 1;
            t.rec = 3;
            t.speedKnobRaw = 2048;
            t.profileKnobRaw = 100;
            t.speedKnob = 0x12;
            t.profileKnob = 0x20;
            t.buttons = 0x5;
            t.selected = 2;
            t.pendingProfile = 0;
            t.activeProfile = 2;
            t.battery = 52.25f;
            t.userWeight = 740;
            t.btBytes = 400000;
            t.btDroppedLines = 12;
            t.regenA = 7.5f;
            t.flags = 0x11;
            ring->push(r, encodeTeensy(t, r));
        }
    }
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    const size_t ringBytes = argc > 2 && atol(argv[2]) > 0 ? static_cast<size_t>(atol(argv[2])) : 1024 * 1024;
    std::vector<uint8_t> storage(ringBytes);
    Ring theRing(storage.data(), storage.size());
    ring = &theRing;

    if (argc > 3 && std::string(argv[3]) == "alldata")
        allData();
    else
    {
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
