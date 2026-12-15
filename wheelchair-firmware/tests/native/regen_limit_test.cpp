// Regen limit test (src/regen_limit.h): the CAN payload against VESC 6.06's
// decoder, reading l_in_current_min/max out of a real GET_MCCONF reply, trip
// detection, and the controller against a simulated pair of VESCs: boot reads,
// raises, read-back verification, every fall-back, and the refusals.
#include "regen_limit.h"
#include "vesc_real_conf.h"
#include <cstring>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace regen;
static int passed = 0, failed = 0;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(std::string(#condition) + " line " + std::to_string(__LINE__)); } while (false)
static void test(const std::string &name, const std::function<void()> &body)
{
    try { body(); ++passed; std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &error) { ++failed; std::cout << "FAIL " << name << " -- " << error.what() << '\n'; }
}

static bool has(const std::vector<std::string> &lines, const std::string &text)
{
    for (const auto &l : lines)
        if (l.find(text) != std::string::npos) return true;
    return false;
}

// What VESC 6.06 does with the payload: buffer_get_int32 (big-endian) / 1e3.
static float vescDecode(const uint8_t *p)
{
    const int32_t v = static_cast<int32_t>((uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3]);
    return static_cast<float>(v) / 1e3f;
}

// A real left-VESC GET_MCCONF reply with l_in_current_min/max replaced
// (float32_auto equals IEEE 754 big-endian for these values).
static std::vector<uint8_t> mcconf(float minA, float maxA)
{
    std::vector<uint8_t> r(REAL_MCCONF_2, REAL_MCCONF_2 + sizeof(REAL_MCCONF_2));
    const auto put = [&](uint16_t at, float f) {
        uint32_t u;
        memcpy(&u, &f, 4);
        for (int i = 0; i < 4; ++i) r[at + i] = (u >> (24 - 8 * i)) & 0xFF;
    };
    put(MCCONF_IN_MAX_AT, maxA);
    put(MCCONF_IN_MIN_AT, minA);
    return r;
}

static void encoding()
{
    test("payload: int32 min*1000 then max*1000, big-endian", [] {
        uint8_t b[8];
        encodeLimitsIn(-5.0f, 30.0f, b);
        const uint8_t want[8] = {0xFF, 0xFF, 0xEC, 0x78, 0x00, 0x00, 0x75, 0x30}; // -5000, 30000
        CHECK(memcmp(b, want, 8) == 0);
        encodeLimitsIn(-7.5f, 30.0f, b);
        CHECK(b[0] == 0xFF && b[1] == 0xFF && b[2] == 0xE2 && b[3] == 0xB4); // -7500
    });
    test("payload round-trips through the VESC's decoder", [] {
        for (float a : {3.0f, 5.0f, 7.5f, 10.0f, 5.1f, 7.6f})
        {
            uint8_t b[8];
            encodeLimitsIn(-a, 30.0f, b);
            CHECK(fabsf(vescDecode(b) + a) < 0.0005f && vescDecode(b + 4) == 30.0f);
        }
    });
    test("packet id is the non-storing CONF_CURRENT_LIMITS_IN", [] {
        CHECK(CAN_PACKET_CONF_CURRENT_LIMITS_IN == 23); // 24 would write flash
    });
    test("real GET_MCCONF replies read -3 / 30 A on both VESCs", [] {
        float mn = 0, mx = 0;
        CHECK(parseInputLimits(REAL_MCCONF_2, sizeof(REAL_MCCONF_2), mn, mx) && mn == -3.0f && mx == 30.0f);
        CHECK(parseInputLimits(REAL_MCCONF_26, sizeof(REAL_MCCONF_26), mn, mx) && mn == -3.0f && mx == 30.0f);
    });
    test("float32_auto: zero, negatives, fractions", [] {
        const uint8_t zero[4] = {0, 0, 0, 0}, m75[4] = {0xC0, 0xF0, 0, 0}, p25[4] = {0x3E, 0x80, 0, 0};
        CHECK(float32Auto(zero) == 0.0f && float32Auto(m75) == -7.5f && float32Auto(p25) == 0.25f);
    });
    test("not a motor config: wrong command, short, or wrong signature", [] {
        float mn, mx;
        auto r = mcconf(-3, 30);
        r[0] = COMM_GET_MCCONF + 3;
        CHECK(!parseInputLimits(r.data(), r.size(), mn, mx));
        r = mcconf(-3, 30);
        CHECK(!parseInputLimits(r.data(), 20, mn, mx));
        r[2] ^= 1;
        CHECK(!parseInputLimits(r.data(), r.size(), mn, mx));
    });
}

static void trips()
{
    test("over-voltage fault trips at once, even with no regen", [] {
        TripDetector d;
        CHECK(d.update(1000, 53.0f, 0.0f, false) == Trip::None);
        CHECK(d.update(1010, 53.0f, 0.0f, true) == Trip::Fault);
    });
    test("bus over 56.5 V trips", [] {
        TripDetector d;
        CHECK(d.update(1000, 56.4f, -4.0f, false) == Trip::None);
        CHECK(d.update(1010, 56.6f, -4.0f, false) == Trip::Over);
    });
    test("a 1.5 V jump during regen trips; the same jump without regen doesn't", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 3000; t += 10) CHECK(d.update(t, 53.0f, -8.0f, false) == Trip::None);
        CHECK(d.update(t, 54.4f, -8.0f, false) == Trip::None); // 1.4 V: an I*R rise
        CHECK(d.update(t += 10, 54.7f, -8.0f, false) == Trip::Rise);
        TripDetector idle;
        for (t = 1000; t < 3000; t += 10) idle.update(t, 53.0f, 2.0f, false);
        CHECK(idle.update(t, 54.7f, 2.0f, false) == Trip::None); // accelerating, not charging
    });
    test("regen that ended 300 ms ago still counts (voltage samples lag)", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 2000; t += 10) d.update(t, 53.0f, -6.0f, false);
        CHECK(d.update(t + 250, 54.8f, 0.0f, false) == Trip::Rise);
        TripDetector late;
        for (t = 1000; t < 2000; t += 10) late.update(t, 53.0f, -6.0f, false);
        CHECK(late.update(t + 400, 54.8f, 0.0f, false) == Trip::None);
    });
    test("a slow rise over more than 2 s is not a trip (the window forgets the low)", [] {
        TripDetector d;
        bool tripped = false;
        float v = 53.0f;
        for (uint32_t t = 1000; t < 7000; t += 10, v += 0.0004f) // 0.4 V/s
            tripped = tripped || d.update(t, v, -6.0f, false) != Trip::None;
        CHECK(!tripped);
    });
    test("invalid voltages (0, a VESC not reporting) are ignored", [] {
        TripDetector d;
        for (uint32_t t = 1000; t < 1500; t += 10) CHECK(d.update(t, 0.0f, -6.0f, false) == Trip::None);
        CHECK(d.update(1500, 53.0f, -6.0f, false) == Trip::None); // first real sample isn't a 53 V "rise"
    });
    test("2026-12-01 19:46:42: recovery from a discharge sag at -0.8 A is not a trip", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 3000; t += 10) CHECK(d.update(t, 52.0f, 0.1f, false) == Trip::None);   // parked
        for (; t < 4000; t += 10)                                                          // hard maneuver
        {
            CHECK(d.update(t, 49.1f, 40.0f, false) == Trip::None);
            CHECK(d.floor() == 52.0f); // the sag never becomes the reference
        }
        for (; t < 6000; t += 10)                                                          // barely regenerating
        {
            CHECK(d.update(t, 51.8f, -0.8f, false) == Trip::None);
            CHECK(d.floor() >= 51.8f);
        }
    });
    test("the same recovery with no rest sample before the sag (maneuver from boot): no trip", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 4000; t += 10) CHECK(d.update(t, 49.1f, 40.0f, false) == Trip::None);
        CHECK(d.floor() == 0.0f);
        for (; t < 6000; t += 10) CHECK(d.update(t, 51.8f, -0.8f, false) == Trip::None);
    });
    test("sag, then hard braking while the voltage sample still shows the sag: no trip", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 3000; t += 10) d.update(t, 52.0f, 0.0f, false);
        for (; t < 4000; t += 10) CHECK(d.update(t, 49.1f, 40.0f, false) == Trip::None);
        const uint32_t brake = t;
        for (; t < brake + 200; t += 10) CHECK(d.update(t, 49.1f, -6.0f, false) == Trip::None); // stale 5 Hz sample
        for (; t < brake + 2000; t += 10) CHECK(d.update(t, 52.6f, -6.0f, false) == Trip::None); // recovered + I*R
    });
    test("a rise needs meaningful regen: 2 V up at -1.5 A doesn't trip, at -2.5 A it does", [] {
        TripDetector weak, hard;
        uint32_t t = 1000;
        for (; t < 3000; t += 10)
        {
            weak.update(t, 53.0f, -1.5f, false);
            hard.update(t, 53.0f, -2.5f, false);
        }
        CHECK(weak.update(t, 55.0f, -1.5f, false) == Trip::None);
        CHECK(hard.update(t, 55.0f, -2.5f, false) == Trip::Rise);
    });
    test("a real trip right after a discharge sag still trips, against the rest voltage", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 3000; t += 10) d.update(t, 53.0f, 0.0f, false);
        for (; t < 3500; t += 10) CHECK(d.update(t, 50.0f, 30.0f, false) == Trip::None);
        for (; t < 4500; t += 10) CHECK(d.update(t, 53.6f, -10.0f, false) == Trip::None); // pack taking charge: I*R
        CHECK(d.floor() == 53.0f);
        CHECK(d.update(t, 55.5f, -10.0f, false) == Trip::Rise); // pack stopped taking it
    });
    test("over-voltage and 56.5 V trip without any regen or reference", [] {
        TripDetector f, o;
        CHECK(f.update(1000, 49.0f, 30.0f, true) == Trip::Fault);
        CHECK(o.update(1000, 56.8f, 20.0f, false) == Trip::Over);
    });
    test("one trip per episode; re-arms after 2 s quiet", [] {
        TripDetector d;
        CHECK(d.update(1000, 53.0f, 0, true) == Trip::Fault);
        for (uint32_t t = 1010; t < 1500; t += 10) CHECK(d.update(t, 53.0f, 0, true) == Trip::None);
        for (uint32_t t = 1500; t < 3400; t += 10) CHECK(d.update(t, 53.0f, 0, false) == Trip::None);
        CHECK(d.update(3400, 53.0f, 0, true) == Trip::None); // only 1.9 s quiet
        for (uint32_t t = 3410; t < 5500; t += 10) d.update(t, 53.0f, 0, false);
        CHECK(d.update(5500, 53.0f, 0, true) == Trip::Fault);
    });
}

// Two simulated VESCs (ids 2 and 26) behind the controller: they apply limits
// frames, answer GET_MCCONF 20 ms after being asked, and can be silenced,
// rebooted (back to the stored -3 A) or told to ignore the frame.
struct Rig
{
    Controller c;
    Inputs in;
    uint32_t now = 1000;
    float field = 3.0f;
    float vMin[2] = {-3.0f, -3.0f}, vMax[2] = {30.0f, 30.0f};
    // silent: no status frames, no replies, frames lost. deaf: ignores limits
    // frames. mute: never answers a GET.
    bool silent[2] = {false, false}, deaf[2] = {false, false}, mute[2] = {false, false};
    int reply[2] = {-1, -1}; // ms when a pending GET_MCCONF answers
    std::vector<std::string> lines;
    int sends[2] = {0, 0}, reads[2] = {0, 0}, resets = 0;
    Output last;
    // true: `field` reaches the controller the way main.cpp (updateRegen) passes
    // the setting on (Controller::raiseAllowed, the same function). A raise the
    // controller could not take yet (a VESC write running, a VESC silent or
    // unread, a read-back outstanding, or above the baseline outside DISARM) is
    // held at the limit in force, so the boot value is never refused.
    bool likeMain = false;

    explicit Rig(float startA = DefaultA) : c(startA)
    {
        in.ids[0] = 2;
        in.ids[1] = 26;
        in.disarmed = true;
        in.applyDone = true;
    }
    void tick(uint32_t dt = 10)
    {
        now += dt;
        for (int i = 0; i < 2; ++i)
        {
            if (reply[i] >= 0 && now >= static_cast<uint32_t>(reply[i]))
            {
                reply[i] = -1;
                if (!silent[i] && !mute[i])
                {
                    const auto r = mcconf(vMin[i], vMax[i]);
                    c.onMcconf(i, r.data(), r.size(), now);
                }
            }
            in.fresh[i] = !silent[i];
            if (silent[i]) in.vin[i] = in.iin[i] = 0;
        }
        in.nowMs = now;
        in.requestedA = field;
        if (likeMain && field > c.target() + MatchA && !c.raiseAllowed(in, field))
            in.requestedA = c.target();
        last = c.update(in);
        for (int i = 0; i < 2; ++i)
            if (last.send[i].due)
            {
                ++sends[i];
                uint8_t b[8];
                encodeLimitsIn(last.send[i].minA, last.send[i].maxA, b);
                if (!silent[i] && !deaf[i])
                {
                    vMin[i] = vescDecode(b);
                    vMax[i] = vescDecode(b + 4);
                }
            }
        if (last.read >= 0)
        {
            ++reads[last.read];
            reply[last.read] = now + 20;
        }
        if (last.resetField)
        {
            field = last.resetToA;
            ++resets;
        }
        while (c.hasLine())
        {
            lines.push_back(c.line());
            c.popLine();
        }
    }
    void run(uint32_t ms) { for (uint32_t end = now + ms; now < end;) tick(); }
    void boot() { run(500); }
    void reboot(int i) { vMin[i] = -3.0f; }
};

static void controller()
{
    test("boot: reads both VESCs, adopts -3 A, sends nothing", [] {
        Rig r;
        r.boot();
        CHECK(r.reads[0] == 1 && r.reads[1] == 1);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0);
        CHECK(has(r.lines, "DBG REGEN read id=2 readback=3.0 max=30.0"));
        CHECK(has(r.lines, "DBG REGEN read id=26 readback=3.0 max=30.0"));
        CHECK(r.resets == 0);
    });
    // main.cpp (updateRegen) mirrors this: the setting starts at the 7.5 A
    // baseline, and a raise is passed on only once ready() says it will be taken.
    test("boot at the 7.5 A baseline: held until both VESCs are read, then raised with no refusal", [] {
        CHECK(common::REGEN_LIMIT_BASELINE_A == 7.5f); // 2026-12-08; 8.5 A before
        Rig r;
        r.field = 3.0f;
        CHECK(!r.c.ready() && !r.c.atOrBelow(7.5f)); // nothing known yet
        while (!r.c.ready() && r.now < 3000) r.tick(); // the setting is held at what is in force
        CHECK(r.c.ready() && r.sends[0] == 0 && r.sends[1] == 0 && r.c.atOrBelow(3.0f));
        r.field = 7.5f;
        r.tick();
        CHECK(!r.c.ready()); // read-backs outstanding
        r.run(1000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.c.target() == 7.5f && r.field == 7.5f && r.resets == 0);
        CHECK(!has(r.lines, "refused") && has(r.lines, "DBG REGEN set=7.5 id=26 readback=7.5 ok=1"));
        CHECK(r.c.ready() && r.c.atOrBelow(7.5f) && !r.c.atOrBelow(3.0f) && !r.c.atDefault());
    });
    test("a VESC write is allowed at the 7.5 A baseline and below, refused above it or with a VESC unread", [] {
        Rig r;
        r.boot();
        CHECK(r.c.atOrBelow(7.5f) && r.c.atDefault());
        r.field = 10.0f;
        r.run(1000);
        CHECK(!r.c.atOrBelow(7.5f));
        r.field = 8.5f; // the baseline until 2026-12-08: a raised limit now, not one to store
        r.run(1000);
        CHECK(r.vMin[0] == -8.5f && r.vMin[1] == -8.5f && !r.c.atOrBelow(7.5f));
        r.field = 7.5f;
        r.run(1000);
        CHECK(r.c.atOrBelow(7.5f));
        r.silent[1] = true; // it may come back holding anything
        r.run(1000);
        CHECK(!r.c.atOrBelow(7.5f));
    });
    // 2026-12-08: the baseline is 7.5 A and both VESCs still hold -8.5 A in their
    // own flash, so a VESC powers up above the baseline. The Teensy reads 8.5 A,
    // lowers that VESC to 3 A in the same loop, and raises both to 7.5 A once both
    // have confirmed 3 A (the order seen in the 2026-12-05 logs, then ending at
    // 8.5 A). Checked on every loop: from its first frame on, no VESC holds more
    // than 7.5 A.
    test("VESCs holding -8.5 A in flash: read, lowered to 3 A in the same loop, then 7.5 A on both; never 8.5 A again", [] {
        Rig r;
        r.likeMain = true;
        r.vMin[0] = r.vMin[1] = -8.5f;
        r.field = common::REGEN_LIMIT_BASELINE_A; // the setting's power-on value
        uint32_t bothAt75 = 0;
        while (r.now < 4000)
        {
            r.tick();
            for (int i = 0; i < 2; ++i)
            {
                const std::string read = "DBG REGEN read id=" + std::to_string(r.in.ids[i]) + " readback=8.5";
                if (has(r.lines, read))
                    CHECK(r.sends[i] >= 1); // known to hold 8.5 A => a frame has gone out, this loop at the latest
                if (r.sends[i] >= 1)
                    CHECK(r.vMin[i] >= -7.5f); // spoken to: 3 A or 7.5 A, never 8.5 A
            }
            if (!bothAt75 && r.vMin[0] == -7.5f && r.vMin[1] == -7.5f)
                bothAt75 = r.now;
        }
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.vMax[0] == 30.0f && r.vMax[1] == 30.0f);
        CHECK(r.c.target() == 7.5f && r.field == 7.5f && r.resets == 0 && !has(r.lines, "refused"));
        CHECK(r.sends[0] == 2 && r.sends[1] == 2); // 3 A, then 7.5 A: two frames per VESC
        CHECK(has(r.lines, "DBG REGEN send set=3.0 id=2") && has(r.lines, "DBG REGEN send set=3.0 id=26"));
        CHECK(has(r.lines, "DBG REGEN set=3.0 id=2 readback=3.0 ok=1") && has(r.lines, "DBG REGEN set=3.0 id=26 readback=3.0 ok=1"));
        CHECK(has(r.lines, "DBG REGEN set=7.5 id=2 readback=7.5 ok=1") && has(r.lines, "DBG REGEN set=7.5 id=26 readback=7.5 ok=1"));
        // Rig VESCs answer a read in 20 ms: both at 7.5 A well inside a second of first being heard.
        CHECK(bothAt75 != 0 && bothAt75 - 1000 < 1000);
        CHECK(r.c.atOrBelow(7.5f) && r.c.ready());
    });
    // 2026-12-15 (Charles): 7.5 A from power-on in every mode. Before this the
    // raise waited for DISARM, and a rider who armed in the first seconds rode at
    // 3 A (the 12/08 game: 16 minutes, "braking seems really slow").
    // main.cpp builds the controller at the baseline (2026-12-15, Charles: always
    // 7.5 A). These rigs start where main.cpp does.
    test("main start, armed, VESCs holding -8.5 A: one frame each, straight to 7.5 A, never 3 A", [] {
        Rig r(common::REGEN_LIMIT_BASELINE_A);
        r.likeMain = true;
        r.in.disarmed = false;
        r.vMin[0] = r.vMin[1] = -8.5f;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        while (r.now < 3000)
        {
            r.tick();
            for (int i = 0; i < 2; ++i)
                if (r.sends[i] >= 1)
                    CHECK(r.vMin[i] == -7.5f); // spoken to: exactly the baseline
        }
        CHECK(r.sends[0] == 1 && r.sends[1] == 1 && !has(r.lines, "set=3.0") && r.resets == 0);
        CHECK(has(r.lines, "DBG REGEN set=7.5 id=2 readback=7.5 ok=1") && has(r.lines, "DBG REGEN set=7.5 id=26 readback=7.5 ok=1"));
        CHECK(r.c.target() == 7.5f && r.field == 7.5f && r.c.ready() && r.c.atOrBelow(7.5f));
    });
    test("main start, armed, VESCs holding the old -3 A: raised to 7.5 A once both are read, one frame each", [] {
        Rig r(common::REGEN_LIMIT_BASELINE_A);
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.sends[0] == 1 && r.sends[1] == 1);
        CHECK(r.resets == 0 && !has(r.lines, "refused"));
    });
    test("main start, one VESC silent: the other is never raised above what it holds; 7.5 A on both once it talks", [] {
        Rig r(common::REGEN_LIMIT_BASELINE_A);
        r.likeMain = true;
        r.in.disarmed = false;
        r.silent[1] = true;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(4000);
        CHECK(r.vMin[0] == -3.0f && r.sends[0] == 0 && r.sends[1] == 0 && !r.c.atOrBelow(7.5f));
        r.silent[1] = false;
        r.run(2000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.resets == 0);
    });
    test("main start, a VESC settings write running at power-on: no raise frame until it ends", [] {
        Rig r(common::REGEN_LIMIT_BASELINE_A);
        r.likeMain = true;
        r.in.applyDone = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(3000);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.vMin[0] == -3.0f && r.vMin[1] == -3.0f);
        r.in.applyDone = true;
        r.run(2000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f);
    });
    test("main start, then a VESC goes silent while riding: 3 A on both and it stays", [] {
        Rig r(common::REGEN_LIMIT_BASELINE_A);
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f);
        r.silent[1] = true;
        r.run(500);
        r.silent[1] = false;
        r.vMin[1] = -3.0f; // rebooted
        r.run(30000);
        CHECK(r.c.target() == 3.0f && r.vMin[0] == -3.0f && r.vMin[1] == -3.0f && r.field == 3.0f);
    });
    test("power-on armed (LEAN), VESCs holding -8.5 A: lowered to 3 A, then 7.5 A on both without DISARM", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.vMin[0] = r.vMin[1] = -8.5f;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        uint32_t bothAt75 = 0;
        while (r.now < 4000)
        {
            r.tick();
            for (int i = 0; i < 2; ++i)
                if (r.sends[i] >= 1)
                    CHECK(r.vMin[i] >= -7.5f); // spoken to: never above the baseline
            if (!bothAt75 && r.vMin[0] == -7.5f && r.vMin[1] == -7.5f)
                bothAt75 = r.now;
        }
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.c.target() == 7.5f && r.field == 7.5f);
        CHECK(r.resets == 0 && !has(r.lines, "refused") && r.sends[0] == 2 && r.sends[1] == 2);
        CHECK(has(r.lines, "DBG REGEN set=7.5 id=2 readback=7.5 ok=1") && has(r.lines, "DBG REGEN set=7.5 id=26 readback=7.5 ok=1"));
        CHECK(bothAt75 != 0 && bothAt75 - 1000 < 1000); // as fast as in DISARM
        CHECK(r.c.atOrBelow(7.5f) && r.c.ready());
    });
    test("power-on armed (LEAN), VESCs holding the old -3 A: straight to 7.5 A, one frame each", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.c.target() == 7.5f && r.field == 7.5f);
        CHECK(r.sends[0] == 1 && r.sends[1] == 1 && r.resets == 0 && !has(r.lines, "refused"));
    });
    test("power-on armed with one VESC silent: nothing raised, nothing sent to it, 7.5 A once it talks", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.silent[1] = true;
        r.vMin[0] = r.vMin[1] = -8.5f;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(5000);
        CHECK(r.c.target() == 3.0f && r.field == 7.5f && !has(r.lines, "refused"));
        CHECK(r.vMin[0] == -3.0f && r.sends[1] == 0 && r.vMin[1] == -8.5f); // the silent one keeps what it stored
        CHECK(!r.c.atOrBelow(7.5f)); // VESC writes stay blocked: the right one is unknown
        r.silent[1] = false;
        r.run(2000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.c.target() == 7.5f && r.resets == 0);
    });
    test("power-on armed, then a VESC goes silent and comes back: 3 A, and it stays at 3 A while riding and in DISARM", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        CHECK(r.c.target() == 7.5f);
        r.silent[0] = true;
        r.run(600);
        r.reboot(0);
        r.silent[0] = false;
        r.run(5000);
        CHECK(has(r.lines, "regen-reset why=vesc-silent id=2 limit=7.5"));
        CHECK(r.field == 3.0f && r.c.target() == 3.0f && r.vMin[0] == -3.0f && r.vMin[1] == -3.0f);
        r.in.disarmed = true;
        r.run(30000);
        CHECK(r.c.target() == 3.0f && r.vMin[0] == -3.0f && r.vMin[1] == -3.0f); // a designed fall-back stays put
    });
    test("power-on armed, then a protection trip (over-voltage fault) while riding: 3 A at once, and it stays", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        r.in.vin[0] = r.in.vin[1] = 56.9f;
        r.in.iin[0] = r.in.iin[1] = -7.4f;
        r.in.fault[1] = FAULT_CODE_OVER_VOLTAGE;
        r.tick();
        CHECK(r.last.send[0].due && r.last.send[1].due && r.last.send[0].minA == -3.0f && r.last.send[1].minA == -3.0f);
        CHECK(r.field == 3.0f && has(r.lines, "why=fault"));
        r.in.fault[1] = 0;
        r.in.vin[0] = r.in.vin[1] = 53.3f;
        r.in.iin[0] = r.in.iin[1] = 0;
        r.run(30000);
        CHECK(r.c.target() == 3.0f && r.vMin[0] == -3.0f && r.vMin[1] == -3.0f);
    });
    test("power-on armed, a read-back mismatch: 3 A and it stays", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        r.reboot(1);
        const auto probe = mcconf(r.vMin[1], 30.0f);
        r.c.onMcconf(1, probe.data(), probe.size(), r.now);
        r.run(5000);
        CHECK(has(r.lines, "regen-reset why=readback id=26 readback=3.0 expected=7.5"));
        CHECK(r.field == 3.0f && r.c.target() == 3.0f && r.vMin[0] == -3.0f);
    });
    test("power-on with a VESC settings write running: held at what is in force until it ends, then 7.5 A", [] {
        Rig r;
        r.likeMain = true;
        r.in.applyDone = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(3000);
        CHECK(r.c.target() == 3.0f && r.vMin[0] == -3.0f && r.vMin[1] == -3.0f && !has(r.lines, "refused"));
        r.in.applyDone = true;
        r.run(1000);
        CHECK(r.c.target() == 7.5f && r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.resets == 0);
    });
    test("raise gate (main.cpp): any mode up to the baseline, DISARM above it; never unread, silent or mid-write", [] {
        Rig r;
        r.boot();
        r.in.disarmed = false;
        CHECK(r.c.raiseAllowed(r.in, 5.5f) && r.c.raiseAllowed(r.in, 7.5f));
        CHECK(!r.c.raiseAllowed(r.in, 7.6f) && !r.c.raiseAllowed(r.in, 10.0f));
        r.in.disarmed = true;
        CHECK(r.c.raiseAllowed(r.in, 10.0f));
        r.in.applyDone = false;
        CHECK(!r.c.raiseAllowed(r.in, 5.0f));
        r.in.applyDone = true;
        r.in.fresh[1] = false;
        CHECK(!r.c.raiseAllowed(r.in, 5.0f));
        Rig u; // nothing read yet
        CHECK(!u.c.raiseAllowed(u.in, 5.0f));
        r.in.fresh[1] = true;
        r.field = 5.0f;
        r.tick(); // a read-back outstanding
        CHECK(!r.c.raiseAllowed(r.in, 7.5f));
    });
    test("armed, setting above the baseline: held at the baseline (not refused), taken on DISARM", [] {
        Rig r;
        r.likeMain = true;
        r.in.disarmed = false;
        r.field = common::REGEN_LIMIT_BASELINE_A;
        r.run(2000);
        r.field = 10.0f;
        r.run(2000);
        CHECK(r.c.target() == 7.5f && r.vMin[0] == -7.5f && r.field == 10.0f && !has(r.lines, "refused"));
        CHECK(r.c.atOrBelow(7.5f));
        r.in.disarmed = true;
        r.run(1000);
        CHECK(r.c.target() == 10.0f && r.vMin[0] == -10.0f && r.vMin[1] == -10.0f);
        CHECK(!r.c.atOrBelow(7.5f)); // VESC writes refused while above it
    });
    // The Bluetooth VESC write gate (main.cpp vescPatchGate: regenRaised =
    // !atOrBelow(baseline)). A write stores the VESC's live limit, so a VESC at its
    // stored 8.5 A must refuse writes until it has been lowered, and not after.
    test("write gate, VESCs holding -8.5 A in flash: raised while unread and while known at 8.5 A, clear once lowered", [] {
        Rig r;
        r.vMin[0] = r.vMin[1] = -8.5f;
        CHECK(!r.c.atOrBelow(7.5f)); // unread: they may hold anything
        const auto held = mcconf(-8.5f, 30.0f); // the read replies land before the controller's next loop
        r.c.onMcconf(0, held.data(), held.size(), r.now);
        r.c.onMcconf(1, held.data(), held.size(), r.now);
        CHECK(!r.c.atOrBelow(7.5f) && r.c.atOrBelow(8.5f)); // known to hold 8.5 A: above the baseline
        r.run(1000); // the setting at 3 A here: both are sent 3 A and confirm it
        CHECK(r.vMin[0] == -3.0f && r.vMin[1] == -3.0f && r.c.atOrBelow(7.5f)); // a write now stores -3 A
        r.field = 7.5f;
        r.run(1000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.c.atOrBelow(7.5f)); // a write now stores -7.5 A
        Rig d; // the right VESC ignores the frames and keeps its 8.5 A
        d.vMin[1] = -8.5f;
        d.deaf[1] = true;
        d.run(10000);
        CHECK(d.vMin[1] == -8.5f && has(d.lines, "giving-up id=26 readback=8.5"));
        CHECK(!d.c.atOrBelow(7.5f)); // still raised: no write may store it again
    });
    test("raise to 5 A: both VESCs get -5/+30, read back ok", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        CHECK(r.sends[0] == 1 && r.sends[1] == 1);
        CHECK(r.vMin[0] == -5.0f && r.vMin[1] == -5.0f && r.vMax[0] == 30.0f && r.vMax[1] == 30.0f);
        CHECK(has(r.lines, "DBG REGEN set=5.0 id=2 readback=5.0 ok=1"));
        CHECK(has(r.lines, "DBG REGEN set=5.0 id=26 readback=5.0 ok=1"));
        CHECK(r.c.target() == 5.0f && r.field == 5.0f && r.resets == 0);
    });
    test("l_in_current_max is sent back as the VESC holds it (not hard-coded)", [] {
        Rig r;
        r.vMax[1] = 25.0f;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        CHECK(r.vMax[0] == 30.0f && r.vMax[1] == 25.0f);
        CHECK(has(r.lines, "id=26 readback=5.0 ok=1 max=25.0"));
    });
    test("3 -> 5 -> 7.5, then straight back to 3", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        r.field = 7.5f;
        r.run(1000);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f);
        r.field = 3.0f;
        r.run(1000);
        CHECK(r.vMin[0] == -3.0f && r.vMin[1] == -3.0f);
        CHECK(has(r.lines, "DBG REGEN set=3.0 id=26 readback=3.0 ok=1"));
    });
    test("a raise set right after another waits for its read-back, then goes", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.tick();
        r.field = 7.5f;
        r.run(1500);
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f && r.resets == 0);
    });
    test("raise before the VESC settings write has finished: refused, back to 3", [] {
        Rig r;
        r.in.applyDone = false;
        r.boot();
        r.field = 5.0f;
        r.run(200);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.field == 3.0f);
        CHECK(has(r.lines, "DBG REGEN refused set=5.0 why=vesc-apply-pending"));
    });
    test("raise outside DISARM: up to the baseline taken, above it refused; a VESC silent: refused", [] {
        Rig r;
        r.boot();
        r.in.disarmed = false;
        r.field = 5.0f;
        r.run(1000);
        CHECK(r.vMin[0] == -5.0f && r.vMin[1] == -5.0f && r.field == 5.0f && !has(r.lines, "refused"));
        r.field = 7.5f;
        r.run(1000);
        CHECK(r.vMin[0] == -7.5f && r.field == 7.5f && !has(r.lines, "refused"));
        r.field = 8.0f;
        r.run(100);
        CHECK(r.field == 3.0f && has(r.lines, "DBG REGEN refused set=8.0 why=not-disarmed"));
        Rig s;
        s.boot();
        s.silent[1] = true;
        s.field = 5.0f;
        s.run(100);
        CHECK(s.sends[0] == 0 && s.field == 3.0f && has(s.lines, "why=vesc-silent"));
    });
    test("raise with no read-back possible (a VESC never answers GETs): refused after 3 s", [] {
        Rig r;
        r.mute[1] = true;
        r.boot();
        r.field = 5.0f;
        r.run(2900);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.field == 5.0f); // still waiting
        r.run(300);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.field == 3.0f);
        CHECK(has(r.lines, "DBG REGEN refused set=5.0 why=no-readback"));
        const int asked = r.reads[1];
        r.run(4000);
        CHECK(r.reads[1] <= asked + 3); // one burst of 3 per 5 s, not one GET every 500 ms (8)
    });
    test("protection trip (over-voltage fault): both VESCs back to -3 A at once, setting back to 3", [] {
        Rig r;
        r.boot();
        r.field = 7.5f - 2.5f;
        r.run(1000);
        r.field = 7.5f;
        r.run(1000);
        r.in.vin[0] = r.in.vin[1] = 56.9f;
        r.in.iin[0] = r.in.iin[1] = -7.4f;
        r.in.fault[0] = FAULT_CODE_OVER_VOLTAGE;
        const int before0 = r.sends[0], before1 = r.sends[1];
        r.tick();
        CHECK(r.last.send[0].due && r.last.send[1].due); // same tick
        CHECK(r.last.send[0].minA == -3.0f && r.last.send[1].minA == -3.0f && r.last.send[1].maxA == 30.0f);
        CHECK(r.sends[0] == before0 + 1 && r.sends[1] == before1 + 1);
        CHECK(r.field == 3.0f && r.c.target() == 3.0f);
        CHECK(has(r.lines, "regen-trip vin=56.9 iin=-14.8 limit=7.5 why=fault"));
        r.run(1000);
        CHECK(has(r.lines, "DBG REGEN set=3.0 id=2 readback=3.0 ok=1"));
        CHECK(r.c.trips() == 1);
    });
    test("protection trip (voltage jump during regen) at 5 A", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        r.in.iin[0] = r.in.iin[1] = -5.0f;
        r.in.vin[0] = r.in.vin[1] = 53.2f;
        r.run(2000);
        r.in.vin[1] = 55.0f;
        r.tick();
        CHECK(r.last.send[0].due && r.last.send[1].due && r.field == 3.0f);
        CHECK(has(r.lines, "why=rise vmin2s=53.2"));
    });
    // 2026-12-05 11:13:36 on a cold pack: 17.0 A of regen, bus 53.3 -> 54.9 V, the
    // pack still taking the charge. Raised to 8.5 A in the steps the setting allows.
    // 8.5 A was the baseline that day; since 2026-12-08 it is 7.5 A, so these
    // replay the logged stop from a hand-raised 8.5 A and recover to 7.5 A.
    const auto raisedTo85 = [](Rig &r) {
        r.boot();
        for (float a : {5.5f, 8.0f, 8.5f})
        {
            r.field = a;
            r.run(1000);
        }
        r.in.vin[0] = r.in.vin[1] = 53.3f;
        r.run(2500);
    };
    const auto coldStop = [](Rig &r, float perSideA, float peakV) {
        r.in.disarmed = false;
        r.in.iin[0] = r.in.iin[1] = -perSideA;
        r.in.vin[0] = r.in.vin[1] = peakV;
        r.run(300);
        r.in.iin[0] = r.in.iin[1] = 0;
        r.in.vin[0] = r.in.vin[1] = 53.3f;
        r.run(1000);
    };
    test("rise trip at 8.5 A on a cold pack: down to what the resistance allows, not to 3 A", [raisedTo85, coldStop] {
        Rig r;
        raisedTo85(r);
        CHECK(r.c.target() == 8.5f);
        coldStop(r, 8.5f, 54.9f); // 1.6 V at 17 A = 0.094 ohm -> 1.2 V / 0.094 / 2 = 6.3 A
        CHECK(r.c.trips() == 1 && has(r.lines, "why=rise"));
        CHECK(has(r.lines, "regen-soft from=8.5 to=6.3 r=0.094"));
        CHECK(fabsf(r.c.target() - 6.3f) < 0.01f && fabsf(r.field - 6.3f) < 0.01f);
        CHECK(fabsf(r.vMin[0] + 6.3f) < 0.01f && fabsf(r.vMin[1] + 6.3f) < 0.01f);
        r.in.disarmed = true; // stopped, nothing new measured: it stays where it is
        r.run(30000);
        CHECK(fabsf(r.c.target() - 6.3f) < 0.01f);
    });
    test("after a soft fall-back: stops on a warmer pack bring the limit back up in DISARM", [raisedTo85, coldStop] {
        Rig r;
        raisedTo85(r);
        coldStop(r, 8.5f, 54.9f);
        for (int i = 0; i < 4; ++i)
            coldStop(r, 6.3f, 54.1f); // 0.8 V at 12.6 A = 0.063 ohm, as on 12/02
        CHECK(fabsf(r.c.target() - 6.3f) < 0.01f); // not while riding
        // Each stop averages into the estimate: 0.094 -> 0.079 -> 0.071 -> 0.067
        // -> 0.065 ohm. 1.2 V / 0.065 ohm / 2 sides = 9.2 A would be allowed; the
        // climb stops at the 7.5 A baseline, not at the 8.5 A it was hand-raised to.
        // One step: 6.3 + 2.5 = 8.8 A reaches past 7.5 A.
        r.in.disarmed = true;
        r.run(15000);
        CHECK(r.c.target() == 7.5f && r.field == 7.5f && has(r.lines, "regen-recover from=6.3 to=7.5"));
        CHECK(r.vMin[0] == -7.5f && r.vMin[1] == -7.5f);
        r.run(30000); // and it stays there: recovery is over at the baseline
        CHECK(r.c.target() == 7.5f && r.vMin[0] == -7.5f && r.vMin[1] == -7.5f);
    });
    // The same cold pack met at the 7.5 A baseline: 15 A total into the pack.
    const auto atBaseline = [](Rig &r) {
        r.boot();
        for (float a : {5.5f, 7.5f})
        {
            r.field = a;
            r.run(1000);
        }
        r.in.vin[0] = r.in.vin[1] = 53.3f;
        r.run(2500);
    };
    test("cold pack at the 7.5 A baseline: 0.094 ohm stays under the trip; 0.127 ohm trips, drops to 5.5 A, recovers to 7.5 A",
         [atBaseline, coldStop] {
        Rig r;
        atBaseline(r);
        CHECK(r.c.target() == 7.5f);
        // The 17.0 A stop above measured 1.6 V / 17 A = 0.094 ohm. 15 A through
        // 0.094 ohm is 1.4 V: under the 1.5 V RISE rule, so no trip at 7.5 A.
        coldStop(r, 7.5f, 54.7f);
        CHECK(r.c.trips() == 0 && r.c.target() == 7.5f && r.resets == 0);
        // The other trip of 12/05 was 1.6 V at 12.7 A = 0.126 ohm. 15 A through
        // that is 1.9 V: it trips. 1.9 V / 15 A = 0.127 ohm -> 1.2 V / 0.127 ohm
        // / 2 sides = 4.7 A, which is under the 5.5 A soft floor -> 5.5 A.
        Rig c;
        atBaseline(c);
        coldStop(c, 7.5f, 55.2f);
        CHECK(c.c.trips() == 1 && has(c.lines, "why=rise"));
        CHECK(has(c.lines, "regen-soft from=7.5 to=5.5 r=0.127"));
        CHECK(c.c.target() == 5.5f && c.field == 5.5f && c.vMin[0] == -5.5f && c.vMin[1] == -5.5f);
        // Warm again: four stops at 0.7 V and 11 A = 0.064 ohm. The estimate goes
        // 0.127 -> 0.095 -> 0.079 -> 0.072 -> 0.068 ohm; 1.2 V / 0.068 ohm / 2
        // sides = 8.9 A allowed, capped at the 7.5 A baseline. One step:
        // 5.5 + 2.5 = 8.0 A reaches past 7.5 A.
        for (int i = 0; i < 4; ++i)
            coldStop(c, 5.5f, 54.0f);
        CHECK(c.c.target() == 5.5f); // not while riding
        c.in.disarmed = true;
        c.run(15000);
        CHECK(c.c.target() == 7.5f && c.field == 7.5f && has(c.lines, "regen-recover from=5.5 to=7.5"));
        CHECK(c.vMin[0] == -7.5f && c.vMin[1] == -7.5f);
    });
    test("a pack that really refuses charge: soft step first, then 3 A on the next trip; a hand-set limit is left alone",
         [raisedTo85, coldStop] {
        Rig r;
        raisedTo85(r);
        coldStop(r, 8.5f, 56.0f); // 2.7 V: far more than I*R
        CHECK(r.c.target() == 5.5f);
        r.run(2000);
        coldStop(r, 5.5f, 56.0f);
        CHECK(r.c.target() == 3.0f && r.field == 3.0f);
        r.in.disarmed = true;
        r.run(30000);
        CHECK(r.c.target() == 3.0f); // no recovery from a real trip
        Rig h;
        raisedTo85(h);
        coldStop(h, 8.5f, 54.9f);
        h.in.disarmed = true;
        h.field = 3.0f; // someone sets 3 A by hand for a test
        h.run(1000);
        for (int i = 0; i < 4; ++i)
            coldStop(h, 3.0f, 53.7f);
        h.in.disarmed = true;
        h.run(30000);
        CHECK(h.c.target() == 3.0f);
    });
    test("a VESC going silent while raised: fall back; when it's back at -3 A nothing more is sent to it", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        const int rightSends = r.sends[1];
        r.silent[1] = true;
        r.tick();
        CHECK(r.field == 3.0f && has(r.lines, "regen-reset why=vesc-silent id=26 limit=5.0"));
        r.run(500);
        CHECK(r.vMin[0] == -3.0f); // the left one sent back down
        r.reboot(1);
        r.silent[1] = false;
        r.run(500);
        CHECK(has(r.lines, "DBG REGEN read id=26 readback=3.0"));
        CHECK(r.sends[1] == rightSends); // read, found -3 A, nothing to send
    });
    test("a VESC glitch (silent, back still holding -5 A): it's read and sent -3 A", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        r.silent[0] = true;
        r.run(100);
        r.silent[0] = false; // came back without rebooting: still -5
        r.run(1000);
        CHECK(r.vMin[0] == -3.0f && r.vMin[1] == -3.0f && r.field == 3.0f);
    });
    test("periodic read-back shows a reboot nobody noticed: fall back", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        r.reboot(0);
        const auto probe = mcconf(r.vMin[0], 30.0f); // the 30 s probe cycle's GET_MCCONF
        r.c.onMcconf(0, probe.data(), probe.size(), r.now);
        r.run(1000);
        CHECK(has(r.lines, "regen-reset why=readback id=2 readback=3.0 expected=5.0"));
        CHECK(r.field == 3.0f && r.vMin[1] == -3.0f);
    });
    test("Teensy rebooted mid-test (VESCs still at -5 A): found on the boot read, sent -3 A", [] {
        Rig r;
        r.vMin[0] = r.vMin[1] = -5.0f;
        r.boot();
        r.run(1000);
        CHECK(has(r.lines, "DBG REGEN read id=2 readback=5.0"));
        CHECK(r.vMin[0] == -3.0f && r.vMin[1] == -3.0f);
        CHECK(has(r.lines, "DBG REGEN set=3.0 id=26 readback=3.0 ok=1"));
    });
    test("a VESC ignoring the frame: ok=0 and fall back; re-sending stops after 3 failures", [] {
        Rig r;
        r.boot();
        r.deaf[1] = true;
        r.field = 5.0f;
        r.run(1000);
        CHECK(has(r.lines, "DBG REGEN set=5.0 id=26 readback=3.0 ok=0"));
        CHECK(r.field == 3.0f && r.vMin[0] == -3.0f);
        Rig s;
        s.vMin[1] = -5.0f; // holds -5 and won't take -3
        s.deaf[1] = true;
        s.boot();
        s.run(10000);
        CHECK(s.sends[1] == MaxVerifyFailures && has(s.lines, "giving-up id=26"));
    });
    test("lowering is never refused, even before the settings write or outside DISARM", [] {
        Rig r;
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        r.in.applyDone = false;
        r.in.disarmed = false;
        r.field = 3.0f;
        r.run(1000);
        CHECK(r.vMin[0] == -3.0f && r.vMin[1] == -3.0f && !has(r.lines, "refused"));
    });
    test("DBG BATT: limit, read-backs, per-side peak regen and peak voltage, then cleared", [] {
        Rig r;
        r.boot();
        r.in.vin[0] = 53.1f;
        r.in.vin[1] = 53.4f;
        r.in.iin[0] = -2.9f;
        r.in.iin[1] = -1.0f;
        r.tick();
        r.in.iin[1] = -3.1f;
        r.tick();
        r.in.iin[0] = 4.0f;
        r.in.iin[1] = 4.0f;
        r.tick();
        char line[220];
        r.c.statusLine(line, sizeof(line), r.now);
        const std::string s = line;
        CHECK(s.find("lim=3.0 rbL=3.0 rbR=3.0 iinMinL=-2.9 iinMinR=-3.1 vinMaxL=53.1 vinMaxR=53.4") != std::string::npos);
        r.in.iin[0] = r.in.iin[1] = 0;
        r.tick();
        r.c.statusLine(line, sizeof(line), r.now);
        CHECK(std::string(line).find("iinMinL=0.0 iinMinR=0.0") != std::string::npos);
    });
}

int main()
{
    encoding();
    trips();
    controller();
    std::cout << "TOTAL " << passed + failed << " / PASS " << passed << " / FAIL " << failed << '\n';
    return failed ? 1 : 0;
}
