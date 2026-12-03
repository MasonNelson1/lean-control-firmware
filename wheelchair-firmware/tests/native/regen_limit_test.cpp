// Battery regen limit (src/regen_limit.h): the CAN payload against VESC 6.06's
// decoder, reading l_in_current_min/max out of a real GET_MCCONF reply, trip
// detection, the voltage curve and the resting-voltage estimate, and the
// controller against a simulated pair of VESCs: power-on with the baseline
// stored or not, a full pack, a trip and its hold, a VESC rebooting mid-ride,
// a Bluetooth VESC write, read-back verification and every fall-back.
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
    test("a jump of more than 2.0 V during regen trips; the same jump without regen doesn't", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 3000; t += 10) CHECK(d.update(t, 53.0f, -8.0f, false) == Trip::None);
        CHECK(d.update(t, 54.3f, -8.0f, false) == Trip::None); // 1.3 V: the I*R rise of a hard stop at 8.5 A (2026-12-01)
        CHECK(d.update(t += 10, 54.9f, -8.0f, false) == Trip::None); // 1.9 V
        CHECK(d.update(t += 10, 55.2f, -8.0f, false) == Trip::Rise);
        TripDetector idle;
        for (t = 1000; t < 3000; t += 10) idle.update(t, 53.0f, 2.0f, false);
        CHECK(idle.update(t, 55.2f, 2.0f, false) == Trip::None); // accelerating, not charging
    });
    test("regen that ended 300 ms ago still counts (voltage samples lag)", [] {
        TripDetector d;
        uint32_t t = 1000;
        for (; t < 2000; t += 10) d.update(t, 53.0f, -6.0f, false);
        CHECK(d.update(t + 250, 55.2f, 0.0f, false) == Trip::Rise);
        TripDetector late;
        for (t = 1000; t < 2000; t += 10) late.update(t, 53.0f, -6.0f, false);
        CHECK(late.update(t + 400, 55.2f, 0.0f, false) == Trip::None);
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
    test("a rise needs meaningful regen: 2.5 V up at -1.5 A doesn't trip, at -2.5 A it does", [] {
        TripDetector weak, hard;
        uint32_t t = 1000;
        for (; t < 3000; t += 10)
        {
            weak.update(t, 53.0f, -1.5f, false);
            hard.update(t, 53.0f, -2.5f, false);
        }
        CHECK(weak.update(t, 55.5f, -1.5f, false) == Trip::None);
        CHECK(hard.update(t, 55.5f, -2.5f, false) == Trip::Rise);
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

static void curve()
{
    test("voltage curve: 8.5 A up to 53.5 V at rest, 3 A from 54.35 V, half-amp steps between", [] {
        const float cap = BaselineA;
        const auto at = [cap](float v) { return fminf(cap, curveLimit(v)); };
        CHECK(at(52.0f) == 8.5f && at(53.3f) == 8.5f && at(53.4f) == 8.5f && at(53.5f) == 8.5f);
        CHECK(at(53.6f) == 8.0f && at(53.7f) == 7.0f && at(53.8f) == 6.5f && at(53.9f) == 6.0f);
        CHECK(at(54.0f) == 5.0f && at(54.1f) == 4.5f && at(54.2f) == 4.0f && at(54.3f) == 3.0f);
        CHECK(at(54.35f) == 3.0f && at(55.0f) == 3.0f && at(58.2f) == 3.0f); // never under the fallback
        for (float v = 50.0f; v < 59.0f; v += 0.01f) // falls as the pack fills, never rises
            CHECK(curveLimit(v + 0.01f) <= curveLimit(v));
    });
    test("voltage curve: the setting can lift the top to 10 A, where the pack has room", [] {
        CHECK(curveLimit(53.3f) == 10.0f && curveLimit(53.4f) == 9.0f && curveLimit(50.0f) == 10.0f);
        CHECK(fminf(10.0f, curveLimit(53.6f)) == 8.0f); // not at 53.6 V, whatever the setting says
    });
    test("resting voltage: taken at once at power-on, kept while riding, 2 s after the current stops", [] {
        RestVoltage r;
        CHECK(!r.known() && r.volts() == 0.0f);
        r.update(1000, 53.3f, 0.0f, false); // current not known yet
        CHECK(!r.known());
        r.update(1010, 0.0f, 0.0f, true); // no voltage yet
        CHECK(!r.known());
        r.update(1020, 53.3f, 0.2f, true);
        CHECK(r.known() && r.volts() == 53.3f);
        uint32_t t = 1030;
        for (; t < 6000; t += 10) r.update(t, 49.5f, 40.0f, true); // accelerating: the sag is not the pack
        CHECK(r.volts() == 53.3f);
        for (; t < 8000; t += 10) r.update(t, 54.6f, -17.0f, true); // braking: nor is the charge rise
        CHECK(r.volts() == 53.3f);
        for (; t < 9990; t += 10) r.update(t, 53.9f, 0.0f, true); // stopped, not yet 2 s
        CHECK(r.volts() == 53.3f);
        for (; t < 40000; t += 10) r.update(t, 53.1f, 0.0f, true); // rested: follows, slowly
        CHECK(fabsf(r.volts() - 53.1f) < 0.01f);
        for (; t < 41000; t += 10) r.update(t, 52.9f, 0.0f, true);
        CHECK(r.volts() < 53.1f && r.volts() > 53.05f); // 1 s of a 5 s filter
    });
    test("resting voltage: a current reading lost mid-ride counts as riding", [] {
        RestVoltage r;
        r.update(1000, 53.3f, 0.0f, true);
        for (uint32_t t = 1010; t < 3000; t += 10) r.update(t, 55.0f, 0.0f, false);
        for (uint32_t t = 3000; t < 4900; t += 10) r.update(t, 55.0f, 0.0f, true); // back, not yet settled
        CHECK(r.volts() == 53.3f);
    });
}

// Two simulated VESCs (ids 2 and 26) behind the controller: they apply limits
// frames, answer GET_MCCONF 20 ms after being asked, and can be silenced,
// rebooted (back to what their flash holds) or told to ignore the frame. The
// pack rests at 53.3 V (mid-charge, as on 2026-12-01) unless a test says otherwise.
struct Rig
{
    Controller c;
    Inputs in;
    uint32_t now = 1000;
    float field = 8.5f; // the setting, as main.cpp passes it and sets it
    float flash[2] = {-3.0f, -3.0f};
    float vMin[2] = {-3.0f, -3.0f}, vMax[2] = {30.0f, 30.0f};
    // silent: no status frames, no replies, frames lost. deaf: ignores limits
    // frames. mute: never answers a GET.
    bool silent[2] = {false, false}, deaf[2] = {false, false}, mute[2] = {false, false};
    int reply[2] = {-1, -1}; // ms when a pending GET_MCCONF answers
    std::vector<std::string> lines;
    int sends[2] = {0, 0}, reads[2] = {0, 0}, fieldSets = 0;
    Output last;

    explicit Rig(float stored = -3.0f)
    {
        flash[0] = flash[1] = vMin[0] = vMin[1] = stored;
        in.ids[0] = 2;
        in.ids[1] = 26;
        in.disarmed = true;
        in.vescWriteIdle = true;
        volts(53.3f);
    }
    void volts(float v) { in.vin[0] = in.vin[1] = v; }
    void amps(float perSide) { in.iin[0] = in.iin[1] = perSide; }
    void tick(uint32_t dt = 10)
    {
        now += dt;
        Inputs i = in;
        for (int k = 0; k < 2; ++k)
        {
            if (reply[k] >= 0 && now >= static_cast<uint32_t>(reply[k]))
            {
                reply[k] = -1;
                if (!silent[k] && !mute[k])
                {
                    const auto r = mcconf(vMin[k], vMax[k]);
                    c.onMcconf(k, r.data(), r.size(), now);
                }
            }
            i.fresh[k] = i.iinKnown[k] = !silent[k];
            if (silent[k]) i.vin[k] = i.iin[k] = 0;
        }
        i.nowMs = now;
        i.requestedA = field;
        last = c.update(i);
        for (int k = 0; k < 2; ++k)
            if (last.send[k].due)
            {
                ++sends[k];
                uint8_t b[8];
                encodeLimitsIn(last.send[k].minA, last.send[k].maxA, b);
                if (!silent[k] && !deaf[k])
                {
                    vMin[k] = vescDecode(b);
                    vMax[k] = vescDecode(b + 4);
                }
            }
        if (last.read >= 0)
        {
            ++reads[last.read];
            reply[last.read] = now + 20;
        }
        if (last.setField)
        {
            field = last.fieldA;
            ++fieldSets;
        }
        while (c.hasLine())
        {
            lines.push_back(c.line());
            c.popLine();
        }
    }
    void run(uint32_t ms) { for (uint32_t end = now + ms; now < end;) tick(); }
    void boot() { run(1000); }
    void reboot(int k) { vMin[k] = flash[k]; }
    bool both(float a) const { return vMin[0] == -a && vMin[1] == -a; }
    std::string batt()
    {
        char line[280];
        c.statusLine(line, sizeof(line), now);
        return line;
    }
};

static bool in(const std::string &text, const std::string &part) { return text.find(part) != std::string::npos; }

static void controller()
{
    test("boot, VESC flash at 3 A, mid-charge pack: both read, then raised to 8.5 A, and it says so", [] {
        Rig r(-3.0f);
        r.boot();
        CHECK(r.reads[0] >= 1 && r.reads[1] >= 1 && r.sends[0] == 1 && r.sends[1] == 1);
        CHECK(r.both(8.5f) && r.vMax[0] == 30.0f && r.vMax[1] == 30.0f);
        CHECK(has(r.lines, "DBG REGEN read id=2 readback=3.0 max=30.0"));
        CHECK(has(r.lines, "regen-correct id=2 found=3.0 to=8.5") && has(r.lines, "regen-correct id=26 found=3.0 to=8.5"));
        CHECK(has(r.lines, "DBG REGEN set=8.5 id=2 readback=8.5 ok=1") && has(r.lines, "DBG REGEN set=8.5 id=26 readback=8.5 ok=1"));
        CHECK(r.c.target() == 8.5f && r.c.confirmed() && r.field == 8.5f && r.fieldSets == 0);
        CHECK(!has(r.lines, "regen-limit")); // the limit in force never changed
        CHECK(in(r.batt(), "lim=8.5 rbL=8.5 rbR=8.5") && in(r.batt(), "ok=1 why=base wait=- fndL=3.0 fndR=3.0"));
    });
    test("boot, VESC flash at 8.5 A: read, confirmed, nothing sent", [] {
        Rig r(-8.5f);
        r.boot();
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.both(8.5f) && r.c.confirmed());
        CHECK(!has(r.lines, "regen-correct") && !has(r.lines, "regen-limit"));
        CHECK(in(r.batt(), "ok=1 why=base wait=- fndL=8.5 fndR=8.5"));
    });
    test("boot with the flash at 8.5 A and no read-back ever: nothing is sent, the VESCs keep 8.5 A, ok=0 says so", [] {
        Rig r(-8.5f);
        r.mute[0] = r.mute[1] = true;
        r.run(20000);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.both(8.5f) && !r.c.confirmed());
        CHECK(in(r.batt(), "lim=8.5 rbL=-1.0 rbR=-1.0") && in(r.batt(), "ok=0 why=base") && in(r.batt(), "fndL=-1.0 fndR=-1.0"));
    });
    test("nothing is sent before the pack voltage is known", [] {
        Rig r(-3.0f);
        r.volts(0.0f);
        r.run(3000);
        CHECK(r.reads[0] >= 1 && r.sends[0] == 0 && r.sends[1] == 0 && r.both(3.0f));
        CHECK(in(r.batt(), "curve=-1.0 vrest=0.00 ok=0 why=no-voltage wait=no-voltage"));
        r.volts(53.3f);
        r.run(1000);
        CHECK(r.both(8.5f) && r.c.confirmed());
    });
    test("the raise to the baseline does not need DISARM (the chair may power up in another mode)", [] {
        Rig r(-3.0f);
        r.in.disarmed = false;
        r.boot();
        CHECK(r.both(8.5f) && r.c.confirmed());
    });
    test("full pack at power-on (56.0 V), flash at 8.5 A: both lowered to 3 A at once, why=voltage", [] {
        Rig r(-8.5f);
        r.volts(56.0f);
        r.boot();
        CHECK(r.both(3.0f) && r.c.target() == 3.0f && r.c.confirmed() && r.field == 8.5f && r.fieldSets == 0);
        CHECK(has(r.lines, "regen-limit lim=3.0 was=8.5 base=8.5 why=voltage set=8.5 vrest=56.00"));
        CHECK(in(r.batt(), "lim=3.0") && in(r.batt(), "set=8.5 curve=3.0 vrest=56.00 ok=1 why=voltage wait=- fndL=8.5 fndR=8.5"));
    });
    test("full pack, flash at 3 A: already there, nothing sent", [] {
        Rig r(-3.0f);
        r.volts(55.2f);
        r.boot();
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.c.target() == 3.0f && r.c.confirmed());
    });
    test("as the pack is ridden down the limit follows, at rest, at most every 10 s", [] {
        Rig r(-8.5f);
        r.volts(54.0f);
        r.boot();
        CHECK(r.both(5.0f) && has(r.lines, "regen-limit lim=5.0 was=8.5"));
        r.volts(53.85f); // the curve gives 6.0 A here; coming up, 5.5 A (0.1 V of hysteresis)
        r.run(40000);
        CHECK(r.c.target() == 5.5f && r.both(5.5f) && has(r.lines, "regen-limit lim=5.5 was=5.0 base=8.5 why=voltage"));
        r.volts(53.3f);
        const uint32_t start = r.now;
        std::vector<uint32_t> raisedAt;
        float lastTarget = r.c.target();
        while (r.now < start + 60000)
        {
            r.tick();
            if (r.c.target() > lastTarget) raisedAt.push_back(r.now);
            CHECK(r.c.target() >= lastTarget); // only up: the pack is only getting emptier
            lastTarget = r.c.target();
        }
        CHECK(r.c.target() == 8.5f && r.both(8.5f) && r.c.confirmed() && raisedAt.size() >= 2);
        for (size_t k = 1; k < raisedAt.size(); ++k) CHECK(raisedAt[k] - raisedAt[k - 1] >= 10000);
        CHECK(in(r.batt(), "why=base wait=-"));
    });
    test("the limit comes down at once when a rest shows the pack fuller than thought (after a charge)", [] {
        Rig r(-8.5f);
        r.boot();
        r.volts(54.2f);
        r.run(20000);
        CHECK(r.c.target() <= 4.5f && r.vMin[0] == -r.c.target() && r.vMin[1] == -r.c.target());
        CHECK(has(r.lines, "regen-limit lim=8.0 was=8.5 base=8.5 why=voltage")); // first step down, within the first second
    });
    test("a trip (over-voltage fault): both VESCs to 3 A at once, the setting to 3 A, and it STAYS there", [] {
        Rig r(-8.5f);
        r.boot();
        r.volts(56.9f);
        r.amps(-7.4f);
        r.in.fault[0] = FAULT_CODE_OVER_VOLTAGE;
        r.tick();
        CHECK(r.last.send[0].due && r.last.send[1].due); // same tick
        CHECK(r.last.send[0].minA == -3.0f && r.last.send[1].minA == -3.0f && r.last.send[1].maxA == 30.0f);
        CHECK(r.field == 3.0f && r.fieldSets == 1 && r.c.target() == 3.0f && r.c.tripHold() && r.c.trips() == 1);
        CHECK(has(r.lines, "regen-trip vin=56.9 iin=-14.8 limit=8.5 why=fault"));
        CHECK(has(r.lines, "regen-limit lim=3.0 was=8.5 base=8.5 why=trip"));
        // The stop ends, the pack rests at mid-charge, minutes pass: still 3 A.
        r.in.fault[0] = 0;
        r.amps(0.0f);
        r.volts(53.3f);
        r.run(120000);
        CHECK(r.both(3.0f) && r.c.target() == 3.0f && r.field == 3.0f && r.c.confirmed());
        CHECK(has(r.lines, "DBG REGEN set=3.0 id=2 readback=3.0 ok=1"));
        CHECK(in(r.batt(), "lim=3.0") && in(r.batt(), "set=3.0 curve=10.0") && in(r.batt(), "ok=1 why=trip wait=-"));
        // A VESC rebooting (flash 8.5 A) does not undo it either.
        r.silent[1] = true;
        r.run(1500);
        r.reboot(1);
        r.silent[1] = false;
        r.run(2000);
        CHECK(r.both(3.0f) && has(r.lines, "regen-correct id=26 found=8.5 to=3.0"));
        // A deliberate raise does: 3 -> 5.5 -> 8 -> 8.5, in DISARM.
        r.field = 5.5f;
        r.run(2000);
        CHECK(r.both(5.5f) && !r.c.tripHold() && in(r.batt(), "why=setting"));
        r.field = 8.0f;
        r.run(2000);
        r.field = 8.5f;
        r.run(2000);
        CHECK(r.both(8.5f) && r.c.confirmed() && in(r.batt(), "why=base") && r.fieldSets == 1);
    });
    test("a trip (voltage jump during regen) at the baseline", [] {
        Rig r(-8.5f);
        r.boot();
        r.amps(-8.5f);
        r.volts(54.5f); // I*R: 1.2 V over rest, an ordinary hard stop
        r.run(1500);
        CHECK(r.c.trips() == 0 && r.both(8.5f));
        r.in.vin[1] = 55.6f; // the pack stopped taking it
        r.tick();
        CHECK(r.last.send[0].due && r.last.send[1].due && r.field == 3.0f && r.c.target() == 3.0f);
        CHECK(has(r.lines, "why=rise vmin2s=53.3"));
    });
    test("VESC reboots mid-ride, flash at 8.5 A: read again, nothing sent, the other VESC untouched", [] {
        Rig r(-8.5f);
        r.boot();
        r.in.disarmed = false;
        r.amps(-6.0f); // braking while it happens
        r.silent[1] = true;
        r.run(1500);
        CHECK(has(r.lines, "DBG REGEN unknown id=26 why=vesc-silent held=8.5") && !r.c.confirmed());
        r.reboot(1);
        r.silent[1] = false;
        r.run(2000);
        CHECK(r.sends[0] == 0 && r.sends[1] == 0 && r.both(8.5f) && r.c.confirmed() && r.c.target() == 8.5f);
        CHECK(!has(r.lines, "regen-limit") && !has(r.lines, "regen-correct") && r.fieldSets == 0);
    });
    test("VESC reboots mid-stop, flash still 3 A: the other drops to 3 A at once, both back at 8.5 A by themselves", [] {
        Rig r(-3.0f);
        r.boot();
        CHECK(r.both(8.5f));
        r.in.disarmed = false;
        r.amps(-8.0f);
        r.silent[1] = true;
        r.run(1500);
        r.reboot(1);
        r.silent[1] = false;
        r.run(300);
        CHECK(has(r.lines, "DBG REGEN read id=26 readback=3.0"));
        CHECK(has(r.lines, "regen-limit lim=3.0 was=8.5 base=8.5 why=vesc-low/braking"));
        CHECK(r.both(3.0f) && r.c.target() == 3.0f && r.field == 8.5f); // both wheels brake alike; the setting is untouched
        CHECK(in(r.batt(), "why=vesc-low wait=braking"));
        r.run(5000); // still braking: no raise, however long
        CHECK(r.both(3.0f));
        r.amps(0.0f); // the stop is over
        r.run(900);
        CHECK(r.both(3.0f)); // not within the first second
        r.run(12000);
        CHECK(r.both(8.5f) && r.c.confirmed() && r.c.target() == 8.5f && r.fieldSets == 0);
        CHECK(has(r.lines, "regen-limit lim=8.5 was=3.0 base=8.5 why=restored") && in(r.batt(), "why=base wait=-"));
    });
    test("VESC reboots at rest, flash still 3 A: it alone is raised again, the limit never moves", [] {
        Rig r(-3.0f);
        r.boot();
        const int left = r.sends[0], right = r.sends[1];
        r.silent[1] = true;
        r.run(1500);
        r.reboot(1);
        r.silent[1] = false;
        r.run(3000);
        CHECK(r.both(8.5f) && r.sends[0] == left && r.sends[1] == right + 1 && !has(r.lines, "regen-limit"));
        CHECK(in(r.batt(), "fndL=3.0 fndR=3.0"));
    });
    test("a VESC glitch (silent, back without rebooting): read, still at the limit, nothing sent", [] {
        Rig r(-3.0f);
        r.boot();
        const int left = r.sends[0];
        r.silent[0] = true;
        r.run(700);
        r.silent[0] = false; // still holds 8.5 A in RAM
        r.run(2000);
        CHECK(r.both(8.5f) && r.sends[0] == left && r.c.confirmed());
    });
    test("a vesc_set write at the baseline: nothing sent while it runs; the VESC is read again afterwards", [] {
        Rig r(-3.0f);
        r.boot();
        const int sends = r.sends[1], reads = r.reads[1];
        r.in.vescWriteIdle = false; // vesc_set.py set l_in_current_min=-8.5: SET_MCCONF with -8.5 in it
        r.run(4000);
        r.flash[1] = r.vMin[1] = -8.5f;
        CHECK(r.reads[1] == reads && r.sends[1] == sends);
        r.in.vescWriteIdle = true;
        r.c.invalidate(1);
        r.run(1000);
        CHECK(r.reads[1] == reads + 1 && r.sends[1] == sends && r.both(8.5f) && r.c.confirmed());
        CHECK(in(r.batt(), "fndL=3.0 fndR=8.5")); // what the write left on that VESC
    });
    test("a vesc_set write on a full pack: the VESC comes out holding 8.5 A and is put back to the limit in force", [] {
        Rig r(-8.5f);
        r.volts(56.0f);
        r.boot();
        CHECK(r.both(3.0f));
        r.in.vescWriteIdle = false;
        r.run(500);
        r.vMin[0] = -8.5f; // SET_MCCONF always carries the baseline (vesc_patch.h pinRegen)
        r.run(3000);
        CHECK(r.sends[0] == 1 && r.vMin[0] == -8.5f); // nothing sent while the write runs
        r.in.vescWriteIdle = true;
        r.c.invalidate(0);
        r.run(1000);
        CHECK(r.both(3.0f) && r.sends[0] == 2 && r.c.confirmed());
    });
    test("a send waiting for its read-back when a vesc_set write starts is not counted as unanswered", [] {
        Rig r(-3.0f);
        r.run(60); // both read; the raise frames go out, read-backs due in 250 ms
        CHECK(r.sends[0] == 1 && r.sends[1] == 1);
        r.in.vescWriteIdle = false;
        r.run(8000);
        CHECK(!has(r.lines, "ok=0"));
        r.in.vescWriteIdle = true;
        r.run(1000);
        CHECK(r.c.confirmed() && r.c.target() == 8.5f && !has(r.lines, "ok=0"));
    });
    test("lowering the setting goes through anywhere; raising it only in DISARM", [] {
        Rig r(-8.5f);
        r.boot();
        r.in.disarmed = false;
        r.field = 5.0f;
        r.run(1000);
        CHECK(r.both(5.0f) && has(r.lines, "DBG REGEN setting=5.0 was=8.5") && in(r.batt(), "why=setting"));
        CHECK(has(r.lines, "regen-limit lim=5.0 was=8.5 base=8.5 why=setting"));
        r.field = 7.5f;
        r.run(200);
        CHECK(r.field == 5.0f && r.fieldSets == 1 && r.both(5.0f) && has(r.lines, "DBG REGEN refused set=7.5 why=not-disarmed"));
        r.in.disarmed = true;
        r.field = 7.5f;
        r.run(1000);
        CHECK(r.both(7.5f) && r.field == 7.5f);
    });
    test("a raised setting waits for the end of a stop (the safety brake can be braking in DISARM)", [] {
        Rig r(-8.5f);
        r.boot();
        r.field = 5.0f;
        r.run(1000);
        r.amps(-4.0f);
        r.field = 7.5f;
        r.run(3000);
        CHECK(r.both(5.0f) && r.field == 7.5f && in(r.batt(), "lim=5.0") && in(r.batt(), "wait=braking"));
        r.amps(0.0f);
        r.run(2000);
        CHECK(r.both(7.5f));
    });
    test("the setting at 10 A: as far as the pack voltage allows, no further", [] {
        Rig r(-8.5f);
        r.boot();
        r.field = 10.0f;
        r.run(2000);
        CHECK(r.both(9.0f) && in(r.batt(), "lim=9.0") && in(r.batt(), "set=10.0 curve=10.0") && in(r.batt(), "why=voltage"));
        r.volts(53.1f);
        r.run(40000);
        CHECK(r.both(10.0f) && in(r.batt(), "why=setting"));
    });
    test("l_in_current_max is sent back as the VESC holds it (not hard-coded)", [] {
        Rig r(-3.0f);
        r.vMax[1] = 25.0f;
        r.boot();
        CHECK(r.vMax[0] == 30.0f && r.vMax[1] == 25.0f && has(r.lines, "id=26 readback=8.5 ok=1 max=25.0"));
    });
    test("a VESC that ignores the raise: ok=0, both wait at 3 A, retried 10 s apart, given up after 3", [] {
        Rig r(-3.0f);
        r.deaf[1] = true;
        r.boot();
        CHECK(has(r.lines, "DBG REGEN set=8.5 id=26 readback=3.0 ok=0"));
        CHECK(has(r.lines, "regen-limit lim=3.0 was=8.5 base=8.5 why=verify-failed/readback"));
        CHECK(r.both(3.0f) && r.field == 8.5f && r.sends[1] == 1);
        r.run(9000);
        CHECK(r.sends[1] == 1); // not before the gap
        r.run(30000);
        CHECK(r.sends[1] == MaxVerifyFailures && has(r.lines, "giving-up id=26") && r.both(3.0f));
        r.run(60000);
        CHECK(r.sends[1] == MaxVerifyFailures && in(r.batt(), "lim=3.0") && in(r.batt(), "why=verify-failed wait=vesc-gave-up"));
        // It starts listening again; raising the setting gives it another try.
        r.deaf[1] = false;
        r.field = 10.0f;
        r.run(2000);
        CHECK(r.both(9.0f) && r.c.confirmed());
    });
    test("a VESC that stops answering read-backs after a send: both to 3 A, not asked every 500 ms forever", [] {
        Rig r(-8.5f);
        r.boot();
        r.field = 5.0f;
        r.tick();
        r.mute[1] = true;
        r.run(3000);
        CHECK(has(r.lines, "DBG REGEN set=5.0 id=26 readback=nan ok=0 why=no-reply"));
        CHECK(has(r.lines, "regen-limit lim=3.0 was=5.0 base=8.5 why=no-readback/no-reply") && r.vMin[0] == -3.0f);
        const int asked = r.reads[1];
        r.run(4000);
        CHECK(r.reads[1] <= asked + 3); // one burst of 3 per 5 s
        r.mute[1] = false;
        r.run(20000);
        CHECK(r.both(5.0f) && r.c.confirmed());
    });
    test("periodic read-back shows a reboot nobody noticed (flash 3 A): corrected, and it says so", [] {
        Rig r(-3.0f);
        r.boot();
        r.reboot(0);
        const auto probe = mcconf(r.vMin[0], 30.0f); // the 30 s probe cycle's GET_MCCONF
        CHECK(!r.c.onMcconf(0, probe.data(), probe.size(), r.now)); // not a read the controller asked for
        r.run(1000);
        CHECK(has(r.lines, "regen-reset why=readback id=2 readback=3.0 expected=8.5"));
        CHECK(has(r.lines, "regen-correct id=2 found=3.0 to=8.5") && r.both(8.5f) && r.c.confirmed());
    });
    test("Teensy rebooted alone with the VESCs at -10 A from a test: found on the boot read, lowered to 8.5 A", [] {
        Rig r(-3.0f);
        r.vMin[0] = r.vMin[1] = -10.0f;
        r.boot();
        CHECK(has(r.lines, "DBG REGEN read id=2 readback=10.0") && has(r.lines, "regen-correct id=26 found=10.0 to=8.5"));
        CHECK(r.both(8.5f) && r.c.confirmed());
    });
    test("a VESC that will not take a lower limit: re-sending stops after 3 failures", [] {
        Rig r(-8.5f);
        r.volts(56.0f); // full pack: 3 A wanted
        r.deaf[1] = true;
        r.run(20000);
        CHECK(r.sends[1] == MaxVerifyFailures && has(r.lines, "giving-up id=26") && r.vMin[0] == -3.0f);
        CHECK(in(r.batt(), "ok=0"));
    });
    test("the read-back the controller asked for is reported as its own (main.cpp skips the config dump)", [] {
        Rig r(-8.5f);
        r.tick(); // asks the left VESC
        CHECK(r.last.read == 0);
        const auto reply = mcconf(-8.5f, 30.0f);
        CHECK(r.c.onMcconf(0, reply.data(), reply.size(), r.now + 20));
        CHECK(!r.c.onMcconf(0, reply.data(), reply.size(), r.now + 30)); // an unasked one right after
    });
    test("DBG BATT: limit, read-backs, per-side peak regen and peak voltage, then cleared; the new fields at the end", [] {
        Rig r(-8.5f);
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
        const std::string s = r.batt();
        CHECK(in(s, "lim=8.5 rbL=8.5 rbR=8.5 iinMinL=-2.9 iinMinR=-3.1 vinMaxL=53.3 vinMaxR=53.4 vmin2s=53.3 trips=0 "
                    "base=8.5 set=8.5 curve=10.0 vrest=53.30 ok=1 why=base wait=- fndL=8.5 fndR=8.5\n"));
        CHECK(s.size() < 200);
        r.in.iin[0] = r.in.iin[1] = 0;
        r.tick();
        CHECK(in(r.batt(), "iinMinL=0.0 iinMinR=0.0"));
    });
}

int main()
{
    encoding();
    trips();
    curve();
    controller();
    std::cout << "TOTAL " << passed + failed << " / PASS " << passed << " / FAIL " << failed << '\n';
    return failed ? 1 : 0;
}
