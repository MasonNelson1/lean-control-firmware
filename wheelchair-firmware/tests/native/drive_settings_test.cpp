// g++ -std=c++17 -Wall -Wextra -Werror -I tests/native/config_stubs -I src tests/native/drive_settings_test.cpp src/config/DriveSettings.cpp src/config/Registry.cpp src/config/Persistence.cpp src/config/Protocol.cpp -o .pio/drive_settings_test.exe
#include "config/DriveSettings.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace config;
static int passed = 0, failed = 0;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(#condition); } while (false)
static void test(const std::string &name, const std::function<void()> &body) {
    try { body(); ++passed; std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &error) { ++failed; std::cout << "FAIL " << name << " -- " << error.what() << '\n'; }
}
static Status request(Command command, uint16_t id, const uint8_t *value = nullptr, size_t size = 0) {
    uint8_t data[MaxRequestSize], response[MaxResponseSize];
    Writer out(data, sizeof(data));
    out.put(RequestTag); out.put(ProtocolVersion); out.put(uint8_t{1}); out.put(static_cast<uint8_t>(command));
    out.put(id);
    if (size) out.bytes(value, size);
    out.put(crc16(data, out.size()));
    CHECK(settings::protocol.queue(data, out.size()));
    CHECK(settings::protocol.reply(response, true) >= 8);
    return static_cast<Status>(response[4]);
}
int main() {
    settings::persistence.load();
    for (const auto *field = settings::registry().fields(); field; field = field->next()) {
        const std::string name = std::to_string(field->id) + " " + field->info.name;
        test("actual declaration round trip / " + name, [&] {
            uint8_t raw[MaxValueSize]; Writer out(raw, sizeof(raw)); field->value(out);
            CHECK(out.good() && out.size() == field->width());
            CHECK(settings::registry().find(field->id)->update(raw, out.size()));
        });
        test("actual declaration fits discovery packet / " + name, [&] {
            uint16_t index = 0;
            while (settings::registry().fieldAt(index) != field) ++index;
            CHECK(request(Command::Describe, index) == Status::Ok);
            CHECK(field->info.name[0] && field->info.description[0]);
        });
    }
    for (const auto *group = settings::registry().groups(); group; group = group->next()) {
        test("actual group resolves parent / " + std::string(group->name), [&] {
            CHECK(group->id && group->name[0]);
            if (group->parent) CHECK(settings::registry().findGroup(group->parent->id) == group->parent);
        });
    }
    test("actual field IDs are unique and nonzero", [] {
        std::set<uint16_t> ids;
        for (auto *f = settings::registry().fields(); f; f = f->next()) CHECK(f->id && ids.insert(f->id).second);
    });
    test("every exported declaration is discoverable under its own ID", [] {
        const std::vector<const Field *> exported = {
            &settings::defaultMode, &settings::deadband,
            &settings::frontGain, &settings::rearGain, &settings::leftGain, &settings::rightGain,
            &settings::leanForewardBackResponse, &settings::leanSideToSideResponse, &settings::assistResponse, &settings::leanTurnMix,
            &settings::assistMaxBoostAmps, &settings::assistSlowdownRPM, &settings::assistSlowdownBoostFraction,
            &settings::controllerTimeout,
            &settings::controlPeriod, &settings::calibrationSamples, &settings::defaultFloor,
            &settings::leftVesc, &settings::rightVesc, &settings::wheelCircumference,
            &settings::normalPid.lowTau, &settings::normalPid.highTau, &settings::normalPid.ki,
            &settings::normalPid.kd, &settings::normalPid.filter, &settings::normalPid.maxJerk,
            &settings::transitionPid.lowTau, &settings::transitionPid.highTau, &settings::transitionPid.ki,
            &settings::transitionPid.kd, &settings::transitionPid.filter, &settings::transitionPid.maxJerk,
            &settings::sensorLayout, &settings::cornerDeadzone,
            &settings::reachForward, &settings::reachBack, &settings::reachLeft, &settings::reachRight, &settings::passiveMargin,
            &settings::brakeLeanComp, &settings::brakeTurnFade, &settings::brakeLeanThreshold,
            &settings::emptyPlateF, &settings::emptyPlateB, &settings::emptyPlateL, &settings::emptyPlateR,
            &settings::cornerGainF, &settings::cornerGainB, &settings::cornerGainL, &settings::cornerGainR,
            &settings::benchTest, &settings::regenLimit
        };
        CHECK(exported.size() == settings::registry().fieldCount());
        for (const auto *field : exported) CHECK(settings::registry().find(field->id) == field);
    });
    test("actual live CAN ID conflict is rejected and rolled back", [] {
        const uint8_t previous = settings::leftVesc.get(), collision = settings::rightVesc.get();
        CHECK(request(Command::Set, settings::leftVesc.id, &collision, 1) == Status::Invalid);
        CHECK(settings::leftVesc.get() == previous);
    });
    test("actual PID preview bindings reference registered fields", [] {
        size_t count = 0;
        for (const auto *g = settings::registry().groups(); g; g = g->next()) {
            if (!g->preview) continue;
            ++count;
            CHECK(g->preview->type == 1 && g->preview->fieldCount == 8 && g->preview->constantCount == 2);
            for (uint8_t i = 0; i < g->preview->fieldCount; ++i) CHECK(settings::registry().find(g->preview->fieldIds[i]));
        }
        CHECK(count == 2);
    });
    test("actual runtime edits mark persistence dirty", [] {
        const float value = .10f;
        CHECK(request(Command::Set, settings::deadband.id, reinterpret_cast<const uint8_t *>(&value), sizeof(value)) == Status::Ok);
        CHECK(settings::persistence.dirty());
        settings::persistence.load();
    });
    test("both response curves accept independent edits and persist", [] {
        auto &speed = settings::leanForewardBackResponse;
        auto &turn = settings::leanSideToSideResponse;
        CHECK(speed.id != turn.id);
        const float originalTurnInput = turn.get()[0], originalTurnOutput = turn.get()[1];
        uint8_t speedRaw[9]; Writer speedOut(speedRaw, sizeof(speedRaw));
        speedOut.put(uint8_t{1}); speedOut.put(.25f); speedOut.put(.75f);
        CHECK(request(Command::Set, speed.id, speedRaw, sizeof(speedRaw)) == Status::Ok);
        CHECK(speed.get()[0] == .25f && speed.get()[1] == .75f);
        CHECK(turn.get()[0] == originalTurnInput && turn.get()[1] == originalTurnOutput);
        uint8_t turnRaw[9]; Writer turnOut(turnRaw, sizeof(turnRaw));
        turnOut.put(uint8_t{1}); turnOut.put(.4f); turnOut.put(.2f);
        CHECK(request(Command::Set, turn.id, turnRaw, sizeof(turnRaw)) == Status::Ok);
        CHECK(speed.get()[0] == .25f && speed.get()[1] == .75f);
        CHECK(turn.get()[0] == .4f && turn.get()[1] == .2f);
        CHECK(settings::persistence.save());
        speed.reset(); turn.reset();
        settings::persistence.load();
        CHECK(speed.get()[0] == .25f && speed.get()[1] == .75f);
        CHECK(turn.get()[0] == .4f && turn.get()[1] == .2f);
        CHECK(!settings::persistence.dirty());
    });
    test("every setting fits one saved profile", [] {
        // Saving a profile snapshots every field into ProfileCapacity bytes.
        // Since 2026-12-02 no setting is an unsigned long (8 bytes on a Linux
        // host, 4 on the Teensy), so the host's number is the chair's: 413 of
        // 415. 2 bytes are left and the smallest record is 5, so the next
        // setting, whatever its size, fails this test: it needs a
        // storage-format change or a retired field (DriveSettings.cpp).
        uint8_t data[Persistence::PayloadCapacity];
        const size_t used = snapshot(settings::registry(), data, sizeof(data));
        CHECK(used != 0 && used <= Persistence::ProfileCapacity);
        CHECK(used == 413);
        for (auto *f = settings::registry().fields(); f; f = f->next())
            CHECK(f->type != Type::U64 && f->type != Type::I64 && f->type != Type::F64);
    });
    test("sensor layout accepts only PLUS and CORNER and defaults to CORNER", [] {
        CHECK(settings::sensorLayout.get() == lean::SensorLayout::Corner);
        for (uint8_t value : {uint8_t{0}, uint8_t{1}}) {
            CHECK(request(Command::Set, settings::sensorLayout.id, &value, 1) == Status::Ok);
            CHECK(static_cast<uint8_t>(settings::sensorLayout.get()) == value);
        }
        const uint8_t bad = 2;
        CHECK(request(Command::Set, settings::sensorLayout.id, &bad, 1) != Status::Ok);
        CHECK(settings::sensorLayout.get() == lean::SensorLayout::Corner);
    });
    test("corner reach can never sit inside the deadzone", [] {
        // axisLean needs reach > deadzone in every direction; the bounds guarantee it.
        const float tooShort = lean::MinReach - 0.01f, tooWide = lean::MaxDeadzone + 0.01f;
        CHECK(lean::MinReach > lean::MaxDeadzone);
        CHECK(request(Command::Set, settings::reachBack.id, reinterpret_cast<const uint8_t *>(&tooShort), 4) != Status::Ok);
        CHECK(request(Command::Set, settings::cornerDeadzone.id, reinterpret_cast<const uint8_t *>(&tooWide), 4) != Status::Ok);
        CHECK(settings::reachBack.get() == lean::DefaultReachBack);
        CHECK(settings::cornerDeadzone.get() == lean::DefaultDeadzone);
    });
    test("a profile saved before the corner layout selects corner defaults, not the last profile's", [] {
        // Profile from older firmware: only the startup mode, no layout or corner fields.
        const uint8_t older[] = {1, 0, uint8_t(Type::Enum), 1, uint8_t(common::DISARM)};
        uint8_t name[Persistence::ProfileNameSize] = "Before corners";
        CHECK(settings::persistence.writeProfile(6, name, older, sizeof(older)));
        const uint8_t plus = 0;
        const float reach = 3.0f;
        CHECK(settings::sensorLayout.update(&plus, 1));
        CHECK(settings::reachForward.update(reinterpret_cast<const uint8_t *>(&reach), 4));
        CHECK(settings::protocol.selectProfile(6));
        CHECK(settings::sensorLayout.get() == lean::SensorLayout::Corner);
        CHECK(settings::reachForward.get() == lean::DefaultReachForward);
        settings::registry().defaults();
    });
    test("bench test trigger is RAM only: never saved, never dirty, OFF after load", [] {
        CHECK(!settings::benchTest.info.persistent);
        CHECK(settings::benchTest.get() == bench::Request::Off);
        settings::persistence.load();
        uint8_t before[Persistence::PayloadCapacity], after[Persistence::PayloadCapacity];
        const size_t length = snapshot(settings::registry(), before, sizeof(before));
        for (size_t offset = 0; offset < length; offset += 4 + before[offset + 3])
            CHECK(read<uint16_t>(before + offset) != settings::benchTest.id);
        const uint8_t run = 1;
        CHECK(request(Command::Set, settings::benchTest.id, &run, 1) == Status::Ok);
        CHECK(settings::benchTest.get() == bench::Request::Run);
        CHECK(!settings::persistence.dirty()); // nothing for the dashboard to save
        CHECK(snapshot(settings::registry(), after, sizeof(after)) == length && !memcmp(before, after, length));
        CHECK(settings::persistence.save());
        settings::persistence.load(); // = power-on
        CHECK(settings::benchTest.get() == bench::Request::Off);
        const uint8_t bad = 2;
        CHECK(request(Command::Set, settings::benchTest.id, &bad, 1) == Status::Invalid);
    });
    test("bench test trigger stays out of saved profiles and profile selection clears it", [] {
        uint8_t payload[Persistence::ProfileCapacity], name[Persistence::ProfileNameSize] = "Bench";
        const uint8_t run = 1;
        CHECK(request(Command::Set, settings::benchTest.id, &run, 1) == Status::Ok);
        const size_t length = snapshot(settings::registry(), payload, sizeof(payload));
        CHECK(settings::persistence.writeProfile(5, name, payload, length));
        uint8_t readName[Persistence::ProfileNameSize], read[Persistence::ProfileCapacity];
        const size_t stored = settings::persistence.readProfile(5, readName, read);
        CHECK(stored == length);
        for (size_t offset = 0; offset < stored; offset += 4 + read[offset + 3])
            CHECK(config::read<uint16_t>(read + offset) != settings::benchTest.id);
        CHECK(settings::protocol.selectProfile(5));
        CHECK(settings::benchTest.get() == bench::Request::Off);
    });
    test("a dashboard profile upload (every field, RAM-only ones included) fits on the Teensy", [] {
        // The dashboard uploads every discovered field; the firmware drops the
        // RAM-only records (bench trigger, regen limit) and stores the rest. So
        // the upload has its own limit (ProfileUploadCapacity) and the stored
        // part must fit a slot (ProfileCapacity). The host's unsigned long is 8
        // bytes on Linux; the Teensy's (and Windows') is 4.
        uint8_t data[Persistence::PayloadCapacity];
        size_t stored = snapshot(settings::registry(), data, sizeof(data)), upload = stored;
        for (auto *f = settings::registry().fields(); f; f = f->next()) {
            if (!f->info.persistent) upload += 4 + f->width();
            if (f->type == scalarType<unsigned long>() && sizeof(unsigned long) == 8) { upload -= 4; stored -= 4; }
        }
        std::cout << "  on the Teensy: dashboard upload " << upload << " of " << ProfileUploadCapacity
                  << " bytes, stored profile " << stored << " of " << Persistence::ProfileCapacity << " bytes\n";
        CHECK(upload <= ProfileUploadCapacity);
        CHECK(stored <= Persistence::ProfileCapacity);
    });
    test("the real settings go through a dashboard profile upload, RAM-only records dropped, and select back", [] {
        // Exactly what debugViewer/configuration.js saveProfile sends: one record
        // per discovered field in registry order, 40 bytes a chunk. With ID 98
        // this is over the 415 a slot stores (refused before 2026-12-01).
        const auto send = [](Command command, const std::vector<uint8_t> &body) {
            uint8_t data[MaxRequestSize], response[MaxResponseSize];
            Writer out(data, sizeof(data));
            out.put(RequestTag); out.put(ProtocolVersion); out.put(uint8_t{1}); out.put(static_cast<uint8_t>(command));
            if (!body.empty()) out.bytes(body.data(), body.size());
            out.put(crc16(data, out.size()));
            CHECK(out.good() && settings::protocol.queue(data, out.size()));
            CHECK(settings::protocol.reply(response, true) >= 8);
            return static_cast<Status>(response[4]);
        };
        settings::persistence.load();
        const float fade = 0.6f, gain = 0.4f;
        CHECK(settings::brakeTurnFade.update(reinterpret_cast<const uint8_t *>(&fade), 4));
        CHECK(settings::brakeLeanComp.update(reinterpret_cast<const uint8_t *>(&gain), 4));
        std::vector<uint8_t> bytes;
        for (auto *f = settings::registry().fields(); f; f = f->next()) {
            uint8_t raw[MaxValueSize]; Writer value(raw, sizeof(raw)); f->value(value);
            bytes.insert(bytes.end(), {uint8_t(f->id & 255), uint8_t(f->id >> 8), static_cast<uint8_t>(f->type), static_cast<uint8_t>(value.size())});
            bytes.insert(bytes.end(), raw, raw + value.size());
        }
        CHECK(bytes.size() > Persistence::ProfileCapacity && bytes.size() <= ProfileUploadCapacity);
        std::vector<uint8_t> begin(27);
        begin[0] = 3; begin[1] = uint8_t(bytes.size() & 255); begin[2] = uint8_t(bytes.size() >> 8);
        memcpy(begin.data() + 3, "Turn fade", 9);
        CHECK(send(Command::ProfileBegin, begin) == Status::Ok);
        for (size_t offset = 0; offset < bytes.size(); offset += 40) {
            std::vector<uint8_t> chunk{uint8_t(offset & 255), uint8_t(offset >> 8)};
            chunk.insert(chunk.end(), bytes.begin() + offset, bytes.begin() + std::min(offset + 40, bytes.size()));
            CHECK(send(Command::ProfileChunk, chunk) == Status::Ok);
        }
        CHECK(send(Command::ProfileCommit, {}) == Status::Ok);
        // Stored: exactly the persistent fields, as a snapshot would write them.
        uint8_t name[Persistence::ProfileNameSize], stored[Persistence::ProfileCapacity], expected[Persistence::PayloadCapacity];
        const size_t length = settings::persistence.readProfile(3, name, stored);
        CHECK(length != 0 && length == snapshot(settings::registry(), expected, sizeof(expected)));
        CHECK(!memcmp(stored, expected, length) && std::string(reinterpret_cast<char *>(name)) == "Turn fade");
        settings::registry().defaults();
        CHECK(settings::brakeTurnFade.get() == 0.0f);
        CHECK(settings::protocol.selectProfile(3));
        CHECK(settings::brakeTurnFade.get() == fade && settings::brakeLeanComp.get() == gain);
        CHECK(settings::benchTest.get() == bench::Request::Off && settings::regenLimit.get() == 8.5f);
        settings::registry().defaults();
        settings::persistence.load();
    });
    test("braking turn fade: id 98, 0 to 0.9, off by default, and off for saved settings and profiles from before it", [] {
        const auto &field = settings::brakeTurnFade;
        CHECK(field.id == 98 && std::string(field.info.name) == "Braking turn fade" && field.info.persistent);
        CHECK(std::string(field.info.group.name) == "Corner layout reach" && std::string(field.info.units).empty());
        CHECK(field.get() == 0.0f && brakecomp::MaxTurnFade == 0.9f);
        const auto set = [](float v) { return request(Command::Set, settings::brakeTurnFade.id, reinterpret_cast<const uint8_t *>(&v), 4); };
        const float nan = std::nanf("");
        CHECK(set(0.9f) == Status::Ok && settings::brakeTurnFade.get() == 0.9f);
        CHECK(set(0.91f) == Status::Invalid && set(-0.01f) == Status::Invalid && set(nan) == Status::Invalid);
        CHECK(settings::brakeTurnFade.get() == 0.9f);
        // Settings and a profile saved by the firmware before this field: every
        // record except 98's. Both load, and the fade is 0.
        uint8_t all[Persistence::PayloadCapacity], older[Persistence::PayloadCapacity];
        const size_t length = snapshot(settings::registry(), all, sizeof(all));
        size_t olderLength = 0;
        for (size_t offset = 0; offset < length; offset += 4 + all[offset + 3]) {
            if (read<uint16_t>(all + offset) == 98) continue;
            memcpy(older + olderLength, all + offset, 4 + all[offset + 3]);
            olderLength += 4 + all[offset + 3];
        }
        CHECK(olderLength == length - 8);
        uint8_t name[Persistence::ProfileNameSize] = "Before turn fade";
        CHECK(settings::persistence.writeProfile(2, name, older, olderLength));
        CHECK(settings::protocol.selectProfile(2) && settings::brakeTurnFade.get() == 0.0f);
        CHECK(set(0.5f) == Status::Ok);
        settings::registry().defaults();
        applyTlvs(settings::registry(), older, olderLength); // what Persistence::load() does with the active bank
        CHECK(settings::brakeTurnFade.get() == 0.0f);
        settings::registry().defaults();
        settings::persistence.load();
    });
    test("hard braking threshold: id 99, one byte, 0 to 25 tenths, none by default, saved, and none for settings and profiles from before it", [] {
        const auto &field = settings::brakeLeanThreshold;
        CHECK(field.id == 99 && std::string(field.info.name) == "Hard braking threshold" && field.info.persistent);
        CHECK(std::string(field.info.group.name) == "Corner layout reach" && std::string(field.info.units) == "0.1 m/s²");
        CHECK(field.type == Type::U8 && field.width() == 1 && field.get() == 0 && brakecomp::MaxThresholdSetting == 25);
        const auto set = [](uint8_t v) { return request(Command::Set, settings::brakeLeanThreshold.id, &v, 1); };
        CHECK(set(25) == Status::Ok && settings::brakeLeanThreshold.get() == 25);
        CHECK(set(26) == Status::Invalid && set(255) == Status::Invalid && settings::brakeLeanThreshold.get() == 25);
        const float asFloat = 1.0f; // a float-sized write is not this field
        CHECK(request(Command::Set, field.id, reinterpret_cast<const uint8_t *>(&asFloat), 4) != Status::Ok && field.get() == 25);
        // Stored, unlike the regen limit: it comes back after a power-on, so a
        // gain tuned with the threshold on never wakes up without it.
        CHECK(set(10) == Status::Ok && settings::persistence.save());
        settings::registry().defaults();
        CHECK(settings::brakeLeanThreshold.get() == 0);
        settings::persistence.load(); // = power-on
        CHECK(settings::brakeLeanThreshold.get() == 10 && brakecomp::thresholdFor(settings::brakeLeanThreshold.get()) == 1.0f);
        // Its record is 5 bytes: 4 of header and the one byte.
        uint8_t all[Persistence::PayloadCapacity], older[Persistence::PayloadCapacity];
        const size_t length = snapshot(settings::registry(), all, sizeof(all));
        size_t olderLength = 0;
        for (size_t offset = 0; offset < length; offset += 4 + all[offset + 3]) {
            if (read<uint16_t>(all + offset) == 99) continue;
            memcpy(older + olderLength, all + offset, 4 + all[offset + 3]);
            olderLength += 4 + all[offset + 3];
        }
        CHECK(olderLength == length - 5);
        // A profile saved with it comes back with it; settings and a profile
        // saved by the firmware before this field (every record except 99's)
        // load, and give no threshold: the compensation as it was.
        uint8_t name[Persistence::ProfileNameSize] = "With threshold";
        CHECK(length <= Persistence::ProfileCapacity && settings::persistence.writeProfile(1, name, all, length));
        uint8_t olderName[Persistence::ProfileNameSize] = "Before threshold";
        CHECK(settings::persistence.writeProfile(2, olderName, older, olderLength));
        CHECK(settings::protocol.selectProfile(2) && settings::brakeLeanThreshold.get() == 0);
        CHECK(settings::protocol.selectProfile(1) && settings::brakeLeanThreshold.get() == 10);
        settings::registry().defaults();
        applyTlvs(settings::registry(), older, olderLength); // what Persistence::load() does with the active bank
        CHECK(settings::brakeLeanThreshold.get() == 0);
        // Put the stored settings back as they were for the tests that follow.
        settings::registry().defaults();
        settings::persistence.refreshDirty();
        CHECK(settings::persistence.dirty() && settings::persistence.save());
        settings::persistence.load();
        CHECK(settings::brakeLeanThreshold.get() == 0 && !settings::persistence.dirty());
    });
    test("regen limit is RAM only: the 8.5 A baseline at boot even after Save, never in a profile", [] {
        CHECK(!settings::regenLimit.info.persistent);
        CHECK(common::REGEN_LIMIT_BASELINE_A == 8.5f && settings::regenLimit.get() == 8.5f);
        const float five = 5.0f;
        CHECK(request(Command::Set, settings::regenLimit.id, reinterpret_cast<const uint8_t *>(&five), 4) == Status::Ok);
        CHECK(settings::regenLimit.get() == 5.0f);
        CHECK(!settings::persistence.dirty()); // nothing for the dashboard to save
        uint8_t payload[Persistence::PayloadCapacity];
        const size_t length = snapshot(settings::registry(), payload, sizeof(payload));
        for (size_t offset = 0; offset < length; offset += 4 + payload[offset + 3])
            CHECK(read<uint16_t>(payload + offset) != settings::regenLimit.id);
        CHECK(settings::persistence.save());
        settings::persistence.load(); // = power-on
        CHECK(settings::regenLimit.get() == 8.5f);
    });
    test("regen limit: raises of at most 2.5 A per set, lowering unlimited, 3-10 A", [] {
        const auto set = [](float a) {
            return request(Command::Set, settings::regenLimit.id, reinterpret_cast<const uint8_t *>(&a), 4);
        };
        CHECK(set(3.0f) == Status::Ok); // from the 8.5 A start value straight down
        CHECK(set(6.0f) == Status::Invalid && settings::regenLimit.get() == 3.0f); // +3 in one go
        CHECK(set(5.0f) == Status::Ok);
        CHECK(set(7.5f) == Status::Ok); // exactly +2.5
        CHECK(set(10.0f) == Status::Ok);
        CHECK(set(10.5f) == Status::Invalid && settings::regenLimit.get() == 10.0f); // over the max
        CHECK(set(3.0f) == Status::Ok); // straight back down
        CHECK(set(2.5f) == Status::Invalid && settings::regenLimit.get() == 3.0f); // under the min
        CHECK(set(5.1f) == Status::Ok && set(7.6f) == Status::Ok); // float rounding doesn't refuse a 2.5 step
        const float nan = std::nanf("");
        CHECK(set(nan) == Status::Invalid);
        settings::regenLimit.reset();
    });
    test("regen limit: the firmware's own set (trip fallback) has the same bounds and no raise limit", [] {
        CHECK(settings::regenLimit.set(common::REGEN_LIMIT_DEFAULT_A) && settings::regenLimit.get() == 3.0f);
        CHECK(settings::regenLimit.set(8.5f) && settings::regenLimit.get() == 8.5f); // +5.5 in one go
        CHECK(!settings::regenLimit.set(2.9f) && !settings::regenLimit.set(10.1f) && !settings::regenLimit.set(std::nanf("")));
        CHECK(settings::regenLimit.get() == 8.5f);
        settings::regenLimit.reset();
    });
    test("regen limit: Revert, profile selection and Defaults all put it back to the 8.5 A baseline", [] {
        const float five = 5.0f;
        CHECK(settings::regenLimit.update(reinterpret_cast<const uint8_t *>(&five), 4));
        settings::persistence.load(); // what Revert runs

        CHECK(settings::regenLimit.get() == 8.5f);
        CHECK(settings::regenLimit.update(reinterpret_cast<const uint8_t *>(&five), 4));
        uint8_t payload[Persistence::ProfileCapacity], name[Persistence::ProfileNameSize] = "Regen";
        const size_t length = snapshot(settings::registry(), payload, sizeof(payload));
        CHECK(settings::persistence.writeProfile(4, name, payload, length));
        CHECK(settings::protocol.selectProfile(4));
        CHECK(settings::regenLimit.get() == 8.5f);
    });
    test("regen limit refused outside DISARM", [] {
        uint8_t data[MaxRequestSize], response[MaxResponseSize];
        Writer out(data, sizeof(data));
        const float five = 5.0f;
        out.put(RequestTag); out.put(ProtocolVersion); out.put(uint8_t{1}); out.put(static_cast<uint8_t>(Command::Set));
        out.put(settings::regenLimit.id);
        out.bytes(&five, 4);
        out.put(crc16(data, out.size()));
        CHECK(settings::protocol.queue(data, out.size()));
        CHECK(settings::protocol.reply(response, /*disarmed=*/false) >= 8);
        CHECK(static_cast<Status>(response[4]) == Status::NotDisarmed);
        CHECK(settings::regenLimit.get() == 8.5f);
    });
    test("actual settings fit EEPROM and survive reload", [] {
        CHECK(settings::persistence.save());
        settings::persistence.load();
        CHECK(!settings::persistence.dirty());
    });
    test("loading conflicting saved CAN IDs repairs only the conflicting pair", [] {
        const uint8_t collision = settings::rightVesc.get();
        const float deadband = .2f;
        CHECK(settings::leftVesc.update(&collision, sizeof(collision)));
        CHECK(settings::deadband.update(reinterpret_cast<const uint8_t *>(&deadband), sizeof(deadband)));
        settings::persistence.refreshDirty();
        CHECK(settings::persistence.save());
        settings::persistence.load();
        CHECK(settings::leftVesc.get() != settings::rightVesc.get());
        CHECK(settings::deadband.get() == deadband);
    });
    std::cout << "TOTAL " << passed + failed << " / PASS " << passed << " / FAIL " << failed << '\n';
    return failed ? 1 : 0;
}
