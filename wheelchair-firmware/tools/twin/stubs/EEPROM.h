#pragma once
// Twin stand-in: a blank EEPROM (all 0xFF), like a new Teensy.
#include <array>
#include <cstddef>
#include <cstdint>
#define E2END 4283
struct TwinEEPROM
{
    std::array<uint8_t, E2END + 1> bytes;
    TwinEEPROM() { bytes.fill(0xff); }
    uint8_t read(size_t address) const { return bytes.at(address); }
    void update(size_t address, uint8_t value) { bytes.at(address) = value; }
    void write(size_t address, uint8_t value) { bytes.at(address) = value; }
};
inline TwinEEPROM EEPROM;
