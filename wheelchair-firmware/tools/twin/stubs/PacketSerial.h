#pragma once
// Twin stand-in: no Bluetooth packets ever arrive.
#include <cstddef>
#include <cstdint>
struct PacketSerial
{
    template <class S> void setStream(S *) {}
    void setPacketHandler(void (*)(const uint8_t *, size_t)) {}
    void update() {}
    void send(const uint8_t *, size_t) {}
};
