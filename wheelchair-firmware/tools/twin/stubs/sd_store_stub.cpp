// Twin stand-in for src/sd_store.cpp (the card thread): the ride log goes nowhere.
#include "sd_store.h"
namespace sdstore
{
void begin(uint32_t, bool) {}
void add(const sdlog::Sample &) {}
void addLine(const char *, size_t) {}
void addRecord(const uint8_t *, size_t) {}
void setRichText(bool) {}
bool dumpActive() { return false; }
void service(uint32_t, const sdlog::Motion &) {}
int btCommand(uint8_t, const uint8_t *, size_t, uint8_t *, size_t) { return -1; }
size_t statusLine(char *out, size_t size, uint32_t)
{
    if (size)
        out[0] = 0;
    return 0;
}
} // namespace sdstore
