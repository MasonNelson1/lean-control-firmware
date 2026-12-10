#include "Telemetry.h"
#include <Arduino.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace telemetry
{
    Telemetry::LinkStats Telemetry::link_;
    void (*Telemetry::sink_)(const char *line, size_t length) = nullptr;
    bool Telemetry::held_ = false;

    bool Telemetry::due(uint32_t now)
    {
        if (now - lastSampleMs_ < 50)
            return false;
        lastSampleMs_ = now;
        return true;
    }

    void Telemetry::write(const char *data, size_t length)
    {
        Serial.write(reinterpret_cast<const uint8_t *>(data), length);
        if (held_)
            return; // a ride-log dump has the link (bt_log.h)
        // Drop a complete Bluetooth line if busy, instead of blocking control or
        // inserting a partial line into the shared CSV/configuration stream.
        const int free = Serial1.availableForWrite();
        if (free < link_.minFree)
            link_.minFree = free;
        if (free >= static_cast<int>(length))
        {
            Serial1.write(reinterpret_cast<const uint8_t *>(data), length);
            link_.bytes += length;
            ++link_.lines;
        }
        else
        {
            link_.droppedBytes += length;
            ++link_.droppedLines;
        }
    }

    bool Telemetry::hasRoom(size_t length)
    {
        return held_ || Serial1.availableForWrite() >= static_cast<int>(length);
    }

    int Telemetry::takeMinFree()
    {
        const int lowest = link_.minFree;
        link_.minFree = Serial1.availableForWrite();
        return lowest;
    }

    void Telemetry::logf(const char *format, ...)
    {
        char line[400]; // DBG VVAL is the longest: ≈ 250 bytes, ≈ 360 with garbage values
        va_list args;
        va_start(args, format);
        const int length = vsnprintf(line, sizeof(line), format, args);
        va_end(args);
        if (length > 0 && static_cast<size_t>(length) < sizeof(line))
        {
            write(line, static_cast<size_t>(length));
            if (sink_)
                sink_(line, static_cast<size_t>(length));
        }
    }

    void Telemetry::publish(const TelemetryFrame &frame)
    {
        if (!headerPrinted_)
        {
            // Bluetooth's existing protocol is headerless CSV; keep it that way.
            Serial.write(reinterpret_cast<const uint8_t *>(CsvHeader), strlen(CsvHeader));
            headerPrinted_ = true;
        }
        char row[256];
        const size_t length = formatCSV(frame, row, sizeof(row));
        if (length)
            write(row, length);
    }
}
