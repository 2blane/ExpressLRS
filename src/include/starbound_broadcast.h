#pragma once
#include <stdint.h>
#include <string.h>
#include <algorithm>

// Broadcast v1 uses standard (5-byte payload) DATA packets only. Indices
// 64..120 are separate from the legacy StubbornReceiver block indices.
// First payload: little-endian frame length, CRC16, protocol version (1).
// Remaining packets: five bytes per fragment, padded only in the last packet.
namespace StarboundBroadcast {
constexpr uint8_t First = 64;
constexpr uint16_t MaxFrame = 280;
inline uint16_t crc(const uint8_t *data, uint16_t len) {
    uint16_t value = 0xffff;
    while (len--) {
        value ^= uint16_t(*data++) << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            value = (value & 0x8000) ? (value << 1) ^ 0x1021 : value << 1;
    }
    return value;
}
// Encode the packet at an absolute package index. False means end of frame.
inline bool pack(const uint8_t *frame, uint16_t size, uint8_t index, uint8_t *payload) {
    if (size < 8 || size > MaxFrame || index < First) return false;
    memset(payload, 0, 5);
    if (index == First) {
        const uint16_t checksum = crc(frame, size);
        payload[0] = size; payload[1] = size >> 8;
        payload[2] = checksum; payload[3] = checksum >> 8; payload[4] = 1;
        return true;
    }
    const uint16_t offset = uint16_t(index - First - 1) * 5;
    if (offset >= size) return false;
    memcpy(payload, frame + offset, std::min<uint16_t>(5, size - offset));
    return true;
}
class Receiver {
public:
    uint8_t data[MaxFrame]{};
    uint16_t size = 0;
    volatile bool ready = false;
    volatile uint32_t rejected = 0;
    void reset() { next = 0; offset = 0; size = 0; ready = false; }
    void receive(uint8_t index, const uint8_t *payload, uint32_t now) {
        // Main loop owns completed data until it has queued the whole frame.
        if (ready) { if (index == First) ++rejected; return; }
        if (next && uint32_t(now - last) > 500) { next = 0; ++rejected; }
        last = now;
        if (index == First) {
            if (next) ++rejected;
            size = uint16_t(payload[0]) | uint16_t(payload[1]) << 8;
            checksum = uint16_t(payload[2]) | uint16_t(payload[3]) << 8;
            offset = 0;
            next = (payload[4] == 1 && size >= 8 && size <= MaxFrame) ? First + 1 : 0;
            if (!next) ++rejected;
            return;
        }
        if (!next) return;
        if (index != next) { next = 0; ++rejected; return; }
        const uint16_t count = std::min<uint16_t>(5, size - offset);
        memcpy(data + offset, payload, count);
        offset += count;
        ++next;
        if (offset == size) {
            next = 0;
            // Check MAVLink framing as well as the end-to-end transport CRC.
            const bool v2 = data[0] == 0xfd;
            const uint16_t expected = (v2 ? 12 : 8) + data[1] +
                ((v2 && (data[2] & 1)) ? 13 : 0);
            ready = (v2 || data[0] == 0xfe) && expected == size && crc(data, size) == checksum;
            if (!ready) ++rejected;
        }
    }
private:
    uint8_t next = 0;
    uint16_t offset = 0, checksum = 0;
    uint32_t last = 0;
};
}
