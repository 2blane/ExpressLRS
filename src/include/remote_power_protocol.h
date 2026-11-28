#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Shared by the receiver and transmitter. This is an addressed wake protocol,
// not cryptographic authentication: ELRS binding UIDs are not secret keys.
namespace RemotePower {
constexpr uint16_t Command = 246; // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
constexpr float Off = 126.0f;
constexpr float On = 127.0f;
constexpr uint8_t Wake = 1;
constexpr uint8_t Ack = 2;
constexpr size_t PacketSize = 16;
constexpr uint32_t FrequencyHz = 2445000000U;
constexpr uint32_t BurstMs = 13000;

struct Identity {
    uint8_t uid[6];
    uint8_t model;
    uint8_t system;
};

inline uint16_t crc(const uint8_t *data, size_t length)
{
    uint16_t value = 0xffff;
    while (length--) {
        value ^= uint16_t(*data++) << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            value = (value & 0x8000) ? (value << 1) ^ 0x1021 : value << 1;
    }
    return value;
}

inline void encode(uint8_t *packet, const Identity &identity, uint8_t action)
{
    memcpy(packet, "SBPW", 4);
    packet[4] = 1; // protocol version
    packet[5] = action;
    memcpy(packet + 6, identity.uid, 6);
    packet[12] = identity.model;
    packet[13] = identity.system;
    const uint16_t checksum = crc(packet, 14);
    packet[14] = checksum >> 8;
    packet[15] = checksum;
}

inline bool valid(const uint8_t *packet, size_t length, const Identity &identity, uint8_t action)
{
    if (length != PacketSize) return false;
    const bool broadcastWake = action == Wake && packet[13] == 0;
    if (memcmp(packet, "SBPW", 4) ||
        packet[4] != 1 || packet[5] != action ||
        memcmp(packet + 6, identity.uid, 6) ||
        (!broadcastWake && identity.model != 255 && packet[12] != identity.model) ||
        (!broadcastWake && packet[13] != identity.system))
        return false;
    return crc(packet, 14) == (uint16_t(packet[14]) << 8 | packet[15]);
}

inline bool localOff(uint16_t command, float state,
                     uint8_t senderSystem, uint8_t senderComponent,
                     uint8_t targetSystem, uint8_t targetComponent,
                     uint8_t localSystem, bool learned)
{
    // Must ONLY be called by the wired STM32 parser. Sender IDs alone cannot
    // establish provenance. A forwarded GCS frame keeps its original sender IDs.
    return learned && localSystem != 0 && senderSystem == localSystem &&
        senderComponent == 1 && (targetSystem == 0 || targetSystem == localSystem) &&
        (targetComponent == 0 || targetComponent == 1 || targetComponent == 240) &&
        command == Command && state == Off;
}
}
