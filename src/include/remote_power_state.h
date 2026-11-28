#pragma once
#include "remote_power_protocol.h"

namespace RemotePower {
constexpr uint32_t OnState = 0x53424f4e;
constexpr uint32_t OffState = 0x53424f46;
struct Record {
    uint32_t state;
    Identity identity;
    uint16_t checksum;
    uint16_t checksumInverse;
};
static_assert(sizeof(Record) == 16, "Persistent power record layout changed");

inline Record makeRecord(bool off, const Identity &identity = {})
{
    Record record = {};
    record.state = off ? OffState : OnState;
    record.identity = identity;
    record.checksum = crc(reinterpret_cast<const uint8_t *>(&record), offsetof(Record, checksum));
    record.checksumInverse = uint16_t(~record.checksum);
    return record;
}

inline bool validRecord(const Record &record)
{
    return (record.state == OnState || record.state == OffState) &&
        record.checksumInverse == uint16_t(~record.checksum) &&
        record.checksum == crc(reinterpret_cast<const uint8_t *>(&record), offsetof(Record, checksum));
}

enum class BootState { On, Off, UnknownOff };
inline BootState bootState(bool powerOnReset, bool sleepReset, const Record &record)
{
    if (powerOnReset) return BootState::On;
    if (!validRecord(record)) return BootState::UnknownOff;
    if (record.state == OffState) return BootState::Off;
    // Deep sleep is entered only from OFF. An ON record is inconsistent with
    // that reset cause and must never release the power gate.
    return sleepReset ? BootState::UnknownOff : BootState::On;
}
}
