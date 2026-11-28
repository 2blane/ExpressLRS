// Standalone host regression test; see src/REMOTE_POWER.md for the build command.
#include <cassert>
#include <initializer_list>
#include <cmath>
#include <cstdio>
#include "remote_power_mavlink.h"
#include "remote_power_state.h"

static mavlink_message_t command(uint8_t sender, uint8_t component, uint16_t id, float param,
                                 uint8_t target = 0, uint8_t targetComponent = 0)
{
    mavlink_message_t message;
    mavlink_msg_command_long_pack(sender, component, &message, target, targetComponent,
                                  id, 0, param, 0, 0, 0, 0, 0, 0);
    return message;
}

static unsigned feed(RemotePower::WakeCommandParser &parser, const mavlink_message_t &message,
                     uint8_t &system, bool corrupt = false)
{
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    const size_t count = mavlink_msg_to_send_buffer(wire, &message);
    if (corrupt) wire[count - 1] ^= 1;
    unsigned matches = 0;
    for (size_t i = 0; i < count; ++i) matches += parser.feed(wire[i], system);
    return matches;
}

int main()
{
    using namespace RemotePower;
    assert(crc(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0x29b1);
    const Identity savedIdentity = {{1, 2, 3, 4, 5, 6}, 7, 42};
    const auto savedOff = makeRecord(true, savedIdentity);
    const auto savedOn = makeRecord(false);
    assert(validRecord(savedOff) && validRecord(savedOn));
    assert(bootState(false, true, savedOff) == BootState::Off);
    assert(bootState(false, false, savedOff) == BootState::Off); // watchdog/software reset
    assert(bootState(false, false, savedOn) == BootState::On);
    assert(bootState(false, true, savedOn) == BootState::UnknownOff);
    const Record unreadable = {};
    assert(bootState(false, false, unreadable) == BootState::UnknownOff);
    assert(bootState(false, true, unreadable) == BootState::UnknownOff);
    assert(bootState(true, false, unreadable) == BootState::On);
    assert(bootState(true, false, savedOff) == BootState::On); // explicit cold-start policy
    for (const auto original : {savedOff, savedOn}) {
        for (size_t byte = 0; byte < sizeof(Record); ++byte) {
            for (unsigned bit = 0; bit < 8; ++bit) {
                auto damaged = original;
                reinterpret_cast<uint8_t *>(&damaged)[byte] ^= 1U << bit;
                assert(!validRecord(damaged));
                assert(bootState(false, false, damaged) == BootState::UnknownOff);
                assert(bootState(false, true, damaged) == BootState::UnknownOff);
            }
        }
    }
    const auto off = command(42, 1, 246, 126);
    assert(offCommand(off, Input::FlightController, 42, true));
    assert(!offCommand(off, Input::Radio, 42, true));
    assert(!offCommand(off, Input::FlightController, 42, false));
    assert(!offCommand(off, Input::FlightController, 43, true));
    assert(!offCommand(command(255, 190, 246, 126), Input::FlightController, 42, true));
    assert(!offCommand(command(42, 190, 246, 126), Input::FlightController, 42, true));
    assert(!offCommand(command(42, 1, 246, 127), Input::FlightController, 42, true));
    assert(!offCommand(command(42, 1, 246, NAN), Input::FlightController, 42, true));
    assert(!offCommand(command(42, 1, 246, 126, 43), Input::FlightController, 42, true));
    assert(!offCommand(command(42, 1, 246, 126, 42, 200), Input::FlightController, 42, true));
    assert(!offCommand(command(42, 1, 31010, 8), Input::FlightController, 42, true));
    mavlink_message_t mode;
    for (int pilotOrBroadcast : {0, 2}) {
        mavlink_msg_command_int_pack(42, 1, &mode, 0, 240, 0, 31010, 0, 0,
                                    8, pilotOrBroadcast, 0, 0, 0, 0, 0);
        assert(!offCommand(mode, Input::FlightController, 42, true));
    }

    WakeCommandParser usb, backpack;
    uint8_t system = 99;
    assert(feed(usb, command(255, 190, 246, 127), system) == 1 && system == 0);
    assert(feed(usb, off, system) == 0);
    assert(feed(usb, mode, system) == 0);
    assert(feed(usb, command(255, 190, 246, NAN), system) == 0);
    assert(feed(usb, command(255, 190, 246, 127), system, true) == 0);
    assert(feed(usb, command(255, 190, 246, 127, 42), system) == 1 && system == 42);
    // Every possible serial boundary: independently parsed interleaved ports.
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    auto on = command(255, 190, 246, 127);
    size_t count = mavlink_msg_to_send_buffer(wire, &on);
    for (size_t split = 0; split <= count; ++split) {
        WakeCommandParser fragmented;
        unsigned matches = 0;
        for (size_t i = 0; i < split; ++i) matches += fragmented.feed(wire[i], system);
        assert(feed(backpack, off, system) == 0);
        for (size_t i = split; i < count; ++i) matches += fragmented.feed(wire[i], system);
        assert(matches == 1);
    }

    // Wake mode discards serial bytes. A partial pre-burst frame must not
    // consume the next valid post-burst command.
    WakeCommandParser interrupted;
    for (size_t i = 0; i < count / 2; ++i) assert(!interrupted.feed(wire[i], system));
    interrupted.reset();
    assert(feed(interrupted, on, system) == 1);

    Identity drone = {{1, 2, 3, 4, 5, 6}, 7, 42};
    uint8_t packet[PacketSize];
    encode(packet, drone, Wake);
    assert(valid(packet, sizeof(packet), drone, Wake));
    assert(!valid(packet, sizeof(packet), drone, Ack));
    assert(!valid(packet, sizeof(packet) - 1, drone, Wake));
    for (unsigned i = 0; i < PacketSize; ++i) {
        packet[i] ^= 1;
        assert(!valid(packet, sizeof(packet), drone, Wake));
        packet[i] ^= 1;
    }
    auto other = drone;
    other.system = 43;
    assert(!valid(packet, sizeof(packet), other, Wake));
    other = drone; other.model = 8;
    assert(!valid(packet, sizeof(packet), other, Wake));
    auto broadcast = drone; broadcast.system = 0; broadcast.model = 255;
    encode(packet, broadcast, Wake);
    assert(valid(packet, sizeof(packet), other, Wake));
    other.system = 100;
    assert(valid(packet, sizeof(packet), other, Wake));
    other.uid[0] ^= 1;
    assert(!valid(packet, sizeof(packet), other, Wake));
    encode(packet, drone, Ack);
    assert(!valid(packet, sizeof(packet), drone, Wake));
    assert(valid(packet, sizeof(packet), drone, Ack));
    encode(packet, broadcast, Ack);
    assert(!valid(packet, sizeof(packet), drone, Ack)); // no wildcard ACK for directed wake
    auto noModelMatch = drone;
    noModelMatch.model = 255;
    encode(packet, drone, Wake);
    assert(valid(packet, sizeof(packet), noModelMatch, Wake));
    std::puts("Remote power: reset/storage corruption, command provenance, mode isolation, fragmented MAVLink, CRC and addressing tests passed");
}
