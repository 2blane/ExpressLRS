#pragma once
#include "remote_power_protocol.h"
#include "common/mavlink.h"

namespace RemotePower {
enum class Input { FlightController, Radio };

// Called only after the enclosing COMMAND_LONG frame passes its wire CRC.
// MAVLink2 can omit trailing zero target/confirmation bytes.
inline bool wakeLongPayload(const uint8_t *payload, size_t length, uint8_t &system)
{
    if (length < 29 || length > 33) return false;
    const uint16_t command = payload[28] | (length > 29 ? uint16_t(payload[29]) << 8 : 0);
    // param1=127.0f in MAVLink's little-endian IEEE754 wire representation.
    const bool on = payload[0] == 0 && payload[1] == 0 && payload[2] == 0xfe && payload[3] == 0x42;
    const uint8_t component = length > 31 ? payload[31] : 0;
    if (command != Command || !on || (component != 0 && component != 1)) return false;
    system = length > 30 ? payload[30] : 0;
    return true;
}

inline bool offCommand(const mavlink_message_t &message, Input input, uint8_t localSystem, bool learned)
{
    if (input != Input::FlightController || message.msgid != MAVLINK_MSG_ID_COMMAND_LONG)
        return false;
    mavlink_command_long_t command{};
    mavlink_msg_command_long_decode(&message, &command);
    return localOff(command.command, command.param1, message.sysid, message.compid,
                    command.target_system, command.target_component, localSystem, learned);
}

class WakeCommandParser {
    mavlink_message_t parser = {};
    mavlink_status_t state = {};
public:
    void reset() { parser = {}; state = {}; }
    bool feed(uint8_t byte, uint8_t &system)
    {
        mavlink_message_t message;
        mavlink_status_t status;
        if (mavlink_frame_char_buffer(&parser, &state, byte, &message, &status) != MAVLINK_FRAMING_OK ||
            message.msgid != MAVLINK_MSG_ID_COMMAND_LONG) return false;
        mavlink_command_long_t command{};
        mavlink_msg_command_long_decode(&message, &command);
        if (command.command != Command || command.param1 != On ||
            (command.target_component != 0 && command.target_component != MAV_COMP_ID_AUTOPILOT1)) return false;
        system = command.target_system;
        return true;
    }
};
}
