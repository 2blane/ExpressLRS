#pragma once
#include "remote_power_protocol.h"
#include "common/mavlink.h"

namespace RemotePower {
enum class Input { FlightController, Radio };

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
