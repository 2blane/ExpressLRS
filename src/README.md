## Starbound Spectra receiver

Run `./build.sh` to build the ESP32-C3 Starbound Spectra receiver.
The combined `elrsCombined.bin` is for USB/serial flashing at offset `0x0`.
For the ELRS Wi-Fi updater, use the application-only `firmware.bin` instead.

The receiver boots in normal bidirectional ELRS Pilot mode, initially listening
on the 2.4 GHz 333 Hz eight-channel profile. It receives stick channels and
MAVLink/RTK from the Ranger and returns flight-controller telemetry over RF.
The local flight-controller UART uses MAVLink at 460800 baud, RX GPIO 20 and
TX GPIO 21. The Ranger and receiver must use the same binding phrase.
An existing saved receiver binding must also match the Ranger.

ArduPilot can switch the volatile RF mode using `COMMAND_INT` or `COMMAND_LONG`:

- `MAV_CMD_USER_1` (`31010`), `param1 = 8`, `param2 = 0`: Pilot mode.
- `MAV_CMD_USER_1` (`31010`), `param1 = 8`, `param2 = 2`: receive-only broadcast mode.

The legacy broadcast mode uses 500 Hz LoRa on the initial ELRS channel, does
not wait for sync, suppresses stick output, and never transmits RF. It is not
compatible with the hopping 333 Hz Ranger profile. Reboot restores Pilot mode.

The custom hardware layout is `hardware/RX/Starbound Spectra.json`.
The hardware directory is ignored by Git; preserve this layout separately.

## Ranger transmitter

The Ranger firmware uses 333 Hz with sync, frequency hopping, and 1:2 telemetry.
Uplink MAVLink goes through the ExpressLRS StubbornSender, which resends each
radio packet until the receiver acknowledges it, so RTK corrections are never
delivered corrupted. Because the receiver can acknowledge only in telemetry
slots, uplink data is limited to one packet per telemetry reply. At 1:2 this
gives about 830 bytes/second uplink and 1660 bytes/second downlink, with sticks
at about 83 Hz while data is flowing and 166 Hz when idle.

RTCM correction size matters: MSM7 with four constellations is about
880 bytes/second, which exceeds the uplink. The Ranger therefore reassembles
each `GPS_RTCM_DATA` message and converts MSM7 observations (1077/1087/1097/
1127...) to the equivalent MSM4 messages (1074/1084/1094/1124...), which are
about 40% smaller, so every epoch is forwarded each second without
reconfiguring the base. A 650 bytes/second budget remains as a safety net:
if an epoch would still exceed it, whole epochs are skipped rather than partial
ones. Station messages such as 1005 and 1230 always pass. Every 5 seconds the
Ranger reports `SBTX in/m4/sk/qd/ep/q/B/s` counters to Mission Planner as a
STATUSTEXT message.

`GPS_RTCM_DATA` frames of any length are treated as RTK, because MAVLink2
trims trailing zero bytes from short fragments. On the Spectra receiver, the
uplink byte stream is reassembled into complete MAVLink frames before it is
queued to the flight controller UART, so locally generated RC overrides and
RADIO_STATUS can never be spliced into the middle of a relayed RTCM or
parameter frame. The uplink queue holds 24
MAVLink frames; when full it drops the oldest RTK frame so Mission Planner
traffic is never discarded. RTK frames are sent
first, but every fourth frame goes to queued Mission Planner traffic so
parameter requests are never starved.
Plain-text USB diagnostics are disabled unless `DEBUG_STARBOUND_RANGER` is
defined, so normal USB output contains MAVLink rather than mixed debug text.

"Enable Rx WiFi" from the handset Lua script is queued into the Ranger's
uplink scheduler and sent between whole MAVLink frames, so continuous RTCM
traffic cannot overwrite it. The arm check uses the autopilot's HEARTBEAT
armed flag (CH5 is normally a flight-mode switch on ArduPilot), falling back
to the CH5 arm state only when no heartbeat has been seen for 3 seconds. The
outcome is shown in Mission Planner as `SBTX RX WiFi: command sent`,
`refused, vehicle armed` or `no link to RX`. The receiver then starts its
`ExpressLRS RX` access point at 10.0.0.1 about half a second later.
The Pocket supplies CRSF stick channels; USB supplies MAVLink at 460800 baud.
Stick and data packets alternate while MAVLink is queued; when no data is
queued, all available uplink slots carry sticks. This prevents continuous
stick input from starving RTK. Queued `GPS_RTCM_DATA` precedes other MAVLink,
but a frame already being transmitted finishes before the next is selected.
With sustained data traffic, nominal stick and data rates are each about
146 packets/second before sync overhead and losses. This scheduling is not
flight-safety certified; test stick latency, failsafe, correction age, and
telemetry with propellers removed before flight.
Over the air the protocol is ELRS, not Crossfire RF.

The Ranger Nano status LED pulses yellow for completed RF transmissions and
blue for valid received RF telemetry. Both colours alternate with a dark gap
when both directions are active; no recent RF activity leaves the LED off.
Activity is held for 600 ms so individual packets remain visible. Yellow does
not prove reception by the drone, and blue does not prove an RTK fix.
Startup colours, white power-command flashes, red emergency status, and
supported LED-control command colours take precedence over RF activity.
The local `MAV_CMD_USER_2` power command is retained.
Use application-only firmware for Wi-Fi uploads and combined firmware for
USB/serial flashing at offset `0x0`.
