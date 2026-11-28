# Spectra receiver remote power

This branch preserves its existing receiver modes and command forwarding.
GPIO0 (ESP32-C3FH4 pin 4) is RemoteOnOff, active HIGH. SX1281 DIO1 connects
to GPIO1 with the external 100 kOhm pulldown. ESP32 and radio remain powered.

- Battery power-on: drive GPIO0 HIGH at the beginning of firmware setup.
- Shutdown: accept COMMAND_LONG 246, param1=126 only from the wired STM32
  parser, component 1, with the system ID previously learned from its heartbeat.
  Target system must be broadcast or local; target component must be 0, 1 or 240.
- Over-air OFF is forwarded to STM32 and cannot directly shut down the receiver.
  Serial ON (param1=127) does not shut down an already-running receiver.
- Persist OFF state and identity in checksummed RTC memory and NVS, stop normal
  radio operation/Wi-Fi, float the STM32 UART pins, hold GPIO0 LOW, and deep-sleep.
  An NVS write failure leaves power ON instead of entering an unrecorded OFF state.
- SX1281 autonomously alternates 1 second RX and 10 seconds sleep. The hardware
  command starts with RX; preamble detection can extend a listen window. ESP32
  stays asleep through those cycles and wakes on GPIO1 HIGH when a packet arrives.
- On MCU wake, read the retained radio packet before resetting the radio. Only a
  valid ON wake packet with matching fleet identity raises GPIO0. Invalid packets
  rearm listening and return to sleep with GPIO0 LOW.
- Watchdog/software resets while OFF remain OFF. Corrupt state fails closed;
  radio failures retry after 10 seconds with power LOW. A true battery power
  cycle starts ON. Firmware cannot control pad voltage before boot code executes.

## Transmitter compatibility

Use the earlier **remote-wake-capable Ranger firmware** (STARBOUND_WAKE_TX).
This receiver-only change does not add wake support to this branch's transmitter.
Normal ELRS traffic alone cannot wake the sleeping receiver.

Send the transmitter `COMMAND_LONG 246, param1=127` (targets 0/0 for fleet ON).
It must send the dedicated 13-second wake burst: 2445 MHz, LoRa SF7, 800 kHz BW,
CR 4/5, preamble 12, normal IQ, implicit 16-byte payload, hardware CRC.
The packet is `SBPW`, version 1, action 1, UID[6], model, system (0=broadcast),
CRC16/CCITT-FALSE over the first 14 bytes. Directed ACK uses action 2; broadcast
wakes are not acknowledged. UID/CRC validation is not cryptographic authentication.
RX and TX must share a binding UID. Pilot/Broadcast commands remain unchanged:
31010, param1=8, param2=0/2.

## Build and checks

From repository root:

```sh
bash src/build.sh
c++ -std=c++11 -Wall -Wextra -Wno-address-of-packed-member \
  -fsanitize=address,undefined -fno-omit-frame-pointer -Isrc/include \
  -Isrc/.pio/libdeps/Unified_ESP32C3_2400_RX_via_UART/c_library_v2 \
  tests/remote_power_test.cpp -o /tmp/remote-power-test
/tmp/remote-power-test
```

The build generates `src/elrsCombined.bin`, a complete serial image for offset
0x0. The application-only `.pio/build/Unified_ESP32C3_2400_RX_via_UART/firmware.bin`
is suitable for Wi-Fi update. Neither command flashes hardware.

Bench checks: cold boot HIGH; over-air OFF leaves HIGH; autopilot serial OFF
sets LOW; 10-second sleep / 1-second radio RX; malformed/wrong-UID packets keep
LOW; valid ON sets HIGH and restores the existing receiver mode. Also scope
GPIO0 during reset recovery and measure current/UART leakage while OFF.

The ESP32 uses the documented [C3 deep-sleep GPIO wake API](https://docs.espressif.com/projects/esp-idf/en/v4.4.6/esp32c3/api-reference/system/sleep_modes.html).

SPI reinitialization closes the MCU bus before reconfiguring its pins, ensuring
hardware chip-select is reattached when entering wake listening. It does not
reset the SX1281 or discard its retained packet. Use this updated receiver
alongside Ranger wake revision 4.
