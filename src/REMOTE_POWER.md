# Spectra remote power

RemoteOnOff is ESP32-C3 GPIO0 (board pin 4), active HIGH. GPIO19 has no remote-power role. SX1281 DIO1 is GPIO1, with the board's external 100 kΩ pulldown. Both chips must stay powered while the STM32/drone supply is switched off.

## MAVLink interface

Pilot/Broadcast selection is unchanged: `MAV_CMD_USER_1` (31010), param1=8, param2=0/2.

Power uses **COMMAND_LONG**, command **246**, param1 **127=ON**, **126=OFF**. The remaining parameters are zero. System/component targets 0/0 broadcast to the fleet:

```python
# Wake the fleet; send to the transmitter's MAVLink USB/backpack input.
master.mav.command_long_send(0, 0, 246, 0, 127, 0, 0, 0, 0, 0, 0)
# Request shutdown; ArduPilot decides and sends its own command back over UART.
master.mav.command_long_send(0, 0, 246, 0, 126, 0, 0, 0, 0, 0, 0)
```

RF OFF frames are forwarded verbatim to ArduPilot. They never call the local power controller. A shutdown is accepted only on the wired UART from component 1 and the system ID learned from an autopilot heartbeat. The target must be broadcast or the local system, with component 0, 1, or 240. An echoed GCS frame retains its GCS sender ID and is rejected. The existing ArduPilot `handle_preflight_reboot` branch for param1=126 already sends the expected autopilot-origin broadcast after rejecting armed/flying shutdowns.

The receiver must be bound (or have a configured fleet UID), have the Spectra pin mapping, and not be in binding/update/failure mode to enter remote-off. Shutdown is deferred out of the serial parser into the main loop.

## Off and wake sequence

1. Store a checksummed OFF state, fleet UID, model ID and vehicle system ID in RTC memory and NVS. NVS is written on state transitions, not on each listen interval. If the OFF write fails, leave the drone powered.
2. Stop ELRS timers/devices and Wi-Fi. Configure a dedicated SX1281 wake profile and duty cycle. Float UART pins to avoid back-powering STM32.
3. Drive and hold GPIO0 LOW. Hold SX1281 reset and chip-select HIGH. Enter deep sleep with GPIO1 level-HIGH wake enabled.
4. SX1281 listens for 1 second, sleeps for 10 seconds, and repeats autonomously. The ESP32 does not wake on a timer for healthy listening cycles. `SetRxDutyCycle` starts with the receive window; preamble detection can extend reception.
5. RX-done or packet-error interrupts wake the ESP32. Its early boot path preserves GPIO0 LOW and reads the retained SX1281 FIFO **before any radio reset**. A matching remote-on packet enables GPIO0; bad packets rearm the radio and return to deep sleep.
6. Normal ELRS setup resumes after a valid wake. Spectra boots in 333 Hz Pilot mode; the existing mode command can select Broadcast mode.

A true power-on starts HIGH. Software/watchdog resets while OFF recover the state from RTC/NVS and remain LOW. Any non-power-on reset with an unreadable/corrupt record fails closed. An inconsistent ON record on a deep-sleep wake also fails closed. If no valid record can be recovered, a power cycle is required; firmware never guesses ON. Radio configuration is checked by reading its firmware revision, packet type and payload length before arming the duty cycle. Hardware/configuration failures during off-mode recovery keep GPIO0 LOW and retry after 10 seconds. Firmware cannot guarantee pad voltage before the ESP32 boot code runs or during supply collapse; verify the board's reset behavior electrically.

## Transmitter wake transport

Build with `STARBOUND_WAKE_TX` on an ESP32/SX128x transmitter. The wake parser has independent USB/backpack state and accepts fragmented MAVLink frames. OFF and mode-selection commands do not start wake transmission.

A valid ON command temporarily suspends normal ELRS operation and sends a **13-second burst** of short wake packets on **2445 MHz, LoRa SF7, 800 kHz BW, CR 4/5, 12-symbol preamble, implicit 16-byte payload, hardware CRC enabled**. It uses the configured TX power and the existing LBT check when enabled. Radio ownership is serialized with Wi-Fi/BLE transitions, binding and power adjustments on the other CPU core. A requested Wi-Fi/BLE transition cancels the burst and is preserved when releasing the radio. Binding/calibration requests during a burst must be retried after it ends. A standalone transmitter can start a burst directly from a validated ON command without relying on the separate MAVLink autodetection parser. The transmitter restores its original rate and calibrated power afterward. Wake bursts are refused while the transmitter's armed flag is set, during binding, or in update/failure modes. Airport mode is not supported.

All fleet receivers and the transmitter need the same configured UID/binding phrase. RX uses its configured fleet UID even when shutdown happens in individually bound Pilot mode. Without a configured fleet UID it uses the current bound UID. Broadcast wakes ignore individual model/system IDs but still require the matching UID and valid packet checksums. Directed wakes also check the vehicle system/model IDs.

Broadcast transmission always runs for the full duration and receivers do not acknowledge it, avoiding fleet ACK collisions or early termination after only one drone wakes. Directed wake packets receive an ACK and may finish early. Reception is not guaranteed in interference; another ON command retries. Old uplink/downlink transfers and queued UART traffic are cleared before the burst, preventing an unacknowledged OFF command from shutting the drone down again after wake. UART input is drained/discarded during the burst; normal UART/RF service is paused. Resend any commands issued during those 13 seconds. A broadcast burst does not report which drones woke; confirm using subsequent heartbeats.

Wake packet format: `SBPW`, version 1, action 1=ON / 2=ACK, six-byte UID, model ID, system ID (0=broadcast), CRC-16/CCITT-FALSE over the first 14 bytes, big-endian. UID/checksum validation is **not cryptographic authentication or replay protection**; binding UIDs are not secret keys.

## Build and verification

```sh
# From repository root; RX combined image is src/elrsCombined.bin (offset 0x0).
bash src/build.sh
# Build both full serial images in src/firmware/serial (both offset 0x0).
bash src/build-serial.sh
# RadioMaster Ranger default; optional argument selects another ESP32 TX board profile.
# The default Ranger profile enables both STARBOUND_RANGER and STARBOUND_WAKE_TX.
bash src/build-tx.sh
# TX application image (use its normal ELRS updater):
# src/.pio/build-wake-tx/Unified_ESP32_2400_TX_via_UART/firmware.bin

c++ -std=c++11 -Wno-address-of-packed-member -Isrc/include \
  -Isrc/.pio/libdeps/Unified_ESP32C3_2400_RX_via_UART/c_library_v2 \
  tests/remote_power_test.cpp -o /tmp/remote-power-test
/tmp/remote-power-test
python3 tests/ranger_forwarding_test.py
```

Host tests cover reset policies, every single-bit corruption of ON/OFF records, the standard CRC check vector, wired-vs-RF authorization, sender/target checks, mode-command isolation, corrupted and fragmented MAVLink, packet integrity, directed addressing and fleet broadcast validation. Builds do not substitute for bench validation.

Before deployment, scope GPIO0 during cold boot, shutdown, invalid-packet wake, valid wake and watchdog/reset recovery. Confirm RF OFF alone leaves GPIO0 HIGH, and the autopilot-origin serial OFF drives it LOW. Measure the 1-second RX / 10-second sleep pattern, total standby current, UART leakage, and wake reliability across all sleep phases. Test several receivers with different system/model IDs in the same broadcast burst. No hardware flashing or current measurements are performed by these build scripts.

Hardware references: [Semtech SX1280/81 datasheet](https://media.digikey.com/pdf/Data%20Sheets/Semtech%20PDFs/SX1280-81_Rev3.2_Mar2020.pdf), sections 11.6.6–11.6.7 and 11.8.2 (implicit-header receive length is read from register 0x901); [ESP32-C3 sleep modes](https://docs.espressif.com/projects/esp-idf/en/v4.4.6/esp32c3/api-reference/system/sleep_modes.html).
