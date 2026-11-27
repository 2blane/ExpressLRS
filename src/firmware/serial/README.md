# Serial flashing images

Both files are complete images. Flash the appropriate file at **0x0** using
USB/serial download mode. They include the bootloader, partition table, OTA
initialization data, application, and appended ELRS hardware/options data.
These combined files are not for the ELRS Wi-Fi updater.

| Device | Chip | File |
| --- | --- | --- |
| Starbound Spectra receiver | ESP32-C3 | `Starbound-Spectra-RemotePower-Serial.bin` |
| RadioMaster Ranger transmitter | ESP32 | `Starbound-Ranger-RTK-RemoteWake-Serial.bin` |

Example commands (replace `SERIAL_PORT` with the device's actual port):

```sh
python -m esptool --chip esp32c3 --port SERIAL_PORT write_flash 0x0 Starbound-Spectra-RemotePower-Serial.bin
python -m esptool --chip esp32 --port SERIAL_PORT write_flash 0x0 Starbound-Ranger-RTK-RemoteWake-Serial.bin
```

Run these commands from this folder using a Python environment with esptool.
The transmitter image is for the RadioMaster Ranger profile, not another
transmitter's hardware layout. Existing NVS settings are not factory-reset
by these images; a saved binding must match the fleet binding.

Receiver: 333 Hz Pilot default, GPIO0 RemoteOnOff, GPIO1 radio wake, authorized
STM32 UART OFF only, 10-second sleep / 1-second radio listen, validated ON wake.
Transmitter: Ranger RTK forwarding plus the dedicated 13-second broadcast wake
burst. MAVLink1/2 power commands are supported. Pilot/Broadcast commands remain
31010 / param1=8 / param2=0 or 2; power commands are COMMAND_LONG 246 /
param1=127 (ON) or 126 (OFF).

Rebuild from repository root with `bash src/build-serial.sh`.
Check file integrity from this folder with `shasum -a 256 -c SHA256SUMS`.

Validation: both PlatformIO builds passed; remote power protocol/state tests
and production Ranger stream-parser regression tests passed with address and
undefined-behavior sanitizers. Image component offsets, chip IDs, partition
capacity, hardware configuration, and matching configured binding IDs checked.
No boards were flashed. Electrical GPIO behavior, sleep current, and end-to-end
radio wake reliability still require bench validation as described in
`../../REMOTE_POWER.md`.
