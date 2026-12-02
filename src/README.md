For paired broadcast RTK and Pocket/phone operation, see [RTK.md](RTK.md).

Run `./build.sh` to create `elrsCombined.bin` for the RadioMaster Ranger Nano.

The build automatically selects the Ranger Nano hardware and enables the
Starbound transmit-only broadcast mode. Flash the combined image at offset
`0x0`.

The shared broadcast identity is configured by `MY_BINDING_PHRASE` in
`user_defines.txt`. The Ranger and every Starbound receiver must use the same
phrase.

## Remote ON for the sleeping Spectra receiver

This Ranger build includes the wake protocol used on `reverting-receiver`
(receiver commit `dfadedd9`). Send the following over USB at 460800 baud:

```python
master.mav.command_long_send(0, 0, 246, 0, 127, 0, 0, 0, 0, 0, 0)
```

The Ranger pauses normal broadcast traffic for 13 seconds and repeats wake
packets on 2445 MHz, matching the receiver's autonomous 10-second sleep /
1-second listen cycle. Both MAVLink1 and MAVLink2 ON frames are accepted, even
when split across USB reads. Broadcast runs for the entire interval so every
receiver has a chance to listen. The receiver validates the matching binding
UID and packet checksums before raising GPIO0. Broadcast does not acknowledge
which receivers woke; verify on the drones. Retry ON if RF interference prevents
reception. Normal broadcast resumes afterward with the existing RF power/rate.
During the entire wake operation, the Nano status LED flashes blue, cyan,
magenta, and white with dark gaps (100 ms on / 100 ms off). It returns to normal
status when the burst completes or is cancelled. This indicates wake transmission
activity, not confirmation that a receiver powered on.

OFF (`246 / param1=126`) and LED commands retain their normal forwarding paths.
Only the STM32 authorizes receiver shutdown. Old queued packets are discarded
at wake start to prevent replaying an old OFF after power-up. USB input arriving
during the wake burst is discarded; resend color/other commands afterward.
Wake is refused when the transmitter armed flag is set or during update/binding.

Wake support is automatic with `STARBOUND_RANGER`, including direct PlatformIO
builds. `bash src/build.sh` builds the Ranger Nano and creates the full serial
image `src/elrsCombined.bin` (when run from the repository root). Flash at 0x0.
Use the application-only `.pio/build/Unified_ESP32_2400_TX_via_UART/firmware.bin`
for Wi-Fi updating. Neither build command flashes hardware by itself.

To build and upload with an explicit Nano hardware configuration, close Designer's
serial connection, then run from the repository root:

```sh
bash src/build.sh --upload /dev/cu.SLAB_USBtoUART
```

Use your actual serial port. Reconnect Designer afterward. Its Ranger RX log
shows `wakefw=4` in the regular `SBDBG` lines for this diagnostic build.
The command format has been checked against Designer's actual Rust packet builder
and its exact 45-byte ON packet is covered by the host parser regression test.

Wake diagnostics are ASCII `SBWAKE` lines, compatible with Designer's ELRS
diagnostic reader. Expect `state=received`, `state=started`, `state=sending`
with increasing `sent=` counts, then `state=burst_complete`. `sent` counts
radio TX_DONE completions, not receiver acknowledgements. The ordinary RF/done
counters also count wake packets and update during the burst. A rejected command
reports `blocked_armed`, `blocked_binding`, `blocked_hardware`, or `blocked_mode`;
failed radio configuration reports `radio_setup_failed`. No transmissions over
the entire burst reports `no_packets_sent`. Capture these lines if the LED does
not animate or the receiver does not wake; a USB write alone is not proof of RF TX.

## USB power command

Send a MAVLink `COMMAND_LONG` over the Ranger USB connection at 460800 baud:

- Command: `MAV_CMD_USER_2` (`31011`)
- `param1`: requested RF power in milliwatts
- Allowed values: `25`, `50`, `100`, `250`, `500`, or `1000`
- Target system: `255`
- Target component: `MAV_COMP_ID_TELEMETRY_RADIO` (`68`)

The Ranger applies and saves a valid setting, flashes white, and responds with
`COMMAND_ACK`/`MAV_RESULT_ACCEPTED`. An unsupported value returns
`MAV_RESULT_DENIED`. This command is handled locally and is not broadcast to
the receivers.

Wake revision 3 also dispatches ON directly from the existing Ranger CRC-checked
COMMAND_LONG handler. Accepted ON frames are consumed locally instead of queued
as a single normal broadcast packet. This supports full and zero-trimmed MAVLink2
payloads; OFF/color forwarding is unchanged.

Wake revision 4 reopens the MCU SPI bus before reconfiguring its pins, ensuring
hardware chip-select is reattached when entering wake mode. The radio is not
reset, so its retained FIFO survives MCU wake. The receiver needs the same HAL
fix when switching from normal operation into duty-cycled listening.
