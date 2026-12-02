# Starbound RTK: broadcast and Pocket

Build the matching `reverting-receiver` Spectra and `starbound-ranger` Ranger
firmware. The new Ranger broadcast format requires the updated Spectra receiver;
update both ends together. Remote power hardware, wake packets, and Ranger LED
colors/flash handling are unchanged.

## USB-only fleet operation

Power Ranger without valid CRSF handset channels. It starts on the existing
fixed-channel 2.4 GHz 250 Hz broadcast profile. Spectra still boots in receive-only
broadcast mode, including after remote wake. The same fleet binding phrase/UID
must be configured on both ends.

Send MAVLink over USB at 460800 baud. Corrections must be `GPS_RTCM_DATA`
messages (normally MAVLink 2), not a raw NTRIP/RTCM byte stream. Light and other
MAVLink commands use the same input. Existing sleep/wake commands retain their
existing behavior. Wake temporarily pauses normal RF traffic and clears old
queued commands/corrections; resume sending fresh corrections afterward.

Broadcast has no ACKs, return telemetry, hopping, or stick output. Each complete
MAVLink frame is sent once using a versioned header, length, CRC16, and sequential
5-byte fragments at DATA package indices 64 onward. Spectra discards incomplete,
out-of-order, timed-out, or checksum-failing frames, then queues complete frames
atomically to ArduPilot. Broadcast packet loss means a correction can be lost;
there is no delivery guarantee or per-drone acknowledgement. Legacy short-frame
broadcast reception remains available on Spectra.

## Pocket and phone operation

1. On the selected Spectra's screen, select Pilot. Its existing screen → ArduPilot
   → ELRS UART command remains `MAV_CMD_USER_1`, param1=8, param2=0. Param2=2
   returns the receiver to broadcast. A receiver reboot restores broadcast.
2. Set the Pocket's external module to CRSF and connect Ranger. Receipt of fresh
   handset channel data switches Ranger to the 333 Hz eight-channel hopping
   MAVLink profile with 1:2 telemetry. Ranger latches Pilot until reboot; a stale
   or disconnected handset does not make it resume fleet broadcasting.
3. Connect the phone to Ranger USB and send MAVLink `GPS_RTCM_DATA`. Stick and
   acknowledged data packets share the uplink; flight-controller MAVLink returns
   on USB and supported telemetry is translated for the handset.

The selected receiver's saved Pilot binding must match Ranger. Only the intended
receiver should be in Pilot with that binding; the implementation does not add a
new vehicle-selection UI or automatically command a fleet receiver into Pilot.
Reboot Ranger without a handset to return to fleet broadcasting. Keep handset
channels fresh: Pilot RF transmission stops after one second without RC input.

## Correction processing and limits

Ranger reconstructs RTCM messages from MAVLink fragments, restores MAVLink 2's
trimmed trailing zeros, verifies the RTCM CRC, converts supported MSM7 observations
to MSM4, recalculates CRCs, and rewraps corrections. Signed MAVLink frames pass
unchanged rather than being converted and losing their signature.

A 24-frame queue prioritizes corrections but services waiting non-RTCM traffic
at least every fourth selected frame. An in-flight frame always finishes first.
Overflow evicts the oldest queued correction preferentially; incoming corrections
cannot evict a queue containing only commands. If the queue contains only commands,
a new command can still evict its oldest command. Overflow can lose individual
RTCM fragments; whole-epoch rate limiting is a separate best-effort policy.

The epoch pacing budget is 800 MAVLink bytes/s in 250 Hz broadcast mode and
650 bytes/s in Pilot. Broadcast has 1250 raw RF payload bytes/s before the new
per-frame header and padding. The budgets reserve capacity for commands but are
initial engineering limits, not measured field performance. The limiter bases
its next admission decision on the previous accepted epoch's size and elapsed
time; it is not a hard instantaneous cap. Non-MSM station messages bypass it.

`SBTX` MAVLink STATUSTEXT counters report input/conversion/skips/queue drops and
scheduled bytes every five seconds. These indicate transmitter processing, not
successful reception or an RTK fix. Plain-text periodic USB diagnostics require
`DEBUG_STARBOUND_RANGER`. Spectra includes broadcast transport rejection counts
in its existing CRC/error diagnostic count. Pilot UART assembly prevents local
RC/status messages from splitting relayed frames, and reports flow control at
20 Hz (broadcast remains 1 Hz).

## Validation

Receiver:

```sh
bash src/build.sh
c++ -std=c++11 -fsanitize=address,undefined -Isrc/include tests/starbound_broadcast_test.cpp -o /tmp/starbound-broadcast-test
/tmp/starbound-broadcast-test
python3 tests/receiver_mavlink_test.py
```

Ranger:

```sh
bash src/build.sh
python3 tests/rtk_forwarding_test.py
python3 tests/ranger_scheduler_test.py
python3 tests/ranger_heartbeat_test.py
python3 tests/ranger_mode_test.py
```

Run each branch's existing remote-power host test as described in `REMOTE_POWER.md`.
`src/elrsCombined.bin` is the combined serial image; use the build's
`.pio/build/<environment>/firmware.bin` for a Wi-Fi application update. The build
scripts print the serial offset. Do not interchange Ranger and Spectra images.

Before flight, bench-check USB-only corrections plus light/sleep/wake commands,
correction age/RTK fix on multiple receivers, Pocket stick latency and failsafe
under continuous phone corrections, screen mode changes, and loss/reconnection of
the handset. Host tests and builds do not verify RF range, actual RTK fixes, phone
USB compatibility, or the screen/ArduPilot integration on hardware.

## Audit hardening

USB frame assembly tolerates up to one second between reads. RTCM fragment
assemblies must retain the same sender and sequence and finish without a gap
longer than two seconds. Invalid MAVLink 2 correction checksums are
dropped, rather than admitted as ordinary command traffic. Signed corrections
retain their original bytes but are still classified as corrections for queue
priority, eviction, and expiry. Queued corrections
older than two seconds are discarded before selection; an in-flight transfer
still follows ELRS acknowledgement/resynchronization behavior.

Receiver UART assembly rejects oversized transport lengths and abandons partial
frames after a two-second gap. Resetting the ELRS receiver clears its completed
packet flag, preventing stale delivery after mode/wake resets. Host tests now
exercise the real StubbornSender/Receiver with packet and acknowledgement loss.

Ranger wake and receiver-Wi-Fi guards use CRC-validated autopilot heartbeats.
A known armed state remains guarded if telemetry disappears; a fresh disarmed
heartbeat takes precedence over CH5, which can be a flight-mode switch. With no
fresh disarmed heartbeat and no known armed state, the handset remains the
fallback. Wake resets partial downlink parsing state as well as correction queues.

Both branches also include `tests/stubborn_reset_test.cpp`; build it with the
`StubbornSender` and `StubbornReceiver` implementation files and include paths.
This regression exercises reset after completion and delivery under packet/ACK
loss using the production transport classes.

Pilot recovery also distinguishes a successfully delivered ELRS block from a
block abandoned after acknowledgement failures. Ranger drops the remainder of
that MAVLink frame after resynchronization; Spectra clears its partial frame on
the matching RF resync marker before processing new data. This prevents later
blocks being appended across a missing block. The affected message is lost;
the next fresh message starts cleanly. The resync path is covered by the real
StubbornSender test and the production scheduler/receiver assembly tests.

## MobileRTK ELRSACK flow control

In connected Pilot mode Ranger emits MAVLink STATUSTEXT messages of the exact
form `ELRSACK:bytes=N`, from system ID 255 as required by MobileRTK. It sends an initial baseline, then at most once per second
when the counter advances. The counter includes only payload bytes acknowledged
by ELRS's uplink sender (including MAVLink block headers); retransmissions,
padding, terminal empty packets, and unacknowledged/aborted bytes do not count.
It persists across link and wake resets and wraps as an unsigned 32-bit value;
MobileRTK already re-baselines when a counter decreases.

Reports are inserted only between complete downlink MAVLink frames, including
frame boundaries inside radio blocks so continuous telemetry cannot starve them. No ELRSACK
messages are emitted in broadcast mode or while disconnected. If confirmation
stops, ACK reports stop too. Broadcast continues to use the app's existing
non-ACK pacing.

Pilot also emits `ELRSFLOW:pending=N` every 250 ms (system 255, component 68).
This reports post-conversion queued MAVLink bytes, the whole active frame, and
incomplete USB/RTCM input. Partial RTCM reservations expire after two seconds.
These reports share ACK's connected-Pilot gate and safe USB frame boundaries.
They are queue availability signals, **not delivery acknowledgements**. They
continue when the ACK counter is unchanged, allowing an empty/thinned queue to
release host reservations without fabricating delivery.

Updated MobileRTK replaces its workload estimate from each snapshot, reserving
all outstanding USB writes plus writes completed since the preceding snapshot
(they may still be in transit).
This bounds conservative double-counting to one report interval, instead of
accumulating original-USB versus compressed-RF byte debt. After 1.5 seconds of
missing snapshots it falls back to 300 B/s; a session with no Pilot reports keeps
the original 900 B/s broadcast pacing. Older firmware uses timed pacing rather
than subtracting incompatible ACK byte units. Update MobileRTK and Ranger together.

ACK counts still reflect actual RF transport receipt, not ArduPilot GPS injection
or an RTK fix. Receiver Wi-Fi control bytes also count when genuinely acknowledged.
MobileRTK displays live progress age and confirmed transport throughput separately
from queue pacing; absence of reports alone cannot positively identify broadcast.

Regression tests: `tests/elrs_ack_test.cpp` (link the StubbornSender/Receiver
implementations) and `python3 tests/elrs_ack_report_test.py`. They cover packet
and ACK loss, duplicate ACKs, aborts, link reset, terminal packets, broadcast
silence, report throttling, MAVLink frame boundaries, counter wrap, and the exact
MobileRTK message format. Spectra needs no protocol changes.

Cross-repository wire check (optional Dart SDK and MobileRTK checkout):
`python3 tests/elrs_ack_report_test.py --mobile-rtk /path/to/MobileRTK --dart /path/to/dart`.
This passes actual production Ranger USB output, including interleaved telemetry,
through MobileRTK's production decoder and flow accounting at five USB chunk sizes.
