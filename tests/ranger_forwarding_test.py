"""Exercise the production Ranger stream parser with host stubs for its consumers."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "src/src/tx_main.cpp").read_text()
start = source.index("static void starboundRangerObserveMavlink(")
end = source.index("\n// Tracks MAVLink frame boundaries", start)
harness = r'''
#include <cassert>
#include <cstdint>
#include <vector>
#include "common/mavlink.h"
static uint8_t starboundRangerMavlinkFrame[280];
static uint16_t starboundRangerMavlinkFrameLen = 0;
static uint32_t starboundRangerMavlinkLastByteUs = 0;
static uint32_t starboundRangerParserResets = 0, starboundRangerUsbBytes = 0;
static uint32_t starboundRangerMavlinkFrames = 0;
static uint32_t micros() { return 1000; }
static std::vector<std::vector<uint8_t>> queued;
static bool starboundRangerInspectMavlinkFrame(const uint8_t *, uint16_t) { return false; }
static void starboundRangerQueueMavlinkFrame(const uint8_t *p, uint16_t n, bool) {
    queued.emplace_back(p, p + n);
}
static uint16_t starboundRangerMavlink2Crc(const uint8_t *, uint8_t, uint8_t) { return 0; }
static void starboundRangerHandleRtcmFrame(const uint8_t *, uint8_t) { assert(false); }
'''
harness += source[start:end]
harness += r'''
int main() {
    for (bool v1 : {false, true}) {
        mavlink_get_channel_status(MAVLINK_COMM_0)->flags = v1 ? MAVLINK_STATUS_FLAG_OUT_MAVLINK1 : 0;
        for (float action : {126.0f, 127.0f}) {
            mavlink_message_t msg;
            mavlink_msg_command_long_pack(255, 190, &msg, 0, 0, 246, 0, action, 0, 0, 0, 0, 0, 0);
            uint8_t wire[MAVLINK_MAX_PACKET_LEN];
            const auto n = mavlink_msg_to_send_buffer(wire, &msg);
            assert(wire[0] == (v1 ? 0xfe : 0xfd));
            for (unsigned split = 0; split <= n; ++split) {
                queued.clear();
                starboundRangerMavlinkFrameLen = 0;
                starboundRangerObserveMavlink(wire, split);
                starboundRangerObserveMavlink(wire + split, n - split);
                assert(queued.size() == 1);
                assert(queued[0] == std::vector<uint8_t>(wire, wire + n));
            }
            queued.clear();
            for (unsigned i = 0; i < n; ++i) starboundRangerObserveMavlink(wire + i, 1);
            assert(queued.size() == 1 && queued[0] == std::vector<uint8_t>(wire, wire + n));
        }
    }
}
'''
with tempfile.TemporaryDirectory(prefix="ranger-forwarding-") as directory:
    path = Path(directory)
    (path / "test.cpp").write_text(harness)
    subprocess.run([
        "c++", "-std=c++11", "-Wno-address-of-packed-member",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-I" + str(root / "src/.pio/libdeps/Unified_ESP32C3_2400_RX_via_UART/c_library_v2"),
        str(path / "test.cpp"), "-o", str(path / "test"),
    ], check=True)
    subprocess.run([str(path / "test")], check=True)
print("Ranger parser: MAVLink1/2 ON/OFF forwarding preserved at every split boundary")
