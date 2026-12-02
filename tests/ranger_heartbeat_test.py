"""Arming guards use complete, CRC-validated autopilot heartbeats."""
from pathlib import Path
import tempfile,subprocess
root=Path(__file__).resolve().parents[1];s=(root/'src/src/tx_main.cpp').read_text()
a=s.index('static uint16_t starboundRangerDlRemaining');b=s.index('static void starboundRangerSendStatusText',a)
code=r'''
#include <cstdint>
#include <cassert>
#include "common/mavlink.h"
static bool isArmed=false;
static uint32_t nowMs=10000;
static uint32_t millis(){return nowMs;}
'''+s[a:b]+r'''
int main(){
 mavlink_message_t msg;uint8_t wire[280];
 mavlink_msg_heartbeat_pack(1,1,&msg,MAV_TYPE_QUADROTOR,MAV_AUTOPILOT_ARDUPILOTMEGA,MAV_MODE_FLAG_SAFETY_ARMED,0,MAV_STATE_ACTIVE);
 auto n=mavlink_msg_to_send_buffer(wire,&msg);
 starboundRangerTrackDownlink(wire,n-1);assert(!starboundRangerVehicleIsArmed());
 starboundRangerTrackDownlink(wire+n-1,1);assert(starboundRangerVehicleIsArmed());
 nowMs+=10000;assert(starboundRangerVehicleIsArmed());
 mavlink_msg_heartbeat_pack(1,1,&msg,MAV_TYPE_QUADROTOR,MAV_AUTOPILOT_ARDUPILOTMEGA,0,0,MAV_STATE_ACTIVE);
 n=mavlink_msg_to_send_buffer(wire,&msg);wire[n-1]^=1;
 starboundRangerTrackDownlink(wire,n);assert(starboundRangerVehicleIsArmed());
 wire[n-1]^=1;isArmed=true;starboundRangerTrackDownlink(wire,n);
 assert(!starboundRangerVehicleIsArmed()); // fresh disarmed heartbeat beats flight-mode CH5
 nowMs+=3001;assert(starboundRangerVehicleIsArmed()); // stale disarmed falls back
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-Wno-address-of-packed-member','-fsanitize=address,undefined','-I'+str(root/'src/.pio/libdeps/Unified_ESP32_2400_TX_via_UART/c_library_v2'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('Validated heartbeat arming guards: passed')
