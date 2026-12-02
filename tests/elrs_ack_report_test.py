"""Test the production ELRSACK reporter and its MAVLink STATUSTEXT output."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'src/src/tx_main.cpp').read_text()
a=s.index('static void starboundRangerSendStatusText');b=s.index('static void starboundRangerReportRtcm',a)
code=r'''
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cassert>
#include <string>
#include <vector>
#include "common/mavlink.h"
static bool starboundRangerPilot=false;
constexpr int connected=1;
static int connectionState=connected;
static uint32_t nowMs=0;
static uint32_t millis(){return nowMs;}
static bool isArmed=false;
struct Sender{uint32_t bytes=0;uint32_t GetConfirmedBytes(){return bytes;}}DataUlSender;
struct USB{std::vector<std::vector<uint8_t>> packets;void write(const uint8_t*p,unsigned n){packets.emplace_back(p,p+n);}}usb;
static USB *TxUSB=&usb;
static std::string lastText(){
 mavlink_message_t m; mavlink_status_t st;bool valid=false;
 for(auto c:usb.packets.back())if(mavlink_parse_char(MAVLINK_COMM_1,c,&m,&st))valid=true;
 assert(valid && m.msgid==253 && m.compid==MAV_COMP_ID_TELEMETRY_RADIO);
 mavlink_statustext_t t{};mavlink_msg_statustext_decode(&m,&t);
 if(std::string(t.text).find("ELRSACK:")==0)assert(m.sysid==255); // MobileRTK _onMavlink gate
 else assert(m.sysid==1);
 return std::string(t.text);
}
'''+s[s.index('static uint16_t starboundRangerDlRemaining'):s.index('static void starboundRangerSendStatusText')]+s[a:b]+r'''
int main(){
 starboundRangerSendStatusText("X",MAV_SEVERITY_INFO);assert(lastText()=="X");usb.packets.clear();
 starboundRangerReportUplinkAck();assert(usb.packets.empty()); // broadcast
 starboundRangerPilot=true;connectionState=0;starboundRangerReportUplinkAck();assert(usb.packets.empty());
 connectionState=connected;starboundRangerDlHeaderLen=1;starboundRangerReportUplinkAck();assert(usb.packets.empty());
 starboundRangerDlHeaderLen=0;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=0");
 DataUlSender.bytes=62;nowMs=999;starboundRangerReportUplinkAck();assert(usb.packets.size()==1);
 nowMs=1000;starboundRangerDlRemaining=5;starboundRangerReportUplinkAck();assert(usb.packets.size()==1);
 starboundRangerDlRemaining=0;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=62");
 nowMs=4000;starboundRangerReportUplinkAck();assert(usb.packets.size()==2); // no zero-progress heartbeat: app can fall back
 starboundRangerPilot=false;DataUlSender.bytes=124;starboundRangerReportUplinkAck();assert(usb.packets.size()==2);
 starboundRangerPilot=true;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=124");
 nowMs+=1000;DataUlSender.bytes=0xffffffff;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=4294967295");
 nowMs+=1000;DataUlSender.bytes=12;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=12"); // MobileRTK re-baselines on wrap
 // Telemetry frames crossing RF-block boundaries must not starve reports.
 usb.packets.clear();nowMs+=1000;DataUlSender.bytes=20;
 mavlink_message_t hb;uint8_t wire[280];
 mavlink_msg_heartbeat_pack(1,1,&hb,MAV_TYPE_QUADROTOR,MAV_AUTOPILOT_ARDUPILOTMEGA,0,0,MAV_STATE_ACTIVE);
 auto len=mavlink_msg_to_send_buffer(wire,&hb);
 std::vector<uint8_t> incoming(wire,wire+len);incoming.insert(incoming.end(),wire,wire+len);
 starboundRangerWriteDownlink(incoming.data(),len+5);
 assert(starboundRangerDlHeaderLen!=0 || starboundRangerDlRemaining!=0);
 starboundRangerWriteDownlink(incoming.data()+len+5,len-5);
 std::vector<unsigned> messages;mavlink_message_t parsed; mavlink_status_t status;
 for(auto &part:usb.packets)for(auto c:part)if(mavlink_parse_char(MAVLINK_COMM_1,c,&parsed,&status))messages.push_back(parsed.msgid);
 assert((messages==std::vector<unsigned>{0,253,0}));

}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-Wno-address-of-packed-member','-fsanitize=address,undefined','-I'+str(root/'src/.pio/libdeps/Unified_ESP32_2400_TX_via_UART/c_library_v2'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('ELRSACK: wire format, Pilot-only gating, rate limit, stall fallback, frame boundaries and wrap passed')
