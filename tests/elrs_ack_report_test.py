"""Test the production ELRSACK reporter and its MAVLink STATUSTEXT output."""
from pathlib import Path
import subprocess,tempfile,argparse
args = argparse.ArgumentParser()
args.add_argument('--mobile-rtk', type=Path)
args.add_argument('--dart', default='dart')
options = args.parse_args()
root=Path(__file__).resolve().parents[1];s=(root/'src/src/tx_main.cpp').read_text()
a=s.index('static void starboundRangerSendStatusText');b=s.index('static void starboundRangerReportRtcm',a)
code=r'''
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cassert>
#include <string>
#include <vector>
#include <algorithm>
#include "common/mavlink.h"
static bool starboundRangerPilot=false;
constexpr int connected=1;
static int connectionState=connected;
static uint32_t nowMs=0;
static uint32_t millis(){return nowMs;}
static bool isArmed=false;
struct Sender{uint32_t bytes=0;uint32_t GetConfirmedBytes(){return bytes;}}DataUlSender;
static unsigned starboundRangerMavlinkFrameLen=3,starboundRangerRtcmBufLen=100;
static int starboundRangerRtcmNextFragment=0;
static uint32_t starboundRangerRtcmLastFragmentMs=0;
static unsigned starboundRangerActiveFrameSize=80;
constexpr unsigned STARBOUND_RANGER_QUEUE_DEPTH=24;
struct Frame{unsigned size;};
static Frame starboundRangerQueue[24]={{200},{150}};
static unsigned starboundRangerQueueCount=2,starboundRangerQueueRead=0;
static void noInterrupts(){} static void interrupts(){}
static std::vector<std::vector<uint8_t>> flows;
static std::vector<uint8_t> wireOutput;
struct USB{std::vector<std::vector<uint8_t>> packets;void write(const uint8_t*p,unsigned n){wireOutput.insert(wireOutput.end(),p,p+n);const char *tag="ELRSFLOW:";
 if(std::search(p,p+n,tag,tag+9)!=p+n)flows.emplace_back(p,p+n);
 else packets.emplace_back(p,p+n);}}usb;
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
 starboundRangerReportUplinkAck();assert(usb.packets.empty() && flows.empty()); // broadcast
 starboundRangerPilot=true;connectionState=0;starboundRangerReportUplinkAck();assert(usb.packets.empty());
 connectionState=connected;starboundRangerDlHeaderLen=1;starboundRangerReportUplinkAck();assert(usb.packets.empty());
 starboundRangerDlHeaderLen=0;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=0");
 assert(flows.size()==1);
 auto saved=usb.packets;usb.packets=flows;
 // Same source ID and MAVLink wire encoding as ACK; snapshot includes the
 // complete active frame, queued frames and incomplete USB/RTCM input.
 mavlink_message_t fm; mavlink_status_t fs; bool ok=false;
 for(auto c:flows.back())if(mavlink_parse_char(MAVLINK_COMM_1,c,&fm,&fs))ok=true;
 assert(ok && fm.sysid==255 && fm.compid==68 && fm.msgid==253);
 mavlink_statustext_t ft{};mavlink_msg_statustext_decode(&fm,&ft);
 assert(std::string(ft.text)=="ELRSFLOW:pending=533");
 usb.packets=saved;
 nowMs=249;starboundRangerReportUplinkAck();assert(flows.size()==1);
 nowMs=250;starboundRangerReportUplinkAck();assert(flows.size()==2);

 DataUlSender.bytes=62;nowMs=999;starboundRangerReportUplinkAck();assert(usb.packets.size()==1);
 nowMs=1000;starboundRangerDlRemaining=5;starboundRangerReportUplinkAck();assert(usb.packets.size()==1);
 starboundRangerDlRemaining=0;starboundRangerReportUplinkAck();assert(lastText()=="ELRSACK:bytes=62");
 nowMs=4000;starboundRangerReportUplinkAck();assert(usb.packets.size()==2); // no zero-progress heartbeat: app can fall back
 const auto flowCount=flows.size();
 starboundRangerPilot=false;DataUlSender.bytes=124;starboundRangerReportUplinkAck();assert(usb.packets.size()==2 && flows.size()==flowCount);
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
 nowMs+=250;starboundRangerActiveFrameSize=0;starboundRangerQueueCount=0;
 starboundRangerMavlinkFrameLen=0; // old incomplete RTCM must expire
 starboundRangerReportUplinkAck();
 ok=false;for(auto c:flows.back())if(mavlink_parse_char(MAVLINK_COMM_1,c,&fm,&fs))ok=true;
 assert(ok);mavlink_msg_statustext_decode(&fm,&ft);
 assert(std::string(ft.text)=="ELRSFLOW:pending=0");
 const auto disconnectedFlows=flows.size();connectionState=0;nowMs+=1000;
 starboundRangerReportUplinkAck();assert(flows.size()==disconnectedFlows);
 const auto ackCount=usb.packets.size();connectionState=connected;
 starboundRangerReportUplinkAck();
 assert(flows.size()==disconnectedFlows+1 && usb.packets.size()==ackCount);
 // Reconnection restores queue pacing without inventing radio delivery.
 nowMs+=1000;DataUlSender.bytes+=10;starboundRangerReportUplinkAck();
 assert(lastText()=="ELRSACK:bytes=30");
 fwrite(wireOutput.data(),1,wireOutput.size(),stdout);

}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-Wno-address-of-packed-member','-fsanitize=address,undefined','-I'+str(root/'src/.pio/libdeps/Unified_ESP32_2400_TX_via_UART/c_library_v2'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 result = subprocess.run([str(p/'test')],check=True,stdout=subprocess.PIPE)
 if options.mobile_rtk:
  (p/'wire.bin').write_bytes(result.stdout)
  mobile = options.mobile_rtk.resolve()
  dart = "import 'dart:io';\nimport 'dart:typed_data';\n"
  dart += "import '" + (mobile/'lib/core/mavlink.dart').as_uri() + "';\n"
  dart += "import '" + (mobile/'lib/core/uplink_flow.dart').as_uri() + "';\n"
  dart += r'''
void main(List<String> args) {
 final wire = File(args.single).readAsBytesSync();
 for (final chunk in [1, 3, 17, 64, wire.length]) {
  final decoder = MavDecoder();
  final flow = UplinkFlow();
  final pending = <int>[];
  final ack = <int>[];
  var time = DateTime(2026);
  for (var i = 0; i < wire.length; i += chunk) {
   final end = i + chunk < wire.length ? i + chunk : wire.length;
   for (final message in decoder.add(Uint8List.sublistView(wire, i, end))) {
    if (message.id != 253 || message.system != 255 || message.component != 68) continue;
    final queued = elrsPendingBytes(message);
    if (queued != null) {
     pending.add(queued);flow.queueReport(queued, time);
    }
    final confirmed = elrsAckBytes(message);
    if (confirmed != null) {
     ack.add(confirmed);flow.acknowledge(confirmed, time);
    }
    time = time.add(const Duration(seconds: 1));
   }
  }
  assert(pending.first == 533 && pending.last == 0);
  assert(ack.join(',') == '0,62,124,4294967295,12,20,30');
  assert(flow.pending == 0 && flow.ackBytes == 30);
 }
 print('Production Ranger USB bytes decoded by MobileRTK across five USB chunk sizes: passed');
}
'''
  (p/'interop.dart').write_text(dart)
  subprocess.run([options.dart,'--enable-asserts',str(p/'interop.dart'),str(p/'wire.bin')],check=True)
print('ELRSFLOW queue snapshots and ELRSACK: wire format, Pilot-only gating, rate limit, stall fallback, frame boundaries and wrap passed')
