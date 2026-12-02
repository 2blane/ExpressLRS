"""Exercise the production queue and both RF packetizers with host radio stubs."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];src=(root/'src/src/tx_main.cpp').read_text()
def part(a,b): return src[src.index(a):src.index(b,src.index(a))]
code=r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <vector>
#include "starbound_broadcast.h"
#define ICACHE_RAM_ATTR
#define ELRS_DATA_UL_BUFFER 65
#define CRSF_PAYLOAD_SIZE_MAX 60
#define CRSF_FRAME_NOT_COUNTED_BYTES 2
#define MSP_ELRS_MAVLINK_TLM 0xfd
#define MSP_ELRS_SET_RX_WIFI_MODE 14
#define PACKET_TYPE_DATA 1
static void noInterrupts(){} static void interrupts(){}
static uint32_t nowMs=1; static uint32_t millis(){return nowMs;}
static bool OtaIsFullRes=false,starboundRangerHasSeenMavlink=false;
struct StubbornReceiver {bool GetCurrentConfirm(){return false;}};
struct StubbornSender {
 bool active=false,aborted=false; unsigned offset=0;
 bool ConsumeTransferAbort(){bool result=aborted;aborted=false;return result;}
 std::vector<uint8_t> data;
 std::vector<std::vector<uint8_t>> blocks;
 bool IsActive(){return active;}
 void SetDataToTransmit(uint8_t *p,uint8_t n){assert(!active);data.assign(p,p+n);blocks.push_back(data);active=true;offset=0;}
 uint8_t GetCurrentPayload(uint8_t *p,unsigned n){
  auto take=std::min<unsigned>(n,data.size()-offset);memcpy(p,data.data()+offset,take);offset+=take;
  if(offset==data.size())active=false;return 0;
 }
};
struct OTA_Packet_s {
 struct { uint8_t type;struct{uint8_t stubbornAck,packageIndex,payload[5];}data_ul;}std;
 struct {struct{uint8_t packetType,stubbornAck,packageIndex,payload[10];}data_ul;}full;
};
'''
code+=part('constexpr uint8_t STARBOUND_RANGER_QUEUE_DEPTH','\n#endif\n\nextern bool webserverPreventAutoStart')
code+='\nStubbornSender DataUlSender; StubbornReceiver DataDlReceiver;\n'
code+=part('static void ICACHE_RAM_ATTR starboundRangerRemoveQueuedFrame','// RTCM handling for the RF uplink')
code+=part('static bool ICACHE_RAM_ATTR starboundRangerPackDataUl','static void starboundRangerObserveMavlink')
code+=r'''
static void reset(bool pilot){
 starboundRangerPilot=pilot;OtaIsFullRes=pilot;
 starboundRangerQueueRead=starboundRangerQueueWrite=starboundRangerQueueCount=0;
 starboundRangerActiveFrameSize=starboundRangerActiveFrameOffset=0;starboundBroadcastHeaderSent=false;
 starboundRangerRxWifiPending=false;DataUlSender=StubbornSender{};
}
int main(){
 for(bool pilot:{false,true})for(unsigned size:{12,63,64,180,194,267,280}) {
  reset(pilot);std::vector<uint8_t> frame(size,0x5a);frame[0]=0xfd;frame[1]=size-12-(size==280?13:0);frame[2]=size==280?1:0;
  starboundRangerQueueMavlinkFrame(frame.data(),frame.size(),true);
  StarboundBroadcast::Receiver rx;unsigned packets=0;
  OTA_Packet_s packet{};
  while(starboundRangerPackDataUl(&packet)) {
   assert(++packets<100);
   if(!pilot)rx.receive(packet.std.data_ul.packageIndex,packet.std.data_ul.payload,packets*4);
  }
  if(!pilot){assert(rx.ready && rx.size==size);assert(memcmp(rx.data,frame.data(),size)==0);}
  else {
   std::vector<uint8_t> received;
   for(auto &block:DataUlSender.blocks){assert(block[0]==0xfd && block[1]==block.size()-2);received.insert(received.end(),block.begin()+2,block.end());}
   assert(received==frame);
  }
 }
 // Abandoned block must discard its enclosing frame, then start a fresh frame.
 reset(true);std::vector<uint8_t> interrupted(194);interrupted[0]=0xfd;interrupted[1]=182;
 starboundRangerQueueMavlinkFrame(interrupted.data(),194,true);
 OTA_Packet_s interruptedPacket{};assert(starboundRangerPackDataUl(&interruptedPacket));
 DataUlSender.active=false;DataUlSender.aborted=true;DataUlSender.blocks.clear();
 std::vector<uint8_t> fresh(12);fresh[0]=0xfd;fresh[3]=99;
 starboundRangerQueueMavlinkFrame(fresh.data(),12,false);
 while(starboundRangerPackDataUl(&interruptedPacket)){}
 assert(DataUlSender.blocks.size()==1);
 assert(std::vector<uint8_t>(DataUlSender.blocks[0].begin()+2,DataUlSender.blocks[0].end())==fresh);
 // Expired corrections drop while an old command remains deliverable.
 reset(false);std::vector<uint8_t> stale(12);stale[0]=0xfd;
 starboundRangerQueueMavlinkFrame(stale.data(),12,true);
 stale[3]=99;starboundRangerQueueMavlinkFrame(stale.data(),12,false);
 nowMs+=2001;OTA_Packet_s expiredPacket{};StarboundBroadcast::Receiver expiredRx;
 while(starboundRangerPackDataUl(&expiredPacket))expiredRx.receive(expiredPacket.std.data_ul.packageIndex,expiredPacket.std.data_ul.payload,nowMs);
 assert(expiredRx.ready && expiredRx.data[3]==99);
 // Under continuous corrections, a waiting command is selected within four frames.
 reset(false);std::vector<uint8_t> frame(12);frame[0]=0xfd;
 for(unsigned i=0;i<8;++i){frame[3]=i;starboundRangerQueueMavlinkFrame(frame.data(),12,true);}
 frame[3]=99;starboundRangerQueueMavlinkFrame(frame.data(),12,false);
 unsigned count=0,commandAt=0;StarboundBroadcast::Receiver rx;OTA_Packet_s packet{};
 while(starboundRangerPackDataUl(&packet)) {
  rx.receive(packet.std.data_ul.packageIndex,packet.std.data_ul.payload,1);
  if(rx.ready){++count;if(rx.data[3]==99)commandAt=count;rx.reset();}
 }
 assert(count==9 && commandAt>0 && commandAt<=4);
 // Corrections may not evict a queue containing only commands.
 reset(false);for(unsigned i=0;i<24;++i)starboundRangerQueueMavlinkFrame(frame.data(),12,false);
 starboundRangerQueueMavlinkFrame(frame.data(),12,true);
 assert(starboundRangerQueueCount==24);
 for(auto &f:starboundRangerQueue)assert(!f.isRtcm);
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-fsanitize=address,undefined','-I'+str(root/'src/include'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('Ranger: broadcast/Pilot packetization, whole-frame delivery, fairness and overload tests passed')
