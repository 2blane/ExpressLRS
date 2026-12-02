"""Compile production RTCM conversion/stream parsing against host MAVLink headers."""
from pathlib import Path
import subprocess, tempfile
root = Path(__file__).resolve().parents[1]
src = (root/'src/src/tx_main.cpp').read_text()
def section(a,b): return src[src.index(a):src.index(b,src.index(a))]
code = r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>
#include "common/mavlink.h"
static uint32_t nowMs=10000;
static uint32_t millis(){return nowMs;}
static uint32_t micros(){return nowMs*1000;}
static bool starboundRangerPilot=false;
static uint32_t starboundRangerRtcmIn=0,starboundRangerRtcmThinned=0,starboundRangerEpochsSent=0,starboundRangerEpochsSkipped=0;
static uint32_t starboundRangerParserResets=0,starboundRangerUsbBytes=0,starboundRangerMavlinkFrames=0;
static uint8_t starboundRangerMavlinkFrame[280];
static uint16_t starboundRangerMavlinkFrameLen=0;
static uint32_t starboundRangerMavlinkLastByteUs=0;
static std::vector<std::vector<uint8_t>> queued;
static void starboundRangerQueueMavlinkFrame(const uint8_t *data,uint16_t n,bool){queued.emplace_back(data,data+n);}
static bool starboundRangerInspectMavlinkFrame(const uint8_t *,uint16_t){return false;}
'''
code+=section('static uint16_t starboundRangerX25CrcAccumulate','static bool starboundRangerPowerFromMilliwatts')
code+=section('constexpr uint16_t STARBOUND_RTCM_FRAGMENT_LEN','// Uplink MAVLink is chunked')
code+=section('static void starboundRangerObserveMavlink','// Tracks MAVLink frame boundaries')
code+=r'''
static void seal(std::vector<uint8_t>& v) {
    unsigned body=v.size()-6; v[0]=0xd3;v[1]=body>>8;v[2]=body;
    auto crc=starboundRtcmCrc24q(v.data(),v.size()-3);
    v[v.size()-3]=crc>>16;v[v.size()-2]=crc>>8;v.back()=crc;
}
static std::vector<uint8_t> decodeQueued() {
    std::vector<uint8_t> result;
    for(auto &v:queued) {
        mavlink_message_t msg{};mavlink_status_t status{}; bool good=false;
        for(auto c:v) if(mavlink_parse_char(MAVLINK_COMM_1,c,&msg,&status))good=true;
        assert(good && msg.msgid==MAVLINK_MSG_ID_GPS_RTCM_DATA);
        mavlink_gps_rtcm_data_t rtcm{};mavlink_msg_gps_rtcm_data_decode(&msg,&rtcm);
        result.insert(result.end(),rtcm.data,rtcm.data+rtcm.len);
    }
    return result;
}
int main(){
    assert(starboundRtcmCrc24q((const uint8_t*)"123456789",9)==0xcde703);
    // One satellite/one signal MSM7 with independently checked output fields.
    std::vector<uint8_t> msm(42); auto body=msm.data()+3;
    starboundSetBitsU(body,0,12,1077);
    starboundSetBitsU(body,73,1,1);starboundSetBitsU(body,137,1,1);starboundSetBitsU(body,169,1,1);
    starboundSetBitsU(body,170,8,70);starboundSetBitsU(body,182,10,123);
    starboundSetBitsU(body,206,20,320);starboundSetBitsU(body,226,24,400);
    starboundSetBitsU(body,250,10,64);starboundSetBitsU(body,260,1,1);starboundSetBitsU(body,261,10,640);
    seal(msm); uint8_t out[720]{};
    auto n=starboundRtcmMsm7ToMsm4(msm.data(),msm.size(),out);
    assert(n==36 && starboundGetBitsU(out+3,0,12)==1074);
    assert(starboundGetBitsU(out+3,170,8)==70 && starboundGetBitsU(out+3,178,10)==123);
    assert(starboundGetBitsS(out+3,188,15)==10 && starboundGetBitsS(out+3,203,22)==100);
    assert(starboundGetBitsU(out+3,225,4)==2 && starboundGetBitsU(out+3,229,1)==1);
    assert(starboundGetBitsU(out+3,230,6)==40);
    queued.clear();starboundRangerForwardRtcm(msm.data(),msm.size(),255,190);
    auto converted=decodeQueued();assert(converted==std::vector<uint8_t>(out,out+n));
    // All boundary lengths, including the full 720-byte four-fragment message.
    for(unsigned length:{12,179,180,181,359,360,540,719,720}) {
        std::vector<uint8_t> rtcm(length);starboundSetBitsU(rtcm.data()+3,0,12,1005);seal(rtcm);
        queued.clear();starboundRangerForwardRtcm(rtcm.data(),length,255,190);
        assert(decodeQueued()==rtcm); auto wire=queued;
        // Exercise full production parser at every serial split boundary.
        for(unsigned split=0;split<=wire[0].size();++split) {
            queued.clear();starboundRangerRtcmNextFragment=-1;starboundRangerMavlinkFrameLen=0;
            for(unsigned i=0;i<wire.size();++i) {
                auto &v=wire[i]; unsigned cut=i==0?split:0;
                starboundRangerObserveMavlink(v.data(),cut);
                starboundRangerObserveMavlink(v.data()+cut,v.size()-cut);
            }
            assert(decodeQueued()==rtcm);
        }
        if(wire.size()>1) {
            queued.clear();starboundRangerRtcmNextFragment=-1;
            starboundRangerObserveMavlink(wire.front().data(),wire.front().size());
            nowMs+=2001;
            for(unsigned i=1;i<wire.size();++i)starboundRangerObserveMavlink(wire[i].data(),wire[i].size());
            assert(queued.empty());
            starboundRangerHandleRtcmFrame(wire.front().data(),wire.front()[1]);
            auto other=wire[1];other[5]^=1;
            starboundRangerHandleRtcmFrame(other.data(),other[1]);
            assert(starboundRangerRtcmNextFragment==-1 && queued.empty());
        }
        // Signed RTCM keeps its signature bytes, but retains correction classification.
        auto signedWire=wire.front();signedWire[2]|=1;
        auto checksum=starboundRangerMavlink2Crc(signedWire.data(),signedWire[1],MAVLINK_MSG_ID_GPS_RTCM_DATA_CRC);
        signedWire[10+signedWire[1]]=checksum;signedWire[11+signedWire[1]]=checksum>>8;
        signedWire.resize(signedWire.size()+13,0x55);queued.clear();
        starboundRangerObserveMavlink(signedWire.data(),signedWire.size());
        assert(queued.size()==1 && queued[0]==signedWire);
        auto broken=wire.front();broken[broken.size()-1]^=1;queued.clear();
        starboundRangerObserveMavlink(broken.data(),broken.size());assert(queued.empty());
        if(wire.size()>2) {
            queued.clear();starboundRangerRtcmNextFragment=-1;
            starboundRangerObserveMavlink(wire.front().data(),wire.front().size());
            starboundRangerObserveMavlink(wire.back().data(),wire.back().size());
            assert(queued.empty());
        }
        rtcm.back()^=1;queued.clear();starboundRangerForwardRtcm(rtcm.data(),length,255,190);assert(queued.empty());
    }
    // MAVLink1/2 light/command traffic passes byte-for-byte across every split.
    for(bool v1:{false,true}) {
        mavlink_get_channel_status(MAVLINK_COMM_0)->flags=v1?MAVLINK_STATUS_FLAG_OUT_MAVLINK1:0;
        mavlink_message_t msg; mavlink_msg_command_long_pack(255,190,&msg,0,0,246,0,126,0,0,0,0,0,0);
        uint8_t wire[280];auto len=mavlink_msg_to_send_buffer(wire,&msg);
        for(unsigned split=0;split<=len;++split) {
            queued.clear();starboundRangerMavlinkFrameLen=0;
            starboundRangerObserveMavlink(wire,split);nowMs+=20;starboundRangerObserveMavlink(wire+split,len-split);
            assert(queued.size()==1 && queued[0]==std::vector<uint8_t>(wire,wire+len));
        }
    }
}
'''
with tempfile.TemporaryDirectory() as d:
    p=Path(d);(p/'test.cpp').write_text(code)
    subprocess.run(['c++','-std=c++11','-Wno-address-of-packed-member','-fsanitize=address,undefined','-I'+str(root/'src/.pio/libdeps/Unified_ESP32_2400_TX_via_UART/c_library_v2'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
    subprocess.run([str(p/'test')],check=True)
print('RTCM conversion, fragmentation, loss, CRC rejection, MAVLink1/2 forwarding: passed')
