"""Verify production UART frame assembly never interleaves local messages."""
from pathlib import Path
import subprocess, tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'src/src/rx-serial/SerialMavlink.cpp').read_text()
a=s.index('void SerialMavlink::forwardMessage(');b=s.index('\nbool SerialMavlink::GetNextPayload',a)
code=r'''
#include <cstdint>
#include <cstring>
#include <cassert>
#include <vector>
#include "common/mavlink.h"
#define STARBOUND_RECEIVER
#define CRSF_FRAME_NOT_COUNTED_BYTES 2
static uint32_t millis(){return 1;}
static bool starboundReceiverIsBroadcastMode(){return false;}
struct Buffer {void atomicPushBytes(const uint8_t *,uint16_t){assert(false);}};
struct SerialMavlink {
    uint8_t uplinkFrame[280]{};
    uint16_t uplinkFrameLen=0,uplinkFrameExpected=0;
    uint32_t lastBroadcastMessageReceived=0;
    Buffer mavlinkOutputBuffer;
    std::vector<std::vector<uint8_t>> queued;
    bool queueSerialBytes(const uint8_t *p,uint16_t n){queued.emplace_back(p,p+n);return true;}
    void forwardMessage(const uint8_t *);
};
'''+s[a:b]+r'''
int main(){
 for(bool v2:{false,true}) for(bool sign:{false,true}) {
  if(!v2 && sign)continue;
  for(unsigned payload=0;payload<=255;++payload) {
   std::vector<uint8_t> frame(payload+(v2?12:8)+(sign?13:0),0x42);
   frame[0]=v2?0xfd:0xfe;frame[1]=payload;frame[2]=sign?1:0;
   for(unsigned chunk:{1,5,10,60,63}) {
    SerialMavlink rx;
    for(unsigned offset=0;offset<frame.size();offset+=chunk) {
     unsigned n=std::min<unsigned>(chunk,frame.size()-offset);
     uint8_t data[65]{};data[1]=n;memcpy(data+2,frame.data()+offset,n);
     rx.forwardMessage(data);
     if(offset+n<frame.size()) assert(rx.queued.empty());
    }
    assert(rx.queued.size()==1 && rx.queued[0]==frame);
    assert(rx.uplinkFrameLen==0);
   }
  }
 }
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-Wno-address-of-packed-member','-fsanitize=address,undefined','-I'+str(root/'src/.pio/libdeps/Unified_ESP32C3_2400_RX_via_UART/c_library_v2'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('Receiver: complete unsigned/signed MAVLink1/2 frames queued atomically at all payload lengths')
