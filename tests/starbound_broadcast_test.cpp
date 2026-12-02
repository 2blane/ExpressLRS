#include "starbound_broadcast.h"
#include <cassert>
#include <vector>
#include <array>
using Packet = std::array<uint8_t, 6>;
static std::vector<Packet> encode(const std::vector<uint8_t>& frame) {
    std::vector<Packet> out;
    for (uint8_t index=64; ; ++index) {
        Packet p{}; p[0]=index;
        if (!StarboundBroadcast::pack(frame.data(),frame.size(),index,p.data()+1)) break;
        out.push_back(p);
    }
    return out;
}
static void feed(StarboundBroadcast::Receiver &rx, const std::vector<Packet>& packets, int skip=-1, uint32_t start=10) {
    for (unsigned i=0; i<packets.size(); ++i)
        if (int(i)!=skip) rx.receive(packets[i][0], packets[i].data()+1, start+i*4);
}
int main() {
    assert(StarboundBroadcast::crc((const uint8_t*)"123456789",9)==0x29b1);
    for (bool v2 : {false,true}) for (bool signedFrame : {false,true}) {
        if (!v2 && signedFrame) continue;
        for (unsigned payload=0;payload<=255;++payload) {
            std::vector<uint8_t> frame(payload+(v2?12:8)+(signedFrame?13:0),0x5a);
            frame[0]=v2?0xfd:0xfe; frame[1]=payload; frame[2]=signedFrame?1:0;
            auto packets=encode(frame);
            StarboundBroadcast::Receiver rx;
            feed(rx,packets); assert(rx.ready && rx.size==frame.size());
            assert(memcmp(rx.data,frame.data(),frame.size())==0);
            for (unsigned missing=0;missing<packets.size();++missing) {
                rx.reset(); feed(rx,packets,missing); assert(!rx.ready);
                feed(rx,packets,-1,1000); assert(rx.ready); // next frame recovers
            }
            for (unsigned bad=1;bad<packets.size();++bad) {
                rx.reset(); auto corrupt=packets; corrupt[bad][1]^=1;
                feed(rx,corrupt); assert(!rx.ready);
            }
            rx.reset(); rx.receive(64,packets[0].data()+1,0);
            rx.receive(65,packets[1].data()+1,501); assert(!rx.ready);
            // Reorder/duplicate fragments must not yield a truncated frame.
            if(packets.size()>3) {
                rx.reset(); auto reordered=packets; std::swap(reordered[1],reordered[2]);
                feed(rx,reordered); assert(!rx.ready);
                rx.reset(); auto duplicate=packets; duplicate.insert(duplicate.begin()+2,packets[1]);
                feed(rx,duplicate); assert(!rx.ready);
            }
        }
    }
}
