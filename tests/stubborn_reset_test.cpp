#include <initializer_list>
#include "stubborn_receiver.h"
#include "stubborn_sender.h"
#include <cassert>
#include <cstring>
int main() {
    StubbornReceiver rx; uint8_t buffer[65]{};rx.setMaxPackageIndex(14);rx.SetDataToReceive(buffer,65);
    uint8_t data[5]={1,2,3,4,5};rx.ReceiveData(1,data,5);rx.ReceiveData(0,data,5);
    assert(rx.HasFinishedData());rx.ResetState();assert(!rx.HasFinishedData());
    // A resync after repeated wrong ACKs is an abort, not delivery.
    StubbornSender abandoned;abandoned.setMaxPackageIndex(14);
    uint8_t large[62]{};abandoned.SetDataToTransmit(large,62);
    uint8_t packet[5]{};abandoned.GetCurrentPayload(packet,5);
    for(unsigned i=0;i<=abandoned.GetMaxPacketsBeforeResync();++i)
        abandoned.ConfirmCurrentPayload(false);
    assert(abandoned.IsActive());assert(abandoned.GetCurrentPayload(packet,5)==14);
    abandoned.ConfirmCurrentPayload(true);assert(!abandoned.IsActive());
    assert(abandoned.ConsumeTransferAbort());assert(!abandoned.ConsumeTransferAbort());
    // Real sender/receiver, with lost packets and lost acknowledgements.
    for(unsigned length: {2U,12U,62U}) {
        StubbornSender tx; tx.setMaxPackageIndex(14);rx.ResetState();
        uint8_t input[65];for(unsigned i=0;i<length;++i)input[i]=i+7;
        tx.SetDataToTransmit(input,length);unsigned delivered=0;
        for(unsigned tick=1;tx.IsActive() && tick<500;++tick) {
            uint8_t payload[10]{};auto index=tx.GetCurrentPayload(payload,5);
            if(tick%5!=0)rx.ReceiveData(index,payload,5);
            if(rx.HasFinishedData()) {assert(memcmp(buffer,input,length)==0);++delivered;rx.Unlock();}
            if(tick%7!=0)tx.ConfirmCurrentPayload(rx.GetCurrentConfirm());
        }
        assert(!tx.IsActive() && delivered==1);
    }
}
