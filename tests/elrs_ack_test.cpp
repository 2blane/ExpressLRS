#include "stubborn_sender.h"
#include "stubborn_receiver.h"
#include <cassert>
#include <cstdint>
int main() {
 StubbornSender tx;StubbornReceiver rx;uint8_t buffer[65]{};
 tx.setMaxPackageIndex(14);rx.setMaxPackageIndex(14);rx.SetDataToReceive(buffer,65);
 uint8_t data[62]{};tx.SetDataToTransmit(data,62);assert(tx.GetConfirmedBytes()==0);
 for(unsigned i=0;i<3;++i){uint8_t p[10]{};tx.GetCurrentPayload(p,10);tx.ConfirmCurrentPayload(false);}
 assert(tx.GetConfirmedBytes()==0); // retries without ACK do not release credit
 unsigned delivered=0;
 for(unsigned tick=1;tx.IsActive() && tick<100;++tick){
  uint8_t p[10]{};auto index=tx.GetCurrentPayload(p,10);
  if(tick%5)rx.ReceiveData(index,p,10);
  if(rx.HasFinishedData()){++delivered;rx.Unlock();}
  if(tick%7)tx.ConfirmCurrentPayload(rx.GetCurrentConfirm());
 }
 assert(!tx.IsActive() && delivered==1 && tx.GetConfirmedBytes()==62);
 for(unsigned i=0;i<5;++i)tx.ConfirmCurrentPayload(rx.GetCurrentConfirm());
 assert(tx.GetConfirmedBytes()==62); // repeated telemetry ACKs do not count twice
 tx.ResetState();rx.ResetState();assert(tx.GetConfirmedBytes()==62);
 tx.SetDataToTransmit(data,62);uint8_t p[10]{};tx.GetCurrentPayload(p,10);
 tx.ConfirmCurrentPayload(true);assert(tx.GetConfirmedBytes()==72);
 for(unsigned i=0;i<=tx.GetMaxPacketsBeforeResync();++i){tx.GetCurrentPayload(p,10);tx.ConfirmCurrentPayload(true);}
 assert(tx.GetCurrentPayload(p,10)==14);tx.ConfirmCurrentPayload(false);
 assert(tx.ConsumeTransferAbort() && tx.GetConfirmedBytes()==72); // only the 10 confirmed bytes count
 tx.ResetState();rx.ResetState();tx.SetDataToTransmit(data,1);
 auto index=tx.GetCurrentPayload(p,10);rx.ReceiveData(index,p,10);tx.ConfirmCurrentPayload(rx.GetCurrentConfirm());
 assert(tx.GetConfirmedBytes()==73);
 index=tx.GetCurrentPayload(p,10);rx.ReceiveData(index,p,10);tx.ConfirmCurrentPayload(rx.GetCurrentConfirm());
 assert(!tx.IsActive() && tx.GetConfirmedBytes()==73); // terminal empty packet adds no bytes
}
