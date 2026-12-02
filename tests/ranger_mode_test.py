"""Exercise the actual Pocket transition with fake handset/radio side effects."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1];s=(root/'src/src/tx_main.cpp').read_text()
a=s.index('static void starboundRangerCheckPilot()');b=s.index('\n#endif',a)
code=r'''
#include <cassert>
#include <cstdint>
static bool starboundRangerPilot=false,lockAvailable=true,starboundBroadcastHeaderSent=true;
static uint32_t nowUs=1000000;
static uint32_t micros(){return nowUs;}
struct Handset {uint32_t last=0;uint32_t GetRCdataLastRecv(){return last;}} handsetObject;
static Handset *handset=&handsetObject;
static int connectionState=0;
constexpr int MODE_STATES=10,RATE_LORA_2G4_333HZ_8CH=333,TLM_RATIO_1_2=2,ttrpTransmitting=1,syncSpamAmount=3;
struct RemotePowerRadioGuard {explicit operator bool() const{return lockAvailable;}};
struct hwTimer {static unsigned stops,resumes;static void stop(){++stops;}static void resume(){++resumes;}};
unsigned hwTimer::stops=0,hwTimer::resumes=0;
static void delay(unsigned){}
static int starboundRangerQueueMux;
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
static unsigned starboundRangerQueueRead=1,starboundRangerQueueWrite=2,starboundRangerQueueCount=1;
static unsigned starboundRangerActiveFrameSize=200,starboundRangerActiveFrameOffset=60;
static int starboundRangerRtcmNextFragment=1,starboundRangerRtcmBufLen=180;
struct Transfer {unsigned resets=0;void ResetState(){++resets;}} DataUlSender,DataDlReceiver;
struct Config {int rate=250,tlm=0;void SetRate(int r){rate=r;}void SetTlm(int r){tlm=r;}int GetRate(){return rate;}} config;
static int enumRatetoIndexSafe(int x){return x;}
static int rfRate=250,rfChanges=0,syncSpamCounter=0,TelemetryRcvPhase=0;
static void SetRFLinkRate(int rate,bool){rfRate=rate;++rfChanges;}
'''+s[a:b]+r'''
int main(){
 starboundRangerCheckPilot();assert(!starboundRangerPilot && !rfChanges);
 handsetObject.last=nowUs-100001;starboundRangerCheckPilot();assert(!starboundRangerPilot);
 handsetObject.last=nowUs;connectionState=MODE_STATES;starboundRangerCheckPilot();assert(!starboundRangerPilot);
 connectionState=0;lockAvailable=false;starboundRangerCheckPilot();assert(!starboundRangerPilot);
 lockAvailable=true;starboundRangerCheckPilot();assert(starboundRangerPilot);
 assert(rfRate==333 && config.tlm==2 && hwTimer::stops==1 && hwTimer::resumes==1);
 assert(!starboundRangerQueueCount && !starboundRangerActiveFrameSize && !starboundRangerRtcmBufLen);
 assert(DataUlSender.resets==1 && DataDlReceiver.resets==1);
 nowUs+=2000000;handsetObject.last=0;starboundRangerCheckPilot();assert(starboundRangerPilot && rfChanges==1);
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++11','-fsanitize=address,undefined',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('Pocket transition: fresh channels, special-mode/ownership guards, queue clearing and Pilot latch passed')
