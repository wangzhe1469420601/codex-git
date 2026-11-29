#include <cassert>
#include <cstring>
#include <cstdio>
#include "startup_fixture.h"
#include "control_api.h"
using namespace roarm_control;
const int origins[]={2050,2027,2065,2095,2568,2515};
const int goals[]={2050,2059,2033,2095,2568,2515};
const int actual[]={2050,2063,2028,2103,2568,2515};
struct FieldRig:StartupRig {
  FieldRig(){
    assert(c.cancelStartup());
    for(int i=0;i<COUNT;++i)port.setword(IDS[i],56,origins[i]);
    assert(c.hold());
    for(int i=0;i<COUNT;++i){
      c.target[i]=goals[i];port.setword(IDS[i],42,goals[i]);port.setword(IDS[i],56,actual[i]);
    }
    assert(c.refresh());c.state="fault";c.paused=true;c.reason="observed_envelope_exceeded";
  }
};
int main(){
  {FieldRig r;auto w=r.bus.writes;assert(r.c.recoverManualHold(actual));assert(r.bus.writes==w+1);
   for(int i=0;i<COUNT;++i){assert(r.c.origin[i]==origins[i]);assert(r.c.target[i]==actual[i]);
     assert(r.c.manual_fault.origins[i]==origins[i]&&r.c.manual_fault.goals[i]==goals[i]&&r.c.manual_fault.positions[i]==actual[i]);}
   assert(!strcmp(r.c.manual_fault.reason,"observed_envelope_exceeded"));
   assert(!r.c.startContinuous(1,1,40,actual[1])&&r.bus.writes==w+1);
   assert(r.c.enableManualRange(actual));assert(r.c.startContinuous(1,1,40,actual[1]));
   assert(r.c.target[1]>actual[1]+32&&r.c.target[1]+r.c.target[2]==actual[1]+actual[2]);
   for(int n=0;n<25;++n){r.c.continuousHeartbeat();r.run(100);assert(r.bus.writes==w+2);}
   assert(r.port.word(12,56)>actual[1]+32);assert(r.c.stopContinuous());assert(r.bus.writes==w+3);
   r.run(500);assert(r.c.disableManualRange());int p[COUNT];for(int i=0;i<COUNT;++i)p[i]=r.c.samples[i].position;
   assert(r.c.enableManualRange(p));assert(r.c.startContinuous(1,-1,40,p[1]));assert(r.c.stopContinuous());
   assert(!strcmp(r.c.manual_fault.reason,"observed_envelope_exceeded"));}
  for(int mode=0;mode<10;++mode){FieldRig r;auto w=r.bus.writes;
    if(mode==0)r.port.regs[12][40]=0;
    if(mode==1)r.port.regs[12][66]=1;
    if(mode==2)r.port.flags=4;
    if(mode==3)r.port.setword(14,56,3098);
    if(mode==4)r.port.setword(14,11,2102);
    if(mode==5)r.port.drift_id=11;
    if(mode==6)r.c.reason="continuous_wrong_direction";
    if(mode==7)r.port.setword(12,56,actual[1]+3);
    if(mode==8)r.port.setword(11,42,goals[0]+1);
    if(mode==9)r.port.missing=14;
    assert(!r.c.recoverManualHold(actual));assert(r.bus.writes==w);r.run(1000);assert(r.bus.writes==w);}
  {FieldRig r;r.port.ignore_goals=true;auto w=r.bus.writes;assert(!r.c.recoverManualHold(actual));
   assert(r.bus.writes==w+1);r.run(4000);assert(r.bus.writes==w+1);}
  puts("PASS: exact field recovery, immutable origins/diagnostic, one hold, full endpoints beyond 32, end/begin, ten denied conditions, no retry");
}
