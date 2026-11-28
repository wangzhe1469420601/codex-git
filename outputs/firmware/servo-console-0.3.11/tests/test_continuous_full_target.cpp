#include <cassert>
#include <cstring>
#include <cstdio>
#include "startup_fixture.h"
using namespace roarm_control;
int main(){
  for(int axis=0;axis<5;++axis)for(int direction:{-1,1}){
    StartupRig r;r.run(15000);int p[COUNT];for(int i=0;i<COUNT;++i)p[i]=r.c.samples[i].position;
    assert(r.c.enableManualRange(p));const int lead=axis==0?0:axis==1?1:axis+1;
    auto before=r.bus.writes;assert(r.c.startContinuous(axis,direction,20,p[lead]));
    assert(r.bus.writes==before+1);int goal=r.port.word(IDS[lead],42);
    assert(abs(goal-p[lead])>64);assert(r.port.word(IDS[lead],46)==20);
    if(axis==1)assert(r.port.word(12,42)+r.port.word(13,42)==p[1]+p[2]);
    for(int n=0;n<70;++n){assert(r.c.continuousHeartbeat());r.run(100);assert(r.c.continuous_active);assert(r.bus.writes==before+1);}
    assert(abs(r.port.word(IDS[lead],56)-p[lead])>100);
    assert(r.c.stopContinuous());assert(r.bus.writes==before+2);
    r.run(1000);assert(r.bus.writes==before+2);assert(r.c.stopContinuous());assert(r.bus.writes==before+2);
  }
  {StartupRig r;r.run(15000);int p[COUNT];for(int i=0;i<COUNT;++i)p[i]=r.c.samples[i].position;
   assert(r.c.enableManualRange(p));auto w=r.bus.writes;assert(r.c.startContinuous(1,1,100,p[1]));
   r.run(600);assert(!r.c.continuous_active&&r.bus.writes==w+2);
   assert(strcmp(r.c.continuous_reason,"continuous_watchdog")==0);r.run(1000);assert(r.bus.writes==w+2);}
  std::puts("PASS: ten native finite-speed full endpoints, no heartbeat/tick writes, seven-second travel, one release/watchdog hold");
}
