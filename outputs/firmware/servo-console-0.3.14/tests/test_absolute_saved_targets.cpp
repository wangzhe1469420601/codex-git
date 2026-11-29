#include <cassert>
#include <cstdio>
#include <cstring>
#include "startup_fixture.h"
using namespace roarm_control;

int main(){
  const int goal[COUNT]={2044,2009,2087,2080,2562,2522};
  const int starts[][COUNT]={
    {2042,2369,1717,2309,2525,2497},
    {1800,1800,2296,1700,2800,2700},
    {2350,2300,1796,2400,2400,2400},
    {2044,2009,2087,2080,2562,2522}
  };
  for(const auto& start:starts){
    StartupRig rig;rig.port.breakaway=0;
    for(int i=0;i<COUNT;++i)rig.port.setword(IDS[i],56,start[i]);
    unsigned stable_ms=0;
    for(unsigned elapsed=0;elapsed<16000 && !rig.c.is("ready");elapsed+=10){
      int previous[COUNT];
      for(int i=0;i<COUNT;++i)previous[i]=rig.port.word(IDS[i],56);
      rig.run(10);
      assert(!rig.c.is("fault"));
      bool stationary=rig.c.startup_target_writes==1;
      for(int i=0;i<COUNT;++i){
        const int id=IDS[i],actual=rig.port.word(id,56);
        assert(abs(actual-previous[i])<=1);
        if(rig.c.startup_target_writes)assert(rig.port.word(id,42)==goal[i]);
        stationary=stationary && abs(actual-goal[i])<=8 && !rig.port.regs[id][66]
                   && !rig.port.word(id,58) && rig.port.regs[id][40]==1;
      }
      stable_ms=stationary?stable_ms+10:0;
    }
    assert(rig.c.is("ready") && !strcmp(rig.c.startup_phase,"complete") && stable_ms>=100);
    assert(rig.c.startup_target_writes==1 && rig.c.startup_stop_writes==0);
    std::printf("PASS absolute ticks 2044/2009/2087/2080/2562/2522; relative travel");
    for(int i=0;i<COUNT;++i){
      assert(rig.port.word(IDS[i],56)==goal[i]);
      std::printf(" %d",goal[i]-start[i]);
    }
    std::puts("");
  }
  StartupRig stalled;stalled.port.frozen=true;
  stalled.run(2100);
  assert(stalled.c.startup_active && stalled.port.word(12,42)==goal[1]);
  assert(abs(stalled.port.word(12,56)-goal[1])>8);
  stalled.run(5500);
  assert(stalled.c.is("fault") && stalled.c.startup_stop_verified);
  assert(stalled.c.startup_target_writes==1 && stalled.c.startup_stop_writes==1);
}
