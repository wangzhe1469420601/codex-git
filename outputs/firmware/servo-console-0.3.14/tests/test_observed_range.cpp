#include <cassert>
#include <cstring>
#include <cstdio>
#include "startup_fixture.h"
using namespace roarm_control;

void observed(StartupRig& r){
  const int p[]={2055,949,3151,3097,2531,2494};
  for(int i=0;i<COUNT;++i)r.port.setword(IDS[i],56,p[i]);
}
void holdObserved(StartupRig& r,int pair=4100){
  assert(r.c.cancelStartup());
  observed(r);r.port.setword(13,56,pair-949);
  assert(r.c.hold());
}
void boundedStartup(){
  StartupRig r;observed(r);r.run(16000);
  assert(!strcmp(r.c.startup_phase,"complete"));
  assert(r.c.startup_target_writes==1 && r.c.startup_stop_writes==0);
  assert(r.bus.writes==3);
  for(int i=0;i<COUNT;++i){
    assert(r.port.word(IDS[i],42)==SAVED_STARTUP_PROFILE.positions[i]);
    assert(abs(r.port.word(IDS[i],56)-SAVED_STARTUP_PROFILE.positions[i])<=8);
  }
  r.run(5000);assert(r.bus.writes==3);
  for(int id:{12,13,14})for(bool high:{false,true}){
    StartupRig bad;observed(bad);
    int index=id-11;
    bad.port.setword(id,56,high?MANUAL_HIGH[index]+1:MANUAL_LOW[index]-1);
    bad.run(2000);assert(bad.c.is("fault")&&bad.bus.writes==0);
    assert(!strcmp(bad.c.failure_health_check,"position_joint_limits"));
  }
  StartupRig eeprom;observed(eeprom);eeprom.port.setword(12,9,950);
  eeprom.run(2000);assert(eeprom.c.is("fault")&&eeprom.bus.writes==0);
  puts("PASS exact observed finite-speed absolute return, one target; six exterior limits and tightened EEPROM reject before writes");
}
void pairedEndpoints(){
  for(int pair:{4096,4100})for(int direction:{-1,1}){
    StartupRig r;holdObserved(r,pair);
    int p[COUNT];for(int i=0;i<COUNT;++i)p[i]=r.port.word(IDS[i],56);
    assert(r.c.enableManualRange(p));auto before=r.bus.writes;
    assert(r.c.startContinuous(1,direction,100,p[1]));
    if(direction<0){assert(!r.c.continuous_active&&r.bus.writes==before);continue;}
    assert(r.port.word(12,42)==3071&&r.port.word(13,42)==pair-3071);
    for(int n=0;n<230&&r.c.continuous_active;++n){r.c.continuousHeartbeat();r.run(100);}
    assert(r.c.is("ready")&&!r.c.continuous_active&&r.bus.writes==before+2);
    assert(r.port.word(12,56)==3071&&r.port.word(13,56)==pair-3071);
    before=r.bus.writes;
    assert(r.c.startContinuous(1,-1,100,3071));
    assert(r.port.word(12,42)==949&&r.port.word(13,42)==pair-949);
    for(int n=0;n<230&&r.c.continuous_active;++n){r.c.continuousHeartbeat();r.run(100);}
    assert(r.c.is("ready")&&!r.c.continuous_active&&r.bus.writes==before+2);
    assert(r.port.word(12,56)==949&&r.port.word(13,56)==pair-949);
  }
  for(bool wide:{false,true})for(bool watchdog:{false,true}){
    StartupRig r;holdObserved(r);int p[COUNT];
    for(int i=0;i<COUNT;++i)p[i]=r.port.word(IDS[i],56);
    if(!wide){auto before=r.bus.writes;assert(!r.c.startContinuous(2,1,100,3097));assert(r.bus.writes==before);continue;}
    assert(r.c.enableManualRange(p));
    auto before=r.bus.writes;
    assert(r.c.startContinuous(2,1,100,3097));
    assert(!r.c.continuous_active&&r.bus.writes==before);
    assert(r.c.startContinuous(2,-1,20,3097));
    assert(r.port.word(14,42)==(wide?512:3065));
    r.run(200);assert(r.bus.writes==before+1);
    if(watchdog)r.run(400);else assert(r.c.stopContinuous());
    assert(!r.c.continuous_active&&r.c.is("ready")&&r.bus.writes==before+2);
    assert(abs(r.port.word(14,42)-r.port.word(14,56))<=2);
    r.run(1000);assert(r.bus.writes==before+2);
  }
  puts("PASS paired 4096/4100 endpoints, finite-speed full travel both ways, endpoint narrow/wide release and watchdog hold once");
}
void faultNoRetry(){
  for(int mode=0;mode<3;++mode){
    StartupRig r;observed(r);r.run(2400);assert(r.c.startup_target_writes==1);
    if(mode==0){r.port.frozen=true;r.port.setword(12,56,r.c.startup_start[1]-25);}
    if(mode==1)r.port.frozen=true;
    if(mode==2)r.port.missing=14;
    r.run(5000);assert(r.c.is("fault")&&!r.c.startup_active);
    assert(r.c.startup_target_writes==1&&r.c.startup_stop_writes<=1);
    const auto writes=r.bus.writes;r.port.missing=-1;r.port.frozen=false;r.run(10000);
    assert(r.bus.writes==writes);
  }
  puts("PASS observed-start reverse/stall/missing-feedback faults never retry motion");
}
int main(){boundedStartup();pairedEndpoints();faultNoRetry();}
