#include <cassert>
#include <cstdio>
#include <cstring>
#include "startup_fixture.h"
using namespace roarm_control;
int main(){
  {StartupRig r;r.run(15000);assert(r.c.is("ready"));assert(!r.c.startup_active);
   assert(strcmp(r.c.reason,"startup_home_verified")==0);assert(r.c.startup_target_writes==1);
   assert(r.port.goal_writes==2);for(int i=0;i<COUNT;++i){assert(abs(r.c.samples[i].position-r.platform.config.positions[i])<=4);assert(r.c.samples[i].torque==1);}
   auto writes=r.bus.writes;r.run(4000);assert(r.bus.writes==writes&&r.c.startup_attempts==1);
   r.off();r.on();r.run(3000);assert(r.c.is("ready")&&r.c.startup_attempts==2);}
  {StartupRig r;r.platform.cold=false;r.c.configureStartup(r.platform);r.run(5000);
   assert(r.c.is("fault")&&r.bus.writes==0);r.off();r.on();r.run(15000);assert(r.c.is("ready"));}
  {StartupRig r;for(int id:IDS){r.port.regs[id][40]=1;r.port.setword(id,42,r.port.word(id,56));}
   r.run(5000);assert(r.c.is("fault")&&r.bus.writes==0);}
  {StartupRig r;r.platform.mv=-1;r.run(3000);assert(r.bus.writes==0);r.platform.mv=12000;r.run(3000);assert(r.bus.writes==0);}
  {StartupRig r;r.platform.config.checksum^=1;r.run(3000);assert(r.bus.writes==0&&r.c.is("fault"));}
  {StartupRig r;r.port.missing=1;r.run(5000);assert(r.c.is("fault")&&r.bus.writes==0);r.port.missing=-1;r.run(5000);assert(r.bus.writes==0);}
  {StartupRig r;r.port.frozen=true;r.run(5000);assert(r.c.is("fault"));assert(!r.c.startup_active);assert(r.c.startup_target_writes==1);
   assert(strcmp(r.c.startup_failure,"startup_no_progress")==0);auto writes=r.bus.writes;r.run(5000);assert(r.bus.writes==writes);}
  for(unsigned when:{1200U,1300U,1400U,1600U,2200U,4000U}){
    StartupRig r;r.run(when);int torque[COUNT];for(int i=0;i<COUNT;++i)torque[i]=r.port.regs[IDS[i]][40];
    assert(r.c.cancelStartup());assert(!r.c.startup_active);
    auto writes=r.bus.writes;r.run(3000);assert(r.bus.writes==writes);
    assert(r.c.is(torque[0]==1?"ready":"released"));
    for(int i=0;i<COUNT;++i)assert(r.port.regs[IDS[i]][40]==torque[i]);
  }
  {StartupRig r;r.run(2200);r.port.missing=15;r.run(500);assert(r.c.is("fault"));auto writes=r.bus.writes;
   r.port.missing=-1;r.run(4000);assert(r.bus.writes==writes&&r.c.startup_attempts==1);}
  {StartupRig r;r.run(2200);r.platform.mv=0;r.run(300);r.platform.mv=12000;r.run(4000);
   assert(r.c.is("fault")&&r.c.startup_attempts==1);}
  {StartupRig r;r.run(2200);r.platform.mv=-1;r.run(300);r.platform.mv=12000;r.run(4000);
   assert(r.c.is("fault")&&r.c.startup_attempts==1);}
  {StartupRig r;r.port.setword(12,56,2330);r.run(4000);assert(r.bus.writes==0&&r.c.is("fault"));}
  {StartupRig r;r.port.breakaway=0;r.port.setword(12,56,2001);r.port.setword(13,56,2091);
   r.run(15000);assert(r.c.is("ready")&&r.c.startup_target_writes==1);}
  {StartupRig r;r.run(2200);r.c.cancelStartup();assert(r.c.startup_stop_pending&&!r.c.startup_stop_verified);
   auto writes=r.bus.writes;r.port.moving_override=1;r.run(1000);
   assert(r.c.startup_stop_pending&&!r.c.startup_stop_verified&&r.bus.writes==writes);
   r.port.moving_override=-1;r.run(500);assert(r.c.startup_stop_verified&&r.c.startup_stop_writes==1);}
  {StartupRig r;r.run(2200);r.c.cancelStartup();r.port.moving_override=1;r.run(2000);
   assert(!r.c.startup_stop_pending&&!r.c.startup_stop_verified&&r.c.startup_stop_writes==1);
   assert(strcmp(r.c.reason,"startup_stop_unverified")==0);auto writes=r.bus.writes;r.run(2000);assert(r.bus.writes==writes);}
  {StartupRig r;r.off();r.c.cancelStartup();r.run(500);assert(!r.c.is("ready")&&r.bus.writes==0);}
  {StartupRig r;r.run(2200);r.c.cancelStartup();r.port.regs[11][63]=70;r.run(500);
   assert(r.c.is("fault")&&!r.c.startup_stop_verified);}
  {StartupRig r;r.run(2200);r.port.frozen_id=11;int base=r.port.word(11,56);
   for(int n=0;n<20;++n){r.port.setword(11,56,base-(n%2?2:0));r.run(200);}
   assert(r.c.is("fault")&&strcmp(r.c.startup_failure,"startup_no_progress")==0);assert(r.c.startup_target_writes==1&&r.c.startup_stop_writes<=1);}
  {StartupRig r;r.run(2500);r.port.frozen_id=11;r.port.setword(11,56,r.port.word(11,56)+12);r.run(500);
   assert(r.c.is("fault")&&strcmp(r.c.startup_failure,"startup_wrong_direction_or_overshoot")==0);}
  {StartupRig r;r.port.setword(1,9,2600);r.run(4000);assert(r.bus.writes==0&&r.c.is("fault"));}
  {StartupRig r;r.run(2200);r.port.setword(11,56,2400);r.run(500);assert(r.c.is("fault"));}
  {StartupRig r;r.run(2200);assert(r.c.emergencyRelease());auto writes=r.bus.writes;r.run(4000);
   assert(r.bus.writes==writes);for(int id:IDS)assert(r.port.regs[id][40]==0);}
  {StartupRig r;r.run(2200);r.c.cancelStartup();assert(r.c.emergencyRelease());r.run(1000);assert(r.c.is("released"));}
  std::puts("PASS: single full target, finite-speed delayed response, six-axis final arrival, cold/USB power cycles, sensor faults, soft reset, stop phases, missing servo, stall, tracking, limits, shoulder and emergency");
}
