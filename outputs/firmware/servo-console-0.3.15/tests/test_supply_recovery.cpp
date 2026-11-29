#include <cassert>
#include <cstdio>
#include <cstring>
#include "startup_fixture.h"
using namespace roarm_control;
static void initialFault(StartupRig& r){
  r.off();r.on();r.platform.mv=14000;r.run(100);
  assert(r.c.is("fault") && r.c.failure_power_mv==14000 && r.bus.writes==0);
  r.platform.mv=12140;r.run(1200);
  assert(r.c.startupSupplyRecoveryAvailable());
}
struct DroppingPower:FakeStartup {
  int calls=0,drop_at=0;
  int powerMillivolts()override{return ++calls>=drop_at && drop_at>0?9000:mv;}
};
int main(){
  for(int ramp:{1001,6000,9999}){
    StartupRig r;r.off();r.on();r.platform.mv=ramp;r.run(10000);
    assert(r.c.is("waiting_power") && r.bus.writes==0 && r.c.startup_attempts==0);
    r.platform.mv=12000;r.run(16000);assert(r.c.is("ready") && r.c.startup_target_writes==1);
  }
  for(int edge:{10000,13000}){
    StartupRig r;r.off();r.on();r.platform.mv=edge;r.run(900);
    assert(r.c.startup_attempts==0 && r.bus.writes==0);
    r.run(15000);assert(r.c.is("ready") && r.c.startup_target_writes==1);
  }
  {StartupRig r;r.off();r.on();r.run(900);r.platform.mv=9999;r.run(100);r.platform.mv=12000;r.run(900);
   assert(r.c.startup_attempts==0 && r.bus.writes==0);r.run(16000);assert(r.c.startup_target_writes==1);}
  {StartupRig r;r.off();r.on();r.platform.mv=6000;r.run(1000);r.c.cancelStartup();r.platform.mv=12000;r.run(16000);
   assert(r.bus.writes==0 && r.c.startup_attempts==0);}
  {StartupRig r;initialFault(r);assert(r.c.hold());assert(r.c.is("ready"));
   assert(r.bus.writes==2 && r.c.startup_target_writes==0 && r.c.startup_attempts==0);
   assert(r.c.failure_power_mv==14000 && !strcmp(r.c.failure_phase,"waiting_power"));
   const auto writes=r.bus.writes;r.run(16000);assert(r.bus.writes==writes && !r.c.startupSupplyRecoveryAvailable());}
  for(int condition=0;condition<8;++condition){
    StartupRig r;initialFault(r);
    if(condition==0)r.port.regs[11][40]=1;
    if(condition==1)r.port.setword(11,42,2048);
    if(condition==2)r.port.setword(12,56,949);
    if(condition==3)r.port.moving_override=1;
    if(condition==4)r.port.setword(15,56,699);
    if(condition==5)r.platform.mv=9000;
    if(condition==6)r.platform.mv=14000;
    if(condition==7)r.platform.mv=-1;
    assert(!r.c.hold() && r.bus.writes==0);
  }
  for(int at:{1,2,3,4,5}){
    StartupRig r;initialFault(r);DroppingPower p;p.mv=12140;p.drop_at=at;r.c.startup_platform=&p;
    assert(!r.c.hold());
    assert(r.bus.writes==(at==5?1U:0U));
    for(int id:IDS)assert(r.port.regs[id][40]==0);
  }
  {StartupRig r;r.off();r.platform.mv=-1;r.run(100);r.platform.mv=12000;r.run(2000);
   assert(!r.c.startupSupplyRecoveryAvailable() && !r.c.hold() && r.bus.writes==0);}
  {StartupRig r;r.run(2200);r.platform.mv=9000;r.run(500);assert(r.c.is("fault"));
   r.platform.mv=12000;r.run(4000);assert(!r.c.startupSupplyRecoveryAvailable());
   const auto writes=r.bus.writes;assert(!r.c.hold() && r.bus.writes==writes);}
  std::puts("PASS: supply ramp, boundaries, qualification reset, cancellation, explicit zero-motion recovery, immutable fault voltage, health denials and voltage recheck before goal/torque");
}
