#include <cassert>
#include <cstdio>
#include <cstring>
#include "startup_fixture.h"
using namespace roarm_control;
void noise(StartupRig& r,unsigned count){for(unsigned i=0;i<count;++i)r.port.incoming.push_back(0xff);}
int main(){
  {StartupRig r;r.run(1090);noise(r,700);r.run(16000);
   assert(!strcmp(r.c.startup_phase,"complete")&&r.c.startup_target_writes==1);
   assert(r.c.startup_bus_discarded==700&&r.c.startup_bus_settle_ms>=70&&r.c.startup_bus_settle_ms<500);}
  for(bool flood:{false,true}){
    StartupRig r;r.run(1090);
    for(int n=0;n<60;++n){noise(r,flood?128:1);r.run(10);}
    assert(r.c.is("fault")&&!strcmp(r.c.startup_failure,"bus_not_quiet")&&r.bus.writes==0);
    assert(r.c.startup_bus_settle_ms<=500&&r.c.startup_bus_discarded<=4096);
    r.port.incoming.clear();r.run(3000);assert(r.bus.writes==0&&r.c.startup_attempts==1);
  }
  {StartupRig r;r.run(1090);noise(r,500);r.run(10);assert(r.c.startup_active);
   assert(r.c.cancelStartup());r.run(1000);assert(r.bus.writes==0&&!r.c.startup_active);}
  {StartupRig r;r.run(1090);noise(r,500);r.run(10);r.off(1400);
   assert(!r.c.startup_active&&r.bus.writes==0&&r.c.is("waiting_power"));}
  {StartupRig r;r.run(1090);noise(r,300);r.port.missing=13;r.run(1200);
   assert(r.c.is("fault")&&r.bus.writes==0);r.port.missing=-1;r.run(4000);assert(r.bus.writes==0);}
  {StartupRig r;r.run(2400);assert(r.c.startup_target_writes==1);noise(r,300);r.run(1500);
   assert(r.c.is("fault")&&!strcmp(r.c.startup_failure,"bus_not_quiet"));
   assert(r.c.startup_bus_discarded==0&&r.c.startup_stop_writes<=1);
   auto w=r.bus.writes;r.run(4000);assert(r.bus.writes==w&&r.c.startup_target_writes==1);}
  puts("PASS bounded 700-byte pre-read drain; duration/byte limits zero writes; cancel/power-loss responsive; read/motion faults never retry");
}
