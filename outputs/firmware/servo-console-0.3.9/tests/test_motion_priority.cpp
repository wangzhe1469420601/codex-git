#include <cassert>
#include <cstdio>
#include <cstring>
#include "continuous_transport_fixture.h"
#include "control_api.h"
using namespace roarm_control;
struct Rig {
  ContinuousPort p; ControlBus bus; Controller c; Api api;
  Rig():bus(p),c(bus),api(c,123){assert(c.hold());int expected[COUNT];
    for(int i=0;i<COUNT;++i)expected[i]=c.samples[i].position;
    assert(c.enableManualRange(expected));}
  void start(){assert(c.startContinuous(0,1,60,p.word(11,56)));}
  void tick(unsigned ms=100){p.clock+=ms;if(c.continuous_active)assert(c.continuousHeartbeat());c.tick();}
};
int main(){
  {
    Rig r;int origin[COUNT],goal[COUNT];for(int i=0;i<COUNT;++i){origin[i]=r.c.origin[i];goal[i]=r.c.target[i];}
    r.start();r.p.setword(14,56,goal[3]-6);
    for(int n=0;n<12;++n){r.tick();assert(r.c.continuous_active&&!r.c.is("fault"));}
    assert(origin[0]-r.p.word(11,56)>=60);
    assert(r.p.word(14,42)==goal[3]&&r.p.word(14,56)==goal[3]-6);
    assert(r.c.stopContinuous());r.tick();assert(r.c.is("ready"));
    auto writes=r.bus.writes;
    assert(!r.c.disableManualRange());assert(r.c.is("fault")&&!r.c.manual_range_enabled);
    assert(strcmp(r.c.reason,"manual_session_end_position_deviation")==0);
    assert(r.bus.writes==writes);
    for(int i=0;i<COUNT;++i)assert(r.c.origin[i]==origin[i]&&r.p.regs[IDS[i]][40]==1);
    StaticJsonDocument<6144> out;r.api.status(out);
    assert(strcmp(out["manual_audit_policy"],"session_boundaries-v1")==0);
  }
  {
    Rig r;r.start();r.p.setword(14,56,r.c.target[3]-25);r.tick();
    assert(!r.c.is("fault")&&r.c.continuous_active);
    assert(r.c.stopContinuous());r.tick();assert(r.c.is("ready"));
    // A second press within the same session is not a new whole-arm audit.
    r.p.regs[14][66]=1;r.p.setword(14,58,5);
    r.start();r.tick();assert(r.c.continuous_active);assert(r.c.stopContinuous());
    r.p.regs[14][66]=0;r.p.setword(14,58,0);
    assert(!r.c.disableManualRange());assert(r.c.is("fault"));
  }
  {
    Rig r;r.start();r.p.clock+=500;r.c.tick();
    assert(!r.c.continuous_active&&strcmp(r.c.continuous_reason,"continuous_watchdog")==0);
    auto writes=r.bus.writes;r.tick();assert(r.bus.writes==writes);
  }
  {
    Rig r;r.start();r.p.setword(14,56,1023);r.tick();
    assert(r.c.is("fault")&&!r.c.continuous_active);
  }
  std::puts("PASS: inactive deviation audited at session end; repeated presses and watchdog; hard bounds; no rebase");
}
