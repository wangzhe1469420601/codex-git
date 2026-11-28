#include <cassert>
#include <cstdio>
#include <cstring>
#include "register_transport_fixture.h"
#include "control_api.h"
using namespace roarm_control;
struct Rig {
  FakePort p; ControlBus bus; Controller c; Api api; int origins[COUNT];
  Rig():bus(p),c(bus),api(c,123){
    assert(c.hold()); int expected[COUNT];
    for(int i=0;i<COUNT;++i)origins[i]=expected[i]=c.samples[i].position;
    assert(c.enableManualRange(expected));
    c.target[0]=origins[0]+60;p.setword(11,42,c.target[0]);p.setword(11,56,c.target[0]);
    p.setword(14,56,c.target[3]-6);
    assert(!c.disableManualRange());assert(c.is("fault"));
    assert(strcmp(c.reason,"manual_session_end_position_deviation")==0);
  }
  bool recover(bool confirm=true,int change=0){
    char request[384];int expected[COUNT];for(int i=0;i<COUNT;++i)expected[i]=c.samples[i].position;
    expected[0]+=change;
    std::snprintf(request,sizeof(request),"{\"T\":542,\"req\":1,\"session\":123,\"token\":%u,\"confirm\":\"%s\",\"expected\":[%d,%d,%d,%d,%d,%d]}",
      c.token,confirm?"hold_current_after_manual_fault":"unconfirmed",expected[0],expected[1],expected[2],expected[3],expected[4],expected[5]);
    StaticJsonDocument<6144> out;api.handle(request,strlen(request),out);return out["ok"].as<bool>();
  }
};
int main(){
  {Rig r;auto writes=r.bus.writes;assert(r.recover());assert(r.c.is("ready"));
   assert(!r.c.manual_range_enabled&&!r.c.continuous_active);assert(r.bus.writes==writes+1);
   for(int i=0;i<COUNT;++i){assert(r.c.origin[i]==r.origins[i]);assert(r.c.samples[i].torque==1);assert(r.c.samples[i].goal==r.c.samples[i].position);}
   int expected[COUNT];for(int i=0;i<COUNT;++i)expected[i]=r.c.samples[i].position;
   assert(r.c.enableManualRange(expected));}
  {Rig r;auto writes=r.bus.writes;assert(!r.recover(false));assert(r.bus.writes==writes);}
  {Rig r;auto writes=r.bus.writes;assert(!r.recover(true,3));assert(r.bus.writes==writes);}
  {Rig r;r.p.regs[12][66]=1;auto writes=r.bus.writes;assert(!r.recover());assert(r.bus.writes==writes);}
  {Rig r;r.p.regs[12][40]=0;auto writes=r.bus.writes;assert(!r.recover());assert(r.bus.writes==writes);}
  {Rig r;r.c.reason="continuous_wrong_direction";auto writes=r.bus.writes;assert(!r.recover());assert(r.bus.writes==writes);}
  {Rig r;r.p.drift_id=11;auto writes=r.bus.writes;assert(!r.recover());assert(r.bus.writes==writes);}
  {Rig r;r.p.ignore_goals=true;auto writes=r.bus.writes;assert(!r.recover());assert(r.bus.writes==writes+1);r.c.tick();assert(r.bus.writes==writes+1);}
  std::puts("PASS: explicit manual fault recovery preserves origins and torque beyond legacy range; rejects stale, unhealthy and unconfirmed requests; no write retries");
}
