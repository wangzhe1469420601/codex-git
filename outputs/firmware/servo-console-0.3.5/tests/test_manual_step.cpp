// Legacy discrete behavior remains unchanged; in-memory registers only.
#include <cassert>
#include <cstring>
#include <cstdio>
#include "register_transport_fixture.h"
#include "control_api.h"
using namespace roarm_control;
void settle(Controller& c,FakePort& p){
  for(int n=0;n<60&&c.is("moving");++n){p.clock+=100;c.tick();}
}
int main(){
  for(int axis=0;axis<5;++axis){
    FakePort p;ControlBus bus(p);Controller c(bus);assert(c.hold());
    const int leader=axis==0?0:axis==1?1:axis+1;
    int original[COUNT];for(int i=0;i<COUNT;++i)original[i]=c.origin[i];
    auto before=bus.writes;
    assert(!c.move(axis,11,100,original[leader]));assert(bus.writes==before);
    for(int n=0;n<3;++n){assert(c.move(axis,10,100,c.samples[leader].position));settle(c,p);assert(c.is("ready"));}
    assert(!c.move(axis,3,100,c.samples[leader].position));assert(bus.writes==before+3);
    assert(p.word(IDS[leader],42)==original[leader]+(axis==0?-30:30));
    if(axis==1)assert(p.word(13,42)==original[2]-30);
    for(int i=0;i<COUNT;++i)assert(c.origin[i]==original[i]&&p.regs[IDS[i]][40]==1);
  }
  {
    FakePort p;ControlBus bus(p);Controller c(bus);assert(c.hold());p.stall=true;
    auto before=bus.writes;assert(c.move(0,10,100,c.samples[0].position));settle(c,p);
    assert(c.is("fault")&&strcmp(c.reason,"arrival_timeout_no_retry")==0&&bus.writes==before+1);
  }
  puts("PASS: legacy five-axis 10-tick steps, original envelope, torque and timeout without retry");
}
