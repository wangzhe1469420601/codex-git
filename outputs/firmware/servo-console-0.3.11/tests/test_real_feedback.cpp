#include <cassert>
#include <cstdio>
#include "startup_fixture.h"
using namespace roarm_control;

int main(){
  StartupRig rig;
  rig.run(2200);
  int full_packets=0;
  for(const auto& packet:rig.port.packets){
    if(packet[4]!=0x83 || packet[5]!=41 || packet[13]!=STARTUP_SPEED)continue;
    assert(packet.size()==8+8*COUNT);
    for(int i=0;i<COUNT;++i){
      const auto* axis=&packet[7+8*i];
      assert(axis[0]==IDS[i] && axis[1]==STARTUP_ACCELERATION_RAW);
      assert((axis[2]+256*axis[3])==rig.platform.config.positions[i]);
      assert((axis[6]+256*axis[7])==STARTUP_SPEED);
    }
    ++full_packets;
  }
  assert(full_packets==1);
  rig.port.frozen=true;
  int hold[]={2041,2284,1802,2085,2565,2520};
  int feedback[]={2041,2289,1798,2091,2567,2520};
  for(int i=0;i<COUNT;++i)rig.port.setword(IDS[i],56,hold[i]);
  rig.run(100);
  assert(rig.c.startup_stop_writes==1);
  for(int i=0;i<COUNT;++i)rig.port.setword(IDS[i],56,feedback[i]);
  rig.port.moving_override=1;
  rig.run(250);
  assert(!rig.c.startup_stop_verified);
  rig.port.moving_override=0;
  rig.run(400);
  assert(rig.c.startup_stop_verified && rig.c.is("fault"));
  assert(rig.c.recoverManualHold(feedback));
  assert(rig.c.enableManualRange(feedback));
  assert(rig.c.startup_target_writes==1 && rig.c.startup_attempts==1);
  for(int residual:{6,8,9,280}){
    StartupRig arrival;
    arrival.run(2200);
    arrival.port.frozen=true;
    const int offsets[]={0,5,-4,residual,2,0};
    for(int i=0;i<COUNT;++i)
      arrival.port.setword(IDS[i],56,arrival.platform.config.positions[i]+offsets[i]);
    arrival.run(5000);
    assert(arrival.c.is(residual<=8?"ready":"fault"));
    assert(arrival.c.startup_target_writes==1);
    if(residual<=8){
      int expected[COUNT];
      for(int i=0;i<COUNT;++i){
        expected[i]=arrival.port.word(IDS[i],56);
        assert(arrival.port.word(IDS[i],42)==arrival.platform.config.positions[i]);
      }
      assert(arrival.c.enableManualRange(expected));
    }
  }
  std::puts("PASS: stationary field residuals, explicit takeover, no retry");
}
