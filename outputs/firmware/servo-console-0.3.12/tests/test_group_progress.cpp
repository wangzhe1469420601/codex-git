// Run against the deployed source or a candidate, with an in-memory STS bus only.
#include <cassert>
#include <cstdio>
#include <cstring>
#include "startup_fixture.h"

using namespace roarm_control;

int main(){
  const int start[COUNT]={2042,2449,1636,2162,2536,2510};
  StartupRig rig;
  for(int i=0;i<COUNT;++i)rig.port.setword(IDS[i],56,start[i]);
  unsigned elapsed=0;
  bool paused=false;
  int previous_shoulder=start[1];
  unsigned plateau_ms=0;
  while(elapsed<15000 && !rig.c.is("ready") && !rig.c.is("fault")){
    // Port follows the original complete goal at its finite native rate.
    // Pause at a 20-tick residual for four seconds, then allow native motion.
    if(rig.c.startup_target_writes==1 && !paused && rig.port.word(14,56)<=2100){
      paused=true;
      previous_shoulder=rig.port.word(12,56);
    }
    if(paused && plateau_ms<4000){
      rig.port.frozen_id=14;
      plateau_ms+=10;
    }else rig.port.frozen_id=-1;
    rig.run(10);
    elapsed+=10;
  }
  int shoulder=rig.port.word(12,56);
  std::printf("state=%s failure=%s axis=%d elbow=%d shoulder=%d shoulder_at_pause=%d plateau_ms=%u target_writes=%u stop_writes=%u\n",
    rig.c.state,rig.c.startup_failure,rig.c.failure_axis>=0?IDS[rig.c.failure_axis]:-1,
    rig.port.word(14,56),shoulder,previous_shoulder,plateau_ms,
    unsigned(rig.c.startup_target_writes),unsigned(rig.c.startup_stop_writes));
  assert(paused && previous_shoulder>shoulder);
  if(!rig.c.is("ready"))return 1;
  for(int i=0;i<COUNT;++i)assert(abs(rig.port.word(IDS[i],56)-rig.platform.config.positions[i])<=8);
  assert(rig.c.startup_target_writes==1 && rig.c.startup_stop_writes==0);
  return 0;
}
