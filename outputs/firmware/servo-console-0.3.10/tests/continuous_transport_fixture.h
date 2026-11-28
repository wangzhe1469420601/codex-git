#pragma once
#include "register_transport_fixture.h"
// Finite-speed motion only for newly commanded goals. External unselected
// drift stays injected until a deliberate new goal, preserving audit tests.
class ContinuousPort:public FakePort {
 public:
  uint32_t motion_at=0;int remainder[16]={};bool pursuing[16]={};int moving_override=-1;
  void integrate(){
    uint32_t elapsed=clock-motion_at;motion_at=clock;if(!elapsed)return;
    for(int id:roarm_control::IDS){
      if(!pursuing[id]||!regs[id][40])continue;
      int error=word(id,42)-word(id,56),step=0;
      if(!stall){remainder[id]+=word(id,46)*int(elapsed);step=remainder[id]/1000;remainder[id]%=1000;}
      if(step>abs(error))step=abs(error);
      if(error<0)step=-step;
      setword(id,56,word(id,56)+step);
      bool moving=word(id,56)!=word(id,42);regs[id][66]=moving;
      setword(id,58,moving?word(id,46):0);if(!moving)pursuing[id]=false;
    }
  }
  uint32_t now()override{integrate();return clock;}
  size_t write(const uint8_t* p,size_t size)override{
    integrate();bool frozen=stall;stall=true;auto result=FakePort::write(p,size);stall=frozen;
    if(p[4]==0x83&&p[5]==41&&!ignore_goals&&!short_write){
      for(size_t k=7;k+7<size-1;k+=8){int id=p[k];pursuing[id]=word(id,42)!=word(id,56);
        regs[id][66]=pursuing[id];setword(id,58,pursuing[id]?word(id,46):0);}
    }
    return result;
  }
};
