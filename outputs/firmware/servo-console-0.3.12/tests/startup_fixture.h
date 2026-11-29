#pragma once
#include "register_transport_fixture.h"
#include "startup_profile.h"
#include "controller.h"
class DynamicPort:public FakePort {
 public:
  bool powered=true,frozen=false;
  int breakaway=10,rate=100,max_lead=0,goal_writes=0;
  int moving_override=-1,frozen_id=-1;
  bool pursuing[16]={};uint32_t goal_at[16]={};int remainder[16]={};
  DynamicPort(){
    stall=true;
    int positions[]={2300,2300,1796,2300,2700,2800};
    for(int i=0;i<6;++i){int id=roarm_control::IDS[i];setword(id,56,positions[i]);setword(id,42,0);regs[id][40]=0;}
  }
  size_t write(const uint8_t* p,size_t size)override{
    if(!powered){packets.emplace_back(p,p+size);return size;}
    if(p[4]==2&&p[5]==56&&moving_override>=0){regs[p[2]][66]=moving_override;setword(p[2],58,moving_override?5:0);}
    if(p[4]==0x83&&p[5]==41){
      ++goal_writes;
      for(size_t k=7;k+7<size-1;k+=8){
        int id=p[k],goal=int(p[k+2])+(int(p[k+3])<<8);
        int lead=abs(goal-word(id,56));if(lead>max_lead)max_lead=lead;
        if(goal!=word(id,42))goal_at[id]=clock;
      }
    }
    return FakePort::write(p,size);
  }
  void advance(unsigned ms){
    clock+=ms;
    for(int id:roarm_control::IDS){
      if(!powered||!regs[id][40]){regs[id][66]=0;setword(id,58,0);continue;}
      int error=word(id,42)-word(id,56);
      if(abs(error)>breakaway)pursuing[id]=true;
      if(!error&&uint32_t(clock-goal_at[id])>500)pursuing[id]=false;
      int step=0;
      int native_rate=std::min(rate,word(id,46));
      if(pursuing[id]&&!frozen&&id!=frozen_id){remainder[id]+=native_rate*int(ms);step=remainder[id]/1000;remainder[id]%=1000;}
      if(step>abs(error))step=abs(error);
      if(error<0)step=-step;
      setword(id,56,word(id,56)+step);
      regs[id][66]=(step&&word(id,56)!=word(id,42))?1:0;
      setword(id,58,regs[id][66]?native_rate:0);
    }
  }
};
struct FakeStartup:roarm_control::StartupPlatform {
  int mv=12000;bool cold=true;
  roarm_control::StartupProfile config=roarm_control::SAVED_STARTUP_PROFILE;
  int powerMillivolts()override{return mv;}
  bool coldPowerOn()override{return cold;}
  const roarm_control::StartupProfile& profile()override{return config;}
};
struct StartupRig {
  DynamicPort port;roarm_control::ControlBus bus;roarm_control::Controller c;FakeStartup platform;
  StartupRig():bus(port),c(bus){c.configureStartup(platform);}
  void run(unsigned ms){for(unsigned n=0;n<ms;n+=10){port.advance(10);c.tick();}}
  void off(unsigned ms=1300){platform.mv=0;port.powered=false;run(ms);}
  void on(){platform.mv=12000;port.powered=true;for(int id:roarm_control::IDS){port.regs[id][40]=0;port.setword(id,42,0);}}
};
