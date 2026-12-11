#include <cassert>
#include <cstring>
#include <cstdio>
#include <string>
#include "register_transport_fixture.h"
#include "startup_profile.h"
#include "control_api.h"
using namespace roarm_control;
struct Platform:StartupPlatform {
  int mv=12000;
  int powerMillivolts()override{return mv;}
  bool coldPowerOn()override{return true;}
  const StartupProfile& profile()override{return SAVED_STARTUP_PROFILE;}
};
struct Rig {
  FakePort port;ControlBus bus;Controller c;Platform platform;
  Rig():bus(port),c(bus){c.configureStartup(platform);}
  void run(unsigned ms,bool heartbeat=false){
    auto start=port.clock;
    while(port.clock-start<ms){port.clock+=20;if(heartbeat&&c.pose_active)c.poseHeartbeat();c.tick();}
  }
  void prepare(int* expected){
    run(1400);assert(c.is("released"));assert(c.hold());
    for(int i=0;i<COUNT;++i)expected[i]=c.samples[i].position;
    assert(c.enableManualRange(expected));
  }
};
int main(){
  {Rig r;r.run(10000);assert(r.bus.writes==0);assert(r.c.is("released"));
   r.platform.mv=0;r.run(1500);r.platform.mv=12000;r.run(2000);
   assert(r.bus.writes==0&&!r.c.startup_active&&r.c.startup_attempts==0);}
  {Rig r;int p[COUNT];r.prepare(p);auto w=r.bus.writes;
   int goals[COUNT];for(int i=0;i<COUNT;++i)goals[i]=p[i];
   goals[0]+=100;goals[1]-=80;goals[2]+=80;goals[3]-=90;
   assert(r.c.startPose(goals,p,60,3));assert(r.bus.writes==w+1);
   r.run(500,true);assert(r.c.is("ready")&&!r.c.pose_active&&!strcmp(r.c.pose_reason,"pose_arrived"));
   for(int i=0;i<COUNT;++i){assert(r.port.word(IDS[i],42)==goals[i]);assert(r.port.regs[IDS[i]][41]==3);assert(r.c.origin[i]==p[i]);assert(r.port.regs[IDS[i]][40]==1);}
   assert(r.c.pose_stop_writes==0);}
  for(int mode=0;mode<6;++mode){Rig r;int p[COUNT];r.prepare(p);int goals[COUNT];
   for(int i=0;i<COUNT;++i)goals[i]=p[i];
   auto w=r.bus.writes;
   if(mode==0)goals[4]=600;
   if(mode==1)goals[1]+=50;
   if(mode==2)p[0]+=4;
   if(mode==3)r.port.regs[14][40]=0;
   if(mode==4)r.port.regs[12][63]=65;
   if(mode==5){r.port.setword(11,11,2051);goals[0]=2055;}
   assert(!r.c.startPose(goals,p,60,5));assert(r.bus.writes==w);}
  {Rig r;int p[COUNT];r.prepare(p);int goals[COUNT];for(int i=0;i<COUNT;++i)goals[i]=p[i];goals[3]-=200;
   r.port.stall=true;assert(r.c.startPose(goals,p,60,5));auto w=r.bus.writes;
   r.run(700);assert(r.c.is("fault")&&!r.c.pose_active&&r.c.pose_stop_verified);assert(r.bus.writes==w+1);
   assert(!r.c.poseHeartbeat());r.run(2000);assert(r.bus.writes==w+1);}
  {Rig r;int p[COUNT];r.prepare(p);int goals[COUNT];for(int i=0;i<COUNT;++i)goals[i]=p[i];goals[1]-=100;goals[2]+=100;
   r.port.stall=true;assert(r.c.startPose(goals,p,60,5));auto w=r.bus.writes;
   assert(r.c.stopPose());assert(r.c.pose_stop_verified&&r.c.is("ready"));assert(r.bus.writes==w+1);
   assert(r.c.stopPose());assert(r.bus.writes==w+1);}
  {Rig r;int p[COUNT];r.prepare(p);int goals[COUNT];for(int i=0;i<COUNT;++i)goals[i]=p[i];goals[3]-=200;
   r.port.stall=true;assert(r.c.startPose(goals,p,60,5));r.run(3000,true);
   assert(r.c.is("fault")&&!strcmp(r.c.pose_reason,"pose_no_progress")&&r.c.pose_stop_writes==1);}
  {Rig r;int p[COUNT];r.prepare(p);Api api(r.c,123);StaticJsonDocument<768> in;StaticJsonDocument<RESPONSE_CAPACITY> out;
   in["T"]=550;in["req"]=1;in["session"]=123;in["token"]=r.c.token;in["confirm"]="workspace_clear";in["speed"]=60;in["acceleration"]=4;
   auto targets=in.createNestedArray("targets"),expected=in.createNestedArray("expected");
   for(int i=0;i<COUNT;++i){targets.add(p[i]+(i==3?-100:0));expected.add(p[i]);}
   std::string wire;serializeJson(in,wire);api.handle(wire.c_str(),wire.size(),out);assert(out["ok"]==true&&out["pose_active"]==true);
   auto w=r.bus.writes;api.handle(wire.c_str(),wire.size(),out);assert(out["ok"]==false&&r.bus.writes==w);
   const char* query="{\"T\":510,\"req\":2}";api.handle(query,strlen(query),out);
   assert(out["automatic_saved_home"]==false&&!strcmp(out["startup_home_policy"],"explicit_only_saved_pose-v1"));
   assert(out["pose_control_supported"]==true&&!out.overflowed());}
  {Rig r;int p[COUNT];r.prepare(p);assert(r.c.disableManualRange());
   const auto& original=r.platform.profile();int saved[COUNT];for(int i=0;i<COUNT;++i)saved[i]=original.positions[i];
   assert(r.c.requestSavedHome(p,1));r.run(16000);
   assert(r.c.is("ready")&&!strcmp(r.c.startup_phase,"complete"));
   for(int i=0;i<COUNT;++i){assert(r.port.word(IDS[i],42)==saved[i]);assert(r.platform.profile().positions[i]==saved[i]);}
   assert(r.c.startup_target_writes==1&&r.c.startup_attempts==0);
  }
  puts("PASS sync pose targets/acceleration, independent HOME data, guards, stop/watchdog/no-progress, token replay, explicit-only boot");
}
