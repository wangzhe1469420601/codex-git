#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include "health_snapshot_fixture.h"
using namespace roarm_control;
void prepare(StartupRig& r,int* expected){
  assert(r.c.cancelStartup());
  int positions[]={2055,949,3151,3097,2531,2494};
  for(int i=0;i<COUNT;++i)r.port.setword(IDS[i],56,positions[i]);
  assert(r.c.hold());
  for(int i=0;i<COUNT;++i)expected[i]=r.port.word(IDS[i],56);
}
int main(){
  {StartupRig r;int expected[COUNT];prepare(r,expected);auto writes=r.bus.writes;auto packet_start=r.port.packets.size();
   assert(r.c.requestSavedHome(expected,1));assert(r.bus.writes==writes);
   r.run(16000);assert(r.c.is("ready")&&!strcmp(r.c.startup_phase,"complete"));
   assert(!strcmp(r.c.startup_trigger,"requested")&&r.c.startup_attempts==0);
   assert(r.bus.writes==writes+1&&r.c.startup_target_writes==1&&r.c.startup_stop_writes==0);
   for(int i=0;i<COUNT;++i){assert(r.port.regs[IDS[i]][40]==1);assert(r.port.word(IDS[i],42)==SAVED_STARTUP_PROFILE.positions[i]);assert(r.c.origin[i]==expected[i]);}
   for(size_t n=packet_start;n<r.port.packets.size();++n){const auto& p=r.port.packets[n];assert(!(p[4]==0x83&&p[5]==40));}
   assert(!r.c.requestSavedHome(expected,1));r.run(5000);assert(r.bus.writes==writes+1);
  }
  for(bool early:{false,true}){
    StartupRig r;int p[COUNT];prepare(r,p);auto writes=r.bus.writes;
    assert(r.c.requestSavedHome(p,1));r.run(early?50:1200);
    assert(r.c.cancelStartup());r.run(1000);
    assert(r.c.startup_stop_verified&&!r.c.startup_active&&r.c.is("ready"));
    assert(r.bus.writes==writes+(early?0:2));assert(r.c.startup_stop_writes==(early?0:1));
    auto done=r.bus.writes;r.run(5000);assert(r.bus.writes==done);
    for(int i=0;i<COUNT;++i)assert(r.c.origin[i]==p[i]);
  }
  for(int mode=0;mode<8;++mode){
    StartupRig r;int p[COUNT];prepare(r,p);auto w=r.bus.writes;
    if(mode==0)r.port.regs[13][40]=0;
    if(mode==1)r.port.regs[14][63]=65;
    if(mode==2)r.port.regs[12][66]=1;
    if(mode==3)r.platform.mv=0;
    if(mode==4)p[1]+=4;
    if(mode==5){r.c.state="fault";r.c.reason="position_changed_while_holding";}
    if(mode==6)assert(r.c.enableManualRange(p));
    if(mode==7)r.port.missing=13;
    assert(!r.c.requestSavedHome(p,1));assert(r.bus.writes==w);
  }
  {StartupRig r;int p[COUNT];prepare(r,p);auto w=r.bus.writes;
   assert(r.c.requestSavedHome(p,1));r.run(60);r.port.setword(12,56,p[1]+4);r.run(1000);
   assert(r.c.is("fault")&&r.bus.writes==w&&r.c.startup_target_writes==0);}
  for(int mode=0;mode<3;++mode){
    StartupRig r;int p[COUNT];prepare(r,p);assert(r.c.requestSavedHome(p,1));r.run(500);
    if(mode==0)r.port.frozen=true;
    if(mode==1)r.port.missing=13;
    if(mode==2){r.port.frozen=true;r.port.setword(12,56,p[1]-25);}
    r.run(5000);assert(r.c.is("fault")&&r.c.startup_target_writes==1&&r.c.startup_stop_writes<=1);
    auto w=r.bus.writes;assert(!r.c.requestSavedHome(p,2));r.run(5000);assert(r.bus.writes==w);
  }
  {HealthRig r;r.run(2200);r.port.pulse=true;r.port.pulse_address=56;r.port.pulse_status=0;r.port.pulse_register=62;r.port.pulse_value=99;r.run(800);
   assert(r.c.is("fault")&&r.c.startup_stop_verified);int expected[COUNT];
   for(int i=0;i<COUNT;++i)expected[i]=r.port.word(IDS[i],56);
   assert(r.c.recoverManualHold(expected));assert(r.c.requestSavedHome(expected,1));
   r.run(15000);assert(r.c.is("ready"));
   assert(r.c.previous_failure.valid&&r.c.previous_failure.sample.voltage==99);
   Api api(r.c,123);StaticJsonDocument<RESPONSE_CAPACITY> reply;
   const char* query="{\"T\":510,\"req\":1}";api.handle(query,strlen(query),reply);
   assert(!reply.overflowed()&&reply["previous_startup_diagnostic"]["fault_sample"]["voltage_decivolts"]==99);
   assert(!strcmp(reply["startup_trigger"],"requested"));
   printf("archived full pool=%u wire=%u\n",unsigned(reply.memoryUsage()),unsigned(measureJson(reply)));
  }
  {StartupRig r;int p[COUNT];prepare(r,p);Api api(r.c,123);StaticJsonDocument<768> input;StaticJsonDocument<RESPONSE_CAPACITY> output;
   input["T"]=546;input["req"]=1;input["session"]=123;input["token"]=r.c.token;
   input["request_id"]=1;input["confirm"]="saved_pose_path_clear";
   auto a=input.createNestedArray("expected");for(int v:p)a.add(v);
   std::string request;serializeJson(input,request);api.handle(request.c_str(),request.size(),output);assert(output["ok"]==true);
   auto writes=r.bus.writes;api.handle(request.c_str(),request.size(),output);assert(output["ok"]==false&&r.bus.writes==writes);
   r.run(16000);input["token"]=r.c.token;request.clear();serializeJson(input,request);api.handle(request.c_str(),request.size(),output);
   assert(output["ok"]==false&&r.c.saved_home_request_id==1);
  }
  puts("PASS requested saved absolute home: verified on-torque start, one full goal, no torque writes, stable guards, stop/fault no retry, prior raw evidence, token and sequence replay rejection");
}
