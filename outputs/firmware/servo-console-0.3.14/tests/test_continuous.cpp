// Exercise real firmware API with a deterministic fake bus, never a COM port.
#include <cassert>
#include <cstring>
#include <cstdio>
#include "continuous_transport_fixture.h"
#include "control_api.h"
using namespace roarm_control;
#include <string>
#include <functional>

struct Rig {
  ContinuousPort p;ControlBus bus;Controller c;Api api;
  StaticJsonDocument<6144> out;
  int origins[COUNT];unsigned request=0;
  Rig():bus(p),c(bus),api(c,123){
    assert(c.hold());for(int i=0;i<COUNT;++i){origins[i]=c.origin[i];p.setword(IDS[i],9,origins[i]-32);p.setword(IDS[i],11,origins[i]+32);}
    assert(c.enableManualRange(origins));
  }
  void call(int command,std::function<void(JsonDocument&)> edit={}){
    StaticJsonDocument<768> in;
    in["T"]=command;in["req"]=++request;
    if(command>=521&&command!=527){in["session"]=123;in["token"]=c.token;}
    if(command==530){in["axis"]=0;in["direction"]=1;in["speed"]=100;in["expected"]=p.word(11,56);in["confirm"]="workspace_clear";}
    if(edit)edit(in);
    std::string line;serializeJson(in,line);api.handle(line.c_str(),line.size(),out);
    assert(!out.overflowed());
  }
  void start(int axis=0,int direction=1,int speed=100){
    call(530,[&](JsonDocument& in){
      in["axis"]=axis;in["direction"]=direction;in["speed"]=speed;
      in["expected"]=p.word(IDS[axis==0?0:axis==1?1:axis+1],56);
    });assert(out["ok"]==true&&out["T"]==5301);
  }
  void advance(unsigned ms=50,bool heartbeat=true){
    p.clock+=ms;if(heartbeat&&c.continuous_active){call(531);assert(out["ok"]==true);}
    c.tick();
  }
  void preserved(){for(int i=0;i<COUNT;++i)assert(c.origin[i]==origins[i]&&p.regs[IDS[i]][40]==1);}
  void noResume(){
    const auto writes=bus.writes;call(531);assert(out["ok"]==false&&!c.continuous_active);
    for(int n=0;n<10;++n){p.clock+=100;c.tick();}assert(bus.writes==writes);preserved();
  }
};

void capabilities(){
  Rig r;r.call(510);
  assert(r.out["manual_continuous"]==true);
  assert(r.out["continuous_watchdog_ms"]==500&&r.out["continuous_max_speed_ticks_s"]==100);
  assert(r.out["max_step_ticks"]==10&&r.out["max_from_start_ticks"]==32);
  assert(r.out["continuous_active"]==false&&r.out["continuous_axis"]==-1&&r.out["continuous_direction"]==0);
  assert(strcmp(r.out["build"],"roarm-servo-console-0.3.14")==0);
}

void validationAndIdentity(){
  const std::pair<const char*,const char*> invalid[]={
    {"axis","-1"},{"axis","5"},{"axis","0.0"},{"axis","true"},{"axis","null"},
    {"direction","0"},{"direction","2"},{"direction","-2"},{"direction","1.0"},{"direction","true"},
    {"speed","19"},{"speed","101"},{"speed","20.0"},{"speed","null"},
    {"expected","-1"},{"expected","4096"},{"expected","2050.0"},
    {"confirm","\"wrong\""},{"confirm","null"},{"token","0"},{"session","124"},
    {"delta","1"},{"unknown","true"}
  };
  for(auto item:invalid){
    Rig r;const auto writes=r.bus.writes,token=r.c.token;
    r.call(530,[&](JsonDocument& in){in[item.first]=serialized(item.second);});
    assert(r.out["ok"]==false&&r.bus.writes==writes&&r.c.token==token&&!r.c.continuous_active);
  }
  for(const char* field:{"axis","direction","speed","expected","confirm","token","session"}){
    Rig r;auto writes=r.bus.writes;r.call(530,[&](JsonDocument& in){in.remove(field);});
    assert(r.out["ok"]==false&&r.bus.writes==writes&&!r.c.continuous_active);
  }
  Rig r;auto initial=r.c.token;r.start();auto writes=r.bus.writes;
  for(int command:{530,531,532}){
    r.call(command,[&](JsonDocument& in){in["token"]=initial;});
    assert(r.out["ok"]==false&&r.bus.writes==writes&&r.c.continuous_active);
    r.call(command,[](JsonDocument& in){in["session"]=124;});
    assert(r.out["ok"]==false&&r.bus.writes==writes&&r.c.continuous_active);
  }
  r.call(530);assert(r.out["ok"]==false&&r.bus.writes==writes);
  for(int command:{531,532}){
    r.call(command,[](JsonDocument& in){in["axis"]=0;});assert(r.out["ok"]==false&&r.bus.writes==writes);
  }
  r.advance();r.call(532);assert(r.out["ok"]==true);r.preserved();
}

void initialGuards(){
  for(int failure=0;failure<10;++failure){
    Rig r;auto writes=r.bus.writes;
    switch(failure){
      case 0:r.c.state="fault";r.c.reason="arrival_timeout_no_retry";break;
      case 1:r.c.paused=true;break;
      case 2:r.p.regs[11][40]=0;break;
      case 3:r.p.regs[11][66]=1;break;
      case 4:r.p.flags=4;break;
      case 5:r.p.setword(11,42,r.origins[0]+1);break;
      case 6:r.p.setword(11,56,r.origins[0]+33);break;
      case 7:r.c.home_active=true;break;
      case 8:r.p.missing=11;break;
      case 9:r.c.state="waiting_power";break;
    }
    r.call(530);assert(r.out["ok"]==false&&r.bus.writes==writes&&!r.c.continuous_active);
  }
  Rig r;auto writes=r.bus.writes;r.call(530,[](JsonDocument& in){in["expected"]=2047;});
  assert(r.out["ok"]==false&&r.bus.writes==writes);
}

void directionsSpeedAndEnvelope(){
  for(int axis=0;axis<5;++axis)for(int direction:{-1,1})for(int speed:{20,100}){
    Rig r;const int lead=axis==0?0:axis==1?1:axis+1;auto writes=r.bus.writes;
    r.start(axis,direction,speed);assert(r.bus.writes==writes+1);
    const auto start=r.p.clock;r.advance(100);
    const int sign=axis==0?-direction:direction;
    assert(r.p.word(IDS[lead],42)==r.origins[lead]+sign*32);
    for(int n=0;n<100&&r.c.continuous_active;++n){
      r.advance(50);
      for(int i=0;i<COUNT;++i)assert(abs(r.p.word(IDS[i],42)-r.origins[i])<=32);
    }
    assert(!r.c.continuous_active&&r.c.is("ready"));
    assert(strcmp(r.c.continuous_reason,"continuous_boundary")==0);
    assert(r.p.word(IDS[lead],42)==r.origins[lead]+sign*32);
    if(axis==1)assert(r.p.word(13,42)==r.origins[2]-direction*32);
    for(int i=0;i<COUNT;++i)if(i!=lead&&!(axis==1&&i==2))assert(r.p.word(IDS[i],42)==r.origins[i]);
    assert(uint32_t(r.p.clock-start)>=unsigned(32000/speed));r.noResume();
    writes=r.bus.writes;r.start(axis,direction,speed);
    assert(!r.c.continuous_active&&r.bus.writes==writes); // Already at boundary: no write.
    r.start(axis,-direction,speed);assert(r.c.continuous_active);r.advance();r.call(532);r.preserved();
  }
}

void measuredStopAndPause(){
  for(int axis=0;axis<5;++axis){
    Rig r;const int lead=axis==0?0:axis==1?1:axis+1;r.start(axis);r.advance(100);
    r.p.stall=true;
    r.p.setword(IDS[lead],56,r.origins[lead]+(axis==0?-3:3));
    if(axis==1)r.p.setword(13,56,r.origins[2]-2);
    int measured[COUNT];for(int i=0;i<COUNT;++i)measured[i]=r.p.word(IDS[i],56);
    auto writes=r.bus.writes;r.call(532);
    assert(r.out["ok"]==true&&r.out["T"]==5321&&!r.c.continuous_active&&r.bus.writes==writes+1);
    assert(r.c.is("ready")&&!r.c.paused&&r.c.continuous_axis==-1&&r.c.continuous_direction==0);
    for(int i=0;i<COUNT;++i)assert(r.p.word(IDS[i],42)==measured[i]);
    const auto& stop=r.p.packets;
    int stop_index=-1;for(size_t i=0;i<stop.size();++i)if(stop[i][4]==0x83)stop_index=int(i);
    assert(stop_index>=0&&stop[stop_index][5]==41);
    assert(stop[stop_index].size()==unsigned(axis==1?24:16));
    writes=r.bus.writes;auto reads=r.bus.reader.transactions;r.call(532);
    assert(r.out["ok"]==true&&r.bus.writes==writes&&r.bus.reader.transactions==reads);r.noResume();
  }
  Rig r;r.start();r.advance();auto writes=r.bus.writes;r.call(523);
  assert(r.out["ok"]==true&&!r.c.continuous_active&&r.c.paused&&r.bus.writes==writes+1);
  r.call(530);assert(r.out["ok"]==false);r.noResume();
}

void watchdogAndRollover(){
  for(bool rollover:{false,true}){
    Rig r;if(rollover)r.p.clock=UINT32_MAX-200;r.start();assert(r.c.continuousHeartbeat());
    auto contact=r.p.clock;r.advance(100,false);
    r.p.clock=contact+499;assert(!r.c.expireContinuous()&&r.c.continuous_active);
    r.p.clock=contact+500;auto writes=r.bus.writes;r.call(531);
    assert(r.out["ok"]==false&&!r.c.continuous_active&&r.bus.writes==writes+1);
    assert(strcmp(r.c.continuous_reason,"continuous_watchdog")==0);r.noResume();
  }
  Rig r;r.start();const auto contact=r.p.clock;
  for(int n=1;n<=5;++n){r.p.clock=contact+100*n;r.call(n%2?510:520);r.c.tick();}
  assert(!r.c.continuous_active&&strcmp(r.c.continuous_reason,"continuous_watchdog")==0);r.noResume();
}

void faultAndNoRetry(){
  for(int axis:{0,1}){
    Rig r;r.start(axis);r.p.stall=true;
    for(int n=0;n<30&&r.c.continuous_active;++n)r.advance();
    assert(r.c.is("fault")&&!r.c.continuous_active&&strcmp(r.c.reason,"continuous_stall_no_retry")==0);
    for(int i=0;i<COUNT;++i)assert(r.p.word(IDS[i],42)==r.origins[i]);
    r.noResume();auto writes=r.bus.writes;r.call(530);assert(r.out["ok"]==false&&r.bus.writes==writes);
    r.call(532);assert(r.out["ok"]==true&&r.c.is("fault")&&r.bus.writes==writes);
  }
  // A one-tick remaining range does not turn an unmoving arm into a boundary success.
  {Rig r;r.p.stall=true;r.p.setword(11,56,r.origins[0]-31);r.p.setword(11,42,r.origins[0]-31);r.c.target[0]-=31;
   r.start();for(int n=0;n<30&&r.c.continuous_active;++n)r.advance();
   assert(r.c.is("fault")&&strcmp(r.c.reason,"continuous_stall_no_retry")==0);r.preserved();}
  for(int mode=0;mode<5;++mode){
    Rig r;r.start();r.advance();auto writes=r.bus.writes;
    if(mode==0)r.p.missing=11;
    if(mode==1)r.p.ignore_goals=true;
    if(mode==2)r.p.flags=4;
    if(mode==3)r.p.corrupt_id=11;
    if(mode==4)r.p.short_write=true;
    if(mode==1)r.call(532);else r.advance();
    assert(r.c.is("fault")&&!r.c.continuous_active);
    assert(r.bus.writes==writes+(mode==1?1:0));
    writes=r.bus.writes;r.p.clock+=1000;r.c.tick();assert(r.bus.writes==writes);r.preserved();
  }
  // Stop failures must not be reported as stopped, and must never replay a write.
  for(int mode=0;mode<3;++mode){
    Rig r;r.start();r.advance(100);r.p.stall=true;r.p.setword(11,56,r.origins[0]-3);
    if(mode==0)r.p.missing=11;
    if(mode==1)r.p.ignore_goals=true;
    if(mode==2)r.p.setword(11,56,r.origins[0]-33);
    auto writes=r.bus.writes;r.call(532);assert(r.out["ok"]==false&&r.c.is("fault")&&!r.c.continuous_active);
    assert(r.bus.writes==writes+(mode==1?1:0));r.noResume();
  }
}

void interlocks(){
  Rig r;r.start();r.advance();auto writes=r.bus.writes;
  r.call(511,[](JsonDocument& in){in["id"]=11;});assert(r.out["ok"]==false);
  r.call(521,[](JsonDocument& in){in["confirm"]="hold_current";});assert(r.out["ok"]==false);
  r.call(522,[](JsonDocument& in){in["axis"]=0;in["delta"]=1;in["speed"]=20;in["expected"]=2050;in["confirm"]="workspace_clear";});assert(r.out["ok"]==false);
  r.call(524,[](JsonDocument& in){in["axis"]=0;in["confirm"]="supported_release";});assert(r.out["ok"]==false);
  assert(r.bus.writes==writes&&r.c.continuous_active);r.preserved();
  r.call(528,[](JsonDocument& in){in["confirm"]="emergency_release";});
  assert(r.out["ok"]==true&&!r.c.continuous_active&&r.c.is("released")&&r.bus.writes==writes+1);
  for(int id:IDS)assert(r.p.regs[id][40]==0);
  writes=r.bus.writes;r.p.clock+=1000;r.c.tick();assert(r.bus.writes==writes);
}

void faultReasonSurvivesLateRequests(){
  Rig r;r.start();r.p.stall=true;
  for(int n=0;n<30&&r.c.continuous_active;++n)r.advance();
  assert(r.c.is("fault"));
  for(int command:{531,530,532,523}){
    r.call(command);
    assert(r.c.is("fault")&&strcmp(r.c.reason,"continuous_stall_no_retry")==0);
  }
}

void shoulderFaultStillCapturesMeasuredStop(){
  Rig r;r.start(1);r.advance(100);r.p.stall=true;
  // Valid measured positions but a newly misaligned pair: stop both in place,
  // preserve the health fault, and never continue toward the pending goals.
  r.p.setword(12,56,r.origins[1]+20);r.p.setword(13,56,r.origins[2]+10);
  auto writes=r.bus.writes;r.advance();
  assert(!r.c.continuous_active&&r.c.is("fault")&&r.bus.writes==writes+1);
  assert(r.p.word(12,42)==r.origins[1]+20&&r.p.word(13,42)==r.origins[2]+10);
  assert(strcmp(r.c.reason,"shoulder_pair_alignment_unverified")==0);r.noResume();
}

void followerEnvelopeAndServoLimits(){
  Rig r;r.p.setword(12,56,r.origins[1]+10);r.p.setword(12,42,r.origins[1]+10);r.c.target[1]+=10;
  r.p.setword(13,56,r.origins[2]-30);r.p.setword(13,42,r.origins[2]-30);r.c.target[2]-=30;
  r.start(1);r.advance(100);r.advance(100);r.advance(100);
  assert(!r.c.continuous_active&&r.c.is("ready"));
  assert(r.p.word(12,42)==r.origins[1]+12&&r.p.word(13,42)==r.origins[2]-32);r.preserved();
  Rig limited;limited.p.setword(11,11,limited.origins[0]+5);limited.start(0,-1);
  limited.advance(100);limited.advance(100);limited.advance(100);
  assert(!limited.c.continuous_active&&limited.c.is("ready")&&limited.p.word(11,42)==limited.origins[0]+5);limited.preserved();
}

void unexpectedMotionAndGoals(){
  for(int mode=0;mode<3;++mode){
    Rig r;r.start();r.advance();r.p.stall=true;const auto writes=r.bus.writes;
    if(mode==0)r.p.setword(11,56,r.origins[0]+5);
    if(mode==1)r.p.setword(15,56,r.origins[4]+33);
    if(mode==2)r.p.setword(11,42,r.origins[0]+5);
    r.advance();assert(r.c.is("fault")&&!r.c.continuous_active&&r.bus.writes==writes+1);
    if(mode!=1)assert(r.p.word(11,42)==r.p.word(11,56));r.noResume();
  }
}

class TimingPort:public ContinuousPort {
 public:
  unsigned read_delay=0;bool fail_goals=false;
  size_t write(const uint8_t* packet,size_t count)override{
    if(fail_goals&&packet[4]==0x83&&packet[5]==41)return count-1;
    const auto result=ContinuousPort::write(packet,count);
    if(packet[4]==2)clock+=read_delay;
    return result;
  }
};

void blockingReadAndShortGoalWrite(){
  {
    TimingPort p;ControlBus bus(p);Controller c(bus);assert(c.hold());int initial[COUNT];for(int i=0;i<COUNT;++i)initial[i]=c.samples[i].position;assert(c.enableManualRange(initial));
    assert(c.startContinuous(0,1,100,p.word(11,56)));const auto contact=p.clock;
    p.clock+=100;c.tick();const auto writes=bus.writes;const int measured=p.word(11,56);
    p.stall=true;p.clock=contact+480;p.read_delay=1;c.tick();
    assert(!c.continuous_active&&c.is("ready")&&bus.writes==writes+1);
    assert(strcmp(c.continuous_reason,"continuous_watchdog")==0&&p.word(11,42)==measured);
  }
  for(bool on_stop:{false,true}){
    TimingPort p;ControlBus bus(p);Controller c(bus);assert(c.hold());int initial[COUNT];for(int i=0;i<COUNT;++i)initial[i]=c.samples[i].position;assert(c.enableManualRange(initial));
    if(on_stop)assert(c.startContinuous(0,1,100,p.word(11,56)));
    const auto writes=bus.writes;p.fail_goals=true;
    if(on_stop)assert(!c.stopContinuous());else assert(!c.startContinuous(0,1,100,p.word(11,56)));
    assert(c.is("fault")&&!c.continuous_active&&bus.writes==writes+1);
    p.clock+=1000;c.tick();assert(c.stopContinuous());assert(bus.writes==writes+1);
    for(int id:IDS)assert(p.regs[id][40]==1);
  }
}

void staleFeedbackCannotBecomeNewGoal(){
  {
    TimingPort p;ControlBus bus(p);Controller c(bus);assert(c.hold());int initial[COUNT];for(int i=0;i<COUNT;++i)initial[i]=c.samples[i].position;assert(c.enableManualRange(initial));
    const auto writes=bus.writes;p.read_delay=21;
    assert(!c.startContinuous(0,1,100,p.word(11,56))&&bus.writes==writes);
  }
  {
    TimingPort p;ControlBus bus(p);Controller c(bus);assert(c.hold());int initial[COUNT];for(int i=0;i<COUNT;++i)initial[i]=c.samples[i].position;assert(c.enableManualRange(initial));
    assert(c.startContinuous(1,1,100,p.word(12,56)));p.clock+=100;c.tick();
    const auto writes=bus.writes;p.read_delay=21;
    assert(!c.stopContinuous()&&c.is("fault")&&bus.writes==writes);
    assert(strcmp(c.continuous_reason,"continuous_stop_feedback_stale")==0);
  }
}

void unsettledBoundaryTimesOut(){
  Rig r;r.start();r.p.regs[11][66]=1;
  for(int n=0;n<230&&r.c.continuous_active;++n){r.advance();if(!r.p.pursuing[11])r.p.regs[11][66]=1;}
  assert(r.c.is("fault")&&!r.c.continuous_active);
  assert(strcmp(r.c.reason,"continuous_arrival_timeout_no_retry")==0);r.noResume();
}

int main(){
  capabilities();validationAndIdentity();initialGuards();directionsSpeedAndEnvelope();
  measuredStopAndPause();watchdogAndRollover();faultAndNoRetry();interlocks();faultReasonSurvivesLateRequests();
  shoulderFaultStillCapturesMeasuredStop();
  followerEnvelopeAndServoLimits();unexpectedMotionAndGoals();blockingReadAndShortGoalWrite();
  staleFeedbackCannotBecomeNewGoal();
  unsettledBoundaryTimesOut();
  puts("PASS: capabilities, strict inputs/identity, readiness, 20 axis/direction/speed combinations, measured stop, pause, watchdog, rollover, stall, faults, no retry and interlocks");
}
