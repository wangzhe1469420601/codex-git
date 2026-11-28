// Production controller and JSON parser, deterministic in-memory registers only.
#include <cassert>
#include <cstdio>
#include <functional>
#include <string>
#include "continuous_transport_fixture.h"
#include "control_api.h"
using namespace roarm_control;

class TimedPort:public ContinuousPort {
 public:
  unsigned read_delay=0;bool fail_goals=false;
  size_t write(const uint8_t* p,size_t size)override{
    if(fail_goals&&p[4]==0x83&&p[5]==41)return size-1;
    const auto result=ContinuousPort::write(p,size);
    if(p[4]==2)clock+=read_delay;
    return result;
  }
};
struct Rig {
  TimedPort p;ControlBus bus;Controller c;Api api;StaticJsonDocument<6144> out;
  int origins[COUNT];unsigned req=0;
  Rig():bus(p),c(bus),api(c,123){
    const int positions[]={2044,2385,1699,2255,2496,3020};
    for(int i=0;i<COUNT;++i)p.setword(IDS[i],56,positions[i]);
    assert(c.hold());for(int i=0;i<COUNT;++i)origins[i]=c.origin[i];
  }
  void call(int command,std::function<void(JsonDocument&)> edit={}){
    StaticJsonDocument<768> in;in["T"]=command;in["req"]=++req;
    if(command>=521&&command!=527){in["session"]=123;in["token"]=c.token;}
    if(command==540){in["confirm"]="manual_range_reviewed";auto a=in.createNestedArray("expected");for(int id:IDS)a.add(p.word(id,56));}
    if(command==530){in["confirm"]="workspace_clear";in["axis"]=0;in["direction"]=1;in["speed"]=100;in["expected"]=p.word(11,56);}
    if(edit)edit(in);
    std::string line;serializeJson(in,line);api.handle(line.c_str(),line.size(),out);assert(!out.overflowed());
  }
  void enable(){call(540);assert(out["ok"]==true&&out["manual_range_enabled"]==true);}
  void start(int axis,int direction=1,int speed=100){call(530,[&](JsonDocument& in){
    in["axis"]=axis;in["direction"]=direction;in["speed"]=speed;in["expected"]=p.word(IDS[axis==0?0:axis==1?1:axis+1],56);
  });assert(out["ok"]==true);}
  void advance(unsigned ms=100){p.clock+=ms;if(c.continuous_active){call(531);assert(out["ok"]==true);}c.tick();}
  void preserved(){for(int i=0;i<COUNT;++i)assert(c.origin[i]==origins[i]&&p.regs[IDS[i]][40]==1);}
  void unchanged(unsigned writes){assert(bus.writes==writes);preserved();for(int i=0;i<COUNT;++i)assert(p.word(IDS[i],42)==c.target[i]);}
};

void grantContract(){
  Rig r;auto writes=r.bus.writes;r.call(510);
  assert(r.out["manual_range_control"]==true);
  assert(std::string(r.out["build"].as<const char*>())=="roarm-servo-console-0.3.9");
  assert(std::string(r.out["manual_range_profile"].as<const char*>())=="roarm-gripper-a-factory-v1");
  assert(r.out["manual_range_enabled"]==false);
  const int low[]={0,1024,1024,1024,700,2047},high[]={4095,3072,3072,3071,3396,3150};
  for(int i=0;i<COUNT;++i){assert(r.out["servos"][i]["manual_min_ticks"]==low[i]);assert(r.out["servos"][i]["manual_max_ticks"]==high[i]);}
  r.enable();assert(r.out["T"]==5401);r.unchanged(writes);
  r.enable();r.unchanged(writes);r.call(541);assert(r.out["ok"]==true&&r.out["manual_range_enabled"]==false&&r.out["T"]==5411);
  r.call(541);assert(r.out["ok"]==true);r.unchanged(writes);
  Controller reboot(r.bus);Api rebootApi(reboot,124);StaticJsonDocument<6144> out;
  rebootApi.handle("{\"T\":510,\"req\":1}",17,out);assert(out["manual_range_enabled"]==false);
  puts("PASS grant handshake, exact bounds, idempotent enable/disable, no writes and RAM-only reboot");
}

void strictProtocol(){
  for(int command:{540,541})for(const auto& field:{"token","session","req","T"}){
    for(const char* bad:{"true","1.0","null","-1","4294967296"}){
      Rig r;auto writes=r.bus.writes,token=r.c.token;r.call(command,[&](JsonDocument& in){in[field]=serialized(bad);});
      assert(r.out["ok"]==false&&r.c.token==token);r.unchanged(writes);
    }
    Rig r;auto writes=r.bus.writes;r.call(command,[&](JsonDocument& in){in.remove(field);});assert(r.out["ok"]==false);r.unchanged(writes);
  }
  for(const char* bad:{"[]","[2044,2385,1699,2255,2496]","[2044,2385,1699,2255,2496,3020,1]","[2044,2385,1699,2255,2496,3020.0]","[2044,2385,1699,2255,2496,true]","[2044,2385,1699,2255,2496,-1]","[2044,2385,1699,2255,2496,4096]","{}","null","\"bad\""}){
    Rig r;auto writes=r.bus.writes,token=r.c.token;r.call(540,[&](JsonDocument& in){in["expected"]=serialized(bad);});
    assert(r.out["ok"]==false&&r.c.token==token);r.unchanged(writes);
  }
  for(int command:{540,541})for(const char* field:{"unknown","axis","direction","confirm","expected"}){
    if(command==540&&(std::string(field)=="confirm"||std::string(field)=="expected"))continue;
    Rig r;auto writes=r.bus.writes;r.call(command,[&](JsonDocument& in){in[field]=true;});assert(r.out["ok"]==false);r.unchanged(writes);
  }
  for(const char* field:{"confirm","expected"}){
    Rig r;auto writes=r.bus.writes;r.call(540,[&](JsonDocument& in){in.remove(field);});assert(r.out["ok"]==false);r.unchanged(writes);
  }
  for(int command:{540,541}){
    Rig r;r.enable();auto writes=r.bus.writes;r.call(command,[](JsonDocument& in){in["token"]=1;});assert(r.out["ok"]==false);r.unchanged(writes);
    r.call(command,[](JsonDocument& in){in["session"]=124;});assert(r.out["ok"]==false);r.unchanged(writes);
  }
  puts("PASS malformed fields, strict integer arrays, unknown fields and stale identities");
}

void grantGuards(){
  for(int mode=0;mode<15;++mode){
    Rig r;auto writes=r.bus.writes;
    if(mode==0){r.c.state="fault";r.c.reason="arrival_timeout_no_retry";}
    if(mode==1)r.c.paused=true;
    if(mode==2)r.c.home_active=true;
    if(mode==3)r.c.state="moving";
    if(mode==4)r.p.missing=11;
    if(mode==5)r.p.flags=4;
    if(mode==6)r.p.regs[1][40]=0;
    if(mode==7)r.p.regs[15][66]=1;
    if(mode==8)r.p.setword(14,58,3);
    if(mode==9)r.p.setword(1,42,3021);
    if(mode==10)r.p.setword(1,56,3025);
    if(mode==11)r.p.read_delay=21;
    if(mode==12){r.p.setword(1,56,2046);r.p.setword(1,42,2046);r.c.target[5]=2046;}
    if(mode==13){r.p.setword(15,56,699);r.p.setword(15,42,699);r.c.target[4]=699;}
    r.call(540,[&](JsonDocument& in){if(mode==14)in["expected"][0]=2047;});
    assert(r.out["ok"]==false&&r.out["manual_range_enabled"]==false&&r.bus.writes==writes);
    for(int i=0;i<COUNT;++i)assert(r.c.origin[i]==r.origins[i]);
    if(mode==0)assert(std::string(r.c.reason)=="arrival_timeout_no_retry");
  }
  Rig r;r.enable();r.p.regs[11][66]=1;auto writes=r.bus.writes;r.call(540);assert(r.out["ok"]==false);r.unchanged(writes);
  for(int command:{540,541}){Rig moving;moving.enable();moving.start(1);auto w=moving.bus.writes;moving.call(command);assert(moving.out["ok"]==false&&moving.c.continuous_active);moving.unchanged(w);}
  puts("PASS grant fresh/healthy/stationary/expected/goals/state checks and moving interlocks");
}

void allEndpoints(){
  const int low[]={0,1024,1024,700,2047},high[]={4095,3060,3071,3396,3150};
  for(int axis=0;axis<5;++axis)for(int direction:{-1,1})for(int speed:{20,100}){
    Rig r;r.enable();int lead=axis==0?0:axis==1?1:axis+1;int start=r.origins[lead];r.start(axis,direction,speed);
    int sign=axis==0?-direction:direction;int endpoint=sign<0?low[axis]:high[axis];
    for(int n=0;n<2300&&r.c.continuous_active;++n)r.advance();
    assert(!r.c.continuous_active&&r.c.is("ready")&&std::string(r.c.continuous_reason)=="continuous_boundary");
    assert(r.p.word(IDS[lead],56)==endpoint&&abs(endpoint-start)>64);r.preserved();
    if(axis==1)assert(r.p.word(12,56)+r.p.word(13,56)==4084);
    auto writes=r.bus.writes;r.start(axis,direction,speed);assert(!r.c.continuous_active);r.unchanged(writes);
    r.start(axis,-direction,speed);for(int n=0;n<40;++n)r.advance();r.call(532);assert(r.out["ok"]==true);r.preserved();
  }
  puts("PASS 20 axis/direction/speed full-endpoint runs, all five exceed 64 ticks, shoulder sum 4084 clips at 3060");
}

void intersectedBounds(){
  for(int axis=0;axis<5;++axis){
    Rig r;int lead=axis==0?0:axis==1?1:axis+1;int id=IDS[lead],start=r.origins[lead];
    r.p.setword(id,9,start-80);r.p.setword(id,11,start+80);r.enable();
    assert(r.out["servos"][lead]["manual_min_ticks"]==start-80&&r.out["servos"][lead]["manual_max_ticks"]==start+80);
    r.start(axis,axis==0?-1:1);for(int n=0;n<20&&r.c.continuous_active;++n)r.advance();
    assert(r.p.word(id,56)==start+80);r.preserved();
  }
  for(int index:{4,5}){
    Rig r;r.p.setword(IDS[index],11,index==4?699:2046);auto writes=r.bus.writes;r.call(520);
    assert(r.out["servos"][index]["manual_min_ticks"].isNull()&&r.out["servos"][index]["manual_max_ticks"].isNull());
    assert(std::string(r.out["servos"][index]["manual_bounds_error"].as<const char*>())=="manual_range_limits_do_not_intersect");
    r.call(540);assert(r.out["ok"]==false&&std::string(r.out["error"].as<const char*>())=="manual_range_limits_do_not_intersect"&&r.bus.writes==writes);
  }
  puts("PASS all EEPROM intersections and explicit invalid-bound reporting");
}

void legacyIsolationAndFaults(){
  Rig r;r.enable();auto writes=r.bus.writes;int expected[COUNT];for(int i=0;i<COUNT;++i)expected[i]=r.origins[i];int limits[5]={1000,1000,1000,1000,1000};
  assert(!r.c.hold()&&!r.c.move(0,1,20,2044)&&!r.c.beginHome(expected)&&!r.c.torqueLimits(limits));r.unchanged(writes);
  r.start(0);for(int n=0;n<10;++n)r.advance();r.call(532);assert(r.out["ok"]==true);
  r.call(541);assert(r.out["ok"]==true);writes=r.bus.writes;
  r.p.clock+=600;r.c.tick();assert(r.c.is("ready"));
  r.call(530);assert(r.out["ok"]==false&&r.c.is("ready"));
  assert(!r.c.move(2,1,20,r.p.word(14,56))&&!r.c.beginHome(expected)&&!r.c.hold());r.unchanged(writes);
  r.enable();r.start(0,-1);r.advance();r.call(532);r.preserved();
  for(int mode=0;mode<5;++mode){
    Rig f;f.enable();f.start(1);f.advance();
    if(mode==0)f.p.stall=true;
    if(mode==1)f.p.missing=11;
    if(mode==2)f.p.flags=4;
    if(mode==3){f.p.fail_goals=true;f.p.stall=true;}
    if(mode==4){f.p.ignore_goals=true;f.p.stall=true;}
    for(int n=0;n<20&&f.c.continuous_active;++n)f.advance();
    assert(f.c.is("fault")&&!f.c.continuous_active);std::string reason=f.c.reason;auto w=f.bus.writes;
    f.call(541);assert(f.out["ok"]==true&&f.out["manual_range_enabled"]==false&&f.c.is("fault")&&reason==f.c.reason);
    f.call(540);assert(f.out["ok"]==false&&reason==f.c.reason);f.call(531);f.call(532);f.call(523);
    f.p.clock+=1000;f.c.tick();assert(f.bus.writes==w&&reason==f.c.reason);f.preserved();
  }
  puts("PASS legacy hold/step/home/force isolation, idle outside origin, explicit reenable, latched failures and no retry");
}

void wideStopAndLease(){
  for(int axis=0;axis<5;++axis)for(bool watchdog:{false,true}){
    Rig r;r.enable();r.start(axis,axis==4?-1:1);for(int n=0;n<10;++n)r.advance();
    auto writes=r.bus.writes;r.p.stall=true;int before[COUNT];for(int i=0;i<COUNT;++i)before[i]=r.p.word(IDS[i],56);
    if(watchdog){r.p.clock+=500;r.call(531);assert(r.out["ok"]==false);}else{r.call(532);assert(r.out["ok"]==true);}
    assert(!r.c.continuous_active&&r.c.is("ready")&&r.bus.writes==writes+1);
    for(int i=0;i<COUNT;++i)assert(r.p.word(IDS[i],42)==before[i]);r.preserved();
    writes=r.bus.writes;r.call(531);assert(r.out["ok"]==false);r.call(541);assert(r.out["ok"]==true);r.unchanged(writes);
  }
  Rig r;r.enable();r.start(1);r.advance();r.p.read_delay=21;auto writes=r.bus.writes;r.call(532);
  assert(r.out["ok"]==false&&r.c.is("fault")&&r.bus.writes==writes);r.preserved();
  puts("PASS all-axis measured stop/watchdog after wide travel, expired lease cannot revive and stale stop feedback refuses writes");
}

void changedLimitCannotReceiveOldTrajectory(){
  Rig r;r.enable();r.start(4,-1);r.advance();
  int measured=r.p.word(1,56);r.p.setword(1,9,measured-2);r.p.stall=true;
  auto writes=r.bus.writes;r.advance();
  assert(r.c.is("fault")&&!r.c.continuous_active);
  assert(r.p.word(1,42)==measured&&r.bus.writes==writes+1);
  assert(std::string(r.c.reason)=="continuous_target_outside_bounds");r.preserved();
  puts("PASS changed EEPROM range cannot receive a previously planned out-of-range goal");
}

void followerAndExpiredIdentity(){
  Rig r;r.p.setword(13,9,1600);r.enable();r.start(1);
  for(int n=0;n<20&&r.c.continuous_active;++n)r.advance();
  assert(r.p.word(13,56)==1600&&r.p.word(12,56)==2484);r.preserved();
  Rig expired;expired.enable();auto stale=expired.c.token;expired.start(2);expired.advance();
  expired.p.clock+=500;auto writes=expired.bus.writes;
  expired.call(541,[&](JsonDocument& in){in["token"]=stale;});
  assert(expired.out["ok"]==false&&!expired.c.continuous_active&&expired.bus.writes==writes+1);
  expired.call(510);assert(expired.out["manual_range_enabled"]==true);
  assert(std::string(expired.c.continuous_reason)=="continuous_watchdog");expired.preserved();
  puts("PASS follower EEPROM clipping and stale disable cannot change grant after watchdog expiry");
}
int main(){grantContract();strictProtocol();grantGuards();allEndpoints();intersectedBounds();legacyIsolationAndFaults();wideStopAndLease();changedLimitCannotReceiveOldTrajectory();followerAndExpiredIdentity();}
