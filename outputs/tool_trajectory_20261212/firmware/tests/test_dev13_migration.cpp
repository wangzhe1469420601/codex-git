#include "protocol.hpp"
#include <iostream>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>
using namespace arm;
#define CHECK(value) do{if(!(value))throw std::runtime_error(std::to_string(__LINE__)+": " #value);}while(0)
template<class T,class=void>struct has_old_home:std::false_type{};
template<class T>struct has_old_home<T,std::void_t<decltype(std::declval<T&>().home(std::declval<const Confirm&>(),uint32_t{}))>>:std::true_type{};
struct Bus:Hardware{
  Frame* frame=nullptr;Cycle marker=Cycle::Consumed;unsigned writes=0;
  bool targets(const std::array<int,N>& values,uint8_t mask,int,int)override{++writes;for(size_t i=0;i<N;++i)if(mask&(1<<i))frame->samples[i].goal_position=values[i];return true;}
  bool torqueOn()override{return true;}Cycle loadCycle()override{return marker;}bool saveCycle(Cycle value)override{marker=value;return true;}
};
Profile mechanical(){Profile p;p.verified=true;p.limits[4]={700,3396};p.limits[5]={2047,3150};return p;}
struct Rig{
  Bus bus;Controller controller;Protocol protocol;Frame frame;uint32_t now=1000,seq=0;std::string session;
  Rig():controller(bus,mechanical()),protocol(controller,0x123456789abcdef0ULL){bus.frame=&frame;
    for(size_t i=0;i<N;++i){auto& s=frame.samples[i];s.valid=true;s.torque=true;s.position=HOME[i];s.goal_position=HOME[i];s.mode=0;
      s.eeprom_min=0;s.eeprom_max=4095;s.voltage_mv=12000;s.transport_error=TransportError::None;s.packet_size=77;
      s.packet[26]=32;s.packet[27]=32;s.packet[31]=1;s.packet[32]=1;s.packet[53]=232;s.packet[54]=3;}
    feed(20);
  }
  void feed(int count=1){for(int n=0;n<count;++n){now+=50;frame.at=now;++frame.number;frame.duration=40;for(auto& s:frame.samples)s.at=now;
    controller.power(true,12000,now);if(controller.lease)controller.heartbeat(now);controller.feedback(frame,now);controller.tick(now);}}
  void connect(){JsonDocument req,out;req["seq"]=++seq;req["op"]="hello";protocol.process(req,out,now);CHECK(out["ok"].as<bool>());session=out["status"]["session_id"].as<std::string>();}
  void command(const char* op,JsonDocument& out){JsonDocument req;req["seq"]=++seq;req["op"]=op;req["session_id"]=session;
    req["confirm"]=true;req["workspace_clear"]=true;req["physical_stop_ready"]=true;req["full_range"]=true;
    protocol.process(req,out,now);boundTerminalReply(out);}
  void stalled(){CHECK(controller.begin({true,true,true,true},now).ok);feed(5);CHECK(controller.press(0,1,40,2,now).ok);
    for(int n=0;n<40 && !controller.faultActive();++n)feed();CHECK(controller.fault.reason=="stalled");
    frame.samples[0].position=HOME[0]+3;feed(6);CHECK(controller.recoverable(now));CHECK(controller.stopEvidence().verified);
    frame.samples[0].position=HOME[0]+4;feed(5);CHECK(controller.recoverable(now));}
};
void consistency(const StopEvidence& evidence){for(size_t i=0;i<N;++i)if(evidence.mask&(1<<i))CHECK(evidence.residual_ticks[i]==evidence.positions[i]-evidence.reference_goal[i]);}
int main(int argc,char** argv){const std::string name=argc>1?argv[1]:"recover";try{
  Rig rig;
  if(name=="old_home_rejected"){rig.connect();JsonDocument reply;const auto writes=rig.bus.writes;rig.command("home",reply);
    CHECK(!reply["ok"].as<bool>());CHECK(reply["error"].as<std::string>()=="unknown_operation");CHECK(rig.bus.writes==writes);
  }else if(name=="old_controller_home_removed"){CHECK(!has_old_home<Controller>::value);
  }else if(name=="startup_new_once"){
    rig.controller.power(true,0,rig.now);rig.now+=600;rig.controller.power(true,0,rig.now);rig.feed(40);
    CHECK(rig.controller.homeFeedback().startup);CHECK(rig.controller.homeFeedback().original_deadline_ms>0);
    CHECK(rig.controller.target==HOME);CHECK(rig.controller.command_target==HOME);CHECK(rig.controller.startup_attempts==1);
    CHECK(std::string(rig.controller.board_compensation.source_mode)=="home_feedback");
    const auto count=rig.bus.writes;rig.feed(50);CHECK(rig.bus.writes==count);CHECK(HOME[1]+HOME[2]==4089);
  }else if(name=="recover"){
    rig.stalled();const auto fault=rig.controller.fault;rig.connect();JsonDocument reply;rig.command("recover",reply);
    JsonDocument row;row["case"]=name;row["packet"]=reply;serializeJson(row,std::cout);std::cout<<'\n';
    CHECK(reply["ok"].as<bool>());consistency(rig.controller.stopEvidence());CHECK(!rig.controller.stopEvidence().verified);
    rig.feed(5);CHECK(rig.controller.state==State::Manual);CHECK(rig.controller.lease);CHECK(rig.controller.fault.at==fault.at);
    CHECK(rig.controller.fault.positions==fault.positions);CHECK(rig.controller.fault.reason==fault.reason);
  }else if(name=="observe"){
    CHECK(rig.controller.begin({true,true,true,true},rig.now).ok);rig.feed(5);CHECK(rig.controller.stopEvidence().verified);
    const auto count=rig.bus.writes;auto observation=rig.frame;observation.number++;rig.now+=50;observation.at=rig.now;
    for(auto& s:observation.samples)s.at=rig.now;
    observation.samples[0].position+=9;
    CHECK(rig.controller.observeForStop(observation,rig.now).ok);CHECK(rig.bus.writes==count);
    consistency(rig.controller.stopEvidence());CHECK(!rig.controller.stopEvidence().verified);CHECK(rig.controller.stopEvidence().stable_frames==0);
    CHECK(rig.controller.stopEvidence().verified_at==0);CHECK(rig.controller.stopEvidence().residual_ticks[0]==9);
  }else throw std::runtime_error("Unknown test case");
  std::cout<<"PASS "<<name<<'\n';return 0;
}catch(const std::exception& error){std::cerr<<"FAIL "<<name<<" "<<error.what()<<'\n';return 1;}}
