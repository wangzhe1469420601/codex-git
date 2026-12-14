// Offline protocol harness. No UART, camera, network, or real hardware access.
#include "protocol.hpp"
#include "fast908.hpp"
#include <iostream>
#include <string>
struct SimHardware:arm::Hardware{
  arm::Cycle cycle=arm::Cycle::Consumed;
  arm::Frame* feedback=nullptr;
  uint32_t writes=0;
  bool targets(const std::array<int,arm::N>& goals,uint8_t mask,int,int)override{
    ++writes;
    if(feedback)for(size_t i=0;i<arm::N;++i)if(mask&(1<<i))feedback->samples[i].goal_position=goals[i];
    return true;
  }
  bool torqueOn()override{return true;}
  bool syncHome(const std::array<int,arm::N>& goal)override{return targets(goal,0x3f,40,2);}
  arm::Cycle loadCycle()override{return cycle;}
  bool saveCycle(arm::Cycle value)override{cycle=value;return true;}
};
int main(){
  SimHardware hardware;arm::Profile profile;profile.verified=true;profile.limits[4]={700,3396};profile.limits[5]={2047,3150};
  arm::Controller controller(hardware,profile);arm::Protocol protocol(controller);
  arm::Frame frame;uint32_t now=1000;
  hardware.feedback=&frame;
  for(size_t i=0;i<arm::N;++i){auto& sample=frame.samples[i];sample.valid=true;sample.position=arm::HOME[i];sample.goal_position=arm::HOME[i];sample.torque=true;sample.mode=0;sample.eeprom_min=0;sample.eeprom_max=4095;sample.voltage_mv=12000;sample.temperature=28;sample.transport_error=arm::TransportError::None;sample.packet_size=77;sample.packet[26]=32;sample.packet[27]=32;sample.packet[31]=1;sample.packet[32]=1;sample.packet[53]=232;sample.packet[54]=3;}
  bool track_goals=false;
  auto tick=[&](uint32_t duration){now+=duration;++frame.number;frame.at=now;for(auto& sample:frame.samples){sample.at=now;if(track_goals){sample.position=sample.goal_position;sample.speed=0;sample.moving=false;}}controller.power(true,12000,now);controller.feedback(frame,now);controller.tick(now);};
  controller.coldPowerWitness(true,true,now);
  track_goals=true;
  controller.power(true,12000,now);for(int i=0;i<60;++i)tick(50);
  std::string line;
  while(std::getline(std::cin,line)){
    JsonDocument request,reply;
    if(line.size()>1024)protocol.reject(reply,"command_too_large",now);
    else if(deserializeJson(request,line))protocol.reject(reply,"invalid_json",now);
    else if(request["_sim"].is<JsonObject>()){
      auto sim=request["_sim"].as<JsonObject>();
      if(sim["track_goals"].is<bool>())track_goals=sim["track_goals"].as<bool>();
      for(size_t i=0;i<arm::N;++i){
        if(sim["positions"][i].is<int>())frame.samples[i].position=sim["positions"][i];
        if(sim["speeds"][i].is<int>())frame.samples[i].speed=sim["speeds"][i];
        if(sim["moving"][i].is<bool>())frame.samples[i].moving=sim["moving"][i];
        if(sim["errors"][i].is<int>())frame.samples[i].error=sim["errors"][i];
        if(sim["goals"][i].is<int>())frame.samples[i].goal_position=sim["goals"][i];
      }
      int count=sim["samples"]|1;count=std::max(1,std::min(200,count));for(int i=0;i<count;++i)tick(sim["step_ms"]|50u);
      if(request["fast"]|false)protocol.snapshot(reply,request["seq"]|0u,{true,nullptr});
      else {reply["seq"]=request["seq"]|0u;reply["ok"]=true;reply["error"]=nullptr;arm::statusJson(reply["status"].to<JsonObject>(),controller,now);}
      if(sim["reply_padding"].is<int>()){int size=std::max(0,std::min(8192,sim["reply_padding"].as<int>()));reply["_sim_padding"]=std::string(static_cast<size_t>(size),'x');}
    }else protocol.process(request,reply,now);
    if (!request["_sim"].is<JsonObject>()) fast908(request,reply);
    if(request["fast"]|false)reply["writes"]=hardware.writes;
    arm::boundTerminalReply(reply);
    serializeJson(reply,std::cout);std::cout<<'\n'<<std::flush;
  }
}
