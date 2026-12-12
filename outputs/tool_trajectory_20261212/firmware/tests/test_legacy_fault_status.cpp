#include "protocol.hpp"
#include <iostream>
#include <stdexcept>
#include <string>
using namespace arm;
#define CHECK(value) do{if(!(value))throw std::runtime_error(std::to_string(__LINE__)+": " #value);}while(0)
struct Bus:Hardware{
  Frame* frame=nullptr;Cycle marker=Cycle::Consumed;
  Cycle loadCycle()override{return marker;}
  bool saveCycle(Cycle value)override{marker=value;return true;}
  bool torqueOn()override{return true;}
  bool targets(const std::array<int,N>& target,uint8_t mask,int,int)override{
    for(size_t i=0;i<N;++i)if(mask&(1<<i))frame->samples[i].goal_position=target[i];
    return true;
  }
};
Profile mechanical(){Profile p;p.verified=true;p.limits[4]={700,3396};p.limits[5]={2047,3150};return p;}
struct Rig{
  Bus bus;Controller controller;Protocol protocol;Frame frame;uint32_t now=1000000000,sequence=0;
  std::string session;const Confirm yes{true,true,true,true};
  Rig():controller(bus,mechanical()),protocol(controller){
    bus.frame=&frame;
    for(size_t i=0;i<N;++i){auto& sample=frame.samples[i];sample.valid=true;sample.torque=true;
      sample.position=HOME[i];sample.goal_position=HOME[i];sample.mode=0;sample.eeprom_min=0;sample.eeprom_max=4095;
      sample.voltage_mv=12000;sample.model=777;sample.firmware_bytes={{3,9,0}};
      sample.current=1023;sample.load=-1023;sample.temperature=29;sample.raw.fill(255);sample.raw[9]=0;
      sample.packet_size=77;sample.packet[26]=32;sample.packet[27]=32;sample.packet[31]=1;sample.packet[32]=1;
      sample.packet[53]=232;sample.packet[54]=3;sample.transport_error=TransportError::None;}
    feed(20);
  }
  void feed(int count=1){for(int n=0;n<count;++n){now+=50;++frame.number;frame.at=now;
    for(auto& sample:frame.samples)sample.at=now;
    controller.power(true,12000,now);if(controller.lease)controller.heartbeat(now);controller.feedback(frame,now);controller.tick(now);}}
  void legacyFaultThenReady(){
    CHECK(controller.begin(yes,now).ok);feed(5);CHECK(controller.press(0,1,40,2,now).ok);
    frame.samples[3].position=4000;feed();CHECK(controller.fault.reason=="absolute_limit");
    CHECK(controller.fault.terminal_feedback.axis==-1);
    for(size_t i=0;i<N;++i)frame.samples[i].position=HOME[i];
    controller.power(true,0,now);now+=600;controller.power(true,0,now);
    feed(40);CHECK(controller.state==State::Ready);CHECK(!controller.faultActive());
    CHECK(controller.fault.reason=="absolute_limit");CHECK(controller.terminalFeedback().axis==-1);
  }
  void connectAndBegin(){
    JsonDocument request,reply;request["seq"]=++sequence;request["op"]="hello";protocol.process(request,reply,now);
    CHECK(reply["ok"].as<bool>());session=reply["status"]["session_id"].as<std::string>();
    request.clear();request["seq"]=++sequence;request["op"]="begin";request["session_id"]=session;
    request["confirm"]=true;request["workspace_clear"]=true;request["physical_stop_ready"]=true;request["full_range"]=true;
    protocol.process(request,reply,now);CHECK(reply["ok"].as<bool>());feed(5);
  }
  void feedbackReply(JsonDocument& reply){
    JsonDocument request;request["seq"]=++sequence;request["op"]="move_axis_feedback";request["session_id"]=session;
    request["axis"]="elbow";request["target"]=2040;request["speed"]=40;request["acceleration"]=2;
    protocol.process(request,reply,now);CHECK(reply["ok"].as<bool>());CHECK(controller.terminalFeedback().axis==2);
  }
  void eventReply(JsonDocument& reply,uint32_t event){
    JsonDocument request;request["seq"]=++sequence;request["op"]="fault_event";request["event_id"]=event;
    protocol.process(request,reply,now);CHECK(reply["ok"].as<bool>());
  }
};
std::string encoded(JsonVariantConst value){std::string text;serializeJson(value,text);return text;}
void checkEvidence(JsonObjectConst compact,const Fault& fault){
  JsonDocument full;faultJson(full.to<JsonObject>(),fault);
  for(JsonPairConst pair:full.as<JsonObjectConst>())if(std::string(pair.key().c_str())!="samples")
    CHECK(encoded(pair.value())==encoded(compact[pair.key().c_str()]));
  for(size_t i=0;i<N;++i){const auto before=full["samples"][i].as<JsonObjectConst>();const auto after=compact["samples"][i].as<JsonObjectConst>();
    for(const char* key:{"id","valid","error","at_ms","raw"})CHECK(encoded(before[key])==encoded(after[key]));}
}
int main(int argc,char** argv){
  const std::string test=argc>1?argv[1]:"legacy_then_feedback";
  size_t bytes=0;
  try{
    Rig rig;
    if(test=="new_fault_compact"){
      rig.connectAndBegin();JsonDocument reply;rig.feedbackReply(reply);
      rig.frame.samples[3].error=1;rig.feed();reply.clear();statusJson(reply.to<JsonObject>(),rig.controller,rig.now);
      CHECK(reply["fault"]["samples_format"].as<std::string>()=="captured_raw");checkEvidence(reply["fault"],rig.controller.fault);
      rig.frame.samples[3].error=0;
      for(size_t i=0;i<N;++i)rig.frame.samples[i].position=HOME[i];
      rig.controller.power(true,0,rig.now);rig.now+=600;rig.controller.power(true,0,rig.now);rig.feed(40);
      CHECK(rig.controller.state==State::Ready);CHECK(rig.controller.terminalFeedback().axis==-1);
      CHECK(rig.controller.fault.terminal_feedback.axis==2);
      reply.clear();statusJson(reply.to<JsonObject>(),rig.controller,rig.now);
      CHECK(reply["fault"]["samples_format"].as<std::string>()=="captured_raw");checkEvidence(reply["fault"],rig.controller.fault);
      bytes=measureJson(reply)+1;CHECK(bytes<=5700);
    }else{
      rig.legacyFaultThenReady();
      if(test=="legacy_mode_full"){
        JsonDocument reply;statusJson(reply.to<JsonObject>(),rig.controller,rig.now);
        // dev13's only startup mode is the new HOME feedback policy; the
        // historical legacy fault stays immutable but status uses compact raw.
        CHECK(rig.controller.homeFeedback().startup);
        CHECK(reply["fault"]["samples_format"].as<std::string>()=="captured_raw");
        CHECK(reply["fault"]["samples"][0]["raw"].is<JsonArray>());
        checkEvidence(reply["fault"],rig.controller.fault);bytes=measureJson(reply)+1;
      }else{
        rig.connectAndBegin();JsonDocument reply;rig.feedbackReply(reply);
        const auto captured=rig.controller.fault;
        if(test=="fault_event_full"){
          rig.eventReply(reply,1);CHECK(reply["evidence"]["terminal_feedback"]["axis"].as<int>()==-1);
          CHECK(!reply["evidence"]["samples_format"].is<const char*>());
          CHECK(reply["evidence"]["samples"][0]["position"].is<int>());
          CHECK(reply["evidence"]["samples"][0]["goal_position"].is<int>());
          checkEvidence(reply["evidence"],captured);bytes=measureJson(reply)+1;
        }else{
          bytes=measureJson(reply)+1;std::cout<<"RAW_TERMINAL_REPLY_BYTES "<<bytes<<"\n";
          if(test=="legacy_then_feedback")CHECK(bytes<=5700);
          CHECK(reply["status"]["fault"]["samples_format"].as<std::string>()=="captured_raw");
          CHECK(reply["status"]["fault"]["terminal_feedback"]["axis"].as<int>()==-1);
          CHECK(reply["status"]["terminal_feedback"]["axis"].as<int>()==2);
          checkEvidence(reply["status"]["fault"],captured);
          CHECK(rig.controller.fault.at==captured.at);CHECK(rig.controller.fault.positions==captured.positions);
          CHECK(rig.controller.fault.terminal_feedback.axis==-1);
          if(test=="legacy_then_feedback"){
            boundTerminalReply(reply);CHECK(reply["ok"].as<bool>());CHECK(reply["status"].is<JsonObject>());
            CHECK(reply["status"]["session_id"].as<std::string>()==rig.session);
          }
        }
      }
    }
    std::cout<<"PASS "<<test<<" BYTES_INCLUDING_NEWLINE "<<bytes<<"\n";return 0;
  }catch(const std::exception& error){std::cerr<<"FAIL "<<test<<" "<<error.what()<<" BYTES "<<bytes<<"\n";return 1;}
}
