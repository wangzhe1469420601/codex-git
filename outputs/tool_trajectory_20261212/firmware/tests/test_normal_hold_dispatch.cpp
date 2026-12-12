#define main original_terminal_test_main
#include "test_terminal_feedback.cpp"
#undef main
#include "normal_hold_dispatch.hpp"

struct DispatchRig:Rig{
  Protocol protocol;std::string session;uint32_t seq=1;int reads=0;
  DispatchRig():protocol(c){
    c.end(now);feed(6,false);
    JsonDocument request,reply;request["seq"]=seq;request["op"]="hello";
    protocol.process(request,reply,now);session=reply["status"]["session_id"].as<std::string>();
    REQUIRE(!session.empty());REQUIRE(c.begin({true,true,true,true},now).ok);feed(5);
  }
  void plateau(){
    signs(2,2040);REQUIRE(c.moveAxisFeedback(2,2040,40,2,now).ok);
    f.samples[3].position=2065;
    for(int n=0;n<30;++n){
      feed();const auto& t=c.terminalFeedback();
      if(t.quiet_tracking && elapsed(now,t.quiet_since)>=300)break;
    }
    REQUIRE(c.terminalFeedback().trim_count==0);
    REQUIRE(c.terminalFeedback().quiet_tracking);now+=60;
  }
  void dispatch(const char* op,bool valid_session=true,bool stale=false,bool bad_sample=false){
    JsonDocument request,reply;request["seq"]=stale?seq:++seq;request["op"]=op;
    request["session_id"]=valid_session?session:"invalid-offline-session";
    std::cout<<"DISPATCH "<<op<<" state="<<stateName(c.state)<<" lease="<<c.lease
             <<" motion="<<c.activeMotion()<<" fault="<<c.faultActive()<<" allowed="
             <<protocol.normalHoldObservationAllowed(request,now)<<'\n';
    processWithNormalHoldObservation(request,reply,c,protocol,[&](){
      ++reads;++f.number;f.at=now;for(auto& servo:f.samples)servo.at=now;
      if(bad_sample)f.samples[3].valid=false;
      return f;
    },[&](){return now;});
    if(valid_session && !stale)REQUIRE(reply["ok"].as<bool>() || bad_sample);
  }
};

void accepted_stop_does_not_trim(){
  for(const char* op:{"release","end"}){
    DispatchRig r;r.plateau();auto targets=r.c.target_writes,holds=r.c.hold_writes;
    r.dispatch(op);REQUIRE(r.reads==1);REQUIRE(r.c.target_writes==targets);
    REQUIRE(r.c.hold_writes==holds+1);REQUIRE(!r.c.terminalFeedback().active);
  }
}
void unauthorized_or_replayed_release_does_not_sample(){
  DispatchRig r;r.plateau();auto writes=r.bus.writes.size();
  r.dispatch("release",false);REQUIRE(r.reads==0);REQUIRE(r.bus.writes.size()==writes);
  JsonDocument request,reply;request["seq"]=++r.seq;request["op"]="heartbeat";request["session_id"]=r.session;
  r.protocol.process(request,reply,r.now);r.dispatch("release",true,true);
  REQUIRE(r.reads==0);REQUIRE(r.bus.writes.size()==writes);
}
void emergency_stop_has_no_sample_or_trim(){
  DispatchRig r;r.plateau();auto targets=r.c.target_writes;
  r.dispatch("stop");REQUIRE(r.reads==0);REQUIRE(r.c.target_writes==targets);
}
void failed_observation_has_one_hold_no_retry(){
  DispatchRig r;r.plateau();auto targets=r.c.target_writes,holds=r.c.hold_writes;
  r.dispatch("release",true,false,true);REQUIRE(r.reads==1);
  REQUIRE(r.c.target_writes==targets);REQUIRE(r.c.hold_writes==holds+1);
}
int main(){
  struct Test{const char* name;void(*run)();};
  const Test tests[]={{"accepted_stop_does_not_trim",accepted_stop_does_not_trim},
    {"unauthorized_or_replayed_release_does_not_sample",unauthorized_or_replayed_release_does_not_sample},
    {"emergency_stop_has_no_sample_or_trim",emergency_stop_has_no_sample_or_trim},
    {"failed_observation_has_one_hold_no_retry",failed_observation_has_one_hold_no_retry}};
  int failures=0;for(const auto& test:tests){try{test.run();std::cout<<"PASS "<<test.name<<'\n';}
    catch(const std::exception& error){++failures;std::cout<<"FAIL "<<test.name<<' '<<error.what()<<'\n';}}
  return failures?1:0;
}
