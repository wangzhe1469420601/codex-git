#include "test_home_feedback_fixture.hpp"
#include "protocol.hpp"
#include <functional>
#include <limits>

struct TrajectoryRig:PrecisionRig {
  TrajectoryRig(bool canonical=true){
    if(canonical)frame.samples[2].position=frame.samples[2].goal_position=4096-frame.samples[1].position;
    feed(5);begin();
    for(size_t i=0;i<N;++i)bus.drive[i]=frame.samples[i].goal_position;
  }
  std::array<int,N> positions()const{std::array<int,N> result{};for(size_t i=0;i<N;++i)result[i]=frame.samples[i].position;return result;}
  Result start(uint32_t duration=5000,uint32_t delay=1000){return controller.trajectoryBegin(1,positions(),40,2,delay,duration,now);}
  TrajectoryPoint point(uint32_t seq,uint32_t time,int offset=0){
    auto goals=controller.timedTrajectory().initial_targets;
    goals[0]+=offset;goals[1]+=offset;goals[2]=4096-goals[1];goals[3]-=offset;goals[4]+=offset;
    return {seq,time,goals};
  }
  Result append(const std::vector<TrajectoryPoint>& points,bool final=false){return controller.trajectoryAppend(1,points.data(),points.size(),final,now);}
  void step(uint32_t dt=20,bool track=true,bool beat=true){
    now+=dt;frame.at=now;++frame.number;frame.duration=40;
    for(size_t i=0;i<N;++i){auto& sample=frame.samples[i];sample.at=now;if(track){sample.position=bus.drive[i];sample.speed=0;sample.moving=false;}}
    controller.power(true,12000,now);
    if(beat && controller.lease)controller.heartbeat(now);
    controller.feedback(frame,now);controller.tick(now);
  }
  void until(uint32_t relative,bool track=true){
    const uint32_t end=controller.timedTrajectory().started_ms+relative;
    while(static_cast<int32_t>(end-now)>0)step(std::min<uint32_t>(20,end-now),track);
  }
};

void interpolation(){TrajectoryRig r;REQUIRE(r.start().ok);auto p=r.point(1,1000,40);REQUIRE(r.append({p},true).ok);
  const auto base=r.controller.timedTrajectory().initial_targets;const auto writes=r.bus.writes.size();
  r.step(100);REQUIRE(r.bus.writes.size()==writes);r.until(500);
  REQUIRE(r.bus.drive[0]==base[0]+20);REQUIRE(r.bus.drive[3]==base[3]-20);
  REQUIRE(r.bus.drive[1]+r.bus.drive[2]==4096);REQUIRE(r.bus.drive[5]==base[5]);REQUIRE(!r.controller.reached);
  REQUIRE(r.controller.timedTrajectory().state==std::string("running"));
}
void measured_start_no_jump(){TrajectoryRig r(false);auto actual=r.positions();REQUIRE(actual[1]+actual[2]!=4096);
  REQUIRE(r.start().ok);REQUIRE(r.controller.timedTrajectory().initial_targets==actual);
  auto p=r.point(1,1000,0);REQUIRE(r.append({p},true).ok);r.until(0);REQUIRE(r.bus.drive==actual);
  r.until(500);REQUIRE(r.bus.drive[2]>actual[2]);REQUIRE(r.bus.drive[2]<p.targets[2]);
}
void rolling(){TrajectoryRig r;REQUIRE(r.start(10000).ok);
  for(uint32_t seq=1;seq<=32;seq+=8){std::vector<TrajectoryPoint> batch;for(uint32_t j=0;j<8;++j)batch.push_back(r.point(seq+j,(seq+j)*100,0));REQUIRE(r.append(batch).ok);}
  REQUIRE(r.controller.timedTrajectory().count==32);auto extra=r.point(33,3300,0);REQUIRE(!r.append({extra}).ok);
  r.until(1600);REQUIRE(r.controller.timedTrajectory().count==16);
  for(uint32_t seq=33;seq<=48;seq+=8){std::vector<TrajectoryPoint> batch;for(uint32_t j=0;j<8;++j)batch.push_back(r.point(seq+j,(seq+j)*100,0));REQUIRE(r.append(batch).ok);}
  REQUIRE(r.controller.timedTrajectory().count==32);REQUIRE(r.append({},true).ok);r.until(4800);REQUIRE(r.controller.timedTrajectory().state==std::string("settling"));
}
void endpoint_measured(){TrajectoryRig r;REQUIRE(r.start().ok);auto p=r.point(1,1000,40);REQUIRE(r.append({p},true).ok);r.until(1000);
  REQUIRE(!r.controller.reached);REQUIRE(r.controller.timedTrajectory().active);r.step();r.step();REQUIRE(r.controller.timedTrajectory().active);
  r.step();r.step();REQUIRE(!r.controller.timedTrajectory().active);REQUIRE(r.controller.reached);
  REQUIRE(r.controller.timedTrajectory().state==std::string("completed"));REQUIRE(r.controller.verifiedHoldMask()==0x3f);
}
void endpoint_not_clock_acceptance(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,40)},true).ok);r.until(1000,false);
  REQUIRE(!r.controller.reached);for(int i=0;i<130;++i)r.step(20,false);
  REQUIRE(r.controller.faultActive());REQUIRE(r.controller.fault.reason=="trajectory_settle_timeout");
}
void repeated_sample_time_not_acceptance(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,20)},true).ok);r.until(1000);r.step();
  const auto sample=r.frame;for(int j=0;j<10;++j){auto repeated=sample;repeated.number=r.frame.number+1+j;r.controller.feedback(repeated,r.now);}
  REQUIRE(r.controller.timedTrajectory().active);REQUIRE(!r.controller.reached);
}
void underflow(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,20)}).ok);r.until(1000);
  REQUIRE(r.controller.faultActive());REQUIRE(r.controller.fault.reason=="trajectory_underflow");REQUIRE(!r.controller.timedTrajectory().active);
  auto writes=r.bus.writes.size();REQUIRE(!r.append({r.point(2,2000,40)}).ok);r.step();REQUIRE(r.bus.writes.size()==writes);
}
void empty_start(){TrajectoryRig r;REQUIRE(r.start().ok);r.until(0);REQUIRE(r.controller.fault.reason=="trajectory_underflow");}
void overrun(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)},true).ok);r.until(20);r.step(201);
  REQUIRE(r.controller.fault.reason=="trajectory_overrun");}
void jitter_no_burst(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)},true).ok);r.until(100);auto count=r.controller.target_writes;r.step(140);
  REQUIRE(!r.controller.faultActive());REQUIRE(r.controller.target_writes==count+1);REQUIRE(r.bus.drive[0]==r.controller.initial[0]+5);
}
void cancel_and_release(){for(bool cancel:{false,true}){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)}).ok);r.until(200);
  REQUIRE((cancel?r.controller.end(r.now,true):r.controller.release(r.now)).ok);auto count=r.bus.writes.size();
  REQUIRE(!r.controller.timedTrajectory().active);REQUIRE(r.controller.timedTrajectory().count==0);
  r.controller.end(r.now,cancel);r.step();REQUIRE(r.bus.writes.size()==count);for(const auto& s:r.frame.samples)REQUIRE(s.torque);
}}
void stop_observation_revokes_scheduler(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)}).ok);r.until(100);
  auto incoming=r.frame;++incoming.number;incoming.at=r.now;REQUIRE(r.controller.observeForStop(incoming,r.now).ok);
  auto count=r.controller.target_writes;r.controller.tick(r.now+20);REQUIRE(r.controller.target_writes==count);r.controller.end(r.now);REQUIRE(!r.controller.timedTrajectory().active);
}
void lease_no_resurrection(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)}).ok);r.until(100);
  auto count=r.controller.target_writes;r.step(901,true,false);REQUIRE(r.controller.fault.reason=="lease_timeout");
  REQUIRE(!r.controller.heartbeat(r.now).ok);REQUIRE(r.controller.target_writes==count);
}
void health_and_write(){for(int type=0;type<4;++type){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)},true).ok);r.until(100);
  if(type==0)r.frame.samples[0].torque=false;else if(type==1)r.frame.samples[0].error=1;else if(type==2)r.frame.samples[0].goal_position+=1;else r.bus.write_ok=false;
  auto count=r.controller.target_writes;r.step();REQUIRE(r.controller.faultActive());REQUIRE(!r.controller.timedTrajectory().active);
  REQUIRE(r.controller.target_writes<=count+1);
}}
void stale_feedback(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,2000,40)},true).ok);r.until(100);auto count=r.controller.target_writes;
  r.now+=251;r.controller.tick(r.now);REQUIRE(r.controller.faultActive());REQUIRE(r.controller.target_writes==count);
}
void invalid_batch_atomic(){TrajectoryRig r;REQUIRE(r.start().ok);auto first=r.point(1,1000,20),bad=r.point(2,2000,40);bad.targets[5]++;
  auto writes=r.bus.writes.size();REQUIRE(!r.append({first,bad}).ok);REQUIRE(r.controller.timedTrajectory().count==0);REQUIRE(r.controller.timedTrajectory().last_point_seq==0);REQUIRE(r.bus.writes.size()==writes);
  REQUIRE(r.append({first}).ok);REQUIRE(!r.append({first}).ok);REQUIRE(r.controller.timedTrajectory().count==1);
}
void limits_and_rate(){for(int type=0;type<6;++type){TrajectoryRig r;REQUIRE(r.start().ok);auto p=r.point(1,1000,20);
  if(type==0)p.targets[0]=4096;else if(type==1)p.targets[0]+=30;else if(type==2)p.targets[2]++;else if(type==3)p.targets[5]++;else if(type==4)p.t_ms=0;else p.point_seq=2;
  REQUIRE(!r.append({p}).ok);REQUIRE(r.controller.timedTrajectory().count==0);REQUIRE(!r.controller.faultActive());
}}
void seal_and_duration(){TrajectoryRig r;REQUIRE(r.start(5000).ok);REQUIRE(r.append({r.point(1,1000,20)}).ok);REQUIRE(r.append({},true).ok);
  REQUIRE(!r.append({r.point(2,2000,40)}).ok);r.until(1100);REQUIRE(r.controller.timedTrajectory().state==std::string("completed"));
}
void duration_bound(){TrajectoryRig r;REQUIRE(r.start(1000).ok);REQUIRE(!r.append({r.point(1,1001,20)}).ok);REQUIRE(r.append({r.point(1,1000,20)}).ok);r.until(980);r.step(40);
  REQUIRE(r.controller.fault.reason=="trajectory_deadline");
}
void start_mismatch(){TrajectoryRig r;auto p=r.positions();p[0]+=3;auto count=r.bus.writes.size();REQUIRE(!r.controller.trajectoryBegin(1,p,40,2,1000,5000,r.now).ok);
  REQUIRE(r.bus.writes.size()==count);REQUIRE(!r.controller.timedTrajectory().active);
}
void buffering_drift_stops_before_first_target(){
  for(size_t axis=0;axis<N;++axis){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,20)},true).ok);
    const auto targets=r.controller.target_writes;r.frame.samples[axis].position+=3;r.step(20,false);
    REQUIRE(r.controller.faultActive());REQUIRE(r.controller.fault.reason=="trajectory_start_drift");
    REQUIRE(r.controller.target_writes==targets);REQUIRE(!r.controller.timedTrajectory().active);
    REQUIRE(r.bus.writes.back().target[axis]==r.frame.samples[axis].position);
  }
}
void wrap_clock(){TrajectoryRig r;r.now=std::numeric_limits<uint32_t>::max()-300;r.frame.at=r.now;for(auto& s:r.frame.samples)s.at=r.now;++r.frame.number;
  r.controller.heartbeat(r.now);r.controller.feedback(r.frame,r.now);REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,20)},true).ok);
  r.until(500);REQUIRE(!r.controller.faultActive());REQUIRE(r.bus.drive[0]==r.controller.initial[0]+10);r.until(1100);REQUIRE(r.controller.reached);
}
void busy_and_id(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(!r.controller.press(0,1,40,2,r.now).ok);REQUIRE(!r.controller.movePose(HOME,40,2,r.now).ok);
  REQUIRE(!r.controller.trajectoryBegin(2,r.positions(),40,2,1000,5000,r.now).ok);r.controller.release(r.now);for(int i=0;i<5;++i)r.step();REQUIRE(!r.start().ok);
}
void wire_budget(){
  size_t maximum=0;
  for(int type=0;type<4;++type){TrajectoryRig r;
    r.now=1000000000;for(auto& sample:r.frame.samples){sample.raw.fill(255);sample.raw[9]=0;}r.step();
    REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,20)},type!=0).ok);
    if(type==0)r.until(1000);else if(type==1){r.until(100);r.controller.end(r.now,true);}else if(type==2)r.until(1200);else r.until(100);
    JsonDocument reply;reply["seq"]=999999;reply["ok"]=true;reply["error"]=nullptr;
    statusJson(reply["status"].to<JsonObject>(),r.controller,r.now);reply["status"]["session_id"]="123456789abcdef000000001";
    const size_t size=measureJson(reply)+1;maximum=std::max(maximum,size);std::cout<<"trajectory_full_reply_bytes "<<type<<" "<<size<<'\n';REQUIRE(size<=5700);
    boundTerminalReply(reply);REQUIRE(reply["status"].is<JsonObject>());
  }
  std::cout<<"maximum_trajectory_reply_bytes "<<maximum<<'\n';
}
void identity_survives_other_mode(){TrajectoryRig r;REQUIRE(r.start().ok);REQUIRE(r.append({r.point(1,1000,20)},true).ok);r.until(1120);
  REQUIRE(r.controller.reached);REQUIRE(r.controller.press(0,1,40,2,r.now).ok);
  JsonDocument reply;statusJson(reply.to<JsonObject>(),r.controller,r.now);
  REQUIRE(reply["trajectory"].isNull());REQUIRE(reply["last_trajectory_id"].as<uint32_t>()==1);
}
void json_protocol(){TrajectoryRig r;Protocol protocol(r.controller);JsonDocument request,reply;
  request["seq"]=1;request["op"]="hello";protocol.process(request,reply,r.now); // lease active; create session before begin in separate rig below
  REQUIRE(reply["status"]["firmware"].as<std::string>()==VERSION);
  REQUIRE(reply["status"]["trajectory"].isNull());
  PrecisionRig idle;Protocol wire(idle.controller);request.clear();request["seq"]=1;request["op"]="hello";wire.process(request,reply,idle.now);
  const std::string session=reply["status"]["session_id"].as<std::string>();idle.begin();
  request.clear();request["seq"]=2;request["session_id"]=session;request["op"]="trajectory_begin";request["trajectory_id"]=1;
  request["speed"]=40;request["acceleration"]=2;request["duration_ms"]=5000;request["compact_trajectory"]=true;
  auto start=request["start_ticks"].to<JsonArray>();for(const auto& s:idle.frame.samples)start.add(s.position);
  wire.process(request,reply,idle.now);REQUIRE(reply["ok"].as<bool>());REQUIRE(reply["status_delta"]["trajectory"]["active"].as<bool>());
  REQUIRE(reply["status_delta"]["board_compensation"].is<JsonObject>());REQUIRE(!reply["status_delta"]["stop_evidence"].isUnbound());
  auto count=idle.bus.writes.size();wire.process(request,reply,idle.now);REQUIRE(reply["error"].as<std::string>()=="sequence_replayed");REQUIRE(idle.bus.writes.size()==count);
  request.clear();request["seq"]=3;request["session_id"]=session;request["op"]="trajectory_append";request["trajectory_id"]=1;request["final"]=true;
  auto point=request["points"].to<JsonArray>().add<JsonObject>();point["point_seq"]=1;point["t_ms"]=1000;
  auto ticks=point["targets"].to<JsonArray>();for(size_t i=0;i<N;++i)ticks.add(i==2?4096-HOME[1]:HOME[i]);ticks[0]=1.5;
  wire.process(request,reply,idle.now);REQUIRE(!reply["ok"].as<bool>());REQUIRE(idle.controller.timedTrajectory().count==0);
  request["seq"]=4;ticks[0]=HOME[0];wire.process(request,reply,idle.now);REQUIRE(reply["ok"].as<bool>());
  request.clear();request["seq"]=1;request["op"]="cancel";wire.process(request,reply,idle.now);REQUIRE(reply["ok"].as<bool>());REQUIRE(!idle.controller.timedTrajectory().active);
}
int main(){
  const std::pair<const char*,std::function<void()>> tests[]={
    {"interpolation",interpolation},{"measured_start_no_jump",measured_start_no_jump},{"rolling",rolling},
    {"endpoint_measured",endpoint_measured},{"endpoint_not_clock_acceptance",endpoint_not_clock_acceptance},{"repeated_sample_time_not_acceptance",repeated_sample_time_not_acceptance},
    {"underflow",underflow},{"empty_start",empty_start},{"overrun",overrun},{"jitter_no_burst",jitter_no_burst},
    {"cancel_and_release",cancel_and_release},{"stop_observation_revokes_scheduler",stop_observation_revokes_scheduler},
    {"lease_no_resurrection",lease_no_resurrection},{"health_and_write",health_and_write},{"stale_feedback",stale_feedback},
    {"invalid_batch_atomic",invalid_batch_atomic},{"limits_and_rate",limits_and_rate},{"seal_and_duration",seal_and_duration},
    {"duration_bound",duration_bound},{"start_mismatch",start_mismatch},{"buffering_drift_stops_before_first_target",buffering_drift_stops_before_first_target},
    {"wrap_clock",wrap_clock},{"busy_and_id",busy_and_id},{"json_protocol",json_protocol},{"wire_budget",wire_budget},{"identity_survives_other_mode",identity_survives_other_mode}};
  int failed=0;for(const auto& test:tests){try{test.second();std::cout<<"PASS "<<test.first<<'\n';}catch(const std::exception& e){++failed;std::cerr<<"FAIL "<<test.first<<": "<<e.what()<<'\n';}}
  std::cout<<"cases="<<std::size(tests)<<" failed="<<failed<<'\n';return failed?1:0;
}
