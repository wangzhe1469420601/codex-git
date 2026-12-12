#define main upstream_trajectory_main
#include "../firmware/tests/test_timed_trajectory.cpp"
#undef main

void prefill_gripper_drift_must_stop_before_first_write(){
  TrajectoryRig r; REQUIRE(r.start(5000,2000).ok);
  REQUIRE(r.append({r.point(1,1000,20)},true).ok);
  const auto writes=r.controller.target_writes;
  r.frame.samples[5].position-=21;
  r.step(20,false);
  if(r.controller.timedTrajectory().active)r.until(0,false);
  std::cout<<"prefill_gripper_target_writes "<<r.controller.target_writes-writes<<'\n';
  REQUIRE(r.controller.faultActive());
  REQUIRE(!r.controller.timedTrajectory().active);
  REQUIRE(r.controller.target_writes==writes);
}

void prefill_arm_drift_must_stop_before_first_write(){
  TrajectoryRig r; REQUIRE(r.start(5000,2000).ok);
  REQUIRE(r.append({r.point(1,1000,20)},true).ok);
  const auto writes=r.controller.target_writes;
  r.frame.samples[0].position+=65;
  r.step(20,false);
  if(r.controller.timedTrajectory().active)r.until(0,false);
  std::cout<<"prefill_arm_target_writes "<<r.controller.target_writes-writes<<'\n';
  REQUIRE(r.controller.faultActive());
  REQUIRE(!r.controller.timedTrajectory().active);
  REQUIRE(r.controller.target_writes==writes);
}

void mutual_exclusion_all_phases(){
  for(int phase=0;phase<3;++phase){
    TrajectoryRig r; REQUIRE(r.start().ok);
    REQUIRE(r.append({r.point(1,1000,20)},true).ok);
    if(phase==1)r.until(100);
    if(phase==2)r.until(1000);
    const auto writes=r.controller.target_writes;
    REQUIRE(!r.controller.press(0,1,40,2,r.now).ok);
    REQUIRE(!r.controller.movePose(HOME,40,2,r.now).ok);
    REQUIRE(!r.controller.moveAxis(0,HOME[0],40,2,r.now).ok);
    REQUIRE(r.controller.target_writes==writes);
    REQUIRE(r.controller.timedTrajectory().active);
  }
}

void stop_no_stale_resume_all_phases(){
  for(int phase=0;phase<3;++phase){
    TrajectoryRig r; REQUIRE(r.start().ok);
    REQUIRE(r.append({r.point(1,1000,20)},phase==2).ok);
    if(phase==1)r.until(100);
    if(phase==2)r.until(1000);
    REQUIRE(r.controller.release(r.now).ok);
    const auto writes=r.controller.target_writes;
    for(int i=0;i<120;++i)r.step();
    REQUIRE(!r.append({r.point(2,2000,40)},true).ok);
    REQUIRE(!r.start().ok);
    REQUIRE(!r.controller.timedTrajectory().active);
    REQUIRE(r.controller.target_writes==writes);
    for(const auto& sample:r.frame.samples)REQUIRE(sample.torque);
  }
}

void same_millisecond_prewrite_goal_is_not_postwrite_evidence(){
  TrajectoryRig r; REQUIRE(r.start().ok);
  REQUIRE(r.append({r.point(1,1000,40)},true).ok);
  r.until(480);
  r.now+=20; auto captured=r.frame; captured.at=r.now; ++captured.number;
  for(auto& sample:captured.samples)sample.at=r.now;
  r.controller.tick(r.now);
  r.controller.feedback(captured,r.now);
  REQUIRE(!r.controller.faultActive());
}

void command_paths_cannot_revive_expired_trajectory(){
  for(int mode=0;mode<3;++mode)for(bool heartbeat:{false,true}){
    TrajectoryRig r; REQUIRE(r.start().ok);
    REQUIRE(r.append({r.point(1,1000,20)}).ok);
    r.until(mode==2?980:100);
    const auto writes=r.controller.target_writes;
    r.now+=mode==0?901:(mode==1?201:20);
    const auto result=heartbeat?r.controller.heartbeat(r.now):r.append({r.point(2,2000,40)});
    REQUIRE(!result.ok);
    REQUIRE(r.controller.faultActive());
    REQUIRE(!r.controller.timedTrajectory().active);
    REQUIRE(r.controller.target_writes==writes);
    REQUIRE(r.controller.fault.reason==(mode==0?"lease_timeout":(mode==1?"trajectory_overrun":"trajectory_underflow")));
  }
}

int main(int argc,char**){
  std::vector<std::pair<const char*,std::function<void()>>> tests={
    {"prefill_gripper_drift",prefill_gripper_drift_must_stop_before_first_write},
    {"prefill_arm_drift",prefill_arm_drift_must_stop_before_first_write},
    {"mutual_exclusion_all_phases",mutual_exclusion_all_phases},
    {"stop_no_stale_resume_all_phases",stop_no_stale_resume_all_phases},
    {"command_paths_no_resurrection",command_paths_cannot_revive_expired_trajectory}
  };
  if(argc>1)tests={{"same_millisecond_prewrite_goal",same_millisecond_prewrite_goal_is_not_postwrite_evidence}};
  int failed=0;
  for(const auto& test:tests){try{test.second();std::cout<<"PASS "<<test.first<<'\n';}
    catch(const std::exception& error){++failed;std::cerr<<"FAIL "<<test.first<<": "<<error.what()<<'\n';}}
  std::cout<<"review_cases="<<std::size(tests)<<" failed="<<failed<<'\n';
  return failed?1:0;
}
