#include "test_home_feedback_fixture.hpp"
void actual_stop_position_must_match_hold(){PrecisionRig rig;rig.begin();REQUIRE(rig.controller.press(0,1,40,2,rig.now).ok);
  rig.frame.samples[0].position+=10;rig.feed();rig.controller.release(rig.now);
  rig.frame.samples[0].position+=12;rig.feed(7);REQUIRE(rig.controller.state==State::Stopping);REQUIRE(!rig.controller.reached);
  rig.feed(55);REQUIRE(rig.controller.faultActive());}
#ifndef HOME_RED_BASELINE
void three_fresh_frames_within_eight_are_required(){PrecisionRig rig;rig.begin();REQUIRE(rig.controller.press(0,1,40,2,rig.now).ok);
  rig.controller.release(rig.now);const auto goal=rig.bus.drive[0];rig.frame.samples[0].position=goal+8;
  rig.feed(1);REQUIRE(rig.controller.state==State::Stopping);
  const auto old=rig.controller.frame;for(int n=0;n<20;++n)rig.controller.feedback(old,rig.now);REQUIRE(!rig.controller.stopEvidence().verified);
  rig.feed(3);REQUIRE(rig.controller.state==State::Manual);REQUIRE(rig.controller.stopEvidence().verified);
  REQUIRE(rig.controller.stopEvidence().stable_frames>=3);REQUIRE(rig.controller.stopEvidence().residual_ticks[0]==8);
}
void stop_observation_never_monitors_or_trims(){PrecisionRig rig;rig.begin();rig.frame.samples[3].position=2260;rig.feed(5);rig.targets(HOME);
  REQUIRE(rig.controller.moveAxisFeedback(2,2140,40,2,rig.now).ok);
  rig.frame.samples[3].position=2165;rig.feed(9);const auto writes=rig.controller.target_writes;
  rig.now+=400;rig.frame.at=rig.now;++rig.frame.number;for(auto& sample:rig.frame.samples)sample.at=rig.now;
  REQUIRE(rig.controller.observeForStop(rig.frame,rig.now).ok);REQUIRE(rig.controller.target_writes==writes);REQUIRE(!rig.controller.terminalFeedback().active);
  REQUIRE(rig.controller.stopEvidence().observed_frame==rig.frame.number);REQUIRE(rig.controller.stopEvidence().source==std::string("pre_stop_observation"));
  rig.controller.release(rig.now);rig.feed(7);REQUIRE(rig.controller.stopEvidence().verified);REQUIRE(rig.controller.target_writes==writes);
}
void invalid_observation_revokes_home_without_writes(){PrecisionRig rig;rig.displacedHome();REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  const auto writes=rig.bus.writes.size();auto frame=rig.controller.frame;++frame.number;rig.now+=300;
  REQUIRE(!rig.controller.observeForStop(frame,rig.now).ok);REQUIRE(!rig.controller.homeFeedback().active);REQUIRE(rig.bus.writes.size()==writes);
  REQUIRE(!rig.controller.stopEvidence().observation_healthy);rig.controller.end(rig.now,true);REQUIRE(!rig.controller.homeFeedback().active);
}
void repeated_release_does_not_add_hold_or_trim(){PrecisionRig rig;rig.begin();rig.controller.press(0,1,40,2,rig.now);rig.controller.release(rig.now);
  const auto writes=rig.bus.writes.size();rig.controller.release(rig.now);rig.controller.release(rig.now);REQUIRE(rig.bus.writes.size()==writes);
  rig.feed(7);REQUIRE(rig.controller.stopEvidence().verified);rig.controller.release(rig.now);REQUIRE(rig.bus.writes.size()==writes);
}
void health_and_register_failures_cannot_verify_stop(){for(bool register_failure:{false,true}){PrecisionRig rig;rig.begin();rig.controller.press(0,1,40,2,rig.now);rig.controller.release(rig.now);
  if(register_failure)rig.frame.samples[0].goal_position+=1;else rig.frame.samples[0].torque=false;
  rig.feed(5);REQUIRE(rig.controller.faultActive());REQUIRE(!rig.controller.stopEvidence().verified);
  const auto count=rig.bus.writes.size();rig.feed(20);REQUIRE(rig.bus.writes.size()==count);
}}
void end_position_failure_retains_stop_fault_evidence(){PrecisionRig rig;rig.begin();rig.controller.press(3,1,40,2,rig.now);rig.controller.end(rig.now);
  rig.frame.samples[4].position+=9;rig.feed(60);REQUIRE(rig.controller.state==State::Fault);REQUIRE(!rig.controller.stopEvidence().verified);
  REQUIRE(rig.controller.fault.reason=="stop_unverified");REQUIRE(rig.controller.fault.stop_evidence.residual_ticks[4]==9);
  REQUIRE(rig.controller.fault.stop_evidence.goal[4]==rig.controller.stopEvidence().goal[4]);
}
void stop_reference_uses_observed_current_position(){PrecisionRig rig;rig.begin();rig.controller.press(0,1,40,2,rig.now);
  auto observation=rig.frame;rig.now+=50;++observation.number;observation.at=rig.now;for(auto& sample:observation.samples)sample.at=rig.now;
  observation.samples[0].position+=23;REQUIRE(rig.controller.observeForStop(observation,rig.now).ok);
  const auto before=rig.bus.writes.size();rig.controller.release(rig.now);REQUIRE(rig.bus.writes.size()==before+1);
  REQUIRE(rig.bus.writes.back().target[0]==observation.samples[0].position);
}
void new_frame_number_with_cached_samples_does_not_verify_stop(){PrecisionRig rig;rig.begin();rig.controller.press(0,1,40,2,rig.now);rig.controller.release(rig.now);
  const auto samples=rig.frame.samples;
  for(int n=0;n<4;++n){rig.now+=40;rig.frame.at=rig.now;++rig.frame.number;rig.frame.samples=samples;rig.controller.feedback(rig.frame,rig.now);}
  REQUIRE(rig.controller.state==State::Stopping);REQUIRE(!rig.controller.stopEvidence().verified);
  rig.feed(6);REQUIRE(rig.controller.stopEvidence().verified);
}
void compensated_takeover_retains_task_reference_not_drive(){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);rig.feed(230,true);REQUIRE(rig.controller.reached);
  const auto drive=rig.controller.command_target;REQUIRE(std::abs(drive[3]-HOME[3])>8);
  const auto writes=rig.bus.writes.size();REQUIRE(rig.controller.begin({true,true,true,true},rig.now).ok);rig.feed(5);
  REQUIRE(rig.controller.lease);REQUIRE(rig.controller.stopEvidence().verified);REQUIRE(rig.bus.writes.size()==writes);
  REQUIRE(rig.controller.stopEvidence().goal==drive);REQUIRE(rig.controller.stopEvidence().reference_goal==HOME);
  for(size_t i=0;i<N;++i)REQUIRE(std::abs(rig.controller.stopEvidence().residual_ticks[i])<=8);
}
void compensated_hold_still_rejects_nine_tick_task_drift(){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);rig.feed(230,true);REQUIRE(rig.controller.reached);
  rig.frame.samples[3].position=HOME[3]+9;rig.feed(5);
  REQUIRE(rig.controller.begin({true,true,true,true},rig.now).ok);rig.feed(6);
  REQUIRE(rig.controller.state==State::Stopping);REQUIRE(!rig.controller.stopEvidence().verified);
  REQUIRE(rig.controller.stopEvidence().residual_ticks[3]==9);
}
#endif
int main(){struct Test{const char* name;void(*run)();};
#define TEST(name) {#name,name}
  const Test tests[]={TEST(actual_stop_position_must_match_hold)
#ifndef HOME_RED_BASELINE
    ,TEST(three_fresh_frames_within_eight_are_required),TEST(stop_observation_never_monitors_or_trims),
    TEST(invalid_observation_revokes_home_without_writes),TEST(repeated_release_does_not_add_hold_or_trim),
    TEST(health_and_register_failures_cannot_verify_stop),TEST(end_position_failure_retains_stop_fault_evidence),TEST(stop_reference_uses_observed_current_position),
    TEST(new_frame_number_with_cached_samples_does_not_verify_stop),TEST(compensated_takeover_retains_task_reference_not_drive),
    TEST(compensated_hold_still_rejects_nine_tick_task_drift)
#endif
  };int failed=0;for(const auto& test:tests){try{test.run();std::cout<<"PASS "<<test.name<<"\n";}catch(const std::exception& error){++failed;std::cerr<<"FAIL "<<test.name<<" "<<error.what()<<"\n";}}
  std::cout<<"TOTAL "<<sizeof(tests)/sizeof(tests[0])<<" FAILED "<<failed<<"\n";return failed?1:0;
}
