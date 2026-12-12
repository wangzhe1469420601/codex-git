#include "test_home_feedback_fixture.hpp"
void home_undershoot(){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
#ifdef HOME_RED_BASELINE
  REQUIRE(rig.controller.home({true,true,true,true},rig.now).ok);
#else
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
#endif
  rig.feed(220,true);REQUIRE(rig.controller.reached);REQUIRE(!rig.controller.faultActive());}
#ifndef HOME_RED_BASELINE
void home_independent_targets_budget_and_hold(){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
  const auto original=rig.frame;REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  REQUIRE(rig.controller.target==HOME);REQUIRE(rig.controller.command_target==HOME);REQUIRE(HOME[1]+HOME[2]==4089);
  REQUIRE(std::string(rig.controller.board_compensation.source_mode)=="home_feedback");
  const auto since=rig.controller.homeFeedback().original_motion_since,deadline=rig.controller.homeFeedback().original_deadline_ms;
  rig.feed(220,true);const auto& state=rig.controller.homeFeedback();REQUIRE(rig.controller.reached);
  REQUIRE(state.trim_count==2);REQUIRE(!state.active);REQUIRE(state.original_motion_since==since);REQUIRE(state.original_deadline_ms==deadline);
  REQUIRE(rig.controller.target_writes==3);REQUIRE(rig.controller.initial[1]==original.samples[1].position);
  for(size_t i=0;i<N;++i){REQUIRE(std::abs(state.offsets_ticks[i])<=32);REQUIRE(std::abs(rig.frame.samples[i].position-HOME[i])<=8);}
  REQUIRE(std::abs(rig.controller.command_target[1]+rig.controller.command_target[2]-4096)<=PAIR_TOLERANCE);
  const auto writes=rig.bus.writes.size();rig.feed(50,true);REQUIRE(rig.bus.writes.size()==writes);
}
void arrived_and_zero_direction_axes_not_pushed(){PrecisionRig rig;rig.displacedHome();
  rig.frame.samples[0].position=HOME[0];rig.frame.samples[4].position=HOME[4]+5;rig.feed(5);rig.targets(HOME);
  rig.bias[1]=25;rig.bias[2]=25;rig.bias[3]=25;
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);rig.feed(220,true);
  REQUIRE(rig.controller.reached);REQUIRE(rig.controller.homeFeedback().directions[0]==0);
  REQUIRE(rig.controller.homeFeedback().offsets_ticks[0]==0);REQUIRE(rig.controller.homeFeedback().offsets_ticks[4]==0);
  for(size_t n=1;n<rig.bus.writes.size();++n)REQUIRE(!(rig.bus.writes[n].mask&0x11));
}
void original_position_home_needs_independent_frames(){PrecisionRig rig;rig.targets(HOME);
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);REQUIRE(!rig.controller.reached);
  const auto old=rig.controller.frame;for(int n=0;n<20;++n)rig.controller.feedback(old,rig.now);REQUIRE(!rig.controller.reached);
  rig.feed(7,true);REQUIRE(rig.controller.reached);REQUIRE(rig.controller.homeFeedback().trim_count==0);
}
void direction_zero_drift_and_overshoot_fail(){for(bool zero:{false,true}){PrecisionRig rig;rig.displacedHome();
  if(zero){rig.frame.samples[0].position=HOME[0];rig.feed(5);rig.targets(HOME);}
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  rig.frame.samples[0].position=HOME[0]-9;rig.feed();REQUIRE(rig.controller.faultActive());
  REQUIRE(rig.controller.fault.reason==(zero?"home_feedback_zero_direction":"home_feedback_overshoot"));
  REQUIRE(!rig.controller.homeFeedback().active);
}}
void closing_default_does_not_trim_and_empty_permission_is_explicit(){
  for(bool empty:{false,true}){PrecisionRig rig;rig.frame.samples[5].position=HOME[5]-100;rig.feed(5);rig.targets(HOME);rig.bias[5]=25;
    REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now,empty).ok);rig.feed(170,true);
    if(empty){REQUIRE(rig.controller.reached);REQUIRE(rig.controller.homeFeedback().offsets_ticks[5]>0);}
    else{REQUIRE(rig.controller.gripperContactPending());REQUIRE(!rig.controller.reached);REQUIRE(rig.controller.homeFeedback().offsets_ticks[5]==0);REQUIRE(rig.controller.state==State::Cancelled);}
  }
}
void home_cancel_and_fault_snapshot_stop_all_trims(){for(bool fault:{false,true}){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  for(int n=0;n<180 && !rig.controller.homeFeedback().trim_count;++n)rig.feed(1,true);
  REQUIRE(rig.controller.homeFeedback().trim_count==1);
  if(fault){rig.frame.samples[0].error=1;rig.feed();REQUIRE(rig.controller.fault.home_feedback.trim_count==1);}
  else rig.controller.end(rig.now,true);
  REQUIRE(!rig.controller.homeFeedback().active);const auto writes=rig.bus.writes.size();rig.feed(100,true);REQUIRE(rig.bus.writes.size()==writes);
}}
void home_params_limit_and_register_checks(){
  PrecisionRig params;params.displacedHome();params.frame.samples[3].packet[26]=31;params.feed();
  const auto writes=params.bus.writes.size();REQUIRE(!params.controller.homeFeedback({true,true,true,true},params.now).ok);REQUIRE(params.bus.writes.size()==writes);
  PrecisionRig delayed;delayed.displacedHome();delayed.bias.fill(25);REQUIRE(delayed.controller.homeFeedback({true,true,true,true},delayed.now).ok);
  delayed.feed(1,true);delayed.bus.register_delay=400;delayed.feed(180,true);REQUIRE(delayed.controller.fault.reason=="goal_acceptance_timeout");
}
void home_blocked_does_not_renew_deadline(){PrecisionRig rig;rig.displacedHome();rig.blocked=true;
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);const auto since=rig.controller.homeFeedback().original_motion_since;
  rig.feed(160,true);REQUIRE(rig.controller.faultActive());REQUIRE(!rig.controller.reached);REQUIRE(rig.controller.homeFeedback().trim_count<=2);
  REQUIRE(rig.controller.homeFeedback().original_motion_since==since);const auto writes=rig.bus.writes.size();rig.feed(50,true);REQUIRE(rig.bus.writes.size()==writes);}
void startup_policy_is_new_and_once(){for(bool empty:{false,true}){PrecisionRig rig(empty);rig.displacedHome();rig.bias.fill(25);
  rig.controller.power(true,0,rig.now);rig.now+=600;rig.controller.power(true,0,rig.now);rig.feed(240,true);
  REQUIRE(rig.controller.startup_attempts==1);
  REQUIRE(rig.controller.reached);REQUIRE(rig.controller.homeFeedback().startup);
  REQUIRE(rig.controller.homeFeedback().allow_empty_gripper_free_motion==empty);
  const auto writes=rig.bus.writes.size();rig.feed(50,true);REQUIRE(rig.bus.writes.size()==writes);
}}
void power_loss_and_parameters_change_revoke_home(){for(bool power:{false,true}){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  if(power)rig.controller.power(true,0,rig.now);else{rig.frame.samples[3].packet[31]=2;rig.feed(180,true);}
  REQUIRE(rig.controller.faultActive());REQUIRE(!rig.controller.homeFeedback().active);REQUIRE(!rig.controller.reached);
}}
void proposal_limits_pair_and_software_budget_properties(){
  const std::array<std::array<int,2>,6> limits{{{{0,4095}},{{949,3071}},{{1023,3151}},{{512,3097}},{{700,3396}},{{2047,3150}}}};
  HomeFeedback state;state.eligible_mask=0x3f;std::array<int,6> signs{{-1,-1,1,-1,-1,-1}};auto positions=HOME;
  for(size_t i=0;i<N;++i)positions[i]=HOME[i]-signs[i]*25;
  auto result=homeFeedbackProposal(HOME,positions,signs,limits,state,PAIR_TOLERANCE);REQUIRE(result.ok);
  for(size_t i=0;i<N;++i){REQUIRE(std::abs(result.offsets_ticks[i])<=16);REQUIRE(result.offsets_ticks[i]*signs[i]>0);}
  state.trim_count=2;REQUIRE(!homeFeedbackProposal(HOME,positions,signs,limits,state,PAIR_TOLERANCE).ok);
  state.trim_count=0;auto edge_goal=HOME;edge_goal[0]=0;positions[0]=25;REQUIRE(!homeFeedbackProposal(edge_goal,positions,signs,limits,state,PAIR_TOLERANCE).ok);
  auto far_pair=HOME;far_pair[1]=3071;far_pair[2]=3151;REQUIRE(!homeFeedbackProposal(far_pair,positions,signs,limits,state,PAIR_TOLERANCE).ok);
}
void coupled_home_gains_noise_and_independent_shoulder_directions(){
  for(double gain:{0.7,1.0,1.5})for(bool noise:{false,true}){PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);rig.gain=gain;rig.noise=noise;
    REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);rig.feed(260,true);
    if(!rig.controller.reached)std::cerr<<"GAIN_CASE "<<gain<<" NOISE "<<noise<<" REASON "<<rig.controller.fault.reason<<"\n";
    REQUIRE(rig.controller.reached);REQUIRE(!rig.controller.faultActive());}
  PrecisionRig independent;independent.frame.samples[1].position=2020;independent.frame.samples[2].position=2030;
  independent.feed(5);independent.targets(HOME);independent.bias[1]=12;independent.bias[2]=12;
  REQUIRE(independent.controller.homeFeedback({true,true,true,true},independent.now).ok);independent.feed(150,true);
  REQUIRE(independent.controller.reached);REQUIRE(independent.controller.homeFeedback().directions[1]==1);REQUIRE(independent.controller.homeFeedback().directions[2]==1);
  REQUIRE(independent.controller.target[1]+independent.controller.target[2]==4089);
}
void repeated_servo_timestamps_are_not_home_arrival(){PrecisionRig rig;rig.targets(HOME);REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  const auto samples=rig.frame.samples;
  for(int n=0;n<4;++n){rig.now+=40;rig.frame.at=rig.now;++rig.frame.number;rig.frame.samples=samples;rig.controller.feedback(rig.frame,rig.now);}
  REQUIRE(!rig.controller.reached);rig.feed(7,true);REQUIRE(rig.controller.reached);
}
#endif
int main(){struct Test{const char* name;void(*run)();};
#define TEST(name) {#name,name}
  const Test tests[]={TEST(home_undershoot)
#ifndef HOME_RED_BASELINE
    ,TEST(home_independent_targets_budget_and_hold),TEST(arrived_and_zero_direction_axes_not_pushed),TEST(original_position_home_needs_independent_frames),
    TEST(direction_zero_drift_and_overshoot_fail),TEST(closing_default_does_not_trim_and_empty_permission_is_explicit),
    TEST(home_cancel_and_fault_snapshot_stop_all_trims),TEST(home_params_limit_and_register_checks),TEST(home_blocked_does_not_renew_deadline),
    TEST(startup_policy_is_new_and_once),TEST(power_loss_and_parameters_change_revoke_home),TEST(proposal_limits_pair_and_software_budget_properties),
    TEST(coupled_home_gains_noise_and_independent_shoulder_directions),TEST(repeated_servo_timestamps_are_not_home_arrival)
#endif
  };int failures=0;for(const auto& test:tests){try{test.run();std::cout<<"PASS "<<test.name<<"\n";}catch(const std::exception& error){++failures;std::cerr<<"FAIL "<<test.name<<" "<<error.what()<<"\n";}}
  std::cout<<"TOTAL "<<sizeof(tests)/sizeof(tests[0])<<" FAILED "<<failures<<"\n";return failures?1:0;
}
