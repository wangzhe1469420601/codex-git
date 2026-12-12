#include "controller.hpp"
#include <iostream>
#include <vector>
#include <stdexcept>
using namespace arm;
#define REQUIRE(x) do {if(!(x))throw std::runtime_error(std::string(__func__)+":"+std::to_string(__LINE__)+" " #x);}while(0)
struct Write {std::array<int,N> goals{};uint8_t mask=0;int speed=0,acceleration=0;uint32_t at=0;};
struct Bus:Hardware{
  Frame* frame=nullptr;uint32_t* now=nullptr;std::array<int,N> driven{};
  std::vector<Write> writes;bool write_ok=true;uint32_t register_delay=0,register_due=0;uint8_t register_mask=0;
  Cycle loadCycle()override{return Cycle::Consumed;}
  bool saveCycle(Cycle)override{return true;}
  bool torqueOn()override{return true;}
  bool targets(const std::array<int,N>& values,uint8_t mask,int speed,int acceleration)override{
    writes.push_back({values,mask,speed,acceleration,*now});
    if(!write_ok)return false;
    for(size_t i=0;i<N;++i)if(mask&(1<<i))driven[i]=values[i];
    register_mask=mask;register_due=*now+register_delay;
    if(!register_delay)registers();
    return true;
  }
  void registers(){for(size_t i=0;i<N;++i)if(register_mask&(1<<i))frame->samples[i].goal_position=driven[i];register_mask=0;}
};
Profile profile(){Profile p;p.verified=true;p.limits[4]={700,3396};p.limits[5]={2047,3150};return p;}
struct Rig{
  uint32_t now=1000;Bus bus;Controller c;Frame f;
  std::array<int,N> sign{},bias{};double gain=1.0;bool blocked=false,noise=false;uint32_t plant_delay_ms=0;
  Rig():c(bus,profile()){
    bus.frame=&f;bus.now=&now;
    for(size_t i=0;i<N;++i){auto& s=f.samples[i];s.valid=true;s.torque=true;s.position=HOME[i];s.mode=0;
      s.eeprom_min=0;s.eeprom_max=4095;s.voltage_mv=12000;s.temperature=25;s.transport_error=TransportError::None;
      s.packet_size=77;s.packet[26]=32;s.packet[27]=32;s.packet[31]=1;s.packet[32]=1;s.packet[53]=232;s.packet[54]=3;}
    feed(5);REQUIRE(c.begin({true,true,true,true},now).ok);feed(5,true);
  }
  void feed(int count=1,bool heartbeat=true,bool plant=false){
    for(int n=0;n<count;++n){now+=50;
      if(bus.register_mask && static_cast<int32_t>(now-bus.register_due)>=0)bus.registers();
      if(plant)for(auto& sample:f.samples){sample.moving=false;sample.speed=0;}
      if(plant && c.activeMotion() && !blocked && (bus.writes.empty() || now-bus.writes.back().at>=plant_delay_ms)){for(size_t i=0;i<N;++i)if(sign[i]){
        int offset=bus.driven[i]-c.target[i];
        int desired=c.target[i]-sign[i]*bias[i]+static_cast<int>(gain*offset);
        if(noise)desired+=(f.number%2)?1:-1;
        int diff=desired-f.samples[i].position;
        f.samples[i].moving=std::abs(diff)>2;f.samples[i].speed=f.samples[i].moving?((diff>0)?40:-40):0;
        f.samples[i].position+=std::max(-2,std::min(2,diff));}}
      f.at=now;++f.number;f.duration=40;for(auto& s:f.samples)s.at=now;
      c.power(true,12000,now);if(heartbeat && c.lease)c.heartbeat(now);c.feedback(f,now);c.tick(now);
    }
  }
  void signs(int axis,int target){sign.fill(0);int i=axis<2?axis:axis+1;sign[i]=(target>f.samples[i].position)-(target<f.samples[i].position);if(axis==1)sign[2]=-sign[1];}
};
void undershoot_regression(){
  Rig r;r.bias[3]=25;r.signs(2,2040);
#ifdef TERMINAL_RED_BASELINE
  REQUIRE(r.c.moveAxis(2,2040,40,2,r.now).ok);
#else
  REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
#endif
  r.feed(180,true,true);REQUIRE(r.c.reached);REQUIRE(!r.c.faultActive());
}
#ifndef TERMINAL_RED_BASELINE
void all_axes_both_directions(){
  for(int axis=0;axis<5;++axis)for(int sign:{-1,1}){
    Rig r;const int i=axis<2?axis:axis+1;const int target=r.f.samples[i].position+sign*100;
    r.bias[i]=25;if(axis==1)r.bias[2]=25;r.signs(axis,target);
    const auto initial=r.f.samples;REQUIRE(r.c.moveAxisFeedback(axis,target,40,2,r.now,true).ok);
    const auto since=r.c.terminalFeedback().original_motion_since,deadline=r.c.terminalFeedback().original_deadline_ms;
    r.feed(180,true,true);REQUIRE(r.c.reached);REQUIRE(!r.c.faultActive());
    REQUIRE(r.c.initial[i]==initial[i].position);REQUIRE(r.c.target[i]==target);
    const auto& t=r.c.terminalFeedback();REQUIRE(!t.active);REQUIRE(t.trim_count>=1 && t.trim_count<=2);
    REQUIRE(std::abs(t.offset_ticks)<=32);REQUIRE(t.original_motion_since==since);REQUIRE(t.original_deadline_ms==deadline);
    REQUIRE(r.c.target_writes==static_cast<uint32_t>(1+t.trim_count));
    REQUIRE(std::abs(r.f.samples[i].position-target)<=8);
    if(axis==1)REQUIRE(r.c.command_target[1]+r.c.command_target[2]==4096);
  }
}
void delays_gains_and_noise(){
  for(double gain:{0.7,1.0,1.5})for(bool noise:{false,true}){
    Rig r;r.gain=gain;r.noise=noise;r.plant_delay_ms=150;r.bias[3]=25;r.signs(2,2040);
    REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);r.feed(1,true,true);r.bus.register_delay=150;
    r.feed(180,true,true);REQUIRE(r.c.reached);REQUIRE(!r.c.faultActive());REQUIRE(r.c.terminalFeedback().trim_count<=2);
  }
}
void constant_obstruction_is_bounded(){
  Rig r;r.blocked=true;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  r.feed(100,true,true);REQUIRE(r.c.faultActive());REQUIRE(!r.c.reached);
  REQUIRE(r.c.terminalFeedback().trim_count<=2);const auto count=r.bus.writes.size();r.feed(100,true,true);REQUIRE(r.bus.writes.size()==count);
}
void blocked_platform_writes_do_not_renew_progress(){
  Rig r;r.bias[3]=25;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  for(int n=0;n<100 && std::abs(r.f.samples[3].position-2040)>26;++n)r.feed(1,true,true);
  r.blocked=true;r.feed(80,true,true);REQUIRE(r.c.faultActive());REQUIRE(!r.c.reached);
  REQUIRE(r.c.terminalFeedback().trim_count<=2);REQUIRE(r.c.target[3]==2040);
}
void incompatible_shoulders_fail_joint_selection(){
  Rig r;r.bias[1]=25;r.bias[2]=4;r.signs(1,1940);REQUIRE(r.c.moveAxisFeedback(1,1940,40,2,r.now).ok);
  r.feed(150,true,true);REQUIRE(r.c.faultActive());REQUIRE(r.c.fault.reason=="terminal_joint_interval_empty");
  REQUIRE(r.c.fault.terminal_feedback.trim_count==0);REQUIRE(r.c.fault.terminal_feedback.active);
}
void trim_register_acceptance_timeout(){
  Rig r;r.bias[3]=25;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  r.feed(1,true,true);r.bus.register_delay=400;r.feed(150,true,true);
  REQUIRE(r.c.faultActive());REQUIRE(r.c.fault.reason=="goal_acceptance_timeout");REQUIRE(!r.c.reached);
  REQUIRE(r.c.fault.terminal_feedback.trim_count==1);
}
void params_and_no_static_stacking(){
  Rig r;const std::array<int,N> covered_start{{2035,2040,2049,2180,2572,2507}};
  for(size_t i=0;i<N;++i)r.f.samples[i].position=covered_start[i];
  r.feed(5);
  r.signs(0,1907);REQUIRE(r.c.moveAxisFeedback(0,1907,40,2,r.now).ok);
  REQUIRE(r.c.command_target[0]==1907);REQUIRE(!r.c.board_compensation.applied());
  REQUIRE(std::string(r.c.board_compensation.source_mode)=="terminal_feedback");
  r.c.release(r.now);r.feed(5,true);r.f.samples[3].packet[26]=31;r.feed(1);
  const auto writes=r.bus.writes.size();REQUIRE(!r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);REQUIRE(r.bus.writes.size()==writes);
  REQUIRE(!r.c.moveAxisFeedback(2,2040,41,2,r.now).ok);
}
void params_change_before_trim(){
  Rig r;r.bias[3]=25;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  r.f.samples[3].packet[31]=2;r.feed(150,true,true);REQUIRE(r.c.fault.reason=="terminal_parameters_unverified");REQUIRE(r.c.terminalFeedback().trim_count==0);
}
void stop_disables_updates_and_keeps_fault_snapshot(){
  Rig r;r.bias[3]=25;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  for(int n=0;n<120 && r.c.terminalFeedback().trim_count==0;++n)r.feed(1,true,true);
  REQUIRE(r.c.terminalFeedback().trim_count==1);r.c.release(r.now);REQUIRE(!r.c.terminalFeedback().active);
  const auto writes=r.bus.writes.size();r.feed(100,true,true);REQUIRE(r.bus.writes.size()==writes);
  Rig fault;fault.bias[3]=25;fault.signs(2,2040);REQUIRE(fault.c.moveAxisFeedback(2,2040,40,2,fault.now).ok);
  for(int n=0;n<120 && fault.c.terminalFeedback().trim_count==0;++n)fault.feed(1,true,true);
  fault.f.samples[0].error=1;fault.feed();REQUIRE(fault.c.fault.terminal_feedback.trim_count==1);
  REQUIRE(!fault.c.terminalFeedback().active);const auto first=fault.c.fault.terminal_feedback.offset_ticks;
  fault.feed(20);REQUIRE(fault.c.fault.terminal_feedback.offset_ticks==first);
}
void gripper_default_keeps_contact_guard(){
  Rig r;r.bias[5]=25;r.signs(4,2614);REQUIRE(r.c.moveAxisFeedback(4,2614,40,2,r.now).ok);
  REQUIRE(!r.c.terminalFeedback().trim_enabled);r.feed(160,true,true);
  REQUIRE(r.c.gripperContactPending());REQUIRE(!r.c.reached);REQUIRE(r.c.terminalFeedback().trim_count==0);
}
void quiet_window_and_repeated_frame_gate(){
  Rig r;r.bias[3]=25;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  for(int n=0;n<100 && std::abs(r.f.samples[3].position-2040)>25;++n)r.feed(1,true,true);
  while(!r.c.stationary)r.feed(1,true,true);
  const auto frame=r.c.frame;const auto writes=r.c.target_writes;
  for(int n=0;n<20;++n)r.c.feedback(frame,r.now);REQUIRE(r.c.target_writes==writes);
  const auto quiet_since=r.c.terminalFeedback().quiet_since;
  while(elapsed(r.now,quiet_since)<300)r.feed(1,true,true);
  REQUIRE(r.c.terminalFeedback().trim_count==0);
  r.feed(4,true,true);REQUIRE(r.c.terminalFeedback().trim_count==1);
  REQUIRE(elapsed(r.c.terminalFeedback().last_drive_write_ms,quiet_since)>=350);
}
void lease_expiry_has_no_terminal_write(){
  Rig r;r.signs(2,2040);REQUIRE(r.c.moveAxisFeedback(2,2040,40,2,r.now).ok);
  for(int n=0;n<20;++n){r.f.samples[3].position-=2;r.f.samples[3].moving=true;r.f.samples[3].speed=-40;r.feed(1,false,false);}
  REQUIRE(r.c.faultActive());REQUIRE(r.c.fault.reason=="lease_timeout");
  REQUIRE(!r.c.terminalFeedback().active);REQUIRE(r.c.terminalFeedback().trim_count==0);
}
void drive_limits_are_not_clipped(){
  Rig r;r.f.samples[3].position=600;r.feed(5);r.bias[3]=25;r.signs(2,512);
  REQUIRE(r.c.moveAxisFeedback(2,512,40,2,r.now).ok);r.feed(140,true,true);
  REQUIRE(r.c.faultActive());REQUIRE(r.c.fault.reason=="terminal_drive_limit");REQUIRE(r.c.terminalFeedback().trim_count==0);
}
void every_legal_tick_direction_budget_properties(){
  const std::array<std::array<int,2>,N> limits{{{{0,4095}},{{949,3071}},{{1023,3151}},{{512,3097}},{{700,3396}},{{2047,3150}}}};
  uint32_t cases=0;
  for(int axis=0;axis<5;++axis){const int index=axis<2?axis:axis+1;
    const int low=axis==1?std::max(limits[1][0],4096-limits[2][1]):limits[index][0];
    const int high=axis==1?std::min(limits[1][1],4096-limits[2][0]):limits[index][1];
    for(int target=low;target<=high;++target)for(int sign:{-1,1})for(int offset:{0,16})for(int residual:{9,25,40}){
      auto goals=HOME;auto positions=HOME;std::array<int,N> signs{};uint8_t mask=static_cast<uint8_t>(1<<index);
      goals[index]=target;positions[index]=std::max(limits[index][0],std::min(limits[index][1],target-sign*residual));signs[index]=sign;
      if(axis==1){goals[2]=4096-target;positions[2]=std::max(limits[2][0],std::min(limits[2][1],goals[2]+sign*residual));signs[2]=-sign;mask|=4;}
      const auto proposal=terminalProposal(goals,positions,signs,limits,mask,index,sign,sign*offset,offset?1:0);++cases;
      if(proposal.ok){REQUIRE(proposal.increment_ticks>=1 && proposal.increment_ticks<=16);REQUIRE(std::abs(proposal.offset_ticks)<=32);
        REQUIRE(proposal.offset_ticks*sign>0);REQUIRE(std::abs(proposal.offset_ticks)==offset+proposal.increment_ticks);
        for(size_t i=0;i<N;++i){REQUIRE(proposal.drive[i]>=limits[i][0] && proposal.drive[i]<=limits[i][1]);if(!(mask&(1<<i)))REQUIRE(proposal.drive[i]==goals[i]);}
        if(axis==1)REQUIRE(proposal.drive[1]+proposal.drive[2]==4096);
      }
      REQUIRE(!terminalProposal(goals,positions,signs,limits,mask,index,sign,sign*offset,2).ok);
    }
  }
  std::cout<<"PROPERTY_CASES "<<cases<<" (software budgets, not physical accuracy)\n";
}
#endif
int main(){
  struct Test{const char* name;void(*run)();};
#define TEST(name) {#name,name}
  const Test tests[]={TEST(undershoot_regression)
#ifndef TERMINAL_RED_BASELINE
    ,TEST(all_axes_both_directions),TEST(delays_gains_and_noise),TEST(constant_obstruction_is_bounded),
    TEST(blocked_platform_writes_do_not_renew_progress),TEST(incompatible_shoulders_fail_joint_selection),
    TEST(trim_register_acceptance_timeout),TEST(params_and_no_static_stacking),TEST(params_change_before_trim),
    TEST(stop_disables_updates_and_keeps_fault_snapshot),TEST(gripper_default_keeps_contact_guard),
    TEST(quiet_window_and_repeated_frame_gate),TEST(lease_expiry_has_no_terminal_write),TEST(drive_limits_are_not_clipped),
    TEST(every_legal_tick_direction_budget_properties)
#endif
  };
  int failed=0;for(const auto& test:tests){try{test.run();std::cout<<"PASS "<<test.name<<"\n";}
    catch(const std::exception& error){++failed;std::cerr<<"FAIL "<<test.name<<" "<<error.what()<<"\n";}}
  std::cout<<"TOTAL "<<sizeof(tests)/sizeof(tests[0])<<" FAILED "<<failed<<"\n";return failed?1:0;
}
