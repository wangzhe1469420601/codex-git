// Candidate-only dev13 adaptation of immutable baseline/dev9/tests/firmware_controller.cpp.
// HOME calls use the sole new algorithm; valid parameter feedback is explicit.
#include "controller.hpp"
#include "power_witness.hpp"
#include "nvs_guard.hpp"
#include <iostream>
#include <vector>
#include <stdexcept>
using namespace arm;
struct Write {std::array<int,N> goal; uint8_t mask; int speed; int acceleration;};
struct Fake : Hardware {
  Cycle marker=Cycle::Consumed; bool save_ok=true,write_ok=true,torque_ok=true;
  int torque_calls=0,saves=0;std::vector<Write> writes;
  Frame* feedback=nullptr;bool accept_goals=true,auto_enable=false;
  std::vector<std::string> events;
  bool targets(const std::array<int,N>& g,uint8_t m,int s,int a) override {events.push_back("target");writes.push_back({g,m,s,a});if(feedback && accept_goals)for(size_t i=0;i<N;++i)if(m&(1<<i)){feedback->samples[i].goal_position=g[i];if(auto_enable)feedback->samples[i].torque=true;}return write_ok;}
  bool torqueOn() override {events.push_back("torque");++torque_calls;return torque_ok;}
  Cycle loadCycle() override{return marker;}
  bool saveCycle(Cycle c) override{++saves;if(save_ok)marker=c;return save_ok;}
};
Profile mechanical() {Profile p;p.verified=true;p.limits[4]={700,3396};p.limits[5]={2047,3150};return p;}
Confirm yes{true,true,true,true};
struct Rig {
  Fake h;Controller c;Frame f;uint32_t now=1000;
  Rig(Cycle cycle=Cycle::Consumed,Profile p=mechanical()):h(),c(setMarker(h,cycle),p){
    h.feedback=&f;
    for(size_t i=0;i<N;++i){auto& s=f.samples[i];s.valid=true;s.position=HOME[i];s.torque=true;s.mode=0;s.eeprom_min=0;s.eeprom_max=4095;s.voltage_mv=12000;s.temperature=28;s.transport_error=TransportError::None;s.packet_size=77;s.packet[26]=32;s.packet[27]=32;s.packet[31]=1;s.packet[32]=1;s.packet[53]=232;s.packet[54]=3;}
    c.power(true,12000,now);samples(5);
  }
  static Fake& setMarker(Fake& h,Cycle cycle){h.marker=cycle;return h;}
  void sample(uint32_t delta=50,bool heartbeat=false) {
    now+=delta;f.at=now;f.number++;for(auto& s:f.samples)s.at=now;
    c.power(true,12000,now);if(heartbeat&&c.lease)c.heartbeat(now);c.feedback(f,now);c.tick(now);
  }
  void samples(int n,bool heartbeat=false){for(int i=0;i<n;++i)sample(50,heartbeat);}
  void begin(){if(!c.begin(yes,now).ok)throw std::runtime_error("begin rejected");samples(4,true);if(!c.lease)throw std::runtime_error("begin hold not verified");}
};
#define REQUIRE(x) do {if(!(x))throw std::runtime_error(std::string(__func__)+":"+std::to_string(__LINE__)+" " #x);}while(0)
void saved_home_exact(){Rig r;REQUIRE(r.c.homeFeedback(yes,r.now).ok);REQUIRE(r.h.writes.back().mask==0x3f);REQUIRE(r.h.writes.back().goal==HOME);r.samples(20);REQUIRE(r.c.target_writes==1);REQUIRE(r.c.reached);}
void reset_never_auto_home(){Rig r; r.samples(40); REQUIRE(r.c.startup_attempts==0);REQUIRE(r.h.writes.empty());}
void observed_cycle_once(){Rig r; r.c.power(true,0,r.now);r.now+=600;r.c.power(true,0,r.now);REQUIRE(r.h.marker==Cycle::Armed);r.samples(40);REQUIRE(r.h.marker==Cycle::Consumed);REQUIRE(r.c.startup_attempts==1);REQUIRE(r.c.target_writes==1);REQUIRE(r.h.writes[0].goal==HOME);REQUIRE(r.h.torque_calls==0);r.samples(40);REQUIRE(r.c.target_writes==1);}
void missing_marker_blocks(){Rig r(Cycle::Invalid);r.samples(40);REQUIRE(!r.c.begin(yes,r.now).ok);REQUIRE(!r.c.homeFeedback(yes,r.now).ok);REQUIRE(r.h.writes.empty());}
void failed_marker_blocks(){Rig r;r.c.power(true,0,r.now);r.h.save_ok=false;r.now+=600;r.c.power(true,0,r.now);r.samples(40);REQUIRE(r.c.state==State::Fault);REQUIRE(r.c.fault.reason=="persistence_failed");REQUIRE(r.h.writes.empty());}
void startup_brown_transition_not_fault(){Rig r(Cycle::Invalid);r.c.power(true,0,r.now);r.now+=600;r.c.power(true,0,r.now);for(int mv=4000;mv<9500;mv+=1000){r.now+=100;r.c.power(true,mv,r.now);}REQUIRE(!r.c.fault.present);REQUIRE(r.h.writes.empty());r.samples(40);REQUIRE(r.c.target_writes==1);}
void unknown_profile_blocks(){auto p=mechanical();p.verified=false;Rig r(Cycle::Consumed,p);REQUIRE(!r.c.begin(yes,r.now).ok);REQUIRE(!r.c.homeFeedback(yes,r.now).ok);REQUIRE(r.h.writes.empty());}
void eeprom_intersection_and_pair(){Rig r;r.f.samples[1].eeprom_min=1000;r.f.samples[2].eeprom_max=3000;r.samples(4);r.begin();REQUIRE(r.c.press(1,-1,80,5,r.now).ok);auto w=r.h.writes.back();REQUIRE(w.mask==6);REQUIRE(w.goal[1]==1096);REQUIRE(w.goal[2]==3000);REQUIRE(w.goal[1]+w.goal[2]==4096);}
void full_endpoint_once(){Rig r;r.begin();REQUIRE(r.c.press(0,1,80,5,r.now).ok);REQUIRE(r.h.writes.back().goal[0]==4095);for(int n=0;n<15;++n){r.f.samples[0].position+=4;r.f.samples[0].speed=80;r.f.samples[0].moving=true;r.sample(50,true);}REQUIRE(r.c.target_writes==1);REQUIRE(r.h.writes.size()==2);}
void release_single_hold_reuse_session(){Rig r;r.begin();REQUIRE(r.c.press(0,1,80,5,r.now).ok);r.f.samples[0].position+=10;r.sample(50,true);r.c.release(r.now);const auto writes=r.h.writes.size();r.c.release(r.now);r.c.release(r.now);REQUIRE(r.h.writes.size()==writes);r.samples(4,true);REQUIRE(r.c.lease);REQUIRE(r.c.stationary);REQUIRE(r.c.press(0,-1,80,5,r.now).ok);REQUIRE(r.c.target_writes==2);}
void repeated_end_no_extra_hold(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.c.end(r.now);r.c.end(r.now);r.c.release(r.now);r.samples(10);r.c.end(r.now);REQUIRE(r.c.hold_writes==2);REQUIRE(!r.c.lease);REQUIRE(r.h.torque_calls==0);}
void stale_feedback_no_invented_hold(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);const auto writes=r.h.writes.size();r.now+=300;r.c.tick(r.now);REQUIRE(r.c.fault.reason=="feedback_lost");REQUIRE(r.c.reason=="stop_unverified");REQUIRE(r.h.writes.size()==writes);r.samples(5);REQUIRE(!r.c.recover(yes,r.now).ok);}
void immutable_fault(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.samples(34,true);REQUIRE(r.c.fault.reason=="stalled");const auto first=r.c.fault;const auto count=r.h.writes.size();r.f.samples[0].position+=50;r.samples(5);r.c.end(r.now);REQUIRE(r.c.fault.reason==first.reason);REQUIRE(r.c.fault.at==first.at);REQUIRE(r.c.fault.positions==first.positions);REQUIRE(r.h.writes.size()==count);}
void stalled_stationary_not_reached(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.samples(40,true);REQUIRE(r.c.stationary);REQUIRE(!r.c.reached);REQUIRE(r.c.fault.reason=="stalled");REQUIRE(r.c.recoverable(r.now));REQUIRE(r.c.recover(yes,r.now).ok);r.samples(4);REQUIRE(r.c.lease);REQUIRE(r.c.fault.reason=="stalled");REQUIRE(r.c.press(0,-1,80,5,r.now).ok);}
void moving_flag_blocks_arrival(){Rig r;r.c.homeFeedback(yes,r.now);for(auto& s:r.f.samples){s.moving=true;s.speed=0;}r.samples(20);REQUIRE(!r.c.reached);REQUIRE(!r.c.stationary);REQUIRE(r.c.activeMotion());}
void real_stable_completion(){Rig r;r.f.samples[0].position=2000;r.samples(4);REQUIRE(r.c.homeFeedback(yes,r.now).ok);r.samples(3);REQUIRE(!r.c.reached);r.f.samples[0].position=HOME[0];r.samples(2);REQUIRE(!r.c.reached);r.samples(5);REQUIRE(r.c.reached);REQUIRE(r.c.stationary);}
void heartbeat_expiry_hold_once(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);for(int i=0;i<20;++i){r.f.samples[0].position+=3;r.sample();}REQUIRE(r.c.fault.reason=="lease_timeout");REQUIRE(!r.c.lease);REQUIRE(r.c.hold_writes==2);r.samples(20);REQUIRE(r.c.hold_writes==2);}
void shoulder_divergence_fault(){Rig r;r.begin();r.c.press(1,1,80,5,r.now);r.f.samples[1].position+=60;r.sample(50,true);REQUIRE(r.c.fault.reason=="shoulder_divergence");REQUIRE(!r.c.fault.recoverable);}
void absolute_bound_fault(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.f.samples[3].position=4000;r.sample(50,true);REQUIRE(r.c.fault.reason=="absolute_limit");REQUIRE(!r.c.recoverable(r.now));}
void mode_or_eeprom_invalid(){for(int n=0;n<2;++n){Rig r;if(n==0)r.f.samples[5].mode=1;else r.f.samples[2].eeprom_max=0;r.samples(4);REQUIRE(!r.c.begin(yes,r.now).ok);REQUIRE(r.h.writes.empty());}}
void torque_loss_fault(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.f.samples[5].torque=false;r.sample(50,true);REQUIRE(r.c.fault.reason=="torque_lost");}
void reversed_fault(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.f.samples[0].position+=50;r.sample(50,true);r.f.samples[0].position-=40;r.sample(50,true);REQUIRE(r.c.fault.reason=="reversed");}
void repeated_frame_not_stationary_evidence(){Rig r;r.c.homeFeedback(yes,r.now);r.f.samples[0].position=HOME[0];const auto old=r.c.frame;for(int i=0;i<10;++i)r.c.feedback(old,r.now);REQUIRE(!r.c.reached);}
void confirmation_required(){Rig r;Confirm no;REQUIRE(!r.c.begin(no,r.now).ok);REQUIRE(!r.c.homeFeedback(no,r.now).ok);REQUIRE(r.h.writes.empty());}
void target_write_failure_no_retry(){Rig r;r.begin();r.h.write_ok=false;REQUIRE(!r.c.press(0,1,80,5,r.now).ok);const auto n=r.h.writes.size();r.c.end(r.now);r.c.release(r.now);r.samples(30);REQUIRE(r.h.writes.size()==n);REQUIRE(r.c.target_writes==1);REQUIRE(r.c.fault.reason=="target_write_failed");}
void inactive_drift_ignored_during_move(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.f.samples[3].position+=22;for(int n=0;n<10;++n){r.f.samples[0].position+=5;r.sample(50,true);}REQUIRE(!r.c.fault.present);}
void actual_pair_boundary_is_legal(){Rig r;r.f.samples[1].position=949;r.f.samples[2].position=3151;r.samples(4);r.begin();REQUIRE(r.c.press(1,-1,80,5,r.now).ok);REQUIRE(r.h.writes.back().goal[1]==949);REQUIRE(r.h.writes.back().goal[2]==3147);REQUIRE(r.c.limits[2].high==3151);}
void manufacturer_upper_voltage_blocks(){Rig r;r.c.power(true,12700,r.now);REQUIRE(!r.c.begin(yes,r.now).ok);REQUIRE(r.h.writes.empty());}
void new_power_cycle_preserves_fault_and_attempts_once(){Rig r;r.begin();r.c.press(0,1,80,5,r.now);r.samples(40,true);REQUIRE(r.c.fault.reason=="stalled");auto first=r.c.fault;r.c.power(true,0,r.now);r.now+=600;r.c.power(true,0,r.now);r.samples(50);REQUIRE(r.c.startup_attempts==1);REQUIRE(r.c.target_writes==2);REQUIRE(r.c.fault.at==first.at);REQUIRE(r.c.fault.reason==first.reason);r.samples(40);REQUIRE(r.c.target_writes==2);}
void preload_before_torque_enable(){Rig r;for(auto& s:r.f.samples)s.torque=false;r.h.auto_enable=true;r.samples(4);r.c.power(true,0,r.now);r.now+=600;r.c.power(true,0,r.now);for(int i=0;i<60 && r.h.writes.empty();++i)r.sample();REQUIRE(r.h.torque_calls==0);REQUIRE(r.c.state==State::Homing);REQUIRE(r.h.events.size()==1);REQUIRE(r.h.events[0]=="target");REQUIRE(r.h.writes[0].goal==HOME);REQUIRE(r.c.target_writes==1);r.samples(10);REQUIRE(r.c.reached);REQUIRE(r.h.torque_calls==0);}
void mixed_start_torque_blocks(){Rig r;r.f.samples[5].torque=false;r.samples(4);r.c.power(true,0,r.now);r.now+=600;r.c.power(true,0,r.now);r.samples(40);REQUIRE(r.c.target_writes==0);REQUIRE(r.h.torque_calls==0);REQUIRE(r.c.fault.reason=="mixed_torque_start");}
void cold_power_first_qualified_once(){Rig r(Cycle::Consumed);REQUIRE(powerWitness(true,true,0x399f,0)==PowerWitness::ColdStart);r.c.coldPowerWitness(true,true,r.now);r.samples(40);REQUIRE(r.c.startup_attempts==1);REQUIRE(r.c.target_writes==1);r.samples(40);REQUIRE(r.c.target_writes==1);}
void mcu_reset_with_power_not_new_cycle(){REQUIRE(powerWitness(true,true,INA_RUNTIME_CONFIG,INA_CYCLE_MARKER)==PowerWitness::ExistingCycle);Rig r;r.c.coldPowerWitness(false,true,r.now);r.samples(40);REQUIRE(r.c.startup_attempts==0);REQUIRE(r.h.writes.empty());}
void witness_rejects_unknown_or_sensor_reset(){REQUIRE(powerWitness(false,true,INA_POR_CONFIG,0)==PowerWitness::Invalid);REQUIRE(powerWitness(true,false,INA_POR_CONFIG,0)==PowerWitness::Invalid);REQUIRE(powerWitness(true,true,INA_RUNTIME_CONFIG,0x1234)==PowerWitness::Invalid);Rig r;r.c.coldPowerWitness(true,false,r.now);r.samples(40);REQUIRE(r.c.target_writes==0);REQUIRE(!r.c.homeFeedback(yes,r.now).ok);REQUIRE(r.c.fault.reason=="power_witness_unverified");}
void cold_nvs_failure_no_motion(){Rig r;r.h.save_ok=false;r.c.coldPowerWitness(true,true,r.now);r.samples(40);REQUIRE(r.c.target_writes==0);REQUIRE(r.c.fault.reason=="persistence_failed");}
void ina_overflow_does_not_invalidate_voltage(){int mv=0;REQUIRE(inaVoltage(static_cast<uint16_t>((3000<<3)|3),100,mv));REQUIRE(mv==12001);REQUIRE(!inaVoltage(static_cast<uint16_t>(3000<<3),0,mv));}
void profile_and_feedback_expire(){Rig r;REQUIRE(r.c.profileVerified(r.now));REQUIRE(r.c.feedbackValid(r.now));r.now+=300;r.c.tick(r.now);REQUIRE(!r.c.profileVerified(r.now));REQUIRE(!r.c.feedbackValid(r.now));REQUIRE(!r.c.stationary);r.samples(4);r.c.power(true,0,r.now);REQUIRE(!r.c.profileVerified(r.now));REQUIRE(!r.c.feedbackValid(r.now));REQUIRE(!r.c.stationary);}
void idle_fault_not_hidden_by_hold_latch(){Rig r;r.begin();r.f.samples[5].torque=false;r.sample();REQUIRE(r.c.state==State::Fault);REQUIRE(!r.c.lease);REQUIRE(r.c.fault.reason=="torque_lost");}
void lost_preload_packet_never_enables_torque(){Rig r;for(auto& s:r.f.samples){s.torque=false;s.goal_position=1234;}r.h.accept_goals=false;r.samples(4);r.c.power(true,0,r.now);r.now+=600;r.c.power(true,0,r.now);r.samples(50);REQUIRE(r.c.target_writes==1);REQUIRE(r.h.torque_calls==0);REQUIRE(r.c.fault.reason=="goal_acceptance_failed");}
void nvs_format_blocked_page_gc_allowed(){REQUIRE(denyWholeNvsErase(true,0,0x5000,0x5000));REQUIRE(!denyWholeNvsErase(true,0,4096,0x5000));REQUIRE(!denyWholeNvsErase(true,4096,4096,0x5000));REQUIRE(!denyWholeNvsErase(false,0,0x5000,0x5000));}
int main(){
  struct Test{const char* name;void(*run)();};
#define TEST(x) {#x,x}
  Test tests[]={TEST(saved_home_exact),TEST(reset_never_auto_home),TEST(observed_cycle_once),TEST(missing_marker_blocks),TEST(failed_marker_blocks),TEST(startup_brown_transition_not_fault),TEST(unknown_profile_blocks),TEST(eeprom_intersection_and_pair),TEST(full_endpoint_once),TEST(release_single_hold_reuse_session),TEST(repeated_end_no_extra_hold),TEST(stale_feedback_no_invented_hold),TEST(immutable_fault),TEST(stalled_stationary_not_reached),TEST(moving_flag_blocks_arrival),TEST(real_stable_completion),TEST(heartbeat_expiry_hold_once),TEST(shoulder_divergence_fault),TEST(absolute_bound_fault),TEST(mode_or_eeprom_invalid),TEST(torque_loss_fault),TEST(reversed_fault),TEST(repeated_frame_not_stationary_evidence),TEST(confirmation_required),TEST(target_write_failure_no_retry),TEST(inactive_drift_ignored_during_move)};
  Test additional[]={TEST(actual_pair_boundary_is_legal),TEST(manufacturer_upper_voltage_blocks),TEST(new_power_cycle_preserves_fault_and_attempts_once),TEST(preload_before_torque_enable),TEST(mixed_start_torque_blocks),TEST(cold_power_first_qualified_once),TEST(mcu_reset_with_power_not_new_cycle),TEST(witness_rejects_unknown_or_sensor_reset),TEST(cold_nvs_failure_no_motion),TEST(ina_overflow_does_not_invalidate_voltage),TEST(profile_and_feedback_expire),TEST(idle_fault_not_hidden_by_hold_latch),TEST(lost_preload_packet_never_enables_torque),TEST(nvs_format_blocked_page_gc_allowed)};
  int failures=0;for(const auto& t:additional){try{t.run();std::cout<<"PASS "<<t.name<<"\n";}catch(const std::exception& e){++failures;std::cout<<"FAIL "<<t.name<<" "<<e.what()<<"\n";}}
  for(const auto& t:tests){try{t.run();std::cout<<"PASS "<<t.name<<"\n";}catch(const std::exception& e){++failures;std::cout<<"FAIL "<<t.name<<" "<<e.what()<<"\n";}}
  std::cout<<"TOTAL "<<(sizeof(tests)/sizeof(tests[0])+sizeof(additional)/sizeof(additional[0]))<<" FAILED "<<failures<<"\n";return failures?1:0;
}
