// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "control_bus.h"
#include "hold_settle.h"
#include "home_route.h"
#include "startup_types.h"
#include "joint_limits.h"
#include <string.h>
#include <algorithm>

namespace roarm_control {
constexpr int MAX_STEP=10, MAX_FROM_START=32, POSITION_TOLERANCE=4;
constexpr int HOLD_TOLERANCE=8; // Largest observed settled residual (6 ticks), plus 2 ticks margin.
constexpr int GROUP_NEAR_TICKS=24, GROUP_PROGRESS_TICKS=4;
constexpr uint32_t AXIS_STALL_MS=2500, NEAR_STALL_MAX_MS=8000;
constexpr uint32_t CONTINUOUS_WATCHDOG_MS=500,CONTINUOUS_TICK_MS=20;
constexpr uint32_t CONTINUOUS_SAMPLE_MAX_AGE_MS=100;
constexpr int CONTINUOUS_MAX_SPEED=100;
class Controller {
 public:
  ControlBus& bus;
  Sample samples[COUNT];
  bool valid=false,paused=true;
  const char* state="waiting_power";
  const char* reason="waiting_for_six_servos";
  int origin[COUNT]={},target[COUNT]={};
  uint32_t token=1;
  HomeRoute home;
  bool home_active=false;
  bool continuous_active=false;
  bool pose_active=false,pose_stop_verified=false;
  const char* pose_reason="inactive";
  uint32_t pose_writes=0,pose_stop_writes=0;
  bool startPose(const int goals[COUNT],const int expected[COUNT],int speed,int acceleration);
  bool poseHeartbeat();
  bool stopPose(const char* why="pose_stopped",bool latch=false);
  bool expirePose();
  bool manual_range_enabled=false;
  struct ManualFault {
    const char* reason=nullptr;uint32_t at=0;
    int origins[COUNT]={},goals[COUNT]={},positions[COUNT]={};
  } manual_fault;
  void rememberManualFault(const char* why){
    if(manual_fault.reason||!valid)return;
    if(strcmp(why,"observed_envelope_exceeded")&&strcmp(why,"position_changed_while_holding")&&
       strcmp(why,"manual_session_end_position_deviation"))return;
    manual_fault.reason=why;manual_fault.at=bus.now();
    for(int i=0;i<COUNT;++i){manual_fault.origins[i]=origin[i];manual_fault.goals[i]=target[i];manual_fault.positions[i]=samples[i].position;}
  }
  int continuous_axis=-1,continuous_direction=0;
  const char* continuous_reason="inactive";
  explicit Controller(ControlBus& b):bus(b){}
  StartupPlatform* startup_platform=nullptr;
  bool startup_active=false;
  bool startup_stop_pending=false,startup_stop_verified=false;
  const char* startup_phase="unconfigured";
  const char* startup_failure="none";
  const char* startup_trigger="power_cycle";
  uint32_t saved_home_request_id=0;
  struct PreviousFailure {
    bool valid=false,sample_valid=false,has_start=false,has_progress=false;
    const char* trigger=nullptr;const char* reason=nullptr;const char* phase=nullptr;const char* health_check=nullptr;
    Sample sample{};int axis=-1,position=-1,power_mv=-1,start[COUNT]={},best[COUNT]={};
    int32_t motion_ms=-1,axis_age_ms=-1,group_age_ms=-1;
  } previous_failure;
  bool startup_bus_ready=false;
  uint32_t startup_bus_last_byte=0,startup_bus_settle_ms=0,startup_bus_discarded=0;
  uint32_t startup_attempts=0,startup_target_writes=0,startup_stop_writes=0;
  int startup_voltage_mv=-1;
  int startup_start[COUNT]={},startup_progress_position[COUNT]={};
  bool startup_has_start=false,startup_has_progress=false;
  const char* failure_phase=nullptr;
  const char* failure_health_check=nullptr;
  Sample failure_sample{};
  bool failure_sample_valid=false;
  int failure_axis=-1,failure_position=-1;
  int failure_power_mv=-1;
  int32_t failure_motion_ms=-1,failure_axis_age_ms=-1,failure_group_age_ms=-1;
  bool holdInitialized()const{return hold_initialized;}
  bool startupRecoveryAvailable()const{
    return startup_platform && is("fault") && paused && !startup_active && !startup_stop_pending &&
           startup_stop_verified && startup_stop_writes==1 && !strcmp(startup_phase,"fault") &&
           !strcmp(reason,startup_failure) && startup_voltage_mv>=10000 && startup_voltage_mv<=13000;
  }
  bool startupPowerOffVerified()const{return startup_low_qualified;}
  bool startupPowerQualified()const{
    return startup_high_qualified && startup_voltage_mv>=10000 && startup_voltage_mv<=13000 &&
           uint32_t(bus.now()-startup_power_tick)<=200U;
  }
  bool startupSupplyRecoveryAvailable()const{
    return startup_platform && is("fault") && paused && !hold_initialized && !startup_active &&
      !startup_stop_pending && startup_stop_verified && !startup_wrote && !home_active &&
      !continuous_active && !manual_range_enabled && bus.writes==0 && startup_attempts==0 &&
      startup_target_writes==0 && startup_stop_writes==0 && failure_phase &&
      !strcmp(failure_phase,"waiting_power") && !strcmp(startup_phase,"fault") &&
      !strcmp(startup_failure,"startup_supply_out_of_range") && !strcmp(reason,startup_failure) &&
      failure_power_mv>13000 && startupPowerQualified();
  }
  void configureStartup(StartupPlatform& platform){
    startup_platform=&platform;startup_armed=false;
    startup_phase="waiting_power";state="waiting_power";paused=true;
  }
  bool cancelStartup();
  bool requestSavedHome(const int expected[COUNT],uint32_t request_id);
  bool startContinuous(int axis,int direction,int speed,int expected);
  bool continuousHeartbeat();
  bool stopContinuous(const char* why="continuous_stopped");
  bool expireContinuous();
  bool enableManualRange(const int expected[COUNT]);
  bool disableManualRange();
  bool recoverManualHold(const int expected[COUNT]);
  const char* manual_recovery_error="none";
  bool manualBounds(int index,int& lower,int& upper)const{
    const auto& s=samples[index];
    lower=s.min_position>MANUAL_LOW[index]?s.min_position:MANUAL_LOW[index];
    upper=s.max_position<MANUAL_HIGH[index]?s.max_position:MANUAL_HIGH[index];
    return s.min_position>=0&&s.max_position<=4095&&s.min_position<s.max_position&&lower<=upper;
  }
  bool refresh(){
    valid=false;feedback_axis=-1;last_health_check=nullptr;
    for(int i=0;i<COUNT;++i)if(!bus.read(i,samples[i])){feedback_axis=i;reason=bus.error;return false;}
    valid=true;return true;
  }
  const char* healthCheck(int i,bool require_torque){
    const auto& s=samples[i];
    if(s.flags)return "status_error_bits";
    if(s.mode!=0)return "mode";
    if(s.voltage<100)return "voltage_low";
    if(s.voltage>130)return "voltage_high";
    if(s.temperature>=65)return "temperature_high";
    if(s.torque_limit<1 || s.torque_limit>1000)return "torque_limit";
    if(s.torque>1)return "torque_value";
    if(s.min_position<0 || s.max_position>4095 || s.min_position>=s.max_position)return "limit_registers";
    if(s.position<s.min_position || s.position>s.max_position)return "position_eeprom_limits";
    if(!inLimits(i,s.position))return "position_joint_limits";
    if(require_torque && s.torque!=1)return "torque_required";
    return nullptr;
  }
  bool healthy(bool require_torque,bool still=false){
    for(int i=0;i<COUNT;++i){
      const auto& s=samples[i];
      last_health_check=healthCheck(i,require_torque);
      if(last_health_check){
        feedback_axis=i;reason="servo_health_or_torque_check_failed";return false;
      }
      if(still&&(s.moving||abs(s.speed)>2)){feedback_axis=i;reason="servos_not_stationary";return false;}
    }
    if(abs(samples[1].position+samples[2].position-4096)>24){reason="shoulder_pair_alignment_unverified";return false;}
    return true;
  }
  bool hold(){
    if(is("fault"))return reject("explicit_fault_recovery_required");
    if(startup_platform&&!startupPowerQualified())return reject("explicit_hold_supply_unverified");
    const bool supply_fault=startup_platform && !strcmp(startup_failure,"startup_supply_out_of_range") && !hold_initialized;
    if(supply_fault && !startupSupplyRecoveryAvailable())return reject("startup_supply_recovery_unverified");
    if(startup_platform && is("fault") && !hold_initialized &&
       !strcmp(startup_failure,"startup_power_sensor_unavailable"))return reject("startup_supply_recovery_unverified");
    if(startup_stop_pending || (startup_platform && is("fault") && startup_wrote))
      return reject("explicit_verified_startup_recovery_required");
    if(manual_range_enabled)return reject("manual_range_requires_continuous_only");
    if(is("moving")||home_active){reason="finish_small_step_before_hold";return false;}
    if(hold_initialized&&!legacyPoseWithinEnvelope())return reject("manual_range_enable_required");
    paused=true;
    if(!refresh()||!healthy(false,true))return fault(reason);
    if(supply_fault && !verifySupplyRecoverySample())return fault("startup_supply_recovery_unverified");
    if(hold_initialized&&!legacyPoseWithinEnvelope())return reject("manual_range_enable_required");
    int first[COUNT];for(int i=0;i<COUNT;++i)first[i]=samples[i].position;
    for(int round=0;round<2;++round){
      bus.wait(150);
      if(!refresh()||!healthy(false,true))return fault(reason);
      if(supply_fault && !verifySupplyRecoverySample())return fault("startup_supply_recovery_unverified");
      for(int i=0;i<COUNT;++i)if(abs(samples[i].position-first[i])>2)return fault("position_unstable_before_hold");
    }
    bool all[COUNT];for(int i=0;i<COUNT;++i){all[i]=true;target[i]=samples[i].position;}
    if(supply_fault && !refreshHoldSupply())return fault("startup_supply_recovery_unverified");
    // First replace every stale target, then verify, only then enable torque.
    if(!bus.goals(all,target,20))return fault(bus.error);
    // A powered servo can briefly set its moving flag on a new goal.
    // Verify health and goal identity here; final stillness is checked below.
    if(!refresh()||!healthy(false))return fault(reason);
    if(supply_fault && !refreshHoldSupply())return fault("startup_supply_recovery_unverified");
    for(int i=0;i<COUNT;++i)
      if(samples[i].goal!=target[i]||abs(samples[i].position-target[i])>4)return fault("hold_goal_readback_failed");
    if(!bus.torque(all,true))return fault(bus.error);
    HoldSettle settled;bool arrived=false;
    for(int round=0;round<20;++round){
      bus.wait(150);
      if(!refresh()||!healthy(true))return fault(reason);
      if(supply_fault && !refreshHoldSupply())return fault("startup_supply_recovery_unverified");
      int p[COUNT],s[COUNT],m[COUNT];
      for(int i=0;i<COUNT;++i){
        if(samples[i].goal!=target[i]||abs(samples[i].position-target[i])>8)return fault("hold_position_changed");
        p[i]=samples[i].position;s[i]=samples[i].speed;m[i]=samples[i].moving;
      }
      if(settled.observe(p,target,s,m)){arrived=true;break;}
    }
    if(!arrived)return fault("hold_settling_timeout_no_retry");
    for(int i=0;i<COUNT;++i)origin[i]=target[i];
    hold_initialized=true;
    state="ready";reason="current_position_hold_verified";paused=false;last_tick=bus.now();
    return true;
  }
  bool move(int axis,int delta,int speed,int expected,bool home_step=false){
    if(manual_range_enabled)return reject("manual_range_requires_continuous_only");
    if(home_active&&!home_step)return reject("reviewed_home_in_progress");
    if(!is("ready")||paused)return reject("hold_required_or_paused");
    if(axis<0||axis>4||(delta==0&&!home_step)||abs(delta)>MAX_STEP||speed<20||speed>100)return reject("invalid_move_bounds");
    if(!refresh()||!healthy(true,true))return fault(reason);
    if(!home_step&&!legacyPoseWithinEnvelope())return reject("manual_range_enable_required");
    const int leader=axis==0?0:axis==1?1:axis==2?3:axis==3?4:5;
    if(abs(samples[leader].position-expected)>2)return reject("feedback_changed_review_target_again");
    for(int i=0;i<COUNT;++i){active[i]=false;target[i]=samples[i].position;}
    active[leader]=true;target[leader]+=axis==0?-delta:delta;
    if(axis==1){active[2]=true;target[2]-=delta;}
    for(int i=0;i<COUNT;++i)if(active[i]){
      if(!inLimits(i,target[i])||!withinEnvelope(i,target[i],0))
        return reject("commissioning_envelope_exceeded");
    }
    if(!bus.goals(active,target,speed))return fault(bus.error);
    if(!refresh()||!healthy(true))return fault(reason);
    for(int i=0;i<COUNT;++i)if(active[i]&&samples[i].goal!=target[i])return fault("move_goal_readback_failed");
    state="moving";reason="waiting_for_feedback";stable=0;move_start=bus.now();last_tick=0;
    for(int i=0;i<COUNT;++i)last_position[i]=samples[i].position;
    return true;
  }
  bool beginHome(const int expected[COUNT]){
    if(manual_range_enabled)return reject("manual_range_requires_continuous_only");
    if(!is("ready")||paused||home_active)return reject("verified_hold_required_before_home");
    if(!refresh()||!healthy(true,true))return fault(reason);
    if(!legacyPoseWithinEnvelope())return reject("manual_range_enable_required");
    int p[COUNT],g[COUNT];
    for(int i=0;i<COUNT;++i){
      if(abs(samples[i].position-expected[i])>2)return reject("home_start_changed");
      p[i]=samples[i].position;g[i]=samples[i].goal;
    }
    if(!home.begin(p,g))return reject("home_route_outside_reviewed_bounds");
    home_active=true;home_started=home_contact=bus.now();home_axis=-1;
    reason="reviewed_home_started";last_tick=bus.now();return true;
  }
  void homeHeartbeat(){if(home_active)home_contact=bus.now();}
  bool pause(){
    if(pose_active)return stopPose("pose_stopped",false);
    if(startup_platform&&(startup_active||is("waiting_power")))return cancelStartup();
    if(continuous_active){
      const bool stopped=stopContinuous("continuous_paused");paused=true;return stopped;
    }
    paused=true;
    if(is("fault")&&strcmp(continuous_reason,"inactive")!=0)return true;
    // At most one bounded step exists; it finishes under feedback supervision.
    // No queued trajectory, torque release, return or new target is sent.
    reason=is("moving")?"pause_after_current_small_step":"paused_torque_unchanged";
    return true;
  }
  bool torqueLimits(const int values[5]){
    if(manual_range_enabled)return reject("manual_range_requires_continuous_only");
    if(home_active)return reject("reviewed_home_in_progress");
    if(!is("ready")||paused)return reject("hold_required_before_limit_change");
    if(!refresh()||!healthy(true,true))return fault(reason);
    int six[COUNT]={values[0],values[1],values[1],values[2],values[3],values[4]};
    if(!bus.limits(six))return fault(bus.error);
    if(!refresh()||!healthy(true,true))return fault(reason);
    for(int i=0;i<COUNT;++i)
      if(samples[i].torque_limit!=six[i]||abs(samples[i].position-target[i])>POSITION_TOLERANCE)
        return fault("torque_limit_readback_or_position_failed");
    reason="torque_limits_verified";return true;
  }
  bool emergencyRelease(){
    pose_active=false;pose_reason="emergency_torque_release";
    if(startup_platform){startup_active=false;startup_stop_pending=false;startup_attempted=true;startup_armed=false;startup_phase="emergency_released";}
    home_active=false;
    clearContinuous("emergency_torque_release");
    paused=true;state="fault";
    bool all[COUNT];for(int i=0;i<COUNT;++i)all[i]=true;
    if(!bus.torque(all,false))return fault(bus.error);
    if(!refresh())return fault(reason);
    for(int i=0;i<COUNT;++i)if(samples[i].torque!=0)return fault("emergency_release_readback_failed");
    state="released";reason="emergency_torque_released";return true;
  }
  bool release(int axis){
    if(home_active)return reject("pause_home_before_release");
    if(axis<0||axis>4||is("moving"))return reject("invalid_release_state");
    if(!refresh())return fault(reason);
    bool selected[COUNT]={};
    selected[axis==0?0:axis==1?1:axis==2?3:axis==3?4:5]=true;
    if(axis==1)selected[2]=true;
    if(!bus.torque(selected,false))return fault(bus.error);
    if(!refresh())return fault(reason);
    for(int i=0;i<COUNT;++i)if(selected[i]&&samples[i].torque!=0)return fault("release_readback_failed");
    state="released";paused=true;reason="explicit_release_verified";return true;
  }
  void tick(){
    if(startup_platform){
      tickStartupPower();
      if(startup_stop_pending){tickStartupStop();return;}
      if(startup_active){tickStartupHome();return;}
      if(is("waiting_power"))return;
    }
    if(pose_active){tickPose();return;}
    if(continuous_active){tickContinuous();return;}
    if(uint32_t(bus.now()-last_tick)<(is("moving")?80U:500U))return;
    last_tick=bus.now();
    if(is("waiting_power")){
      if(!refresh())return; // Read-only discovery until all six answer.
      hold();return;        // One write attempt; any failure latches.
    }
    if(!is("moving")&&!is("ready"))return;
    if(!refresh()||!healthy(true)){fault(reason);return;}
    if(home_active){
      if(uint32_t(bus.now()-home_contact)>2000)paused=true;
      for(int i=0;i<COUNT;++i)if(!withinEnvelope(i,samples[i].position,4)){
        fault("observed_home_envelope_exceeded");return;
      }
      if(samples[4].goal!=home.finish[4]||samples[5].goal!=home.finish[5]){
        fault("tool_goal_changed_during_home");return;
      }
      if(uint32_t(bus.now()-home_started)>180000){fault("home_timeout_no_retry");return;}
    }
    if(!is("moving")){
      // Whole-arm positional audit belongs to manual session entry/exit.
      for(int i=0;i<COUNT;++i)if(!manual_range_enabled&&abs(samples[i].position-target[i])>HOLD_TOLERANCE){
        fault("position_changed_while_holding");return;
      }
      if(home_active){
        if(paused){home_active=false;state="fault";reason="home_paused_review_required";return;}
        int p[COUNT],g[COUNT];for(int i=0;i<COUNT;++i){p[i]=samples[i].position;g[i]=samples[i].goal;}
        int axis=home.nextAxis(p,g);
        if(axis<0){
          home_active=false;for(int i=0;i<COUNT;++i)origin[i]=target[i];
          reason="reviewed_home_verified";return;
        }
        if(home.segments>=120){fault("home_segment_limit_no_retry");return;}
        const int leader=axis==0?0:axis==1?1:3;
        int delta;if(!home.delta(axis,p[leader],delta)){fault("home_step_invalid");return;}
        home_axis=axis;home_previous=p[leader];++home.segments;
        if(!move(axis,delta,20,p[leader],true)){fault(reason);return;}
      }
      return;
    }
    bool settled=true;
    for(int i=0;i<COUNT;++i){
      if(!withinEnvelope(i,samples[i].position,POSITION_TOLERANCE)){fault("observed_envelope_exceeded");return;}
      if(!active[i]){
        if(abs(samples[i].position-target[i])>POSITION_TOLERANCE){fault("inactive_joint_moved");return;}
        continue;
      }
      if(abs(samples[i].position-target[i])>POSITION_TOLERANCE||samples[i].moving||
         abs(samples[i].speed)>2||abs(samples[i].position-last_position[i])>1)settled=false;
      last_position[i]=samples[i].position;
    }
    stable=settled?stable+1:0;
    if(stable>=3){
      if(home_active&&home_axis>=0){
        const int lead=home_axis==0?0:home_axis==1?1:3;
        if(abs(samples[lead].position-2048)>=abs(home_previous-2048)&&
           !(samples[lead].goal==2048&&abs(samples[lead].position-2048)<=4)){
          fault("home_step_no_progress");return;
        }
      }
      state="ready";reason=paused?"paused_torque_unchanged":"small_step_arrived";return;
    }
    if(uint32_t(bus.now()-move_start)>5000)fault("arrival_timeout_no_retry");
  }
  bool is(const char* value)const{return strcmp(state,value)==0;}
 private:
  uint32_t pose_contact=0,pose_started=0,pose_tick=0,pose_deadline=0;
  uint32_t pose_progress_at[COUNT]={};
  int pose_previous[COUNT]={},pose_best[COUNT]={},pose_speed=0,pose_acceleration=0,pose_stable=0;
  void tickPose();
  const char* last_health_check=nullptr;
  bool startup_armed=false,startup_attempted=false,startup_low=false,startup_low_qualified=false;
  bool startup_saw_low=false,startup_needs_boot_signature=false;
  bool startup_high=false,startup_high_qualified=false,startup_wrote=false;
  uint32_t startup_power_tick=0,startup_low_at=0,startup_high_at=0,startup_tick=0;
  uint32_t startup_started=0,startup_phase_at=0,startup_progress_at[COUNT]={};
  uint32_t startup_stop_at=0,startup_stop_tick=0;
  int startup_stop_stable=0,startup_stop_last[COUNT]={};
  int startup_reverse_samples[COUNT]={},startup_stable=0,feedback_axis=-1;
  int startup_span=0,startup_stage=0;
  int startup_group_best=0;
  bool startup_group_advanced=false;
  uint32_t startup_group_progress_at=0;
  void tickStartupPower();
  void tickStartupHome();
  void tickStartupStop();
  bool startupFail(const char* why,bool measured_stop,int axis=-1);
  bool startupPoseValid();
  bool refreshHoldSupply(){
    startup_voltage_mv=startup_platform->powerMillivolts();startup_power_tick=bus.now();
    if(startup_voltage_mv<10000 || startup_voltage_mv>13000){
      startup_high=startup_high_qualified=false;return false;
    }
    return startup_high_qualified;
  }
  bool verifySupplyRecoverySample(){
    if(!refreshHoldSupply() || !startupPoseValid())return false;
    for(int i=0;i<COUNT;++i)if(samples[i].torque || samples[i].goal || origin[i] || target[i])return false;
    return true;
  }
  bool hold_initialized=false;
  bool active[COUNT]={};int stable=0,last_position[COUNT]={};
  uint32_t last_tick=0,move_start=0;
  uint32_t home_started=0,home_contact=0;int home_axis=-1,home_previous=0;
  int continuous_speed=0,continuous_distance=0,continuous_start[COUNT]={};
  int continuous_sign[COUNT]={},continuous_progress[COUNT]={};
  uint32_t continuous_contact=0,continuous_started=0,continuous_tick=0;
  uint32_t continuous_progress_at[COUNT]={};
  int continuous_boundary_stable=0;
  void tickContinuous();
  void issueSavedTarget(uint32_t now);
  void clearContinuous(const char* why){
    continuous_active=false;continuous_axis=-1;continuous_direction=0;continuous_reason=why;
  }
  bool continuousFault(const char* why,bool stop_measured);
  bool legacyPoseWithinEnvelope()const{
    for(int i=0;i<COUNT;++i)if(abs(samples[i].position-origin[i])>MAX_FROM_START||
      abs(target[i]-origin[i])>MAX_FROM_START)return false;
    return true;
  }
  bool withinContinuousBounds(int index,int value){
    if(!manual_range_enabled)return withinEnvelope(index,value,0);
    int lower,upper;return manualBounds(index,lower,upper)&&value>=lower&&value<=upper;
  }
  bool withinEnvelope(int index,int value,int tolerance){
    return home_active?home.contains(index,value,index==2&&tolerance==0?4:tolerance):abs(value-origin[index])<=MAX_FROM_START+tolerance;
  }
  bool inLimits(int index,int position){
    if(position<samples[index].min_position||position>samples[index].max_position)return false;
    if(index>=1&&index<=3&&(position<MANUAL_LOW[index]||position>MANUAL_HIGH[index]))return false;
    return position>=0&&position<=4095;
  }
  bool reject(const char* why){if(!is("fault"))reason=why;return false;}
  bool fault(const char* why){
    rememberManualFault(why);
    if(startup_active)return startupFail(why,true);
    if(pose_active)return stopPose(why,true);
    if(continuous_active)clearContinuous(why);
    home_active=false;state="fault";paused=true;reason=why;return false;
  }
};
}
#include "continuous_control.h"
#include "manual_range.h"
#include "startup_home.h"

#include "pose_control.h"
