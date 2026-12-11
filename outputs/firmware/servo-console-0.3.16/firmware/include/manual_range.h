// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "controller.h"

namespace roarm_control {
inline bool Controller::enableManualRange(const int expected[COUNT]){
  if(is("fault"))return false;
  if(!is("ready")||paused||home_active||continuous_active)
    return reject("manual_range_requires_ready_idle");
  if(!refresh())return fault(reason);
  // Report an empty EEPROM/profile intersection explicitly, before general health.
  for(int i=0;i<COUNT;++i){
    int lower,upper;
    if(!manualBounds(i,lower,upper))return reject("manual_range_limits_do_not_intersect");
  }
  if(!healthy(true,true))return fault(reason);
  for(int i=0;i<COUNT;++i){
    const auto& s=samples[i];int lower,upper;manualBounds(i,lower,upper);
    if(uint32_t(bus.now()-s.at)>CONTINUOUS_SAMPLE_MAX_AGE_MS)
      return reject("manual_range_feedback_stale");
    if(expected[i]<0||expected[i]>4095||abs(s.position-expected[i])>2)
      return reject("feedback_changed_review_target_again");
    if(s.goal!=target[i]||abs(s.position-target[i])>HOLD_TOLERANCE)
      return fault("position_or_goal_changed_before_manual_range");
    if(s.position<lower||s.position>upper||s.goal<lower||s.goal>upper)
      return reject("manual_range_pose_outside_bounds");
  }
  manual_range_enabled=true;
  reason="manual_range_enabled";
  return true;
}

inline bool Controller::disableManualRange(){
  if(is("moving")||home_active||continuous_active)return reject("manual_range_requires_idle");
  if(!manual_range_enabled)return true;
  // Revoke permission first. The final audit never writes a servo target or origin.
  manual_range_enabled=false;
  if(is("fault"))return true; // Preserve any pre-existing hardware/motion fault.
  if(!refresh()||!healthy(true,true))return fault(reason);
  for(int i=0;i<COUNT;++i){
    if(samples[i].goal!=target[i])return fault("manual_session_end_goal_changed");
    if(abs(samples[i].position-target[i])>HOLD_TOLERANCE)
      return fault("manual_session_end_position_deviation");
  }
  reason="manual_session_end_verified";
  return true;
}

inline bool Controller::recoverManualHold(const int expected[COUNT]){
  const char* latched=reason;
  auto deny=[this,latched](const char* error){manual_recovery_error=error;reason=latched;return false;};
  auto failed=[this](const char* error){manual_recovery_error=error;return fault(error);};
  manual_recovery_error="none";
  const bool startup_recovery=startupRecoveryAvailable();
  if((!hold_initialized&&!startup_recovery)||!is("fault")||!paused||manual_range_enabled||continuous_active||home_active||
     (!startup_recovery&&strcmp(reason,"manual_session_end_position_deviation")&&strcmp(reason,"position_changed_while_holding")&&strcmp(reason,"observed_envelope_exceeded")))
    return deny("manual_hold_recovery_not_applicable");
  int first[COUNT]={};
  for(int round=0;round<3;++round){
    if(round)bus.wait(150);
    if(startup_recovery){
      const int voltage=startup_platform->powerMillivolts();
      if(voltage<10000||voltage>13000)return deny("startup_supply_out_of_range");
    }
    if(!refresh())return deny(reason);
    if(!healthy(true,true))return deny(reason);
    for(int i=0;i<COUNT;++i){
      const auto& s=samples[i];int lower,upper;
      if(!manualBounds(i,lower,upper)||s.position<lower||s.position>upper||s.goal<lower||s.goal>upper)
        return deny("manual_recovery_pose_outside_bounds");
      if(uint32_t(bus.now()-s.at)>CONTINUOUS_SAMPLE_MAX_AGE_MS)return deny("manual_recovery_feedback_stale");
      if(expected[i]<0||expected[i]>4095||abs(s.position-expected[i])>2)
        return deny("manual_recovery_position_changed");
      if(startup_recovery && abs(s.position-target[i])>HOLD_TOLERANCE)return deny("startup_stop_hold_residual");
      if(s.goal!=target[i])return deny("manual_recovery_goal_changed");
      if(!round)first[i]=s.position;
      else if(abs(s.position-first[i])>2)return deny("manual_recovery_position_unstable");
    }
  }
  rememberManualFault(latched);
  bool all[COUNT];for(int i=0;i<COUNT;++i){all[i]=true;target[i]=samples[i].position;}
  // One reviewed current-position write, retaining torque and every original origin.
  if(!bus.goals(all,target,20))return failed(bus.error);
  HoldSettle settled;
  for(int round=0;round<20;++round){
    bus.wait(150);
    if(!refresh())return failed(reason);
    if(!healthy(true))return failed(reason);
    int p[COUNT],s[COUNT],m[COUNT];
    for(int i=0;i<COUNT;++i){
      int lower,upper;
      if(!manualBounds(i,lower,upper)||samples[i].position<lower||samples[i].position>upper||
         uint32_t(bus.now()-samples[i].at)>CONTINUOUS_SAMPLE_MAX_AGE_MS)
        return failed("manual_recovery_feedback_outside_limits_or_stale");
      if(samples[i].goal!=target[i])return failed("manual_recovery_goal_readback_failed");
      if(abs(samples[i].position-target[i])>8)return failed("manual_recovery_position_changed");
      p[i]=samples[i].position;s[i]=samples[i].speed;m[i]=samples[i].moving;
    }
    if(settled.observe(p,target,s,m,HOLD_TOLERANCE)){
      if(!hold_initialized){
        for(int i=0;i<COUNT;++i)origin[i]=target[i];
        hold_initialized=true;
      }
      state="ready";reason="manual_hold_recovered";paused=false;last_tick=bus.now();return true;
    }
  }
  return failed("manual_recovery_settling_timeout_no_retry");
}
} // namespace roarm_control
