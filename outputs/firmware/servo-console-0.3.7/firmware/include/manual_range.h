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
    if(s.goal!=target[i]||abs(s.position-target[i])>POSITION_TOLERANCE)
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
    if(abs(samples[i].position-target[i])>POSITION_TOLERANCE)
      return fault("manual_session_end_position_deviation");
  }
  reason="manual_session_end_verified";
  return true;
}
} // namespace roarm_control
