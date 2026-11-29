// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "controller.h"

namespace roarm_control {
inline bool Controller::startContinuous(int axis,int direction,int speed,int expected){
  if(is("fault"))return false; // Preserve the actual latched failure for late input.
  if(continuous_active)return reject("continuous_already_active");
  if(!is("ready")||paused||home_active)return reject("hold_required_or_paused");
  if(!manual_range_enabled)return reject("full_range_manual_entry_required");
  if(axis<0||axis>4||(direction!=-1&&direction!=1)||speed<20||speed>CONTINUOUS_MAX_SPEED||
     expected<0||expected>4095)return reject("invalid_continuous_bounds");
  if(!refresh()||!healthy(true,!manual_range_enabled))return fault(reason);
  if(!manual_range_enabled&&!legacyPoseWithinEnvelope())return reject("manual_range_enable_required");
  const int leader=axis==0?0:axis==1?1:axis+1;
  for(int i=0;i<COUNT;++i)if(i==leader||(axis==1&&i==2)){
    if(samples[i].moving||abs(samples[i].speed)>2)return reject("selected_joint_not_stationary");
  }
  if(abs(samples[leader].position-expected)>2)return reject("feedback_changed_review_target_again");
  for(int i=0;i<COUNT;++i){
    if(uint32_t(bus.now()-samples[i].at)>CONTINUOUS_SAMPLE_MAX_AGE_MS)
      return fault("continuous_start_feedback_stale");
    if(samples[i].goal!=target[i]||(!manual_range_enabled&&abs(samples[i].position-target[i])>HOLD_TOLERANCE))
      return fault("position_or_goal_changed_before_continuous");
    if(!withinContinuousBounds(i,samples[i].position)||!withinContinuousBounds(i,target[i]))
      return fault("observed_envelope_exceeded");
    active[i]=false;continuous_sign[i]=0;
    continuous_start[i]=samples[i].position;continuous_progress[i]=0;
  }
  active[leader]=true;continuous_sign[leader]=axis==0?-direction:direction;
  if(axis==1){active[2]=true;continuous_sign[2]=-direction;}
  // One shared travel distance also bounds the shoulder follower. Origins never change.
  continuous_distance=manual_range_enabled?4095:2*MAX_FROM_START;
  for(int i=0;i<COUNT;++i)if(active[i]){
    int low=samples[i].min_position,high=samples[i].max_position;
    if(manual_range_enabled){if(!manualBounds(i,low,high))return fault("manual_range_limits_do_not_intersect");}
    else {if(i>=1&&i<=3){low=std::max(low,MANUAL_LOW[i]);high=std::min(high,MANUAL_HIGH[i]);}
          if(low<origin[i]-MAX_FROM_START)low=origin[i]-MAX_FROM_START;
          if(high>origin[i]+MAX_FROM_START)high=origin[i]+MAX_FROM_START;}
    const int available=continuous_sign[i]>0?high-continuous_start[i]:continuous_start[i]-low;
    if(available<continuous_distance)continuous_distance=available;
  }
  if(continuous_distance==0){clearContinuous("continuous_boundary");reason=continuous_reason;return true;}
  continuous_active=true;continuous_axis=axis;continuous_direction=direction;
  continuous_speed=speed;continuous_boundary_stable=0;
  continuous_contact=continuous_started=continuous_tick=bus.now();
  for(int i=0;i<COUNT;++i)continuous_progress_at[i]=bus.now();
  continuous_reason=reason="continuous_running";state="moving";
  for(int i=0;i<COUNT;++i)if(active[i])target[i]=continuous_start[i]+continuous_sign[i]*continuous_distance;
  if(!bus.goals(active,target,continuous_speed))return continuousFault(bus.error,false);
  if(!refresh())return continuousFault(reason,false);
  if(!healthy(true))return continuousFault(reason,true);
  for(int i=0;i<COUNT;++i)if(active[i]&&(samples[i].goal!=target[i]||
      samples[i].goal_speed!=continuous_speed||samples[i].acceleration!=5))
    return continuousFault("continuous_goal_readback_failed",true);
  expireContinuous();
  return !is("fault");
}

inline bool Controller::expireContinuous(){
  if(!continuous_active||uint32_t(bus.now()-continuous_contact)<CONTINUOUS_WATCHDOG_MS)return false;
  stopContinuous("continuous_watchdog");return true;
}

inline bool Controller::continuousHeartbeat(){
  // A late heartbeat can stop an expired operation, but can never renew it.
  if(expireContinuous())return false;
  if(!continuous_active)return is("fault")?false:reject("continuous_not_active");
  continuous_contact=bus.now();return true;
}

inline bool Controller::stopContinuous(const char* why){
  if(!continuous_active)return true; // Idempotent: no read, write, or fault clearing.
  // Clear the operation before any I/O. A failed stop is never retried by tick or heartbeat.
  clearContinuous(why);
  // Read the selected servo(s) last, keeping their measured stop positions fresh.
  valid=false;
  for(int pass=0;pass<2;++pass)for(int i=0;i<COUNT;++i)if(active[i]==bool(pass)){
    if(!bus.read(i,samples[i])){
      continuous_reason="continuous_stop_feedback_failed";return fault(bus.error);
    }
  }
  valid=true;
  // A known health/alignment fault must remain latched, but need not prevent
  // replacing a pending motion goal with a trustworthy measured stop target.
  const char* health_fault=healthy(true)?nullptr:reason;
  for(int i=0;i<COUNT;++i)if(active[i]){
    const auto& s=samples[i];
    if(uint32_t(bus.now()-s.at)>CONTINUOUS_SAMPLE_MAX_AGE_MS){
      continuous_reason="continuous_stop_feedback_stale";return fault(continuous_reason);
    }
    if(s.flags||s.mode!=0||s.torque!=1||s.min_position<0||s.max_position>4095||s.min_position>=s.max_position){
      continuous_reason="continuous_stop_feedback_failed";return fault(health_fault?health_fault:continuous_reason);
    }
    if(!inLimits(i,samples[i].position)||!withinContinuousBounds(i,samples[i].position)){
      continuous_reason="continuous_stop_outside_envelope";return fault(continuous_reason);
    }
    target[i]=samples[i].position;
  }
  // Replace only the selected measured goals, in one sync write (both shoulders together).
  // No torque register, origin, home target, EEPROM, or PID change.
  if(!bus.goals(active,target,20)){continuous_reason="continuous_stop_write_failed";return fault(bus.error);}
  if(!refresh()){continuous_reason="continuous_stop_readback_failed";return fault(reason);}
  if(!healthy(true)&&!health_fault)health_fault=reason;
  for(int i=0;i<COUNT;++i)if(active[i]&&samples[i].goal!=target[i]){
    continuous_reason="continuous_stop_goal_readback_failed";return fault(continuous_reason);
  }
  if(health_fault){continuous_reason=health_fault;return fault(health_fault);}
  state="ready";paused=false;reason=why;last_tick=bus.now();return true;
}

inline bool Controller::continuousFault(const char* why,bool stop_measured){
  if(stop_measured&&!stopContinuous(why))return false;
  clearContinuous(why);return fault(why);
}

inline void Controller::tickContinuous(){
  if(expireContinuous())return;
  if(uint32_t(bus.now()-continuous_tick)<CONTINUOUS_TICK_MS)return;
  continuous_tick=bus.now();
  if(!refresh()){continuousFault(reason,false);return;}
  if(!healthy(true)){continuousFault(reason,true);return;}
  // A bus read may consume the remainder of the lease. Do not advance after expiry.
  if(expireContinuous())return;
  bool boundary_arrived=true;
  for(int i=0;i<COUNT;++i){
    if(!withinContinuousBounds(i,samples[i].position)){continuousFault("observed_envelope_exceeded",false);return;}
    if(samples[i].goal!=target[i]){continuousFault("continuous_goal_changed",true);return;}
    if(!active[i]){
      if(!manual_range_enabled&&abs(samples[i].position-target[i])>HOLD_TOLERANCE){continuousFault("inactive_joint_moved",true);return;}
      continue;
    }
    if(!inLimits(i,target[i])||!withinContinuousBounds(i,target[i])){
      continuousFault("continuous_target_outside_bounds",true);return;
    }
    if(samples[i].goal_speed!=continuous_speed||samples[i].acceleration!=5){
      continuousFault("continuous_trajectory_changed",true);return;
    }
    const int progress=continuous_sign[i]*(samples[i].position-continuous_start[i]);
    if(progress < continuous_progress[i]-POSITION_TOLERANCE){continuousFault("continuous_wrong_direction",true);return;}
    if(progress>=continuous_progress[i]+2){continuous_progress[i]=progress;continuous_progress_at[i]=bus.now();}
    // Require real travel on each selected servo; a stationary arm within 4 ticks
    // of a nearby boundary must not be called successful.
    if(progress<=0||abs(samples[i].position-target[i])>HOLD_TOLERANCE||samples[i].moving||abs(samples[i].speed)>2)
      boundary_arrived=false;
    if(target[i]!=samples[i].position&&uint32_t(bus.now()-continuous_progress_at[i])>=1000){
      continuousFault("continuous_stall_no_retry",true);return;
    }
  }
  continuous_boundary_stable=boundary_arrived?continuous_boundary_stable+1:0;
  if(continuous_boundary_stable>=3){stopContinuous("continuous_boundary");return;}
  const uint32_t timeout=5000U+uint32_t(continuous_distance)*3000U/unsigned(continuous_speed);
  if(uint32_t(bus.now()-continuous_started)>=timeout){
    continuousFault("continuous_arrival_timeout_no_retry",true);return;
  }
  // The complete legal endpoint was sent once at press start. Ticks and
  // heartbeats only monitor feedback and permission; they never roll goals.

}
} // namespace roarm_control
