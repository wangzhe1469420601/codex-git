// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "controller.h"

namespace roarm_control {
inline bool Controller::startPose(const int goals[COUNT],const int expected[COUNT],int speed,int acceleration){
  if(is("fault"))return false;
  if(!is("ready")||paused||!hold_initialized||!manual_range_enabled||continuous_active||home_active||startup_active||pose_active)
    return reject("pose_requires_verified_idle_full_range_hold");
  if(speed<20||speed>100||acceleration<1||acceleration>10)return reject("invalid_pose_motion_settings");
  if(startup_platform&&!refreshHoldSupply())return reject("pose_supply_unverified");
  if(!refresh()||!healthy(true,true))return fault(reason);
  int span=0;
  for(int i=0;i<COUNT;++i){
    const auto& s=samples[i];int low,high;
    if(uint32_t(bus.now()-s.at)>CONTINUOUS_SAMPLE_MAX_AGE_MS)return reject("pose_feedback_stale");
    if(!manualBounds(i,low,high)||goals[i]<low||goals[i]>high||s.position<low||s.position>high)
      return reject("pose_target_outside_limits");
    if(abs(s.position-expected[i])>2)return reject("pose_start_changed");
    if(s.goal!=target[i]||abs(s.position-target[i])>HOLD_TOLERANCE)return fault("pose_start_not_held");
    span=std::max(span,abs(goals[i]-s.position));
  }
  // Preserve raw independent targets. Validate pair geometry; do not rebase either shoulder.
  if(abs(goals[1]+goals[2]-4096)>24)return reject("pose_shoulder_pair_invalid");
  const uint32_t now=bus.now();
  for(int i=0;i<COUNT;++i){
    target[i]=goals[i];active[i]=true;pose_previous[i]=samples[i].position;
    pose_best[i]=abs(target[i]-samples[i].position);pose_progress_at[i]=now;
  }
  pose_speed=speed;pose_acceleration=acceleration;pose_stable=0;
  pose_contact=pose_started=pose_tick=now;
  pose_deadline=uint32_t(span)*1000U/uint32_t(speed)+10000U;
  pose_active=true;pose_stop_verified=false;pose_reason=reason="pose_tracking";state="moving";
  ++pose_writes;
  if(!bus.goals(active,target,speed,acceleration))return stopPose(bus.error,true);
  if(!refresh()||!healthy(true))return stopPose(reason,true);
  for(int i=0;i<COUNT;++i)if(samples[i].goal!=target[i]||samples[i].goal_speed!=speed||samples[i].acceleration!=acceleration)
    return stopPose("pose_goal_readback_failed",true);
  return true;
}

inline bool Controller::expirePose(){
  if(!pose_active||uint32_t(bus.now()-pose_contact)<CONTINUOUS_WATCHDOG_MS)return false;
  stopPose("pose_watchdog_expired",true);return true;
}

inline bool Controller::poseHeartbeat(){
  if(expirePose())return false;
  if(!pose_active)return !is("fault")&&!strcmp(pose_reason,"pose_arrived");
  pose_contact=bus.now();tickPose();return !is("fault");
}

inline bool Controller::stopPose(const char* why,bool latch){
  if(!pose_active)return !is("fault");
  // Consume ownership before cleanup. A failed measured stop is never repeated.
  pose_active=false;pose_stop_verified=false;pose_reason=why;
  if(!refresh()){state="fault";paused=true;reason="pose_stop_feedback_failed";return false;}
  bool all[COUNT];int measured[COUNT];
  for(int i=0;i<COUNT;++i){
    const auto& s=samples[i];int low,high;
    if(uint32_t(bus.now()-s.at)>CONTINUOUS_SAMPLE_MAX_AGE_MS||s.flags||s.mode||s.torque!=1||
       !manualBounds(i,low,high)||s.position<low||s.position>high){
      state="fault";paused=true;reason="pose_stop_feedback_untrusted";return false;
    }
    all[i]=true;measured[i]=s.position;
  }
  ++pose_stop_writes;
  if(!bus.goals(all,measured,20,5)){state="fault";paused=true;reason="pose_stop_write_unverified";return false;}
  for(int i=0;i<COUNT;++i)target[i]=measured[i];
  int previous[COUNT];for(int i=0;i<COUNT;++i)previous[i]=measured[i];
  int stable_count=0;
  for(int round=0;round<8;++round){
    bus.wait(50);
    if(!refresh()||!healthy(true)){state="fault";paused=true;reason="pose_stop_health_unverified";return false;}
    bool stable_now=true;
    for(int i=0;i<COUNT;++i){
      const auto& s=samples[i];
      if(s.goal!=measured[i]||abs(s.position-measured[i])>HOLD_TOLERANCE||s.moving||abs(s.speed)>2||
         abs(s.position-previous[i])>1)stable_now=false;
      previous[i]=s.position;
    }
    stable_count=stable_now?stable_count+1:0;
    if(stable_count>=3){pose_stop_verified=true;break;}
  }
  if(!pose_stop_verified){state="fault";paused=true;reason="pose_stop_settling_unverified";return false;}
  state=latch?"fault":"ready";paused=latch;reason=why;return !latch;
}

inline void Controller::tickPose(){
  if(expirePose())return;
  if(uint32_t(bus.now()-pose_tick)<50U)return;
  pose_tick=bus.now();
  if(!refresh()||!healthy(true)){stopPose(reason,true);return;}
  bool settled=true;
  for(int i=0;i<COUNT;++i){
    const auto& s=samples[i];int low,high;
    if(uint32_t(bus.now()-s.at)>CONTINUOUS_SAMPLE_MAX_AGE_MS||!manualBounds(i,low,high)||s.position<low||s.position>high){
      stopPose("pose_tracking_envelope",true);return;
    }
    if(s.goal!=target[i]){stopPose("pose_goal_changed",true);return;}
    const int error=abs(s.position-target[i]);
    if(error>HOLD_TOLERANCE||s.moving||abs(s.speed)>2||abs(s.position-pose_previous[i])>1)settled=false;
    pose_previous[i]=s.position;
    if(error+2<=pose_best[i]){pose_best[i]=error;pose_progress_at[i]=bus.now();}
    if(error>HOLD_TOLERANCE&&uint32_t(bus.now()-pose_progress_at[i])>AXIS_STALL_MS){
      stopPose("pose_no_progress",true);return;
    }
  }
  pose_stable=settled?pose_stable+1:0;
  if(pose_stable>=3){pose_active=false;state="ready";paused=false;pose_reason=reason="pose_arrived";return;}
  if(uint32_t(bus.now()-pose_started)>pose_deadline)stopPose("pose_arrival_timeout",true);
}
}
