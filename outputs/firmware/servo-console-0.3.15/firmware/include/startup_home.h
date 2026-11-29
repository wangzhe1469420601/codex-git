// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
namespace roarm_control {
inline bool Controller::requestSavedHome(const int expected[COUNT],uint32_t request_id){
  if(!startup_platform||!is("ready")||paused||!hold_initialized||startup_active||startup_stop_pending||
     home_active||continuous_active||manual_range_enabled)return reject("saved_home_requires_verified_idle_hold");
  if(saved_home_request_id==UINT32_MAX||request_id!=saved_home_request_id+1)
    return reject("saved_home_duplicate_or_out_of_order");
  startup_voltage_mv=startup_platform->powerMillivolts();
  if(startup_voltage_mv<10000||startup_voltage_mv>13000)return reject("saved_home_supply_unverified");
  if(!refresh()||!healthy(true,true)||!startupPoseValid())return fault(reason);
  for(int i=0;i<COUNT;++i){
    if(abs(samples[i].position-expected[i])>2)return reject("feedback_changed_review_target_again");
    if(samples[i].goal!=target[i]||abs(samples[i].position-target[i])>HOLD_TOLERANCE)
      return fault("position_changed_while_holding");
  }
  // Preserve the first earlier failure before a separately confirmed operation.
  if(failure_phase&&!previous_failure.valid){
    auto& p=previous_failure;p.valid=true;p.trigger=startup_trigger;p.reason=startup_failure;
    p.phase=failure_phase;p.power_mv=failure_power_mv;p.health_check=failure_health_check;p.sample=failure_sample;
    p.sample_valid=failure_sample_valid;p.axis=failure_axis;p.position=failure_position;
    p.motion_ms=failure_motion_ms;p.axis_age_ms=failure_axis_age_ms;p.group_age_ms=failure_group_age_ms;
    p.has_start=startup_has_start;p.has_progress=startup_has_progress;
    for(int i=0;i<COUNT;++i){p.start[i]=startup_start[i];p.best[i]=startup_progress_position[i];}
  }
  saved_home_request_id=request_id;startup_trigger="requested";
  startup_attempted=true;startup_armed=false;startup_active=true;
  startup_stage=5;startup_stable=0;startup_wrote=false;startup_needs_boot_signature=false;
  startup_target_writes=startup_stop_writes=0;startup_stop_pending=startup_stop_verified=false;
  failure_phase=failure_health_check=nullptr;failure_sample_valid=false;
  failure_axis=failure_position=-1;failure_motion_ms=failure_axis_age_ms=failure_group_age_ms=-1;
  startup_has_start=true;startup_has_progress=false;
  for(int i=0;i<COUNT;++i){startup_start[i]=samples[i].position;startup_reverse_samples[i]=0;}
  startup_started=startup_phase_at=startup_tick=bus.now();
  startup_bus_ready=true;startup_bus_settle_ms=startup_bus_discarded=0;
  startup_phase="checking_pose";startup_failure="none";state="moving";paused=false;
  reason="requested_saved_home_checking_pose";clearContinuous("inactive");return true;
}
inline void Controller::issueSavedTarget(uint32_t now){
  const auto& profile=startup_platform->profile();
  startup_span=0;startup_has_progress=true;
  bool all[COUNT];
  for(int i=0;i<COUNT;++i){
    all[i]=true;startup_start[i]=samples[i].position;
    startup_progress_position[i]=samples[i].position;startup_progress_at[i]=now;
    startup_span=std::max(startup_span,abs(profile.positions[i]-startup_start[i]));
    target[i]=profile.positions[i];
  }
  startup_group_best=startup_span;startup_group_advanced=false;
  startup_wrote=true;++startup_target_writes;
  if(!bus.goals(all,target,STARTUP_SPEED)){startupFail(bus.error,false);return;}
  startup_stage=4;startup_stable=0;startup_phase="moving_to_saved_pose";
  startup_phase_at=now;reason="startup_home_running";
}
inline bool Controller::startupFail(const char* why,bool measured_stop,int axis){
  if(!failure_phase){
    failure_phase=startup_phase;
    failure_power_mv=startup_voltage_mv;
    if(!strcmp(startup_phase,"moving_to_saved_pose")){
      const uint32_t now=bus.now();
      failure_motion_ms=now-startup_phase_at;
      if(axis>=0)failure_axis_age_ms=now-startup_progress_at[axis];
      if(startup_group_advanced)failure_group_age_ms=now-startup_group_progress_at;
    }
    failure_sample_valid=axis>=0 && valid;
    if(failure_sample_valid)failure_sample=samples[axis];
    if(!strcmp(why,"servo_health_or_torque_check_failed"))failure_health_check=last_health_check;
    failure_axis=axis;
    failure_position=axis>=0 && valid ? samples[axis].position : -1;
  }
  // Consume the attempt before any cleanup; cleanup itself is never retried.
  startup_active=false;startup_attempted=true;startup_armed=false;
  startup_phase="fault";startup_failure=why;manual_range_enabled=false;
  home_active=false;clearContinuous("startup_home_fault");paused=true;
  bool verified=!startup_wrote;
  startup_stop_pending=false;startup_stop_verified=verified;
  if(measured_stop&&startup_wrote&&refresh()&&healthy(false,true)){
    bool all_off=true;for(int i=0;i<COUNT;++i)if(samples[i].torque!=0)all_off=false;
    if(all_off){verified=true;startup_stop_verified=true;measured_stop=false;}
  }
  if(measured_stop&&startup_wrote&&refresh()&&healthy(true)){
    bool all[COUNT];int measured[COUNT];
    for(int i=0;i<COUNT;++i){all[i]=true;measured[i]=samples[i].position;}
    ++startup_stop_writes;verified=bus.goals(all,measured,20);
    if(verified){
      verified=refresh()&&healthy(true);
      for(int i=0;i<COUNT&&verified;++i)verified=samples[i].goal==measured[i];
      if(verified){
        for(int i=0;i<COUNT;++i){target[i]=measured[i];startup_stop_last[i]=samples[i].position;}
        startup_stop_pending=true;startup_stop_verified=false;startup_stop_stable=0;
        startup_stop_at=startup_stop_tick=bus.now();startup_phase="stopping";
      }
    }
  }
  state="fault";reason=startup_stop_pending?"startup_stop_pending":verified?why:"startup_stop_unverified";
  return false;
}
inline bool Controller::cancelStartup(){
  if(!startup_platform)return false;
  if(startup_active||is("waiting_power")){
    startupFail("startup_home_stopped",true);
    if(!startup_stop_pending&&startup_stop_verified){
      startup_phase="stopped";
      // Before torque enable, cancellation must not turn torque on. A fresh
      // healthy all-off observation permits the existing explicit hold flow.
      if(startup_voltage_mv>=10000&&startup_voltage_mv<=13000&&refresh()&&healthy(false,true)){
        bool all_off=true;for(int i=0;i<COUNT;++i)if(samples[i].torque!=0)all_off=false;
        if(all_off){state="released";reason="startup_home_stopped";hold_initialized=false;}
        else if(!strcmp(startup_trigger,"requested")&&hold_initialized&&healthy(true,true)){
          bool held=true;
          for(int i=0;i<COUNT;++i)if(samples[i].goal!=target[i]||abs(samples[i].position-target[i])>HOLD_TOLERANCE)held=false;
          if(held){state="ready";paused=false;reason="startup_home_stopped";}
        }
      }
    }
  }
  return true;
}
inline void Controller::tickStartupStop(){
  const uint32_t now=bus.now();
  if(uint32_t(now-startup_stop_tick)<50U)return;
  startup_stop_tick=now;
  if(startup_voltage_mv<10000||startup_voltage_mv>13000||!refresh()||!healthy(true)||!startupPoseValid()){
    startup_stop_pending=false;startup_phase="fault";reason="startup_stop_unverified";return;
  }
  bool settled=true;
  for(int i=0;i<COUNT;++i){
    if(samples[i].goal!=target[i]||samples[i].moving||
       abs(samples[i].speed)>2||abs(samples[i].position-startup_stop_last[i])>1)settled=false;
    startup_stop_last[i]=samples[i].position;
  }
  startup_stop_stable=settled?startup_stop_stable+1:0;
  if(startup_stop_stable>=3){
    startup_stop_pending=false;startup_stop_verified=true;reason=startup_failure;
    startup_phase=strcmp(startup_failure,"startup_home_stopped")==0?"stopped":"fault";
    bool near_hold=true;
    for(int i=0;i<COUNT;++i)if(abs(samples[i].position-target[i])>HOLD_TOLERANCE)near_hold=false;
    if(strcmp(startup_phase,"stopped")==0 && near_hold){
      // The cancelled startup has never established a manual hold baseline.
      // Only actual healthy, torque-on stillness permits explicit PC takeover.
      if(strcmp(startup_trigger,"requested"))for(int i=0;i<COUNT;++i)origin[i]=target[i];
      hold_initialized=true;state="ready";paused=false;last_tick=now;
    }
  }else if(uint32_t(now-startup_stop_at)>1500U){
    startup_stop_pending=false;startup_phase="fault";reason="startup_stop_unverified";
  }
}
inline bool Controller::startupPoseValid(){
  const auto& profile=startup_platform->profile();
  if(!startupProfileValid(profile)){reason="startup_profile_invalid";return false;}
  for(int i=0;i<COUNT;++i){
    if(uint32_t(bus.now()-samples[i].at)>CONTINUOUS_SAMPLE_MAX_AGE_MS){
      feedback_axis=i;reason="startup_feedback_stale";return false;
    }
    int low,high;
    if(!manualBounds(i,low,high)||samples[i].position<low||samples[i].position>high||
       profile.positions[i]<low||profile.positions[i]>high){feedback_axis=i;reason="startup_pose_outside_limits";return false;}
  }
  return true;
}
inline void Controller::tickStartupPower(){
  const uint32_t now=bus.now();
  if(uint32_t(now-startup_power_tick)<100U)return;
  startup_power_tick=now;startup_voltage_mv=startup_platform->powerMillivolts();
  if(startup_voltage_mv<0){
    startup_low=startup_high=false;startup_low_qualified=startup_high_qualified=false;
    if(startup_active||!startup_attempted)startupFail("startup_power_sensor_unavailable",true);
    return;
  }
  if(startup_voltage_mv<=1000){
    startup_high=startup_high_qualified=false;
    if(startup_active)startupFail("startup_power_lost",false);
    if(!startup_low){startup_low=true;startup_low_at=now;startup_low_qualified=false;}
    // Only a measured, sustained low voltage creates a fresh arming opportunity.
    if(!startup_low_qualified&&uint32_t(now-startup_low_at)>=1000U){
      startup_saw_low=true;startup_low_qualified=true;startup_armed=true;startup_attempted=false;++token;
      startup_phase="waiting_power";startup_wrote=false;valid=false;startup_stop_pending=false;
      manual_range_enabled=false;home_active=false;clearContinuous("power_off");
      hold_initialized=false;paused=true;state="waiting_power";reason="verified_12v_off";
    }
    return;
  }
  startup_low=startup_low_qualified=false;
  if(startup_voltage_mv<10000||startup_voltage_mv>13000){
    startup_high=startup_high_qualified=false;
    // A rising supply is not a failed motion. Wait without consuming the
    // single power-cycle attempt; active motion still faults immediately.
    if(startup_voltage_mv<10000 && !startup_active && !startup_attempted && !startup_wrote){
      startup_phase="waiting_power";state="waiting_power";paused=true;
      reason="waiting_for_stable_supply";return;
    }
    if(startup_active||!startup_attempted)startupFail("startup_supply_out_of_range",true);
    return;
  }
  if(!startup_high){startup_high=true;startup_high_at=now;startup_high_qualified=false;}
  if(!startup_high_qualified&&uint32_t(now-startup_high_at)>=1000U){
    startup_high_qualified=true;
    if(startup_armed&&!startup_attempted){
      startup_attempted=true;startup_armed=false;++startup_attempts;++token;
      startup_needs_boot_signature=!startup_saw_low;
      startup_target_writes=startup_stop_writes=0;startup_stop_verified=false;startup_stop_pending=false;
      failure_motion_ms=failure_axis_age_ms=failure_group_age_ms=-1;
      failure_health_check=nullptr;failure_sample_valid=false;
      failure_phase=nullptr;failure_axis=failure_position=-1;
      startup_has_start=startup_has_progress=false;
      for(int i=0;i<COUNT;++i)startup_reverse_samples[i]=0;
      startup_active=true;startup_stage=0;startup_stable=0;startup_wrote=false;
      startup_trigger="power_cycle";
      startup_started=startup_phase_at=startup_tick=now;
      startup_bus_ready=false;startup_bus_last_byte=now;
      startup_bus_settle_ms=startup_bus_discarded=0;
      startup_phase="checking_pose";startup_failure="none";state="moving";paused=false;
      reason="startup_home_checking_pose";
      manual_range_enabled=false;home_active=false;clearContinuous("inactive");
      if(!startupProfileValid(startup_platform->profile()))startupFail("startup_profile_invalid",false);
    }else if(!startup_attempted){
      startupFail("startup_requires_verified_power_cycle",false);
    }
  }
}
inline void Controller::tickStartupHome(){
  const uint32_t now=bus.now();
  if(!startup_bus_ready){
    // Drain startup chatter before the first complete read or any servo write.
    // Each loop is bounded so USB stop and supply checks remain reachable.
    unsigned count=0;
    while(count<128 && startup_bus_discarded<4096 && bus.port.read()>=0){
      ++count;++startup_bus_discarded;startup_bus_last_byte=now;
    }
    startup_bus_settle_ms=now-startup_started;
    if(startup_bus_discarded>=4096 || startup_bus_settle_ms>=500){
      startupFail("bus_not_quiet",false);return;
    }
    if(count==128 || uint32_t(now-startup_bus_last_byte)<20)return;
    startup_bus_ready=true;
  }
  if(uint32_t(now-startup_tick)<50U)return;
  startup_tick=now;
  if(uint32_t(now-startup_started)>240000U){startupFail("startup_total_timeout",true);return;}
  if(!refresh()||!healthy(startup_stage>=3,startup_stage==0)||!startupPoseValid()){
    startupFail(reason,true,feedback_axis);return;
  }
  const auto& profile=startup_platform->profile();
  bool all[COUNT];for(int i=0;i<COUNT;++i)all[i]=true;
  if(startup_stage==5){
    for(int i=0;i<COUNT;++i){
      if(samples[i].moving||abs(samples[i].speed)>2||abs(samples[i].position-startup_start[i])>2||
         samples[i].goal!=target[i]||abs(samples[i].position-target[i])>HOLD_TOLERANCE){
        startupFail("startup_pose_unstable",false,i);return;
      }
    }
    if(++startup_stable>=3)issueSavedTarget(now);
    return;
  }
  if(startup_stage==0){
    // EN resets can also report POWERON. Already-powered servos must not be
    // mistaken for a cold system boot; require their fresh volatile boot state.
    if(startup_needs_boot_signature)for(int i=0;i<COUNT;++i)if(samples[i].torque!=0||samples[i].goal!=0){
      startupFail("startup_cold_servo_reset_unverified",false,i);return;
    }
    if(startup_stable==0){for(int i=0;i<COUNT;++i)startup_start[i]=samples[i].position;startup_has_start=true;}
    for(int i=0;i<COUNT;++i)if(abs(samples[i].position-startup_start[i])>2){
      startupFail("startup_pose_unstable",false,i);return;
    }
    if(++startup_stable<3)return;
    for(int i=0;i<COUNT;++i)target[i]=samples[i].position;
    startup_wrote=true;
    if(!bus.goals(all,target,20)){startupFail(bus.error,false);return;}
    startup_stage=1;startup_phase="verifying_hold_target";startup_phase_at=now;return;
  }
  // Every goal is read back before a later write or torque transition.
  for(int i=0;i<COUNT;++i)if(samples[i].goal!=target[i]){
    startupFail("startup_goal_readback_failed",true,i);return;
  }
  for(int i=0;i<COUNT;++i)if(samples[i].goal_speed!=(startup_stage==4?STARTUP_SPEED:20)||
      samples[i].acceleration!=STARTUP_ACCELERATION_RAW){
    startupFail("startup_trajectory_register_readback_failed",true,i);return;
  }
  if(startup_stage==1){
    for(int i=0;i<COUNT;++i)if(abs(samples[i].position-target[i])>HOLD_TOLERANCE){startupFail("startup_hold_changed",true,i);return;}
    if(!bus.torque(all,true)){startupFail(bus.error,false);return;}
    startup_stage=3;startup_phase="settling_hold";startup_phase_at=now;startup_stable=0;return;
  }
  if(startup_stage==3){
    bool settled=true;
    for(int i=0;i<COUNT;++i){
      if(abs(samples[i].position-target[i])>HOLD_TOLERANCE){startupFail("startup_hold_changed",true,i);return;}
      if(samples[i].moving||abs(samples[i].speed)>2)settled=false;
    }
    startup_stable=settled?startup_stable+1:0;
    if(startup_stable<3){if(uint32_t(now-startup_phase_at)>3000U)startupFail("startup_hold_timeout",true);return;}
    issueSavedTarget(now);return;
  }
  if(startup_stage==4){
    int maximum_remaining=0;
    for(int i=0;i<COUNT;++i){
      const int position=samples[i].position,delta=profile.positions[i]-startup_start[i];
      const int goal=profile.positions[i],remaining=abs(goal-position);
      maximum_remaining=std::max(maximum_remaining,remaining);
      const int low=std::min(goal,startup_start[i]),high=std::max(goal,startup_start[i]);
      const int excursion=std::max(low-position,position-high);
      const int lost=remaining-abs(goal-startup_progress_position[i]);
      // One substantial excursion stops immediately. A smaller retreat must persist
      // for two fresh polls. The best position never follows an oscillation backwards.
      const bool retreat=remaining>HOLD_TOLERANCE && lost>HOLD_TOLERANCE;
      startup_reverse_samples[i]=retreat?startup_reverse_samples[i]+1:0;
      if(excursion>2*HOLD_TOLERANCE || lost>2*HOLD_TOLERANCE ||
         startup_reverse_samples[i]>=2){
        const bool overshot=(delta>=0 && position>goal) || (delta<0 && position<goal);
        startupFail(overshot?"startup_overshoot":"startup_reverse_travel",true,i);return;
      }
      if(abs(profile.positions[i]-startup_progress_position[i])-abs(profile.positions[i]-position)>=2){
        startup_progress_position[i]=position;startup_progress_at[i]=now;
      }
    }
    // Only a new low in the worst remaining error while still far counts.
    // Smaller joints and motion flags cannot renew this clock.
    if(startup_group_best-maximum_remaining>=GROUP_PROGRESS_TICKS){
      startup_group_best=maximum_remaining;
      if(maximum_remaining>GROUP_NEAR_TICKS){
        startup_group_progress_at=now;
        startup_group_advanced=true;
      }
    }
    // Check stalls only after observing the whole frame, irrespective of axis order.
    const bool recent_group_progress=startup_group_advanced &&
        uint32_t(now-startup_group_progress_at)<=AXIS_STALL_MS;
    for(int i=0;i<COUNT;++i){
      const int remaining=abs(profile.positions[i]-samples[i].position);
      const uint32_t stalled_ms=now-startup_progress_at[i];
      const bool allow_settling=remaining<=GROUP_NEAR_TICKS && recent_group_progress &&
                                stalled_ms<=NEAR_STALL_MAX_MS;
      if(remaining>HOLD_TOLERANCE && stalled_ms>AXIS_STALL_MS && !allow_settling){
        startupFail("startup_no_progress",true,i);return;
      }
    }
    // Zero-distance starts still verify the exact final goal, all six samples,
    // enabled torque, stillness and three consecutive stable observations.
    bool settled=true;
    for(int i=0;i<COUNT;++i){
      if(target[i]!=profile.positions[i]||abs(samples[i].position-profile.positions[i])>HOLD_TOLERANCE||
         samples[i].moving||abs(samples[i].speed)>2||abs(samples[i].position-last_position[i])>1)settled=false;
      last_position[i]=samples[i].position;
    }
    startup_stable=settled?startup_stable+1:0;
    if(startup_stable>=3){
      if(strcmp(startup_trigger,"requested"))for(int i=0;i<COUNT;++i)origin[i]=target[i];
      hold_initialized=true;startup_active=false;startup_phase="complete";
      paused=false;state="ready";reason="startup_home_verified";last_tick=bus.now();return;
    }
    if(uint32_t(now-startup_phase_at)>uint32_t(10000+startup_span*1000/STARTUP_SPEED*3))startupFail("startup_final_timeout",true);
  }
}
}
