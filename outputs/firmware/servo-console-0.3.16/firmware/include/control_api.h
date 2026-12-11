// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <ArduinoJson.h>
#include "controller.h"
#include "firmware_version.h"

namespace roarm_control {

constexpr size_t RESPONSE_CAPACITY=12288; // Includes the retained earlier failure on full replies.

class DeviceServices {
 public:
  virtual bool light(int value)=0;
  virtual bool storage(JsonDocument& out)=0;
  virtual void displayStatus(JsonDocument&){}
  virtual ~DeviceServices()=default;
};
class Api {
 public:
  Controller& control;uint32_t session;
  DeviceServices* services;
  Api(Controller& c,uint32_t s,DeviceServices* d=nullptr):control(c),session(s),services(d){}
  // Numeric rows omit repeated key names on time-limited manual requests.
  // The field order is fixed by servo_rows_v1; full diagnostic reads keep named values.
  struct JsonFields {
    JsonObject object;
    JsonArray row;
    template<typename T> void put(const char* key,T value){
      if(row.isNull())object[key]=value;
      else row.add(value);
    }
  };
  static void faultSample(JsonObject diagnostic,const Sample& s,bool rows){
    JsonFields obj;
    if(rows)obj.row=diagnostic.createNestedArray("fault_sample_row_v1");
    else obj.object=diagnostic.createNestedObject("fault_sample");
    obj.put("id",s.id);obj.put("sample_ms",s.at);
    obj.put("position_ticks",s.position);obj.put("goal_ticks",s.goal);
    obj.put("speed_steps_s",s.speed);obj.put("moving_raw",s.moving);
    obj.put("goal_speed_ticks_s",s.goal_speed);obj.put("acceleration_raw",s.acceleration);
    obj.put("status_error_bits",s.flags);obj.put("mode_raw",s.mode);
    obj.put("voltage_decivolts",s.voltage);obj.put("temperature_c",s.temperature);
    obj.put("torque_enabled_raw",s.torque);obj.put("torque_limit_raw",s.torque_limit);
    obj.put("min_ticks",s.min_position);obj.put("max_ticks",s.max_position);
    obj.put("load_raw_signed",s.load);obj.put("current_raw_signed",s.current);
    if(s.first_status_address>=0){
      obj.put("first_status_read_address",s.first_status_address);
      obj.put("first_status_bits",s.first_status_bits);
    }else if(rows){
      obj.put("first_status_read_address",nullptr);
      obj.put("first_status_bits",nullptr);
    }
  }
  void status(JsonDocument& out,bool rows=false){
    if(services)services->displayStatus(out);
    out["pose_control_policy"]="sync_absolute_targets-v1";
    out["pose_control_supported"]=true;out["pose_acceleration_supported"]=true;
    out["pose_watchdog_ms"]=CONTINUOUS_WATCHDOG_MS;out["pose_tolerance_ticks"]=HOLD_TOLERANCE;
    out["automatic_saved_home"]=false;
    out["pose_active"]=control.pose_active;out["pose_reason"]=control.pose_reason;
    out["pose_stop_verified"]=control.pose_stop_verified;
    out["pose_writes"]=control.pose_writes;out["pose_stop_writes"]=control.pose_stop_writes;
    out["state"]=control.state;out["reason"]=control.reason;
    out["paused"]=control.paused;out["feedback_valid"]=control.valid;
    out["token"]=control.token;out["bus_writes"]=control.bus.writes;
    out["home_active"]=control.home_active;out["home_segments"]=control.home.segments;
    out["continuous_active"]=control.continuous_active;
    out["joint_limits_profile"]=JOINT_LIMITS_PROFILE;
    out["manual_entry_policy"]="explicit_full_range-v1";
    if(!rows){
      if(control.manual_fault.reason){
        auto f=out.createNestedObject("manual_fault");
        f["reason"]=control.manual_fault.reason;f["sample_ms"]=control.manual_fault.at;
        auto origin=f.createNestedArray("origin_ticks"),goal=f.createNestedArray("goal_ticks"),position=f.createNestedArray("position_ticks");
        for(int i=0;i<COUNT;++i){origin.add(control.manual_fault.origins[i]);goal.add(control.manual_fault.goals[i]);position.add(control.manual_fault.positions[i]);}
      }else out["manual_fault"]=nullptr;
    }
    out["manual_range_enabled"]=control.manual_range_enabled;
    out["manual_audit_policy"]="session_boundaries-v1";
    out["manual_hold_recovery_policy"]="preserve_origins-v1";
    out["continuous_axis"]=control.continuous_axis;out["continuous_direction"]=control.continuous_direction;
    out["continuous_reason"]=control.continuous_reason;
    out["startup_home"]=control.startup_platform!=nullptr;
    if(control.startup_platform){
      const auto& p=control.startup_platform->profile();
      out["startup_home_policy"]="explicit_only_saved_pose-v1";
      out["saved_home_request_policy"]="explicit_held_full_target-v1";
      out["saved_home_request_id"]=control.saved_home_request_id;
      out["startup_trigger"]=control.startup_trigger;
      out["startup_home_active"]=control.startup_active;
      out["startup_stop_pending"]=control.startup_stop_pending;out["startup_stop_verified"]=control.startup_stop_verified;
      out["startup_home_phase"]=control.startup_phase;
      out["startup_home_failure"]=control.startup_failure;
      out["startup_home_attempts"]=control.startup_attempts;
      out["startup_power_mv"]=control.startup_voltage_mv;
      out["startup_supply_policy"]="qualified_power_explicit_hold-v1";
      out["startup_power_qualified"]=control.startupPowerQualified();
      out["startup_supply_recovery_available"]=control.startupSupplyRecoveryAvailable();
      out["startup_power_off_verified"]=control.startupPowerOffVerified();
      out["hold_initialized"]=control.holdInitialized();
      out["startup_recovery_available"]=control.startupRecoveryAvailable();
      auto diag=out.createNestedObject("startup_diagnostic");
      diag["hold_tolerance_ticks"]=HOLD_TOLERANCE;
      diag["group_near_ticks"]=GROUP_NEAR_TICKS;
      diag["group_progress_ticks"]=GROUP_PROGRESS_TICKS;
      diag["axis_stall_ms"]=AXIS_STALL_MS;
      diag["near_stall_max_ms"]=NEAR_STALL_MAX_MS;
      diag["fault_snapshot_version"]=1;
      diag["bus_settle_ms"]=control.startup_bus_settle_ms;
      diag["bus_discarded_bytes"]=control.startup_bus_discarded;
      diag["health_check"]=control.failure_health_check;
      if(control.failure_sample_valid)faultSample(diag,control.failure_sample,rows);
      else diag["fault_sample"]=nullptr;
      diag["failure_phase"]=control.failure_phase;
      diag["fault_power_mv"]=control.failure_phase?control.failure_power_mv:-1;
      if(control.failure_motion_ms>=0)diag["fault_motion_ms"]=control.failure_motion_ms;
      if(control.failure_axis_age_ms>=0)diag["axis_progress_age_ms"]=control.failure_axis_age_ms;
      if(control.failure_group_age_ms>=0)diag["group_progress_age_ms"]=control.failure_group_age_ms;
      if(control.failure_axis>=0)diag["axis_id"]=IDS[control.failure_axis];
      if(control.failure_position>=0)diag["fault_ticks"]=control.failure_position;
      if(control.startup_has_start){
        auto start=diag.createNestedArray("start_ticks");
        for(int i=0;i<COUNT;++i)start.add(control.startup_start[i]);
      }
      if(control.startup_has_progress){
        auto best=diag.createNestedArray("best_ticks");
        for(int i=0;i<COUNT;++i)best.add(control.startup_progress_position[i]);
      }
      // Historical evidence is read with full replies; short manual replies keep
      // their measured timing budget. It never changes after the first archive.
      if(!rows){
        const auto& p=control.previous_failure;
        if(p.valid){
          auto prior=out.createNestedObject("previous_startup_diagnostic");
          prior["fault_snapshot_version"]=1;prior["trigger"]=p.trigger;prior["reason"]=p.reason;
          prior["failure_phase"]=p.phase;prior["health_check"]=p.health_check;
          prior["fault_power_mv"]=p.power_mv;
          if(p.sample_valid)faultSample(prior,p.sample,false);else prior["fault_sample"]=nullptr;
          if(p.axis>=0)prior["axis_id"]=IDS[p.axis];
          if(p.position>=0)prior["fault_ticks"]=p.position;
          if(p.motion_ms>=0)prior["fault_motion_ms"]=p.motion_ms;
          if(p.axis_age_ms>=0)prior["axis_progress_age_ms"]=p.axis_age_ms;
          if(p.group_age_ms>=0)prior["group_progress_age_ms"]=p.group_age_ms;
          if(p.has_start){auto a=prior.createNestedArray("start_ticks");for(int n:p.start)a.add(n);}
          if(p.has_progress){auto a=prior.createNestedArray("best_ticks");for(int n:p.best)a.add(n);}
        }else out["previous_startup_diagnostic"]=nullptr;
      }
      auto profile=out.createNestedObject("startup_home_profile");
      profile["valid"]=startupProfileValid(p);profile["storage"]="immutable_app_flash";
      profile["record_sha256"]=p.record_sha256;profile["device_profile"]=p.device_profile;
      profile["speed_ticks_s"]=STARTUP_SPEED;profile["acceleration_raw"]=STARTUP_ACCELERATION_RAW;
      profile["command_policy"]="single_full_target";
      out["startup_target_writes"]=control.startup_target_writes;out["startup_stop_writes"]=control.startup_stop_writes;
      auto ids=profile.createNestedArray("ids"),positions=profile.createNestedArray("positions");
      for(int i=0;i<COUNT;++i){ids.add(IDS[i]);positions.add(p.positions[i]);}
    }
    out["sample_ms"]=control.bus.now();
    JsonArray motors=out.createNestedArray(rows?"servo_rows_v1":"servos");
    if(!control.valid)return;
    for(int i=0;i<COUNT;++i){
      const auto& s=control.samples[i];JsonFields m;
      if(rows)m.row=motors.createNestedArray();else m.object=motors.createNestedObject();
      m.put("id",s.id);m.put("position_ticks",s.position);m.put("goal_ticks",s.goal);
      m.put("speed_steps_s",s.speed);m.put("load_raw_signed",s.load);m.put("current_raw_signed",s.current);
      m.put("voltage_v",s.voltage/10.0);m.put("temperature_c",s.temperature);
      m.put("torque_enabled_raw",s.torque);m.put("torque_limit_raw",s.torque_limit);
      m.put("status_error_bits",s.flags);m.put("mode_raw",s.mode);m.put("moving_raw",s.moving);
      m.put("sample_ms",s.at);m.put("min_ticks",s.min_position);m.put("max_ticks",s.max_position);
      m.put("origin_ticks",control.origin[i]);
      int lower,upper;
      if(control.manualBounds(i,lower,upper)){
        m.put("manual_min_ticks",lower);m.put("manual_max_ticks",upper);
      }else{
        m.put("manual_min_ticks",nullptr);m.put("manual_max_ticks",nullptr);
        if(!rows)m.object["manual_bounds_error"]="manual_range_limits_do_not_intersect";
      }
    }
  }
  void handle(const char* line,size_t length,JsonDocument& out){
    control.expirePose();
    control.expireContinuous(); // Input traffic cannot starve the watchdog or revive an expired press.
    out.clear();out["T"]=5299;out["req"]=nullptr;out["session"]=session;out["ok"]=false;
    StaticJsonDocument<1280> in;
    if(deserializeJson(in,line,length)||!in.is<JsonObject>()){out["error"]="invalid_json";return;}
    if(!in["req"].is<uint32_t>()||in["req"].as<uint32_t>()>2147483647U){out["error"]="invalid_request_id";return;}
    out["req"]=in["req"];
    if(!in["T"].is<int>()){out["error"]="invalid_command";return;}
    int command=in["T"];
    if(command!=510&&command!=511&&command!=540&&command!=541&&command!=542&&command!=545&&command!=546&&command!=550&&command!=551&&command!=552&&(command<520||command>532)){out["error"]="unsupported_command";return;}
    out["T"]=command*10+1;
    const bool supports_rows=command==520||command==530||command==531||command==532||command==540||command==541||command==550||command==551||command==552;
    const bool rows=supports_rows && in["servo_rows_v1"].is<bool>() && in["servo_rows_v1"].as<bool>();
    const bool mutation=command>=521&&command!=527;
    for(JsonPairConst entry:in.as<JsonObjectConst>()){
      const char* k=entry.key().c_str();
      bool allowed=(rows&&eq(k,"servo_rows_v1"))||eq(k,"T")||eq(k,"req")||(command==511&&eq(k,"id"))||
        (mutation&&(eq(k,"session")||eq(k,"token")))||
        ((command==521||command==522||command==524||command==525||command==526||command==528||command==529||command==530||command==540||command==542||command==546||command==550)&&eq(k,"confirm"))||
        ((command==522||command==524||command==530)&&eq(k,"axis"))||
        (command==522&&eq(k,"delta"))||
        ((command==522||command==530)&&(eq(k,"speed")||eq(k,"expected")))||
        (command==530&&eq(k,"direction"))||
        ((command==540||command==542||command==546)&&eq(k,"expected"))||
        (command==546&&eq(k,"request_id"))||
        (command==550&&(eq(k,"targets")||eq(k,"expected")||eq(k,"speed")||eq(k,"acceleration")))||
        (command==525&&(eq(k,"b")||eq(k,"s")||eq(k,"e")||eq(k,"w")||eq(k,"g")))||
        (command==526&&eq(k,"led"))||
        (command==529&&(eq(k,"b")||eq(k,"s")||eq(k,"sp")||eq(k,"e")||eq(k,"w")||eq(k,"g")));
      if(!allowed){out["error"]="unexpected_field";return;}
    }
    if(command==511){
      if(!validInt(in["id"],0,253)){out["error"]="invalid_servo_id";return;}
      int id=in["id"],index=-1;
      for(int i=0;i<COUNT;++i)if(IDS[i]==id)index=i;
      if(index<0){out["error"]="unregistered_servo_id";return;}
      if(control.is("moving")||control.home_active){out["error"]="diagnostics_require_idle";return;}
      Sample sample;
      if(!control.bus.read(index,sample)){out["error"]=control.bus.error;return;}
      if(sample.flags){out["error"]="servo_status_error";return;}
      auto tuning=control.bus.reader.read(id,21,10);
      if(!tuning.ok||tuning.status){out["error"]=tuning.ok?"servo_status_error":tuning.error;return;}
      auto trajectory=control.bus.reader.read(id,41,7);
      if(!trajectory.ok||trajectory.status){out["error"]=trajectory.ok?"servo_status_error":trajectory.error;return;}
      out["id"]=id;out["model_raw"]=777;out["readonly"]=true;
      out["p_raw"]=tuning.data[0];out["d_raw"]=tuning.data[1];out["i_raw"]=tuning.data[2];
      out["deadband_cw_ticks"]=tuning.data[5];out["deadband_ccw_ticks"]=tuning.data[6];
      auto raw=out.createNestedArray("registers_21_30");for(int i=0;i<10;++i)raw.add(tuning.data[i]);
      out["acceleration_raw"]=trajectory.data[0];
      out["goal_speed_ticks_s"]=roarm_ro::word(trajectory.data+5);
      out["position_ticks"]=sample.position;out["goal_ticks"]=sample.goal;
      out["torque_enabled_raw"]=sample.torque;out["torque_limit_raw"]=sample.torque_limit;
      out["load_raw_signed"]=sample.load;out["current_raw_signed"]=sample.current;
      out["status_error_bits"]=sample.flags;out["voltage_v"]=sample.voltage/10.0;
      out["temperature_c"]=sample.temperature;out["mode_raw"]=sample.mode;
      out["speed_steps_s"]=sample.speed;out["moving_raw"]=sample.moving;
      out["bus_writes"]=control.bus.writes;out["controller_state"]=control.state;
      out["controller_reason"]=control.reason;out["ok"]=true;return;
    }
    if(command==510){
      control.homeHeartbeat();
      out["build"]=BUILD;out["protocol"]=2;out["mode"]="independent_arm_commissioning";
      out["startup_hold"]=true;out["homing"]=control.startup_platform!=nullptr;out["grasp_enabled"]=false;
      out["max_step_ticks"]=MAX_STEP;out["max_from_start_ticks"]=MAX_FROM_START;
      out["device_services"]=services!=nullptr;out["readonly_servo_tuning"]=true;
      out["torque_limit_control"]=true;out["emergency_release"]=true;
      out["reviewed_original_home"]=true;out["hold_settle_timeout_ms"]=3000;
      out["manual_continuous"]=true;out["continuous_watchdog_ms"]=CONTINUOUS_WATCHDOG_MS;
      out["manual_hold_recovery"]=true;
      out["manual_range_control"]=true;out["manual_range_profile"]="roarm-gripper-a-factory-v1";
      out["continuous_max_speed_ticks_s"]=CONTINUOUS_MAX_SPEED;
      out["ok"]=true;status(out,rows);return;
    }
    if(command==520){control.homeHeartbeat();out["ok"]=control.refresh();if(!out["ok"].as<bool>())out["error"]=control.reason;status(out,rows);return;}
    if(command==527){
      if(control.continuous_active){out["error"]="continuous_requires_idle";return;}
      out["ok"]=services&&services->storage(out);
      if(!out["ok"].as<bool>())out["error"]="filesystem_read_unavailable";
      return;
    }
    if(!in["session"].is<uint32_t>()||in["session"].as<uint32_t>()!=session||
       !in["token"].is<uint32_t>()||in["token"].as<uint32_t>()!=control.token){
      out["error"]="stale_session_or_token";return;
    }
    if(command==521&&!eq(in["confirm"]|"","hold_current")){out["error"]="hold_confirmation_required";return;}
    int manual_expected[COUNT]={};
    if(command==546&&(!in["request_id"].is<uint32_t>()||in["request_id"].as<uint32_t>()==0)){
      out["error"]="invalid_saved_home_request_id";return;
    }
    if(command==540||command==542||command==546){
      if(!eq(in["confirm"]|"",command==546?"saved_pose_path_clear":command==540?"manual_range_reviewed":"hold_current_after_manual_fault")||!in["expected"].is<JsonArrayConst>()||in["expected"].size()!=COUNT){
        out["error"]="invalid_manual_range_enable";return;
      }
      for(int i=0;i<COUNT;++i){
        if(!validInt(in["expected"][i],0,4095)){out["error"]="invalid_manual_range_enable";return;}
        manual_expected[i]=in["expected"][i];
      }
    }
    if(command==522&&(!eq(in["confirm"]|"","workspace_clear")||!validInt(in["axis"],0,4)||
       !validInt(in["delta"],-MAX_STEP,MAX_STEP)||in["delta"].as<int>()==0||
       !validInt(in["speed"],20,100)||!validInt(in["expected"],0,4095))){out["error"]="invalid_move";return;}
    if(command==530&&(!eq(in["confirm"]|"","workspace_clear")||!validInt(in["axis"],0,4)||
       !validInt(in["direction"],-1,1)||in["direction"].as<int>()==0||
       !validInt(in["speed"],20,CONTINUOUS_MAX_SPEED)||!validInt(in["expected"],0,4095))){out["error"]="invalid_continuous_move";return;}
    if(command==524&&(!eq(in["confirm"]|"","supported_release")||!validInt(in["axis"],0,4))){out["error"]="supported_release_required";return;}
    if(command==525&&(!eq(in["confirm"]|"","supported_force_change")||
       !validInt(in["b"],1,1000)||!validInt(in["s"],1,1000)||!validInt(in["e"],1,1000)||
       !validInt(in["w"],1,1000)||!validInt(in["g"],1,1000))){out["error"]="invalid_force_limits";return;}
    if(command==526&&(!eq(in["confirm"]|"","light_change")||!validInt(in["led"],0,255))){out["error"]="invalid_light_command";return;}
    if(command==528&&!eq(in["confirm"]|"","emergency_release")){out["error"]="emergency_confirmation_required";return;}
    if(command==529&&(!eq(in["confirm"]|"","reviewed_original_home_keep_tool")||
       !validInt(in["b"],0,4095)||!validInt(in["s"],MANUAL_LOW[1],MANUAL_HIGH[1])||!validInt(in["sp"],MANUAL_LOW[2],MANUAL_HIGH[2])||
       !validInt(in["e"],MANUAL_LOW[3],MANUAL_HIGH[3])||!validInt(in["w"],0,4095)||!validInt(in["g"],0,4095))){out["error"]="invalid_reviewed_home";return;}
    int pose_goals[COUNT]={},pose_expected[COUNT]={};
    if(command==550){
      if(!eq(in["confirm"]|"","workspace_clear")||!validInt(in["speed"],20,100)||!validInt(in["acceleration"],1,10)||
         !in["targets"].is<JsonArrayConst>()||in["targets"].size()!=COUNT||
         !in["expected"].is<JsonArrayConst>()||in["expected"].size()!=COUNT){out["error"]="invalid_pose_request";return;}
      for(int i=0;i<COUNT;++i){
        if(!validInt(in["targets"][i],0,4095)||!validInt(in["expected"][i],0,4095)){out["error"]="invalid_pose_request";return;}
        pose_goals[i]=in["targets"][i];pose_expected[i]=in["expected"][i];
      }
    }
    if(control.pose_active&&command!=551&&command!=552&&command!=528){
      out["error"]="pose_in_progress";status(out,rows);return;
    }
    if((control.startup_active||control.startup_stop_pending)&&command!=523&&command!=528&&command!=545){
      out["error"]="startup_home_in_progress";status(out,rows);return;
    }
    ++control.token; // Consume before any write, including failed partial writes.
    bool success=false;
    if(control.continuous_active&&command==526){out["error"]="continuous_requires_idle";status(out,rows);return;}
    if(command==550)success=control.startPose(pose_goals,pose_expected,in["speed"],in["acceleration"]);
    if(command==551)success=control.poseHeartbeat();
    if(command==552)success=control.stopPose();
    if(command==545)success=control.cancelStartup();
    if(command==546)success=control.requestSavedHome(manual_expected,in["request_id"]);
    if(command==521)success=control.hold();
    if(command==522)success=control.move(in["axis"],in["delta"],in["speed"],in["expected"]);
    if(command==523)success=control.pause();
    if(command==524)success=control.release(in["axis"]);
    if(command==525){int limits[5]={in["b"],in["s"],in["e"],in["w"],in["g"]};success=control.torqueLimits(limits);}
    if(command==526){success=services&&services->light(in["led"]);if(!success)control.reason="light_update_failed";}
    if(command==528)success=control.emergencyRelease();
    if(command==529){int expected[COUNT]={in["b"],in["s"],in["sp"],in["e"],in["w"],in["g"]};success=control.beginHome(expected);}
    if(command==530)success=control.startContinuous(in["axis"],in["direction"],in["speed"],in["expected"]);
    if(command==531)success=control.continuousHeartbeat();
    if(command==532)success=control.stopContinuous();
    if(command==540)success=control.enableManualRange(manual_expected);
    if(command==541)success=control.disableManualRange();
    if(command==542)success=control.recoverManualHold(manual_expected);
    out["ok"]=success;if(!success)out["error"]=command==542?control.manual_recovery_error:control.reason;status(out,rows);
  }
 private:
  static bool eq(const char* a,const char* b){return strcmp(a,b)==0;}
  static bool validInt(JsonVariantConst v,int lo,int hi){return v.is<int>()&&v.as<int>()>=lo&&v.as<int>()<=hi;}
};
}
