#pragma once
#include "controller.hpp"
#include <ArduinoJson.h>
#include <cstring>
#include <cstdio>

namespace arm {
constexpr const char* HOME_HASH=L0?"3fc8a9083d6c37e651913ce77e956618355bc97fdb3b34265ee23fa42b2267cf":
  "f88bcd0b0f246cd19338c655ecad4579790c9e866c70dd98d3e2b77f2b5084df";
inline void trajectoryJson(JsonObject object,const TimedTrajectory& t,uint32_t now){
  object["id"]=t.id;object["active"]=t.active;object["state"]=t.state;object["outcome"]=t.outcome;
  object["started_ms"]=t.started_ms;object["elapsed_ms"]=t.id?t.time(now):0;
  object["duration_ms"]=t.duration_ms;object["last_point_seq"]=t.last_point_seq;
  object["queued"]=t.count;object["capacity"]=TRAJECTORY_CAPACITY;
  object["buffered_until_ms"]=t.tail.t_ms;object["buffer_remaining_ms"]=t.remaining(now);
  object["final_received"]=t.final_received;object["update_interval_ms"]=TRAJECTORY_UPDATE_MS;
  object["max_update_gap_ms"]=TRAJECTORY_GAP_MS;object["speed"]=t.speed;object["acceleration"]=t.acceleration;
  if(L0 && t.wait.count){
    const auto& w=t.wait;
    auto obs=object["response_wait"].to<JsonObject>();
    obs["active"]=w.active;obs["axis"]=w.axis;obs["mask"]=w.mask;obs["count"]=w.count;
    obs["ms"]=w.active?w.age(now):w.last_ms;obs["total_ms"]=w.total_ms+w.age(now);
    obs["initial"]=w.initial;obs["latest"]=w.latest;
    auto curve=obs["progress_50ms"].to<JsonArray>();
    for(size_t i=0;i<w.curve.size();++i){
      if(w.valid_bins&(1u<<i))curve.add(w.curve[i]);else curve.add(nullptr);
    }
  }
  auto initial=object["initial_targets"].to<JsonArray>();for(int tick:t.initial_targets)initial.add(tick);
}
inline void sampleJson(JsonObject object,const Sample& s,uint8_t id,bool include_packet=true) {
  object["id"]=id;object["valid"]=s.valid;object["position"]=s.position;object["speed"]=s.speed;
  object["moving"]=s.moving;object["torque"]=s.torque;object["voltage_mv"]=s.voltage_mv;
  object["current"]=s.current;object["load"]=s.load;
  object["mode"]=s.mode;object["eeprom_min"]=s.eeprom_min;object["eeprom_max"]=s.eeprom_max;
  object["error"]=s.error;object["at_ms"]=s.at;
  object["model"]=s.model;auto version=object["firmware_bytes"].to<JsonArray>();for(auto byte:s.firmware_bytes)version.add(byte);
  object["goal_position"]=s.goal_position;
  if(!s.valid){
    object["transport_error"]=transportErrorName(s.transport_error);object["packet_len"]=s.packet_size;
    if(include_packet){const char* digits="0123456789abcdef";std::string hex;hex.reserve(s.packet_size*2);for(size_t i=0;i<s.packet_size;++i){hex.push_back(digits[s.packet[i]>>4]);hex.push_back(digits[s.packet[i]&15]);}object["packet_hex"]=hex;}
  }
  auto raw=object["raw"].to<JsonArray>();for(auto byte:s.raw)raw.add(byte);
}
inline void liveFaultSampleJson(JsonObject object,const Sample& s,uint8_t id){
  // Current scalar feedback remains in the canonical positions/speeds/moving/
  // torques arrays. Keep the full immutable evidence only once, under fault.
  object["id"]=id;object["valid"]=s.valid;object["error"]=s.error;object["at_ms"]=s.at;
  auto raw=object["raw"].to<JsonArray>();for(auto byte:s.raw)raw.add(byte);
  if(!s.valid){object["transport_error"]=transportErrorName(s.transport_error);object["packet_len"]=s.packet_size;}
}
inline void boardCompensationJson(JsonObject object,const CompensationSelection& selected){
  object["table_id"]=BOARD_COMPENSATION_TABLE_ID;object["table_hash"]=BOARD_COMPENSATION_TABLE_HASH;
  object["source_mode"]=selected.source_mode;
  object["home_table_id"]=HOME_COMPENSATION_TABLE_ID;object["home_table_hash"]=HOME_COMPENSATION_TABLE_HASH;
  auto offsets=object["applied_offsets"].to<JsonArray>();auto rules=object["matched_rule_ids"].to<JsonArray>();
  for(size_t i=0;i<N;++i){offsets.add(selected.offsets[i]);if(selected.rule_ids[i][0])rules.add(selected.rule_ids[i]);else rules.add(nullptr);}
}
inline void terminalFeedbackJson(JsonObject object,const TerminalFeedback& t){
  object["policy_id"]="bounded-terminal-feedback-40-2-v1";
  object["active"]=t.active;object["trim_enabled"]=t.trim_enabled;
  object["axis"]=t.axis;object["index"]=t.index;object["sign"]=t.sign;
  object["trim_count"]=t.trim_count;object["offset_ticks"]=t.offset_ticks;
  object["waiting_acceptance"]=t.waiting_acceptance;
  object["original_motion_since"]=t.original_motion_since;object["original_deadline_ms"]=t.original_deadline_ms;
  object["last_drive_write_ms"]=t.last_drive_write_ms;object["last_drive_frame"]=t.last_drive_frame;
  object["last_observed_frame"]=t.last_observed_frame;
  object["quiet_tracking"]=t.quiet_tracking;object["quiet_since"]=t.quiet_since;object["quiet_frames"]=t.quiet_frames;
  auto low=object["quiet_low"].to<JsonArray>();auto high=object["quiet_high"].to<JsonArray>();
  for(size_t i=0;i<N;++i){low.add(t.quiet_low[i]);high.add(t.quiet_high[i]);}
  object["outcome"]=t.outcome;object["empty_gripper_closing"]=t.empty_gripper_closing;
}
inline bool homeFeedbackSelected(const HomeFeedback& h){return h.startup || h.original_deadline_ms!=0;}
inline void homeFeedbackJson(JsonObject object,const HomeFeedback& h){
  object["policy_id"]=h.startup?HOME_COMPENSATION_TABLE_ID:"bounded-home-feedback-40-2-v1";
  object["active"]=h.active;object["waiting_acceptance"]=h.waiting_acceptance;
  object["quiet_tracking"]=h.quiet_tracking;object["allow_empty_gripper_free_motion"]=h.allow_empty_gripper_free_motion;
  object["startup"]=h.startup;object["trim_count"]=h.trim_count;object["quiet_frames"]=h.quiet_frames;
  object["eligible_mask"]=h.eligible_mask;object["last_trim_mask"]=h.last_trim_mask;
  object["original_motion_since"]=h.original_motion_since;object["original_deadline_ms"]=h.original_deadline_ms;
  object["last_drive_write_ms"]=h.last_drive_write_ms;object["last_drive_frame"]=h.last_drive_frame;
  object["last_observed_frame"]=h.last_observed_frame;object["quiet_since"]=h.quiet_since;
  auto offsets=object["offsets_ticks"].to<JsonArray>();auto directions=object["directions"].to<JsonArray>();
  auto low=object["quiet_low"].to<JsonArray>();auto high=object["quiet_high"].to<JsonArray>();
  for(size_t i=0;i<N;++i){offsets.add(h.offsets_ticks[i]);directions.add(h.directions[i]);low.add(h.quiet_low[i]);high.add(h.quiet_high[i]);}
  object["outcome"]=h.outcome;
}
inline void stopEvidenceJson(JsonObject object,const StopEvidence& s){
  object["policy_id"]="fresh-position-hold-v1";object["active"]=s.active;object["verified"]=s.verified;
  object["observation_available"]=s.observation_available;object["observation_fresh"]=s.observation_fresh;
  object["observation_healthy"]=s.observation_healthy;object["mask"]=s.mask;
  object["requested_at"]=s.requested_at;object["observed_frame"]=s.observed_frame;
  object["observed_at"]=s.observed_at;object["verified_at"]=s.verified_at;object["stable_frames"]=s.stable_frames;
  auto goal=object["goal"].to<JsonArray>();auto reference=object["reference_goal"].to<JsonArray>();
  auto positions=object["positions"].to<JsonArray>();auto residual=object["residual_ticks"].to<JsonArray>();
  for(size_t i=0;i<N;++i){goal.add(s.goal[i]);reference.add(s.reference_goal[i]);positions.add(s.positions[i]);residual.add(s.residual_ticks[i]);}
  object["source"]=s.source;object["observation_error"]=s.observation_error;
}
inline void faultJson(JsonObject object,const Fault& f,bool compact_terminal_samples=false,bool omit_neutral_terminal=false) {
  const bool neutral_terminal=omit_neutral_terminal && f.terminal_feedback.axis<0 &&
      !f.terminal_feedback.active && std::strcmp(f.terminal_feedback.outcome,"none")==0;
  if(neutral_terminal)object["terminal_feedback"]=nullptr;
  else if((!homeFeedbackSelected(f.home_feedback) && std::strcmp(f.stop_evidence.source,"none")==0) || f.terminal_feedback.axis>=0)
    terminalFeedbackJson(object["terminal_feedback"].to<JsonObject>(),f.terminal_feedback);
  if(homeFeedbackSelected(f.home_feedback))homeFeedbackJson(object["home_feedback"].to<JsonObject>(),f.home_feedback);
  else object["home_feedback"]=nullptr;
  if(std::strcmp(f.stop_evidence.source,"none")!=0)stopEvidenceJson(object["stop_evidence"].to<JsonObject>(),f.stop_evidence);
  else object["stop_evidence"]=nullptr;
  object["reason"]=f.reason;object["axis_index"]=f.index;
  if(f.index>=0)object["id"]=IDS[static_cast<size_t>(f.index)];else object["id"]=nullptr;
  object["at_ms"]=f.at;object["supply_mv"]=f.supply_mv;object["recoverable_at_capture"]=f.recoverable;
  if(f.visual_frame_seq){object["visual_frame_seq"]=f.visual_frame_seq;object["visual_observed_after_ms"]=f.visual_observed_after_ms;}
  auto initial=object["initial"].to<JsonArray>();auto target=object["target"].to<JsonArray>();
  auto command=object["command_target"].to<JsonArray>();
  object["compensation_ticks"]=f.compensation_ticks;
  boardCompensationJson(object["board_compensation"].to<JsonObject>(),f.board_compensation);
  object["compensation_rule"]=f.board_compensation.applied()?(std::strcmp(f.board_compensation.source_mode,"home_auto")==0?"home_pose_40_2_v1":COMPENSATION_RULE):"none";
  auto positions=object["positions"].to<JsonArray>();auto samples=object["samples"].to<JsonArray>();
  for(size_t i=0;i<N;++i){
    initial.add(f.initial[i]);target.add(f.target[i]);command.add(f.command_target[i]);positions.add(f.positions[i]);
    if(compact_terminal_samples)liveFaultSampleJson(samples.add<JsonObject>(),f.frame.samples[i],IDS[i]);
    else sampleJson(samples.add<JsonObject>(),f.frame.samples[i],IDS[i]);
  }
  if(compact_terminal_samples)object["samples_format"]="captured_raw";
}
inline void statusJson(JsonObject s,Controller& c,uint32_t now) {
  s["protocol"]="arm-rebuild/1";s["firmware"]=VERSION;s["board"]="RoArm-M2";
  s["state"]=stateName(c.state);s["phase"]=c.activeMotion()?"moving":(c.state==State::Stopping?"verifying_stop":stateName(c.state));
  s["motion_kind"]=c.motion_kind;
  if(L0){
    const char* block=c.experimentBlock(now);
    s["experiment_block"]=block?block:"";
    if(c.startup_pair){
      const auto& pair=*c.startup_pair;
      auto observed=s["startup_pair"].to<JsonObject>();
      observed["main"]=pair[0];observed["follower"]=pair[1];
      observed["reference"]=STARTUP_PAIR_REFERENCE;
      observed["error_ticks"]=pair[0]+pair[1]-STARTUP_PAIR_REFERENCE;
    }
  }
  const bool home_selected=homeFeedbackSelected(c.homeFeedback());
  if(c.lease && c.verifiedHoldMask()==0x3f && !c.activeMotion()){
    auto drive=s["verified_drive"].to<JsonArray>();
    for(int value:c.holdGoals())drive.add(value);
  }
  if(c.home_result_frame){
    auto result=s["last_auto_home"].to<JsonObject>();
    result["frame"]=c.home_result_frame;
    result["elbow_before_wrist"]=c.elbow_before_wrist;
    result["elbow_before_jaw"]=c.elbow_before_jaw;
    auto pos=result["positions"].to<JsonArray>();
    auto err=result["error_ticks"].to<JsonArray>();
    for(size_t i=0;i<N;++i){pos.add(c.home_result[i]);err.add(c.home_result[i]-HOME[i]);}
  }
  const bool stop_selected=std::strcmp(c.stopEvidence().source,"none")!=0;
  if((!home_selected && !stop_selected) || c.terminalFeedback().axis>=0)
    terminalFeedbackJson(s["terminal_feedback"].to<JsonObject>(),c.terminalFeedback());
  if(home_selected)homeFeedbackJson(s["home_feedback"].to<JsonObject>(),c.homeFeedback());
  else s["home_feedback"]=nullptr;
  if(stop_selected)stopEvidenceJson(s["stop_evidence"].to<JsonObject>(),c.stopEvidence());
  else s["stop_evidence"]=nullptr;
  const bool trajectory_selected=c.motion_kind=="timed_trajectory";
  const bool compact_current=home_selected || c.terminalFeedback().axis>=0 || stop_selected || trajectory_selected;
  boardCompensationJson(s["board_compensation"].to<JsonObject>(),c.board_compensation);
  auto board=s["board_compensation"].as<JsonObject>();board["requested_mask"]=c.requestedMask();
  auto requested=board["requested_targets"].to<JsonArray>();auto commands=board["command_targets"].to<JsonArray>();
  for(size_t i=0;i<N;++i){requested.add(c.target[i]);commands.add(c.command_target[i]);}
  const auto& window=c.visualWindow();
  if(trajectory_selected)trajectoryJson(s["trajectory"].to<JsonObject>(),c.timedTrajectory(),now);
  else s["trajectory"]=nullptr;
  s["last_trajectory_id"]=c.timedTrajectory().id;
  if(window.active || c.lease){
    s["board_time_ms"]=now;s["feedback_number"]=c.frame.number;
  }
  if(window.active){
    auto visual=s["visual"].to<JsonObject>();visual["active"]=true;visual["frame_seq"]=window.frame_seq;
    visual["goal_pending"]=window.goal_pending;visual["settled"]=c.visualSettled(now);
  }
  s["powered"]=c.powered;s["supply_mv"]=c.supply_mv;s["stationary"]=c.feedbackValid(now) && c.stationary;s["reached"]=c.feedbackValid(now) && c.reached;
  s["torque_on"]=c.feedbackValid(now) && c.torqueOn();s["lease"]=c.lease;s["recoverable"]=!L0 && c.recoverable(now);s["reason"]=c.reason;
  s["feedback_valid"]=c.feedbackValid(now);s["feedback_age_ms"]=c.feedbackAge(now);
  s["saved_at"]=SAVED_AT;s["home_hash"]=HOME_HASH;s["profile_verified"]=c.profileVerified(now);s["profile_configured"]=c.profileConfigured();
  s["hardware_verified"]=false;s["fault_active"]=c.faultActive();
  s["fault_event_id"]=c.latestFaultEventId();
  s["gripper_contact_pending"]=c.gripperContactPending();
  s["target_writes"]=c.target_writes;s["hold_writes"]=c.hold_writes;s["startup_attempts"]=c.startup_attempts;
  auto ids=s["ids"].to<JsonArray>();auto home=s["home"].to<JsonArray>();auto positions=s["positions"].to<JsonArray>();
  auto speeds=s["speeds"].to<JsonArray>();auto moving=s["moving"].to<JsonArray>();auto torques=s["torques"].to<JsonArray>();
  auto limits=s["limits"].to<JsonArray>();auto samples=s["samples"].to<JsonArray>();
  s["samples_format"]=(c.fault.present || compact_current)?"current_raw":"full";
  for(size_t i=0;i<N;++i){
    ids.add(IDS[i]);home.add(HOME[i]);positions.add(c.frame.samples[i].position);speeds.add(c.frame.samples[i].speed);
    moving.add(c.frame.samples[i].moving);torques.add(c.frame.samples[i].torque);
    auto limit=limits.add<JsonArray>();limit.add(c.limits[i].low);limit.add(c.limits[i].high);
    if(c.fault.present || compact_current)liveFaultSampleJson(samples.add<JsonObject>(),c.frame.samples[i],IDS[i]);
    else sampleJson(samples.add<JsonObject>(),c.frame.samples[i],IDS[i]);
  }
  if(c.fault.present){
    // A legacy first fault can outlive its motion mode. The current selected
    // feedback mode needs the same UART budget as a feedback-captured fault.
    const bool compact_fault=compact_current || c.fault.terminal_feedback.axis>=0 || homeFeedbackSelected(c.fault.home_feedback);
    faultJson(s["fault"].to<JsonObject>(),c.fault,compact_fault,trajectory_selected);
    // The complete first-fault reason, timestamp and raw evidence are already
    // under fault. Refer to that immutable object without repeating scalars.
    if(c.reason!=c.fault.reason){auto first=s["first_fault"].to<JsonObject>();first["evidence_field"]="fault";}
  }
  else s["fault"]=nullptr;
  auto capabilities=s["capabilities"].to<JsonArray>();
  for(auto value:{"saved_absolute_home","six_servo_sync","paired_shoulder","single_hold_stop",
                  "persistent_power_cycle_guard","fault_events","verified_target_hold"})capabilities.add(value);
  if(L0){
    for(auto value:{"sync_home_once","experiment_l0","trajectory_hold_evidence","jog","poll","home","grip","fast_snapshot"})capabilities.add(value);
  }else{
    for(auto value:{"full_endpoint_press","explicit_recovery","feedback_completion","absolute_pose_motion",
                    "bounded_visual_updates","settled_axis_probe","settled_visual_motion","id13_offset_calibration",
                    "absolute_axis_motion","explicit_shoulder_compensation","explicit_axis_compensation",
                    "board_measured_compensation","bounded_terminal_feedback_correction","factory_home_once"})
      capabilities.add(value);
  }
  capabilities.add("verified_stop_position");
  capabilities.add("timed_trajectory_v1");
  capabilities.add("fast908_v1");
}
inline void safetyJson(JsonDocument& reply,Controller& c,uint32_t now){
  // Static provenance belongs in diagnostics, leaving space for first-fault
  // raw evidence in every full status reply at the existing UART deadline.
  reply["profile_source"]="official_public_provisional";
  auto features=reply["features"].to<JsonArray>();
  features.add("gripper_contact_guard");features.add("manufacturer_servo_protection_only");
  features.add("gripper_force_diagnostics");
  auto gripper=reply["gripper"].to<JsonObject>();gripper["state"]=c.gripperContactPending()?"contact_pending":"clear";
  const auto& contact=c.gripperContact();
  if(contact.present){
    auto evidence=gripper["evidence"].to<JsonObject>();evidence["at_ms"]=contact.at;evidence["initial"]=contact.initial;evidence["target"]=contact.target;
    sampleJson(evidence["sample"].to<JsonObject>(),contact.sample,IDS[5]);
  }else gripper["evidence"]=nullptr;
  // The existing validated 0..70 read already includes the volatile limit.
  // Observation does not establish that a write would safely limit grip force.
  const auto& sample=c.frame.samples[5];
  const bool register_evidence=c.feedbackValid(now) && sample.valid && sample.transport_error==TransportError::None && sample.packet_size==77;
  auto grip_force=reply["grip_force"].to<JsonObject>();
  grip_force["state"]="unverified";grip_force["enabled"]=false;grip_force["id"]=IDS[5];
  grip_force["evidence_valid"]=register_evidence;grip_force["at_ms"]=sample.at;grip_force["units"]="raw_register";
  grip_force["reason"]=register_evidence?"runtime_limit_effect_unverified":"feedback_unavailable";
  if(register_evidence){
    grip_force["model"]=sample.model;
    auto firmware=grip_force["firmware_bytes"].to<JsonArray>();for(auto byte:sample.firmware_bytes)firmware.add(byte);
    constexpr size_t response_data_offset=5,torque_limit_address=48;
    const auto low=sample.packet[response_data_offset+torque_limit_address],high=sample.packet[response_data_offset+torque_limit_address+1];
    grip_force["runtime_torque_limit"]=static_cast<unsigned>(low)|(static_cast<unsigned>(high)<<8);
    auto raw=grip_force["runtime_torque_limit_raw"].to<JsonArray>();raw.add(low);raw.add(high);
  }else{
    grip_force["model"]=nullptr;grip_force["firmware_bytes"]=nullptr;
    grip_force["runtime_torque_limit"]=nullptr;grip_force["runtime_torque_limit_raw"]=nullptr;
  }
  // Keep precision diagnostics out of the frequent status/heartbeat response.
  // Registers are already in the read-only full sample; no parameter writes.
  auto precision=reply["motion_precision"].to<JsonObject>();
  precision["feedback_valid"]=c.feedbackValid(now);
  precision["verified_hold_mask"]=c.verifiedHoldMask();
  precision["requested_mask"]=c.requestedMask();
  precision["arrival_tolerance_ticks"]=POSITION_TOLERANCE;
  precision["compensation_ticks"]=c.compensation_ticks;
  precision["compensation_rule"]=c.board_compensation.applied()?(std::strcmp(c.board_compensation.source_mode,"home_auto")==0?"home_pose_40_2_v1":COMPENSATION_RULE):"none";
  auto axes=precision["axes"].to<JsonArray>();
  for(size_t i=0;i<N;++i){
    const auto& s=c.frame.samples[i];auto axis=axes.add<JsonObject>();
    const bool valid=c.feedbackValid(now) && s.valid;
    const bool full=valid && s.transport_error==TransportError::None && s.packet_size==77;
    axis["id"]=IDS[i];axis["valid"]=valid;axis["sample_at_ms"]=s.at;
    if(c.requestedMask()&(1<<i)){
      axis["requested_target"]=c.target[i];axis["command_target"]=c.command_target[i];
      axis["compensation_ticks"]=c.command_target[i]-c.target[i];
    }else{axis["requested_target"]=nullptr;axis["command_target"]=nullptr;axis["compensation_ticks"]=0;}
    if(valid){
      axis["position"]=s.position;axis["goal_register"]=s.goal_position;
      axis["goal_residual_ticks"]=s.position-s.goal_position;
      if(c.requestedMask()&(1<<i)){
        axis["requested_residual_ticks"]=s.position-c.target[i];
        axis["command_residual_ticks"]=s.position-c.command_target[i];
      }else{axis["requested_residual_ticks"]=nullptr;axis["command_residual_ticks"]=nullptr;}
    }else{
      axis["position"]=nullptr;axis["goal_register"]=nullptr;
      axis["goal_residual_ticks"]=nullptr;axis["requested_residual_ticks"]=nullptr;axis["command_residual_ticks"]=nullptr;
    }
    if(c.verifiedHoldMask()&(1<<i))axis["verified_hold_target"]=c.holdGoals()[i];
    else axis["verified_hold_target"]=nullptr;
    auto parameters=axis["parameters"].to<JsonObject>();
    const char* names[]={"p","d","i","cw_deadband","ccw_deadband"};
    const size_t addresses[]={21,22,23,26,27};
    for(size_t j=0;j<5;++j){if(full)parameters[names[j]]=s.packet[5+addresses[j]];else parameters[names[j]]=nullptr;}
    if(full){
      parameters["runtime_torque_limit"]=unsigned(s.packet[53])|(unsigned(s.packet[54])<<8);
    }else{parameters["runtime_torque_limit"]=nullptr;}
  }
}
// New feedback-mode replies stay inside a conservative 115200-baud budget.
// A size failure is an uncertain acknowledgement, never proof of no write.
inline void packRawSampleRows(JsonObject object){
  const char* format=object["samples_format"]|"";
  const bool current=std::strcmp(format,"current_raw")==0;
  if(!current && std::strcmp(format,"captured_raw")!=0)return;
  JsonDocument rows;auto packed=rows.to<JsonArray>();
  constexpr const char* digits="0123456789abcdef";
  for(JsonObjectConst sample:object["samples"].as<JsonArrayConst>()){
    auto row=packed.add<JsonArray>();
    for(const char* key:{"id","valid","error","at_ms"})row.add(sample[key]);
    std::string hex;hex.reserve(30);
    for(uint8_t byte:sample["raw"].as<JsonArrayConst>()){
      hex.push_back(digits[byte>>4]);hex.push_back(digits[byte&15]);
    }
    row.add(hex);
    if(!sample["valid"].as<bool>()){row.add(sample["transport_error"]);row.add(sample["packet_len"]);}
  }
  object["samples"].set(packed);
  object["samples_format"]=current?"current_raw_rows_v1":"captured_raw_rows_v1";
}
inline void packStopEvidenceRows(JsonObject object){
  const auto evidence=object["stop_evidence"].as<JsonObjectConst>();
  if(std::strcmp(evidence["policy_id"]|"","fresh-position-hold-v1")!=0)return;
  JsonDocument packed;packed["format"]="fresh-position-hold-rows-v1";
  auto values=packed["values"].to<JsonArray>();
  for(const char* key:{"active","verified","observation_available","observation_fresh","observation_healthy",
      "mask","requested_at","observed_frame","observed_at","verified_at","stable_frames","goal",
      "positions","residual_ticks","reference_goal","source","observation_error"})values.add(evidence[key]);
  object["stop_evidence"].set(packed);
}
inline void boundTerminalReply(JsonDocument& reply){
  constexpr size_t maximum_bytes_including_newline=5700;
  if(measureJson(reply)+1<=maximum_bytes_including_newline)return;
  const auto status=reply["status"].as<JsonObjectConst>();
  const auto captured=reply["evidence"].as<JsonObjectConst>();
  const bool precision=(status["terminal_feedback"]["axis"]|-1)>=0 ||
      (captured["terminal_feedback"]["axis"]|-1)>=0 || status["home_feedback"].is<JsonObjectConst>() ||
      captured["home_feedback"].is<JsonObjectConst>() || status["stop_evidence"].is<JsonObjectConst>();
  if(!precision && !status["fault"].is<JsonObjectConst>())return;
  // Losslessly pack only the already compact raw samples. All current state,
  // captured policy/targets and stop evidence stay intact. fault_event's full
  // sample representation is never packed by this path.
  auto current=reply["status"].as<JsonObject>();
  packRawSampleRows(current);
  packRawSampleRows(current["fault"].as<JsonObject>());
  packRawSampleRows(reply["evidence"].as<JsonObject>());
  if(measureJson(reply)+1<=maximum_bytes_including_newline)return;
  // Current and captured stops are encoded independently: after a failed stop
  // their observations may differ and neither may be replaced by the other.
  packStopEvidenceRows(current);
  packStopEvidenceRows(current["fault"].as<JsonObject>());
  if(measureJson(reply)+1<=maximum_bytes_including_newline)return;
  // Preserve fault and stop evidence ahead of optional timing telemetry.
  auto trace=current["trajectory"].as<JsonObject>();
  if(!trace["response_wait"].isNull()){
    trace.remove("response_wait");
    if(measureJson(reply)+1<=maximum_bytes_including_newline)return;
  }
  const uint32_t seq=reply["seq"]|0u,event_id=status["fault_event_id"]|0u;
  reply.clear();reply["seq"]=seq;reply["ok"]=false;reply["error"]="terminal_reply_too_large";
  reply["command_may_have_executed"]=true;reply["fault_event_id"]=event_id;
}
class Protocol {
  Controller& controller;uint32_t last_seq=0,epoch=0;uint64_t boot_nonce;
  std::string session_id;
  void sessionStatus(JsonDocument& reply){reply["status"]["session_id"]=session_id;}
  static bool yes(JsonVariantConst value){return value.is<bool>() && value.as<bool>();}
  void eventReply(JsonDocument& reply,uint32_t seq,JsonVariantConst requested_id,const char* error){
    reply.clear();reply["seq"]=seq;reply["ok"]=false;reply["error"]=error;reply["evidence"]=nullptr;
    if(requested_id.is<uint32_t>())reply["event_id"]=requested_id.as<uint32_t>();else reply["event_id"]=nullptr;
  }
  void safetyReply(JsonDocument& reply,uint32_t seq,const char* error,uint32_t now){
    reply.clear();reply["seq"]=seq;reply["ok"]=error==nullptr;
    if(error)reply["error"]=error;else{reply["error"]=nullptr;safetyJson(reply,controller,now);}
  }
public:
  explicit Protocol(Controller& c,uint64_t nonce=0x735144cc928fab01ULL):controller(c),boot_nonce(nonce){}
  bool normalHoldObservationAllowed(const JsonDocument& request,uint32_t) const {
    if(!request.is<JsonObjectConst>() || !request["seq"].is<uint32_t>() ||
       request["seq"].as<uint32_t>()==0 || !request["op"].is<const char*>())return false;
    const char* op=request["op"];
    const bool release=std::strcmp(op,"release")==0;
    if(!release && std::strcmp(op,"end")!=0)return false;
    if(release && (request["seq"].as<uint32_t>()<=last_seq || session_id.empty() ||
       !request["session_id"].is<const char*>() || session_id!=request["session_id"].as<const char*>()))return false;
    return controller.state==State::Manual && controller.lease &&
           controller.activeMotion() && !controller.faultActive();
  }
  void snapshot(JsonDocument& reply,uint32_t seq,const Result& result){
    reply.clear();reply["seq"]=seq;reply["ok"]=result.ok;
    if(result.error)reply["error"]=std::string(result.error);else reply["error"]=nullptr;
    auto p=reply["p"].to<JsonArray>(), goal=reply["goal"].to<JsonArray>(), target=reply["target"].to<JsonArray>();
    for(size_t i=0;i<N;++i){
      p.add(controller.frame.samples[i].position);goal.add(controller.command_target[i]);target.add(controller.target[i]);
    }
    const auto& t=controller.timedTrajectory();
    reply["state"]=stateName(controller.state);reply["reason"]=controller.reason;
    reply["lease"]=controller.lease;reply["active"]=controller.activeMotion();reply["fault"]=controller.faultActive();
    reply["frame"]=controller.frame.number;reply["verified"]=controller.stopEvidence().verified;
    reply["voltage"]=controller.supply_mv;reply["traj"]=t.state;reply["id"]=t.id;reply["count"]=t.count;
  }
  void reject(JsonDocument& reply,const char* error,uint32_t now,uint32_t seq=0){
    reply.clear();reply["seq"]=seq;reply["ok"]=false;reply["error"]=error;statusJson(reply["status"].to<JsonObject>(),controller,now);sessionStatus(reply);
  }
  void process(JsonDocument& request,JsonDocument& reply,uint32_t now){
    const bool event_request=request["op"].is<const char*>() && std::strcmp(request["op"].as<const char*>(),"fault_event")==0;
    const bool diagnostic_request=request["op"].is<const char*>() && std::strcmp(request["op"].as<const char*>(),"safety")==0;
    if(!request.is<JsonObject>() || !request["seq"].is<uint32_t>() || request["seq"].as<uint32_t>()==0 || !request["op"].is<const char*>()){
      if(event_request)eventReply(reply,0,request["event_id"],"invalid_request");else if(diagnostic_request)safetyReply(reply,0,"invalid_request",now);else reject(reply,"invalid_request",now);return;
    }
    uint32_t seq=request["seq"].as<uint32_t>();const char* op=request["op"];
    bool safety=std::strcmp(op,"stop")==0 || std::strcmp(op,"end")==0 || std::strcmp(op,"cancel")==0;
    bool idle_hello=std::strcmp(op,"hello")==0 && !controller.lease && !controller.activeMotion() && controller.state!=State::Checking && controller.state!=State::Stopping;
    bool read_only=std::strcmp(op,"hello")==0 || std::strcmp(op,"status")==0 || event_request || diagnostic_request;
    if(!read_only && !safety && (session_id.empty() || !request["session_id"].is<const char*>() || session_id!=request["session_id"].as<const char*>())){
      reject(reply,"session_mismatch",now,seq);return;
    }
    if(seq<=last_seq && !safety && !idle_hello){if(event_request)eventReply(reply,seq,request["event_id"],"sequence_replayed");else if(diagnostic_request)safetyReply(reply,seq,"sequence_replayed",now);else reject(reply,"sequence_replayed",now,seq);return;}
    if(idle_hello){char nonce[32];++epoch;std::snprintf(nonce,sizeof(nonce),"%08lx%08lx%08lx",static_cast<unsigned long>(boot_nonce>>32),static_cast<unsigned long>(boot_nonce&0xffffffff),static_cast<unsigned long>(epoch));session_id=nonce;}
    if(idle_hello || seq>last_seq)last_seq=seq;
    if(diagnostic_request){safetyReply(reply,seq,nullptr,now);return;}
    if(event_request){
      if(!request["event_id"].is<uint32_t>() || request["event_id"].as<uint32_t>()==0){eventReply(reply,seq,request["event_id"],"invalid_event_id");return;}
      uint32_t id=request["event_id"].as<uint32_t>();const Fault* event=controller.faultEvent(id);
      if(!event){eventReply(reply,seq,request["event_id"],id<=controller.latestFaultEventId()?"fault_event_evicted":"fault_event_not_found");return;}
      reply.clear();reply["seq"]=seq;reply["ok"]=true;reply["error"]=nullptr;reply["event_id"]=id;
      faultJson(reply["evidence"].to<JsonObject>(),*event);return;
    }
    Confirm confirmation{yes(request["confirm"]),yes(request["workspace_clear"]),yes(request["physical_stop_ready"]),yes(request["full_range"])};
    Result result{true,nullptr};
    if(std::strcmp(op,"hello")==0 || std::strcmp(op,"status")==0){}
    else if(std::strcmp(op,"begin")==0)result=controller.begin(confirmation,now);
    else if(std::strcmp(op,"poll")==0){
      if(controller.lease)result=controller.heartbeat(now);
      snapshot(reply,seq,result);return;
    }
    else if(std::strcmp(op,"home")==0)result=controller.requestedHome(now);
    else if(std::strcmp(op,"grip")==0)
      result=request["tick"].is<int>()?controller.grip(request["tick"],now):Result{false,"invalid_grip"};
    else if(!L0 && std::strcmp(op,"recover")==0)result=controller.recover(confirmation,now);
    else if(std::strcmp(op,"heartbeat")==0)result=controller.heartbeat(now);
    else if(std::strcmp(op,"release")==0)result=controller.release(now);
    else if(std::strcmp(op,"stop")==0 || std::strcmp(op,"end")==0)result=controller.end(now);
    else if(std::strcmp(op,"cancel")==0)result=controller.end(now,true);
    else if(std::strcmp(op,"jog")==0){
      std::array<int,4> velocity{};
      bool valid=request["v"].is<JsonArray>() && request["v"].size()==4;
      for(size_t i=0;valid && i<4;++i){
        valid=request["v"][i].is<int>();
        if(valid)velocity[i]=request["v"][i].as<int>();
      }
      result=valid?controller.jog(velocity,now):Result{false,"invalid_jog"};
      if(result.ok){
        if(yes(request["fast"])){snapshot(reply,seq,result);return;}
        reply.clear();reply["seq"]=seq;reply["ok"]=true;reply["error"]=nullptr;
        auto positions=reply["p"].to<JsonArray>();
        for(const auto& sample:controller.frame.samples)positions.add(sample.position);
        return;
      }
      if(controller.timedTrajectory().active && controller.timedTrajectory().jog)controller.end(now);
    }
    else if(std::strcmp(op,"trajectory_begin")==0){
      std::array<int,N> start{};bool valid=request["start_ticks"].is<JsonArray>() && request["start_ticks"].size()==N;
      if(valid)for(size_t i=0;i<N;++i){if(!request["start_ticks"][i].is<int>()){valid=false;break;}start[i]=request["start_ticks"][i].as<int>();}
      if(!valid || !request["trajectory_id"].is<uint32_t>() || !request["speed"].is<int>() ||
         !request["acceleration"].is<int>() || !request["duration_ms"].is<uint32_t>() ||
         (!request["start_delay_ms"].isUnbound() && !request["start_delay_ms"].is<uint32_t>()))result={false,"invalid_trajectory"};
      else result=controller.trajectoryBegin(request["trajectory_id"],start,request["speed"],request["acceleration"],
                                            request["start_delay_ms"]|1000u,request["duration_ms"],now);
    }
    else if(std::strcmp(op,"trajectory_append")==0){
      std::array<TrajectoryPoint,TRAJECTORY_BATCH> points{};
      bool valid=request["trajectory_id"].is<uint32_t>() && request["points"].is<JsonArray>() &&
                 request["points"].size()<=TRAJECTORY_BATCH && request["final"].is<bool>();
      const size_t count=valid?request["points"].size():0;
      if(valid)for(size_t p=0;p<count;++p){
        auto point=request["points"][p];
        if(!point["point_seq"].is<uint32_t>() || !point["t_ms"].is<uint32_t>() || !point["targets"].is<JsonArray>() || point["targets"].size()!=N){valid=false;break;}
        points[p].point_seq=point["point_seq"];points[p].t_ms=point["t_ms"];
        for(size_t i=0;i<N;++i){if(!point["targets"][i].is<int>()){valid=false;break;}points[p].targets[i]=point["targets"][i].as<int>();}
        if(!valid)break;
      }
      if(!valid)result={false,"invalid_trajectory_points"};
      else result=controller.trajectoryAppend(request["trajectory_id"],points.data(),count,request["final"],now);
    }
    else if(L0)result={false,"experiment_operation_forbidden"};
    else if(std::strcmp(op,"home_feedback")==0 || std::strcmp(op,"home")==0){
      result={false,"factory_home_startup_only"};
    }
    else if(std::strcmp(op,"visual_begin")==0){
      bool valid=request["bounds"].is<JsonArray>() && request["bounds"].size()==N;
      std::array<Limit,N> bounds{};
      if(valid)for(size_t i=0;i<N;++i){
        auto pair=request["bounds"][i];
        if(!pair.is<JsonArray>() || pair.size()!=2 || !pair[0].is<int>() || !pair[1].is<int>()){valid=false;break;}
        bounds[i]={pair[0].as<int>(),pair[1].as<int>()};
      }
      if(!valid)result={false,"invalid_visual_window"};
      else if(!request["speed"].is<int>() || !request["acceleration"].is<int>())result={false,"invalid_visual_motion"};
      else result=controller.visualBegin(yes(request["confirm_visual_updates"]),bounds,request["speed"],request["acceleration"],now);
    }
    else if(std::strcmp(op,"visual_update")==0){
      bool valid=request["targets"].is<JsonArray>() && request["targets"].size()==N;
      std::array<int,N> goals{};
      if(valid)for(size_t i=0;i<N;++i){if(!request["targets"][i].is<int>()){valid=false;break;}goals[i]=request["targets"][i].as<int>();}
      if(!valid || !request["frame_seq"].is<uint32_t>() || !request["observed_after_ms"].is<uint32_t>())result={false,"invalid_visual_update"};
      else result=controller.visualUpdate(goals,request["frame_seq"],request["observed_after_ms"],now);
    }
    else if(std::strcmp(op,"visual_finish")==0)result=controller.visualFinish(now);
    else if(std::strcmp(op,"move_axis_feedback")==0){
      int axis=-1;const char* axis_name=request["axis"]|"";
      const char* axes[]={"base","shoulder","elbow","wrist","gripper"};
      for(int i=0;i<5;++i)if(std::strcmp(axes[i],axis_name)==0)axis=i;
      if(!request["target"].is<int>() || !request["speed"].is<int>() || !request["acceleration"].is<int>())result={false,"invalid_motion"};
      else if(!request["compensation_ticks"].isUnbound())result={false,"terminal_host_compensation_forbidden"};
      else if(!request["empty_gripper_free_motion"].isUnbound() && !request["empty_gripper_free_motion"].is<bool>())result={false,"invalid_empty_gripper_free_motion"};
      else result=controller.moveAxisFeedback(axis,request["target"],request["speed"],request["acceleration"],now,yes(request["empty_gripper_free_motion"]));
    }
    else if(std::strcmp(op,"move_axis")==0){
      int axis=-1;const char* axis_name=request["axis"]|"";
      const char* axes[]={"base","shoulder","elbow","wrist","gripper"};
      for(int i=0;i<5;++i)if(std::strcmp(axes[i],axis_name)==0)axis=i;
      if(!request["target"].is<int>() || !request["speed"].is<int>() || !request["acceleration"].is<int>())result={false,"invalid_motion"};
      else if(!request["compensation_ticks"].isUnbound() && !request["compensation_ticks"].is<int>())result={false,"invalid_compensation"};
      else result=controller.moveAxis(axis,request["target"],request["speed"],request["acceleration"],now,request["compensation_ticks"].isUnbound()?std::nullopt:std::optional<int>(request["compensation_ticks"].as<int>()));
    }
    else if(std::strcmp(op,"probe_axis")==0){
      int axis=-1;const char* axis_name=request["axis"]|"";
      const char* axes[]={"base","shoulder","elbow","wrist"};
      for(int i=0;i<4;++i)if(std::strcmp(axes[i],axis_name)==0)axis=i;
      if(!request["target"].is<int>() || !request["speed"].is<int>() || !request["acceleration"].is<int>())result={false,"invalid_probe"};
      else result=controller.probeAxis(axis,request["target"],request["speed"],request["acceleration"],yes(request["confirm_probe"]),now);
    }
    else if(std::strcmp(op,"move_pose")==0){
      bool valid=request["targets"].is<JsonArray>() && request["targets"].size()==N;
      std::array<int,N> goals{};
      if(valid)for(size_t i=0;i<N;++i){
        if(!request["targets"][i].is<int>()){valid=false;break;}
        goals[i]=request["targets"][i].as<int>();
      }
      if(!valid)result={false,"invalid_pose"};
      else if(!request["speed"].is<int>() || !request["acceleration"].is<int>())result={false,"invalid_motion"};
      else result=controller.movePose(goals,request["speed"],request["acceleration"],now);
    }
    else if(std::strcmp(op,"press")==0){
      int axis=-1;const char* axis_name=request["axis"]|"";
      const char* axes[]={"base","shoulder","elbow","wrist","gripper"};for(int i=0;i<5;++i)if(std::strcmp(axes[i],axis_name)==0)axis=i;
      if(!request["direction"].is<int>() || !request["speed"].is<int>() || !request["acceleration"].is<int>())result={false,"invalid_motion"};
      else result=controller.press(axis,request["direction"],request["speed"],request["acceleration"],now);
    }else result={false,"unknown_operation"};
    if(yes(request["fast"]) && !read_only){snapshot(reply,seq,result);return;}
    reply.clear();reply["seq"]=seq;reply["ok"]=result.ok;if(result.error)reply["error"]=std::string(result.error);else reply["error"]=nullptr;
    statusJson(reply["status"].to<JsonObject>(),controller,now);
    sessionStatus(reply);
    const bool compact_trajectory=result.ok && yes(request["compact_trajectory"]) && controller.timedTrajectory().active &&
       (std::strcmp(op,"trajectory_begin")==0 || std::strcmp(op,"trajectory_append")==0 || std::strcmp(op,"heartbeat")==0 || std::strcmp(op,"status")==0);
    const bool compact_visual=result.ok && yes(request["compact_visual"]) && controller.visualWindow().active &&
       (std::strcmp(op,"visual_begin")==0 || std::strcmp(op,"visual_update")==0 || std::strcmp(op,"heartbeat")==0 || std::strcmp(op,"status")==0);
    if((compact_trajectory || compact_visual) && !controller.faultActive()){
      auto status=reply["status"].as<JsonObject>();
      // Negotiated deltas contain EVERY live safety field. Only immutable
      // session identity/configuration and the already delivered first-fault
      // payload are retained by the client. Fault/stop replies remain full.
      for(const char* key:{"protocol","firmware","board","saved_at","home","home_hash","ids","capabilities",
                           "profile_configured","profile_source","hardware_verified","fault","first_fault","last_auto_home","startup_pair","last_trajectory_id"})status.remove(key);
      if(!compact_trajectory){status.remove("terminal_feedback");status.remove("home_feedback");status.remove("stop_evidence");}
      status["samples_format"]="current_raw";
      auto samples=status["samples"].to<JsonArray>();
      for(size_t i=0;i<N;++i)liveFaultSampleJson(samples.add<JsonObject>(),controller.frame.samples[i],IDS[i]);
      reply["status_delta"]=status;reply.remove("status");
    }
  }
};
}
