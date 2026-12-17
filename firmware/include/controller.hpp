#pragma once
#include <array>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <optional>
#include "board_compensation.hpp"
#include "home_policy_identity.hpp"
#include "terminal_feedback.hpp"
#include "home_feedback.hpp"
#include "timed_trajectory.hpp"

namespace arm {
constexpr size_t N = 6;
constexpr std::array<uint8_t, N> IDS{{11,12,13,14,15,1}};
#ifdef EXPERIMENT_L0
constexpr bool L0=true;
// Use the paired drive convention, not the old post-calibration readback.
constexpr std::array<int, N> HOME{{2047,2047,4096-2047,2047,2559,2514}};
constexpr const char* SAVED_AT = "2026-12-14T23:55:00+08:00";
constexpr const char* VERSION = "2.0.0-rc.9-dev.54-arm2";
#else
constexpr bool L0=false;
constexpr std::array<int, N> HOME{{2047,2047,2048,2047,2047,2514}};
constexpr const char* SAVED_AT = "2026-12-14T00:00:00+08:00";
constexpr const char* VERSION = "2.0.0-rc.9-dev.43";
#endif
constexpr int HOME_PAIR_REFERENCE = HOME[1]+HOME[2];
// Experimental reference for logging, not a drive target or acceptance gate.
constexpr int STARTUP_PAIR_REFERENCE = 4090;
constexpr int AUTO_HOME_PAIR_TOLERANCE = 16;
constexpr const char* COMPENSATION_RULE = "board_exact_target_40_2_v1";
constexpr uint32_t PROBE_SETTLE_MS = 2000;
constexpr uint32_t LEASE_MS = 900, FRESH_MS = 250, STOP_MS = 2500, STARTUP_CHECK_MS = 3000;
constexpr int POSITION_TOLERANCE = 8, PAIR_TOLERANCE = 48;
inline uint32_t elapsed(uint32_t now, uint32_t then) { return now - then; }
struct Limit { int low=0, high=4095; };
enum class TransportError { None, NotSampled, Timeout, Length, Header, Id, Checksum, Transmit, RxOverflow };
inline const char* transportErrorName(TransportError error){
  switch(error){case TransportError::None:return "none";case TransportError::NotSampled:return "not_sampled";
    case TransportError::Timeout:return "timeout";case TransportError::Length:return "length";case TransportError::Header:return "header";
    case TransportError::Id:return "id";case TransportError::Checksum:return "checksum";case TransportError::Transmit:return "transmit";
    case TransportError::RxOverflow:return "rx_overflow";}return "unknown";
}
struct Sample {
  bool valid=false, moving=false, torque=false;
  int position=0, speed=0, voltage_mv=0, temperature=0, current=0, load=0;
  int mode=-1, eeprom_min=-1, eeprom_max=-1, error=0;
  int model=-1;
  int goal_position=-1;
  std::array<uint8_t,3> firmware_bytes{};
  uint32_t at=0;
  std::array<uint8_t, 15> raw{};
  std::array<uint8_t,77> packet{};
  uint8_t packet_size=0;
  TransportError transport_error=TransportError::NotSampled;
};
struct Frame { std::array<Sample,N> samples{}; uint32_t at=0, number=0, duration=0; };
struct Profile {
  bool verified=false;
  std::array<Limit,N> limits{{{0,4095},{949,3071},{1023,3151},{512,3097},{0,0},{0,0}}};
};
enum class Cycle : uint8_t { Invalid=0, Armed=1, Consumed=2 };
struct Hardware {
  virtual ~Hardware() = default;
  virtual bool targets(const std::array<int,N>& goal, uint8_t mask, int speed, int acceleration)=0;
  virtual bool torqueOn()=0;
#ifdef EXPERIMENT_L0
  virtual bool syncHome(const std::array<int,N>&){return false;}
#endif
  virtual bool followerTorque(bool) {return false;}
  virtual bool calibrateFollower() {return false;}
  virtual Cycle loadCycle()=0;
  virtual bool saveCycle(Cycle value)=0;
};
enum class State { WaitingPower, Checking, Homing, Ready, Manual, Stopping, Fault, Cancelled };
inline const char* stateName(State state) {
  switch(state) {
    case State::WaitingPower:return "waiting_power"; case State::Checking:return "checking";
    case State::Homing:return "homing"; case State::Ready:return "ready";
    case State::Manual:return "manual"; case State::Stopping:return "stopping";
    case State::Fault:return "fault"; case State::Cancelled:return "cancelled";
  } return "fault";
}
struct Fault {
  bool present=false, recoverable=false;
  std::string reason;
  int index=-1;
  uint32_t at=0;
  int supply_mv=0;
  std::array<int,N> initial{}, target{}, command_target{}, positions{};
  int compensation_ticks=0;
  CompensationSelection board_compensation{};
  TerminalFeedback terminal_feedback{};
  HomeFeedback home_feedback{};
  StopEvidence stop_evidence{};
  Frame frame{};
  uint32_t visual_frame_seq=0,visual_observed_after_ms=0;
};
struct Result { bool ok; const char* error; };
struct Confirm { bool confirm=false, workspace=false, physical_stop=false, full_range=false; };
struct GripperContact {
  bool present=false;
  uint32_t at=0;
  int initial=0,target=0;
  Sample sample{};
};
struct VisualWindow {
  bool active=false,goal_pending=false,has_goal=false;
  uint32_t started=0,updated=0,written=0,observed_after=0,frame_seq=0,last_feedback=0;
  std::array<Limit,N> bounds{};
  std::array<int,N> signs{},best_positions{},reversals{};
  std::array<uint32_t,N> stalled_ms{};
  int speed=40,acceleration=2;
};

class Controller {
  struct FaultEvent {uint32_t id=0;Fault evidence{};};
  static constexpr size_t FAULT_EVENT_CAPACITY=8;
  Hardware& hw;
  Profile profile;
  Cycle cycle;
  bool supply_valid=false, on_tracking=false, off_tracking=false, startup_pending=false;
  bool pending_lease=false, stop_keep_lease=false, stop_cancel=false;
  bool stop_hold_latched=false, stop_write_ok=false, stopping_fault=false;
  bool current_fault_recoverable=false;
  bool current_fault=false;
  bool gripper_contact_pending=false;
  GripperContact gripper_contact{};
  bool pending_home_acceptance=false;
  uint8_t acceptance_mask=0x3f;
  bool probe_motion=false,probe_quiet_tracking=false,probe_completed=false;
  uint32_t probe_quiet_since=0,probe_last_frame=0,probe_completed_at=0;
  std::array<int,N> probe_quiet_low{},probe_quiet_high{};
  bool full_pose_motion=false;
  bool startup_feedback_seen=false;
  bool deferred_blank_jaw=false;
  uint32_t blank_jaw_frame=0;
  bool stopping_disabled_startup=false;
  uint32_t on_since=0, off_since=0, startup_since=0, last_heartbeat=0, motion_since=0;
  uint32_t deadline_ms=0, stop_since=0, previous_frame_number=0;
  uint32_t motion_frame_number=0;
  uint8_t motion_mask=0;
  uint8_t stopped_motion_mask=0;
  uint8_t completed_motion_mask=0;
  uint8_t last_requested_mask=0;
  // A safe hold is owned only after the goal register was read back and the
  // joint settled. Encoder residuals never become a new target on takeover.
  std::array<int,N> safe_hold_goal{}, stop_goal{};
  std::array<int,N> safe_hold_reference{},stop_reference{};
  // Preserve a response witness across small commands and lease changes.
  struct ResponseAnchor { int drive=0, position=0; };
  struct AxisResponse {
    ResponseAnchor positive,negative;
    int advance(int previous,int position,int candidate){
      // A turn starts at the previous applied extreme, with feedback sampled
      // before the new write. Small reversals must not erase net progress.
      const int sign=candidate>previous?1:-1;
      auto& along=sign>0?positive:negative;
      auto& opposite=sign>0?negative:positive;
      if(sign*(previous-along.drive)<0)along={previous,position};
      if(sign*(previous-opposite.drive)>0)opposite={previous,position};
      if(sign*(candidate-along.drive)<=RESPONSE_WINDOW)return RESPONSE_PROGRESS;
      const int progress=sign*(position-along.position);
      if(progress>=RESPONSE_PROGRESS)along={candidate,position};
      return progress;
    }
  };
  std::array<AxisResponse,N> response{};
  uint8_t pending_response_hold=0;
  static constexpr int RESPONSE_WINDOW=32, RESPONSE_PROGRESS=8;
  static constexpr int TRACKING_LIMIT=64;
  uint8_t safe_hold_mask=0, stop_verify_mask=0;
  int motion_speed=40,motion_acceleration=2;
  std::array<FaultEvent,FAULT_EVENT_CAPACITY> fault_events{};
  uint32_t latest_fault_event_id=0;
  size_t next_fault_event=0;
  std::array<uint64_t,N+1> episode_fault_causes{};
  std::array<std::string,N+1> other_episode_fault_causes{};
  Limit shoulder_goal{949,3071};
  int stationary_count=0, reached_count=0;
  std::array<int,N> last_positions{}, best_progress{}, best_residual{}, direction{};
  std::array<uint32_t,N> advance_at{};
  bool have_previous=false;
  VisualWindow visual;
  TimedTrajectory trajectory;
  TerminalFeedback terminal_feedback;
  HomeFeedback home_feedback;
  StopEvidence stop_evidence;
  bool startup_empty_gripper_free_motion=false;
  enum class FactoryStep {Base, Release, Shoulder, Calibrate, Restore, Elbow, Wrist, Jaw};
  FactoryStep factory_step=FactoryStep::Base;
  bool factory_active=false;
  int factory_axis=0;
  bool last_frame_quiet=false;
  std::array<uint32_t,N> home_last_sample_at{},stop_last_sample_at{};

  bool fresh(uint32_t now) const {
    if (!have_previous || elapsed(now, frame.at)>FRESH_MS || frame.duration>140) return false;
    for (const auto& sample:frame.samples)
      if (!sample.valid || elapsed(now,sample.at)>FRESH_MS) return false;
    return true;
  }
  bool awaitingInitialFeedback(uint32_t now) const {
    if(state!=State::Checking || !startup_pending || pending_home_acceptance || motion_mask ||
       startup_feedback_seen || frame.duration>140 || elapsed(now,startup_since)>STARTUP_CHECK_MS) return false;
    // Servos may become responsive at different times after motor power rises.
    // This bounded first acquisition permits only absent replies, before any
    // goal/torque write. Corrupt packets and later feedback loss still fail.
    for(const auto& sample:frame.samples) if(!sample.valid &&
       sample.transport_error!=TransportError::Timeout &&
       sample.transport_error!=TransportError::NotSampled) return false;
    return true;
  }
  // During rail rise ID1 can reply before the other five with an entirely
  // blank feedback block. Never use that frame to establish a valid pose.
  bool deferBlankJaw(uint32_t now){
    const auto& jaw=frame.samples[5];
    if(!supply_valid || !powered || supply_mv<9500 || supply_mv>12600 ||
       !jaw.valid || jaw.packet_size!=77 || jaw.transport_error!=TransportError::None ||
       jaw.error || jaw.torque || jaw.position || jaw.voltage_mv || elapsed(now,jaw.at)>FRESH_MS)
      return false;
    for(auto byte:jaw.raw)if(byte)return false;
    for(size_t i=0;i<5;++i)
      if(frame.samples[i].valid || frame.samples[i].transport_error!=TransportError::Timeout)return false;
    // feedback() and tick() may inspect the same sample.
    if(deferred_blank_jaw)return frame.number==blank_jaw_frame;
    deferred_blank_jaw=true;blank_jaw_frame=frame.number;
    return true;
  }
  const char* observedStartupFault(uint32_t now,int& bad) {
    bad=-1;
    if(!profile.verified) return "mechanical_profile_required";
    for(size_t i=0;i<N;++i) {
      const auto& s=frame.samples[i]; const auto& p=profile.limits[i];
      if(!s.valid || elapsed(now,s.at)>FRESH_MS) continue;
      bad=static_cast<int>(i);
      if(s.error || s.raw[9]) return "servo_error";
      if(s.mode!=0 || s.eeprom_min<0 || s.eeprom_max>4095 || s.eeprom_min>=s.eeprom_max ||
         p.low<0 || p.high>4095 || p.low>=p.high) return "invalid_mode_or_eeprom";
      const int low=std::max(p.low,s.eeprom_min), high=std::min(p.high,s.eeprom_max);
      if(low>=high) return "empty_limit_intersection";
      if(i==5 && deferBlankJaw(now))continue;
      if(s.voltage_mv<9000 || s.voltage_mv>12600) return "servo_voltage";
      if(s.position<low || s.position>high) return "absolute_limit";
    }
    const auto& main=frame.samples[1]; const auto& follower=frame.samples[2];
    if(!L0 && main.valid && follower.valid && elapsed(now,main.at)<=FRESH_MS && elapsed(now,follower.at)<=FRESH_MS &&
       std::abs(main.position+follower.position-4096)>PAIR_TOLERANCE) {bad=1;return "shoulder_divergence";}
    bad=-1;return nullptr;
  }
  bool positionsReadable(uint32_t now) const {
    if (!fresh(now) || !powered) return false;
    for (const auto& sample:frame.samples) if (sample.position<0 || sample.position>4095) return false;
    return true;
  }
  int invalidAxis(uint32_t now) const {
    if(!have_previous)return -1;
    for(size_t i=0;i<N;++i)if(!frame.samples[i].valid || elapsed(now,frame.samples[i].at)>FRESH_MS)return static_cast<int>(i);
    return -1;
  }
  bool limitsValid() {
    if (!profile.verified) { reason="mechanical_profile_required"; return false; }
    for (size_t i=0;i<N;++i) {
      const auto& s=frame.samples[i]; const auto& p=profile.limits[i];
      if(s.mode!=0 || s.eeprom_min<0 || s.eeprom_max>4095 || s.eeprom_min>=s.eeprom_max ||
         p.low<0 || p.high>4095 || p.low>=p.high) { reason="invalid_mode_or_eeprom"; return false; }
      limits[i]={std::max(p.low,s.eeprom_min),std::min(p.high,s.eeprom_max)};
      if(limits[i].low>=limits[i].high) { reason="empty_limit_intersection"; return false; }
    }
    int lower=std::max(limits[1].low,4096-limits[2].high);
    int upper=std::min(limits[1].high,4096-limits[2].low);
    if(lower>=upper) { reason="empty_shoulder_intersection"; return false; }
    shoulder_goal={lower,upper};
    return true;
  }
  const char* health(uint32_t now, bool require_torque, int& bad) {
    bad=-1;
    if(!supply_valid || !powered || supply_mv<9500 || supply_mv>12600) return "power_unhealthy";
    if(!fresh(now)){bad=invalidAxis(now);return frame.duration>140?"feedback_incoherent":"feedback_lost";}
    if(!limitsValid()) return reason.c_str();
    for(size_t i=0;i<N;++i) {
      bad=static_cast<int>(i); const auto& s=frame.samples[i];
      if(s.error || s.raw[9]) return "servo_error";
      if(s.voltage_mv<9000 || s.voltage_mv>12600) return "servo_voltage";
      if(s.position<limits[i].low || s.position>limits[i].high) return "absolute_limit";
      if(require_torque && !s.torque) return "torque_lost";
    }
    bad=1;
    if(!L0 && std::abs(frame.samples[1].position+frame.samples[2].position-4096)>PAIR_TOLERANCE) return "shoulder_divergence";
    bad=-1; return nullptr;
  }
  static uint64_t faultCauseBit(const std::string& reason){
    // One bounded signature per known cause/axis, independent of the eight
    // retained payloads. Persistent simultaneous faults cannot churn the ring.
    static constexpr const char* causes[]={
      "mechanical_profile_required","invalid_mode_or_eeprom","empty_limit_intersection","empty_shoulder_intersection",
      "power_unhealthy","feedback_lost","feedback_incoherent","servo_error","servo_voltage",
      "absolute_limit","torque_lost","shoulder_divergence","stop_unverified","stalled","motion_timeout","lease_timeout",
      "reversed","inactive_axis_drift","target_write_failed","goal_acceptance_timeout","goal_acceptance_failed",
      "mixed_torque_after_target","torque_not_enabled","power_witness_unverified","persistence_failed","power_sensor_lost",
      "power_lost","startup_unverified","home_outside_limits","mixed_torque_start","torque_changed_during_cancel",
      "pose_tracking_envelope"
    };
    for(size_t i=0;i<sizeof(causes)/sizeof(causes[0]);++i)if(reason==causes[i])return uint64_t{1}<<i;
    return 0;
  }
  bool faultCauseSeen(const std::string& reason,int index) const {
    if(!current_fault)return false;
    const size_t axis=index>=0 && index<static_cast<int>(N)?static_cast<size_t>(index):N;
    const uint64_t bit=faultCauseBit(reason);
    return bit?(episode_fault_causes[axis]&bit)!=0:other_episode_fault_causes[axis]==reason;
  }
  void latchFault(const char* why,int index,uint32_t now,bool recoverable) {
    const std::string observed_reason(why);
    if(!current_fault){
      episode_fault_causes.fill(0);for(auto& reason:other_episode_fault_causes)reason.clear();
    }
    if(!faultCauseSeen(observed_reason,index)){
      Fault captured;
      captured.present=true;captured.recoverable=recoverable;captured.reason=observed_reason;captured.index=index;
      captured.at=now;captured.supply_mv=supply_mv;captured.initial=initial;captured.target=target;captured.frame=frame;
      captured.command_target=command_target;captured.compensation_ticks=compensation_ticks;
      captured.board_compensation=board_compensation;
      captured.terminal_feedback=terminal_feedback;
      captured.home_feedback=home_feedback;captured.stop_evidence=stop_evidence;
      if(visual.active){captured.visual_frame_seq=visual.frame_seq;captured.visual_observed_after_ms=visual.observed_after;}
      for(size_t i=0;i<N;++i)captured.positions[i]=frame.samples[i].position;
      auto& slot=fault_events[next_fault_event];slot.id=++latest_fault_event_id;slot.evidence=captured;
      next_fault_event=(next_fault_event+1)%FAULT_EVENT_CAPACITY;
      if(!fault.present)fault=captured;
      const size_t axis=index>=0 && index<static_cast<int>(N)?static_cast<size_t>(index):N;
      episode_fault_causes[axis]|=faultCauseBit(observed_reason);other_episode_fault_causes[axis]=observed_reason;
    }
    current_fault_recoverable=recoverable && (!current_fault || current_fault_recoverable);
    current_fault=true;
    reason=observed_reason;
  }
  void observeFaultHealth(uint32_t now){
    auto observe=[&](const char* why,int axis){
      if(!faultCauseSeen(why,axis))latchFault(why,axis,now,false);
    };
    if(!supply_valid || !powered || supply_mv<9500 || supply_mv>12600){observe("power_unhealthy",-1);return;}
    if(!have_previous){observe("feedback_lost",-1);return;}
    if(frame.duration>140)observe("feedback_incoherent",-1);
    if(!profile.verified)observe("mechanical_profile_required",-1);
    // Inspect every independently observed axis and each explicit health fault.
    // Never use absent/corrupt/stale feedback as a position value.
    for(size_t i=0;i<N;++i){
      const auto& sample=frame.samples[i];const auto& envelope=profile.limits[i];const int axis=static_cast<int>(i);
      if(!sample.valid || elapsed(now,sample.at)>FRESH_MS){observe("feedback_lost",axis);continue;}
      if(sample.error || sample.raw[9])observe("servo_error",axis);
      const bool valid_limits=sample.mode==0 && sample.eeprom_min>=0 && sample.eeprom_max<=4095 && sample.eeprom_min<sample.eeprom_max && envelope.low>=0 && envelope.high<=4095 && envelope.low<envelope.high;
      if(!valid_limits)observe("invalid_mode_or_eeprom",axis);
      else{
        const int low=std::max(envelope.low,sample.eeprom_min),high=std::min(envelope.high,sample.eeprom_max);
        if(low>=high)observe("empty_limit_intersection",axis);
        else if(sample.position<low || sample.position>high)observe("absolute_limit",axis);
      }
      if(sample.voltage_mv<9000 || sample.voltage_mv>12600)observe("servo_voltage",axis);
      if(!sample.torque)observe("torque_lost",axis);
    }
    const auto& main=frame.samples[1];const auto& follower=frame.samples[2];
    if(!L0 && main.valid && follower.valid && elapsed(now,main.at)<=FRESH_MS && elapsed(now,follower.at)<=FRESH_MS &&
       std::abs(main.position+follower.position-4096)>PAIR_TOLERANCE)observe("shoulder_divergence",1);
  }
  bool recoverableReason(const std::string& r) const {
    return r=="stalled" || r=="motion_timeout" || r=="lease_timeout" || r=="reversed" || r=="inactive_axis_drift" || r=="pose_tracking_envelope" || r=="visual_observation_timeout" || r=="visual_session_timeout" || r=="visual_window_exceeded";
  }
  void failStopVerification(const char* why){
    pending_lease=false;lease=false;
    stop_evidence.active=false;stop_evidence.verified=false;stop_evidence.observation_error=why;
    state=State::Fault;reason=why;
  }
  bool completedPoseStillHeld(uint32_t now){
    if(L0 && completed_motion_mask==0x3f && !motion_mask &&
       stationary && feedbackValid(now) && verifiedTakeover()){
      int bad;return health(now,true,bad)==nullptr;
    }
    if(!completed_motion_mask || !reached || !stationary || !feedbackValid(now) ||
       unchangedHoldMask()!=0x3f)return false;
    for(size_t i=0;i<N;++i){
      const int tolerance=(completed_motion_mask&(1<<i))?POSITION_TOLERANCE:20;
      if(std::abs(frame.samples[i].position-target[i])>tolerance)return false;
    }
    int bad;return health(now,true,bad)==nullptr;
  }
  uint8_t unchangedHoldMask() const {
    uint8_t result=0;
    for(size_t i=0;i<N;++i)if((safe_hold_mask&(1<<i)) &&
        frame.samples[i].goal_position==safe_hold_goal[i] &&
        !frame.samples[i].moving && std::abs(frame.samples[i].speed)<=3)
      result|=static_cast<uint8_t>(1<<i);
    return result;
  }
  void refreshStopResiduals(){
    for(size_t i=0;i<N;++i)stop_evidence.residual_ticks[i]=stop_evidence.positions[i]-stop_evidence.reference_goal[i];
  }
  bool legalHold(size_t i,int goal) const {
    const auto& s=frame.samples[i];
    const auto& p=profile.limits[i];
    return profile.verified && s.mode==0 && s.eeprom_min>=0 && s.eeprom_max<=4095 &&
           s.eeprom_min<s.eeprom_max && goal>=s.eeprom_min && goal<=s.eeprom_max &&
           goal>=p.low && goal<=p.high && goal>=limits[i].low && goal<=limits[i].high;
  }
  bool prepareHold(std::array<int,N>& hold,uint8_t& mask,bool timed){
    // Treat the shoulders as one joint. Keep the verified drive sum and
    // reject a pair that cannot be held within the position tolerance.
    bool valid=true;
    if(L0 && (mask&6)){
      const int reference=timed?trajectory.initial_drive[1]+trajectory.initial_drive[2]:(L0 ? frame.samples[1].position+frame.samples[2].position : 4096);
      const int error=hold[1]+hold[2]-reference;
      const int change=error/2;
      hold[1]-=change;hold[2]-=error-change;
      if((mask&6)!=6 || !frame.samples[1].torque || !frame.samples[2].torque ||
         std::max(std::abs(change),std::abs(error-change))>POSITION_TOLERANCE ||
         (!L0 && std::abs(reference-4096)>POSITION_TOLERANCE) ||
         !legalHold(1,hold[1]) || !legalHold(2,hold[2])){
        mask&=~6;valid=false;
      }else{
        stop_goal[1]=hold[1];stop_goal[2]=hold[2];
      }
    }
    for(size_t i=0;i<N;++i){
      if((mask&(1u<<i)) && !legalHold(i,hold[i])){
        mask&=~(1u<<i);valid=false;
      }
    }
    return valid;
  }
  void stop(uint32_t now,bool keep,bool cancelled,bool from_fault,bool force_hold=false,bool stalled=false) {
    if(state==State::Fault && !motion_mask && home_result_frame &&
       std::string(home_feedback.outcome)=="home_settled_offset" && stationary && fresh(now))return;
    const bool factory_stop=factory_active;
    // A hold write would also re-enable the follower, even on a missed ACK.
    const bool exclude_follower=factory_active && factory_step>=FactoryStep::Release &&
      factory_step<=FactoryStep::Restore;
    factory_active=false;
    if(state==State::Checking && !motion_mask){
      startup_pending=false;
      state=from_fault?State::Fault:State::Cancelled;
      return;
    }
    if(!lease && !pending_lease && !motion_mask && !target_writes &&
       !hold_writes && !safe_hold_mask && !from_fault)return;
    const bool timed_stop=trajectory.active;
    uint8_t settled_home=0;
    if(stalled && home_feedback.active && home_feedback.startup && route==Route::Final &&
       !home_feedback.waiting_acceptance && !pending_home_acceptance && fresh(now)){
      for(size_t i=0;i<N;++i){
        const auto& s=frame.samples[i];
        if(s.torque && !s.moving && std::abs(s.speed)<=3 && s.goal_position==command_target[i] &&
           std::abs(s.position-target[i])<=POSITION_TOLERANCE &&
           command_target[i]==target[i]+home_feedback.offsets_ticks[i] &&
           !(home_feedback.observation_mask&(1<<i)))
          settled_home|=static_cast<uint8_t>(1<<i);
      }
      if((settled_home&0x06)!=0x06)settled_home&=0xf9;
    }
    trajectory.wait.finish(now);
    trajectory.stop(from_fault,cancelled);
    terminal_feedback.active=false;terminal_feedback.waiting_acceptance=false;terminal_feedback.quiet_tracking=false;
    if(std::string(terminal_feedback.outcome)=="tracking")terminal_feedback.outcome=from_fault?"fault":"stopped";
    if(home_feedback.active && std::string(home_feedback.outcome)=="tracking")home_feedback.outcome=from_fault?"fault":"stopped";
    home_feedback.active=false;home_feedback.waiting_acceptance=false;home_feedback.quiet_tracking=false;home_feedback.observation_mask=0;
    const bool visual_stopping=visual.active;
    if(visual_stopping){visual.active=false;visual.goal_pending=false;keep=false;}
    lease=keep && lease;
    if(state==State::Stopping) { stop_keep_lease=keep && stop_keep_lease; stop_cancel|=cancelled; return; }
    if(!force_hold && !from_fault && !current_fault && !motion_mask && completedPoseStillHeld(now)){
      // L0 verifies the measured hold reference, not the requested pose.
      const bool measured_hold=L0 && completed_motion_mask==0x3f;
      stop_evidence={};stop_evidence.verified=true;stop_evidence.mask=completed_motion_mask;
      stop_evidence.goal=measured_hold?safe_hold_goal:command_target;
      stop_evidence.reference_goal=measured_hold?safe_hold_reference:target;
      stop_evidence.requested_at=now;stop_evidence.verified_at=now;
      stop_evidence.observation_available=have_previous;stop_evidence.observation_fresh=fresh(now);stop_evidence.observation_healthy=true;
      stop_evidence.observed_frame=frame.number;stop_evidence.observed_at=frame.at;
      stop_evidence.stable_frames=reached_count;
      stop_evidence.source=measured_hold?"measured_hold":"completed_target";
      for(size_t i=0;i<N;++i)stop_evidence.positions[i]=frame.samples[i].position;
      refreshStopResiduals();
      state=cancelled?State::Cancelled:(lease?State::Manual:State::Ready);return;
    }
    if(!force_hold && stop_hold_latched && motion_mask==0 && stationary &&
       unchangedHoldMask()==0x3f && stop_evidence.verified && fresh(now) && stopPositionValid()) { if(!keep) {lease=false;if(!current_fault)state=cancelled?State::Cancelled:State::Ready;} return; }
    // A new goal or unexpected movement after a verified hold is a new stop
    // episode. A failed previous stop is never retried through this path.
    if(stop_hold_latched && stop_write_ok && safe_hold_mask &&
       unchangedHoldMask()!=safe_hold_mask)stop_hold_latched=false;
    const bool normal_release=motion_mask && !from_fault && !current_fault;
    const uint8_t release_motion_mask=timed_stop?trajectory.moved_mask:
      (motion_mask?(full_pose_motion?0x3f:motion_mask):0);
    pending_response_hold=L0 && timed_stop && !from_fault && !current_fault
        ?release_motion_mask:0;
    const int hold_speed=normal_release?motion_speed:80;
    const int hold_acceleration=normal_release?motion_acceleration:5;
    const uint8_t unobserved_command_mask=frame.number==motion_frame_number?release_motion_mask:0;
    stopping_disabled_startup=state==State::Checking && !motion_mask && positionsReadable(now);
    if(stopping_disabled_startup)for(const auto& sample:frame.samples)if(sample.torque)stopping_disabled_startup=false;
    stop_keep_lease=keep; stop_cancel=cancelled || stopping_disabled_startup; stopping_fault=from_fault;
    startup_pending=false;pending_home_acceptance=false;
    stopped_motion_mask=factory_stop?0x3f:(motion_mask?release_motion_mask:0);
    motion_mask=0; reached=false; reached_count=0; stop_since=now; stationary_count=0; stationary=false;
    state=State::Stopping;
    stop_evidence.active=true;stop_evidence.verified=false;stop_evidence.verified_at=0;stop_evidence.requested_at=now;stop_evidence.stable_frames=0;
    if(std::string(stop_evidence.source)!="pre_stop_observation")stop_evidence.source="controller_feedback";
    stop_evidence.observation_available=have_previous;stop_evidence.observation_fresh=fresh(now);
    stop_evidence.observed_frame=frame.number;stop_evidence.observed_at=frame.at;
    for(size_t i=0;i<N;++i){stop_evidence.positions[i]=frame.samples[i].position;stop_last_sample_at[i]=frame.samples[i].at;}
    refreshStopResiduals();
    if(!stop_hold_latched) {
      stop_hold_latched=true; // Latch BEFORE I/O, including a failed write.
      stop_verify_mask=0;
      if(positionsReadable(now)) {
        std::array<int,N> hold{}; uint8_t hold_mask=0;
        const uint8_t retained=unchangedHoldMask();
        for(size_t i=0;i<N;++i) {
          const uint8_t bit=static_cast<uint8_t>(1<<i);
          if(i==2 && exclude_follower)continue;
          if(settled_home&bit){
            stop_goal[i]=command_target[i];stop_reference[i]=target[i];stop_verify_mask|=bit;
            continue;
          }
          hold[i]=frame.samples[i].position;
          // Stop commanded axes and any axis whose previous safe target can no
          // longer be trusted. Keep untouched joints' verified targets intact.
          if((release_motion_mask&bit) || !(retained&bit) ||
             (L0 && (bit&6) && ((release_motion_mask&6) || (retained&6)!=6))){
            if(frame.samples[i].torque || (unobserved_command_mask&bit))hold_mask|=bit;
          }
          if((retained&bit) && !(hold_mask&bit)){stop_goal[i]=safe_hold_goal[i];stop_reference[i]=safe_hold_reference[i];stop_verify_mask|=bit;}
          if(hold_mask&bit){
            stop_reference[i]=hold[i];
            if(timed_stop && (normal_release || L0) && (release_motion_mask&bit)){
              const int drive=hold[i]+trajectory.initial_drive[i]-trajectory.initial_targets[i];
              hold[i]=drive;
            }
            stop_goal[i]=hold[i];stop_verify_mask|=bit;
          }
        }
        // A position write enables torque on this hardware. Never re-enable
        // a servo confirmed OFF in a post-command frame merely to stop it.
        const bool valid_hold=prepareHold(hold,hold_mask,timed_stop);
        safe_hold_mask&=static_cast<uint8_t>(~hold_mask);
        stop_evidence.goal=stop_goal;stop_evidence.reference_goal=stop_reference;stop_evidence.mask=stop_verify_mask;
        refreshStopResiduals();
        if(hold_mask){++hold_writes;stop_write_ok=hw.targets(hold,hold_mask,hold_speed,hold_acceleration);}
        else stop_write_ok=true;
        if(!valid_hold)stop_write_ok=false;
      } else stop_write_ok=false;
    }
    if(!stop_write_ok) {
      stop_evidence.active=false;stop_evidence.verified=false;stop_evidence.observation_error="stop_unverified";
      latchFault("stop_unverified",-1,now,false); state=State::Fault; lease=false; reason="stop_unverified";
    }
  }
  void fail(const char* why,int index,uint32_t now) {
    const std::string copied(why);
    const bool trajectory_fault=trajectory.active;
    bool needs_stop=motion_mask || state==State::Checking || lease;
    latchFault(copied.c_str(),index,now,recoverableReason(copied));
    lease=false;pending_lease=false;
    if(needs_stop){stop(now,false,false,true,false,copied=="stalled");if(state!=State::Stopping)state=State::Fault;}
    else state=State::Fault;
    if(trajectory_fault){trajectory.state="fault";trajectory.outcome="fault";}
  }
  // Timing and health checks run on both scheduler and command paths. A late
  // append or heartbeat must never revive an expired trajectory or lease.
  bool trajectoryHealthy(uint32_t now){
    if(!trajectory.active || trajectory.paused_for_stop)return false;
    if(!lease || elapsed(now,last_heartbeat)>LEASE_MS){fail("lease_timeout",-1,now);return false;}
    int bad;if(const char* error=health(now,true,bad)){fail(error,bad,now);return false;}
    if(!trajectory.written){
      if(const char* error=timedEntry()){
        // No trajectory write yet. Do not brake an already verified static hold.
        if(stationary && verifiedTakeover()){
          motion_mask=0;full_pose_motion=false;
          target=safe_hold_reference;command_target=safe_hold_goal;
        }
        fail(error,1,now);return false;
      }
    }
    if(!trajectory.written)for(size_t i=0;i<N;++i){
      if(frame.samples[i].goal_position!=trajectory.initial_drive[i]){
        fail("trajectory_hold_changed",static_cast<int>(i),now);return false;
      }
      if(std::abs(frame.samples[i].position-trajectory.initial_targets[i])>2){
        fail("trajectory_start_drift",static_cast<int>(i),now);return false;
      }
    }
    if(trajectory.started(now)){
      const uint32_t t=trajectory.time(now);
      if(trajectory.state==std::string("settling")){
        if(elapsed(now,trajectory.endpoint_written_ms)>TRAJECTORY_SETTLE_MS){fail("trajectory_settle_timeout",-1,now);return false;}
      }else{
        if(t>trajectory.duration_ms){fail("trajectory_deadline",-1,now);return false;}
        const uint32_t gap=static_cast<int32_t>(trajectory.last_tick_ms-trajectory.started_ms)<0?t:elapsed(now,trajectory.last_tick_ms);
        if(gap>TRAJECTORY_GAP_MS){fail("trajectory_overrun",-1,now);return false;}
        if(trajectory.jog && elapsed(now,trajectory.jog_received)>=150){
          fail("jog_timeout",-1,now);return false;
        }
        if(!trajectory.jog && !trajectory.final_received && (!trajectory.count || t>=trajectory.tail.t_ms)){
          fail("trajectory_underflow",-1,now);return false;
        }
      }
    }
    return true;
  }
  void monitorTrajectory(uint32_t now){
    if(!trajectoryHealthy(now))return;
    if(!trajectory.written && trajectory.state!=std::string("settling"))return;
    bool arrived=true,new_samples=true;
    for(size_t i=0;i<N;++i){
      const auto& sample=frame.samples[i];
      new_samples=new_samples && static_cast<int32_t>(sample.at-trajectory.last_sample_at[i])>0;
      if(std::abs(sample.position-target[i])>(i==5?20:TRACKING_LIMIT)){
        fail(i==5?"inactive_axis_drift":"trajectory_tracking_error",static_cast<int>(i),now);return;
      }
      // All feedback in this frame must postdate the most recent target write.
      if(static_cast<int32_t>(sample.at-trajectory.last_write_ms)>0 && sample.goal_position!=command_target[i]){
        fail("goal_acceptance_failed",static_cast<int>(i),now);return;
      }
      arrived=arrived && (L0 || std::abs(sample.position-target[i])<=POSITION_TOLERANCE) &&
              sample.goal_position==command_target[i] && !sample.moving && std::abs(sample.speed)<=3 &&
              static_cast<int32_t>(sample.at-trajectory.endpoint_written_ms)>0;
    }
    if(trajectory.state!=std::string("settling"))return;
    if(!new_samples)return;
    for(size_t i=0;i<N;++i)trajectory.last_sample_at[i]=frame.samples[i].at;
    trajectory.settled_frames=arrived && last_frame_quiet?trajectory.settled_frames+1:0;
    if(trajectory.settled_frames<3)return;
    reached=!L0;reached_count=trajectory.settled_frames;completed_motion_mask=0x3f;
    safe_hold_goal=command_target;safe_hold_reference=target;safe_hold_mask=0x3f;
    if(L0)for(size_t i=0;i<N;++i)safe_hold_reference[i]=frame.samples[i].position;
    motion_mask=0;trajectory.active=false;trajectory.state="completed";trajectory.outcome="completed";
    state=State::Manual;reason.clear();
  }
  bool writeTimedGoal(const std::array<int,N>& goal,int speed,int acceleration,uint32_t now){
    // Apply absolute displacement once to the verified register anchor.
    auto next_drive=command_target;
    // Stage every axis together. No response anchor advances during a wait.
    auto staged=response;
    auto& wait=trajectory.wait;
    const uint32_t age=wait.age(now);
    if(wait.active && age>ResponseWait::limit_ms){
      fail("stalled",wait.blocked_axis,now);return false;
    }
    uint8_t pending=0;
    int first=-1,first_progress=0;
    uint8_t changed=0;
    for(size_t i=0;i<N;++i){
      const int drive=trajectory.initial_drive[i]+goal[i]-trajectory.initial_targets[i];
      if(drive==command_target[i])continue;
      // Compare displacement since HOME, excluding the original static offset.
      const int lag=(drive-HOME[i])-(frame.samples[i].position-home_result[i]);
      if(!L0 && std::abs(lag)>TRACKING_LIMIT){
        fail("trajectory_tracking_error",static_cast<int>(i),now);return false;
      }
      if(L0){
        const auto& sample=frame.samples[i];
        const int progress=staged[i].advance(command_target[i],sample.position,drive);
        if(wait.active && wait.axis==static_cast<int>(i)){
          wait.latest=progress;
          // Use the encoder timestamp, not the faster scheduler clock.
          const uint32_t ms=sample.at-wait.since;
          if(ms>0 && ms<=ResponseWait::limit_ms){
            const auto bin=(ms-1)/50;
            wait.curve[bin]=progress;wait.valid_bins|=1u<<bin;
          }
        }
        if(progress<=0){fail("stalled",static_cast<int>(i),now);return false;}
        const bool old_sample=wait.active && (wait.mask&(1u<<i)) &&
            static_cast<int32_t>(sample.at-wait.since)<=0;
        if(progress<RESPONSE_PROGRESS || old_sample){
          if(first<0){first=static_cast<int>(i);first_progress=progress;}
          pending|=1u<<i;
        }
      }
      changed|=uint8_t(1u<<i);
      next_drive[i]=drive;
    }
    if(pending){
      if(!wait.active){
        wait.active=true;wait.since=now;++wait.count;wait.mask=0;
        wait.axis=first;wait.initial=wait.latest=first_progress;wait.valid_bins=0;
      }
      wait.blocked_axis=first;wait.mask|=pending;
      if(age>=ResponseWait::limit_ms)fail("stalled",first,now);
      return false;
    }
    wait.finish(now);
    if(!changed)return true;
    target=goal;command_target=next_drive;motion_frame_number=frame.number;
    trajectory.moved_mask|=changed;
    safe_hold_mask&=~changed;stop_hold_latched=false;
    ++target_writes;
    if(hw.targets(command_target,changed,speed,acceleration)){
      if(L0)response=staged;
      trajectory.written=true;trajectory.last_write_ms=now;return true;
    }
    fail("target_write_failed",-1,now);return false;
  }
  void tickTrajectory(uint32_t now){
    if(!trajectoryHealthy(now))return;
    trajectory.last_tick_ms=now;
    if(!trajectory.started(now) || trajectory.state==std::string("settling"))return;
    trajectory.state="running";
    if(trajectory.jog){
      if(trajectory.wait.active){
        // Recheck exactly one frozen goal. Never integrate the paused interval.
        trajectory.jog_update_ms=now;
        writeTimedGoal(trajectory.pending_jog,trajectory.speed,trajectory.acceleration,now);
        return;
      }
      if(!trajectory.jogUpdateDue(now))return;
      const uint32_t dt=elapsed(now,trajectory.jog_update_ms);
      trajectory.jog_update_ms=now;
      auto goal=target;
      for(size_t axis=0;axis<4;++axis){
        // Preserve fractional ticks across updates; never accumulate delayed motion.
        int& remainder=trajectory.fraction[axis];
        auto& speed=trajectory.running_velocity[axis];
        const int requested=trajectory.velocity[axis];
        const int next=speed*requested<0?0:requested;
        speed+=std::clamp(next-speed,-10,10);
        if(!speed)remainder=0;
        remainder+=speed*int(std::min<uint32_t>(dt,40));
        const int step=remainder/1000;
        remainder%=1000;
        goal[axis<2?axis:axis+1]+=step;
        if(axis==1)goal[2]-=step;
      }
      for(size_t i=0;i<5;++i){
        const int drive=trajectory.initial_drive[i]+goal[i]-trajectory.initial_targets[i];
        const int margin=POSITION_TOLERANCE+8;
        if(std::min(goal[i],drive)<limits[i].low+margin || std::max(goal[i],drive)>limits[i].high-margin){
          fail("jog_limit",int(i),now);return;
        }
      }
      trajectory.pending_jog=goal;
      writeTimedGoal(goal,trajectory.speed,trajectory.acceleration,now);
      return;
    }
    const uint32_t t=trajectory.time(now);
    while(trajectory.count && trajectory.front().t_ms<=t)trajectory.pop();
    const bool endpoint=trajectory.final_received && !trajectory.count;
    if(!endpoint && trajectory.written && elapsed(now,trajectory.last_write_ms)<TRAJECTORY_UPDATE_MS)return;
    const auto goal=trajectory.interpolate(t);
    if(!writeTimedGoal(goal,trajectory.speed,trajectory.acceleration,now))return;
    if(endpoint){
      trajectory.state="settling";trajectory.endpoint_written_ms=now;trajectory.settled_frames=0;
      for(size_t i=0;i<N;++i)trajectory.last_sample_at[i]=frame.samples[i].at;
    }
  }
  const char* motion_start_error="target_write_failed";
  bool startMotion(const std::array<int,N>& goal,uint8_t mask,int speed,int acceleration,uint32_t now,bool home,bool full_pose=false,std::optional<int> explicit_offset=std::nullopt,const char* exemption=nullptr) {
    if(!home && (full_pose || (mask&6))){
      if(const char* error=shoulderEntry()){motion_start_error=error;return false;}
    }
    terminal_feedback={};
    home_feedback={};stop_evidence={};
    motion_start_error="target_write_failed";
    std::array<int,N> start{};for(size_t i=0;i<N;++i)start[i]=frame.samples[i].position;
    CompensationSelection selected;
    const uint8_t write_mask=full_pose?0x3f:mask;
    int scalar_index=-1,logical_axes=0;
    for(size_t i=0;i<N;++i)if(i!=2 && (mask&(1<<i))){scalar_index=static_cast<int>(i);++logical_axes;}
    if(home){
      if(!exemption || std::string(exemption)!="home_feedback"){motion_start_error="legacy_home_removed";return false;}
      selected.source_mode="home_feedback";
    }
    else if(exemption)selected.source_mode=exemption;
    else if(logical_axes!=1)selected.source_mode="multi_axis_exempt";
    else if(const char* error=selectBoardCompensation(start,goal,mask,speed,acceleration,false,selected)){
      motion_start_error=error;return false;
    }
    if(explicit_offset){
      if(logical_axes!=1 || *explicit_offset!=selected.offsets[scalar_index]){
        motion_start_error="compensation_rule_mismatch";return false;
      }
      selected.source_mode=selected.rule_ids[scalar_index][0]?"board_verified_legacy":"none";
    }
    auto command=goal;
    for(size_t i=0;i<N;++i)if(write_mask&(1<<i)){
      command[i]+=selected.offsets[i];
      if(goal[i]<limits[i].low || goal[i]>limits[i].high || command[i]<limits[i].low || command[i]>limits[i].high){
        motion_start_error="compensation_outside_limits";return false;
      }
      if(selected.rule_ids[i][0]){
        const auto& sample=frame.samples[i];
        const int displacement=goal[i]-start[i],applied=selected.offsets[i];
        if(!home && applied && (!displacement || (displacement>0)!=(applied>0))){motion_start_error="compensation_direction_mismatch";return false;}
        if(sample.transport_error!=TransportError::None || sample.packet_size!=77 ||
           sample.packet[26]!=32 || sample.packet[27]!=32 || sample.packet[28]!=0 ||
           sample.packet[31]!=1 || sample.packet[32]!=1 ||
           (unsigned(sample.packet[53])|(unsigned(sample.packet[54])<<8))!=1000){
          motion_start_error="compensation_parameters_unverified";return false;
        }
      }
    }
    const int shoulder_pair=L0 ? safe_hold_goal[1]+safe_hold_goal[2] : 4096;
    if(!home && (write_mask&0x06) && (command[1]+command[2]!=shoulder_pair ||
       command[1]<shoulder_goal.low || command[1]>shoulder_goal.high)){
      motion_start_error="compensation_outside_limits";return false;
    }
    command_target=command;board_compensation=selected;
    compensation_ticks=logical_axes==1?selected.offsets[scalar_index]:0;
    for(size_t i=0;i<N;++i) {
      initial[i]=frame.samples[i].position; target[i]=goal[i];
      direction[i]=(goal[i]>initial[i])-(goal[i]<initial[i]); best_progress[i]=0;
      best_residual[i]=std::abs(goal[i]-initial[i]);advance_at[i]=now;
    }
    int maximum=0; for(size_t i=0;i<N;++i) if(mask&(1<<i)) maximum=std::max(maximum,std::abs(goal[i]-initial[i]));
    deadline_ms=std::min<uint32_t>(120000,std::max<uint32_t>(6000,(maximum*2000u)/speed+4000));
    motion_since=now; motion_mask=mask; reached=false; reached_count=0; stationary=false; stationary_count=0;
    completed_motion_mask=0;motion_speed=speed;motion_acceleration=acceleration;
    motion_frame_number=frame.number;pending_home_acceptance=home || full_pose;full_pose_motion=full_pose;
    acceptance_mask=full_pose?0x3f:mask;pending_home_acceptance=true;probe_motion=false;
    last_requested_mask=acceptance_mask;
    safe_hold_mask&=static_cast<uint8_t>(~acceptance_mask);
    stop_hold_latched=false; stop_write_ok=false; reason.clear();
    state=home?State::Homing:State::Manual;
    motion_kind=home?"home":(full_pose?"pose":"manual");
    ++target_writes;
    if(!hw.targets(command_target,full_pose?0x3f:mask,speed,acceleration)) { fail("target_write_failed",-1,now); return false; }
    return true;
  }
  bool terminalParameters(uint8_t mask) const {
    for(size_t i=0;i<N;++i)if(mask&(1<<i)){
      const auto& s=frame.samples[i];
      if(s.transport_error!=TransportError::None || s.packet_size!=77 ||
         s.packet[26]!=32 || s.packet[27]!=32 || s.packet[28]!=0 ||
         s.packet[31]!=1 || s.packet[32]!=1 ||
         (unsigned(s.packet[53])|(unsigned(s.packet[54])<<8))!=1000)return false;
    }
    return true;
  }
  void monitorTerminal(uint32_t now) {
    auto& t=terminal_feedback;
    if(!t.active || !t.trim_enabled || t.waiting_acceptance || !motion_mask || current_fault || !lease)return;
    if(elapsed(now,last_heartbeat)>LEASE_MS){fail("lease_timeout",-1,now);return;}
    if(t.last_observed_frame==frame.number)return;
    t.last_observed_frame=frame.number;
    bool quiet=stationary && fresh(now);
    for(size_t i=0;i<N;++i){const auto& s=frame.samples[i];quiet=quiet && !s.moving && std::abs(s.speed)<=3;}
    bool restart=!t.quiet_tracking;
    for(size_t i=0;i<N;++i)if(motion_mask&(1<<i)){
      t.quiet_low[i]=std::min(t.quiet_low[i],frame.samples[i].position);
      t.quiet_high[i]=std::max(t.quiet_high[i],frame.samples[i].position);
      restart=restart || t.quiet_high[i]-t.quiet_low[i]>2;
    }
    if(!quiet){t.quiet_tracking=false;t.quiet_frames=0;return;}
    if(restart){t.quiet_since=now;t.quiet_frames=0;for(size_t i=0;i<N;++i)t.quiet_low[i]=t.quiet_high[i]=frame.samples[i].position;}
    t.quiet_tracking=true;++t.quiet_frames;
    if(t.quiet_frames<3 || elapsed(now,t.quiet_since)<TERMINAL_QUIET_MS)return;
    bool needed=false;for(size_t i=0;i<N;++i)if(motion_mask&(1<<i))needed=needed || std::abs(target[i]-frame.samples[i].position)>POSITION_TOLERANCE;
    if(!needed)return;
    int bad;if(const char* error=health(now,true,bad)){fail(error,bad,now);return;}
    for(size_t i=0;i<N;++i)if(!(motion_mask&(1<<i)) && std::abs(frame.samples[i].position-initial[i])>20){fail("inactive_axis_drift",static_cast<int>(i),now);return;}
    if(!terminalParameters(motion_mask)){t.outcome="terminal_parameters_unverified";fail(t.outcome,t.index,now);return;}
    std::array<int,N> positions{};std::array<std::array<int,2>,N> bounds{};
    for(size_t i=0;i<N;++i){positions[i]=frame.samples[i].position;bounds[i]={{limits[i].low,limits[i].high}};}
    const auto proposal=terminalProposal(target,positions,direction,bounds,motion_mask,t.index,t.sign,t.offset_ticks,t.trim_count);
    if(!proposal.ok){t.outcome=proposal.reason;fail(proposal.reason,t.index,now);return;}
    // This is one write within the original action, not startMotion/recovery.
    // initial/target/direction/advance_at/motion_since/deadline_ms stay intact.
    command_target=proposal.drive;t.offset_ticks=proposal.offset_ticks;++t.trim_count;
    t.last_drive_write_ms=now;t.last_drive_frame=frame.number;t.waiting_acceptance=true;
    t.quiet_tracking=false;t.quiet_frames=0;t.outcome="tracking";
    ++target_writes;
    if(!hw.targets(command_target,motion_mask,motion_speed,motion_acceleration))fail("target_write_failed",t.index,now);
  }
  bool stopPositionValid() const {
    for(size_t i=0;i<N;++i)if((stop_verify_mask&(1<<i)) && std::abs(frame.samples[i].position-stop_reference[i])>POSITION_TOLERANCE)return false;
    return true;
  }
  std::array<int,N> route_origin{};
  enum class Route { Direct, Anchor, Final };
  Route route=Route::Direct;
  void factoryPhase(FactoryStep step,uint32_t now){
    factory_step=step;motion_since=now;motion_frame_number=frame.number;
    stationary_count=0;stationary=false;probe_quiet_tracking=false;
    for(size_t i=0;i<N;++i)home_last_sample_at[i]=frame.samples[i].at;
  }
  void factoryMove(FactoryStep step,int axis,uint32_t now){
    factoryPhase(step,now);
    factory_axis=axis;
    constexpr int speed[N]={40,40,0,40,40,30};
    motion_speed=speed[axis];motion_acceleration=2;
    command_target[axis]=HOME[axis];
    const int distance=HOME[axis]-frame.samples[axis].position;
    direction[axis]=(distance>0)-(distance<0);
    best_residual[axis]=std::abs(distance);advance_at[axis]=now;
    deadline_ms=4000u+2000u*std::abs(distance)/motion_speed;
    uint8_t mask=1u<<axis;
    // A goal write also enables torque. Support unpowered joints at their
    // measured positions in the first packet, without a separate hold move.
    if(step==FactoryStep::Base && !frame.samples[0].torque)mask=0x3f;
    motion_mask=last_requested_mask=mask;
    home_feedback.last_drive_write_ms=now;home_feedback.last_drive_frame=frame.number;
    ++target_writes;
    if(!hw.targets(command_target,mask,motion_speed,motion_acceleration))
      fail("target_write_failed",axis,now);
  }
  void startFactoryHome(uint32_t now){
    for(size_t i=0;i<N;++i){
      const auto& s=frame.samples[i];
      if(s.torque && (s.goal_position<limits[i].low || s.goal_position>limits[i].high ||
                      std::abs(s.goal_position-s.position)>32)){
        fail("unsafe_startup_hold",static_cast<int>(i),now);return;
      }
      initial[i]=s.position;command_target[i]=s.torque?s.goal_position:s.position;
    }
    target=HOME;board_compensation={};compensation_ticks=0;
    factory_active=true;full_pose_motion=false;safe_hold_mask=0;
    stop_hold_latched=false;stop_write_ok=false;reached_count=0;
    home_feedback.active=true;home_feedback.startup=true;home_feedback.outcome="tracking";
    home_feedback.original_motion_since=now;
    state=State::Homing;motion_kind="home";reason.clear();
#ifdef EXPERIMENT_L0
    factoryPhase(FactoryStep::Base,now);
    command_target=HOME;motion_mask=last_requested_mask=0x3f;
    motion_speed=40;motion_acceleration=2;deadline_ms=6000;
    for(size_t i=0;i<N;++i){
      const int delta=HOME[i]-initial[i];
      direction[i]=(delta>0)-(delta<0);
      best_residual[i]=std::abs(delta);advance_at[i]=now;
      const uint32_t duration=4000u+2000u*best_residual[i]/(i==5?30u:40u);
      deadline_ms=std::max(deadline_ms,duration);
    }
    home_feedback.original_deadline_ms=deadline_ms;
    home_feedback.last_drive_write_ms=now;home_feedback.last_drive_frame=frame.number;
    ++target_writes;
    if(!hw.syncHome(HOME))fail("target_write_failed",-1,now);
#else
    factoryMove(FactoryStep::Base,0,now);
#endif
  }
  void finishFactoryHome(uint32_t now){
    // One snapshot, one verdict. No trim, hold rewrite or second attempt.
    int bad=-1;
    home_result_frame=frame.number;
    for(size_t i=0;i<N;++i){
      home_result[i]=frame.samples[i].position;
      if(!L0 && bad<0 && std::abs(home_result[i]-HOME[i])>POSITION_TOLERANCE)bad=static_cast<int>(i);
    }
    factory_active=false;motion_mask=0;home_feedback.active=false;home_feedback.quiet_tracking=false;
    if(L0){
      // The observed pose is the drift reference, not a new drive command.
      home_feedback.outcome="home_observed";reached=false;
      completed_motion_mask=safe_hold_mask=0x3f;safe_hold_goal=command_target;
      safe_hold_reference=home_result;reached_count=stationary_count;
      for(size_t i=0;i<N;++i){
        const ResponseAnchor home{safe_hold_goal[i],home_result[i]};
        response[i]={home,home};
      }
      state=lease?State::Manual:State::Ready;reason.clear();return;
    }
    reached=bad<0;home_feedback.outcome=reached?"reached":"home_settled_offset";
    if(!reached){
      fail("home_settled_offset",bad,now);return;
    }
    completed_motion_mask=safe_hold_mask=0x3f;safe_hold_goal=command_target;
    safe_hold_reference=HOME;reached_count=stationary_count;state=State::Ready;reason.clear();
  }
  void monitorFactoryHome(uint32_t now){
    int bad;
    if(const char* error=health(now,false,bad)){fail(error,bad,now);return;}
    const uint32_t age=elapsed(now,motion_since);
    const bool control=factory_step==FactoryStep::Release || factory_step==FactoryStep::Calibrate ||
                       factory_step==FactoryStep::Restore;
    if(age>(control?1500u:deadline_ms)){fail("motion_timeout",factory_axis,now);return;}
    const bool released=factory_step>=FactoryStep::Release && factory_step<=FactoryStep::Calibrate;
    for(size_t i=0;i<N;++i){
      const auto& s=frame.samples[i];
      const auto dt=elapsed(s.at,home_last_sample_at[i]);
      if(!dt || dt>=0x80000000u || elapsed(s.at,motion_since)>=0x80000000u){
        if(age>FRESH_MS)fail("feedback_lost",static_cast<int>(i),now);
        home_feedback.quiet_tracking=false;probe_quiet_tracking=false;stationary_count=0;
        return;
      }
      if(s.torque!=(i!=2 || !released)){
        fail("torque_lost",static_cast<int>(i),now);return;
      }
      if(i==2 && released)continue;
      if(s.goal_position!=command_target[i]){
        fail("goal_acceptance_failed",static_cast<int>(i),now);return;
      }
      if(!L0 && i!=size_t(factory_axis) && std::abs(s.position-command_target[i])>32){
        fail("inactive_axis_drift",static_cast<int>(i),now);return;
      }
    }
    for(size_t i=0;i<N;++i)home_last_sample_at[i]=frame.samples[i].at;
#ifdef EXPERIMENT_L0
    // Each axis keeps its own progress clock. A stopped axis cannot be
    // concealed by progress on a different joint in the same sync packet.
    const bool quiet=stationary && probe_quiet_tracking &&
                     elapsed(now,probe_quiet_since)>=TERMINAL_QUIET_MS;
    for(size_t i=0;i<N;++i){
      const int delta=HOME[i]-frame.samples[i].position;
      const int residual=std::abs(delta);
      if(direction[i]*delta < -20 || residual>best_residual[i]+20){
        fail("reversed",static_cast<int>(i),now);return;
      }
      if(residual+2<best_residual[i]){best_residual[i]=residual;advance_at[i]=now;}
      // Per-axis progress must not depend on a different axis still moving.
      const int progress=std::abs(HOME[i]-initial[i])-best_residual[i];
      const bool still=!frame.samples[i].moving && std::abs(frame.samples[i].speed)<=1;
      if(residual>RESPONSE_WINDOW && (progress<RESPONSE_PROGRESS || !still) &&
         (quiet || elapsed(now,advance_at[i])>500)){
        fail("stalled",static_cast<int>(i),now);return;
      }
    }
    if(quiet)finishFactoryHome(now);
    return;
#else
    const auto& follower=frame.samples[2];
    if(factory_step==FactoryStep::Release){
      factoryMove(FactoryStep::Shoulder,1,now);return;
    }
    if(factory_step==FactoryStep::Calibrate){
      if(std::abs(follower.position-HOME[2])>POSITION_TOLERANCE ||
         std::abs(follower.goal_position-follower.position)>POSITION_TOLERANCE ||
         std::abs(frame.samples[1].position-HOME[1])>POSITION_TOLERANCE){
        fail("follower_middle_unverified",2,now);return;
      }
      command_target[2]=follower.goal_position;
      factoryPhase(FactoryStep::Restore,now);
      if(!hw.followerTorque(true))fail("follower_restore_failed",2,now);
      return;
    }
    if(factory_step==FactoryStep::Restore){
      if(age>=10)factoryMove(FactoryStep::Elbow,3,now);
      return;
    }
    const int i=factory_axis;
    const int delta=HOME[i]-frame.samples[i].position;
    const int residual=std::abs(delta);
    if(direction[i]*delta < -20 || residual>best_residual[i]+20){fail("reversed",i,now);return;}
    if(residual+2<best_residual[i]){best_residual[i]=residual;advance_at[i]=now;}
    if(residual>32 && elapsed(now,advance_at[i])>500){fail("stalled",i,now);return;}
    // Motion completion only sequences the joints. The accuracy verdict is
    // deferred until the jaw is quiet. Never calibrate a moving shoulder.
    if(!stationary){home_feedback.quiet_tracking=false;return;}
    if(factory_step==FactoryStep::Shoulder){
      if(residual>POSITION_TOLERANCE){fail("shoulder_not_at_calibration_pose",1,now);return;}
      if(!home_feedback.quiet_tracking){home_feedback.quiet_tracking=true;home_feedback.quiet_since=now;}
      if(elapsed(now,home_feedback.quiet_since)<1200)return;
      home_feedback.quiet_tracking=false;
      factoryPhase(FactoryStep::Calibrate,now);
      if(!hw.calibrateFollower())fail("follower_calibration_failed",2,now);
      return;
    }
    if(!probe_quiet_tracking || elapsed(now,probe_quiet_since)<TERMINAL_QUIET_MS)return;
    if(residual>32){fail("stalled",i,now);return;}
    switch(factory_step){
      case FactoryStep::Base:
        factoryPhase(FactoryStep::Release,now);
        if(!hw.followerTorque(false))fail("follower_release_failed",2,now);
        break;
      case FactoryStep::Elbow:
        elbow_before_wrist=frame.samples[3].position;
        factoryMove(FactoryStep::Wrist,4,now);break;
      case FactoryStep::Wrist:
        elbow_before_jaw=frame.samples[3].position;
        factoryMove(FactoryStep::Jaw,5,now);break;
      case FactoryStep::Jaw:finishFactoryHome(now);break;
      default:break;
    }
#endif
  }
  bool startHomeFeedback(uint32_t now,bool allow_empty,bool startup){
    const auto& waypoint=route==Route::Anchor?route_origin:HOME;
    uint8_t eligible=0;
    for(size_t i=0;i<N;++i)if(waypoint[i]!=frame.samples[i].position &&
        !(i==5 && waypoint[i]>frame.samples[i].position && !allow_empty))eligible|=static_cast<uint8_t>(1<<i);
    if(eligible && !terminalParameters(eligible)){motion_start_error="home_feedback_parameters_unverified";return false;}
    if(!startMotion(waypoint,0x3f,40,2,now,true,false,std::nullopt,"home_feedback"))return false;
    if(route==Route::Anchor)board_compensation.source_mode="trajectory_exempt";
    home_feedback.active=true;home_feedback.eligible_mask=eligible;
    home_feedback.allow_empty_gripper_free_motion=allow_empty;home_feedback.startup=startup;
    home_feedback.directions=direction;home_feedback.original_motion_since=motion_since;home_feedback.original_deadline_ms=deadline_ms;
    home_feedback.last_drive_write_ms=now;home_feedback.last_drive_frame=frame.number;home_feedback.outcome="tracking";
    for(size_t i=0;i<N;++i)home_last_sample_at[i]=frame.samples[i].at;
    return true;
  }
  void prepareHomeTrim(uint32_t now,HomeFeedbackProposal& proposal){
    auto& h=home_feedback;
    if(!h.active || h.waiting_acceptance || !motion_mask || current_fault)return;
    if(h.last_observed_frame==frame.number)return;
    h.last_observed_frame=frame.number;
    bool independent_samples=true;
    for(size_t i=0;i<N;++i){const uint32_t dt=elapsed(frame.samples[i].at,home_last_sample_at[i]);independent_samples=independent_samples && dt>0 && dt<0x80000000u;home_last_sample_at[i]=frame.samples[i].at;}
    if(!independent_samples){h.quiet_tracking=false;h.quiet_frames=0;return;}
    // Keep independent sample tracking current, but never let another trim
    // renew an unresolved trim's observation window. Every participating axis
    // must first make real progress to the saved goal.
    if(h.observation_mask){h.quiet_tracking=false;h.quiet_frames=0;return;}
    bool quiet=stationary && fresh(now);
    for(const auto& sample:frame.samples)quiet=quiet && !sample.moving && std::abs(sample.speed)<=3;
    bool restart=!h.quiet_tracking;
    for(size_t i=0;i<N;++i){h.quiet_low[i]=std::min(h.quiet_low[i],frame.samples[i].position);h.quiet_high[i]=std::max(h.quiet_high[i],frame.samples[i].position);restart=restart || h.quiet_high[i]-h.quiet_low[i]>2;}
    if(!quiet){h.quiet_tracking=false;h.quiet_frames=0;return;}
    if(restart){h.quiet_since=now;h.quiet_frames=0;for(size_t i=0;i<N;++i)h.quiet_low[i]=h.quiet_high[i]=frame.samples[i].position;}
    h.quiet_tracking=true;++h.quiet_frames;
    if(h.quiet_frames<3 || elapsed(now,h.quiet_since)<TERMINAL_QUIET_MS)return;
    if(h.startup)return;
    int bad;if(const char* error=health(now,true,bad)){fail(error,bad,now);return;}
    if(h.eligible_mask && !terminalParameters(h.eligible_mask)){h.outcome="home_feedback_parameters_unverified";fail(h.outcome,-1,now);return;}
    std::array<int,N> positions{};std::array<std::array<int,2>,N> bounds{};
    for(size_t i=0;i<N;++i){
      // A single noise dip into tolerance is not settled per-axis arrival.
      // Use the worst real residual in this bounded quiet window; axes whose
      // entire window is already within tolerance receive no extra drive.
      positions[i]=direction[i]>0?h.quiet_low[i]:(direction[i]<0?h.quiet_high[i]:frame.samples[i].position);
      bounds[i]={{limits[i].low,limits[i].high}};
    }
    proposal=homeFeedbackProposal(target,positions,direction,bounds,h,PAIR_TOLERANCE);
    if(!proposal.needed)return;
    if(!proposal.ok){h.outcome=proposal.reason;fail(proposal.reason,-1,now);return;}
  }
  void writeHomeTrim(uint32_t now,const HomeFeedbackProposal& proposal){
    auto& h=home_feedback;
    command_target=proposal.drive;h.offsets_ticks=proposal.offsets_ticks;++h.trim_count;h.last_trim_mask=proposal.mask;
    h.waiting_acceptance=true;h.last_drive_write_ms=now;h.last_drive_frame=frame.number;h.quiet_tracking=false;h.quiet_frames=0;
    h.outcome="tracking";++target_writes;
    // Original target/initial/direction/progress timers and deadline are untouched.
    if(!hw.targets(command_target,proposal.mask,motion_speed,motion_acceleration)){fail("target_write_failed",-1,now);return;}
    // Only a successful legal trim creates this fixed, per-axis observation.
    h.observation_mask=proposal.mask;h.trim_best_residual=best_residual;h.trim_accepted_ms=0;
  }
  void monitorMotion(uint32_t now) {
    int bad; if(const char* error=health(now,false,bad)) { fail(error,bad,now); return; }
    if(full_pose_motion)for(size_t i=0;i<N;++i){
      const int low=std::min(initial[i],target[i])-32;
      const int high=std::max(initial[i],target[i])+32;
      if(frame.samples[i].position<low || frame.samples[i].position>high){
        fail("pose_tracking_envelope",static_cast<int>(i),now);return;
      }
    }
    if(terminal_feedback.active || home_feedback.active)for(size_t i=0;i<N;++i){
      const int low=std::min(initial[i],target[i])-32,high=std::max(initial[i],target[i])+32;
      if(frame.samples[i].position<low || frame.samples[i].position>high){fail("pose_tracking_envelope",static_cast<int>(i),now);return;}
    }
    if(pending_home_acceptance) {
      if(elapsed(now,motion_since)>FRESH_MS){fail("goal_acceptance_timeout",-1,now);return;}
      int enabled=0,first_off=-1;
      for(size_t i=0;i<N;++i){
        if((acceptance_mask&(1<<i)) && frame.samples[i].goal_position!=command_target[i]){fail("goal_acceptance_failed",static_cast<int>(i),now);return;}
        if(frame.samples[i].torque)++enabled;else if(first_off<0)first_off=static_cast<int>(i);
      }
      if(enabled!=static_cast<int>(N) && (state==State::Homing || full_pose_motion || probe_motion)){
        fail(enabled?"mixed_torque_after_target":"torque_not_enabled",first_off,now);return;
      }
      pending_home_acceptance=false;
    }
    if(terminal_feedback.active && terminal_feedback.waiting_acceptance){
      if(elapsed(now,terminal_feedback.last_drive_write_ms)>FRESH_MS){fail("goal_acceptance_timeout",terminal_feedback.index,now);return;}
      bool accepted=frame.number!=terminal_feedback.last_drive_frame;
      for(size_t i=0;i<N;++i)if((acceptance_mask&(1<<i)) && frame.samples[i].goal_position!=command_target[i])accepted=false;
      if(accepted)terminal_feedback.waiting_acceptance=false;
    }
    if(home_feedback.active && home_feedback.waiting_acceptance){
      if(elapsed(now,home_feedback.last_drive_write_ms)>FRESH_MS){fail("goal_acceptance_timeout",-1,now);return;}
      bool accepted=frame.number!=home_feedback.last_drive_frame;
      for(size_t i=0;i<N;++i)if(home_feedback.last_trim_mask&(1<<i)){
        const uint32_t after_write=elapsed(frame.samples[i].at,home_feedback.last_drive_write_ms);
        if(frame.samples[i].goal_position!=command_target[i] || after_write==0 || after_write>=0x80000000u)accepted=false;
      }
      if(accepted){home_feedback.waiting_acceptance=false;home_feedback.trim_accepted_ms=now;}
    }
    // A compensated arrival also requires the actual command still to be owned.
    if(board_compensation.applied())for(size_t i=0;i<N;++i)
      if((acceptance_mask&(1<<i)) && frame.samples[i].goal_position!=command_target[i]){
        fail("goal_acceptance_failed",static_cast<int>(i),now);return;
      }
    if(terminal_feedback.active && !terminal_feedback.waiting_acceptance)for(size_t i=0;i<N;++i)
      if((acceptance_mask&(1<<i)) && frame.samples[i].goal_position!=command_target[i]){fail("goal_acceptance_failed",static_cast<int>(i),now);return;}
    if(home_feedback.active)for(size_t i=0;i<N;++i){
      if((!home_feedback.waiting_acceptance || !(home_feedback.last_trim_mask&(1<<i))) && frame.samples[i].goal_position!=command_target[i]){fail("goal_acceptance_failed",static_cast<int>(i),now);return;}
      if(direction[i] && direction[i]*(target[i]-frame.samples[i].position)<-POSITION_TOLERANCE){fail("home_feedback_overshoot",static_cast<int>(i),now);return;}
      if(!direction[i] && std::abs(target[i]-frame.samples[i].position)>POSITION_TOLERANCE){
        fail("home_feedback_zero_direction",static_cast<int>(i),now);return;
      }
    }
    if(const char* error=health(now,true,bad)) { fail(error,bad,now); return; }
    if(elapsed(now,motion_since)>deadline_ms) { fail("motion_timeout",-1,now); return; }
    bool independent_home_samples=true;
    if(home_feedback.active)for(size_t i=0;i<N;++i){const uint32_t dt=elapsed(frame.samples[i].at,home_last_sample_at[i]);independent_home_samples=independent_home_samples && dt>0 && dt<0x80000000u;}
    bool arrived=!terminal_feedback.waiting_acceptance && !home_feedback.waiting_acceptance && independent_home_samples;
    if(home_feedback.active && route!=Route::Direct){
      if(std::abs(frame.samples[1].position+frame.samples[2].position-HOME_PAIR_REFERENCE)>AUTO_HOME_PAIR_TOLERANCE){
        fail("route_shoulder_drift",1,now);return;
      }
      for(size_t i=0;i<N;++i){
        const auto& s=frame.samples[i];
        if(s.goal_position!=command_target[i]){
          if(elapsed(now,home_feedback.last_drive_write_ms)>FRESH_MS){
            fail("route_goal_unverified",static_cast<int>(i),now);return;
          }
          arrived=false;
        }
        if(route==Route::Anchor && elapsed(now,motion_since)<500)arrived=false;
        if(s.position<std::min(initial[i],target[i])-POSITION_TOLERANCE ||
           s.position>std::max(initial[i],target[i])+POSITION_TOLERANCE){
          fail("route_deviation",static_cast<int>(i),now);return;
        }
      }
    }
    uint8_t progressing_pending_mask=0;
    for(size_t i=0;i<N;++i) if(motion_mask&(1<<i)) {
      const auto& sample=frame.samples[i];
      const int progress=direction[i]*(sample.position-initial[i]);
      const int residual=std::abs(target[i]-sample.position);
      best_progress[i]=std::max(best_progress[i],progress);
      if(best_progress[i]-progress>30 || progress < -20) { fail("reversed",static_cast<int>(i),now); return; }
      // Only a new best distance to the target advances the timer. Continuing
      // past the target, returning from an oscillation, and idle jitter do not.
      const bool fine_probe=(probe_motion || motion_kind=="position") && std::abs(target[i]-initial[i])<=64 && residual<=32;
      const int progress_margin=fine_probe?0:2;
      if(residual+progress_margin<best_residual[i]) {best_residual[i]=residual;advance_at[i]=now;}
      if(home_feedback.active && !home_feedback.waiting_acceptance && (home_feedback.observation_mask&(1<<i))){
        const uint32_t after_write=elapsed(sample.at,home_feedback.last_drive_write_ms);
        if(after_write>0 && after_write<0x80000000u && home_feedback.trim_best_residual[i]-residual>=3 &&
           home_feedback.trim_best_residual[i]-best_residual[i]>=3)
          home_feedback.observation_mask&=static_cast<uint8_t>(~(1<<i));
      }
      const bool pending=direction[i]*(target[i]-sample.position)>POSITION_TOLERANCE;
      if(pending && residual<=best_residual[i]+2 && direction[i]*sample.speed>=0 &&
         std::abs(target[i]-initial[i])-best_residual[i]>=3 && elapsed(now,advance_at[i])<600)
        progressing_pending_mask|=static_cast<uint8_t>(1<<i);
      if(residual>POSITION_TOLERANCE) arrived=false;
    }
    // Pose stages write all six goals. Small already-settled joints need not
    // own progress timers, but every written goal must satisfy final tolerance.
    if(full_pose_motion)for(size_t i=0;i<N;++i)
      if(std::abs(target[i]-frame.samples[i].position)>POSITION_TOLERANCE)arrived=false;
    // A command alone cannot clear a contact guard. Require observed opening
    // beyond the existing positioning tolerance, after health/direction checks.
    if(gripper_contact_pending && motion_mask==0x20 && direction[5]<0 && initial[5]-frame.samples[5].position>POSITION_TOLERANCE)
      gripper_contact_pending=false;
    reached_count=(arrived && stationary)?reached_count+1:0;
    const bool record_home=home_feedback.active && home_feedback.startup && route!=Route::Anchor;
    bool offset=false;
    if(record_home){
      HomeFeedbackProposal unused;
      prepareHomeTrim(now,unused);
      const auto& h=home_feedback;
      if(!independent_home_samples || !h.quiet_tracking || h.quiet_frames<3 ||
         elapsed(now,h.quiet_since)<TERMINAL_QUIET_MS)return;
      bool near=true;
      for(size_t i=0;i<N;++i){
        const int residual=std::abs(target[i]-frame.samples[i].position);
        if(residual<=POSITION_TOLERANCE)continue;
        offset=true;
        if(residual>32 || std::abs(initial[i]-target[i])-residual<3 ||
           (i==5 && direction[i]>0))near=false;
      }
      if(near){
        home_result_frame=frame.number;
        for(size_t i=0;i<N;++i)home_result[i]=frame.samples[i].position;
      }else offset=false;
    }
    if(reached_count>=3 || offset) {
      for(size_t i=0;i<N;++i) if(!(motion_mask&(1<<i)) && std::abs(frame.samples[i].position-initial[i])>20) {
        fail("inactive_axis_drift",static_cast<int>(i),now); return;
      }
      if(home_feedback.active && route==Route::Anchor){
        route=Route::Final;
        if(!startHomeFeedback(now,home_feedback.allow_empty_gripper_free_motion,true) && !current_fault)
          fail(motion_start_error,-1,now);
        return;
      }
      if(probe_motion){probe_completed=true;probe_completed_at=now;}
      reached=!offset;completed_motion_mask=full_pose_motion?0x3f:motion_mask;
      for(size_t i=0;i<N;++i)if(completed_motion_mask&(1<<i)){safe_hold_goal[i]=command_target[i];safe_hold_reference[i]=target[i];}
      safe_hold_mask|=completed_motion_mask;
      if(terminal_feedback.active){terminal_feedback.active=false;terminal_feedback.waiting_acceptance=false;terminal_feedback.quiet_tracking=false;terminal_feedback.outcome="reached";}
      if(home_feedback.active){home_feedback.active=false;home_feedback.waiting_acceptance=false;home_feedback.quiet_tracking=false;home_feedback.observation_mask=0;home_feedback.outcome="reached";}
      motion_mask=0; state=lease?State::Manual:State::Ready; reason.clear();
      if(offset){reason="home_settled_offset";home_feedback.outcome="home_settled_offset";}
      return;
    }
    // Only a fully qualified first trim can win a same-frame stall race.
    // Check every uncovered axis before committing the single bus write.
    HomeFeedbackProposal trim;
    const bool first_trim=home_feedback.active && home_feedback.trim_count==0;
    const bool startup_home=home_feedback.active && home_feedback.startup;
    if(first_trim && !record_home){
      prepareHomeTrim(now,trim);
      if(current_fault)return;
    }
    // Preserve each axis's progress clock. Only judge a startup stall after
    // the whole group is quiet and the first correction has had its window.
    const bool review_stalls=!startup_home || (stationary && independent_home_samples &&
        (!first_trim || (home_feedback.quiet_tracking && home_feedback.quiet_frames>=3 &&
          elapsed(now,home_feedback.quiet_since)>=TERMINAL_QUIET_MS)));
    for(size_t i=0;i<N;++i) if(review_stalls && (motion_mask&(1<<i))) {
      if(trim.ok && (trim.mask&(1<<i)))continue;
      int residual=std::abs(target[i]-frame.samples[i].position);
      if(residual<=POSITION_TOLERANCE) continue;
      const bool fine_probe=(probe_motion || motion_kind=="position") && std::abs(target[i]-initial[i])<=64 && residual<=32;
      const uint32_t progress_timeout=fine_probe?3000u:1500u;
      if(elapsed(now,advance_at[i])>progress_timeout) {
        // A short joint may wait for another still-pending joint to converge.
        // The fixed motion-start deadline above bounds the whole group; no
        // feedback or grace entry renews it. Exclude this joint explicitly.
        // Goal acceptance and moving/speed flags do not advance advance_at.
        // The acceptance budget and the one-shot post-acceptance observation
        // only defer this axis's stall; all checks above retain priority.
        const bool trim_observation=home_feedback.active && (home_feedback.observation_mask&(1<<i)) &&
          (home_feedback.waiting_acceptance?elapsed(now,home_feedback.last_drive_write_ms)<=FRESH_MS:
            elapsed(now,home_feedback.trim_accepted_ms)<=HOME_TRIM_OBSERVATION_MS);
        const bool grace=trim_observation || (!startup_home && residual<=32 && (progressing_pending_mask & ~(1<<i)));
        if(!grace) {
          if(i==5 && direction[5]>0 && stationary && ((motion_mask==0x20 && state==State::Manual && lease) || (home_feedback.active && !home_feedback.allow_empty_gripper_free_motion))){
            for(size_t other=0;other<N;++other)if(other!=5 && !(motion_mask&(1<<other)) && std::abs(frame.samples[other].position-initial[other])>20){
              fail("inactive_axis_drift",static_cast<int>(other),now);return;
            }
            gripper_contact_pending=true;
            gripper_contact={true,now,initial[5],target[5],frame.samples[5]};
            // This is only obstruction evidence, never measured grasp force.
            if(home_feedback.active){home_feedback.outcome="gripper_contact_pending";stop(now,false,true,false);}
            else stop(now,true,false,false);
            if(!current_fault)reason="gripper_contact_pending";
            return;
          }
          fail("stalled",static_cast<int>(i),now);return;
        }
      }
    }
    monitorTerminal(now);
    if(!first_trim && home_feedback.active)prepareHomeTrim(now,trim);
    if(trim.ok && home_feedback.active && !current_fault)writeHomeTrim(now,trim);
  }
  void expireVisual(uint32_t now){
    if(!visual.active)return;
    if(elapsed(now,visual.started)>20000){fail("visual_session_timeout",-1,now);return;}
    if(elapsed(now,visual.updated)>700 || (visual.has_goal && elapsed(now,visual.observed_after)>700)){fail("visual_observation_timeout",-1,now);return;}
    if(visual.goal_pending && elapsed(now,visual.written)>FRESH_MS)fail("goal_acceptance_timeout",-1,now);
  }
  void monitorVisual(uint32_t now){
    expireVisual(now);if(!visual.active)return;
    int bad;if(const char* error=health(now,true,bad)){fail(error,bad,now);return;}
    for(size_t i=0;i<N;++i){
      const auto& sample=frame.samples[i];
      // The reviewed window is an actual-position bound, not an expanded
      // mechanical limit or a target-relative band that moves with updates.
      if(sample.position<visual.bounds[i].low || sample.position>visual.bounds[i].high){fail("visual_window_exceeded",static_cast<int>(i),now);return;}
      if(visual.goal_pending && sample.goal_position!=target[i]){fail("goal_acceptance_failed",static_cast<int>(i),now);return;}
    }
    visual.goal_pending=false;
    const uint32_t dt=elapsed(now,visual.last_feedback);visual.last_feedback=now;
    if(!visual.has_goal)return;
    bool arrived=true;
    for(size_t i=0;i<N;++i){
      const int p=frame.samples[i].position;
      const bool pending=std::abs(target[i]-p)>POSITION_TOLERANCE;
      arrived=arrived && !pending;
      if(!visual.signs[i])continue;
      const int advance=visual.signs[i]*(p-visual.best_positions[i]);
      if(advance < -20){fail("reversed",static_cast<int>(i),now);return;}
      if(advance>=3){visual.best_positions[i]=p;visual.stalled_ms[i]=0;}
      else if(pending)visual.stalled_ms[i]+=dt;
      if(visual.stalled_ms[i]>1500){fail("stalled",static_cast<int>(i),now);return;}
    }
    reached_count=arrived && stationary?reached_count+1:0;reached=reached_count>=3;
  }
  uint8_t cold_frames=0;
  std::array<uint32_t,N> cold_at{};
  bool pristineReady() const {
    return state==State::Ready && cycle==Cycle::Consumed && !lease && !pending_lease &&
           !current_fault && !fault.present && !safe_hold_mask && !startup_attempts &&
           !target_writes && !hold_writes && stationary && !gripper_contact_pending;
  }
  void observeColdHome(uint32_t now){
    int bad;
    if(!pristineReady() || health(now,true,bad)){cold_frames=0;return;}
    for(size_t i=0;i<N;++i){
      const auto& s=frame.samples[i];
      const auto gap=elapsed(s.at,cold_at[i]);
      if(s.packet_size!=77 || s.transport_error!=TransportError::None || s.moving || s.speed ||
         s.goal_position!=HOME[i] || HOME[i]<limits[i].low || HOME[i]>limits[i].high ||
         std::abs(s.position-HOME[i])>POSITION_TOLERANCE ||
         (cold_frames && (!gap || gap>FRESH_MS))){cold_frames=0;return;}
    }
    for(size_t i=0;i<N;++i)cold_at[i]=frame.samples[i].at;
    if(cold_frames<3)++cold_frames;
  }
  std::string home_block;
  const char* homeBlock(uint32_t now,bool automatic=false) {
    route=Route::Direct;
    if(!on_tracking || elapsed(now,on_since)<800 || cycle!=Cycle::Consumed)
      return "home_power_unverified";
    home_block.clear();
    for(size_t i=0;i<N;++i){
      route_origin[i]=frame.samples[i].position;
      if(std::abs(frame.samples[i].position-HOME[i])<=POSITION_TOLERANCE)continue;
      home_block+=home_block.empty()?"home_path_unverified:":",";
      home_block+=std::to_string(IDS[i]);
    }
    if(!home_block.empty()){
      if(!automatic)return home_block.c_str();
      route=Route::Anchor;
    }
    // health() independently checks mechanical limits and shoulder divergence.
    if(L0 && automatic)return nullptr;
    const int pair_error=frame.samples[1].position+frame.samples[2].position-(automatic?HOME_PAIR_REFERENCE:4096);
    if(std::abs(pair_error)>(automatic?AUTO_HOME_PAIR_TOLERANCE:POSITION_TOLERANCE))
      return "home_pair_invalid:12,13";
    return nullptr;
  }
  bool experimentStart(uint32_t now) const {
    if(!on_tracking || elapsed(now,on_since)<800 || cycle!=Cycle::Consumed)return false;
    for(size_t i=0;i<N;++i){
      const auto& s=frame.samples[i];
      if(s.position<limits[i].low || s.position>limits[i].high)return false;
    }
    return true;
  }
  bool verifiedTakeover() const {
    if(unchangedHoldMask()!=0x3f)return false;
    for(size_t i=0;i<N;++i){
      const auto& sample=frame.samples[i];
      if(sample.packet_size!=77 || sample.transport_error!=TransportError::None ||
         sample.goal_position<limits[i].low || sample.goal_position>limits[i].high ||
         std::abs(sample.position-safe_hold_reference[i])>POSITION_TOLERANCE)return false;
    }
    return true;
  }

  const char* timedEntry() const {
    // L0 is the operator teaching mode. It uses the current measured pose as
    // its anchor and does not require the experimental HOME hold gate.
    if(L0)return nullptr;
    if(std::abs(safe_hold_goal[1]+safe_hold_goal[2]-4096)>POSITION_TOLERANCE)
      return "shoulder_hold_outside_8";
    // L0 preserves the measured pair sum; health() checks mechanical divergence.
    if(!L0 && std::abs(frame.samples[1].position+frame.samples[2].position-HOME_PAIR_REFERENCE)>POSITION_TOLERANCE)
      return "shoulder_start_outside_8";
    if(!verifiedTakeover())return "trajectory_hold_changed";
    if(!L0)for(size_t i=0;i<N;++i)
      if(std::abs(safe_hold_goal[i]-frame.samples[i].position)>32)return "hold_offset_exceeded";
    return nullptr;
  }
  const char* shoulderEntry() const {
    if(L0){
      const int reference=safe_hold_goal[1]+safe_hold_goal[2];
      if(std::abs(frame.samples[1].position+frame.samples[2].position-reference)>PAIR_TOLERANCE)
        return "shoulder_divergence";
      return nullptr;
    }
    if(std::abs(frame.samples[1].position+frame.samples[2].position-4096)>POSITION_TOLERANCE)
      return "shoulder_start_outside_8";
    if((unchangedHoldMask()&6)!=6)return "shoulder_hold_unverified";
    // A feedback-anchored start cannot silently unload a corrected HOME hold.
    for(size_t i=1;i<=2;++i)
      if(frame.samples[i].position!=safe_hold_goal[i])return "shoulder_handoff_required";
    return nullptr;
  }

  Result takeover(const Confirm& c,uint32_t now) {
    if(!c.confirm || !c.workspace || !c.physical_stop) return {false,"confirmation_required"};
    if(cycle==Cycle::Invalid) return {false,"power_cycle_required"};
    if(visual.active || motion_mask || state==State::Stopping || state==State::Checking) return {false,"busy"};
    int bad; if(const char* error=health(now,true,bad)) return {false,error};
    if(!stationary) return {false,"stationary_unverified"};
    if(state==State::Fault && (!fault.present || !current_fault_recoverable || !stop_write_ok)) return {false,"fault_requires_inspection"};
    // Historical first fault remains immutable after explicit successful recovery.
    if(L0){
      if(lease)return {false,"busy"};
      if(const char* block=experimentBlock(now))return {false,block};
      // Teaching mode anchors control to the current measured pose. It does
      // not require the experimental HOME observation or hold reference.
      for(size_t i=0;i<N;++i){safe_hold_goal[i]=safe_hold_reference[i]=frame.samples[i].position;}
      safe_hold_mask=0x3f;
      // Establish a measured teaching hold before the first Jog. Startup
      // synchronization can leave small goal/encoder residuals. If those old
      // goals remain active, untouched joints drift while the operator moves
      // the base and the trajectory monitor reports a false tracking fault.
      if(!hw.targets(safe_hold_goal,0x3f,40,2)){
        latchFault("target_write_failed",-1,now,false);state=State::Fault;reason="target_write_failed";
        return {false,"target_write_failed"};
      }
      ++hold_writes;
      // Teaching mode may be entered after a reset that did not qualify as a
      // full power cycle. Anchor tracking diagnostics to this measured pose so
      // the previous HOME result cannot create a false multi-thousand-tick
      // tracking error on the first Jog.
      home_result_frame=frame.number;
      for(size_t i=0;i<N;++i){
        home_result[i]=frame.samples[i].position;
        response[i]={{frame.samples[i].goal_position,frame.samples[i].position},
                     {frame.samples[i].goal_position,frame.samples[i].position}};
      }
      lease=true;last_heartbeat=now;state=State::Manual;reason.clear();
      return {true,nullptr};
    }
    if(!experimentStart(now))return {false,"start_outside_window"};
    // Only begin on a pristine boot may adopt the independently known HOME.
    if(pristineReady() && cold_frames==3){
      safe_hold_reference=safe_hold_goal=HOME;
      safe_hold_mask=0x3f;
      cold_frames=0;
    }
    if(!verifiedTakeover())return {false,"takeover_hold_unverified"};
    pending_lease=true; lease=false; stop_hold_latched=false;
    stop(now,false,false,false,true); reason="verifying_hold";
    return {state==State::Stopping,state==State::Stopping?nullptr:"stop_unverified"};
  }
public:
  const char* experimentBlock(uint32_t now){
    if(current_fault || state==State::Fault)return "fault_requires_inspection";
    if(motion_mask || pending_lease || (state!=State::Ready && state!=State::Manual))return "busy";
    if(gripper_contact_pending)return "gripper_contact_pending";
    int bad;
    if(const char* error=health(now,true,bad))return error;
    if(!L0 && !experimentStart(now))return "start_outside_window";
    if(!stationary)return "stationary_unverified";
    if(L0)return nullptr;
    return timedEntry();
  }
  const VisualWindow& visualWindow()const{return visual;}
  const TimedTrajectory& timedTrajectory()const{return trajectory;}
  const std::array<int,N>& holdGoals()const{return safe_hold_goal;}
  uint8_t verifiedHoldMask()const{return safe_hold_mask;}
  uint8_t requestedMask()const{return last_requested_mask;}
  bool encoderSettled(uint32_t now)const{
    return probe_quiet_tracking && elapsed(now,probe_last_frame)<=FRESH_MS &&
           elapsed(now,probe_quiet_since)>=PROBE_SETTLE_MS;
  }
  bool visualSettled(uint32_t now)const{
    return visual.active && visual.has_goal && !visual.goal_pending && stationary && reached && encoderSettled(now);
  }
  State state=State::WaitingPower;
  Frame frame{};
  Fault fault{};
  std::array<Limit,N> limits{};
  std::array<int,N> initial=HOME,target=HOME,command_target=HOME;
  int compensation_ticks=0;
  CompensationSelection board_compensation{};
  bool powered=false, stationary=false, reached=false, lease=false;
  int supply_mv=0;
  uint32_t target_writes=0,hold_writes=0,startup_attempts=0;
  std::string reason="power_cycle_required";
  std::string motion_kind="none";
  Controller(Hardware& hardware,Profile mechanical,bool allow_startup_empty_gripper=false):hw(hardware),profile(mechanical),cycle(hw.loadCycle()),startup_empty_gripper_free_motion(allow_startup_empty_gripper) {limits=profile.limits;}
  bool profileConfigured() const {return profile.verified;}
  bool profileVerified(uint32_t now) {return powered && fresh(now) && limitsValid();}
  bool feedbackValid(uint32_t now) const {return supply_valid && powered && fresh(now);}
  uint32_t feedbackAge(uint32_t now) const {return elapsed(now,frame.at);}
  bool faultActive() const {return current_fault;}
  bool gripperContactPending() const {return gripper_contact_pending;}
  const GripperContact& gripperContact() const {return gripper_contact;}
  const TerminalFeedback& terminalFeedback() const {return terminal_feedback;}
  const HomeFeedback& homeFeedback() const {return home_feedback;}
  uint32_t home_result_frame=0;
  std::optional<std::array<int,2>> startup_pair;
  int elbow_before_wrist=-1,elbow_before_jaw=-1;
  std::array<int,N> home_result{};
  const StopEvidence& stopEvidence() const {return stop_evidence;}
  uint32_t latestFaultEventId() const {return latest_fault_event_id;}
  const Fault* faultEvent(uint32_t id) const {
    if(!id)return nullptr;
    for(const auto& event:fault_events)if(event.id==id)return &event.evidence;
    return nullptr;
  }
  bool torqueOn() const {if(!have_previous)return false;for(const auto& s:frame.samples)if(!s.valid || !s.torque)return false;return true;}
  bool recoverable(uint32_t now) {
    int bad; return state==State::Fault && fault.present && current_fault_recoverable && stop_write_ok && stationary &&
      experimentStart(now) && !visual.active && !motion_mask &&
      health(now,true,bad)==nullptr && verifiedTakeover();
  }
  bool needsFeedback() const {return powered || state==State::Checking || motion_mask;}
  bool activeMotion() const {return motion_mask!=0;}
  void coldPowerWitness(bool qualified,bool marker_verified,uint32_t now) {
    if(!marker_verified){cycle=Cycle::Invalid;latchFault("power_witness_unverified",-1,now,false);state=State::Fault;return;}
    if(qualified){
      if(!hw.saveCycle(Cycle::Armed)){cycle=Cycle::Invalid;latchFault("persistence_failed",-1,now,false);state=State::Fault;return;}
      cycle=Cycle::Armed;startup_pending=false;pending_home_acceptance=false;state=State::WaitingPower;reason="waiting_stable_power";
    }
  }
  void power(bool valid,int mv,uint32_t now) {
    if(!valid || mv<9500 || mv>12600){cold_frames=0;on_tracking=false;}
    supply_valid=valid; supply_mv=mv;
    if(!valid) {
      off_tracking=false;
      powered=false;stationary=false;stationary_count=0;
      if(motion_mask || state==State::Checking || lease)fail("power_sensor_lost",-1,now);
      else if(current_fault){latchFault("power_sensor_lost",-1,now,false);failStopVerification("power_sensor_lost");}
      return;
    }
    if(mv<3000) {
      on_tracking=false; powered=false;stationary=false;stationary_count=0;
      if(!off_tracking) {off_tracking=true;off_since=now;}
      if(motion_mask || state==State::Checking || lease) fail("power_lost",-1,now);
      else if(current_fault){latchFault("power_lost",-1,now,false);failStopVerification("power_lost");}
      if(elapsed(now,off_since)>=500 && cycle!=Cycle::Armed) {
        if(!hw.saveCycle(Cycle::Armed)) {cycle=Cycle::Invalid;latchFault("persistence_failed",-1,now,false);state=State::Fault;return;}
        cycle=Cycle::Armed; startup_pending=false;pending_home_acceptance=false;
        current_fault=false;current_fault_recoverable=false;pending_lease=false;lease=false;
        stop_hold_latched=false;stop_write_ok=false;stopping_fault=false;motion_mask=0;
        safe_hold_mask=0;stop_verify_mask=0;stop_evidence={};
        state=State::WaitingPower;reason="waiting_stable_power";
      }
      return;
    }
    off_tracking=false;
    if(mv<9500 || mv>12600) {
      on_tracking=false;
      if(motion_mask || state==State::Checking || lease) fail("power_unhealthy",-1,now);
      else if(current_fault){latchFault("power_unhealthy",-1,now,false);failStopVerification("power_unhealthy");}
      return;
    }
    if(!on_tracking) {on_tracking=true;on_since=now;}
    powered=true;
    if(elapsed(now,on_since)<800) return;
    if(cycle==Cycle::Armed && !startup_pending && !current_fault) {
      // Persist consumed before enabling torque or writing a target.
      if(!hw.saveCycle(Cycle::Consumed)) {cycle=Cycle::Invalid;latchFault("persistence_failed",-1,now,false);state=State::Fault;return;}
      cycle=Cycle::Consumed; startup_pending=true; startup_feedback_seen=false; startup_since=now; ++startup_attempts;
      reached=false;completed_motion_mask=0;home_feedback={};stop_evidence={};
      state=State::Checking;reason="startup_feedback";
      deferred_blank_jaw=false;elbow_before_wrist=elbow_before_jaw=-1;
      home_result_frame=0;
      startup_pair.reset();
    }
  }
  void feedback(const Frame& incoming,uint32_t now) {
    if(have_previous && incoming.number==previous_frame_number) return;
    previous_frame_number=incoming.number;
    bool quiet=have_previous && incoming.duration<=140;
    for(size_t i=0;i<N;++i) {
      const auto& s=incoming.samples[i];
      const bool axis_quiet=s.valid && elapsed(now,s.at)<=FRESH_MS && std::abs(s.speed)<=3 &&
          !s.moving && std::abs(s.position-last_positions[i])<=2;
      quiet=quiet && axis_quiet;
      last_positions[i]=s.position;
    }
    frame=incoming;have_previous=true;
    // Encoder quietness is a timing gate, not proof that flexible links have
    // stopped vibrating. Full-window excursion rejects slow cumulative drift.
    bool probe_quiet=fresh(now);
    for(const auto& sample:frame.samples)
      probe_quiet=probe_quiet && sample.torque && !sample.moving && std::abs(sample.speed)<=1;
    bool restart=!probe_quiet_tracking || elapsed(now,probe_last_frame)>FRESH_MS;
    for(size_t i=0;i<N;++i) {
      probe_quiet_low[i]=std::min(probe_quiet_low[i],frame.samples[i].position);
      probe_quiet_high[i]=std::max(probe_quiet_high[i],frame.samples[i].position);
      restart=restart || probe_quiet_high[i]-probe_quiet_low[i]>2;
    }
    if(probe_quiet && restart){
      probe_quiet_since=now;
      for(size_t i=0;i<N;++i)probe_quiet_low[i]=probe_quiet_high[i]=frame.samples[i].position;
    }
    probe_quiet_tracking=probe_quiet;probe_last_frame=now;
    stationary_count=quiet?stationary_count+1:0; stationary=stationary_count>=3;
    last_frame_quiet=quiet;
    observeColdHome(now);
    if(state==State::Checking && startup_pending) {
      // Enforce the deadline before this callback can start the HOME move.
      if(elapsed(now,startup_since)>STARTUP_CHECK_MS) {
        fail(fresh(now)?"startup_unverified":(frame.duration>140?"feedback_incoherent":"feedback_lost"),invalidAxis(now),now);return;
      }
      if(!fresh(now) && awaitingInitialFeedback(now)) {
        int observed_bad;
        if(const char* error=observedStartupFault(now,observed_bad)) fail(error,observed_bad,now);
        return;
      }
      startup_feedback_seen=true;
      int bad; const char* error=health(now,false,bad);
      if(error) {fail(error,bad,now);return;}
      if(const char* blocked=homeBlock(now,true)){
        startup_pending=false;state=State::Cancelled;reason=blocked;return;
      }
      for(size_t i=0;i<N;++i) if(HOME[i]<limits[i].low || HOME[i]>limits[i].high) {fail("home_outside_limits",static_cast<int>(i),now);return;}
      if(!stationary) return;
      if(gripper_contact_pending){
        startup_pending=false;state=State::Cancelled;reason="gripper_contact_pending";return;
      }
      int enabled=0;for(const auto& sample:frame.samples)if(sample.torque)++enabled;
      if(enabled!=0 && enabled!=static_cast<int>(N)){fail("mixed_torque_start",-1,now);return;}
      if(L0)startup_pair=std::array<int,2>{frame.samples[1].position,frame.samples[2].position};
      startup_pending=false;
      startFactoryHome(now);
    } else if(state==State::Homing && factory_active) monitorFactoryHome(now);
    else if(trajectory.active) monitorTrajectory(now);
    else if(visual.active) monitorVisual(now);
    else if(motion_mask) monitorMotion(now);
    else if(state==State::Stopping) {
      int bad; if(const char* error=health(now,!stopping_disabled_startup,bad)) {latchFault(error,bad,now,false);failStopVerification(error);return;}
      for(size_t i=0;i<N;++i)if((stop_verify_mask&(1<<i)) && frame.samples[i].goal_position!=stop_goal[i]){
        stop_write_ok=false;safe_hold_mask=0;
        latchFault("stop_goal_unverified",static_cast<int>(i),now,false);
        failStopVerification("stop_goal_unverified");return;
      }
      if(stopping_disabled_startup)for(size_t i=0;i<N;++i)if(frame.samples[i].torque){
        latchFault("torque_changed_during_cancel",static_cast<int>(i),now,false);state=State::Fault;lease=false;pending_lease=false;return;
      }
      stop_evidence.mask=stop_verify_mask;stop_evidence.goal=stop_goal;stop_evidence.reference_goal=stop_reference;
      stop_evidence.observed_frame=frame.number;stop_evidence.observed_at=frame.at;
      stop_evidence.observation_available=true;stop_evidence.observation_fresh=fresh(now);stop_evidence.observation_healthy=true;
      for(size_t i=0;i<N;++i){stop_evidence.positions[i]=frame.samples[i].position;stop_evidence.residual_ticks[i]=frame.samples[i].position-stop_reference[i];}
      bool independent_stop_samples=true;
      for(size_t i=0;i<N;++i){const uint32_t dt=elapsed(frame.samples[i].at,stop_last_sample_at[i]);independent_stop_samples=independent_stop_samples && dt>0 && dt<0x80000000u;stop_last_sample_at[i]=frame.samples[i].at;}
      stop_evidence.stable_frames=(last_frame_quiet && independent_stop_samples && stop_write_ok && stopPositionValid())?stop_evidence.stable_frames+1:0;
      if(stationary && stop_write_ok && stop_evidence.stable_frames>=3) {
        for(size_t i=0;i<N;++i)if(stop_verify_mask&(1<<i)){safe_hold_goal[i]=stop_goal[i];safe_hold_reference[i]=stop_reference[i];}
        safe_hold_mask|=stop_verify_mask;
        if(stopped_motion_mask) for(size_t i=0;i<N;++i) {
          if(!(stopped_motion_mask&(1<<i)) && std::abs(frame.samples[i].position-initial[i])>20) {
            latchFault("inactive_axis_drift",static_cast<int>(i),now,true);
            state=State::Fault;lease=false;pending_lease=false;return;
          }
        }
        if(stopping_fault || state==State::Fault) {state=State::Fault;lease=false;}
        else {current_fault=false;lease=pending_lease || stop_keep_lease;last_heartbeat=now;state=stop_cancel?State::Cancelled:(lease?State::Manual:State::Ready);reason=stop_cancel?"cancelled":"";}
        // A brake can replace an unexecuted high/low command. Re-anchor
        // only the opposite direction after verified physical progress.
        // The forward witness still catches repeated short no-response steps.
        if(!current_fault && !stopping_fault){
          for(size_t i=0;i<N;++i)if((pending_response_hold&stop_verify_mask)&(1u<<i)){
            const int travel=frame.samples[i].position-trajectory.initial_targets[i];
            const int drive=stop_goal[i]-trajectory.initial_drive[i];
            const ResponseAnchor hold{stop_goal[i],frame.samples[i].position};
            if(travel>=RESPONSE_PROGRESS && drive>0)response[i].negative=hold;
            if(travel<=-RESPONSE_PROGRESS && drive<0)response[i].positive=hold;
          }
        }
        pending_response_hold=0;
        pending_lease=false;
        stop_evidence.active=false;stop_evidence.verified=true;stop_evidence.verified_at=now;
      }
    } else if(state==State::Fault) {
      // A settled fault still needs observation: a later severe condition must
      // retain its own evidence and cannot inherit an earlier recoverable state.
      // Observation never retries the motion or issues another hold.
      observeFaultHealth(now);
    } else if(lease) {
      int bad; if(const char* error=health(now,true,bad)) fail(error,bad,now);
    } else if(state==State::WaitingPower && cycle==Cycle::Consumed && stationary && !current_fault) {
      int bad; if(health(now,true,bad)==nullptr) {state=State::Ready;reason.clear();}
    }
  }
  Result observeForStop(const Frame& incoming,uint32_t now){
    // The caller dispatches release/end immediately after this observation.
    // Revoke all dynamic updates before accepting even an invalid/repeated frame.
    if(trajectory.active)trajectory.paused_for_stop=true;
    if(terminal_feedback.active)terminal_feedback.outcome="stop_requested";
    terminal_feedback.active=false;terminal_feedback.waiting_acceptance=false;terminal_feedback.quiet_tracking=false;
    if(home_feedback.active)home_feedback.outcome="stop_requested";
    home_feedback.active=false;home_feedback.waiting_acceptance=false;home_feedback.quiet_tracking=false;home_feedback.observation_mask=0;
    stop_evidence.active=false;stop_evidence.verified=false;stop_evidence.verified_at=0;stop_evidence.stable_frames=0;
    stop_evidence.source="pre_stop_observation";stop_evidence.observation_error.clear();
    if(have_previous && incoming.number==previous_frame_number){
      stop_evidence.observation_available=false;stop_evidence.observation_fresh=false;stop_evidence.observation_healthy=false;
      stop_evidence.observation_error="stop_observation_repeated";return {false,"stop_observation_repeated"};
    }
    previous_frame_number=incoming.number;bool quiet=have_previous && incoming.duration<=140;
    for(size_t i=0;i<N;++i){const auto& sample=incoming.samples[i];
      quiet=quiet && sample.valid && elapsed(now,sample.at)<=FRESH_MS && !sample.moving && std::abs(sample.speed)<=3 && std::abs(sample.position-last_positions[i])<=2;
      last_positions[i]=sample.position;stop_evidence.positions[i]=sample.position;
    }
    refreshStopResiduals();
    frame=incoming;have_previous=true;last_frame_quiet=quiet;
    stationary_count=quiet?stationary_count+1:0;stationary=stationary_count>=3;
    // This path deliberately does not execute startup/monitorMotion/monitorVisual/tick.
    probe_quiet_tracking=false;
    stop_evidence.observation_available=true;stop_evidence.observation_fresh=fresh(now);
    stop_evidence.observed_frame=frame.number;stop_evidence.observed_at=frame.at;
    int bad;const char* error=health(now,true,bad);
    stop_evidence.observation_healthy=error==nullptr;
    if(error){stop_evidence.observation_error=error;return {false,error};}
    return {true,nullptr};
  }
  void tick(uint32_t now) {
    expireVisual(now);
    if(!feedbackValid(now)){stationary=false;stationary_count=0;}
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS) {fail("lease_timeout",-1,now);stop(now,false,false,true);}
    if((motion_mask || state==State::Checking) && !fresh(now)) {
      if(awaitingInitialFeedback(now)) {
        int observed_bad;
        if(const char* error=observedStartupFault(now,observed_bad)) fail(error,observed_bad,now);
      } else fail(frame.duration>140?"feedback_incoherent":"feedback_lost",invalidAxis(now),now);
    }
    if(pending_home_acceptance && elapsed(now,motion_since)>FRESH_MS) fail("goal_acceptance_timeout",-1,now);
    if(terminal_feedback.active && terminal_feedback.waiting_acceptance && elapsed(now,terminal_feedback.last_drive_write_ms)>FRESH_MS)
      fail("goal_acceptance_timeout",terminal_feedback.index,now);
    if(home_feedback.active && home_feedback.waiting_acceptance && elapsed(now,home_feedback.last_drive_write_ms)>FRESH_MS)
      fail("goal_acceptance_timeout",-1,now);
    if(state==State::Checking && elapsed(now,startup_since)>STARTUP_CHECK_MS) fail("startup_unverified",-1,now);
    if(state==State::Stopping && elapsed(now,stop_since)>STOP_MS) {stop_evidence.active=false;stop_evidence.verified=false;stop_evidence.observation_error="stop_unverified";latchFault("stop_unverified",-1,now,false);reason="stop_unverified";state=State::Fault;lease=false;pending_lease=false;}
    if(trajectory.active)tickTrajectory(now);
  }
  Result begin(const Confirm& c,uint32_t now) {return takeover(c,now);}
  Result requestedHome(uint32_t now){
    if(!L0)return {false,"unsupported"};
    auto pulse=heartbeat(now);
    if(!pulse.ok)return pulse;
    if(const char* error=experimentBlock(now))return {false,error};
    if(const char* error=homeBlock(now,true))return {false,error};
    for(size_t i=0;i<N;++i)
      if(HOME[i]<limits[i].low || HOME[i]>limits[i].high)return {false,"home_outside_limits"};
    home_feedback={};stop_evidence={};reached=false;
    startFactoryHome(now);
    home_feedback.startup=false;
    return current_fault?Result{false,"home_start_failed"}:Result{true,nullptr};
  }
  Result grip(int tick,uint32_t now){
    if(!L0)return {false,"unsupported"};
    if(const char* error=experimentBlock(now))return {false,error};
    return moveAxis(4,tick,40,2,now);
  }
  void hostBacklog(uint32_t now){
    // A saturated transport cannot guarantee service of a pending stop.
    if(trajectory.active)fail("serial_backlog",-1,now);
  }
  Result recover(const Confirm& c,uint32_t now) {
    if(state!=State::Fault)return {false,"no_active_fault"};
    return takeover(c,now);
  }
  Result heartbeat(uint32_t now) {
    if(trajectory.active && !trajectoryHealthy(now))return {false,"trajectory_unhealthy"};
    // Dispatch can cross the lease deadline after the last tick.
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    last_heartbeat=now;return {true,nullptr};
  }
  Result trajectoryBegin(uint32_t id,const std::array<int,N>& start,int speed,int acceleration,
                         uint32_t delay,uint32_t duration,uint32_t now){
    if(!id || id<=trajectory.id)return {false,"trajectory_id_replayed"};
    if(speed<1 || speed>200 || acceleration<1 || acceleration>20 || delay<300 || delay>2000 || !duration || duration>120000)
      return {false,"invalid_trajectory"};
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(trajectory.active || visual.active || motion_mask || state!=State::Manual)return {false,"busy"};
    if(current_fault)return {false,"fault_requires_inspection"};
    int bad;if(const char* error=health(now,true,bad))return {false,error};
    if(!L0 && !experimentStart(now))return {false,"start_outside_window"};
    if(!stationary)return {false,"stationary_unverified"};
    for(size_t i=0;i<N;++i)if(start[i]<0 || start[i]>4095 || std::abs(start[i]-frame.samples[i].position)>2)
      return {false,"trajectory_start_mismatch"};
    if(const char* error=timedEntry())return {false,error};
    trajectory={};trajectory.id=id;trajectory.active=true;trajectory.state="buffering";trajectory.outcome="tracking";
    trajectory.started_ms=now+delay;trajectory.duration_ms=duration;trajectory.last_tick_ms=now;
    trajectory.speed=speed;trajectory.acceleration=acceleration;
    for(size_t i=0;i<N;++i)trajectory.initial_targets[i]=frame.samples[i].position;
    trajectory.anchor.targets=trajectory.initial_targets;trajectory.tail=trajectory.anchor;
    initial=target=trajectory.initial_targets;
    // L0 takeover writes a measured teaching hold before granting the lease.
    // Use that accepted hold as the trajectory drive anchor. Reading the old
    // HOME goal from the first post-takeover feedback frame would manufacture
    // a trajectory_hold_changed fault.
    for(size_t i=0;i<N;++i)
      trajectory.initial_drive[i]=safe_hold_goal[i];
    command_target=trajectory.initial_drive;
    terminal_feedback={};home_feedback={};stop_evidence={};board_compensation={};compensation_ticks=0;
    board_compensation.source_mode="trajectory_hold";
    motion_kind="timed_trajectory";motion_mask=0x1f;full_pose_motion=true;last_requested_mask=0x3f;
    completed_motion_mask=0;motion_speed=speed;motion_acceleration=acceleration;motion_frame_number=frame.number;
    reached=false;reached_count=0;stop_hold_latched=false;reason.clear();
    return {true,nullptr};
  }
  Result jog(const std::array<int,4>& velocity,uint32_t now){
    if(!L0)return {false,"unsupported"};
    bool moving=false;
    for(int v:velocity){
      if(v < -40 || v > 40)return {false,"jog_speed"};
      moving|=v!=0;
    }
    if(!moving)return {false,"use_stop"};
    if(!trajectory.active){
      std::array<int,N> start{};
      for(size_t i=0;i<N;++i)start[i]=frame.samples[i].position;
      auto result=trajectoryBegin(trajectory.id+1,start,40,2,300,120000,now);
      if(!result.ok)return result;
      trajectory.jog=true;trajectory.started_ms=trajectory.jog_update_ms=now;
    }else if(!trajectory.jog)return {false,"busy"};
    else if(!trajectoryHealthy(now))return {false,"trajectory_unhealthy"};
    if(trajectory.wait.active && velocity!=trajectory.velocity)
      return {false,"jog_changed_during_wait"};
    for(size_t i=0;i<4;++i){
      if(velocity[i]*trajectory.velocity[i]<=0)trajectory.fraction[i]=0;
    }
    trajectory.velocity=velocity;
    trajectory.jog_received=last_heartbeat=now;
    return {true,nullptr};
  }
  Result trajectoryAppend(uint32_t id,const TrajectoryPoint* points,size_t count,bool final,uint32_t now){
    if(trajectory.jog)return {false,"jog_mode"};
    if(!trajectory.active || id!=trajectory.id)return {false,"trajectory_not_active"};
    if(trajectory.final_received)return {false,"trajectory_sealed"};
    if(count>TRAJECTORY_BATCH || (!count && (!final || !trajectory.last_point_seq)))return {false,"invalid_trajectory_points"};
    if(count>TRAJECTORY_CAPACITY-trajectory.count)return {false,"trajectory_buffer_full"};
    auto previous=trajectory.tail;
    for(size_t p=0;p<count;++p){
      const auto& point=points[p];
      if(!point.point_seq || point.point_seq!=previous.point_seq+1)return {false,"trajectory_point_sequence"};
      if(point.t_ms<=previous.t_ms || point.t_ms>trajectory.duration_ms)return {false,"trajectory_point_time"};
      for(size_t i=0;i<N;++i){
        const int margin=i==5?0:POSITION_TOLERANCE+(trajectory.speed*TRAJECTORY_GAP_MS+999)/1000;
        const int low=limits[i].low+margin,high=limits[i].high-margin;
        if(point.targets[i]<low || point.targets[i]>high)return {false,"trajectory_target_limit"};
        const int drive=trajectory.initial_drive[i]+point.targets[i]-trajectory.initial_targets[i];
        if(drive<low || drive>high)return {false,"trajectory_drive_limit"};
        const uint64_t distance=static_cast<uint64_t>(std::abs(point.targets[i]-previous.targets[i]));
        if(distance*1000>uint64_t(trajectory.speed)*(point.t_ms-previous.t_ms))return {false,"trajectory_rate_limit"};
      }
      const int pair=point.targets[1]+point.targets[2];
      const int origin_pair=trajectory.initial_targets[1]+trajectory.initial_targets[2];
      const int drive_pair=trajectory.initial_drive[1]+trajectory.initial_drive[2]+pair-origin_pair;
      const int pair_reference=L0 ? trajectory.initial_drive[1]+trajectory.initial_drive[2] : 4096;
      if(std::abs(drive_pair-pair_reference)>POSITION_TOLERANCE)return {false,"trajectory_drive_pair"};
      if((pair!=origin_pair && (L0 || pair!=4096)) ||
         (previous.point_seq && pair!=previous.targets[1]+previous.targets[2]))
        return {false,"trajectory_shoulder_pair"};
      if(point.targets[5]!=trajectory.initial_targets[5])return {false,"trajectory_gripper_fixed"};
      previous=point;
    }
    if(!trajectoryHealthy(now))return {false,"trajectory_unhealthy"};
    if(trajectory.started(now) && previous.t_ms<=trajectory.time(now))return {false,"trajectory_point_late"};
    for(size_t p=0;p<count;++p)trajectory.push(points[p]);
    trajectory.final_received=final;
    return {true,nullptr};
  }
  Result press(int axis,int sign,int speed,int acceleration,uint32_t now) {
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(visual.active || motion_mask || state==State::Stopping)return {false,"busy"};
    if(axis<0 || axis>4 || (sign!=-1 && sign!=1) || speed<1 || speed>200 || acceleration<1 || acceleration>20)return {false,"invalid_motion"};
    int bad; if(const char* error=health(now,true,bad))return {false,error};
    if(!stationary)return {false,"stationary_unverified"};
    if(axis==4 && sign>0 && gripper_contact_pending)return {false,"gripper_contact_pending"};
    std::array<int,N> goal{};for(size_t i=0;i<N;++i)goal[i]=frame.samples[i].position;
    int index=axis==0?0:(axis==1?1:axis+1); uint8_t mask=1<<index;
    goal[index]=sign>0?limits[index].high:limits[index].low;
    if(axis==1) {goal[1]=sign>0?shoulder_goal.high:shoulder_goal.low;goal[2]=4096-goal[1];mask|=1<<2;}
    last_heartbeat=now;
    return startMotion(goal,mask,speed,acceleration,now,false,false,std::nullopt,"press_exempt")?Result{true,nullptr}:Result{false,motion_start_error};
  }
  Result movePose(const std::array<int,N>& goal,int speed,int acceleration,uint32_t now) {
    // A delayed dispatch must not extend an expired grant before tick() runs.
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(visual.active || motion_mask || state==State::Stopping || state==State::Checking)return {false,"busy"};
    if(current_fault || state!=State::Manual)return {false,"busy_or_fault"};
    if(speed<1 || speed>200 || acceleration<1 || acceleration>20)return {false,"invalid_motion"};
    int bad;if(const char* error=health(now,true,bad))return {false,error};
    if(!stationary)return {false,"stationary_unverified"};
    for(size_t i=0;i<N;++i)if(goal[i]<limits[i].low || goal[i]>limits[i].high)return {false,"pose_outside_limits"};
    if(!L0 && goal[2]!=4096-goal[1])return {false,"invalid_shoulder_pair"};
    if(gripper_contact_pending && goal[5]>frame.samples[5].position)return {false,"gripper_contact_pending"};
    uint8_t mask=0;
    for(size_t i=0;i<N;++i)if(std::abs(goal[i]-frame.samples[i].position)>POSITION_TOLERANCE)mask|=static_cast<uint8_t>(1<<i);
    if(mask&0x06)mask|=0x06;
    // Even a short/no-op command needs distinct stable feedback; acceptance
    // of the six registers alone must never produce an immediate completion.
    if(!mask)mask=0x3f;
    last_heartbeat=now;
    return startMotion(goal,mask,speed,acceleration,now,false,true)?Result{true,nullptr}:Result{false,motion_start_error};
  }
  Result moveAxis(int axis,int endpoint,int speed,int acceleration,uint32_t now,std::optional<int> offset=std::nullopt) {
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(axis<0 || axis>4 || speed<1 || speed>200 || acceleration<1 || acceleration>20)return {false,"invalid_motion"};
    if(offset && (*offset < -32 || *offset > 32))return {false,"invalid_compensation"};
    if(visual.active || motion_mask || current_fault || state!=State::Manual)return {false,"busy_or_fault"};
    int bad;if(const char* error=health(now,true,bad))return {false,error};
    if(!stationary)return {false,"stationary_unverified"};
    std::array<int,N> goal{};for(size_t i=0;i<N;++i)goal[i]=frame.samples[i].position;
    const int index=axis<2?axis:axis+1;uint8_t mask=static_cast<uint8_t>(1<<index);
    if(endpoint<limits[index].low || endpoint>limits[index].high)return {false,"target_outside_limits"};
    goal[index]=endpoint;
    if(index==5 && endpoint>frame.samples[5].position && gripper_contact_pending)
      return {false,"gripper_contact_pending"};
    if(axis==1){
      if(endpoint<shoulder_goal.low || endpoint>shoulder_goal.high)return {false,"target_outside_limits"};
      const int pair_reference=L0 ? safe_hold_goal[1]+safe_hold_goal[2] : 4096; goal[2]=pair_reference-endpoint;mask|=0x04;
    }
    // A single absolute servo target owns endpoint accuracy. Host telemetry is
    // for observation, never the trigger that replaces this target with a stop.
    last_heartbeat=now;
    if(!startMotion(goal,mask,speed,acceleration,now,false,false,offset,
                    L0 && axis==4?"l0_gripper":nullptr))return {false,motion_start_error};
    motion_kind="position";return {true,nullptr};
  }
  Result moveAxisFeedback(int axis,int endpoint,int speed,int acceleration,uint32_t now,bool allow_empty_gripper_closing=false) {
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(axis<0 || axis>4)return {false,"invalid_motion"};
    if(speed!=40 || acceleration!=2)return {false,"terminal_profile_requires_40_2"};
    if(visual.active || motion_mask || current_fault || state!=State::Manual)return {false,"busy_or_fault"};
    int bad;if(const char* error=health(now,true,bad))return {false,error};
    if(!stationary)return {false,"stationary_unverified"};
    const int index=axis<2?axis:axis+1;uint8_t mask=static_cast<uint8_t>(1<<index);
    std::array<int,N> goal{};for(size_t i=0;i<N;++i)goal[i]=frame.samples[i].position;
    if(endpoint<limits[index].low || endpoint>limits[index].high)return {false,"target_outside_limits"};
    if(index==5 && endpoint>frame.samples[5].position && gripper_contact_pending)return {false,"gripper_contact_pending"};
    goal[index]=endpoint;
    if(axis==1){if(endpoint<shoulder_goal.low || endpoint>shoulder_goal.high)return {false,"target_outside_limits"};const int pair_reference=L0 ? safe_hold_goal[1]+safe_hold_goal[2] : 4096; goal[2]=pair_reference-endpoint;mask|=0x04;}
    const bool closing=index==5 && endpoint>frame.samples[5].position;
    const bool trim_enabled=!closing || allow_empty_gripper_closing;
    if(trim_enabled && !terminalParameters(mask))return {false,"terminal_parameters_unverified"};
    last_heartbeat=now;
    if(!startMotion(goal,mask,speed,acceleration,now,false,false,std::nullopt,"terminal_feedback"))return {false,motion_start_error};
    terminal_feedback.active=true;terminal_feedback.trim_enabled=trim_enabled;
    terminal_feedback.empty_gripper_closing=closing && allow_empty_gripper_closing;
    terminal_feedback.axis=axis;terminal_feedback.index=index;terminal_feedback.sign=direction[index];
    terminal_feedback.original_motion_since=motion_since;terminal_feedback.original_deadline_ms=deadline_ms;
    terminal_feedback.last_drive_write_ms=now;terminal_feedback.last_drive_frame=frame.number;terminal_feedback.outcome="tracking";
    motion_kind="position";return {true,nullptr};
  }
  Result probeAxis(int axis,int endpoint,int speed,int acceleration,bool confirmed,uint32_t now) {
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(!confirmed)return {false,"probe_confirmation_required"};
    if(axis<0 || axis>3 || speed<1 || speed>10 || acceleration!=1)return {false,"invalid_probe"};
    if(visual.active || motion_mask || current_fault || state!=State::Manual)return {false,"busy_or_fault"};
    int bad;if(const char* error=health(now,true,bad))return {false,error};
    if(!stationary)return {false,"stationary_unverified"};
    if(!probe_quiet_tracking || elapsed(now,probe_last_frame)>FRESH_MS ||
       elapsed(now,probe_quiet_since)<PROBE_SETTLE_MS ||
       (probe_completed && elapsed(now,probe_completed_at)<PROBE_SETTLE_MS))return {false,"probe_settling_required"};
    std::array<int,N> goal{};for(size_t i=0;i<N;++i)goal[i]=frame.samples[i].position;
    const int index=axis<2?axis:axis+1;uint8_t mask=1<<index;
    if(endpoint<limits[index].low || endpoint>limits[index].high)return {false,"probe_outside_limits"};
    goal[index]=endpoint;
    if(axis==1){
      if(endpoint<shoulder_goal.low || endpoint>shoulder_goal.high)return {false,"probe_outside_limits"};
      const int pair_reference=L0 ? safe_hold_goal[1]+safe_hold_goal[2] : 4096; goal[2]=pair_reference-endpoint;mask|=1<<2;
    }
    for(size_t i=0;i<N;++i)if((mask&(1<<i)) && std::abs(goal[i]-frame.samples[i].position)>64)
      return {false,"probe_outside_local_range"};
    last_heartbeat=now;
    if(!startMotion(goal,mask,speed,acceleration,now,false,false,std::nullopt,"probe_exempt"))return {false,motion_start_error};
    // Only the tested axis is written and acknowledged. Other goal registers
    // remain untouched, including their existing holding residuals.
    acceptance_mask=mask;pending_home_acceptance=true;probe_motion=true;motion_kind="probe";
    return {true,nullptr};
  }
  Result visualBegin(bool confirmed,const std::array<Limit,N>& bounds,int speed,int acceleration,uint32_t now){
    if(!confirmed)return {false,"visual_confirmation_required"};
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!lease)return {false,"no_lease"};
    if(visual.active || motion_mask || current_fault || state!=State::Manual)return {false,"busy_or_fault"};
    int bad;if(const char* error=health(now,true,bad))return {false,error};
    if(!stationary)return {false,"stationary_unverified"};
    if(!encoderSettled(now))return {false,"visual_settling_required"};
    if(const char* error=shoulderEntry())return {false,error};
    if(speed<1 || speed>10 || acceleration!=1)return {false,"invalid_visual_motion"};
    for(size_t i=0;i<N;++i){
      const auto b=bounds[i];const int p=frame.samples[i].position;
      if(b.low>p || b.high<p || b.low<limits[i].low || b.high>limits[i].high || b.high-b.low>256)return {false,"invalid_visual_window"};
    }
    // The jaw goal remains fixed. Feedback can vary by existing tolerance;
    // bounds represent permitted feedback, not permission to squeeze an object.
    if(bounds[5].low<frame.samples[5].position-POSITION_TOLERANCE || bounds[5].high>frame.samples[5].position+POSITION_TOLERANCE)return {false,"invalid_visual_gripper_window"};
    visual=VisualWindow{};visual.active=true;visual.bounds=bounds;visual.started=visual.updated=visual.last_feedback=now;
    visual.speed=speed;visual.acceleration=acceleration;
    compensation_ticks=0;board_compensation={};board_compensation.source_mode="visual_exempt";
    for(size_t i=0;i<N;++i)initial[i]=target[i]=command_target[i]=visual.best_positions[i]=frame.samples[i].position;
    completed_motion_mask=0;reached=false;reached_count=0;motion_kind="visual";last_heartbeat=now;
    return {true,nullptr};
  }
  Result visualUpdate(const std::array<int,N>& goal,uint32_t camera_frame,uint32_t observed_after,uint32_t now){
    expireVisual(now);
    if(lease && elapsed(now,last_heartbeat)>LEASE_MS)fail("lease_timeout",-1,now);
    if(!visual.active || !lease || current_fault)return {false,"visual_not_active"};
    if(!camera_frame || camera_frame<=visual.frame_seq)return {false,"visual_frame_replayed"};
    if(elapsed(now,observed_after)>700)return {false,"visual_observation_expired"};
    if(visual.frame_seq && static_cast<int32_t>(observed_after-visual.observed_after)<0)return {false,"visual_observation_reordered"};
    if(visual.goal_pending)return {false,"visual_goal_unverified"};
    int bad;if(const char* error=health(now,true,bad)){fail(error,bad,now);return {false,error};}
    if(!L0 && goal[2]!=4096-goal[1])return {false,"invalid_shoulder_pair"};
    if(!visual.has_goal)if(const char* error=shoulderEntry())return {false,error};
    auto signs=visual.signs;auto reversals=visual.reversals;auto best=visual.best_positions;
    for(size_t i=0;i<N;++i){
      if(goal[i]<visual.bounds[i].low || goal[i]>visual.bounds[i].high || goal[i]<limits[i].low || goal[i]>limits[i].high || (i==5 && goal[i]!=initial[i]))return {false,"visual_target_outside_window"};
      const int p=frame.samples[i].position;
      int sign=std::abs(goal[i]-p)>POSITION_TOLERANCE?(goal[i]>p?1:-1):0;
      if(sign && sign!=signs[i]){
        if(signs[i]){
          if(!stationary)return {false,"visual_reversal_requires_stationary"};
          if(!encoderSettled(now))return {false,"visual_settling_required"};
          if(++reversals[i]>2)return {false,"visual_reversal_budget"};
        }
        signs[i]=sign;best[i]=p;
      }
    }
    const bool changed=!visual.has_goal || target!=goal;
    if(changed && visual.has_goal && elapsed(now,visual.written)<100)return {false,"visual_update_too_fast"};
    visual.signs=signs;visual.reversals=reversals;visual.best_positions=best;
    visual.frame_seq=camera_frame;visual.observed_after=observed_after;visual.updated=now;
    if(changed){
      target=command_target=goal;compensation_ticks=0;board_compensation={};board_compensation.source_mode="visual_exempt";visual.has_goal=true;visual.goal_pending=true;visual.written=now;
      last_requested_mask=0x3f;
      // A new target invalidates all quiet feedback collected before acceptance.
      // The next independent feedback starts the continuous settling interval.
      probe_quiet_tracking=false;
      motion_mask=0x3f;full_pose_motion=true;pending_home_acceptance=false;
      safe_hold_mask=0;
      motion_frame_number=frame.number;stop_hold_latched=false;reached=false;reached_count=0;
      motion_speed=visual.speed;motion_acceleration=visual.acceleration;
      ++target_writes;if(!hw.targets(goal,0x3f,visual.speed,visual.acceleration)){fail("target_write_failed",-1,now);return {false,"target_write_failed"};}
    }
    return {true,nullptr};
  }
  Result visualFinish(uint32_t now){
    expireVisual(now);
    if(!visual.active || !lease)return {false,"visual_not_active"};
    int bad;if(const char* error=health(now,true,bad)){fail(error,bad,now);return {false,error};}
    if(!visual.has_goal || visual.goal_pending || !stationary || !reached)return {false,"visual_target_not_settled"};
    if(!encoderSettled(now))return {false,"visual_settling_required"};
    visual.active=false;motion_mask=0;completed_motion_mask=0x3f;
    safe_hold_goal=target;safe_hold_reference=target;safe_hold_mask=0x3f;
    lease=false;state=State::Ready;reason.clear();
    return {true,nullptr};
  }
  Result release(uint32_t now) {stop(now,true,false,fault.present && state==State::Fault);return {true,nullptr};}
  Result end(uint32_t now,bool cancel=false) {
    pending_lease=false;stop(now,false,cancel,state==State::Fault);lease=false;return {true,nullptr};
  }
};
}
