#pragma once
#include <array>
#include <cstdint>
#include <cstddef>

namespace arm {
constexpr size_t TRAJECTORY_CAPACITY=32, TRAJECTORY_BATCH=8;
constexpr uint32_t TRAJECTORY_UPDATE_MS=20, TRAJECTORY_GAP_MS=200;
constexpr uint32_t TRAJECTORY_SETTLE_MS=2500;
struct TrajectoryPoint {
  uint32_t point_seq=0,t_ms=0;
  std::array<int,6> targets{};
};
struct ResponseWait {
  static constexpr uint32_t limit_ms=300;
  bool active=false;
  uint32_t since=0,total_ms=0,last_ms=0,count=0;
  uint8_t mask=0,valid_bins=0;
  int axis=-1,blocked_axis=-1,initial=0,latest=0;
  std::array<int,6> curve{};
  uint32_t age(uint32_t now) const {return active?now-since:0;}
  void finish(uint32_t now){
    if(!active)return;
    last_ms=age(now);total_ms+=last_ms;active=false;
  }
};
struct TimedTrajectory {
  bool jog=false;
  uint32_t jog_received=0,jog_update_ms=0;
  std::array<int,4> velocity{},running_velocity{},fraction{};
  std::array<int,6> pending_jog{};
  ResponseWait wait{};
  bool active=false,final_received=false,written=false,paused_for_stop=false;
  uint32_t id=0,started_ms=0,duration_ms=0,last_point_seq=0;
  uint32_t last_tick_ms=0,last_write_ms=0,endpoint_written_ms=0;
  std::array<uint32_t,6> last_sample_at{};
  int speed=0,acceleration=0,settled_frames=0;
  const char* state="idle";
  const char* outcome="none";
  std::array<int,6> initial_targets{};
  std::array<int,6> initial_drive{};
  uint8_t moved_mask=0;
  std::array<TrajectoryPoint,TRAJECTORY_CAPACITY> queue{};
  TrajectoryPoint anchor{},tail{};
  size_t head=0,count=0;
  bool started(uint32_t now) const {return static_cast<int32_t>(now-started_ms)>=0;}
  uint32_t time(uint32_t now) const {return started(now)?now-started_ms-wait.total_ms-wait.age(now):0;}
  uint32_t remaining(uint32_t now) const {
    if(!active || !last_point_seq)return 0;
    return started(now)?(tail.t_ms>time(now)?tail.t_ms-time(now):0):started_ms-now+tail.t_ms;
  }
  bool jogUpdateDue(uint32_t now) const {
    const uint32_t dt=now-jog_update_ms;
    if(dt>=TRAJECTORY_UPDATE_MS)return true;
    // Only a steady single axis can cross a tick between 20 ms updates.
    // Do not shorten a ramp step, split a coordinated move, or issue a
    // second hardware write within one normal update interval.
    if(!dt || now-last_write_ms<TRAJECTORY_UPDATE_MS || velocity!=running_velocity)return false;
    bool due=false;
    for(size_t i=0;i<velocity.size();++i)if(velocity[i]){
      if(due)return false;
      const int phase=fraction[i]+velocity[i]*int(dt);
      if(phase>-1000 && phase<1000)return false;
      due=true;
    }
    return due;
  }
  const TrajectoryPoint& front() const {return queue[head];}
  void push(const TrajectoryPoint& point){queue[(head+count)%TRAJECTORY_CAPACITY]=point;++count;tail=point;last_point_seq=point.point_seq;}
  void pop(){anchor=front();head=(head+1)%TRAJECTORY_CAPACITY;--count;}
  void stop(bool fault,bool cancelled){
    if(!active)return;
    active=false;paused_for_stop=false;count=0;
    state=fault?"fault":"stopped";outcome=fault?"fault":(cancelled?"cancelled":"stopped");
  }
  std::array<int,6> interpolate(uint32_t t) const {
    if(!count)return anchor.targets;
    const auto& next=front();std::array<int,6> goals{};
    const uint32_t dt=next.t_ms-anchor.t_ms;
    for(size_t i=0;i<goals.size();++i){
      const int64_t numerator=int64_t(next.targets[i]-anchor.targets[i])*(t-anchor.t_ms);
      // Symmetric rounding makes exactly complementary endpoints stay paired.
      const int64_t rounded=numerator>=0?(numerator+dt/2)/dt:-((-numerator+dt/2)/dt);
      goals[i]=anchor.targets[i]+static_cast<int>(rounded);
    }
    return goals;
  }
};
}
