#pragma once
#include <array>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <string>

namespace arm {
constexpr uint32_t HOME_TRIM_OBSERVATION_MS=1000;
struct HomeFeedback {
  bool active=false,waiting_acceptance=false,quiet_tracking=false;
  bool allow_empty_gripper_free_motion=false,startup=false;
  int trim_count=0,quiet_frames=0;
  uint8_t eligible_mask=0,last_trim_mask=0,observation_mask=0;
  uint32_t original_motion_since=0,original_deadline_ms=0;
  uint32_t last_drive_write_ms=0,last_drive_frame=0,last_observed_frame=0,quiet_since=0;
  uint32_t trim_accepted_ms=0;
  std::array<int,6> offsets_ticks{},directions{},quiet_low{},quiet_high{},trim_best_residual{};
  const char* outcome="none";
};
struct StopEvidence {
  bool active=false,verified=false;
  bool observation_available=false,observation_fresh=false,observation_healthy=false;
  uint8_t mask=0;
  uint32_t requested_at=0,observed_frame=0,observed_at=0,verified_at=0;
  int stable_frames=0;
  std::array<int,6> goal{},reference_goal{},positions{},residual_ticks{};
  const char* source="none";
  std::string observation_error;
};
struct HomeFeedbackProposal {
  bool ok=false,needed=false;
  uint8_t mask=0;
  std::array<int,6> drive{},offsets_ticks{};
  const char* reason="home_feedback_not_needed";
};
inline HomeFeedbackProposal homeFeedbackProposal(const std::array<int,6>& goal,
    const std::array<int,6>& positions,const std::array<int,6>& directions,
    const std::array<std::array<int,2>,6>& limits,const HomeFeedback& state,int pair_tolerance){
  HomeFeedbackProposal result;result.offsets_ticks=state.offsets_ticks;
  std::array<int,6> low{},high{},step{},residual{};
  for(size_t i=0;i<6;++i){
    const int direction=directions[i],offset=state.offsets_ticks[i];
    result.drive[i]=goal[i]+offset;
    if(goal[i]<limits[i][0] || goal[i]>limits[i][1]){result.reason="home_feedback_original_limit";return result;}
    if(std::abs(offset)>32 || (offset && (direction==0 || ((offset>0)?1:-1)!=direction))){result.reason="home_feedback_invalid_budget";return result;}
    if(result.drive[i]<limits[i][0] || result.drive[i]>limits[i][1]){result.reason="home_feedback_drive_limit";return result;}
    const int error=goal[i]-positions[i];
    residual[i]=direction?direction*error:std::abs(error);
    if(std::abs(error)<=8)continue;  // Never add drive to an already-arrived axis.
    if(!direction){result.needed=true;result.reason="home_feedback_zero_direction";return result;}
    if(residual[i]<-8){result.needed=true;result.reason="home_feedback_overshoot";return result;}
    if(!(state.eligible_mask&(1<<i)))continue;
    result.needed=true;
    if(state.trim_count>=2){result.reason="home_feedback_budget_exhausted";return result;}
    const int remaining=32-std::abs(offset);
    const int headroom=direction>0?limits[i][1]-result.drive[i]:result.drive[i]-limits[i][0];
    if(remaining<residual[i]-8){result.reason="home_feedback_budget_exhausted";return result;}
    if(headroom<residual[i]-8){result.reason="home_feedback_drive_limit";return result;}
    low[i]=std::min(16,std::max(1,residual[i]-8));
    high[i]=std::min({16,residual[i],remaining,headroom});
    if(low[i]>high[i]){result.reason="home_feedback_drive_limit";return result;}
    step[i]=high[i];
  }
  if(!result.needed)return result;
  // Saved HOME shoulders are independent (4089 here), not a 4096 mapping.
  // Choose the least worst residual among legal independent step pairs.
  bool pair_found=false;int best_worst=4096,best_sum=8192,best_step=33;
  for(int a=low[1];a<=high[1];++a)for(int b=low[2];b<=high[2];++b){
    const int drive1=result.drive[1]+directions[1]*a,drive2=result.drive[2]+directions[2]*b;
    if(std::abs(drive1+drive2-4096)>pair_tolerance)continue;
    const int r1=std::abs(residual[1]-a),r2=std::abs(residual[2]-b);
    const int worst=std::max(r1,r2),sum=r1+r2,total_step=a+b;
    if(!pair_found || worst<best_worst || (worst==best_worst && (sum<best_sum || (sum==best_sum && total_step<best_step)))){
      pair_found=true;best_worst=worst;best_sum=sum;best_step=total_step;step[1]=a;step[2]=b;
    }
  }
  if(!pair_found){result.reason="home_feedback_shoulder_pair";return result;}
  for(size_t i=0;i<6;++i)if(step[i]){
    result.mask|=static_cast<uint8_t>(1<<i);result.offsets_ticks[i]+=directions[i]*step[i];
    result.drive[i]=goal[i]+result.offsets_ticks[i];
    if(result.drive[i]<limits[i][0] || result.drive[i]>limits[i][1]){result.reason="home_feedback_drive_limit";return result;}
  }
  if(!result.mask){result.needed=false;return result;}
  result.ok=true;result.reason="home_feedback_trim_ready";return result;
}
}
