#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>

namespace arm {
constexpr int TERMINAL_OFFSET_LIMIT=32,TERMINAL_INCREMENT_LIMIT=16,TERMINAL_TRIM_LIMIT=2;
constexpr uint32_t TERMINAL_QUIET_MS=350;
struct TerminalFeedback {
  bool active=false,trim_enabled=false,waiting_acceptance=false,quiet_tracking=false;
  bool empty_gripper_closing=false;
  int axis=-1,index=-1,sign=0,trim_count=0,offset_ticks=0,quiet_frames=0;
  uint32_t quiet_since=0,last_observed_frame=0,last_drive_write_ms=0,last_drive_frame=0;
  uint32_t original_motion_since=0,original_deadline_ms=0;
  std::array<int,6> quiet_low{},quiet_high{};
  const char* outcome="none";
};
struct TerminalProposal {
  bool ok=false;
  const char* reason="terminal_not_needed";
  int increment_ticks=0,offset_ticks=0;
  std::array<int,6> drive{};
};
// Pure bounded proposal. The controller separately owns health, fresh frames,
// quiet timing, parameter evidence, lease, target acceptance and write budget.
inline TerminalProposal terminalProposal(const std::array<int,6>& goal,
    const std::array<int,6>& positions,const std::array<int,6>& original_direction,
    const std::array<std::array<int,2>,6>& limits,uint8_t mask,int index,int sign,
    int offset_ticks,int trim_count){
  TerminalProposal result;result.drive=goal;result.offset_ticks=offset_ticks;
  if(index<0 || index>=6 || index==2 || (sign!=1 && sign!=-1) || !(mask&(1<<index))){result.reason="terminal_direction_mismatch";return result;}
  if(std::abs(offset_ticks)>TERMINAL_OFFSET_LIMIT || (offset_ticks && ((offset_ticks>0)?1:-1)!=sign)){
    result.reason="terminal_invalid_budget";return result;
  }
  if(trim_count>=TERMINAL_TRIM_LIMIT){result.reason="terminal_budget_exhausted";return result;}
  int lower=1,upper=4096,remaining=TERMINAL_OFFSET_LIMIT-std::abs(offset_ticks);
  int minimum_residual=4096,maximum_residual=-4096;
  bool pending=false;
  for(size_t i=0;i<6;++i)if(mask&(1<<i)){
    const int s=index==1 && i==2?-sign:sign;
    if(original_direction[i]!=s){result.reason="terminal_direction_mismatch";return result;}
    if(goal[i]<limits[i][0] || goal[i]>limits[i][1]){result.reason="terminal_original_limit";return result;}
    const int residual=s*(goal[i]-positions[i]);
    pending=pending || residual>8;
    if(residual < -8){result.reason="terminal_direction_mismatch";return result;}
    lower=std::max(lower,residual-8);upper=std::min(upper,residual+8);
    minimum_residual=std::min(minimum_residual,residual);maximum_residual=std::max(maximum_residual,residual);
    const int current_drive=goal[i]+s*std::abs(offset_ticks);
    if(current_drive<limits[i][0] || current_drive>limits[i][1]){result.reason="terminal_drive_limit";return result;}
    const int headroom=s>0?limits[i][1]-current_drive:current_drive-limits[i][0];
    remaining=std::min(remaining,headroom);
  }
  if(!pending)return result;
  if(lower>upper){result.reason="terminal_joint_interval_empty";return result;}
  if(remaining<lower){result.reason=TERMINAL_OFFSET_LIMIT-std::abs(offset_ticks)<lower?"terminal_budget_exhausted":"terminal_drive_limit";return result;}
  upper=std::min(upper,remaining);
  const int desired=std::max(lower,std::min(upper,(minimum_residual+maximum_residual)/2));
  result.increment_ticks=std::min(TERMINAL_INCREMENT_LIMIT,desired);
  const int magnitude=std::abs(offset_ticks)+result.increment_ticks;
  result.offset_ticks=sign*magnitude;
  for(size_t i=0;i<6;++i)if(mask&(1<<i)){
    const int s=index==1 && i==2?-sign:sign;
    result.drive[i]=goal[i]+s*magnitude;
    if(result.drive[i]<limits[i][0] || result.drive[i]>limits[i][1]){result.reason="terminal_drive_limit";return result;}
  }
  if(index==1 && result.drive[1]+result.drive[2]!=4096){result.reason="terminal_joint_interval_empty";return result;}
  result.ok=true;result.reason="terminal_trim_ready";return result;
}
}
