#pragma once
#include "board_compensation.hpp"
namespace arm {
struct HomeCompensationRule {
  const char* id;
  const char* source_id;
  std::array<CompensationBounds,6> start_bounds;
  std::array<int,6> directions,offsets;
};
}
#ifndef ARM_HOME_COMPENSATION_TABLE_HEADER
#define ARM_HOME_COMPENSATION_TABLE_HEADER "home_compensation_table.hpp"
#endif
#include ARM_HOME_COMPENSATION_TABLE_HEADER
namespace arm {
// Zero means a measured near-HOME approach (within the original tolerance),
// never a wildcard accepting arbitrary directions or distances.
inline int homeApproachDirection(int displacement){return displacement>8?1:(displacement < -8?-1:0);}
inline const char* selectHomeCompensation(const std::array<int,6>& start,
    const std::array<int,6>& goal,int speed,int acceleration,CompensationSelection& selected){
  selected={};selected.source_mode="home_unmatched";
  if(goal!=HOME_COMPENSATION_SAVED_TARGET || speed!=40 || acceleration!=2)return nullptr;
  bool found=false;
  for(const auto& rule:HOME_COMPENSATION_RULES){
    bool matches=true;
    for(size_t i=0;i<6;++i){
      if(start[i]<rule.start_bounds[i].low || start[i]>rule.start_bounds[i].high ||
         homeApproachDirection(goal[i]-start[i])!=rule.directions[i])matches=false;
    }
    if(!matches)continue;
    if(found)return "home_compensation_rule_ambiguous";
    for(size_t i=0;i<6;++i){
      if(rule.directions[i] < -1 || rule.directions[i] > 1 || rule.offsets[i] < -32 || rule.offsets[i] > 32)
        return "invalid_home_compensation_rule";
      selected.offsets[i]=rule.offsets[i];selected.rule_ids[i]=rule.id;
    }
    found=true;selected.source_mode="home_auto";
  }
  return nullptr;
}
}
