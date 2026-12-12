#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
namespace arm {
struct CompensationBounds {int low,high;};
struct CompensationRule {
  const char* id;
  const char* source_id;
  uint8_t axis;
  int target,direction,offset;
  std::array<CompensationBounds,6> start_bounds;
};
struct CompensationSelection {
  std::array<int,6> offsets{};
  std::array<const char*,6> rule_ids{{"","","","","",""}};
  const char* source_mode="none";
  bool applied() const {for(int value:offsets)if(value)return true;return false;}
};
}
#ifndef ARM_COMPENSATION_TABLE_HEADER
#define ARM_COMPENSATION_TABLE_HEADER "board_compensation_table.hpp"
#endif
#include ARM_COMPENSATION_TABLE_HEADER
namespace arm {
inline const char* selectBoardCompensation(const std::array<int,6>& start,
    const std::array<int,6>& goal,uint8_t mask,int speed,int acceleration,
    bool home,CompensationSelection& selected){
  selected={};
  if(home){selected.source_mode="home_exempt";return nullptr;}
  if(speed!=40 || acceleration!=2)return nullptr;
  for(const auto& rule:BOARD_COMPENSATION_RULES){
    const size_t i=rule.axis;
    if(i>=6 || i==2 || !(mask&(1<<i)) || goal[i]!=rule.target ||
       ((goal[i]>start[i])-(goal[i]<start[i]))!=rule.direction)continue;
    bool inside=true;
    for(size_t j=0;j<6;++j)if(start[j]<rule.start_bounds[j].low || start[j]>rule.start_bounds[j].high)inside=false;
    if(!inside)continue;
    if(selected.rule_ids[i][0])return "compensation_rule_ambiguous";
    if(rule.offset < -32 || rule.offset > 32 || (rule.direction!=1 && rule.direction!=-1) ||
       (rule.offset && ((rule.offset>0)?1:-1)!=rule.direction))return "invalid_board_compensation_rule";
    if(i==1){
      if((mask&0x06)!=0x06 || goal[1]+goal[2]!=4096 ||
         ((goal[2]>start[2])-(goal[2]<start[2]))!=-rule.direction)continue;
      selected.offsets[2]=-rule.offset;selected.rule_ids[2]=rule.id;
    }
    selected.offsets[i]=rule.offset;selected.rule_ids[i]=rule.id;selected.source_mode="board_auto";
  }
  return nullptr;
}
}
