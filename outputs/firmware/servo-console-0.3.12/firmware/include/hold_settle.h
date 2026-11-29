// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdlib.h>

namespace roarm_control {
// Three consecutive stationary samples; transient speed after enabling is expected.
class HoldSettle {
  int previous[6]={}, consecutive=0;
  bool have_previous=false;
 public:
  bool observe(const int position[6],const int goal[6],const int speed[6],const int moving[6],int tolerance=4) {
    bool still=true;
    for(int i=0;i<6;++i){
      if(moving[i]||abs(speed[i])>2||abs(position[i]-goal[i])>tolerance||
         (have_previous&&abs(position[i]-previous[i])>1))still=false;
      previous[i]=position[i];
    }
    have_previous=true;consecutive=still?consecutive+1:0;
    return consecutive>=3;
  }
};
}
