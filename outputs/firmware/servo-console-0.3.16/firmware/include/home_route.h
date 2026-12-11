// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdlib.h>
#include "joint_limits.h"

namespace roarm_control {
// The only expanded route is the reviewed original base/shoulder/elbow home.
// Wrist and new gripper never appear in nextAxis(). Their goals remain unchanged.
class HomeRoute {
 public:
  int start[6]={}, finish[6]={}, segments=0;
  bool begin(const int position[6],const int goal[6]){
    for(int i=0;i<6;++i){
      if(position[i]<0||position[i]>4095||abs(position[i]-goal[i])>4)return false;
      start[i]=position[i];finish[i]=position[i];
    }
    if(abs(position[1]+position[2]-4096)>24)return false;
    finish[0]=finish[1]=finish[3]=2048;
    finish[2]=position[1]+position[2]-2048;
    finish[4]=goal[4];finish[5]=goal[5];segments=0;
    if(abs(start[0]-2048)>64||abs(start[1]-2048)>256||abs(start[3]-2048)>448)return false;
    return finish[2]>=MANUAL_LOW[2]&&finish[2]<=MANUAL_HIGH[2];
  }
  bool contains(int index,int position,int tolerance=0)const{
    if(index<0||index>=6)return false;
    if(index>=4)return abs(position-finish[index])<=tolerance;
    int lo=start[index]<finish[index]?start[index]:finish[index];
    int hi=start[index]>finish[index]?start[index]:finish[index];
    return position>=lo-tolerance&&position<=hi+tolerance;
  }
  int nextAxis(const int position[6],const int goal[6])const{
    const int leader[3]={0,1,3};
    for(int axis=0;axis<3;++axis)if(abs(position[leader[axis]]-2048)>4||goal[leader[axis]]!=2048)return axis;
    return -1;
  }
  bool delta(int axis,int current,int& result)const{
    if(axis<0||axis>2)return false;
    int raw=2048-current;if(raw>10)raw=10;if(raw<-10)raw=-10;
    result=axis==0?-raw:raw;return true;
  }
};
}
