// Pure data policy checks, no bus emulator and no device access.
#include <cassert>
#include <cstdio>
#include "hold_settle.h"
#include "home_route.h"
using namespace roarm_control;
int main(){
  int p[6]={2066,2272,1813,2441,2518,3019};
  int g[6]={2067,2272,1812,2438,2520,3020};
  int speed[6]={0,0,50,50,50,0},moving[6]={};
  HoldSettle settle;
  assert(!settle.observe(p,g,speed,moving));
  for(int i=0;i<6;++i)speed[i]=0;
  assert(!settle.observe(p,g,speed,moving));
  assert(!settle.observe(p,g,speed,moving));
  assert(settle.observe(p,g,speed,moving));
  p[4]+=6;assert(!settle.observe(p,g,speed,moving));p[4]-=6;
  HomeRoute route;assert(route.begin(p,g));
  assert(route.finish[0]==2048&&route.finish[1]==2048&&route.finish[3]==2048);
  assert(route.finish[2]==2037&&route.finish[4]==2520&&route.finish[5]==3020);
  int delta;assert(route.delta(0,2066,delta)&&delta==10);
  assert(route.delta(1,2272,delta)&&delta==-10);
  assert(!route.delta(3,2518,delta)&&!route.delta(4,3019,delta));
  assert(route.nextAxis(p,g)==0);p[0]=g[0]=2048;assert(route.nextAxis(p,g)==1);
  p[1]=g[1]=2048;assert(route.nextAxis(p,g)==2);p[3]=g[3]=2048;assert(route.nextAxis(p,g)==-1);
  g[3]=2052;assert(route.nextAxis(p,g)==2);g[3]=2048;
  assert(route.contains(4,2520)&&route.contains(4,2524,4)&&!route.contains(4,2525,4));
  assert(!route.contains(0,2047)&&!route.contains(0,2067));
  p[0]=2200;assert(!route.begin(p,g));
  std::puts("Home envelope and transient startup settling policy checks passed");
}
