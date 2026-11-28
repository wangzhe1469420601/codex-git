#include <cassert>
#include <cstdio>
#include "startup_fixture.h"
int main(){
  StartupRig r;
  const int expected[]={2044,2009,2087,2080,2562,2522};
  r.run(15000);
  assert(r.c.is("ready"));
  for(int i=0;i<6;++i)assert(abs(r.port.word(roarm_control::IDS[i],56)-expected[i])<=4);
  assert(r.c.startup_target_writes==1&&r.c.startup_attempts==1);
  std::puts("PASS: all six servos arrive at saved startup pose");
}
