#include <cstdio>
#include "startup_fixture.h"
using namespace roarm_control;
int main() {
  StartupRig r;
  r.off();
  r.platform.mv = 6000;
  r.port.powered = true;
  r.run(100);
  r.platform.mv = 12140;
  r.run(16000);
  std::printf("state=%s reason=%s attempts=%u target_writes=%u bus_writes=%u\n",
    r.c.state,r.c.reason,unsigned(r.c.startup_attempts),unsigned(r.c.startup_target_writes),unsigned(r.bus.writes));
  // Expected cold-power behavior: one full saved target after stable supply.
  if (!r.c.is("ready") || r.c.startup_attempts != 1 || r.c.startup_target_writes != 1) {
    std::puts("FAIL: pre-motion 100ms ramp voltage latches a permanent fault despite 16s of stable 12.14V");
    return 1;
  }
  std::puts("PASS: voltage ramp waits for stable supply then returns once");
}
