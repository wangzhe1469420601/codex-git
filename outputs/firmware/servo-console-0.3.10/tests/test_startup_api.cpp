#include <cassert>
#include <cstdio>
#include <string>
#include "startup_fixture.h"
#include "control_api.h"
using namespace roarm_control;
int main(){
  StartupRig r;Api api(r.c,123);StaticJsonDocument<8192> out;
  const char* handshake="{\"T\":510,\"req\":1}";api.handle(handshake,strlen(handshake),out);
  assert(out["startup_home"].as<bool>());
  assert(out["startup_home_profile"]["positions"][5]==2522);
  assert(out["startup_home_profile"]["storage"]=="immutable_app_flash");
  r.run(2400);assert(r.c.startup_active);
  auto command=[&](int t){std::string s="{\"T\":"+std::to_string(t)+",\"req\":2,\"session\":123,\"token\":"+std::to_string(r.c.token)+"}";api.handle(s.c_str(),s.size(),out);};
  command(545);assert(out["ok"].as<bool>());assert(!out["startup_home_active"].as<bool>());
  assert(out["startup_home_phase"]=="stopping");auto writes=r.bus.writes;
  r.run(4000);assert(r.bus.writes==writes);assert(r.c.startup_stop_verified);
  command(545);assert(out["ok"].as<bool>()&&r.bus.writes==writes);
  std::puts("PASS: startup profile handshake and session-independent bounded stop; repeated stop never repeats motion");
}
