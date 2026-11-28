// Read-only command regression tests; no real serial interface is used.
#include <cassert>
#include <cstring>
#include <cstdio>
#include "register_transport_fixture.h"
#include "control_api.h"

int main(){
  FakePort port;
  roarm_control::ControlBus bus(port);
  roarm_control::Controller controller(bus);
  roarm_control::Api api(controller,1234);
  controller.state="fault";controller.reason="arrival_timeout_no_retry";
  port.regs[11][21]=16;port.regs[11][22]=2;port.regs[11][23]=0;
  port.regs[11][26]=6;port.regs[11][27]=7;
  port.regs[11][41]=5;port.setword(11,46,20);
  StaticJsonDocument<6144> out;
  auto send=[&](const char* command){api.handle(command,strlen(command),out);};
  send("{\"T\":511,\"req\":1,\"id\":11}");
  assert(out["ok"]==true&&out["readonly"]==true);
  assert(out["T"]==5111&&out["id"]==11);
  assert(out["p_raw"]==16&&out["deadband_cw_ticks"]==6&&out["deadband_ccw_ticks"]==7);
  assert(out["acceleration_raw"]==5&&out["goal_speed_ticks_s"]==20);
  assert(bus.writes==0&&controller.token==1&&controller.is("fault"));
  assert(strcmp(controller.reason,"arrival_timeout_no_retry")==0);
  for(const auto& packet:port.packets)assert(packet[4]==2);
  const auto requests=port.packets.size();
  send("{\"T\":511,\"req\":2,\"id\":16}");
  assert(out["ok"]==false&&port.packets.size()==requests);
  send("{\"T\":511,\"req\":3,\"id\":11,\"address\":40}");
  assert(out["ok"]==false&&port.packets.size()==requests);
  controller.state="moving";
  send("{\"T\":511,\"req\":4,\"id\":11}");
  assert(out["ok"]==false&&port.packets.size()==requests);
  controller.state="fault";port.missing=11;
  send("{\"T\":511,\"req\":5,\"id\":11}");
  assert(out["ok"]==false&&bus.writes==0&&controller.token==1);
  assert(controller.is("fault"));
  puts("PASS: tuning values, read-only packets, no state/token changes, ID/field/motion/error guards");
}
