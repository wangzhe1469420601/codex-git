#include <cassert>
#include <cstring>
#include <cstdio>
#include "health_snapshot_fixture.h"
using namespace roarm_control;

int main(){
  HealthRig rig;
  rig.run(2300);
  assert(rig.c.refresh() && rig.c.healthy(true));
  const Sample baseline=rig.c.samples[2];
  struct Case {int Sample::*field; int value; const char* expected;};
  const Case cases[]={
    {&Sample::flags,1,"status_error_bits"}, {&Sample::mode,1,"mode"},
    {&Sample::voltage,99,"voltage_low"}, {&Sample::voltage,100,nullptr},
    {&Sample::voltage,130,nullptr}, {&Sample::voltage,131,"voltage_high"},
    {&Sample::temperature,64,nullptr}, {&Sample::temperature,65,"temperature_high"},
    {&Sample::torque_limit,0,"torque_limit"}, {&Sample::torque_limit,1,nullptr},
    {&Sample::torque_limit,1000,nullptr}, {&Sample::torque_limit,1001,"torque_limit"},
    {&Sample::torque,2,"torque_value"}, {&Sample::torque,0,"torque_required"},
    {&Sample::min_position,-1,"limit_registers"}, {&Sample::max_position,4096,"limit_registers"},
    {&Sample::max_position,0,"limit_registers"}, {&Sample::min_position,2100,"position_eeprom_limits"},
    {&Sample::position,1000,"position_joint_limits"}
  };
  for(const auto& test:cases){
    rig.c.samples[2]=baseline;
    rig.c.samples[2].*(test.field)=test.value;
    const char* actual=rig.c.healthCheck(2,true);
    assert(test.expected?actual && !strcmp(actual,test.expected):!actual);
  }
  rig.c.samples[2]=baseline;rig.c.samples[2].torque=0;
  assert(!rig.c.healthCheck(2,false));
  // A multi-read sample accumulates all bits but names the first raw reply.
  struct StatusPort:FakePort {
    size_t write(const uint8_t* p,size_t n)override{
      flags=p[4]==2?(p[5]==9?4:p[5]==56?32:0):0;
      return FakePort::write(p,n);
    }
  } port;
  port.setword(13,56,0x8005);port.setword(13,58,0x8007);
  port.setword(13,60,0x0409);port.setword(13,69,0x800b);
  port.setword(13,42,0x800d);port.regs[13][62]=99;port.regs[13][63]=65;
  ControlBus bus(port);Sample decoded;
  assert(bus.read(2,decoded));
  assert(decoded.flags==36 && decoded.first_status_address==9 && decoded.first_status_bits==4);
  assert(decoded.position==-5 && decoded.speed==-7 && decoded.load==-9 && decoded.current==-11);
  assert(decoded.goal==-13 && decoded.voltage==99 && decoded.temperature==65);
  std::puts("PASS 19 health predicate boundaries, optional torque, signed raw decoding and first-status aggregation");
}
