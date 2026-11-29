#pragma once
#include "startup_fixture.h"
#include "control_api.h"

// One reply is faulty, subsequent reads (including stop cleanup) recover.
struct HealthPulsePort:DynamicPort {
  bool pulse=false;
  int pulse_address=40,pulse_status=32,pulse_register=-1,pulse_value=0;
  size_t write(const uint8_t* p,size_t n) override {
    if(pulse && p[4]==2 && p[2]==13 && p[5]==pulse_address){
      pulse=false;
      const auto old_flags=flags;
      const auto old_value=pulse_register>=0?regs[13][pulse_register]:0;
      flags=pulse_status;
      if(pulse_register>=0)regs[13][pulse_register]=pulse_value;
      const auto result=DynamicPort::write(p,n);
      flags=old_flags;
      if(pulse_register>=0)regs[13][pulse_register]=old_value;
      return result;
    }
    return DynamicPort::write(p,n);
  }
};
struct HealthRig {
  HealthPulsePort port;
  roarm_control::ControlBus bus;
  roarm_control::Controller c;
  FakeStartup platform;
  HealthRig():bus(port),c(bus){c.configureStartup(platform);}
  void run(unsigned ms){for(unsigned n=0;n<ms;n+=10){port.advance(10);c.tick();}}
  void on(){platform.mv=12000;port.powered=true;for(int id:roarm_control::IDS){port.regs[id][40]=0;port.setword(id,42,0);}}
};
struct DiagnosticDisplay:roarm_control::DeviceServices{
  bool light(int)override{return false;}
  bool storage(JsonDocument&)override{return false;}
  void displayStatus(JsonDocument& out)override{
    auto oled=out.createNestedObject("oled");
    oled["status"]="unavailable";oled["error"]="display_initialization_failed";
    oled["frames"]=UINT32_MAX;oled["last_frame_ms"]=UINT32_MAX;
  }
};
