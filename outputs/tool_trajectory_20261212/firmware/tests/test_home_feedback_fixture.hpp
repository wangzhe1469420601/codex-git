#pragma once
#include "controller.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace arm;
#define REQUIRE(value) do{if(!(value))throw std::runtime_error(std::string(__func__)+":"+std::to_string(__LINE__)+" " #value);}while(0)
struct PrecisionWrite {std::array<int,N> target{};uint8_t mask=0;uint32_t at=0;};
struct PrecisionBus:Hardware{
  Frame* frame=nullptr;uint32_t* now=nullptr;Cycle marker=Cycle::Consumed;
  std::array<int,N> drive{};std::vector<PrecisionWrite> writes;bool write_ok=true;
  uint32_t register_delay=0,register_due=0;uint8_t register_mask=0;
  bool targets(const std::array<int,N>& target,uint8_t mask,int,int)override{
    writes.push_back({target,mask,*now});if(!write_ok)return false;
    for(size_t i=0;i<N;++i)if(mask&(1<<i))drive[i]=target[i];
    register_mask=mask;register_due=*now+register_delay;
    if(!register_delay)registers();
    return true;
  }
  void registers(){for(size_t i=0;i<N;++i)if(register_mask&(1<<i))frame->samples[i].goal_position=drive[i];register_mask=0;}
  bool torqueOn()override{return true;}
  Cycle loadCycle()override{return marker;}
  bool saveCycle(Cycle value)override{marker=value;return true;}
};
inline Profile precisionProfile(){Profile profile;profile.verified=true;profile.limits[4]={700,3396};profile.limits[5]={2047,3150};return profile;}
struct PrecisionRig{
  uint32_t now=1000;PrecisionBus bus;Controller controller;Frame frame;
  std::array<int,N> original=HOME,sign{},bias{};double gain=1.0;bool blocked=false,noise=false;
  PrecisionRig(bool empty=false):controller(bus,precisionProfile()
#ifndef HOME_RED_BASELINE
    ,empty
#endif
  ){
#ifdef HOME_RED_BASELINE
    (void)empty;
#endif
    bus.frame=&frame;bus.now=&now;
    for(size_t i=0;i<N;++i){auto& sample=frame.samples[i];sample.valid=true;sample.torque=true;sample.position=HOME[i];
      sample.goal_position=HOME[i];sample.mode=0;sample.eeprom_min=0;sample.eeprom_max=4095;sample.voltage_mv=12000;
      sample.transport_error=TransportError::None;sample.packet_size=77;sample.packet[26]=32;sample.packet[27]=32;
      sample.packet[31]=1;sample.packet[32]=1;sample.packet[53]=232;sample.packet[54]=3;}
    feed(20);
  }
  void targets(const std::array<int,N>& values){original=values;for(size_t i=0;i<N;++i)sign[i]=(original[i]>frame.samples[i].position)-(original[i]<frame.samples[i].position);}
  void displacedHome(){const std::array<int,N> offsets{{120,120,-120,120,120,120}};for(size_t i=0;i<N;++i)frame.samples[i].position=HOME[i]+offsets[i];feed(5);targets(HOME);}
  void feed(int count=1,bool plant=false,bool heartbeat=true){for(int n=0;n<count;++n){now+=50;
    if(bus.register_mask && static_cast<int32_t>(now-bus.register_due)>=0)bus.registers();
    if(plant){for(auto& sample:frame.samples){sample.moving=false;sample.speed=0;}}
    if(plant && controller.activeMotion() && !blocked)for(size_t i=0;i<N;++i)if(sign[i]){
      int desired=original[i]-sign[i]*bias[i]+static_cast<int>(gain*(bus.drive[i]-original[i]));
      if(noise)desired+=(frame.number%2)?1:-1;
      int diff=desired-frame.samples[i].position;
      frame.samples[i].position+=std::max(-2,std::min(2,diff));
      frame.samples[i].moving=std::abs(diff)>2;frame.samples[i].speed=frame.samples[i].moving?((diff>0)?40:-40):0;
    }
    frame.at=now;++frame.number;frame.duration=40;for(auto& sample:frame.samples)sample.at=now;
    controller.power(true,12000,now);if(heartbeat && controller.lease)controller.heartbeat(now);
    controller.feedback(frame,now);controller.tick(now);
  }}
  void begin(){REQUIRE(controller.begin({true,true,true,true},now).ok);feed(5);REQUIRE(controller.lease);}
};
