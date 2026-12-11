// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "readonly_bus.h"
#include <stdlib.h>

namespace roarm_control {
constexpr int COUNT = 6;
constexpr uint8_t IDS[COUNT] = {11, 12, 13, 14, 15, 1};
struct Sample {
  int id=0, position=0, speed=0, load=0, current=0;
  int voltage=0, temperature=0, torque=0, mode=0, moving=0, flags=0;
  int min_position=0, max_position=0, torque_limit=0, goal=0;
  int goal_speed=0,acceleration=0;
  int first_status_address=-1,first_status_bits=0;
  uint32_t at=0;
};

// Only explicit registered IDs, volatile goal/torque registers, no EEPROM writes.
class ControlBus {
 public:
  roarm_ro::Port& port;
  roarm_ro::ReadOnlyBus reader;
  const char* error="none";
  uint32_t writes=0;
  explicit ControlBus(roarm_ro::Port& p):port(p),reader(p){}
  uint32_t now(){return port.now();}
  void wait(unsigned ms){uint32_t start=now();while(uint32_t(now()-start)<ms)port.idle();}
  bool read(int index, Sample& s) {
    if(index<0||index>=COUNT)return fail("invalid_servo_index");
    s=Sample();s.id=IDS[index];
    auto identity=reader.read(s.id,3,4);
    if(!check(identity,s,3))return false;
    if(identity.data[2]!=s.id||roarm_ro::word(identity.data)!=777||identity.data[3]!=0)
      return fail("servo_identity_mismatch");
    auto limits=reader.read(s.id,9,4);if(!check(limits,s,9))return false;
    s.min_position=roarm_ro::word(limits.data);s.max_position=roarm_ro::word(limits.data+2);
    auto mode=reader.read(s.id,33,1);if(!check(mode,s,33))return false;s.mode=mode.data[0];
    auto settings=reader.read(s.id,40,10);if(!check(settings,s,40))return false;
    s.torque=settings.data[0];s.goal=roarm_ro::signedMagnitude(roarm_ro::word(settings.data+2),15);
    s.acceleration=settings.data[1];s.goal_speed=roarm_ro::word(settings.data+6);
    s.torque_limit=roarm_ro::word(settings.data+8);
    auto feedback=reader.read(s.id,56,15);if(!check(feedback,s,56))return false;
    s.position=roarm_ro::signedMagnitude(roarm_ro::word(feedback.data),15);
    s.speed=roarm_ro::signedMagnitude(roarm_ro::word(feedback.data+2),15);
    s.load=roarm_ro::signedMagnitude(roarm_ro::word(feedback.data+4),10);
    s.current=roarm_ro::signedMagnitude(roarm_ro::word(feedback.data+13),15);
    s.voltage=feedback.data[6];s.temperature=feedback.data[7];s.moving=feedback.data[10];s.at=now();
    return true;
  }
  // STS SyncWritePosEx layout used by Waveshare RoArmM2_allJointAbsCtrl:
  // each ID receives acceleration, absolute goal, time and speed in one frame.
  // Both shoulder servos, the wrist and the added gripper use their own raw goals.
  bool goals(const bool selected[COUNT],const int positions[COUNT],int speed,int acceleration=5) {
    if(speed<20||speed>100)return fail("invalid_speed");
    if(acceleration<1||acceleration>10)return fail("invalid_acceleration");
    uint8_t data[COUNT][7]={};
    for(int i=0;i<COUNT;++i)if(selected[i]){
      if(positions[i]<0||positions[i]>4095)return fail("invalid_position");
      data[i][0]=acceleration;data[i][1]=positions[i]&255;data[i][2]=positions[i]>>8;
      data[i][5]=speed&255;data[i][6]=speed>>8;
    }
    return sync(selected,41,7,&data[0][0],7);
  }
  bool torque(const bool selected[COUNT],bool enabled) {
    uint8_t data[COUNT];for(int i=0;i<COUNT;++i)data[i]=enabled?1:0;
    return sync(selected,40,1,data,1);
  }
  bool limits(const int values[COUNT]) {
    bool selected[COUNT];uint8_t data[COUNT][2];
    for(int i=0;i<COUNT;++i){
      if(values[i]<1||values[i]>1000)return fail("invalid_torque_limit");
      selected[i]=true;data[i][0]=values[i]&255;data[i][1]=values[i]>>8;
    }
    return sync(selected,48,2,&data[0][0],2);
  }
 private:
  bool fail(const char* reason){error=reason;return false;}
  bool check(const roarm_ro::Reply& r,Sample& s,int address){
    if(!r.ok)return fail(r.error);
    if(r.status && s.first_status_address<0){
      s.first_status_address=address;
      s.first_status_bits=r.status;
    }
    s.flags|=r.status;return true;
  }
  bool sync(const bool selected[COUNT],uint8_t address,uint8_t length,const uint8_t* values,int stride){
    unsigned drained=0;while(port.read()>=0)if(++drained>128)return fail("bus_not_quiet");
    uint8_t packet[64]={255,255,254,0,0x83,address,length};unsigned used=7,n=0;
    for(int i=0;i<COUNT;++i)if(selected[i]){
      packet[used++]=IDS[i];++n;
      for(int j=0;j<length;++j)packet[used++]=values[i*stride+j];
    }
    if(!n)return fail("empty_selection");
    packet[3]=uint8_t(used-3);uint8_t sum=0;
    for(unsigned i=2;i<used;++i)sum+=packet[i];
    packet[used++]=uint8_t(~sum);
    ++writes;
    if(port.write(packet,used)!=used)return fail("short_write_uncertain");
    // Sync write has no response. Every caller must read back the registers.
    wait(2);return true;
  }
};
}
