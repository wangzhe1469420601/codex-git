#pragma once
#include "controller.hpp"
#include <vector>

namespace arm::bus {
// Public ST3215 protocol: Waveshare SCServo SMS_STS.h/.cpp and SCS.cpp.
constexpr uint8_t READ=0x02, SYNC_WRITE=0x83;
constexpr uint8_t EEPROM_START=0, TORQUE=40, ACCELERATION=41, FEEDBACK_START=56;
constexpr uint8_t REGISTER_COUNT=71; // inclusive addresses 0 through 70
inline int word(const uint8_t* p){return p[0]|(p[1]<<8);}
inline int signedMagnitude(int value,int bit){return (value&(1<<bit))?-(value&~(1<<bit)):value;}
inline std::vector<uint8_t> packet(uint8_t id,uint8_t instruction,const std::vector<uint8_t>& params){
  std::vector<uint8_t> out{255,255,id,static_cast<uint8_t>(params.size()+2),instruction};
  out.insert(out.end(),params.begin(),params.end());uint8_t sum=0;
  for(size_t i=2;i<out.size();++i){sum+=out[i];}out.push_back(static_cast<uint8_t>(~sum));return out;
}
inline std::vector<uint8_t> read(uint8_t id){return packet(id,READ,{EEPROM_START,REGISTER_COUNT});}
inline std::vector<uint8_t> targetPacket(const std::array<int,N>& positions,uint8_t mask,int arm_speed,int jaw_speed,int acceleration){
  std::vector<uint8_t> params{ACCELERATION,7};
  for(size_t i=0;i<N;++i)if(mask&(1<<i)){
    const int speed=IDS[i]==1?jaw_speed:arm_speed;
    params.push_back(IDS[i]);params.push_back(static_cast<uint8_t>(acceleration));
    params.push_back(static_cast<uint8_t>(positions[i]));params.push_back(static_cast<uint8_t>(positions[i]>>8));
    params.push_back(0);params.push_back(0);params.push_back(static_cast<uint8_t>(speed));params.push_back(static_cast<uint8_t>(speed>>8));
  }return packet(254,SYNC_WRITE,params);
}
inline std::vector<uint8_t> targets(const std::array<int,N>& positions,uint8_t mask,int speed,int acceleration){
  return targetPacket(positions,mask,speed,speed,acceleration);
}
#ifdef EXPERIMENT_L0
inline std::vector<uint8_t> syncHome(const std::array<int,N>& positions){
  return targetPacket(positions,0x3f,40,30,2);
}
#endif
inline std::vector<uint8_t> torqueOn(){
  std::vector<uint8_t> params{TORQUE,1};for(auto id:IDS){params.push_back(id);params.push_back(1);}return packet(254,SYNC_WRITE,params);
}
inline bool response(const uint8_t* bytes,size_t size,uint8_t expected_id,Sample& sample,uint32_t now){
  sample.valid=false;sample.at=now;sample.packet_size=static_cast<uint8_t>(std::min(size,sample.packet.size()));
  for(size_t i=0;i<sample.packet_size;++i)sample.packet[i]=bytes[i];
  if(size!=REGISTER_COUNT+6u){sample.transport_error=size==0?TransportError::Timeout:TransportError::Length;return false;}
  if(bytes[0]!=255 || bytes[1]!=255){sample.transport_error=TransportError::Header;return false;}
  if(bytes[2]!=expected_id){sample.transport_error=TransportError::Id;return false;}
  if(bytes[3]!=REGISTER_COUNT+2){sample.transport_error=TransportError::Length;return false;}
  uint8_t sum=0;for(size_t i=2;i<size;++i)sum+=bytes[i];if(sum!=255){sample.transport_error=TransportError::Checksum;return false;}
  const auto* regs=bytes+5;
  sample.error=bytes[4];sample.mode=regs[33];sample.eeprom_min=word(regs+9);sample.eeprom_max=word(regs+11);
  sample.model=word(regs+3);for(size_t i=0;i<3;++i)sample.firmware_bytes[i]=regs[i];
  sample.goal_position=signedMagnitude(word(regs+42),15);
  if(regs[40]>1){sample.transport_error=TransportError::NotSampled;return false;}
  sample.torque=regs[40]==1;sample.position=signedMagnitude(word(regs+56),15);sample.speed=signedMagnitude(word(regs+58),15);
  sample.load=signedMagnitude(word(regs+60),10);sample.voltage_mv=regs[62]*100;sample.temperature=regs[63];
  sample.moving=regs[66]!=0;sample.current=signedMagnitude(word(regs+69),15);sample.at=now;
  for(size_t i=0;i<sample.raw.size();++i)sample.raw[i]=regs[FEEDBACK_START-EEPROM_START+i];
  sample.transport_error=TransportError::None;sample.valid=true;return true;
}
}
