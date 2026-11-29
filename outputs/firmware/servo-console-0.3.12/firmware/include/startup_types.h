// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "control_bus.h"
#include <string.h>
#include <initializer_list>
namespace roarm_control {
constexpr int STARTUP_SPEED=80, STARTUP_ACCELERATION_RAW=5;
struct StartupProfile {
  int positions[COUNT];
  const char* record_sha256;
  const char* device_profile;
  uint32_t checksum;
};
inline uint32_t startupChecksum(const StartupProfile& p){
  uint32_t hash=2166136261U;
  for(int i=0;i<COUNT;++i)for(unsigned value:{unsigned(IDS[i]),unsigned(p.positions[i]&255),unsigned(p.positions[i]>>8)})
    hash=(hash^value)*16777619U;
  for(const char* text:{p.record_sha256,p.device_profile}){
    if(!text)return 0;
    for(size_t n=0;n<64;++n){if(!text[n])return 0;hash=(hash^uint8_t(text[n]))*16777619U;}
  }
  return hash;
}
inline bool startupProfileValid(const StartupProfile& p){
  if(!p.record_sha256||!p.device_profile||strlen(p.record_sha256)!=64||strlen(p.device_profile)!=64)return false;
  for(const char* text:{p.record_sha256,p.device_profile})for(int n=0;n<64;++n)
    if(!((text[n]>='0'&&text[n]<='9')||(text[n]>='a'&&text[n]<='f')))return false;
  const int low[]={0,1024,1024,1024,700,2047},high[]={4095,3072,3072,3071,3396,3150};
  for(int i=0;i<COUNT;++i)if(p.positions[i]<low[i]||p.positions[i]>high[i])return false;
  return abs(p.positions[1]+p.positions[2]-4096)<=24&&startupChecksum(p)==p.checksum;
}
class StartupPlatform {
 public:
  virtual ~StartupPlatform()=default;
  virtual int powerMillivolts()=0; // -1 means unavailable, NEVER power-off.
  virtual bool coldPowerOn()=0;
  virtual const StartupProfile& profile()=0;
};
}
