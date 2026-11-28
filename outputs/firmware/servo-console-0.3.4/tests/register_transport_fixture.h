// In-memory register fixture for command tests; no robot dynamics or hardware.
#pragma once
#include <array>
#include <deque>
#include <vector>
#include <algorithm>
#include "control_bus.h"
class FakePort:public roarm_ro::Port {
 public:
  uint32_t clock=0;int missing=-1,corrupt_id=-1,flags=0,drift_id=-1;
  bool ignore_goals=false,ignore_torque=false,short_write=false,stall=false;
  std::array<std::array<uint8_t,256>,16> regs{};
  std::vector<std::vector<uint8_t>> packets;
  std::deque<uint8_t> incoming;
  FakePort(){
    int positions[]={2050,2053,2039,2063,2556,2443};
    for(int i=0;i<roarm_control::COUNT;++i){
      int id=roarm_control::IDS[i];auto& r=regs[id];r[3]=9;r[4]=3;r[5]=id;
      setword(id,11,4095);setword(id,48,1000);setword(id,56,positions[i]);
      setword(id,42,1000); // Deliberately stale, different from current position.
      r[40]=id==15||id==1?0:1;r[62]=120;r[63]=35;
    }
  }
  void setword(int id,int address,int value){regs[id][address]=value&255;regs[id][address+1]=(value>>8)&255;}
  int word(int id,int address){return regs[id][address]|(regs[id][address+1]<<8);}
  uint32_t now()override{return clock;}
  void idle()override{++clock;}
  int read()override{if(incoming.empty())return -1;int c=incoming.front();incoming.pop_front();return c;}
  size_t write(const uint8_t* p,size_t size)override{
    packets.emplace_back(p,p+size);if(short_write)return size-1;
    if(p[4]==0x83){
      int address=p[5],length=p[6];
      if((address==41&&ignore_goals)||(address==40&&ignore_torque))return size;
      for(size_t k=7;k+length<size-1;k+=length+1){
        int id=p[k];for(int j=0;j<length;++j)regs[id][address+j]=p[k+1+j];
        if(regs[id][40]==1&&!stall)setword(id,56,word(id,42));
      }
      return size;
    }
    int id=p[2];if(id==missing)return size;
    if(id>=16||regs[id][5]!=id)return size;
    if(id==drift_id&&p[5]==56)setword(id,56,word(id,56)+3);
    std::vector<uint8_t> answer={255,255,uint8_t(id),uint8_t(p[6]+2),uint8_t(flags)};
    for(int j=0;j<p[6];++j)answer.push_back(regs[id][p[5]+j]);
    uint8_t sum=0;for(size_t j=2;j<answer.size();++j)sum+=answer[j];answer.push_back(uint8_t(~sum));
    if(id==corrupt_id)answer.back()^=1;
    for(auto b:answer)incoming.push_back(b);
    return size;
  }
};
