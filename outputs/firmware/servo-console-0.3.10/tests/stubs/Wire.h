#pragma once
#include "Arduino.h"
#include <array>
#include <stdexcept>
struct FakeWire {
  bool started=false,present=true,stuck=false,display_on=false,charge_pump=false;
  int sda=-1,scl=-1,timeout=0,address=-1,column=0,page=0;
  uint32_t frequency=0;
  std::array<uint8_t,512> ram{};
  std::vector<std::vector<uint8_t>> packets;
  std::vector<uint8_t> pending;
  bool power_present=true;int power_mv=0,power_short=0,power_index=0,power_register=0;
  uint16_t power_config=0x399f,power_flags=2;
  size_t requestFrom(uint8_t addr,uint8_t count,bool){
    if(addr!=0x42||count!=2||!power_present)return 0;
    power_index=0;return power_short?1:2;
  }
  int read(){
    uint16_t value=power_register==0?power_config:uint16_t((power_mv/4)<<3)|power_flags;
    if(power_index>=2)return -1;
    return power_index++==0?value>>8:value&255;
  }
  bool begin(int a,int b,uint32_t hz=100000){started=true;sda=a;scl=b;frequency=hz;return true;}
  void setClock(uint32_t hz){frequency=hz;}
  void setTimeOut(uint16_t ms){timeout=ms;}
  void beginTransmission(uint8_t value){address=value;pending.clear();}
  size_t write(uint8_t value){pending.push_back(value);return 1;}
  size_t write(const uint8_t* data,size_t count){pending.insert(pending.end(),data,data+count);return count;}
  uint8_t endTransmission(bool=true){
    if(address==0x42){
      if(stuck){fake_clock+=timeout;return 5;}
      if(!power_present||pending.size()!=1)return 2;
      power_register=pending[0];return 0;
    }
    packets.push_back(pending);
    if(address!=0x3c)throw std::runtime_error("Unexpected I2C device address");
    if(stuck){fake_clock+=timeout;return 5;}
    if(!present)return 2;
    if(pending.empty())return 0;
    if(pending[0]==0x40){
      for(size_t i=1;i<pending.size();++i){ram[page*128+column]=pending[i];if(++column==128){column=0;page=(page+1)%4;}}
    }else if(pending[0]==0){
      for(size_t i=1;i<pending.size();++i){
        auto c=pending[i];
        if(c==0xaf)display_on=true;
        else if(c==0xae)display_on=false;
        else if(c==0x21){column=pending.at(i+1);i+=2;}
        else if(c==0x22){page=pending.at(i+1);i+=2;}
        else if(c==0x8d){charge_pump=pending.at(++i)==0x14;}
        else if(c==0xd5||c==0xa8||c==0xd3||c==0x20||c==0xda||c==0x81||c==0xd9||c==0xdb)++i;
      }
    }else throw std::runtime_error("Unexpected SSD1306 control byte");
    return 0;
  }
};
inline FakeWire Wire;
