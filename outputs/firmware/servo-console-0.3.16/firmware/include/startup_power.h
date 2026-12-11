// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Wire.h>
namespace roarm_control {
// Factory RoArm-M2 battery_ctrl.h: INA219 at 0x42, shared SDA32/SCL33.
// No servo IO, no calibration/EEPROM writes. Default continuous conversion is
// required; missing, powered-down or malformed reads never count as zero volts.
class StartupPower {
 public:
  int millivolts(){
    uint16_t config=0,voltage=0;
    if(!readRegister(0,config)||!readRegister(2,voltage)||(config&7)!=7||
       (config&0x8000)||!(voltage&2)||(voltage&1)||(voltage&4))return -1;
    return int(voltage>>3)*4;
  }
 private:
  bool readRegister(uint8_t address,uint16_t& value){
    Wire.beginTransmission(0x42);
    if(Wire.write(address)!=1||Wire.endTransmission(false)!=0)return false;
    if(Wire.requestFrom(uint8_t(0x42),uint8_t(2),uint8_t(1))!=2)return false;
    int high=Wire.read(),low=Wire.read();
    if(high<0||low<0)return false;
    value=uint16_t((high<<8)|low);return true;
  }
};
}
