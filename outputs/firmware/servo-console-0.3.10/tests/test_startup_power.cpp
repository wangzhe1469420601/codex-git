#include <cassert>
#include <cstdio>
#include "startup_power.h"
int main(){
  roarm_control::StartupPower power;
  Wire.begin(32,33,400000);Wire.setTimeOut(5);
  assert(power.millivolts()==0);Wire.power_mv=12000;assert(power.millivolts()==12000);
  Wire.power_present=false;assert(power.millivolts()==-1);Wire.power_present=true;
  Wire.power_short=1;assert(power.millivolts()==-1);Wire.power_short=0;
  Wire.power_flags=0;assert(power.millivolts()==-1);Wire.power_flags=3;assert(power.millivolts()==-1);Wire.power_flags=2;
  Wire.power_config=0;assert(power.millivolts()==-1);Wire.power_config=0x399f;
  Wire.stuck=true;auto start=fake_clock;assert(power.millivolts()==-1);assert(fake_clock-start<=5);
  std::puts("PASS: INA219 voltage, missing sensor, short read, conversion ready, overflow, mode and bounded I2C timeout");
}
