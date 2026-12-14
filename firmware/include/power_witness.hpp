#pragma once
#include <cstdint>
namespace arm {
// INA219 datasheet: configuration POR=0x399f, volatile calibration POR=0.
// The marker changes current/power conversion only; this firmware consumes bus
// and shunt voltage, and obtains servo current directly from each servo.
constexpr uint16_t INA_POR_CONFIG=0x399f, INA_RUNTIME_CONFIG=0x1807, INA_CYCLE_MARKER=0x5a3c;
enum class PowerWitness{ColdStart,ExistingCycle,Invalid};
inline PowerWitness powerWitness(bool esp_poweron,bool readable,uint16_t configuration,uint16_t calibration){
  if(!readable)return PowerWitness::Invalid;
  if(configuration==INA_POR_CONFIG && calibration==0)return esp_poweron?PowerWitness::ColdStart:PowerWitness::Invalid;
  if(configuration==INA_RUNTIME_CONFIG && calibration==INA_CYCLE_MARKER)return PowerWitness::ExistingCycle;
  return PowerWitness::Invalid;
}
inline bool inaVoltage(uint16_t bus_register,uint16_t shunt_register,int& millivolts){
  // CNVR confirms a completed conversion. OVF refers only to Current/Power
  // arithmetic, which we do not consume; it does not invalidate bus voltage.
  if((bus_register&2)==0)return false;
  millivolts=(bus_register>>3)*4+static_cast<int16_t>(shunt_register)/100;
  return true;
}
}
