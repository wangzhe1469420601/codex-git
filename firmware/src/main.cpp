#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <driver/uart.h>
#include <esp_err.h>
#include <esp_system.h>
#include <esp_partition.h>
#include "controller.hpp"
#include "bus_protocol.hpp"
#include "protocol.hpp"
#include "fast908.hpp"
#include "normal_hold_dispatch.hpp"
#include "power_witness.hpp"
#include "nvs_guard.hpp"
#include "oled_version.hpp"
#include <memory>

// Do not let Arduino's recovery branch erase unrelated namespaces/partitions.
extern "C" esp_err_t __wrap_nvs_flash_erase(void){return ESP_ERR_NOT_SUPPORTED;}
extern "C" esp_err_t __wrap_nvs_flash_erase_partition(const char*){return ESP_ERR_NOT_SUPPORTED;}
extern "C" esp_err_t __real_esp_partition_erase_range(const esp_partition_t*,size_t,size_t);
extern "C" esp_err_t __wrap_esp_partition_erase_range(const esp_partition_t* partition,size_t offset,size_t length){
  if(partition && arm::denyWholeNvsErase(partition->type==ESP_PARTITION_TYPE_DATA && partition->subtype==ESP_PARTITION_SUBTYPE_DATA_NVS,offset,length,partition->size))return ESP_ERR_NOT_SUPPORTED;
  return __real_esp_partition_erase_range(partition,offset,length);
}

namespace {
constexpr uint8_t INA_ADDRESS=0x42;
constexpr uint32_t TRANSACTION_US=12000, FRAME_MS=120;
struct CycleRecord{uint32_t magic;uint8_t version,state,inverse,reserved;uint32_t checksum;};
uint32_t checksum(const CycleRecord& record){
  const auto* data=reinterpret_cast<const uint8_t*>(&record);uint32_t value=2166136261u;
  for(size_t i=0;i<8;++i)value=(value^data[i])*16777619u;return value;
}
class BoardHardware:public arm::Hardware{
  Preferences preferences;bool opened=false;uint32_t number=0;
  bool transmit(const std::vector<uint8_t>& packet){
    if(Serial1.availableForWrite()<static_cast<int>(packet.size()))return false;
    if(Serial1.write(packet.data(),packet.size())!=packet.size())return false;
    return uart_wait_tx_done(UART_NUM_1,pdMS_TO_TICKS(4))==ESP_OK;
  }
#ifndef EXPERIMENT_L0
  bool writeFollowerControl(uint8_t value){
    constexpr uint8_t follower=13,write_byte=0x03;
    static_assert(arm::IDS[2]==follower,"Unexpected shoulder follower ID");
    if(Serial1.available())return false;
    const auto start=micros();
    if(!transmit(arm::bus::packet(follower,write_byte,{arm::bus::TORQUE,value})))return false;
    // Unicast WRITE returns a status packet. Only a zero-error ACK is valid;
    // torque and calibration still require a fresh controller observation.
    const auto ack=arm::bus::packet(follower,0,{});
    for(auto expected:ack){
      while(!Serial1.available()){
        if(arm::elapsed(micros(),start)>=TRANSACTION_US)return false;
        delayMicroseconds(30);
      }
      if(Serial1.read()!=expected)return false;
    }
    return true;
  }
#endif
  bool readServo(uint8_t id,arm::Sample& sample){
    sample.valid=false;sample.at=millis();size_t discarded=0;
    while(Serial1.available() && discarded++<256){uint8_t byte=Serial1.read();if(sample.packet_size<sample.packet.size())sample.packet[sample.packet_size++]=byte;}
    if(Serial1.available()){sample.transport_error=arm::TransportError::RxOverflow;return false;}
    auto request=arm::bus::read(id);uint32_t start=micros();
    if(!transmit(request)){sample.transport_error=arm::TransportError::Transmit;sample.at=millis();return false;}
    uint8_t response[arm::bus::REGISTER_COUNT+6];size_t used=0;
    while(arm::elapsed(micros(),start)<TRANSACTION_US && used<sizeof(response)){
      if(Serial1.available())response[used++]=static_cast<uint8_t>(Serial1.read());
      else delayMicroseconds(30);
    }
    return arm::bus::response(response,used,id,sample,millis());
  }
public:
  void begin(){Serial1.setRxBufferSize(512);Serial1.setTxBufferSize(256);Serial1.begin(1000000,SERIAL_8N1,18,19);opened=preferences.begin("arm_rebuild",false);}
  arm::Cycle loadCycle() override{
    if(!opened || preferences.getBytesLength("cycle")!=sizeof(CycleRecord))return arm::Cycle::Invalid;
    CycleRecord record{};if(preferences.getBytes("cycle",&record,sizeof(record))!=sizeof(record))return arm::Cycle::Invalid;
    if(record.magic!=0x41524d32 || record.version!=1 || record.inverse!=static_cast<uint8_t>(~record.state) || record.checksum!=checksum(record))return arm::Cycle::Invalid;
    return record.state==1?arm::Cycle::Armed:(record.state==2?arm::Cycle::Consumed:arm::Cycle::Invalid);
  }
  bool saveCycle(arm::Cycle value) override{
    if(!opened)return false;
    CycleRecord record{0x41524d32,1,static_cast<uint8_t>(value),static_cast<uint8_t>(~static_cast<uint8_t>(value)),0,0};record.checksum=checksum(record);
    if(preferences.putBytes("cycle",&record,sizeof(record))!=sizeof(record))return false;
    return loadCycle()==value;
  }
  bool targets(const std::array<int,arm::N>& goal,uint8_t mask,int speed,int acceleration)override{
    return transmit(arm::bus::targets(goal,mask,speed,acceleration));
  }
  bool torqueOn()override{return transmit(arm::bus::torqueOn());}
#ifdef EXPERIMENT_L0
  bool syncHome(const std::array<int,arm::N>& goal)override{
    return transmit(arm::bus::syncHome(goal));
  }
#else
  bool followerTorque(bool enabled)override{return writeFollowerControl(enabled?1:0);}
  bool calibrateFollower()override{return writeFollowerControl(128);}
#endif
  arm::Frame sample(){
    arm::Frame frame;uint32_t start=millis();frame.number=++number;
    for(size_t i=0;i<arm::N;++i){
      if(arm::elapsed(millis(),start)>=FRAME_MS)break;
      readServo(arm::IDS[i],frame.samples[i]);
    }
    frame.at=millis();frame.duration=arm::elapsed(frame.at,start);return frame;
  }
};
bool writeIna(uint8_t reg,uint16_t value){
  Wire.beginTransmission(INA_ADDRESS);Wire.write(reg);Wire.write(value>>8);Wire.write(value&255);return Wire.endTransmission()==0;
}
bool readIna(uint8_t reg,uint16_t& value){
  Wire.beginTransmission(INA_ADDRESS);Wire.write(reg);if(Wire.endTransmission(false)!=0)return false;
  if(Wire.requestFrom(INA_ADDRESS,static_cast<uint8_t>(2))!=2)return false;
  value=(Wire.read()<<8)|Wire.read();return true;
}
bool supply(int& millivolts){
  uint16_t bus=0,shunt=0;if(!readIna(2,bus) || !readIna(1,shunt))return false;
  return arm::inaVoltage(bus,shunt,millivolts);
}
BoardHardware hardware;std::unique_ptr<arm::Controller> controller;std::unique_ptr<arm::Protocol> protocol;
bool ina_ready=false;
class DisplayTransport:public arm::oled::Transport{
public:
  bool send(const uint8_t* data,size_t size)override{
    const uint16_t previous_timeout=Wire.getTimeOut();
    Wire.setTimeOut(arm::oled::TIMEOUT_MS);
    Wire.beginTransmission(arm::oled::ADDRESS);
    const bool buffered=Wire.write(data,size)==size;
    const uint8_t result=Wire.endTransmission();
    Wire.setTimeOut(previous_timeout);
    return buffered && result==0;
  }
};
DisplayTransport display_transport;
std::unique_ptr<arm::oled::VersionDisplay> version_display;
std::string input,output;size_t output_sent=0;bool overflow=false;uint32_t input_since=0,last_sample=0,last_power=0;
void queueReply(JsonDocument& reply){arm::boundTerminalReply(reply);output.clear();serializeJson(reply,output);output.push_back('\n');output_sent=0;}
void parseLine(){
  JsonDocument request,reply;
  if(overflow)protocol->reject(reply,"command_too_large",millis());
  else if(deserializeJson(request,input))protocol->reject(reply,"invalid_json",millis());
  else{
    const char* op=request["op"]|"";
    // One fresh bounded sample for status; hello uses cached state only.
    if(std::strcmp(op,"status")==0){
      // A just-completed loop sample (including a failed one) is already a
      // fresh bounded observation; do not spend another full bus timeout.
      if(controller->frame.number==0 || arm::elapsed(millis(),controller->frame.at)>50){
        auto frame=hardware.sample();last_sample=millis();controller->feedback(frame,last_sample);
      }
      controller->tick(millis());
    }
    arm::processWithNormalHoldObservation(request,reply,*controller,*protocol,[](){
      auto frame=hardware.sample();last_sample=millis();return frame;
    },[](){return millis();});
  }
  fast908(request,reply);
  queueReply(reply);input.clear();overflow=false;input_since=0;
}
}
void setup(){
  Serial.setRxBufferSize(2048);Serial.setTxBufferSize(2048);Serial.begin(115200);
  Wire.begin(32,33);Wire.setTimeOut(10);
  // Observe volatile POR evidence BEFORE changing any sensor register. Never
  // issue the INA reset bit or I2C general-call reset.
  uint16_t configuration=0,calibration=0;
  bool readable=readIna(0,configuration) && readIna(5,calibration);
  auto witness=arm::powerWitness(esp_reset_reason()==ESP_RST_POWERON,readable,configuration,calibration);
  bool marker_verified=false;
  if(readable){
    bool configured=writeIna(5,arm::INA_CYCLE_MARKER) && writeIna(0,arm::INA_RUNTIME_CONFIG);
    marker_verified=configured && readIna(5,calibration) && readIna(0,configuration) && calibration==arm::INA_CYCLE_MARKER && configuration==arm::INA_RUNTIME_CONFIG;
  }
  ina_ready=marker_verified;
  hardware.begin();arm::Profile profile;profile.verified=true;
  profile.limits[4]={700,3396};profile.limits[5]={2047,3150};
  controller.reset(new arm::Controller(hardware,profile));
  protocol.reset(new arm::Protocol(*controller,(static_cast<uint64_t>(esp_random())<<32)|esp_random()));
  controller->coldPowerWitness(witness==arm::PowerWitness::ColdStart,marker_verified && witness!=arm::PowerWitness::Invalid,millis());
  input.reserve(1024);output.reserve(8192);
  version_display.reset(new arm::oled::VersionDisplay(arm::VERSION,millis()));
}
void loop(){
  uint32_t now=millis();
  if(arm::elapsed(now,last_power)>=40){last_power=now;int mv=0;bool valid=ina_ready && supply(mv);controller->power(valid,mv,millis());}
  if(controller->needsFeedback() && arm::elapsed(millis(),last_sample)>=40){
    last_sample=millis();
    auto frame=hardware.sample();
    controller->feedback(frame,millis());
  }
  controller->tick(millis());
  if(output_sent<output.size()){
    size_t count=std::min<size_t>(Serial.availableForWrite(),output.size()-output_sent);
    if(count)output_sent+=Serial.write(reinterpret_cast<const uint8_t*>(output.data()+output_sent),count);
    if(output_sent==output.size()){output.clear();output_sent=0;}
  }
  if(output.empty()){
    // Bounded input work prevents a sender from starving feedback/watchdog.
    for(int count=0;count<64 && Serial.available();++count){
      char ch=static_cast<char>(Serial.read());if(!input_since)input_since=millis();
      if(ch=='\n'){parseLine();break;}
      if(ch!='\r'){if(input.size()<1024 && !overflow)input.push_back(ch);else overflow=true;}
    }
    if(input_since && arm::elapsed(millis(),input_since)>1500){
      JsonDocument reply;protocol->reject(reply,"command_timeout",millis());queueReply(reply);input.clear();overflow=false;input_since=0;
    }
  }
  // Version-only framebuffer is written once, yielding to every pending host
  // transaction. This never shares servo UART traffic and never redraws while
  // a host command/reply is pending. A missing display is not retried.
  version_display->step(millis(),output.empty() && input.empty() && !Serial.available(),display_transport);
  delay(1);
}
