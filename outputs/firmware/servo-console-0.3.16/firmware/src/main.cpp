// SPDX-License-Identifier: GPL-3.0-or-later
#include <Arduino.h>
#include <esp_system.h>
#include <esp_spiffs.h>
#include "control_api.h"
#include "oled_status.h"
#include "startup_power.h"
#include "startup_profile.h"

roarm_display::OledStatus oled;

class BoardServices final:public roarm_control::DeviceServices {
  bool light_initialized=false,storage_mounted=false;
 public:
  void displayStatus(JsonDocument& out)override{
    auto display=out.createNestedObject("oled");
    display["status"]=oled.status();display["error"]=oled.error();
    display["frames"]=oled.frames();display["last_frame_ms"]=oled.lastFrameMs();
  }
  bool light(int value)override{
    // Official lightCtrl: reverse polarity on switch port A only.
    // GPIO remains untouched at boot; initialize only on explicit light command.
    if(!light_initialized){
      digitalWrite(21,LOW);digitalWrite(17,LOW);digitalWrite(25,LOW);
      pinMode(21,OUTPUT);pinMode(17,OUTPUT);pinMode(25,OUTPUT);
      if(ledcSetup(5,100000,8)==0)return false;
      ledcAttachPin(25,5);light_initialized=true;
    }
    ledcWrite(5,0);digitalWrite(17,LOW);digitalWrite(21,value?HIGH:LOW);ledcWrite(5,value);
    return true;
  }
  bool storage(JsonDocument& out)override{
    if(!storage_mounted){
      esp_vfs_spiffs_conf_t conf={};conf.base_path="/readonly";conf.partition_label="spiffs";
      conf.max_files=1;conf.format_if_mount_failed=false;
      if(esp_vfs_spiffs_register(&conf)!=ESP_OK)return false;
      storage_mounted=true;
    }
    size_t total=0,used=0;if(esp_spiffs_info("spiffs",&total,&used)!=ESP_OK||used>total)return false;
    out["filesystem_total_bytes"]=total;out["filesystem_used_bytes"]=used;
    out["filesystem_free_bytes"]=total-used;out["partition_writes_allowed"]=false;
    return true;
  }
};
BoardServices services;

class ServoPort final:public roarm_ro::Port {
 public:
  uint32_t now()override{return millis();}
  int read()override{return Serial1.read();}
  size_t write(const uint8_t* bytes,size_t count)override{return Serial1.write(bytes,count);}
  void idle()override{delay(1);}
};
ServoPort port;
roarm_control::ControlBus bus(port);
roarm_control::Controller controller(bus);
class BoardStartup final:public roarm_control::StartupPlatform {
  roarm_control::StartupPower power;
 public:
  int powerMillivolts()override{return power.millivolts();}
  bool coldPowerOn()override{return esp_reset_reason()==ESP_RST_POWERON;}
  const roarm_control::StartupProfile& profile()override{return roarm_control::SAVED_STARTUP_PROFILE;}
};
BoardStartup startup;
roarm_control::Api* api=nullptr;
char input[384];size_t used=0;bool discarding=false;uint32_t last_byte=0;
void reject(const char* reason){
  StaticJsonDocument<160> out;out["T"]=5299;out["req"]=nullptr;out["ok"]=false;out["error"]=reason;
  serializeJson(out,Serial);Serial.println();
}
void setup(){
  Serial.begin(115200);Serial1.begin(1000000,SERIAL_8N1,18,19);
  static roarm_control::Api instance(controller,esp_random(),&services);api=&instance;
  oled.begin();
  controller.configureStartup(startup);
  // Preserve the immutable saved profile. Power alone never starts HOME or hold;
  // an explicit host confirmation is required. No NVS/EEPROM/PID/zero writes.
}
void loop(){
  if(used&&uint32_t(millis()-last_byte)>1000){used=0;discarding=true;reject("input_timeout");}
  for(unsigned n=0;n<512&&Serial.available();++n){
    char ch=char(Serial.read());last_byte=millis();
    if(ch=='\n'){
      if(!discarding&&used){
        static StaticJsonDocument<roarm_control::RESPONSE_CAPACITY> out;api->handle(input,used,out);
        if(out.overflowed())reject("response_overflow");else{serializeJson(out,Serial);Serial.println();}
      }
      used=0;discarding=false;
    }else if(ch!='\r'&&!discarding){
      if(used==sizeof(input)){used=0;discarding=true;reject("input_too_long");}
      else input[used++]=ch;
    }
  }
  controller.tick();oled.tick(controller);delay(1);
}
