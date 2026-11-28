// Execute the real firmware setup/loop against an SSD1306 RAM/command model.
#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include "Wire.h"
#include "../firmware/src/main.cpp"
void check(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
std::string displayed(unsigned row){
  std::string result;
  for(unsigned cell=0;cell<21;++cell){
    char found='?';
    for(unsigned ch=32;ch<=126;++ch){
      bool match=true;
      for(unsigned x=0;x<5;++x)if(Wire.ram[row*128+cell*6+x]!=font[ch*5+x])match=false;
      if(match){found=char(ch);break;}
    }
    result+=found;
  }
  while(!result.empty()&&result.back()==' ')result.pop_back();
  return result;
}
void refreshDisplay(uint32_t now){
  fake_clock=now;
  for(int n=0;n<40;++n){
    auto count=Wire.packets.size();
    oled.tick(controller);
    check(Wire.packets.size()-count<=1,"More than one I2C transfer per display tick");
    delay(1);
  }
}
int main(int argc,char** argv){
  try{
    const std::string mode=argc>1?argv[1]:"boot";
    Wire.present=mode!="missing";
    Wire.stuck=mode=="timeout";
    setup();
    for(int n=0;n<100;++n)loop();
    check(Wire.started,"Cold boot never initialized the OLED I2C bus");
    check(Wire.sda==32&&Wire.scl==33,"Wrong board I2C pins");
    check(Wire.frequency==400000&&Wire.timeout==5,"I2C speed and timeout must be bounded");
    if(mode=="missing"||mode=="timeout"){
      check(std::string(oled.status())=="unavailable","I2C failure must be reported");
      check(Wire.packets.size()==1,"Failed OLED must not be retried");
      check(bus.writes==0&&Serial1.sent.empty(),"OLED failure must not access the servo bus");
      check(fake_clock<=110,"OLED and power sensor I2C timeouts exceeded their startup budget");
      StaticJsonDocument<6144> reply;
      const char* request="{\"T\":510,\"req\":1}";
      api->handle(request,strlen(request),reply);
      check(reply["ok"]==true,"Protocol must remain usable with a failed display");
      check(strcmp(reply["oled"]["status"],"unavailable")==0,"Protocol lost OLED failure diagnostics");
      std::printf("PASS: %s screen leaves protocol and servo state unchanged\n",mode.c_str());
      return 0;
    }
    check(Wire.display_on&&Wire.charge_pump,"OLED display and charge pump must be enabled");
    check(std::any_of(Wire.ram.begin(),Wire.ram.end(),[](uint8_t b){return b!=0;}),"Cold boot display is blank");
    check(bus.writes==0,"Display boot must not write servo targets or torque");
    check(displayed(0)==std::string("RoArm-M2 v")+std::string(roarm_control::BUILD).substr(strlen("roarm-servo-console-")),"OLED version differs from protocol build");
    check(displayed(1)=="WAITING FOR SERVOS","Boot state is misleading");
    controller.state="fault";controller.reason="arrival_timeout_no_retry";controller.valid=true;
    for(int i=0;i<6;++i){controller.samples[i].at=1000;controller.samples[i].voltage=120+i%3;controller.samples[i].torque=1;}
    refreshDisplay(1000);
    check(displayed(1)=="FAULT - CHECK PC","Fault must remain visible");
    check(displayed(2)=="12.0-12.2V TQ:6/6","Live cached voltage and torque are incorrect");
    check(displayed(3)=="arrival_timeout_no_re","First fault page missing");
    refreshDisplay(2100);
    check(displayed(3)=="try","Long fault reason was truncated");
    refreshDisplay(3200);
    check(displayed(2)=="Feedback stale","Stale telemetry must not be presented as live");
    check(controller.is("fault")&&bus.writes==0&&Serial1.sent.empty(),"Display refresh changed servo control");
    Wire.stuck=true;
    refreshDisplay(4300);
    auto count=Wire.packets.size();
    refreshDisplay(5400);
    check(Wire.packets.size()==count&&controller.is("fault"),"Runtime display fault retried or reset control");
    std::puts("PASS: cold boot, text, state, telemetry age, reason pages, bounded transfer and runtime failure");
    return 0;
  }catch(const std::exception& e){std::fprintf(stderr,"FAIL: %s\n",e.what());return 1;}
}
