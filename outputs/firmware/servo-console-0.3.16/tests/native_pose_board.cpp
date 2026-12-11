// Offline production API bridge backed only by in-memory STS registers.
#include <iostream>
#include <string>
#include "register_transport_fixture.h"
#include "startup_profile.h"
#include "control_api.h"
using namespace roarm_control;
class Platform:public StartupPlatform {
 public:
  int powerMillivolts()override{return 12000;}
  bool coldPowerOn()override{return true;}
  const StartupProfile& profile()override{return SAVED_STARTUP_PROFILE;}
};
int main(int argc,char**){
  FakePort port;ControlBus bus(port);Controller control(bus);Platform platform;
  control.configureStartup(platform);
  for(int i=0;i<100;++i){port.clock+=20;control.tick();}
  Api api(control,1234);std::string line;
  while(std::getline(std::cin,line)){
    if(control.holdInitialized()&&argc>1)port.stall=true;
    port.clock+=90;control.tick();
    StaticJsonDocument<RESPONSE_CAPACITY> out;api.handle(line.c_str(),line.size(),out);
    std::string response;serializeJson(out,response);std::cout<<response<<std::endl;
  }
}
