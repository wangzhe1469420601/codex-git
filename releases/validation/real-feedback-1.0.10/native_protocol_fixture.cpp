// Actual 0.3.10 controller/API and finite-speed memory bus, never devices.
#include <iostream>
#include <string>
#include "startup_fixture.h"
#include "control_api.h"
int main(){
  StartupRig rig;roarm_control::Api api(rig.c,123);
  std::string line;
  while(std::getline(std::cin,line)){
    StaticJsonDocument<2048> wrapper;if(deserializeJson(wrapper,line))return 3;
    if(wrapper["power_mv"].is<int>()){
      int mv=wrapper["power_mv"];
      if(mv>1000&&rig.platform.mv==0)rig.on();
      rig.platform.mv=mv;rig.port.powered=mv!=0;
    }
    if(wrapper["frozen"].is<bool>())rig.port.frozen=wrapper["frozen"];
    if(wrapper["rate"].is<int>())rig.port.rate=wrapper["rate"];
    if(wrapper["moving_override"].is<int>())rig.port.moving_override=wrapper["moving_override"];
    if(wrapper["missing"].is<int>())rig.port.missing=wrapper["missing"];
    if(wrapper["field_failure"].as<bool>() && rig.c.startup_attempts==0){
      rig.run(2200);
      rig.port.frozen=true;
      int hold[]={2041,2284,1802,2085,2565,2520};
      int stopped[]={2041,2289,1798,2091,2567,2520};
      for(int i=0;i<6;++i)rig.port.setword(roarm_control::IDS[i],56,hold[i]);
      rig.run(150);
      for(int i=0;i<6;++i)rig.port.setword(roarm_control::IDS[i],56,stopped[i]);
      rig.run(400);
      rig.port.frozen=false;
      for(int id:roarm_control::IDS)rig.port.pursuing[id]=false;
    }
    if(wrapper["arrival_residual"].as<bool>() && rig.c.startup_attempts==0){
      rig.run(2200);rig.port.frozen=true;
      const int offset[]={0,5,-4,8,2,0};
      for(int i=0;i<6;++i)
        rig.port.setword(roarm_control::IDS[i],56,rig.platform.config.positions[i]+offset[i]);
      rig.run(500);
    }
    unsigned elapsed=wrapper["elapsed_ms"]|0U;if(elapsed>30000)return 4;
    rig.run(elapsed);
    std::string request;serializeJson(wrapper["request"],request);
    StaticJsonDocument<8192> reply;api.handle(request.c_str(),request.size(),reply);
    serializeJson(reply,std::cout);std::cout<<std::endl;
  }
}
