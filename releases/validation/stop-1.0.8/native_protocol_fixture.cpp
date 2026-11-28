// Production firmware API and controller with memory registers only.
#include <iostream>
#include <string>
#include "register_transport_fixture.h"
#include "control_api.h"

int main(int argc, char** argv) {
  FakePort port;
  int positions[6]={2048,2048,2048,2048,2496,2600};
  bool stalled=false;
  for(int a=1;a<argc;++a){
    std::string arg(argv[a]);
    if(arg=="--stall")stalled=true;
    if(arg=="--pose=target"){positions[1]=3072;positions[2]=1024;positions[3]=2048;positions[5]=3020;}
    if(arg=="--pose=latest"){positions[0]=2044;positions[1]=2385;positions[2]=1699;positions[3]=2255;positions[5]=3020;}
  }
  for(int i=0;i<6;++i)port.setword(roarm_control::IDS[i],56,positions[i]);
  roarm_control::ControlBus bus(port);
  roarm_control::Controller controller(bus);
  if(!controller.hold())return 2;
  port.stall=stalled;
  roarm_control::Api api(controller,123);
  std::string line;
  while(std::getline(std::cin,line)){
    StaticJsonDocument<2048> wrapper;
    if(deserializeJson(wrapper,line))return 3;
    if(wrapper["inactive_elbow_offset"].is<int>()&&controller.manual_range_enabled)
      port.setword(14,56,controller.target[3]+wrapper["inactive_elbow_offset"].as<int>());
    unsigned remaining=wrapper["elapsed_ms"]|0U;
    if(remaining>10000)return 4;
    while(remaining){unsigned delta=std::min(remaining,10U);port.clock+=delta;controller.tick();remaining-=delta;}
    std::string request;serializeJson(wrapper["request"],request);
    StaticJsonDocument<8192> reply;
    api.handle(request.c_str(),request.size(),reply);
    serializeJson(reply,std::cout);std::cout<<std::endl;
  }
  return 0;
}
