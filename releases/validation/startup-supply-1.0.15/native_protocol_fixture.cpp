// Actual 0.3.15 controller/API and finite-speed memory bus, never devices.
#include <iostream>
#include <string>
#include "health_snapshot_fixture.h"
#include "control_api.h"
int main(){
  HealthRig rig;DiagnosticDisplay display;roarm_control::Api api(rig.c,123,&display);
  std::string line;
  bool injected_noise=false, injected_envelope=false;
  while(std::getline(std::cin,line)){
    StaticJsonDocument<2048> wrapper;if(deserializeJson(wrapper,line))return 3;
    if(wrapper["initial_supply_failure"].as<bool>() && !injected_noise){
      injected_noise=true;rig.platform.mv=0;rig.port.powered=false;rig.run(1300);rig.on();
      const int actual[]={2052,2204,1875,2172,2520,2495};
      for(int i=0;i<6;++i)rig.port.setword(roarm_control::IDS[i],56,actual[i]);
      rig.platform.mv=14000;rig.run(100);rig.platform.mv=12140;rig.run(1200);
    }
    if(wrapper["alter_id"].is<int>()){
      int id=wrapper["alter_id"],address=wrapper["alter_address"],value=wrapper["alter_value"];
      if(id<1||id>15||address<0||address>90)return 7;
      rig.port.setword(id,address,value);
    }
    if(wrapper["observed_start"].as<bool>() && rig.c.startup_attempts==0){
      int positions[]={2055,949,3151,3097,2531,2494};
      for(int i=0;i<6;++i)rig.port.setword(roarm_control::IDS[i],56,positions[i]);
    }
    if(wrapper["startup_noise"].as<bool>() && !injected_noise){
      injected_noise=true;
      rig.run(1090);
      for(int n=0;n<700;++n)rig.port.incoming.push_back(0xff);
    }
    if(wrapper["power_mv"].is<int>()){
      int mv=wrapper["power_mv"];
      if(mv>1000&&rig.platform.mv==0)rig.on();
      rig.platform.mv=mv;rig.port.powered=mv!=0;
    }
    if(wrapper["frozen"].is<bool>())rig.port.frozen=wrapper["frozen"];
    if(wrapper["rate"].is<int>())rig.port.rate=wrapper["rate"];
    if(wrapper["moving_override"].is<int>())rig.port.moving_override=wrapper["moving_override"];
    if(wrapper["missing"].is<int>())rig.port.missing=wrapper["missing"];
    if(wrapper["health_pulse"].as<bool>() && rig.c.startup_attempts==0){
      rig.run(2200);
      rig.port.pulse=true;
      rig.port.pulse_address=56;rig.port.pulse_status=0;
      rig.port.pulse_register=62;rig.port.pulse_value=99;
      rig.run(600);
    }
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
    if(wrapper["envelope_failure"].as<bool>() && !injected_envelope){
      injected_envelope=true;rig.c.cancelStartup();
      const int origin[]={2050,2027,2065,2095,2568,2515};
      const int goal[]={2050,2059,2033,2095,2568,2515};
      const int actual[]={2050,2063,2028,2103,2568,2515};
      for(int i=0;i<6;++i)rig.port.setword(roarm_control::IDS[i],56,origin[i]);
      if(!rig.c.hold())return 6;
      for(int i=0;i<6;++i){rig.c.target[i]=goal[i];rig.port.setword(roarm_control::IDS[i],42,goal[i]);rig.port.setword(roarm_control::IDS[i],56,actual[i]);}
      rig.c.refresh();rig.c.state="fault";rig.c.paused=true;rig.c.reason="observed_envelope_exceeded";
    }
    unsigned elapsed=wrapper["elapsed_ms"]|0U;if(elapsed>30000)return 4;
    rig.run(elapsed);
    std::string request;serializeJson(wrapper["request"],request);
    StaticJsonDocument<roarm_control::RESPONSE_CAPACITY> reply;api.handle(request.c_str(),request.size(),reply);
    if(reply.overflowed())return 5;
    serializeJson(reply,std::cout);std::cout<<std::endl;
  }
}
