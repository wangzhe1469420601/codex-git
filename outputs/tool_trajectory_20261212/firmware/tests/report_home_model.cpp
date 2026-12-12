// Explicitly synthetic comparison using the same independent biased plant.
#include "test_home_feedback_fixture.hpp"
#include <iomanip>
int main(){
  PrecisionRig rig;rig.displacedHome();rig.bias.fill(25);
  const uint32_t started=rig.now;
#ifdef HOME_RED_BASELINE
  REQUIRE(rig.controller.home({true,true,true,true},rig.now).ok);
  const char* stage="before";
#else
  REQUIRE(rig.controller.homeFeedback({true,true,true,true},rig.now).ok);
  const char* stage="after";
#endif
  for(int n=0;n<240 && !rig.controller.reached && !rig.controller.faultActive();++n)rig.feed(1,true);
  const uint32_t settled=rig.now-started;
  const auto positions=rig.controller.faultActive()?rig.controller.fault.positions:[&](){
    std::array<int,N> result{};for(size_t i=0;i<N;++i)result[i]=rig.frame.samples[i].position;return result;}();
  if(rig.controller.reached){
    const auto writes=rig.bus.writes.size();rig.feed(40,true);REQUIRE(rig.bus.writes.size()==writes);
    for(size_t i=0;i<N;++i)REQUIRE(std::abs(rig.frame.samples[i].position-HOME[i])<=8);
  }
  std::cout<<"evidence_kind,stage,firmware,id,target,actual,residual_ticks,residual_deg,elapsed_ms,reached,hold_ms,external_sway\n";
  for(size_t i=0;i<N;++i){const int residual=positions[i]-HOME[i];
    std::cout<<"synthetic,"<<stage<<','<<VERSION<<','<<int(IDS[i])<<','<<HOME[i]<<','<<positions[i]<<','<<residual<<','
             <<std::fixed<<std::setprecision(8)<<residual*360.0/4096<<','<<settled<<','
             <<(rig.controller.reached?"true":"false")<<','<<(rig.controller.reached?2000:0)<<",not_measured\n";
  }
  return 0;
}
