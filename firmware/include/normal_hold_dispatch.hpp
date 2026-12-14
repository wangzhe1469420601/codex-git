#pragma once
#include "protocol.hpp"

namespace arm {
// Shared by the production UART dispatcher and native tests. A sampler can
// observe once, but can never retry a stop or submit another motion request.
template<class Sampler,class Clock>
void processWithNormalHoldObservation(JsonDocument& request,JsonDocument& reply,
    Controller& controller,Protocol& protocol,Sampler sample,Clock clock){
  Frame observation;bool failed=false;
  if(protocol.normalHoldObservationAllowed(request,clock())){
    observation=sample();
    const uint32_t now=clock();
    bool readable=observation.duration<=140;
    for(const auto& servo:observation.samples)
      readable=readable && servo.valid && elapsed(now,servo.at)<=FRESH_MS &&
               servo.position>=0 && servo.position<=4095;
    if(readable){
      // This is an observation for a pending STOP, never another opportunity
      // to run the active motion controller or issue a terminal drive trim.
      if(!controller.observeForStop(observation,now).ok)failed=true;
    }else{
      failed=true;
      controller.frame.number=observation.number;
      for(size_t i=0;i<N;++i){
        const auto& servo=observation.samples[i];
        if(servo.valid && elapsed(now,servo.at)<=FRESH_MS && !servo.torque)
          controller.frame.samples[i].torque=false;
      }
    }
  }
  protocol.process(request,reply,clock());
  if(failed && reply["ok"].template as<bool>()){
    controller.feedback(observation,clock());
    protocol.reject(reply,"stop_feedback_unverified",clock(),request["seq"]|0u);
  }
}
}
