#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <string>

namespace arm {
class SerialPipeline {
  // Keep the wire order even if a stop arrives behind two long replies.
  std::array<std::string,3> replies;
  std::string input;
  size_t head=0,pending=0,sent=0;
  uint32_t since=0;
  bool overflow=false;
public:
  template<class Port>
  bool saturated(Port& port) const {return pending==replies.size() && port.available();}
  bool idle() const {return !pending && input.empty() && !overflow;}
  template<class Port,class Dispatch>
  void poll(Port& port,uint32_t now,Dispatch dispatch){
    if(pending){
      auto& output=replies[head];
      const int room=port.availableForWrite();
      if(room>0)sent+=port.write(reinterpret_cast<const uint8_t*>(output.data()+sent),
                                  std::min<size_t>(room,output.size()-sent));
      if(sent==output.size()){
        output.clear();
        sent=0;
        head=(head+1)%replies.size();
        --pending;
      }
    }
    if(pending==replies.size())return;
    bool complete=false;
    for(int count=0;count<64 && port.available();++count){
      const char ch=port.read();
      if(ch=='\n'){complete=true;break;}
      if(ch=='\r')continue;
      if(input.empty())since=now;
      if(input.size()<1024)input.push_back(ch);else overflow=true;
    }
    if(!complete && (input.empty() || now-since<=1500))return;
    auto& output=replies[(head+pending)%replies.size()];
    dispatch(input,!complete?"command_timeout":overflow?"command_too_large":nullptr,output);
    output.push_back('\n');
    ++pending;
    input.clear();
    overflow=false;
  }
};
}
