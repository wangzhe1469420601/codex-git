// Compare the actual packets from startup, manual press and release with the
// unmodified Waveshare-distributed SCServo implementation and a RAM serial sink.
#include <cassert>
#include <cstdio>
#include "startup_fixture.h"
#include "SMS_STS.h"
using namespace roarm_control;
static void compare(StartupRig& rig,const std::vector<u8>& ids,
                    const std::vector<s16>& positions,int speed){
  SMS_STS sdk;
  FakeSerial sink;
  sdk.pSerial=&sink;
  auto id=ids;auto goals=positions;
  std::vector<u16> speeds(id.size(),speed);
  std::vector<u8> acc(id.size(),5);
  sdk.SyncWritePosEx(id.data(),id.size(),goals.data(),speeds.data(),acc.data());
  for(auto p=rig.port.packets.rbegin();p!=rig.port.packets.rend();++p){
    if((*p)[4]==0x83 && (*p)[5]==41){assert(*p==sink.sent);return;}
  }
  assert(false);
}
int main(){
  StartupRig r;r.run(15000);assert(r.c.is("ready"));
  compare(r,{11,12,13,14,15,1},{2044,2009,2087,2080,2562,2522},80);
  int current[COUNT];
  for(int i=0;i<COUNT;++i)current[i]=r.port.word(IDS[i],56);
  assert(r.c.enableManualRange(current));
  for(int axis=0;axis<5;++axis)for(int sign:{-1,1}){
    const int index=axis==0?0:axis==1?1:axis+1;
    const int raw_sign=axis==0?-sign:sign;
    int low,high;r.c.manualBounds(index,low,high);
    const int start=r.port.word(IDS[index],56);
    std::vector<u8> ids={u8(IDS[index])};
    std::vector<s16> goals={s16(raw_sign>0?high:low)};
    if(axis==1){
      const int peer=r.port.word(13,56);
      int pl,ph;r.c.manualBounds(2,pl,ph);
      int distance=std::min(abs(goals[0]-start),raw_sign>0?peer-pl:ph-peer);
      goals[0]=start+raw_sign*distance;ids.push_back(13);goals.push_back(peer-raw_sign*distance);
    }
    const unsigned writes=r.bus.writes;
    assert(r.c.startContinuous(axis,sign,60,start));compare(r,ids,goals,60);
    r.run(200);assert(r.c.continuousHeartbeat());assert(r.bus.writes==writes+1);
    for(size_t i=0;i<ids.size();++i)goals[i]=r.port.word(ids[i],56);
    assert(r.c.stopContinuous());compare(r,ids,goals,20);assert(r.bus.writes==writes+2);
    r.run(200); // Observe the preceding measured hold before the next press.
  }
  puts("PASS: 21 actual packets equal SCServo SyncWritePosEx bytes (startup, 10 presses and 10 measured holds)");
}
