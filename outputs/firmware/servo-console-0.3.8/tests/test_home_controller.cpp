// Command-level unit checks using recorded register responses, no device access.
#include <cassert>
#include <cstdio>
#include "register_transport_fixture.h"
#include "controller.h"
using namespace roarm_control;
void initialize(FakePort& port){
  int positions[6]={2066,2272,1813,2441,2518,3019};
  for(int i=0;i<6;++i){int id=IDS[i];port.setword(id,56,positions[i]);port.setword(id,42,positions[i]);port.regs[id][40]=0;}
}
void begin(Controller& c){
  assert(c.hold());int expected[6];for(int i=0;i<6;++i)expected[i]=c.samples[i].position;
  assert(c.beginHome(expected));
}
class TransientGoalPort:public FakePort {
  uint32_t clear_at=0;
 public:
  size_t write(const uint8_t* packet,size_t count)override{
    size_t written=FakePort::write(packet,count);
    if(packet[4]==0x83&&packet[5]==41){
      regs[12][66]=regs[13][66]=1;clear_at=clock+100;
    }
    return written;
  }
  void idle()override{
    FakePort::idle();
    if(clear_at&&clock>=clear_at){regs[12][66]=regs[13][66]=0;clear_at=0;}
  }
};
int main(){
  {
    TransientGoalPort p;initialize(p);
    for(int i=0;i<6;++i)p.regs[IDS[i]][40]=1;
    ControlBus bus(p);Controller c(bus);
    assert(c.hold()); // Already-enabled servos may report moving just after a goal write.
    assert(c.is("ready")&&bus.writes==2);
  }
  {
    FakePort p;initialize(p);ControlBus bus(p);Controller c(bus);begin(c);
    size_t first_packet=p.packets.size();
    assert(!c.move(3,1,20,c.samples[4].position));
    for(int n=0;n<2000&&c.home_active;++n){p.clock+=100;c.homeHeartbeat();c.tick();}
    assert(!c.home_active&&c.is("ready"));assert(c.home.segments<=120);
    assert(p.word(11,42)==2048&&p.word(12,42)==2048&&p.word(14,42)==2048);
    assert(p.word(13,42)==2037&&p.word(15,42)==2518&&p.word(1,42)==3019);
    for(size_t k=first_packet;k<p.packets.size();++k){const auto& packet=p.packets[k];
      if(packet[4]!=0x83)continue;
      assert(packet[5]==41); // No torque release or re-enable during home.
      for(size_t i=7;i+packet[6]<packet.size()-1;i+=packet[6]+1)assert(packet[i]!=15&&packet[i]!=1);
    }
    for(int i=0;i<6;++i)assert(p.regs[IDS[i]][40]==1);
  }
  {
    FakePort p;initialize(p);ControlBus bus(p);Controller c(bus);begin(c);
    auto before=bus.writes;p.clock+=2100;c.tick();
    assert(!c.home_active&&c.is("fault")&&c.paused&&bus.writes==before);
  }
  {
    FakePort p;initialize(p);ControlBus bus(p);Controller c(bus);begin(c);
    p.stall=true;p.clock+=500;c.homeHeartbeat();c.tick();auto before=bus.writes;
    for(int n=0;n<100&&c.home_active;++n){p.clock+=100;c.homeHeartbeat();c.tick();}
    assert(c.is("fault")&&!c.home_active&&bus.writes==before);
  }
  std::puts("Home command tests passed: fixed targets, unchanged tool goals, watchdog, no failed-step retry");
}
