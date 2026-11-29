// Field regression. All bus packets and responses exist only in process memory.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <iostream>
#include "startup_fixture.h"
#include "SMS_STS.h"
// The SDK needs its Arduino serial declarations, while the protocol test uses
// ArduinoJson's native std::string adapter.
#undef ARDUINO
#include "control_api.h"

using namespace roarm_control;
constexpr int held[COUNT] = {2160,2341,1743,2010,2531,2494};
constexpr int observed[COUNT] = {2160,2350,1737,2020,2531,2494};
constexpr int saved[COUNT] = {2044,2009,2087,2080,2562,2522};

void positions(StartupRig& r, const int p[COUNT]) {
    for (int i=0; i<COUNT; ++i) r.port.setword(IDS[i],56,p[i]);
}

std::vector<uint8_t> referencePacket() {
    SMS_STS reference;
    FakeSerial sink;
    reference.pSerial = &sink;
    u8 ids[COUNT], acceleration[COUNT];
    s16 goals[COUNT];
    u16 speed[COUNT];
    for (int i=0; i<COUNT; ++i) {
        ids[i]=IDS[i]; goals[i]=saved[i]; speed[i]=80; acceleration[i]=5;
    }
    reference.SyncWritePosEx(ids,COUNT,goals,speed,acceleration);
    return sink.sent;
}

void verifyArrival(StartupRig& r) {
    assert(!std::strcmp(r.c.startup_phase,"complete") && r.c.is("ready"));
    assert(r.c.startup_target_writes==1 && r.c.startup_stop_writes==0);
    for (int i=0; i<COUNT; ++i) {
        assert(r.port.word(IDS[i],42)==saved[i]);
        assert(std::abs(r.port.word(IDS[i],56)-saved[i])<=8);
        assert(r.port.regs[IDS[i]][40]==1 && r.port.regs[IDS[i]][66]==0);
    }
    const auto packet=referencePacket();
    assert(std::count(r.port.packets.begin(),r.port.packets.end(),packet)==1);
}

bool send(Api& api, Controller& c, int command, const char* confirmation,
          const int expected[COUNT], unsigned request_id=0) {
    StaticJsonDocument<768> request;
    request["T"]=command; request["req"]=1; request["session"]=123; request["token"]=c.token;
    request["confirm"]=confirmation;
    if(request_id) request["request_id"]=request_id;
    auto expected_array=request.createNestedArray("expected");
    for(int i=0; i<COUNT; ++i) expected_array.add(expected[i]);
    std::string line;
    serializeJson(request,line);
    StaticJsonDocument<RESPONSE_CAPACITY> reply;
    api.handle(line.c_str(),line.size(),reply);
    assert(!reply.overflowed());
    return reply["ok"].as<bool>();
}

void normalPowerUp() {
    StartupRig r;
    positions(r,observed);
    r.run(15000);
    verifyArrival(r);
    auto writes=r.bus.writes;
    int now[COUNT];
    for(int i=0; i<COUNT; ++i) now[i]=r.port.word(IDS[i],56);
    assert(r.c.enableManualRange(now) && r.c.disableManualRange());
    for(int i=0; i<3; ++i) {
        Api reopened(r.c,100+i);
        StaticJsonDocument<RESPONSE_CAPACITY> reply;
        const char line[]="{\"T\":510,\"req\":1}";
        reopened.handle(line,sizeof(line)-1,reply);
        assert(reply["ok"].as<bool>());
        r.run(2000);
    }
    assert(r.bus.writes==writes);
    verifyArrival(r);
    std::puts("PASS power-up once from measured pose; manual session and three handshakes do not reissue target");
}

void reproduceHoldFault(StartupRig& r) {
    positions(r,held);
    // Simulate a pre-motion startup acquisition failure; use the production hold
    // and tick functions to produce the later field fault without setting state.
    r.port.missing=11;
    r.run(2200);
    assert(r.c.is("fault") && r.bus.writes==0);
    r.port.missing=-1;
    assert(r.c.hold());
    r.port.frozen=true;
    positions(r,observed);
    r.run(600);
    assert(!std::strcmp(r.c.reason,"position_changed_while_holding"));
}

void explicitReturnWhilePowered() {
    StartupRig r;
    Api api(r.c,123);
    reproduceHoldFault(r);
    unsigned before=r.bus.writes;
    assert(!send(api,r.c,546,"saved_pose_path_clear",observed,1));
    assert(r.bus.writes==before);
    assert(send(api,r.c,542,"hold_current_after_manual_fault",observed));
    assert(r.bus.writes==before+1);
    r.port.frozen=false;
    before=r.bus.writes;
    assert(send(api,r.c,546,"saved_pose_path_clear",observed,1));
    r.run(15000);
    verifyArrival(r);
    assert(r.bus.writes==before+1);
    assert(!send(api,r.c,546,"saved_pose_path_clear",observed,1));
    r.run(2000);
    assert(r.bus.writes==before+1);
    std::puts("PASS actual 9/10-tick hold deviation; explicit takeover then one SCServo-identical full goal, no torque toggle or duplicate");
}

void serve(bool field_fault) {
    StartupRig r;
    Api api(r.c,123);
    if(field_fault) reproduceHoldFault(r);
    else positions(r,observed);
    std::string line;
    while(std::getline(std::cin,line)) {
        // Advance a bounded virtual interval per desktop request.
        r.run(200);
        StaticJsonDocument<RESPONSE_CAPACITY> reply;
        api.handle(line.c_str(),line.size(),reply);
        assert(!reply.overflowed());
        if (r.c.is("ready") || r.c.startup_active) r.port.frozen=false;
        serializeJson(reply,std::cout);
        std::cout << std::endl;
    }
}

int main(int argc,char** argv) {
    if(argc==2 && (!std::strcmp(argv[1],"--serve-field-fault") || !std::strcmp(argv[1],"--serve-power-up"))) {
        serve(!std::strcmp(argv[1],"--serve-field-fault"));
        return 0;
    }
    normalPowerUp();
    explicitReturnWhilePowered();
}
