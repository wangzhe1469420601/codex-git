#include <cstdio>
#include <cassert>
#include "health_snapshot_fixture.h"
#include "control_api.h"
using namespace roarm_control;

int main(){
  HealthPulsePort port; ControlBus bus(port); Controller controller(bus); FakeStartup platform;
  controller.configureStartup(platform);
  auto run=[&](unsigned ms){for(unsigned i=0;i<ms;i+=10){port.advance(10);controller.tick();}};
  run(2300);assert(controller.startup_active && controller.startup_target_writes==1);
  port.pulse=true;run(600);
  assert(!port.pulse && controller.is("fault") && controller.startup_stop_verified);
  DiagnosticDisplay display;Api api(controller,UINT32_MAX,&display);
  StaticJsonDocument<RESPONSE_CAPACITY> reply;
  const char* request="{\"T\":520,\"req\":1}";
  api.handle(request,strlen(request),reply);
  auto diag=reply["startup_diagnostic"];
  auto captured=diag["fault_sample"];
  std::printf("cause=%s id=%d post_stop_flags=%d field=%s original_flags=%d original_status_read=%d\n",
    controller.startup_failure,diag["axis_id"].as<int>(),controller.samples[2].flags,
    diag["health_check"]|"missing",captured["status_error_bits"]|-1,captured["first_status_read_address"]|-1);
  assert(diag["axis_id"]==13 && controller.samples[2].flags==0);
  assert(diag["health_check"]=="status_error_bits" && captured["status_error_bits"]==32);
  assert(captured["first_status_read_address"]==40 && captured["first_status_bits"]==32);
  const char* fields[]={"id","sample_ms","position_ticks","goal_ticks","speed_steps_s","moving_raw",
    "goal_speed_ticks_s","acceleration_raw","status_error_bits","mode_raw","voltage_decivolts",
    "temperature_c","torque_enabled_raw","torque_limit_raw","min_ticks","max_ticks",
    "load_raw_signed","current_raw_signed"};
  for(auto field:fields)assert(captured.containsKey(field));
  assert(captured["id"]==13 && captured["goal_ticks"]==2087 && captured["goal_speed_ticks_s"]==80);
  std::string original;serializeJson(captured,original);
  controller.token=UINT32_MAX;
  for(auto request:{"{\"T\":510,\"req\":2147483647}","{\"T\":520,\"req\":2147483647}"}){
    api.handle(request,strlen(request),reply);assert(!reply.overflowed());
    assert(reply["servos"].size()==6 && reply["startup_home_profile"]["ids"].size()==6);
    assert(measureJson(reply)+2<8192);
    StaticJsonDocument<6144> previous;
    api.handle(request,strlen(request),previous);
    std::printf("T=%d pool=%u/%u wire_with_crlf=%u previous_6144_overflow=%d\n",
        reply["T"].as<int>(),unsigned(reply.memoryUsage()),unsigned(reply.capacity()),
        unsigned(measureJson(reply)+2),previous.overflowed());
  }
  int expected[COUNT];
  for(int i=0;i<COUNT;++i)expected[i]=controller.samples[i].position;
  assert(controller.recoverManualHold(expected));
  api.handle(request,strlen(request),reply);
  std::string after;serializeJson(reply["startup_diagnostic"]["fault_sample"],after);
  assert(after==original);
  const char* compact="{\"T\":520,\"req\":2147483647,\"servo_rows_v1\":true}";
  StaticJsonDocument<RESPONSE_CAPACITY> rows;
  api.handle(compact,strlen(compact),rows);
  assert(!rows.overflowed() && rows["servo_rows_v1"].size()==COUNT);
  assert(!rows.containsKey("servos"));
  for(int i=0;i<COUNT;++i){
    assert(rows["servo_rows_v1"][i].size()==19);
    int j=0;
    for(JsonPair pair:reply["servos"][i].as<JsonObject>()){
      assert(pair.value()==rows["servo_rows_v1"][i][j++]);
    }
  }
  auto fault_row=rows["startup_diagnostic"]["fault_sample_row_v1"];
  assert(fault_row.size()==20);
  int fault_index=0;
  for(JsonPair pair:reply["startup_diagnostic"]["fault_sample"].as<JsonObject>())
    assert(pair.value()==fault_row[fault_index++]);
  std::printf("compact recovered T5201 pool=%u wire_with_crlf=%u wire_ms=%.2f\n",
    unsigned(rows.memoryUsage()),unsigned(measureJson(rows)+2),(measureJson(rows)+2)*10000.0/115200);
  assert(measureJson(rows)+2<=2800);
  // Worst-width valid live values and raw fault values for wire-size accounting.
  port.clock=UINT32_MAX-1000;
  controller.failure_sample.at=UINT32_MAX;
  controller.failure_sample.position=-32767;controller.failure_sample.goal=-32767;
  controller.failure_sample.speed=-32767;controller.failure_sample.current=-32767;
  controller.failure_sample.load=-1023;controller.failure_sample.voltage=255;
  controller.failure_sample.temperature=255;controller.failure_sample.flags=255;
  controller.failure_sample.mode=255;controller.failure_sample.torque=255;
  controller.failure_sample.goal_speed=65535;controller.failure_sample.torque_limit=65535;
  controller.failure_sample.max_position=65535;controller.failure_sample.acceleration=255;
  controller.failure_motion_ms=240000;controller.failure_axis_age_ms=240000;
  controller.failure_group_age_ms=240000;
  for(int i=0;i<COUNT;++i){
    controller.samples[i].at=UINT32_MAX;
    controller.samples[i].load=-1023;controller.samples[i].current=-32767;
    controller.samples[i].speed=-100;
  }
  rows.clear();rows["T"]=5311;rows["req"]=2147483647;rows["session"]=UINT32_MAX;rows["ok"]=true;
  api.status(rows,true);
  assert(!rows.overflowed());
  std::printf("wide compact manual pool=%u wire_with_crlf=%u start_ms_with_100ms_processing=%.2f\n",
    unsigned(rows.memoryUsage()),unsigned(measureJson(rows)+2),(measureJson(rows)+192)*10000.0/115200+100);
  assert((measureJson(rows)+192)*10000.0/115200+100<400);
  // All optional invalid manual bounds fields must also fit the shared pool.
  for(int i=0;i<COUNT;++i)controller.samples[i].max_position=0;
  const char* handshake="{\"T\":510,\"req\":2147483647}";
  api.handle(handshake,strlen(handshake),reply);
  assert(!reply.overflowed() && reply["servos"].size()==COUNT);
  std::printf("invalid bounds T5101 pool=%u wire_with_crlf=%u slot=%u\n",
    unsigned(reply.memoryUsage()),unsigned(measureJson(reply)+2),unsigned(JSON_OBJECT_SIZE(1)));
  platform.mv=0;port.powered=false;run(1500);
  platform.mv=12000;port.powered=true;
  for(auto id:IDS){port.regs[id][40]=0;port.setword(id,42,0);}
  run(2500);
  assert(controller.startup_attempts==2 && !controller.failure_sample_valid && !controller.failure_health_check);
  StartupRig missing;missing.run(2300);missing.port.missing=13;missing.run(400);missing.port.missing=-1;
  Api unverified(missing.c,44);unverified.handle(request,strlen(request),reply);
  assert(missing.c.valid && reply["startup_diagnostic"]["axis_id"]==13);
  assert(reply["startup_diagnostic"].containsKey("fault_sample") && reply["startup_diagnostic"]["fault_sample"].isNull());
  assert(reply["startup_diagnostic"]["health_check"].isNull());
}
