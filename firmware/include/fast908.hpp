#pragma once
#include "protocol.hpp"

// Apply after Protocol::process, before queueReply. Never change controller state.
inline void fast908(JsonDocument& request, JsonDocument& reply) {
  static JsonDocument prior;
  static uint32_t previous = 0;
  const char* op = request["op"] | "";
  const bool eligible = !strcmp(op,"status") || !strcmp(op,"heartbeat") ||
                        !strcmp(op,"trajectory_begin") || !strcmp(op,"trajectory_append");
  const char* kind = reply["status_delta"].is<JsonObject>() ? "status_delta" : "status";
  JsonObject now = reply[kind].as<JsonObject>();
  uint32_t seq = reply["seq"] | 0u;
  if (!eligible || !request["fast908"].is<bool>() || !request["fast908"].as<bool>() ||
      !reply["ok"].as<bool>() || now.isNull() || now["fault_active"].as<bool>() ||
      !now["feedback_valid"].as<bool>()) {
    previous = 0;
    prior.clear();
    return;
  }
  if (previous && previous+1 == seq && prior["session_id"] == now["session_id"]) {
    JsonDocument diff;
    diff["base"] = previous;
    diff["kind"] = kind;
    auto changed = diff["set"].to<JsonObject>();
    auto removed = diff["remove"].to<JsonArray>();
    for (JsonPairConst field : prior.as<JsonObjectConst>())
      if (!now[field.key().c_str()].is<JsonVariantConst>()) removed.add(std::string(field.key().c_str()));
    for (JsonPair field : now) {
      const char* key = field.key().c_str();
      if (!strcmp(key,"samples") || !strcmp(key,"session_id") ||
          !prior[key].is<JsonVariantConst>() || prior[key] != field.value())
        changed[std::string(key)].set(field.value());
    }
    if (!diff.overflowed()) {
      prior.set(now);
      if (!prior.overflowed()) {
        std::string bytes;
        serializeJson(diff, bytes);
        uint32_t hash = 2166136261u;
        for (unsigned char byte : bytes) hash = (hash ^ byte) * 16777619u;
        reply["fast908_hash"] = hash;
        reply["fast908"].set(diff);
        reply.remove(kind);
        previous = seq;
        return;
      }
    }
  }
  prior.set(now);
  previous = prior.overflowed() ? 0 : seq;
}
