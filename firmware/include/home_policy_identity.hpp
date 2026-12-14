#pragma once
// SHA256 of the startup policy name, not a measured compensation table.
namespace arm {
#ifdef EXPERIMENT_L0
constexpr const char* HOME_COMPENSATION_TABLE_ID="sync-once-paired-dev45";
constexpr const char* HOME_COMPENSATION_TABLE_HASH="480046d5f757c349afdaf3a7232473eeac8db76c381bfaeb22b03f1173b5e0c8";
#else
constexpr const char* HOME_COMPENSATION_TABLE_ID="factory-once-id13-reference-dev42";
constexpr const char* HOME_COMPENSATION_TABLE_HASH="488689e616ddd63e1511d0fb4aa3e189e0469217777b77fb7093ccc969955b65";
#endif
}
