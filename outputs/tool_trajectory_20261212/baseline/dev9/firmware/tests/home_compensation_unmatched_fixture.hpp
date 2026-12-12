#pragma once
// Isolate the unchanged no-match path in original controller/HOME regressions.
namespace arm {
constexpr const char* HOME_COMPENSATION_TABLE_ID="unmatched-regression-only";
constexpr const char* HOME_COMPENSATION_TABLE_HASH="unmatched-regression-only";
constexpr const char* HOME_COMPENSATION_SAVED_HASH="636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b";
constexpr std::array<int,6> HOME_COMPENSATION_SAVED_TARGET{{2040,2040,2049,2140,2567,2514}};
constexpr std::array<HomeCompensationRule,0> HOME_COMPENSATION_RULES{};
}
