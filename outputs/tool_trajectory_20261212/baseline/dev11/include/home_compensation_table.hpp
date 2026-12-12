#pragma once
// Generated from root-frozen HOME measurements. Preserve saved HOME identity.
namespace arm {
constexpr const char* HOME_COMPENSATION_TABLE_ID="home-self-weight-20261210-v2";
constexpr const char* HOME_COMPENSATION_TABLE_HASH="fedc2427c537564b3628e76baeb49c36120a19031cdd014b6226d19bf0a384d1";
constexpr const char* HOME_COMPENSATION_SAVED_HASH="636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b";
constexpr std::array<int,6> HOME_COMPENSATION_SAVED_TARGET{{2040,2040,2049,2140,2567,2514}};
constexpr std::array<HomeCompensationRule,4> HOME_COMPENSATION_RULES{{
{"home-near-measured-v1","31a4405e2d8a7730a94ff5b621e5edcba9e08dc3c5ef5b81ededb340b75d5a7a",{{{2032,2039},{2038,2047},{2047,2056},{2176,2184},{2569,2575},{2506,2511}}},{{0,0,0,-1,0,0}},{{0,0,0,-24,0,0}}},
{"home-high-measured-v1","57a737eafb1e84e2cfa940c8cc32d66992fea23e4cefad5ac4c5d0ecf58fa1e9",{{{2032,2039},{2294,2302},{1790,1798},{2174,2183},{2569,2575},{2506,2511}}},{{0,-1,1,-1,0,0}},{{0,-14,14,-20,0,0}}},
{"home-near-rest-candidate-v1","08b765be3ff1b8a496213d36bd0322e4f261d6931b2905fb4823dd3f6a049048",{{{2032,2048},{2032,2048},{2041,2057},{2132,2148},{2559,2575},{2506,2522}}},{{0,0,0,0,0,0}},{{0,0,0,-24,0,0}}},
{"home-startup-direction-generalization-v1","3d1b8ddc3edb3ab53b9edcf99b0b5aa0250a46281a46069cec09f133c3159633",{{{2032,2048},{2049,3071},{1023,2040},{2149,3097},{700,2558},{2047,2505}}},{{0,-1,1,-1,1,1}},{{0,-14,13,-20,0,0}}}
}};
}
