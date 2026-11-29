#pragma once
#include "control_bus.h"

namespace roarm_control {
// Waveshare c6ccc5bd commands shoulder 1023..3071 and elbow 512..3071.
// Extend only the three sides observed on this calibrated six-servo arm.
constexpr const char* JOINT_LIMITS_PROFILE="roarm-observed-20261129-v1";
constexpr int MANUAL_LOW[COUNT]={0,949,1023,512,700,2047};
constexpr int MANUAL_HIGH[COUNT]={4095,3071,3151,3097,3396,3150};
}
