#pragma once
#include <cstddef>
namespace arm {
inline bool denyWholeNvsErase(bool nvs_partition,size_t offset,size_t length,size_t partition_size){
  return nvs_partition && offset==0 && length==partition_size;
}
}
