#pragma once
#include <cstdint>
inline uint32_t esp_random(){return 1234;}
constexpr int ESP_RST_POWERON=1;
inline int esp_reset_reason(){return ESP_RST_POWERON;}
