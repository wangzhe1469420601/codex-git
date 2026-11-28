#pragma once
#include <cstddef>
constexpr int ESP_OK=0;
struct esp_vfs_spiffs_conf_t {const char* base_path;const char* partition_label;size_t max_files;bool format_if_mount_failed;};
inline int esp_vfs_spiffs_register(const esp_vfs_spiffs_conf_t*){return -1;}
inline int esp_spiffs_info(const char*,size_t*,size_t*){return -1;}
