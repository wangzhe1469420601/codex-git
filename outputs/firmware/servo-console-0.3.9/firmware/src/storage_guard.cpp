// SPDX-License-Identifier: GPL-3.0-or-later
#include <esp_err.h>
#include <esp_partition.h>

// Arduino's normal initArduino() may erase an incompatible/newer NVS store.
// This diagnostic uses no NVS, Wi-Fi or filesystem: skip NVS initialization.
extern "C" esp_err_t __wrap_nvs_flash_init() {
  return ESP_OK;
}

// Also deny partition mutations from any accidentally retained library path.
extern "C" esp_err_t __wrap_esp_partition_erase_range(
    const esp_partition_t*, size_t, size_t) {
  return ESP_ERR_NOT_SUPPORTED;
}
extern "C" esp_err_t __wrap_esp_partition_write(
    const esp_partition_t*, size_t, const void*, size_t) {
  return ESP_ERR_NOT_SUPPORTED;
}
