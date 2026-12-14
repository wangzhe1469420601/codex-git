"""Reject any framework startup path that would erase unrelated NVS.

This project supplies a non-destructive wrapper for nvs_flash_erase rather than
patching the globally installed Arduino framework. Link wrapping applies to
framework startup too. Only our dedicated namespace/key is ever written.
"""
Import("env")
env.Append(LINKFLAGS=["-Wl,--wrap=nvs_flash_erase", "-Wl,--wrap=nvs_flash_erase_partition", "-Wl,--wrap=esp_partition_erase_range"])
