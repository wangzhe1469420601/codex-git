// SPDX-License-Identifier: GPL-3.0-or-later
// SMS/STS packet layout and registers follow the bundled Waveshare SCServo source.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace roarm_ro {
class Port {
 public:
  virtual ~Port() = default;
  virtual uint32_t now() = 0;
  virtual int read() = 0;
  virtual size_t write(const uint8_t* bytes, size_t count) = 0;
  virtual void idle() = 0;
};

struct Reply {
  bool ok = false;
  uint8_t status = 0;
  uint8_t data[32] = {};
  const char* error = "not_read";
};

class ReadOnlyBus {
 public:
  explicit ReadOnlyBus(Port& port) : port_(port) {}
  uint32_t transactions = 0;
  uint32_t now() { return port_.now(); }
  Reply ping(int id) { return transact(id, 1, 0, 0); }
  Reply read(int id, uint8_t address, uint8_t count) {
    if (count == 0 || count > 32 || unsigned(address) + count > 256)
      return failure("invalid_read_range");
    return transact(id, 2, address, count);
  }

 private:
  Port& port_;
  static Reply failure(const char* error) { Reply r; r.error = error; return r; }
  Reply transact(int id, uint8_t instruction, uint8_t address, uint8_t count) {
    if (id < 0 || id > 253) return failure("invalid_id");
    if (instruction != 1 && instruction != 2) return failure("write_forbidden");
    // A noisy/stuck bus cannot trap the main loop while draining old bytes.
    unsigned drained = 0;
    while (port_.read() >= 0) {
      if (++drained > 128) return failure("bus_not_quiet");
    }
    uint8_t tx[8] = {255, 255, uint8_t(id), 2, instruction, 0, 0, 0};
    const size_t tx_size = instruction == 1 ? 6 : 8;
    if (instruction == 2) { tx[3] = 4; tx[5] = address; tx[6] = count; }
    uint8_t sum = 0;
    for (size_t i = 2; i < tx_size - 1; ++i) sum += tx[i];
    tx[tx_size - 1] = uint8_t(~sum);
    const uint32_t start = port_.now();
    ++transactions;
    if (port_.write(tx, tx_size) != tx_size) return failure("short_write");
    // One response, a fixed total deadline, no retries and no cached sample.
    uint8_t rx[38] = {};
    unsigned used = 0, skipped = 0;
    const unsigned expected = unsigned(count) + 6;
    while (uint32_t(port_.now() - start) < 25) {
      const int ch = port_.read();
      if (ch < 0) { port_.idle(); continue; }
      if (used < 2 && ch != 255) {
        used = 0;
        if (++skipped > 16) return failure("invalid_header");
        continue;
      }
      rx[used++] = uint8_t(ch);
      if (used == 3 && rx[2] != id) return failure("response_id_mismatch");
      if (used == 4 && rx[3] != count + 2) return failure("response_length_mismatch");
      if (used == expected) {
        uint8_t checksum = 0;
        for (unsigned i = 2; i < expected; ++i) checksum += rx[i];
        if (checksum != 255) return failure("checksum_error");
        Reply result;
        result.ok = true;
        result.error = nullptr;
        result.status = rx[4];
        for (unsigned i = 0; i < count; ++i) result.data[i] = rx[5 + i];
        return result;
      }
    }
    return failure(used ? "truncated_response" : "timeout");
  }
};

inline int word(const uint8_t* p) { return int(p[0]) | (int(p[1]) << 8); }
inline int signedMagnitude(int value, unsigned bit) {
  return value & (1 << bit) ? -(value & ~(1 << bit)) : value;
}
}  // namespace roarm_ro
