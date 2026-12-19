#pragma once

#include <array>
#include <cstdint>
#include <numeric>

namespace anakin::env {
inline bool valid_remote_packet(const std::array<uint8_t, 40>& bytes) {
  if (bytes[0] == 0xfe && bytes[1] == 0xef) return true;
  if (bytes[0] != 0x55 || bytes[1] != 0x51) return false;
  // Observed G1 55 51 frames carry the sum of bytes 2..37 in big-endian order.
  const auto checksum = std::accumulate(bytes.begin() + 2, bytes.begin() + 38, 0);
  return checksum == (bytes[38] << 8 | bytes[39]);
}
}  // namespace anakin::env
