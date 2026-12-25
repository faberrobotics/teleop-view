// The packets between the robot and the headset (little endian). Change them as you like; both ends are yours.
#pragma once
#include <cstring>
#include "types.h"

#pragma pack(push, 1)
enum PktType : uint8_t { kVideo = 1, kState = 2, kStereo = 3, kKeyRequest = 16 };
struct PktHeader {
  uint8_t type = 0, key = 0;
  uint16_t part = 0, parts = 1;
  uint32_t seq = 0;
  int64_t us = 0;            // the frame's trigger, or the robot state's host stamp
  float yaw = 0, pitch = 0;  // the robot's neck for this frame
};
#pragma pack(pop)
constexpr size_t kPayload = kMtu - sizeof(PktHeader);

inline Bytes packet(const PktHeader& h, const uint8_t* d, size_t n) {
  Bytes b(sizeof h + n);
  std::memcpy(b.data(), &h, sizeof h);
  if (n) std::memcpy(b.data() + sizeof h, d, n);
  return b;
}
