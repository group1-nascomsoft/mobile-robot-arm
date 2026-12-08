#pragma once
/*
  vision_protocol.h  -  packet sent by the ESP32-CAM to the ESP32-S3 over UART.

  KEEP THIS FILE IDENTICAL in every sketch folder that uses it
  (cam_vision_node and the S3 receiver). Change it in one place, copy it to the other.

  Sign convention (image coordinates, after any flip/mirror set in the camera sketch):
    errX > 0  : target is to the RIGHT of the grasp point    errX < 0 : to the LEFT
    errY > 0  : target is BELOW the grasp point              errY < 0 : ABOVE
  Both are in pixels of the camera frame (320x240 by default).

  One packet is sent per processed camera frame, even when no target is visible,
  so the receiver can treat "no packets" as "camera offline" and
  "packets with the tracked flag clear" as "camera fine, no target".
*/
#include <stdint.h>
#include <stddef.h>

#define VISION_START          0xAA
#define VISION_FLAG_TRACKED   0x01   // a red target is being tracked
#define VISION_FLAG_LOCKED    0x02   // centered on the grasp point at the right size, held for several frames

typedef struct __attribute__((packed)) {
  uint8_t  start;    // always VISION_START
  uint8_t  seq;      // counts up and wraps at 255, so repeated or stale packets are visible
  uint8_t  flags;    // VISION_FLAG_* bits
  int16_t  errX;     // pixels from the grasp point, see above
  int16_t  errY;     // pixels from the grasp point, see above
  uint16_t area10;   // target area as percent of the frame, times 10 (123 = 12.3 %)
  uint8_t  crc;      // XOR of all the bytes before this one
} VisionPacket;      // 10 bytes

static inline uint8_t visionCrc(const VisionPacket &p) {
  const uint8_t *b = (const uint8_t *)&p;
  uint8_t c = 0;
  for (size_t i = 0; i < sizeof(VisionPacket) - 1; i++) c ^= b[i];
  return c;
}