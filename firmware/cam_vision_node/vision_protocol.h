#pragma once
#include <Arduino.h>

// Shared by the ESP32-CAM sketch and the S3 receiver. Both must be flashed with this version.
static const uint8_t VISION_START        = 0xA5;
static const uint8_t VISION_FLAG_TRACKED = 0x01;
static const uint8_t VISION_FLAG_LOCKED  = 0x02;
static const uint8_t VISION_FLAG_GEO     = 0x04;   // ratio/distMm/errors come from the calibrated geometry

typedef struct __attribute__((packed)) {
  uint8_t  start;
  uint8_t  seq;
  uint8_t  flags;
  int16_t  errX;     // pixels, target minus gripper-mouth reference point (right = +)
  int16_t  errY;     // pixels (below = +)
  uint16_t area10;   // target area, percent of the frame x 10
  uint16_t ratio;    // target size as % of its size at the stop distance (100 = arrived)
  uint16_t distMm;   // lens-to-target distance in mm (0 = unknown / not calibrated)
  uint8_t  crc;
} VisionPacket;

inline uint8_t visionCrc(const VisionPacket &p) {
  const uint8_t *b = (const uint8_t *)&p;
  uint8_t crc = 0;
  for (size_t i = 0; i < sizeof(VisionPacket) - 1; i++) {
    crc ^= b[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}
