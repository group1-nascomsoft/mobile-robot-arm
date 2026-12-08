/*
  s3_vision_rx_test.ino  -  ESP32-S3: prints what the camera node sends over UART.
  Use it to check the link BEFORE touching the main receiver sketch.

  Wiring:  CAM GPIO 14 (TX)  ->  S3 VISION_RX_PIN     and a common GND.
  Open the Serial Monitor (115200) on the S3's USB port.

  vision_protocol.h must be in this folder and identical to the one in cam_vision_node.
*/
#include <Arduino.h>
#include "vision_protocol.h"

#define VISION_RX_PIN  18       // free on the N16R8 (not PSRAM, not USB). Reserve GPIO 17 too:
#define VISION_TX_PIN  17       // UART1 needs a TX pin named, but nothing is connected to it.
#define VISION_TIMEOUT_MS 300   // no valid packet for this long = camera offline

uint32_t lastRx = 0, goodCount = 0, badCount = 0;
uint8_t lastSeq = 0;
bool haveSeq = false;

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, VISION_RX_PIN, VISION_TX_PIN);
  Serial.println("S3 vision link test: waiting for the camera node...");
}

void loop() {
  static uint8_t buf[sizeof(VisionPacket)];
  static size_t idx = 0;

  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (idx == 0 && b != VISION_START) continue;       // wait for the start byte
    buf[idx++] = b;

    if (idx == sizeof(buf)) {                          // a full packet has arrived
      VisionPacket p;
      memcpy(&p, buf, sizeof(p));
      idx = 0;

      if (visionCrc(p) != p.crc) {                     // damaged packet: count it and resync on the next start byte
        badCount++;
        continue;
      }
      goodCount++;
      lastRx = millis();
      uint8_t missed = haveSeq ? (uint8_t)(p.seq - lastSeq - 1) : 0;   // packets lost since the last good one
      lastSeq = p.seq;
      haveSeq = true;

      static uint32_t lastPrint = 0;
      if (millis() - lastPrint > 250) {                // print about 4 times a second
        lastPrint = millis();
        Serial.printf("seq=%3u missed=%u | %s %s | errX=%4d errY=%4d | area=%.1f%% | good=%lu bad=%lu\n",
                      p.seq, missed,
                      (p.flags & VISION_FLAG_TRACKED) ? "TRACKED" : "no-target",
                      (p.flags & VISION_FLAG_LOCKED) ? "LOCKED" : "-",
                      p.errX, p.errY, p.area10 / 10.0f,
                      (unsigned long)goodCount, (unsigned long)badCount);
      }
    }
  }

  static uint32_t lastWarn = 0;
  if (millis() - lastRx > VISION_TIMEOUT_MS && millis() - lastWarn > 1000) {
    lastWarn = millis();
    Serial.println("NO CAMERA PACKETS (check wiring, common ground, camera power)");
  }
}