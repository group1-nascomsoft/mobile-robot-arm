// =====================================================================
//  ARM + 4WD TRANSMITTER (HAND CONTROLLER)  -  standard ESP32
//  File: arm_transmitter_esp32.ino   (pairs with arm_receiver_esp32s3.ino)
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Receiver ESP32-S3 MAC Address (EC:DA:3B:55:FA:C0)
uint8_t receiverMacAddress[] = {0xEC, 0xDA, 0x3B, 0x55, 0xFA, 0xC0};

// ==================== VERIFIED STANDARD ESP32 PINOUT ====================
#define PIN_JOY_L_Y     34  // ARM: Elbow Pitch     | DRIVE: 4WD Forward/Reverse
#define PIN_JOY_L_X     35  // ARM: Base Rotation   | DRIVE: 4WD Turn Left/Right
#define PIN_JOY_R_Y     32  // ARM: Shoulder Pitch  | DRIVE: Gripper Open/Close
#define PIN_JOY_R_X     33  // ARM: Wrist Pitch     | DRIVE: Wrist Roll

#define PIN_SW_LEFT     23  // Left Stick SW  -> CLICK to toggle DRIVE <-> ARM mode
#define PIN_SW_RIGHT    22  // Right Stick SW -> CLICK to toggle Emergency Stop
#define PIN_BTN_A       19  // CLICK to toggle MANUAL <-> AUTO (Camera Car Follow) mode
#define PIN_BTN_B       21  // Auto Liquid Pour

#define PIN_LED_ARM     18  // Mode LED: Blinks 3x at boot | ON = ARM | Fast Blink = E-STOP
#define PIN_LED_L_FWD   25
#define PIN_LED_L_REV   26
#define PIN_LED_R_FWD   27
#define PIN_LED_R_REV   14

#define WIFI_FIXED_CHANNEL        1
#define TX_INTERVAL_MS            20    // 50 Hz target send rate
#define TX_ACK_TIMEOUT_MS         45    // Prevents queue buildup if RX is offline
#define DISCONNECT_FAIL_THRESHOLD 15    // Consecutive failed ACKs before marking link lost
#define JOY_DEADZONE_LOW          1800
#define JOY_DEADZONE_HIGH         2300

#define DEBOUNCE_MS        250   // Button debounce

// FIX: number of ADC samples averaged per joystick axis (reduces ADC noise / twitching)
#define ADC_SAMPLES        4

// ==================== CONTROL PACKET (must match the receiver) ====================
typedef struct __attribute__((packed)) {
  uint32_t seq;      // Rolling sequence number (prevents stale packet replay)
  uint16_t joyLY;
  uint16_t joyLX;
  uint16_t joyRY;
  uint16_t joyRX;
  uint8_t  modeArm;
  uint8_t  btnA;     // 1 = AUTO mode (camera controls car), 0 = MANUAL mode
  uint8_t  btnB;
  uint8_t  btnC;
} ControlPacket;

ControlPacket txData;
esp_now_peer_info_t peerInfo;

// Transmission & live connectivity diagnostics
volatile bool txInFlight = false;
volatile bool lastSendSuccess = false;
volatile uint32_t okPacketCount = 0;
volatile uint32_t failPacketCount = 0;
volatile uint8_t consecutiveFails = 0;

uint32_t packetSeq = 0;
uint32_t prevOkCount = 0;
bool wasConnected = false;
bool radioReady = false;

bool armModeState = false;
bool autoModeState = false;   // false = MANUAL, true = AUTO (camera drives car to red object)
bool eStopState = false;

bool prevSwLeft = HIGH;
bool prevSwRight = HIGH;
bool prevBtnA = HIGH;
unsigned long lastModeToggleTime = 0;
unsigned long lastEstopToggleTime = 0;
unsigned long lastAutoToggleTime = 0;

unsigned long lastTxTime = 0;
unsigned long lastTxStartTime = 0;
unsigned long lastMonitorTime = 0;
unsigned long lastRadioRetry = 0;

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
#else
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
#endif
  txInFlight = false;
  if (status == ESP_NOW_SEND_SUCCESS) {
    lastSendSuccess = true;
    okPacketCount++;
    consecutiveFails = 0;
  } else {
    lastSendSuccess = false;
    failPacketCount++;
    if (consecutiveFails < 250) consecutiveFails++;
  }
}

void printMac(const uint8_t *m) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

// FIX: averaged ADC read
uint16_t readJoy(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) sum += analogRead(pin);
  return (uint16_t)(sum / ADC_SAMPLES);
}

// FIX: radio setup is a function so it can be retried if it fails at boot
bool setupRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  esp_wifi_set_channel(WIFI_FIXED_CHANNEL, WIFI_SECOND_CHAN_NONE);

  esp_now_deinit();   // harmless if not initialised yet
  if (esp_now_init() != ESP_OK) {
    Serial.println("[TX ERROR] ESP-NOW Init Failed! Will retry...");
    return false;
  }

  esp_now_register_send_cb(onDataSent);

  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = WIFI_FIXED_CHANNEL;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[TX ERROR] Failed to add ESP32-S3 Receiver peer! Will retry...");
    return false;
  }
  return true;
}

void updateControllerLEDs(int joyY, int joyX, bool isArmMode, bool isEstop, bool linkActive) {
  // FIX: radio could not start -> mode LED flickers fast, so you can SEE the fault
  if (!radioReady) {
    digitalWrite(PIN_LED_ARM, (millis() / 100) % 2);
    digitalWrite(PIN_LED_L_FWD, LOW);
    digitalWrite(PIN_LED_L_REV, LOW);
    digitalWrite(PIN_LED_R_FWD, LOW);
    digitalWrite(PIN_LED_R_REV, LOW);
    return;
  }

  if (isEstop) {
    digitalWrite(PIN_LED_ARM, (millis() / 120) % 2);
  } else {
    digitalWrite(PIN_LED_ARM, isArmMode ? HIGH : LOW);
  }

  // FIX: radio is fine but the robot is not answering -> the four drive LEDs blink together slowly
  if (!linkActive) {
    bool b = (millis() / 400) % 2;
    digitalWrite(PIN_LED_L_FWD, b);
    digitalWrite(PIN_LED_L_REV, b);
    digitalWrite(PIN_LED_R_FWD, b);
    digitalWrite(PIN_LED_R_REV, b);
    return;
  }

  if (isArmMode || isEstop) {
    digitalWrite(PIN_LED_L_FWD, LOW);
    digitalWrite(PIN_LED_L_REV, LOW);
    digitalWrite(PIN_LED_R_FWD, LOW);
    digitalWrite(PIN_LED_R_REV, LOW);
    return;
  }

  int speedForward = 0, speedTurn = 0;
  if (joyY > JOY_DEADZONE_HIGH)      speedForward = map(joyY, JOY_DEADZONE_HIGH, 4095, 0, 255);
  else if (joyY < JOY_DEADZONE_LOW) speedForward = map(joyY, 0, JOY_DEADZONE_LOW, -255, 0);

  if (joyX > JOY_DEADZONE_HIGH)      speedTurn = map(joyX, JOY_DEADZONE_HIGH, 4095, 0, 255);
  else if (joyX < JOY_DEADZONE_LOW) speedTurn = map(joyX, 0, JOY_DEADZONE_LOW, -255, 0);

  int leftMotor  = constrain(speedForward + speedTurn, -255, 255);
  int rightMotor = constrain(speedForward - speedTurn, -255, 255);

  digitalWrite(PIN_LED_L_FWD, leftMotor > 25 ? HIGH : LOW);
  digitalWrite(PIN_LED_L_REV, leftMotor < -25 ? HIGH : LOW);
  digitalWrite(PIN_LED_R_FWD, rightMotor > 25 ? HIGH : LOW);
  digitalWrite(PIN_LED_R_REV, rightMotor < -25 ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  delay(800);

  analogReadResolution(12);

  pinMode(PIN_SW_LEFT, INPUT_PULLUP);
  pinMode(PIN_SW_RIGHT, INPUT_PULLUP);
  pinMode(PIN_BTN_A, INPUT_PULLUP);
  pinMode(PIN_BTN_B, INPUT_PULLUP);

  // Start from the REAL switch levels so a switch that reads LOW at power-up cannot fake a click
  prevSwLeft  = digitalRead(PIN_SW_LEFT);
  prevSwRight = digitalRead(PIN_SW_RIGHT);
  prevBtnA    = digitalRead(PIN_BTN_A);

  pinMode(PIN_LED_ARM, OUTPUT);
  pinMode(PIN_LED_L_FWD, OUTPUT);
  pinMode(PIN_LED_L_REV, OUTPUT);
  pinMode(PIN_LED_R_FWD, OUTPUT);
  pinMode(PIN_LED_R_REV, OUTPUT);

  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_ARM, HIGH);
    delay(120);
    digitalWrite(PIN_LED_ARM, LOW);
    delay(120);
  }

  // FIX: setup() never aborts - a failed radio start is retried in loop()
  radioReady = setupRadio();
  Serial.print("[TX] My MAC address     : "); Serial.println(WiFi.macAddress());
  Serial.print("[TX] Sending to receiver: "); printMac(receiverMacAddress); Serial.println();
  Serial.println("[TX] If the robot never answers, this must equal the MAC printed by the receiver.");
  if (radioReady) {
    Serial.println("[TX READY] Anti-Queue ESP-NOW & Live Connectivity Monitor Started (115200 baud)");
    Serial.println("[TX INFO] CLICK left stick = DRIVE/ARM mode | CLICK right stick = E-STOP | BTN A = MANUAL/AUTO");
  }
}

void loop() {
  unsigned long now = millis();

  // Retry the radio if it failed at boot
  if (!radioReady && now - lastRadioRetry > 2000) {
    lastRadioRetry = now;
    radioReady = setupRadio();
    if (radioReady) Serial.println("[TX READY] Radio started after retry");
  }

  // Left stick click (GPIO 23): single click toggles DRIVE <-> ARM mode
  bool curSwLeft = digitalRead(PIN_SW_LEFT);
  if (curSwLeft == LOW && prevSwLeft == HIGH && (now - lastModeToggleTime > DEBOUNCE_MS)) {
    armModeState = !armModeState;
    lastModeToggleTime = now;
    Serial.printf("\n>>> [TX EVENT] Mode switched to %s <<<\n", armModeState ? "ARM" : "DRIVE");
  }
  prevSwLeft = curSwLeft;

  // Right stick click (GPIO 22): single click toggles Emergency Stop
  bool curSwRight = digitalRead(PIN_SW_RIGHT);
  if (curSwRight == LOW && prevSwRight == HIGH && (now - lastEstopToggleTime > DEBOUNCE_MS)) {
    eStopState = !eStopState;
    lastEstopToggleTime = now;
    Serial.printf("\n>>> [TX EVENT] E-STOP %s <<<\n", eStopState ? "ACTIVATED" : "RELEASED");
  }
  prevSwRight = curSwRight;

  // Button A (GPIO 19): single click toggles MANUAL <-> AUTO mode
  bool curBtnA = digitalRead(PIN_BTN_A);
  if (curBtnA == LOW && prevBtnA == HIGH && (now - lastAutoToggleTime > DEBOUNCE_MS)) {
    autoModeState = !autoModeState;
    lastAutoToggleTime = now;
    Serial.printf("\n>>> [TX EVENT] Control switched to %s <<<\n", autoModeState ? "AUTO (CAMERA CAR)" : "MANUAL");
  }
  prevBtnA = curBtnA;

  // Release stuck TX flag if ACK timed out (prevents lockups)
  if (txInFlight && (now - lastTxStartTime > TX_ACK_TIMEOUT_MS)) {
    txInFlight = false;
    failPacketCount++;
    if (consecutiveFails < 250) consecutiveFails++;
  }

  // Only send a fresh packet when the radio is idle (zero stale packet queuing)
  if (radioReady && !txInFlight && (now - lastTxTime >= TX_INTERVAL_MS)) {
    lastTxTime = now;
    packetSeq++;

    txData.seq     = packetSeq;
    txData.joyLY   = readJoy(PIN_JOY_L_Y);
    txData.joyLX   = readJoy(PIN_JOY_L_X);
    txData.joyRY   = readJoy(PIN_JOY_R_Y);
    txData.joyRX   = readJoy(PIN_JOY_R_X);
    txData.modeArm = armModeState ? 1 : 0;
    txData.btnA    = autoModeState ? 1 : 0;
    txData.btnB    = (digitalRead(PIN_BTN_B) == LOW) ? 1 : 0;
    txData.btnC    = eStopState ? 1 : 0;

    txInFlight = true;
    lastTxStartTime = now;
    esp_err_t res = esp_now_send(receiverMacAddress, (uint8_t *)&txData, sizeof(ControlPacket));
    if (res != ESP_OK) {
      txInFlight = false;
      failPacketCount++;
      if (consecutiveFails < 250) consecutiveFails++;
    }
  }

  bool isConnected = (consecutiveFails < DISCONNECT_FAIL_THRESHOLD && okPacketCount > 0);
  if (isConnected != wasConnected) {
    wasConnected = isConnected;
    Serial.printf("\n>>> [TX LINK STATUS] %s <<<\n",
                  isConnected ? "CONNECTED TO ESP32-S3 RECEIVER" : "DISCONNECTED (Check RX Power/Range)");
  }

  static unsigned long lastWarn = 0;
  if (radioReady && !isConnected && now - lastWarn > 3000) {
    lastWarn = now;
    Serial.print("[TX WARN] No answer from receiver ");
    printMac(receiverMacAddress);
    Serial.println(" - check: receiver powered and running the new firmware, MAC address correct, both on channel 1");
  }

  updateControllerLEDs(txData.joyLY, txData.joyLX, armModeState, eStopState, isConnected);

  // Live Serial Connectivity Monitor every 400 ms
  if (now - lastMonitorTime >= 400) {
    float elapsedSec = (now - lastMonitorTime) / 1000.0f;
    uint32_t currentOk = okPacketCount;
    float pktRate = (currentOk - prevOkCount) / elapsedSec;
    prevOkCount = currentOk;
    lastMonitorTime = now;

    Serial.printf("[TX LIVE] Link:%-12s | Rate:%4.1f pkt/s | OK:%lu Drop:%lu | Mode:%-5s | Ctrl:%-6s | ESTOP:%d | LY:%4d LX:%4d RY:%4d RX:%4d\n",
       // =====================================================================
//  ARM + 4WD TRANSMITTER (HAND CONTROLLER)  -  standard ESP32
//  File: arm_transmitter_esp32.ino   (pairs with arm_receiver_esp32s3.ino)
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Receiver ESP32-S3 MAC Address (EC:DA:3B:55:FA:C0)
…                  (unsigned long)currentOk,
                  (unsigned long)failPacketCount,
                  armModeState ? "ARM" : "DRIVE",
                  autoModeState ? "AUTO" : "MANUAL",
                  eStopState ? 1 : 0,
                  txData.joyLY, txData.joyLX, txData.joyRY, txData.joyRX);
  }

  delay(2);
}           isConnected ? "CONNECTED" : "DISCONNECTED",
                  pktRate,
                  (unsigned long)currentOk,
                  (unsigned long)failPacketCount,
                  armModeState ? "ARM" : "DRIVE",
                  autoModeState ? "AUTO" : "MANUAL",
                  eStopState ? 1 : 0,
                  txData.joyLY, txData.joyLX, txData.joyRY, txData.joyRX);
  }

  delay(2);
}