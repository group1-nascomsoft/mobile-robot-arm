#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

// Receiver ESP32-S3 MAC Address (EC:DA:3B:55:FA:C0) in C++ hex-byte format
uint8_t receiverMacAddress[] = {0xEC, 0xDA, 0x3B, 0x55, 0xFA, 0xC0};

// Standard ESP32 (ESP32-WROOM-32) Controller Pins (ADC1 + Safe GPIOs)
#define PIN_JOY_L_Y   34  // ADC1_CH6
#define PIN_JOY_L_X   35  // ADC1_CH7
#define PIN_JOY_R_Y   32  // ADC1_CH4
#define PIN_JOY_R_X   33  // ADC1_CH5

#define PIN_MODE_SW   18  // SPDT Mode Switch (LOW = Drive, HIGH = Arm)
#define PIN_BTN_A     19  // Smart Pick Macro
#define PIN_BTN_B     21  // Pour Macro
#define PIN_BTN_C     22  // Emergency Stop

// Link-Verified Drive Indicator LEDs
#define PIN_LED_L_FWD 25
#define PIN_LED_L_REV 26
#define PIN_LED_R_FWD 27
#define PIN_LED_R_REV 14

#define JOY_DEADZONE_LOW  1800
#define JOY_DEADZONE_HIGH 2300

typedef struct __attribute__((packed)) {
  uint16_t joyLY;
  uint16_t joyLX;
  uint16_t joyRY;
  uint16_t joyRX;
  uint8_t  modeArm;
  uint8_t  btnA;
  uint8_t  btnB;
  uint8_t  btnC;
} ControlPacket;

ControlPacket txData;
esp_now_peer_info_t peerInfo;
volatile bool lastSendSuccess = false;
unsigned long lastPrintTime = 0;

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  lastSendSuccess = (status == ESP_NOW_SEND_SUCCESS);
}
#else
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  lastSendSuccess = (status == ESP_NOW_SEND_SUCCESS);
}
#endif

void updateControllerDriveLEDs(int joyY, int joyX, bool isArmMode, bool linkActive) {
  if (isArmMode || txData.btnC || !linkActive) {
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

  pinMode(PIN_MODE_SW, INPUT_PULLUP);
  pinMode(PIN_BTN_A, INPUT_PULLUP);
  pinMode(PIN_BTN_B, INPUT_PULLUP);
  pinMode(PIN_BTN_C, INPUT_PULLUP);

  pinMode(PIN_LED_L_FWD, OUTPUT);
  pinMode(PIN_LED_L_REV, OUTPUT);
  pinMode(PIN_LED_R_FWD, OUTPUT);
  pinMode(PIN_LED_R_REV, OUTPUT);

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP32 TX] ESP-NOW Init Failed!");
    return;
  }

  esp_now_register_send_cb(onDataSent);

  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ESP32 TX] Failed to add ESP32-S3 Receiver peer!");
    return;
  }
  Serial.println("[ESP32 TX] Standard ESP32 Controller Ready!");
}

void loop() {
  txData.joyLY   = analogRead(PIN_JOY_L_Y);
  txData.joyLX   = analogRead(PIN_JOY_L_X);
  txData.joyRY   = analogRead(PIN_JOY_R_Y);
  txData.joyRX   = analogRead(PIN_JOY_R_X);
  txData.modeArm = (digitalRead(PIN_MODE_SW) == HIGH) ? 1 : 0;
  txData.btnA    = (digitalRead(PIN_BTN_A) == LOW) ? 1 : 0;
  txData.btnB    = (digitalRead(PIN_BTN_B) == LOW) ? 1 : 0;
  txData.btnC    = (digitalRead(PIN_BTN_C) == LOW) ? 1 : 0;

  esp_now_send(receiverMacAddress, (uint8_t *)&txData, sizeof(ControlPacket));
  updateControllerDriveLEDs(txData.joyLY, txData.joyLX, txData.modeArm, lastSendSuccess);

  if (millis() - lastPrintTime >= 500) {
    lastPrintTime = millis();
    Serial.printf("[TX LINK: %s] Mode:%s | LY:%4d LX:%4d RY:%4d RX:%4d | Btn A:%d B:%d C:%d\n",
                  lastSendSuccess ? "OK" : "NO_RX",
                  txData.modeArm ? "ARM" : "DRIVE",
                  txData.joyLY, txData.joyLX, txData.joyRY, txData.joyRX,
                  txData.btnA, txData.btnB, txData.btnC);
  }

  delay(20);
}