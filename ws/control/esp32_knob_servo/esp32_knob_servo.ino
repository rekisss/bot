// 步驟 5：KY-040 旋鈕轉一格 = 5 度，按下 = 回 90 度，角度送給 STM32
// 開發板：ESP32S3 Dev Module
#include <Arduino.h>

const int PIN_TX = 4;                     // 接 NUCLEO D2
const int PIN_RX = 5;                     // 接 NUCLEO D8
const int PIN_CLK = 6;
const int PIN_DT = 13;
const int PIN_SW = 14;

const int STEP_DEG = 5;                   // 轉一格動幾度
const int PULSES_PER_CLICK = 4;           // 轉兩格才動一次的話改成 2

HardwareSerial stm(1);
String line = "";
volatile int32_t counter = 0;
volatile uint8_t prevState = 0;
int32_t usedCount = 0;
int target = 90;
int sentTarget = -1;

// 正交編碼查表：[上一個狀態][現在的狀態] → +1／−1／0
const DRAM_ATTR int8_t TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR onKnob() {
  uint8_t now = (digitalRead(PIN_CLK) << 1) | digitalRead(PIN_DT);
  counter = counter + TABLE[(prevState << 2) | now];
  prevState = now;
}

void setup() {
  Serial.begin(115200);
  stm.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  pinMode(PIN_CLK, INPUT_PULLUP);
  pinMode(PIN_DT, INPUT_PULLUP);
  pinMode(PIN_SW, INPUT_PULLUP);
  prevState = (digitalRead(PIN_CLK) << 1) | digitalRead(PIN_DT);
  attachInterrupt(digitalPinToInterrupt(PIN_CLK), onKnob, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_DT), onKnob, CHANGE);
  Serial.println("knob ready");
}

void loop() {
  // 1. 旋鈕：算出轉了幾格
  int32_t clicks = (counter - usedCount) / PULSES_PER_CLICK;
  if (clicks != 0) {
    usedCount += clicks * PULSES_PER_CLICK;
    target = constrain(target + (int)clicks * STEP_DEG, 30, 150);
  }

  // 2. 按下旋鈕：回到 90 度（連續 30 ms 都是按下才算）
  static uint32_t pressStart = 0;
  if (digitalRead(PIN_SW) == LOW) {
    if (pressStart == 0) pressStart = millis();
    if (millis() - pressStart > 30) target = 90;
  } else {
    pressStart = 0;
  }

  // 3. 角度有變才送，最快每 20 ms 一次
  static uint32_t lastSend = 0;
  if (target != sentTarget && millis() - lastSend >= 20) {
    lastSend = millis();
    sentTarget = target;
    stm.printf("S%d\n", target);
    Serial.printf("send: S%d\n", target);
  }

  // 4. 印出 STM32 的回覆
  while (stm.available()) {
    char c = stm.read();
    if (c == '\n') {
      Serial.println("recv: " + line);
      line = "";
    } else if (c != '\r' && line.length() < 40) {
      line += c;
    }
  }
}
