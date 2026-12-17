// 步驟 1、2：ESP32 每秒送 L1／L0，印出收到的回覆
// 開發板：ESP32S3 Dev Module
#include <Arduino.h>

const int PIN_TX = 4;   // 接 STM32 的 D2
const int PIN_RX = 5;   // 接 STM32 的 D8
HardwareSerial stm(1);

void setup() {
  Serial.begin(115200);                              // 給電腦看
  stm.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);     // 順序是 RX、TX
  Serial.println("start");
}

void loop() {
  static uint32_t last = 0;
  static bool on = false;
  static String line = "";

  if (millis() - last >= 1000) {                     // 每秒送一次
    last = millis();
    on = !on;
    const char* cmd = on ? "L1" : "L0";
    stm.print(cmd);
    stm.print('\n');
    Serial.printf("send: %s\n", cmd);
  }

  while (stm.available()) {                          // 收到一整行才印
    char c = stm.read();
    if (c == '\n') {
      Serial.printf("recv: %s\n", line.c_str());
      line = "";
    } else if (c != '\r' && line.length() < 40) {
      line += c;
    }
  }
}
