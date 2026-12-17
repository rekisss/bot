// 步驟 4：在 Serial Monitor 打角度（30～150），ESP32 轉送給 STM32
// 開發板：ESP32S3 Dev Module
#include <Arduino.h>

const int PIN_TX = 4;                     // 接 NUCLEO D2
const int PIN_RX = 5;                     // 接 NUCLEO D8
HardwareSerial stm(1);
String line = "";

void setup() {
  Serial.begin(115200);
  stm.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  Serial.println("type angle 30-150");
}

void loop() {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s.length() > 0) {
      stm.print("S" + s + "\n");
      Serial.println("send: S" + s);
    }
  }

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
