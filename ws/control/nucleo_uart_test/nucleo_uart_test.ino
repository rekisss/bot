// 步驟 2：STM32 收到 L1／L0 就開／關綠燈，並回 OK
// 開發板：Nucleo-64，Board part number：Nucleo F446RE
#include <Arduino.h>

Uart esp(PA10, PA9);                // 順序是 RX(D2)、TX(D8)；STM32 套件 3.1.0 要用 Uart
String line = "";

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);             // 給電腦看
  esp.begin(115200);                // 給 ESP32
  for (int i = 0; i < 10; i++) {    // 開機快閃 10 下 = 程式有燒進來
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
    digitalWrite(LED_BUILTIN, LOW);
    delay(100);
  }
  Serial.println("STM32 start");
}

void loop() {
  while (esp.available()) {
    char c = esp.read();
    if (c == '\n') {
      if (line == "L1") {
        digitalWrite(LED_BUILTIN, HIGH);
        esp.print("OK L1\n");
      } else if (line == "L0") {
        digitalWrite(LED_BUILTIN, LOW);
        esp.print("OK L0\n");
      } else {
        esp.print("ERR " + line + "\n");
      }
      Serial.println("got: " + line);
      line = "";
    } else if (c != '\r' && line.length() < 30) {
      line += c;
    }
  }
}
