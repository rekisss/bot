// 步驟 4：STM32 收到 S90 這種指令就轉舵機，超出 30～150 度回 ERR range
// 開發板：Nucleo-64，Board part number：Nucleo F446RE
#include <Arduino.h>
#include <Servo.h>

Uart esp(PA10, PA9);                      // RX = D2、TX = D8
Servo myServo;
String line = "";

int degToUs(int deg) {
  return 500 + 2000.0 * deg / 180.0;
}

void handleLine(const String& cmd) {
  if (cmd.length() < 2 || cmd[0] != 'S') {
    esp.print("ERR cmd\n");
    return;
  }
  int deg = cmd.substring(1).toInt();
  if (deg < 30 || deg > 150) {
    esp.print("ERR range\n");
    return;
  }
  int us = degToUs(deg);
  myServo.writeMicroseconds(us);
  esp.print("OK S");
  esp.print(deg);
  esp.print(" ");
  esp.print(us);
  esp.print("us\n");
}

void setup() {
  esp.begin(115200);
  myServo.attach(PA6, 500, 2500);         // D12，開機先到 90 度
}

void loop() {
  while (esp.available()) {
    char c = esp.read();
    if (c == '\n') {
      handleLine(line);
      line = "";
    } else if (c != '\r' && line.length() < 30) {
      line += c;
    }
  }
}
