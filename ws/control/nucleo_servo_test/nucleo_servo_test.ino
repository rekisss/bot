// 步驟 3：只用 STM32，讓 SG90 在 45／90／135 度輪流轉
// 開發板：Nucleo-64，Board part number：Nucleo F446RE
#include <Arduino.h>
#include <Servo.h>

Servo myServo;

void setDeg(float deg) {
  deg = constrain(deg, 30, 150);          // 先不要轉到底，避免卡住發燙
  int us = 500 + 2000.0 * deg / 180.0;    // 角度 → 脈寬（微秒）
  myServo.writeMicroseconds(us);
  Serial.print("deg = ");
  Serial.print(deg);
  Serial.print("  us = ");
  Serial.println(us);
}

void setup() {
  Serial.begin(115200);
  myServo.attach(PA6, 500, 2500);         // D12
}

void loop() {
  setDeg(45);
  delay(1500);
  setDeg(90);
  delay(1500);
  setDeg(135);
  delay(1500);
}
