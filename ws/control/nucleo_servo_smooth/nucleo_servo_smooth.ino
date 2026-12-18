// 步驟 6：限制速度，每 20 ms 只走一小步，讓舵機走得平順
// 開發板：Nucleo-64，Board part number：Nucleo F446RE
#include <Arduino.h>
#include <Servo.h>

const float SPEED = 60.0;                 // 最快每秒幾度
const uint32_t DT_MS = 20;                // 每 20 ms 更新一次（50 Hz）

Uart esp(PA10, PA9);                      // RX = D2、TX = D8
Servo myServo;
String line = "";
float target = 90;                        // 要去的角度
float current = 90;                       // 現在命令舵機的角度

int degToUs(float deg) {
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
  target = deg;                           // 只記下目標，不直接跳過去
  esp.print("OK S");
  esp.print(deg);
  esp.print("\n");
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

  static uint32_t last = 0;
  if (millis() - last >= DT_MS) {
    last += DT_MS;
    float maxStep = SPEED * DT_MS / 1000.0;             // 這 20 ms 最多走幾度
    float error = target - current;                     // 還差幾度
    current += constrain(error, -maxStep, maxStep);
    myServo.writeMicroseconds(degToUs(current));
  }
}
