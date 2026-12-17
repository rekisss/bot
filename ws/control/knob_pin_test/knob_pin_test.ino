// 除錯用：同時監看 ESP32 能用的腳，哪一支有變化就印哪一支（找插錯排、斷線）
// 開發板：ESP32S3 Dev Module
#include <Arduino.h>

const int PINS[] = {1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
                    21, 38, 39, 40, 41, 42, 47, 48};
const int N = sizeof(PINS) / sizeof(PINS[0]);
int last[N];

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < N; i++) pinMode(PINS[i], INPUT_PULLUP);
  delay(50);
  for (int i = 0; i < N; i++) last[i] = digitalRead(PINS[i]);
  Serial.println("scan ready, turn the knob");
}

void loop() {
  for (int i = 0; i < N; i++) {
    int v = digitalRead(PINS[i]);
    if (v != last[i]) {
      last[i] = v;
      Serial.printf("GPIO %d = %d\n", PINS[i], v);
    }
  }
  delay(1);
}
