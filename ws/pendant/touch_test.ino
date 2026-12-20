// 觸控晶片 XPT2046 直接測試（繞過 LovyanGFX）
// 不管按不按都會一直印：沒按 z1≈0，按下去 z1 變大、x/y 跟著變 = 正常
// 全 0 = T_DO(17) 沒收到 / T_CS 沒接；全 4095 = T_DO 懸空；亂跳 = 接觸不良
#include <SPI.h>

SPIClass ts(HSPI);
const int T_CLK = 15, T_DO = 17, T_DIN = 16, T_CS = 18;

uint16_t readXPT(uint8_t cmd) {
  ts.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(T_CS, LOW);
  ts.transfer(cmd);
  uint16_t v = ts.transfer16(0) >> 3;   // 12-bit
  digitalWrite(T_CS, HIGH);
  ts.endTransaction();
  return v;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(T_CS, OUTPUT);
  digitalWrite(T_CS, HIGH);
  ts.begin(T_CLK, T_DO, T_DIN, T_CS);   // sck, miso, mosi, ss
  Serial.println("touch test start");
}

void loop() {
  uint16_t x  = readXPT(0xD0);
  uint16_t y  = readXPT(0x90);
  uint16_t z1 = readXPT(0xB0);
  Serial.printf("x=%4u  y=%4u  z1=%4u\n", x, y, z1);
  delay(300);
}
