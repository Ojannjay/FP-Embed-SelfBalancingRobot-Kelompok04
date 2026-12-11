#ifndef IMU_MPU6050
// GY-25 lewat UART2. Format frame (sama dengan firmware lama): 8 byte, AA ... 55,
// byte 5-6 = roll x100 (int16 big-endian). Sudut = roll - 180 (atau + 180), dikali ARAH_SUDUT.
#include "bot.h"
#include "imu.h"

uint8_t imuId = 0x25;                           // hanya untuk tampilan status ("GY-25")

void gy25Mulai() {
  Serial2.begin(115200, SERIAL_8N1, PIN_RX2, PIN_TX2);
  delay(100);
  Serial2.write(0xA5);                          // minta keluaran sudut kontinu
  Serial2.write(0x52);
}

bool gy25Baca(float &sudutDeg) {
  static uint8_t buf[8];
  static uint8_t n = 0;
  bool dapat = false;
  float roll = 0;
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (n == 0 && b != 0xAA) continue;
    buf[n++] = b;
    if (n == 8) {
      n = 0;
      if (buf[7] == 0x55) {
        roll = (int16_t)((buf[5] << 8) | buf[6]) / 100.0f;
        dapat = true;
      }
    }
  }
  if (dapat) {
    float s = (roll > 0) ? roll - 180.0f : roll + 180.0f;
    sudutDeg = s * ARAH_SUDUT;
  }
  return dapat;
}
#endif
