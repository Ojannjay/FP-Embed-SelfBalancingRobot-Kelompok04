// TES 4 - GY-25 lewat UART: baca yaw / pitch / roll yang sudah jadi dari modul.
// Menggantikan tes 1 dan tes 2 (yang untuk GY-521 / I2C).
// Salin ke src/main.cpp, upload, buka Serial Monitor 115200.
//
// Wiring:  GY-25 VCC -> 3V3     GND -> GND
//          GY-25 TX  -> GPIO16  (RX2 ESP32)
//          GY-25 RX  -> GPIO17  (TX2 ESP32)
//          SDA, SCL, B0, RST: kosong
//
// Protokol (dari dokumentasi modul): kirim 0xA5 0x52 -> modul mengirim terus-menerus
// frame 8 byte: 0xAA, yawH, yawL, pitchH, pitchL, rollH, rollL, 0x55. Nilai = int16 / 100 derajat.
// Kode ini TIDAK mengirim perintah kalibrasi (0xA5 0x54), supaya nol modul tidak berubah.
//
// YANG PERLU DICATAT:
// 1. Robot berdiri tegak (pegang): berapa nilai pitch dan roll?  (idealnya dekat 0,
//    kalau salah satunya dekat +-180 berarti modul terbaca terbalik - laporkan saja)
// 2. Miringkan robot ke DEPAN pelan-pelan: yang berubah pitch atau roll? Naik atau turun?
// 3. Angka "Hz" (berapa frame per detik yang masuk).

#include <Arduino.h>

const int PIN_RX2 = 16;   // dari TX GY-25
const int PIN_TX2 = 17;   // ke RX GY-25

float yaw = 0, pitch = 0, roll = 0;
uint32_t jumlahFrame = 0;

// Baca byte yang masuk; return true tiap satu frame valid selesai.
bool bacaGY25() {
  static uint8_t buf[8];
  static uint8_t n = 0;
  bool dapat = false;
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (n == 0 && b != 0xAA) continue;      // tunggu header
    buf[n++] = b;
    if (n == 8) {
      n = 0;
      if (buf[7] == 0x55) {
        yaw   = (int16_t)((buf[1] << 8) | buf[2]) / 100.0f;
        pitch = (int16_t)((buf[3] << 8) | buf[4]) / 100.0f;
        roll  = (int16_t)((buf[5] << 8) | buf[6]) / 100.0f;
        jumlahFrame++;
        dapat = true;
      }
    }
  }
  return dapat;
}

// Coba satu baud rate; return true kalau ada frame valid dalam 1.5 detik.
bool cobaBaud(uint32_t baud) {
  Serial2.end();
  Serial2.begin(baud, SERIAL_8N1, PIN_RX2, PIN_TX2);
  delay(100);
  Serial2.write(0xA5);
  Serial2.write(0x52);                      // mode kirim otomatis
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    if (bacaGY25()) return true;
    delay(1);
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(1000);                              // beri waktu modul menyala
  Serial.println("Mencari GY-25...");
  if (cobaBaud(115200)) {
    Serial.println("GY-25 terdeteksi di 115200 bps");
  } else if (cobaBaud(9600)) {
    Serial.println("GY-25 terdeteksi di 9600 bps (lambat: lapor dulu sebelum lanjut)");
  } else {
    Serial.println("Tidak ada data. Cek: TX/RX tertukar, VCC/GND, kabel longgar.");
  }
  Serial.println("yaw\tpitch\troll\tHz");
}

void loop() {
  bacaGY25();

  static uint32_t tCetak = 0, frameSebelum = 0;
  if (millis() - tCetak >= 200) {           // cetak 5 kali per detik
    float hz = (jumlahFrame - frameSebelum) * 1000.0f / (millis() - tCetak);
    frameSebelum = jumlahFrame;
    tCetak = millis();
    Serial.printf("%.2f\t%.2f\t%.2f\t%.0f\n", yaw, pitch, roll, hz);
  }
}
