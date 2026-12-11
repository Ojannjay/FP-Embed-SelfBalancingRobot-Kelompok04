#ifdef IMU_MPU6050
#include <Wire.h>
#include <stdarg.h>
#include "bot.h"
#include "imu.h"

uint8_t imuId = 0, imuErr = 1;
uint8_t i2cAda[16], i2cJumlah = 0;
static uint8_t alamat = 0x68;

static bool tulis(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(alamat);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool imuBegin() {
  static bool wireSiap = false;
  if (!wireSiap) {
    Wire.begin(PIN_SDA, PIN_SCL, 400000);
    Wire.setTimeOut(10);                          // ms; jangan biarkan bus yang macet menahan task kontrol
    wireSiap = true;
  }
  bool ketemu = false;
  for (uint32_t clk : {400000u, 100000u}) {       // kalau 400 kHz tidak menjawab (pull-up lemah / kabel panjang), coba 100 kHz
    Wire.setClock(clk);
    for (uint8_t a : {(uint8_t)0x68, (uint8_t)0x69}) {
      Wire.beginTransmission(a);
      Wire.write(0x75);                           // WHO_AM_I
      if (Wire.endTransmission(false) != 0) continue;
      if (Wire.requestFrom(a, (uint8_t)1) != 1) continue;
      imuId = Wire.read();
      alamat = a;
      ketemu = true;
      break;
    }
    if (ketemu) break;
  }
  if (!ketemu) {
    imuErr = 1;
    i2cJumlah = 0;                                // pindai bus: alamat apa saja yang menjawab?
    for (uint8_t a = 1; a < 127 && i2cJumlah < sizeof(i2cAda); a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) i2cAda[i2cJumlah++] = a;
    }
    return false;
  }
  bool ok = tulis(0x6B, 0x80);                    // reset
  delay(100);
  ok &= tulis(0x6B, 0x01);                        // bangun, clock dari PLL gyro X
  delay(10);
  ok &= tulis(0x19, 0x00);                        // sample rate 1 kHz (kita baca tiap 5 ms)
  ok &= tulis(0x1A, 0x02);                        // DLPF ~98 Hz (tunda ~3 ms)
  ok &= tulis(0x1B, 0x08);                        // gyro +-500 derajat/detik
  ok &= tulis(0x1C, 0x08);                        // accel +-4 g
  imuErr = ok ? 0 : 2;
  return ok;
}

bool imuBaca(ImuRaw &r) {
  Wire.beginTransmission(alamat);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(alamat, (uint8_t)14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t h = Wire.read(), l = Wire.read();
    v[i] = (int16_t)((h << 8) | l);
  }
  for (int i = 0; i < 3; i++) {
    r.a[i] = v[i] / 8192.0f;                      // +-4 g
    r.g[i] = v[4 + i] / 65.5f;                    // +-500 derajat/detik (v[3] = suhu)
  }
  return true;
}

// Diagnosa bus I2C: level pin saat diam, lalu pindai beberapa pasangan pin. Hanya dipanggil saat IMU tidak ketemu
// dan motor OFF. Pin motor (25/26/27/32/33/13) sengaja tidak disentuh. Hasil: beberapa baris teks di buf.
void imuDiagnosa(char *buf, size_t n) {
  size_t k = 0;
  auto tambah = [&](const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    if (k < n) k += vsnprintf(buf + k, n - k, fmt, ap);
    va_end(ap);
  };
  Wire.end();
  pinMode(PIN_SDA, INPUT); pinMode(PIN_SCL, INPUT);
  delay(5);
  int sdaF = digitalRead(PIN_SDA), sclF = digitalRead(PIN_SCL);
  pinMode(PIN_SDA, INPUT_PULLUP); pinMode(PIN_SCL, INPUT_PULLUP);
  delay(5);
  int sdaP = digitalRead(PIN_SDA), sclP = digitalRead(PIN_SCL);
  pinMode(PIN_SDA, INPUT); pinMode(PIN_SCL, INPUT);
  tambah("level GPIO%d(SDA)/GPIO%d(SCL) tanpa pull-up internal: %d/%d (1 = ada pull-up di modul, 0 = ditarik ke GND/korslet)\n",
         PIN_SDA, PIN_SCL, sdaF, sclF);
  tambah("dengan pull-up internal: %d/%d\n", sdaP, sclP);
  static const uint8_t pas[][2] = {{21, 22}, {22, 21}, {16, 17}, {17, 16}, {18, 19}, {19, 18}, {4, 5}, {5, 4}};
  for (auto &p : pas) {
    Wire.end();
    Wire.begin(p[0], p[1], 100000);
    Wire.setTimeOut(10);
    tambah("SDA=%d SCL=%d:", p[0], p[1]);
    int ada = 0;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) { tambah(" 0x%02X", a); ada++; }
    }
    if (!ada) tambah(" -");
    tambah("\n");
  }
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(10);
}

#endif  // IMU_MPU6050
