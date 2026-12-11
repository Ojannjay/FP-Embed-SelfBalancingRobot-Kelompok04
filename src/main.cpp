// BalanceBot K4 - setup, loop, dan perintah serial.
// Loop ini hanya mengurus web, perintah, dan pencetakan. Kontrol ada di task terpisah (control.cpp).
//
// WiFi: BalanceBot-K4 / kelompok4  ->  http://192.168.4.1   (serial TCP port 23)
//
// Perintah (satu huruf + angka, lewat USB, TCP, atau kotak Serial web):
//   p i d   KP KI KD          s  setpoint       e  setpoint = sudut sekarang (pegang robot seimbang)
//   z  deadzone               n  lebar rampa    v  KV    y  tau KV    f  filter laju (0..0.95)
//   j  sudut maju             b  PWM belok      h  frekuensi PWM motor (Hz)
//   u  sumbu atas sensor      q  sumbu depan sensor     (+-1 X, +-2 Y, +-3 Z)
//   m1 / m0  Motor ON / OFF   t<pwm> tes motor 2 detik  c  kalibrasi gyro (robot diam)
//   r  tampilkan data mentah IMU 5 detik   g  diagnosa bus I2C (hanya kalau IMU tidak ketemu)                x  mulai percobaan    l  kirim ulang log
//   ?  nilai tuning + status
#include "bot.h"

volatile bool mintaLog = false;
static uint32_t rawSampai = 0;

// ---------- Perintah ----------
static void cetakNilai() {
  cetak("# KP=%.2f KI=%.2f KD=%.2f SETPOINT=%.2f DEADZONE=%d DZ_BAND=%.1f KV=%.3f KV_TAU=%.2f LAJU_LP=%.2f "
        "PWM_HZ=%d UP=%d FWD=%d | imu=%s(id 0x%02X) motor=%s sudut=%.2f\n",
        prm.kp, prm.ki, prm.kd, prm.setpoint, prm.deadzone, prm.dzBand, prm.kv, prm.kvTau, prm.gyroLp,
        prm.pwmFreq, prm.axUp, prm.axFwd, imuOk ? "OK" : "HILANG", imuId, armed ? "ON" : "OFF", (float)sudut);
#ifdef IMU_MPU6050
  if (!imuOk) {
    char a[96] = "";
    for (int i = 0; i < i2cJumlah && i < 12; i++) snprintf(a + strlen(a), sizeof(a) - strlen(a), " 0x%02X", i2cAda[i]);
    cetak("# IMU: kode %d (1 = tidak ada jawaban di 0x68/0x69, 2 = gagal tulis konfigurasi). Alamat I2C yang menjawab:%s\n",
          imuErr, i2cJumlah ? a : " tidak ada (cek SDA=GPIO21, SCL=GPIO22, 3.3V, GND)");
  }
#else
  if (!imuOk) cetak("# GY-25 tidak mengirim frame: cek TX modul -> GPIO%d, RX modul -> GPIO%d, daya, GND\n", PIN_RX2, PIN_TX2);
#endif
}

static bool sumbuValid(int kode, int lain) {
  return kode != 0 && abs(kode) <= 3 && abs(kode) != abs(lain);
}

bool setNilai(char c, float v) {
  switch (c) {
    case 'p': prm.kp = v; break;
    case 'i': prm.ki = v; integral = 0; break;
    case 'd': prm.kd = v; break;
    case 's': prm.setpoint = v; break;
    case 'e': prm.setpoint = sudut; break;
    case 'z': prm.deadzone = constrain((int)v, 0, PWM_MAX); break;
    case 'n': prm.dzBand = constrain(v, 0.1f, 100.0f); break;
    case 'v': prm.kv = v; break;
    case 'y': prm.kvTau = constrain(v, 0.05f, 3.0f); break;
    case 'f': prm.gyroLp = constrain(v, 0.0f, 0.95f); break;
    case 'b': prm.pwmBelok = constrain((int)v, 0, 120); break;
    case 'j': prm.sudutMaju = constrain(v, 0.0f, 5.0f); break;
    case 'h': prm.pwmFreq = constrain((int)v, 500, 20000); pwmUbahFreq(prm.pwmFreq); break;
#ifndef IMU_MPU6050
    case 'u':
    case 'q': cetak("# sumbu tidak dipakai di GY-25 (sudut sudah dari modul)\n"); return true;
#else
    case 'u':
    case 'q': {
      int k = (int)v;
      bool up = c == 'u';
      if (armed || !sumbuValid(k, up ? prm.axFwd : prm.axUp)) {
        cetak("# ditolak: motor harus OFF, kode +-1/2/3, dan sumbu atas/depan harus berbeda\n");
        return true;
      }
      (up ? prm.axUp : prm.axFwd) = k;
      petaSumbu();
      break;
    }
#endif
    case 'm':
      if (v != 0) {
        if (!kontrolArm())
          cetak("# ditolak: robot harus tegak (|sudut - setpoint| < %.0f, sekarang %.1f), IMU OK, kalibrasi selesai\n",
                ARM_MAKS, (float)sudut - prm.setpoint);
      } else {
        kontrolDisarm();
      }
      break;
    case 't':
      kontrolDisarm();
      tesPwm = constrain((int)v, -PWM_MAX, PWM_MAX);
      tesSampai = millis() + 2000;
      break;
#ifdef IMU_MPU6050
    case 'c': kontrolKalibrasi(); cetak("# kalibrasi gyro 1 detik: jangan gerakkan robot\n"); return true;
#else
    case 'c': cetak("# kalibrasi gyro tidak perlu di GY-25\n"); return true;
#endif
    case 'r': rawSampai = millis() + 5000; return true;
#ifndef IMU_MPU6050
    case 'g': cetak("# diagnosa I2C hanya untuk build MPU6050\n"); return true;
#else
    case 'g':
      if (imuOk) cetak("# IMU sudah OK, diagnosa I2C tidak perlu.\n");
      else { diagMinta = true; cetak("# diagnosa I2C jalan (sekitar 3 detik)...\n"); }
      return true;
#endif
    case '?': cetakJaringan(); break;
    default: return false;
  }
  cetakNilai();
  return true;
}

void prosesBaris(const char *baris) {
  char c = baris[0];
  if (c == 'x') {
    if (!trialMulai()) cetak("# tegakkan dulu: |sudut - setpoint| harus < %.1f (sekarang %.2f)\n",
                             TRIAL_START, (float)sudut - prm.setpoint);
    return;
  }
  if (c == 'l') { mintaLog = true; return; }
  if (!setNilai(c, atof(baris + 1))) cetak("# perintah tidak dikenal\n");
}

static void terimaChar(char c, char *baris, uint8_t &n, uint8_t ukuran) {
  if (c == '\n' || c == '\r') {
    if (n > 0) { baris[n] = 0; prosesBaris(baris); n = 0; }
  } else if (n < ukuran - 1) {
    baris[n++] = c;
  }
}

static void bacaSerial() {
  static char bUsb[24], bNet[24];
  static uint8_t nUsb = 0, nNet = 0;
  while (Serial.available()) terimaChar(Serial.read(), bUsb, nUsb, sizeof(bUsb));
  uint8_t c;
  while (netBacaByte(c)) terimaChar((char)c, bNet, nNet, sizeof(bNet));
}

// ---------- Log percobaan lewat Serial/TCP ----------
static void kirimLogSerial() {
  // Motor OFF di sini, jadi boleh menunggu buffer (maks 300 ms per baris). Kalau jaringan macet, berhenti.
  char b[96];
  cetak("# log percobaan %u siap (%d baris): tombol Unduh log di web, atau lewat USB/TCP\n", (unsigned)trialId, logN);
  keKonsol = false;                               // ratusan baris akan membanjiri kotak Serial web
  tungguTx = pdMS_TO_TICKS(300);
  bool ok = cetak("# LOG mulai id=%u n=%d\n", (unsigned)trialId, logN) && cetak("%s", KOLOM_LOG);
  for (int i = 0; ok && i < logN; i++) { barisLog(b, sizeof(b), i); ok = cetak("%s", b); }
  tungguTx = 0;
  keKonsol = true;
  if (ok) cetak("# LOG selesai id=%u\n", (unsigned)trialId);
  else    cetak("# LOG terpotong (jaringan macet), kirim l untuk mengulang\n");
}

// ---------- Peristiwa dari task kontrol ----------
static void cetakPeristiwa() {
  uint8_t ev = __atomic_exchange_n(&evFlags, (uint8_t)0, __ATOMIC_SEQ_CST);
  if (!ev) return;
  if (ev & EV_JATUH) cetak("# JATUH (> %.0f derajat dari setpoint): motor OFF. Tegakkan lalu Motor ON.\n", SUDUT_JATUH);
  if (ev & EV_IMU)   cetak("# IMU TIDAK MENJAWAB: motor OFF. Cek kabel SDA/SCL.\n");
  if (ev & EV_KALIB_OK)
    cetak("# kalibrasi gyro OK: bias %.2f %.2f %.2f derajat/detik (std %.2f)\n", (float)biasG[0], (float)biasG[1], (float)biasG[2], (float)biasStd);
  if (ev & EV_KALIB_GAGAL)
    cetak("# kalibrasi gyro GAGAL: robot bergerak (std %.2f). Diamkan lalu kirim c.\n", (float)biasStd);
  if (ev & EV_TRIAL) {
    float n = trialN ? (float)trialN : 1.0f;
    cetak("# percobaan %u: %s, %.2f s, rms %.2f, rata2 error %.2f, maks |error| %.1f, pwm jenuh %.0f%%, "
          "rata2 pwm %.0f, osilasi %.2f Hz, arah akhir %s\n",
          (unsigned)trialId, trialJatuh ? "JATUH" : "bertahan", trialDur, sqrtf(trialSumE2 / n), trialSumE / n,
          trialMaksE, 100.0f * trialJenuh / n, trialSumPwm / n,
          trialDur > 0.1f ? trialSilang / 2.0f / trialDur : 0.0f, (float)sudut > prm.setpoint ? "depan" : "belakang");
    cetak("# percobaan %u: periode kontrol maks %.1f ms (target %.1f), debug drop %u\n",
          (unsigned)trialId, gapMaksUs / 1000.0f, 1000.0f / CTRL_HZ, (unsigned)txDrop);
    mintaLog = true;
  }
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  muatNilai();
  netMulai();
  webMulai();
  kontrolMulai();
  cetakJaringan();
#ifdef IMU_MPU6050
  cetak("# Siap. Motor OFF. Kalibrasi gyro 1 detik: jangan gerakkan robot.\n");
#else
  cetak("# Siap. Motor OFF. Sensor GY-25. Tegakkan robot lalu Motor ON.\n");
#endif
  cetakNilai();
}

void loop() {
  bacaSerial();
  webProses();
  cetakPeristiwa();

  if (diagSiap) {                                 // hasil diagnosa I2C, dicetak per baris (cetak() maks 256 byte)
    diagSiap = false;
    char *p = diagBuf;
    while (*p) {
      char *e = strchr(p, '\n');
      if (e) *e = 0;
      cetak("# I2C %s\n", p);
      if (!e) break;
      p = e + 1;
    }
  }

  uint32_t now = millis();

  // Data mentah IMU untuk memeriksa pemetaan sumbu: miringkan robot ke sisi L298N, sudut harus naik.
  static uint32_t tRaw = 0;
  if (now < rawSampai && now - tRaw >= 100) {
    tRaw = now;
    cetak("# raw a=%.2f %.2f %.2f g  gyro=%.1f %.1f %.1f dps  sudutAcc=%.1f sudut=%.1f laju=%.1f\n",
          (float)rawA[0], (float)rawA[1], (float)rawA[2], (float)rawG[0], (float)rawG[1], (float)rawG[2],
          (float)sudutAcc, (float)sudut, (float)laju);
  }

  // Data live: 50 Hz saat motor ON, 5 Hz saat OFF. Header kolom diulang tiap 100 baris.
  static uint32_t tCetak = 0, nLive = 0;
  if (now - tCetak >= (armed ? 20u : 200u)) {
    tCetak = now;
    if (nLive++ % 100 == 0) cetak("# live: t_ms\tsudut\terror\tlaju\tP\tI\tD\tpwm\tmotor\n");
    cetak("%lu\t%.2f\t%.2f\t%.1f\t%.0f\t%.0f\t%.0f\t%d\t%d\n", (unsigned long)now, (float)sudut,
          (float)sudut - prm.setpoint, (float)laju, (float)nP, (float)nI, (float)nD, (int)pwmKeluar, armed ? 1 : 0);
  }

  if (mintaLog && !armed) { mintaLog = false; kirimLogSerial(); }
  delay(1);                                       // beri waktu ke task lain
}
