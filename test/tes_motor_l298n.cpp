// TES 3 - L298N + 2 motor TT: cek arah putar tiap motor dan cari deadzone PWM.
// Salin ke src/main.cpp, upload, buka Serial Monitor 115200.
//
// !!! ANGKAT RODA dari meja sebelum menyalakan (robot ditidurkan / diganjal).
//
// Wiring L298N -> ESP32:
//   ENA -> GPIO25 (lepas jumper ENA)     ENB -> GPIO13 (lepas jumper ENB)
//   IN1 -> GPIO26   IN2 -> GPIO27        IN3 -> GPIO32   IN4 -> GPIO33
//   GND L298N -> GND ESP32 (WAJIB, ground harus jadi satu)
//   12V L298N <- baterai 3S lewat saklar;  OUT1/OUT2 -> motor kiri, OUT3/OUT4 -> motor kanan
//
// PWM dibatasi 150/255 (~60%) karena motor TT 6 V diberi baterai 3S (sampai 12.6 V).
// Jangan dinaikkan tanpa alasan: motor bisa cepat panas/rusak.
//
// Urutan tes (berulang):
//   1. kiri maju   2. kiri mundur   3. kanan maju   4. kanan mundur   5. dua-duanya maju
// Tiap tahap PWM naik pelan dari 0. CATAT angka PWM saat roda mulai berputar:
// itu deadzone motor, dipakai nanti di kode balancing.
// Kalau "maju" ternyata mundur: tukar dua kabel motor itu, atau ubah BALIK_KIRI/BALIK_KANAN.

#include <Arduino.h>

const int ENA = 25, IN1 = 26, IN2 = 27;   // motor kiri
const int ENB = 13, IN3 = 32, IN4 = 33;   // motor kanan

const bool BALIK_KIRI  = false;
const bool BALIK_KANAN = false;

const int PWM_MAX  = 255;                  // baterai 2S
const int PWM_FREQ = 1000;                 // 1 kHz: deadzone jauh lebih kecil daripada 20 kHz
const int PWM_RES  = 8;                    // 0..255

// API LEDC beda antara Arduino-ESP32 core 2.x dan 3.x
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmMulai() {
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
}
void pwmTulis(int pin, int duty) { ledcWrite(pin, duty); }
#else
const int CH_A = 0, CH_B = 1;
void pwmMulai() {
  ledcSetup(CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA, CH_A);
  ledcAttachPin(ENB, CH_B);
}
void pwmTulis(int pin, int duty) { ledcWrite(pin == ENA ? CH_A : CH_B, duty); }
#endif

// nilai: -PWM_MAX..+PWM_MAX, positif = maju
void setMotor(int pinEN, int pinA, int pinB, int nilai, bool balik) {
  if (balik) nilai = -nilai;
  nilai = constrain(nilai, -PWM_MAX, PWM_MAX);
  digitalWrite(pinA, nilai > 0);
  digitalWrite(pinB, nilai < 0);
  pwmTulis(pinEN, abs(nilai));
}
void motorKiri(int nilai)  { setMotor(ENA, IN1, IN2, nilai, BALIK_KIRI); }
void motorKanan(int nilai) { setMotor(ENB, IN3, IN4, nilai, BALIK_KANAN); }
void berhenti()            { motorKiri(0); motorKanan(0); }

// Naikkan PWM pelan-pelan; arahKiri/arahKanan: +1 maju, -1 mundur, 0 diam
void ramp(const char *nama, int arahKiri, int arahKanan) {
  Serial.printf("\n== %s ==\n", nama);
  for (int pwm = 0; pwm <= PWM_MAX; pwm += 10) {
    motorKiri(arahKiri * pwm);
    motorKanan(arahKanan * pwm);
    Serial.printf("PWM = %d\n", pwm);
    delay(500);
  }
  berhenti();
  delay(1500);
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pwmMulai();
  berhenti();
  Serial.println("Tes motor mulai 3 detik lagi. PASTIKAN RODA TERANGKAT.");
  delay(3000);
}

void loop() {
  ramp("KIRI MAJU",    +1,  0);
  ramp("KIRI MUNDUR",  -1,  0);
  ramp("KANAN MAJU",    0, +1);
  ramp("KANAN MUNDUR",  0, -1);
  ramp("DUA-DUANYA MAJU", +1, +1);
  Serial.println("\nSelesai satu putaran, ulang 5 detik lagi...");
  delay(5000);
}
