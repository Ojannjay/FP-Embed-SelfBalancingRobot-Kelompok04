// BalanceBot K4 - header bersama: pin, batas, parameter, dan state yang dibagi antar modul.
//
// Modul:
//   imu.cpp      MPU6050 lewat I2C
//   control.cpp  motor, fusi sensor, hukum kontrol 200 Hz (task FreeRTOS), percobaan berskor
//   params.cpp   nilai tuning + simpan/muat flash
//   net.cpp      WiFi AP, serial lewat TCP port 23, konsol web, cetak()
//   web.cpp      halaman web dan endpoint-nya (HTML ada di web_page.h)
//   main.cpp     setup/loop, perintah serial
#pragma once
#include <Arduino.h>

// Sensor: GY-25 (UART, bawaan, seperti firmware lama). Untuk MPU6050 (I2C) build env esp32dev_mpu6050 (-DIMU_MPU6050).
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Butuh arduino-esp32 core 3.x (API LEDC baru)"
#endif

// ============ Pin dan motor ============
constexpr int PIN_RX2 = 16, PIN_TX2 = 17;       // GY-25: TX modul -> 16, RX modul -> 17
constexpr int PIN_SDA = 21, PIN_SCL = 22;       // MPU6050 (hanya build IMU_MPU6050)
constexpr int ARAH_SUDUT = -1;                  // GY-25: miring ke depan (sisi L298N) = positif
constexpr int ENA = 25, IN1 = 26, IN2 = 27;     // kanal A L298N
constexpr int ENB = 13, IN3 = 32, IN4 = 33;     // kanal B L298N
constexpr bool BALIK_A = false;                 // balik arah putar motor A
constexpr bool BALIK_B = true;                  // balik arah putar motor B
constexpr int  ARAH_BELOK = 1;                  // ganti -1 kalau tombol kiri/kanan terbalik
constexpr int  PWM_RES = 8, PWM_MAX = 255;

// ============ Waktu dan batas ============
constexpr int   CTRL_HZ      = 200;             // laju loop kontrol
constexpr float SUDUT_JATUH  = 35.0f;           // di luar ini motor mati dan terkunci (derajat dari setpoint)
constexpr float ARM_MAKS     = 12.0f;           // Motor ON hanya diterima kalau robot lebih tegak dari ini
constexpr float COMP_TAU     = 1.0f;            // filter komplementer: detik sebelum accel mengoreksi gyro
constexpr float TRIAL_JATUH  = 25.0f;           // percobaan: dianggap jatuh
constexpr float TRIAL_START  = 4.0f;            // percobaan: harus setegak ini untuk mulai
constexpr uint32_t TRIAL_MS  = 8000;            // percobaan: lama maksimum
constexpr int   LOG_DIV      = 2;               // rekam tiap 2 langkah kontrol = 100 Hz
constexpr int   LOG_MAX      = 860;             // 8 detik x 100 Hz + cadangan

// ============ Parameter tuning ============
// Semua ini bisa diubah lewat perintah serial / halaman web, dan disimpan ke flash dengan Simpan.
struct Params {
  float kp = 12.0f, ki = 0.0f, kd = 0.4f;
#ifdef IMU_MPU6050
  float setpoint = 0.0f;                        // sudut seimbang (derajat); pakai perintah 'e' saat robot dipegang seimbang
#else
  float setpoint = 4.5f;                        // sudut seimbang (derajat); perintah 'e' = pakai sudut sekarang
#endif
  int   deadzone = 80;                          // PWM minimum agar roda mulai berputar
  float dzBand = 20.0f;                         // lebar rampa kompensasi deadzone (satuan output kontrol)
  float kv = 0.006f;                            // redaman kecepatan: menggeser target sudut melawan arah gerak
  float kvTau = 0.4f;                           // konstanta waktu estimasi kecepatan roda dari PWM (detik)
#ifdef IMU_MPU6050
  float gyroLp = 0.5f;                          // filter laju sudut, 0 = mentah, 0.95 = sangat halus (menambah lag)
#else
  float gyroLp = 0.7f;                          // filter laju sudut (turunan sudut GY-25), 0 = mentah, 0.95 = sangat halus
#endif
  float sudutMaju = 1.5f;                       // sudut condong saat tombol maju ditekan
  int   pwmBelok = 40;
  int   pwmFreq = 1000;                         // frekuensi PWM motor (Hz)
  int   axUp = 3;                               // sumbu sensor yang menghadap ke atas: +-1 (X), +-2 (Y), +-3 (Z)
  int   axFwd = 1;                              // sumbu sensor yang menghadap ke depan (sisi L298N)
};
extern Params prm;
void simpanNilai();
void muatNilai();

// ============ State kontrol (ditulis task kontrol, dibaca loop/web) ============
extern volatile float sudut, laju;              // sudut (derajat, + = condong ke depan), laju sudut (derajat/detik)
extern volatile float nP, nI, nD, spGeser;      // suku P, I, D (satuan PWM), pergeseran target sudut
extern volatile float integral;
extern volatile int   pwmKeluar;
extern volatile bool  armed;                    // motor aktif dan menyeimbangkan
extern volatile bool  imuOk, kalibJalan;
extern volatile float rawA[3], rawG[3], sudutAcc;
extern volatile float biasG[3], biasStd;
extern volatile int   cmdMaju, cmdBelok;        // dari tombol web
extern volatile uint32_t tCmd;
extern volatile int   tesPwm;                   // tes motor 2 detik (perintah t)
extern volatile uint32_t tesSampai;
extern volatile uint8_t evFlags;                // peristiwa dari task kontrol untuk dicetak loop
enum : uint8_t { EV_JATUH = 1, EV_IMU = 2, EV_TRIAL = 4, EV_KALIB_OK = 8, EV_KALIB_GAGAL = 16 };
extern uint8_t imuId;
extern volatile bool diagMinta, diagSiap;       // perintah i: diagnosa I2C dijalankan task kontrol, dicetak loop
extern char diagBuf[700];
extern uint8_t imuErr;                          // 0 OK, 1 tidak ada jawaban di 0x68/0x69, 2 gagal menulis konfigurasi
extern uint8_t i2cAda[16], i2cJumlah;           // alamat I2C yang menjawab saat IMU tidak ketemu

void kontrolMulai();                            // mulai IMU + task kontrol
bool kontrolArm();                              // Motor ON; false kalau tidak tegak / IMU belum siap
void kontrolDisarm();                           // Motor OFF
void kontrolKalibrasi();                        // kalibrasi bias gyro (1 detik, robot diam)
void petaSumbu();                               // hitung ulang pemetaan sumbu dari prm.axUp/axFwd
void pwmUbahFreq(int hz);
void gerak(int nilai, int selisih = 0);

// ============ Percobaan berskor ============
struct Sampel { uint16_t t; int16_t e, spg, laju, p, i, d, pwm; uint16_t dt; };
extern Sampel logS[LOG_MAX];
extern int    logN;
extern bool   trialAktif, trialJatuh;
extern uint32_t trialId, trialN, gapMaksUs;
extern float  trialDur, trialSumE2, trialSumJ, trialSumE, trialMaksE, trialSumPwm;
extern uint32_t trialJenuh, trialSilang;
extern const char *KOLOM_LOG;
bool trialMulai();
int  barisLog(char *b, size_t n, int k);

// ============ Jaringan dan konsol ============
bool cetak(const char *fmt, ...);               // USB + konsol web + TCP; hanya boleh dipanggil dari loop()
void cetakJaringan();
void netMulai();
bool netBacaByte(uint8_t &c);                   // satu byte perintah dari klien TCP
extern bool keKonsol;
extern TickType_t tungguTx;
extern uint32_t txDrop;
extern const uint32_t KONSOL;
extern char konsol[];
extern uint32_t kTulis;

// ============ Web ============
void webMulai();
void webProses();

// ============ Perintah (main.cpp) ============
bool setNilai(char c, float v);
void prosesBaris(const char *baris);
extern volatile bool mintaLog;
