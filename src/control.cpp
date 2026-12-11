// Motor, fusi sensor, hukum kontrol, dan percobaan berskor.
// Semua berjalan di satu task FreeRTOS di core 1, terpisah dari web/WiFi.
// Task ini TIDAK memanggil cetak(): peristiwa dikirim lewat evFlags dan dicetak oleh loop().
//
// Sensor dipilih saat build (lihat imu.h):
//   GY-25   : task polling UART tiap 1 ms; kontrol berjalan tiap ada frame baru (~100 Hz). Laju sudut = turunan sudut.
//   MPU6050 : task berlaju tetap CTRL_HZ; angle dari filter komplementer, laju dari gyro langsung.
#include <math.h>
#include "bot.h"
#include "imu.h"

// ---------- State yang dibagi ----------
volatile float sudut = 0, laju = 0, nP = 0, nI = 0, nD = 0, spGeser = 0, integral = 0;
volatile int   pwmKeluar = 0;
volatile bool  armed = false, imuOk = false, kalibJalan = false;
volatile float rawA[3], rawG[3], sudutAcc = 0;
volatile float biasG[3], biasStd = 0;
volatile int   cmdMaju = 0, cmdBelok = 0;
volatile uint32_t tCmd = 0;
volatile int   tesPwm = 0;
volatile uint32_t tesSampai = 0;
volatile uint8_t evFlags = 0;
volatile bool diagMinta = false, diagSiap = false;
char diagBuf[700];

Sampel   logS[LOG_MAX];
int      logN = 0;
bool     trialAktif = false, trialJatuh = false;
uint32_t trialId = 0, trialN = 0, gapMaksUs = 0, trialJenuh = 0, trialSilang = 0;
float    trialDur = 0, trialSumE2 = 0, trialSumJ = 0, trialSumE = 0, trialMaksE = 0, trialSumPwm = 0;
const char *KOLOM_LOG = "t_ms,error,sp_geser,laju,P,I,D,pwm,dt_ms\n";

// ---------- Motor ----------
static void pwmMulai() {
  ledcAttach(ENA, prm.pwmFreq, PWM_RES);
  ledcAttach(ENB, prm.pwmFreq, PWM_RES);
}
void pwmUbahFreq(int hz) {
  ledcChangeFrequency(ENA, hz, PWM_RES);
  ledcChangeFrequency(ENB, hz, PWM_RES);
}
static void setMotor(int pinEN, int pinA, int pinB, int nilai, bool balik) {
  if (balik) nilai = -nilai;
  nilai = constrain(nilai, -PWM_MAX, PWM_MAX);
  digitalWrite(pinA, nilai > 0);
  digitalWrite(pinB, nilai < 0);
  ledcWrite(pinEN, abs(nilai));
}
void gerak(int nilai, int selisih) {
  setMotor(ENA, IN1, IN2, nilai + selisih, BALIK_A);
  setMotor(ENB, IN3, IN4, nilai - selisih, BALIK_B);
  pwmKeluar = nilai;
}

// ---------- Sudut dan laju sudut (dipakai kedua sensor) ----------
static float angle = 0, rateF = 0;
static bool  angInit = false;

#ifdef IMU_MPU6050
// ---------- MPU6050: pemetaan sumbu + filter komplementer + kalibrasi bias gyro ----------
// "atas" = sumbu sensor yang menunjuk ke atas saat robot tegak, "depan" = sumbu yang menunjuk ke sisi L298N.
// Sudut positif = robot condong ke depan. Laju sudut = gyro pada sumbu n = atas x depan.
static float vUp[3], vFwd[3], vN[3];
static float gBias[3] = {0, 0, 0};              // bias gyro di kerangka sensor (derajat/detik)
static int   kalibN = 0;
static float kSum[3], kSum2[3];
static volatile bool kalibMinta = false;

static void vektorSumbu(int kode, float *v) {
  v[0] = v[1] = v[2] = 0;
  int a = abs(kode) - 1;
  if (a < 0 || a > 2) a = 2;
  v[a] = kode > 0 ? 1.0f : -1.0f;
}
void petaSumbu() {
  vektorSumbu(prm.axUp, vUp);
  vektorSumbu(prm.axFwd, vFwd);
  vN[0] = vUp[1] * vFwd[2] - vUp[2] * vFwd[1];
  vN[1] = vUp[2] * vFwd[0] - vUp[0] * vFwd[2];
  vN[2] = vUp[0] * vFwd[1] - vUp[1] * vFwd[0];
}
static float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

static void fusi(const ImuRaw &r, float dt) {
  float g[3] = {r.g[0] - gBias[0], r.g[1] - gBias[1], r.g[2] - gBias[2]};
  float aUp = dot3(r.a, vUp), aFwd = dot3(r.a, vFwd);
  float thAcc = atan2f(-aFwd, aUp) * 57.29578f;           // condong ke depan = positif
  float rate = dot3(g, vN);
  float norm = sqrtf(r.a[0] * r.a[0] + r.a[1] * r.a[1] + r.a[2] * r.a[2]);
  for (int i = 0; i < 3; i++) { rawA[i] = r.a[i]; rawG[i] = r.g[i]; }
  sudutAcc = thAcc;

  if (!angInit) { angle = thAcc; angInit = true; }
  else {
    angle += rate * dt;
    if (norm > 0.7f && norm < 1.3f) angle += dt / (COMP_TAU + dt) * (thAcc - angle);   // accel dipercaya hanya saat ~1 g
  }
  rateF = prm.gyroLp * rateF + (1.0f - prm.gyroLp) * rate;
  sudut = angle;
  laju = rateF;

  // Kalibrasi bias gyro: rata-rata 1 detik saat motor mati.
  if (kalibMinta && !armed) {
    if (kalibN == 0) { kalibJalan = true; for (int i = 0; i < 3; i++) kSum[i] = kSum2[i] = 0; }
    for (int i = 0; i < 3; i++) { kSum[i] += r.g[i]; kSum2[i] += r.g[i] * r.g[i]; }
    if (++kalibN >= CTRL_HZ) {
      float sd = 0, m[3];
      for (int i = 0; i < 3; i++) {
        m[i] = kSum[i] / kalibN;
        float v = kSum2[i] / kalibN - m[i] * m[i];
        sd = fmaxf(sd, sqrtf(fmaxf(v, 0.0f)));
      }
      biasStd = sd;
      if (sd < 2.0f && fabsf(m[0]) < 30 && fabsf(m[1]) < 30 && fabsf(m[2]) < 30) {
        for (int i = 0; i < 3; i++) { gBias[i] = m[i]; biasG[i] = m[i]; }
        evFlags |= EV_KALIB_OK;
      } else {
        evFlags |= EV_KALIB_GAGAL;
      }
      kalibMinta = false; kalibJalan = false; kalibN = 0;
    }
  } else if (kalibMinta && armed) {
    kalibMinta = false; kalibJalan = false; kalibN = 0;
  }
}
void kontrolKalibrasi() { if (!armed) kalibMinta = true; }
#else
void petaSumbu() {}
void kontrolKalibrasi() {}                      // GY-25: tidak ada gyro mentah, tidak perlu
#endif

// ---------- Percobaan ----------
int barisLog(char *b, size_t n, int k) {
  const Sampel &s = logS[k];
  return snprintf(b, n, "%u,%.2f,%.2f,%.1f,%d,%d,%d,%d,%.1f\n", s.t, s.e / 100.0f, s.spg / 100.0f,
                  s.laju / 10.0f, s.p, s.i, s.d, s.pwm, s.dt / 10.0f);
}
static int16_t i16(float x) { return (int16_t)constrain(x, -32000.0f, 32000.0f); }

static uint32_t trialMulaiMs = 0;
static int trialTanda = 0, trialPwmLalu = 0;

static void trialSelesai(bool jatuh) {
  trialDur = (millis() - trialMulaiMs) / 1000.0f;
  trialJatuh = jatuh;
  trialAktif = false;
  armed = false;
  gerak(0);
  trialId++;
  evFlags |= EV_TRIAL;
}

bool trialMulai() {
  if (!imuOk || kalibJalan || fabsf(sudut - prm.setpoint) > TRIAL_START) return false;
  trialN = 0; trialSumE2 = 0; trialSumJ = 0; trialPwmLalu = 0; trialJatuh = false; logN = 0;
  trialSumE = 0; trialMaksE = 0; trialSumPwm = 0; trialJenuh = 0; trialSilang = 0; trialTanda = 0;
  gapMaksUs = 0; cmdMaju = 0; cmdBelok = 0;
  if (!kontrolArm()) return false;
  trialMulaiMs = millis();
  trialAktif = true;
  return true;
}

// ---------- Arm / disarm ----------
static float vEst = 0, geser = 0;
static uint32_t tArm = 0;

bool kontrolArm() {
  if (!imuOk || kalibJalan || !angInit) return false;
  if (fabsf(sudut - prm.setpoint) > ARM_MAKS) return false;
  integral = 0; vEst = 0; geser = 0;
  tArm = millis();
  armed = true;
  return true;
}
void kontrolDisarm() {
  armed = false;
  trialAktif = false;
  gerak(0);
}

// ---------- Tes motor (perintah t): jalan walau sensor tidak ada ----------
static bool tesAktif() {
  static bool sebelumnya = false;
  bool aktif = !armed && millis() < tesSampai;
  if (aktif) gerak(tesPwm);
  else if (sebelumnya && !armed) gerak(0);
  sebelumnya = aktif;
  return aktif;
}

// ---------- Hukum kontrol (satu langkah per sampel sudut baru) ----------
static void langkah(float dt) {
  uint32_t now = millis();
  float err = angle - prm.setpoint;
  nP = prm.kp * err; nD = prm.kd * rateF;                 // dihitung juga saat motor OFF supaya arah koreksi bisa dicek dengan tangan

  if (!armed) {
    nI = 0; spGeser = 0; integral = 0; vEst = 0; geser = 0;
    gerak(0);
    return;
  }

  // --- Pengaman ---
  if (trialAktif && fabsf(err) > TRIAL_JATUH) { trialSelesai(true); return; }
  if (trialAktif && now - trialMulaiMs >= TRIAL_MS) { trialSelesai(false); return; }
  if (fabsf(err) > SUDUT_JATUH) {                         // jatuh: motor mati dan TERKUNCI sampai Motor ON lagi
    armed = false; gerak(0); evFlags |= EV_JATUH;
    return;
  }

  // --- Target sudut: setpoint + dorongan tombol - redaman kecepatan ---
  if (now - tCmd > 500) { cmdMaju = 0; cmdBelok = 0; }
  geser += constrain(cmdMaju * prm.sudutMaju - geser, -3.0f * dt, 3.0f * dt);
  float sp = prm.setpoint + geser - prm.kv * vEst;
  float e = angle - sp;
  spGeser = sp - prm.setpoint;

  // --- PID: P pada error sudut, D pada laju sudut ---
  nP = prm.kp * e;
  integral = constrain(integral + e * dt, -30.0f, 30.0f);
  nI = prm.ki * integral;
  nD = prm.kd * rateF;
  float out = nP + nI + nD;

  // --- Kompensasi deadzone yang dihaluskan: naik linear 0 -> deadzone saat |out| 0 -> dzBand ---
  float aout = fabsf(out);
  int pwm = 0;
  if (aout > 0.05f) {
    float komp = prm.deadzone * fminf(1.0f, aout / fmaxf(prm.dzBand, 0.1f));
    pwm = min((int)(komp + aout), PWM_MAX);
    if (out < 0) pwm = -pwm;
  }
  pwm = (int)(pwm * constrain((now - tArm) / 300.0f, 0.0f, 1.0f));   // soft start 300 ms

  // --- Estimasi kecepatan roda: PWM lewat filter orde satu (motor DC tanpa encoder) ---
  vEst += (pwm - vEst) * dt / (prm.kvTau + dt);
  gerak(pwm, ARAH_BELOK * cmdBelok * prm.pwmBelok);

  if (trialAktif) {
    float ee = angle - prm.setpoint;
    trialSumE2 += ee * ee;
    trialSumE += ee;
    trialSumPwm += pwm;
    if (fabsf(ee) > trialMaksE) trialMaksE = fabsf(ee);
    if (abs(pwm) >= PWM_MAX) trialJenuh++;
    int tanda = ee > 0.3f ? 1 : (ee < -0.3f ? -1 : trialTanda);   // histeresis 0.3 derajat
    if (trialTanda != 0 && tanda != trialTanda) trialSilang++;
    trialTanda = tanda;
    trialSumJ += abs(pwm - trialPwmLalu);
    trialPwmLalu = pwm;
    if ((trialN % LOG_DIV) == 0 && logN < LOG_MAX) {
      Sampel &s = logS[logN++];
      s.t = (uint16_t)(now - trialMulaiMs);
      s.e = i16(ee * 100.0f); s.spg = i16(spGeser * 100.0f); s.laju = i16(rateF * 10.0f);
      s.p = i16(nP); s.i = i16(nI); s.d = i16(nD); s.pwm = (int16_t)pwm;
      s.dt = (uint16_t)constrain(dt * 10000.0f, 0.0f, 65000.0f);
    }
    trialN++;
  }
}

// ---------- Task ----------
#ifdef IMU_MPU6050
static void tugasKontrol(void *) {
  TickType_t last = xTaskGetTickCount();
  uint32_t tPrev = micros(), tCoba = 0;
  int gagal = 0;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / CTRL_HZ));
    uint32_t t = micros(), dtUs = t - tPrev;
    tPrev = t;
    float dt = constrain(dtUs * 1e-6f, 0.001f, 0.02f);
    bool tes = tesAktif();

    if (!imuOk) {                                         // IMU hilang: motor mati, coba lagi tiap 0.5 detik
      if (armed) { armed = false; trialAktif = false; evFlags |= EV_IMU; }
      if (!tes) gerak(0);
      if (diagMinta) { imuDiagnosa(diagBuf, sizeof(diagBuf)); diagMinta = false; diagSiap = true; }
      if (millis() - tCoba > 500) {
        tCoba = millis();
        if (imuBegin()) { imuOk = true; gagal = 0; angInit = false; }
      }
      continue;
    }
    ImuRaw r;
    if (!imuBaca(r)) {
      if (++gagal >= 10) imuOk = false;                   // 10 kali gagal berturut-turut (50 ms)
      continue;
    }
    gagal = 0;
    if (trialAktif && dtUs > gapMaksUs) gapMaksUs = dtUs;
    fusi(r, dt);
    if (!tes) langkah(dt);
  }
}
#else
static void tugasKontrol(void *) {
  uint32_t tFrameUs = 0, tFrameMs = millis();
  bool ada = false;
  for (;;) {
    vTaskDelay(1);                                        // 1 ms: polling UART, kontrol jalan tiap frame baru
    bool tes = tesAktif();
    uint32_t nowMs = millis();
    float s;
    if (gy25Baca(s)) {
      uint32_t t = micros();
      float dt = ada ? constrain((t - tFrameUs) * 1e-6f, 0.002f, 0.05f) : 0.01f;
      if (trialAktif && ada && t - tFrameUs > gapMaksUs) gapMaksUs = t - tFrameUs;
      tFrameUs = t; tFrameMs = nowMs;
      if (ada) rateF = prm.gyroLp * rateF + (1.0f - prm.gyroLp) * (s - angle) / dt;
      angle = s; sudut = angle; laju = rateF;
      ada = true; angInit = true; imuOk = true;
      if (!tes) langkah(dt);
    } else if (ada && nowMs - tFrameMs > 100) {           // frame berhenti > 100 ms: motor mati
      imuOk = false;
      if (armed) {
        if (trialAktif) trialSelesai(true);
        else { armed = false; evFlags |= EV_IMU; }
      }
      if (!tes) gerak(0);
    }
  }
}
#endif

void kontrolMulai() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pwmMulai();
  gerak(0);
  petaSumbu();
#ifdef IMU_MPU6050
  imuOk = imuBegin();
  kalibMinta = true;                                      // kalibrasi bias gyro 1 detik pertama (robot harus diam)
#else
  delay(1000);                                            // GY-25 butuh waktu bangun
  gy25Mulai();
#endif
  xTaskCreatePinnedToCore(tugasKontrol, "kontrol", 4096, nullptr, 5, nullptr, 1);
}
