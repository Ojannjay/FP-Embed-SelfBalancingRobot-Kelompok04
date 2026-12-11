// Server web (port 80): halaman kontrol, status JSON, unduh log, konsol serial, dan tombol-tombolnya.
#include <WebServer.h>
#include "bot.h"
#include "web_page.h"

static WebServer server(80);

static void kirimStatus() {
  char js[480];
  float rms = trialN ? sqrtf(trialSumE2 / trialN) : 0.0f;
  float jk  = trialDur > 0.05f ? trialSumJ / trialDur : 0.0f;       // perubahan PWM per detik
  snprintf(js, sizeof(js),
           "{\"a\":%.2f,\"w\":%d,\"m\":%d,\"q\":%d,\"p\":%.2f,\"i\":%.2f,\"d\":%.2f,\"s\":%.2f,\"z\":%d,\"n\":%.1f,"
           "\"v\":%.3f,\"y\":%.2f,\"f\":%.2f,\"j\":%.2f,\"b\":%d,\"tr\":%d,\"id\":%u,\"dur\":%.2f,\"rms\":%.2f,"
           "\"jk\":%.0f,\"fell\":%d}",
           (float)sudut, (int)pwmKeluar, armed ? 1 : 0, imuOk ? 1 : 0, prm.kp, prm.ki, prm.kd, prm.setpoint,
           prm.deadzone, prm.dzBand, prm.kv, prm.kvTau, prm.gyroLp, prm.sudutMaju, prm.pwmBelok,
           trialAktif ? 1 : 0, (unsigned)trialId, trialDur, rms, jk, trialJatuh ? 1 : 0);
  server.send(200, "application/json", js);
}

static void kirimLog() {
  // Dikirim bertahap (chunked) supaya tidak perlu satu String besar di heap.
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent(KOLOM_LOG);
  String blok;
  blok.reserve(1200);
  char b[96];
  for (int i = 0; i < logN; i++) {
    barisLog(b, sizeof(b), i);
    blok += b;
    if (blok.length() > 1000) { server.sendContent(blok); blok = ""; }
  }
  if (blok.length()) server.sendContent(blok);
  server.sendContent("");                         // penutup chunked
}

static void kirimKonsol() {
  // Balasan: baris pertama = posisi baru, sisanya teks sejak posisi "dari".
  uint32_t dari = (uint32_t)server.arg("dari").toInt();
  uint32_t awal = kTulis > KONSOL ? kTulis - KONSOL : 0;
  if (dari > kTulis || dari < awal) dari = awal;  // robot restart, atau klien tertinggal jauh
  uint32_t n = kTulis - dari;
  char kepala[16];
  int hk = snprintf(kepala, sizeof(kepala), "%lu\n", (unsigned long)kTulis);
  server.setContentLength(hk + n);
  server.send(200, "text/plain", "");
  server.sendContent(kepala, hk);
  uint32_t a = dari % KONSOL, pertama = min(n, KONSOL - a);
  if (pertama) server.sendContent(konsol + a, pertama);
  if (n > pertama) server.sendContent(konsol, n - pertama);
}

void webMulai() {
  server.on("/", []() { server.send_P(200, "text/html", HALAMAN); });
  server.on("/s", kirimStatus);
  server.on("/log", kirimLog);
  server.on("/serial", kirimKonsol);
  server.on("/k", []() {                          // satu baris perintah Serial dari kotak web
    String c = server.arg("c");
    c.trim();
    if (c.length() == 0 || c.length() > 22 || c[0] == 't') { server.send(400, "text/plain", "salah"); return; }
    cetak("> %s\n", c.c_str());
    prosesBaris(c.c_str());
    server.send(200, "text/plain", "ok");
  });
  server.on("/x", []() { server.send(200, "text/plain", trialMulai() ? "ok" : "tegakkan"); });
  server.on("/save", []() { simpanNilai(); server.send(200, "text/plain", "ok"); });
  server.on("/c", []() {
    String k = server.arg("k");
    bool ok = k.length() == 1 && k[0] != 't' && setNilai(k[0], server.arg("v").toFloat());
    server.send(ok ? 200 : 400, "text/plain", ok ? "ok" : "salah");
  });
  server.on("/d", []() {
    cmdMaju  = constrain(server.arg("f").toInt(), -1, 1);
    cmdBelok = constrain(server.arg("t").toInt(), -1, 1);
    tCmd = millis();
    server.send(200, "text/plain", "ok");
  });
  server.begin();
}

void webProses() { server.handleClient(); }
