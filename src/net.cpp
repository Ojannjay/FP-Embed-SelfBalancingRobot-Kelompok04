// WiFi access point + serial lewat TCP port 23 + salinan teks untuk kotak Serial di web.
//   1. Kotak "Serial" di halaman web (http://192.168.4.1), lengkap dengan kolom kirim perintah.
//   2. TCP port 23 (PuTTY mode Raw ke 192.168.4.1:23), termasuk log CSV percobaan.
// cetak() tidak pernah menunggu jaringan: kalau buffer TCP penuh, baris dibuang (dihitung di txDrop).
#include <WiFi.h>
#include <freertos/stream_buffer.h>
#include <stdarg.h>
#include "bot.h"

static const char *WIFI_SSID = "BalanceBot-K4";
static const char *WIFI_PASS = "kelompok4";
static WiFiServer debugServer(23);

// txBuf: ditulis hanya oleh loop(), dibaca hanya oleh tugasDebug. rxBuf: sebaliknya.
static StreamBufferHandle_t txBuf = nullptr, rxBuf = nullptr;
uint32_t   txDrop = 0;
TickType_t tungguTx = 0;                        // hanya pengiriman log (motor OFF) yang boleh menunggu

const uint32_t KONSOL = 8192;
char     konsol[KONSOL];
uint32_t kTulis = 0;                            // total byte yang pernah ditulis
bool     keKonsol = true;                       // false saat dump log CSV (web punya /log sendiri)

static void tugasDebug(void *) {
  WiFiClient klien;
  uint8_t tmp[256];
  for (;;) {
    WiFiClient baru = debugServer.accept();
    if (baru) { klien.stop(); klien = baru; klien.setNoDelay(true); }   // klien baru menggantikan yang lama
    size_t n = xStreamBufferReceive(txBuf, tmp, sizeof(tmp), pdMS_TO_TICKS(20));
    if (n && klien.connected()) klien.write(tmp, n);                    // boleh macet: ini bukan loop kontrol
    while (klien.connected() && klien.available() && xStreamBufferSpacesAvailable(rxBuf) > 0) {
      uint8_t c = klien.read();
      xStreamBufferSend(rxBuf, &c, 1, 0);
    }
  }
}

bool cetak(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return true;
  if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
  Serial.write((const uint8_t *)buf, n);
  if (keKonsol) {
    for (int i = 0; i < n; i++) konsol[(kTulis + i) % KONSOL] = buf[i];
    kTulis += n;
  }
  if (!txBuf) return true;
  TickType_t tunggu = armed ? 0 : tungguTx;
  if (tunggu == 0 && xStreamBufferSpacesAvailable(txBuf) < (size_t)n) { txDrop++; return false; }
  if (xStreamBufferSend(txBuf, buf, n, tunggu) < (size_t)n) { txDrop++; return false; }
  return true;
}

void cetakJaringan() {
  cetak("# WiFi \"%s\": web http://%s, serial TCP port 23\n", WIFI_SSID, WiFi.softAPIP().toString().c_str());
}

bool netBacaByte(uint8_t &c) { return rxBuf && xStreamBufferReceive(rxBuf, &c, 1, 0) == 1; }

void netMulai() {
  txBuf = xStreamBufferCreate(8192, 1);
  rxBuf = xStreamBufferCreate(256, 1);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  debugServer.begin();
  debugServer.setNoDelay(true);
  if (txBuf && rxBuf) xTaskCreatePinnedToCore(tugasDebug, "debug_tcp", 4096, nullptr, 1, nullptr, 0);
}
