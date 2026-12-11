// Sensor sudut. Dua pilihan, dipilih saat build:
//   GY-25  (bawaan): UART2 GPIO16/17, frame 8 byte berisi sudut roll. Tidak ada gyro mentah.
//   MPU6050 (-DIMU_MPU6050): I2C, akselerasi + gyro mentah.
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef IMU_MPU6050
struct ImuRaw { float a[3]; float g[3]; };
bool imuBegin();                          // inisialisasi I2C + sensor; false kalau sensor tidak menjawab
bool imuBaca(ImuRaw &r);                  // satu pembacaan 14 byte; false kalau I2C gagal
void imuDiagnosa(char *buf, size_t n);    // diagnosa bus I2C (level pin + pindai pasangan pin) ke teks
#else
void gy25Mulai();                         // buka UART2 dan minta modul mengirim sudut terus-menerus
bool gy25Baca(float &sudutDeg);           // true kalau ada frame baru; sudutDeg = sudut terakhir (+ = condong ke depan)
#endif
