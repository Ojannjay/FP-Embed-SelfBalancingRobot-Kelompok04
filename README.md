# Self-Balancing Robot — Kelompok 04

Final Project Praktikum Sistem Tertanam, Departemen Teknik Komputer ITS, semester gasal 2026/2027.

## 1. Judul dan Identitas Kelompok

**Judul:** Self-Balancing Robot dua roda berbasis ESP32 dan GY-25 dengan kendali PID

**Kelompok:** 04

| No | Nama lengkap | NRP |
|---|---|---|
| 1 | Nur Rahman Fauzan | 5024231069 |
| 2 | Andriy Shevtiyan | 5024231080 |
| 3 | Alif Aryo Pradipto | 5024241086 |

## 2. Latar Belakang dan Tujuan

Robot dua roda yang berdiri tegak adalah sistem *inverted pendulum*: titik beratnya berada di atas poros roda, sehingga posisi tegak tidak stabil. Sedikit saja condong, gravitasi memperbesar kemiringan itu, dan tanpa koreksi robot jatuh dalam waktu kurang dari satu detik. Supaya tetap berdiri, roda harus terus digerakkan ke arah robot condong agar titik tumpu kembali ke bawah titik berat. Koreksi ini harus cepat dan berulang, sehingga dibutuhkan sensor sudut, pengendali, dan aktuator yang bekerja dalam satu loop tertutup.

Tujuan proyek ini:

1. Membuat robot dua roda yang mampu berdiri seimbang sendiri dengan kendali PID.
2. Mengendalikan robot (maju, mundur, belok) dari jarak jauh.
3. Mendokumentasikan proses tuning dan kendala teknisnya berdasarkan data yang terekam.

**Target performa.** Target dari panduan adalah robot berjalan maju di lintasan tanpa jatuh. Sampai laporan ini ditulis, yang sudah diuji adalah keseimbangan dasar di tempat (Bagian 6). Jarak tempuh dan kecepatan di lintasan belum diukur karena pengujian lintasan dilakukan saat presentasi.

## 3. Spesifikasi Hardware dan Bill of Materials

| No | Komponen | Spesifikasi | Jumlah | Biaya (Rp) | Keterangan pembelian |
|---|---|---|---|---|---|
| 1 | Mikrokontroler | ESP32 DevKit (esp32dev) | 1 | tidak dibeli | tidak dihitung dalam total |
| 2 | Motor driver | L298N dual H-bridge | 1 | tidak dibeli | tidak dihitung dalam total |
| 3 | Motor DC dan roda | Motor gearbox TT 6 V, rasio 1:48, dual shaft; roda diameter 65 mm | 2 set | tidak dibeli | tidak dihitung dalam total |
| 4 | Holder baterai | 18650 | 1 | tidak dibeli | tidak dihitung dalam total |
| 5 | Saklar | rocker | 1 | tidak dibeli | tidak dihitung dalam total |
| 6 | Kabel jumper | | 1 set | tidak dibeli | tidak dihitung dalam total |
| 7 | Sensor IMU | GY-25 (MPU6050 + mikrokontroler, keluaran sudut lewat UART) | 1 | 90.000 | Akhishop Electronics, 9 Des 2026 |
| 8 | Baterai | Li-ion 18650, dirangkai seri 2S | 2 | 40.000 | Berkat Elektronik, 9 Des 2026 |
| 9 | Paket komponen: papan breakout ESP32 (terminal sekrup), stepdown 5 V, spacer M3, baut dan mur M3 | | 1 paket (4 jenis) | 66.900 | satu kali pembayaran QR ke toko "isee"; harga per jenis tidak dirinci |
| 10 | Sasis | 3 tingkat (T1, T2, T3), cetak 3D PLA | 1 set | 146.076 | PT Sultan Tiga Dimensi Printing, penawaran SQ.2026.12.00074: Rp131.600 + PPN Rp14.476 |
| 11 | Biaya kirim cetak 3D | | 1 | 15.500 | transfer Rp13.000 + biaya admin Rp2.500, 9 Des 2026 |
| | **Total biaya pembelian** | | | **358.476** | |

Total dihitung dari komponen yang dibeli saja (baris 7 sampai 11). Komponen yang tidak dibeli (baris 1 sampai 6) tidak diberi harga, sehingga harga pasarnya tidak masuk total. Bukti pembayaran tersedia untuk semua baris yang dibeli.

Sasis dirancang sendiri dalam tiga tingkat: tingkat 1 untuk motor dan L298N, tingkat 2 untuk ESP32 dan stepdown (GY-25 menempel di sisi bawahnya), tingkat 3 untuk baterai dan saklar. Ukuran rancangan: pelat 128 × 86 mm, lebar total dengan roda sekitar 190 mm, tinggi sekitar 150 mm. **[ISI: ukuran hasil ukur pada robot jadi, bila berbeda]**

![Foto robot dari depan](assets/foto_robot_depan.jpg)

*Gambar 0a. Robot dilihat dari depan: baterai di tingkat 3, ESP32 dan stepdown di tingkat 2, L298N dan motor di tingkat 1.*

![Foto robot dari belakang](assets/foto_robot_belakang.jpg)

*Gambar 0b. Robot dilihat dari belakang.*

## 4. Arsitektur Sistem dan Wiring Diagram

### a. Blok diagram sistem

![Blok diagram sistem](assets/blok_diagram.png)

GY-25 mengirim sudut ke ESP32 lewat UART 100 kali per detik. ESP32 menghitung PID setiap kali satu frame sudut tiba, lalu mengeluarkan PWM dan arah ke L298N. ESP32 juga menjadi hotspot WiFi dan server web untuk remote control, pengubahan parameter, dan pengambilan log.

### b. Skematik rangkaian dan tabel pinout

![Wiring diagram](assets/wiring_diagram.png)

| Dari | Ke | Keterangan |
|---|---|---|
| GY-25 VCC | ESP32 3V3 | daya sensor |
| GY-25 GND | ESP32 GND | |
| GY-25 TX | ESP32 GPIO16 (RX2) | data sudut |
| GY-25 RX | ESP32 GPIO17 (TX2) | perintah mode |
| GY-25 SDA, SCL, B0, RST | tidak disambung | |
| ESP32 GPIO25 | L298N ENA | PWM kanal A |
| ESP32 GPIO26, GPIO27 | L298N IN1, IN2 | arah kanal A |
| ESP32 GPIO13 | L298N ENB | PWM kanal B |
| ESP32 GPIO32, GPIO33 | L298N IN3, IN4 | arah kanal B |
| L298N OUT1/OUT2, OUT3/OUT4 | motor A, motor B | |
| Baterai (+) lewat saklar | L298N 12V dan IN+ stepdown | |
| Stepdown OUT+ (5 V) | ESP32 VIN | daya logika |

Jumper ENA dan ENB pada L298N dilepas supaya kecepatan diatur PWM dari ESP32.

**Pemisahan daya logika dan daya motor.** Baterai 2S (7,4 V nominal) bercabang dua setelah saklar. Cabang pertama langsung ke terminal daya motor L298N. Cabang kedua masuk ke stepdown yang menghasilkan 5 V untuk ESP32, dan GY-25 mengambil 3,3 V dari regulator ESP32. Dengan begitu lonjakan arus motor tidak langsung berada di jalur suplai mikrokontroler dan sensor. Semua ground disatukan.

## 5. Implementasi Metode

### a. Data akuisisi dan filtering

Sensor yang dipakai adalah GY-25, yaitu MPU6050 yang dipasangkan dengan mikrokontroler kecil di modul yang sama. Penggabungan data accelerometer dan gyroscope dilakukan di dalam modul, dan hasilnya dikirim sebagai sudut jadi (yaw, pitch, roll) lewat UART pada 115200 bps, 100 frame per detik. Jadi filter fusi sensor tidak ditulis di firmware ESP32. Algoritma fusi di dalam modul tidak dipublikasikan oleh pembuatnya, sehingga tidak diklaim di laporan ini.

Yang dikerjakan firmware:

- **Parsing frame.** Tiap frame 8 byte: `0xAA`, yaw, pitch, roll (masing-masing 16-bit bertanda, byte tinggi dulu), `0x55`. Nilai dibagi 100 untuk mendapat derajat. Frame dengan byte awal atau akhir yang salah dibuang. Mode kirim otomatis diaktifkan dengan mengirim `0xA5 0x52` saat start.
- **Koreksi pemasangan.** Modul terpasang terbalik di bawah tingkat 2, sehingga roll terbaca di sekitar ±180°. Firmware menggeser nilainya 180° dan membalik tandanya, sehingga condong ke depan bernilai positif dan posisi tegak berada di sekitar +4°.
- **Penghalusan laju sudut.** Suku D membutuhkan laju perubahan sudut. Laju dihitung dari selisih dua frame berurutan lalu dihaluskan dengan low-pass orde satu (`laju = 0,7 × laju_lama + 0,3 × laju_baru`) untuk meredam noise.
- **Pengaman.** Motor dimatikan dan terkunci bila sudut melewati 35° dari setpoint, atau bila data IMU berhenti lebih dari 100 ms. Perintah Motor ON hanya diterima bila robot sudah dalam 12° dari setpoint, dan PWM dinaikkan bertahap selama 300 ms setelah Motor ON (soft start).

### b. Sistem kontrol

Kendali memakai PID pada sudut, dijalankan setiap frame IMU (100 Hz) di satu task FreeRTOS pada core 1, terpisah dari WiFi dan web:

```
sp      = setpoint + geser − KV × vEst
error   = sudut − sp
output  = KP × error + KI × ∫error dt + KD × laju
komp    = DEADZONE × min(1, |output| / DZ_BAND)
PWM     = tanda(output) × min(komp + |output|, 255)
vEst   += (PWM − vEst) × dt / (KV_TAU + dt)
```

- **Kompensasi deadzone bertahap.** Motor TT tidak bergerak pada PWM kecil. Nilai `DEADZONE` ditambahkan ke perintah dengan rampa linear: penuh saat |output| mencapai `DZ_BAND`, dan mengecil menuju nol untuk output kecil, supaya tidak ada lonjakan PWM di sekitar nol.
- **Rem kecepatan (KV).** Robot tidak punya encoder, sehingga kecepatan roda diperkirakan dari PWM yang dikirim (filter orde satu dengan konstanta waktu `KV_TAU`). Perkiraan itu menggeser setpoint melawan arah gerak (`− KV × vEst`) supaya robot tidak melaju terus ke satu arah.
- **Frekuensi PWM 1 kHz.** Lihat Bagian 7 untuk alasannya.
- **Remote control.** Maju dan mundur dilakukan dengan menggeser setpoint sedikit sehingga robot sengaja condong lalu roda mengejar. Belok dilakukan dengan membedakan PWM kedua roda.

**Proses tuning.** Tuning dilakukan lewat halaman web yang disajikan ESP32, tanpa kabel USB. Parameter diubah dari halaman itu, lalu satu percobaan direkam dan dinilai dari lama robot bertahan dan besar ayunannya. Urutannya: KP dinaikkan dulu dengan KD = 0, lalu KD ditambahkan untuk meredam ayunan.

| Tahap | KP | KD | Hasil yang terekam |
|---|---|---|---|
| P saja | 10 | 0 | ayunan membesar, jatuh pada 2,9 s (10 Des) |
| P saja | 8 | 0 | bertahan, ayunan sampai 14,1° |
| PD | 10 | 0,4 | bertahan, ayunan maksimum 5,5° sampai 7,5° |
| PD | 12–13 | 0,3–0,4 | bertahan pada sebagian besar percobaan, 3 kali jatuh |
| PD | 19 | 0,6 | bertahan, ayunan maksimum 13,8° |

**Parameter akhir** (nilai pada halaman tuning saat uji mandiri):

| Parameter | Nilai | Parameter | Nilai |
|---|---|---|---|
| KP | 18 | KV | 0,006 |
| KI | 0 | Tau KV | 0,4 s |
| KD | 0,5 | Filter laju | 0,7 |
| Setpoint | 4,0° | Sudut maju | 1,5° |
| Deadzone | 100 | PWM belok | 40 |
| Lebar rampa (`DZ_BAND`) | 20 | | |

Himpunan nilai ini tidak identik dengan salah satu dari 18 rekaman log (deadzone 100 tidak ada di log; rekaman terdekat adalah percobaan ke-16 dengan KP = 19, KD = 0,6). Pada data yang terekam, error RMS terbaik diperoleh dengan KP = 10, KI = 0, KD = 0,4, setpoint 4,0°.

## 6. Hasil Pengujian dan Data Eksperimen

### a. Grafik respon sudut

Data diambil dari telemetri firmware (bukan Serial Plotter), yaitu sudut, error, suku P/I/D, dan PWM yang direkam ke file log.

![Respon sudut saat menjaga keseimbangan](assets/respon_keseimbangan_pd.png)

*Gambar 1. Error sudut dan perintah PWM pada percobaan ke-11 (KP = 10, KD = 0,4). Robot bertahan selama 13,9 s yang terekam, dengan error RMS 2,50° dan ayunan maksimum 7,5°.*

Robot tidak diam di satu sudut. Ia berayun terus-menerus di sekitar setpoint, dan PWM berpindah antara kira-kira −150 dan +150. Ini *limit cycle* yang berasal dari deadzone motor dan backlash gearbox.

![Perbandingan tuning](assets/perbandingan_tuning.png)

*Gambar 2. Pengaruh tuning terhadap respon. Kiri: P saja dengan KP = 10, robot jatuh pada 2,9 s. Tengah: P saja dengan KP = 8, ayunan besar; bagian datar antara detik ke-5 dan ke-10 adalah saat motor dimatikan. Kanan: PD dengan KP = 10 dan KD = 0,4. Garis putus-putus adalah batas jatuh 25°.*

**Perbandingan sudut raw dan filtered tidak tersedia.** GY-25 hanya mengeluarkan sudut hasil fusi, dan data mentah accelerometer serta gyroscope tidak direkam.

### b. Tabel pengujian keseimbangan dasar

Sesuai arahan asisten, tabel ini berisi hasil pengujian keseimbangan dasar, bukan pengujian di lintasan. Data berasal dari 18 file log tanggal 11 Desember 2026. Tiap file merekam sekitar 15 s. "Tegak" adalah lama robot bertahan sebelum error melewati 25°. KP dan KD dihitung ulang dari kolom suku P dan D di log.

| No | Jam | KP | KD | Setpoint (°) | Motor ON (s) | Tegak (s) | Error RMS (°) | Error maks (°) | Status |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 16:35:55 | 8 | 0,0 | 4,5 | 5,4 | 5,4 | 2,28 | 7,3 | bertahan |
| 2 | 16:36:13 | 8 | 0,0 | 4,5 | 3,7 | 3,7 | 2,67 | 9,3 | bertahan |
| 3 | 16:36:32 | 8 | 0,0 | 4,5 | 10,2 | 10,2 | 5,06 | 14,1 | bertahan |
| 4 | 16:51:15 | 10 | 0,4 | 4,0 | 11,5 | 11,5 | 1,87 | 5,5 | bertahan |
| 5 | 16:53:52 | 8 | 0,4 | 4,0 | 14,8 | 14,8 | 3,27 | 11,7 | bertahan |
| 6 | 16:58:16 | 12 | 0,4 | 4,0 | 14,7 | 14,7 | 3,38 | 14,7 | bertahan |
| 7 | 16:59:55 | 12 | 0,4 | 4,0 | 14,7 | 11,5 | 3,66 | 28,9 | jatuh |
| 8 | 17:15:23 | 12 | 0,3 | 4,5 | 14,8 | 5,2 | 6,52 | 58,6 | jatuh |
| 9 | 17:36:09 | 12 | 0,3 | 4,0 | 14,8 | 14,8 | 3,19 | 13,8 | bertahan |
| 10 | 17:37:37 | 12 | 0,3 | 4,0 | 14,8 | 14,8 | 3,36 | 15,5 | bertahan |
| 11 | 17:58:38 | 10 | 0,4 | 4,0 | 13,9 | 13,9 | 2,50 | 7,5 | bertahan |
| 12 | 18:00:26 | 12 | 0,3 | 4,0 | 14,1 | 14,1 | 2,68 | 9,0 | bertahan |
| 13 | 18:04:31 | 12 | 0,4 | 4,0 | 14,6 | 14,6 | 3,39 | 15,3 | bertahan |
| 14 | 18:09:56 | 13 | 0,4 | 4,0 | 14,5 | 14,5 | 2,81 | 8,1 | bertahan |
| 15 | 18:14:05 | 13 | 0,4 | 4,0 | 11,3 | 5,4 | 3,79 | 26,6 | jatuh |
| 16 | 18:20:12 | 19 | 0,6 | 4,0 | 11,4 | 11,4 | 3,35 | 13,8 | bertahan |
| 17 | 18:27:26 | 13 | 0,4 | 4,0 | 14,1 | 14,1 | 4,91 | 22,4 | bertahan |
| 18 | 18:34:55 | 12 | 0,4 | 4,0 | 14,2 | 14,2 | 4,74 | 13,0 | bertahan |

Ringkasan: robot bertahan pada 15 dari 18 rekaman dan jatuh pada 3 rekaman. Data lengkap ada di `assets/ringkasan_percobaan.csv`.

**Keterangan status robot:**

- **Berdiri:** robot sudah bisa berdiri sendiri tanpa dipegang, tetapi belum stabil terus-menerus. Pada uji mandiri dengan parameter akhir, robot bertahan sekitar 5 sampai 6 detik dan sering goyang. Angka ini berasal dari pengamatan langsung, bukan dari log. Kolom "Tegak" pada tabel di atas adalah lama rekaman log, sehingga kedua angka tidak diukur dengan cara yang sama dan tidak dibandingkan langsung. Log juga tidak mencatat apakah robot disentuh tangan selama rekaman.
- **Bergerak:** gerak maju sudah bisa dilakukan lewat remote control di halaman web. Belok belum bisa. Gerak mundur baru dicoba beberapa kali dan masih terjadi secara otomatis, belum terkendali dari remote. Tidak ada data log untuk gerak maju maupun mundur.

## 7. Analisis Kendala dan Evaluasi

| Kendala | Yang teramati | Solusi yang diterapkan |
|---|---|---|
| Deadzone motor sangat besar | Pada PWM 20 kHz roda baru bergerak di PWM 180 dari 255, sehingga rentang kendali hanya sekitar 75 langkah | Frekuensi PWM diturunkan ke 1 kHz. Roda mulai bergerak di sekitar PWM 100 (roda terangkat). Sisa deadzone dikompensasi di firmware |
| Sensor berbeda dari rencana | Modul yang didapat GY-25 (UART), bukan GY-521 (I2C) | Kode pembacaan diganti menjadi parser frame UART; dudukan di sasis tidak dipakai dan modul ditempel di bawah tingkat 2 |
| Modul IMU terpasang terbalik | Roll terbaca di sekitar ±180° dan meloncat dari −179° ke +179° | Nilai digeser 180° di firmware sehingga menjadi sudut kecil di sekitar nol |
| Nilai bawaan firmware tidak aman | Setelah ESP32 reset, deadzone kembali ke 180 dan motor membanting ±255 tiap sampel; robot jatuh dan baterai terlepas | Nilai bawaan diperbaiki, parameter disimpan ke flash, motor selalu OFF saat boot, baterai diikat ke sasis |
| Kabel USB mengganggu saat tuning | Kabel menarik robot dan ESP32 reset tiap Serial Monitor dibuka | Tuning dan pengambilan log dipindah ke WiFi lewat halaman web |
| Ayunan terus-menerus (limit cycle) | Robot berayun ±5° dengan PWM berpindah ±150 (Gambar 1) | KD ditambahkan sehingga ayunan maksimum turun dari 14° (P saja) menjadi 5–8°. Belum hilang sepenuhnya |
| Tidak ada umpan balik kecepatan roda | Tanpa encoder, robot cenderung melaju ke satu arah sampai motor mencapai batas | Rem kecepatan KV = 0,006 (tau 0,4 s) dipakai pada parameter akhir, KI = 0. Pengaruh KV secara terpisah belum dievaluasi |
| Kemampuan pulih terbatas | Pada 3 dari 18 rekaman error melewati 25° dan robot tidak pulih | Belum terselesaikan. Dugaan penyebab: kecepatan motor TT dan tegangan baterai 2S; tegangan baterai di bawah beban belum diukur |

Evaluasi: kendala terbesar ada di aktuator, bukan di algoritma. Motor TT memiliki deadzone dan backlash yang besar, dan driver L298N mengurangi tegangan yang sampai ke motor. Untuk pengembangan berikutnya, motor dengan encoder dan driver dengan rugi tegangan lebih kecil akan memberi perbaikan paling besar.

## 8. Kesimpulan dan Video Demonstrasi

- Robot mampu menjaga keseimbangan dengan kendali PD: bertahan pada 15 dari 18 rekaman berdurasi sekitar 15 s, dengan error RMS terbaik 1,87° sampai 2,50°.
- Robot sudah bisa berdiri sendiri, tetapi belum stabil terus-menerus. Pada uji mandiri dengan parameter akhir (KP = 18, KD = 0,5) robot bertahan sekitar 5 sampai 6 detik dan sering goyang.
- Robot belum diam sempurna; masih ada ayunan terus-menerus sekitar ±5° akibat deadzone dan backlash motor.
- Menurunkan frekuensi PWM dari 20 kHz ke 1 kHz adalah perubahan yang paling berpengaruh terhadap deadzone.
- Menambahkan KD mengubah respon dari ayunan yang membesar lalu jatuh menjadi ayunan terbatas.
- Performa di lintasan (jarak dan waktu tempuh) belum diukur.
- Gerak maju lewat remote control web sudah bisa dilakukan. Belok belum bisa, dan gerak mundur baru dicoba beberapa kali serta masih otomatis (belum terkendali dari remote). Pengembangan berikutnya adalah membuat belok dan mundur bekerja.

**Video demonstrasi:** [Demo robot Kelompok 4 ](https://drive.google.com/file/d/197nw2Z6UE3FVNdmP6JKc_4cgyAwEDv2A/view?usp=drive_link)

## Struktur Repositori

```
FP-Embed-SelfBalancingRobot-Kelompok04/
├── src/      # firmware ESP32: main.cpp (setup, perintah serial), control.cpp (PID, motor, percobaan), imu_gy25.cpp (parser GY-25),
│             # params.cpp (simpan ke flash), net.cpp + web.cpp + web_page.h (WiFi, halaman web), bot.h (pin dan parameter)
├── test/     # tes_imu_gy25.cpp (cek sudut dan offset IMU), tes_motor_l298n.cpp (cek arah dan deadzone PWM)
├── assets/   # blok diagram, wiring diagram, foto robot, grafik respon, ringkasan percobaan
└── README.md
```
