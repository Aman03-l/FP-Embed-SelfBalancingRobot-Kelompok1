# Dokumentasi Sistem — Self-Balancing Robot (Kelompok 1)

## Anggota Kelompok

| No | Nama | NRP |
|----|------|-----|
| 1  | Salman Al Ghifary | 5024221003 |
| 2  | Imanuel abimanyu Herlambang | 5024201021 |

**Arsitektur:** Closed-Loop Feedback Control | Dual-Core FreeRTOS ESP32 | Wi-Fi AP Remote (`192.168.4.1`)


## 1. Daftar Alat dan Bahan

| No | Komponen | Spesifikasi | Fungsi |
| :--- | :--- | :--- | :--- |
| 1 | Mikrokontroler | ESP32-WROOM-32E (30-Pin DevKit) | Pengendali utama Dual-Core FreeRTOS (Core 0: Web Server, Core 1: PID 200 Hz) |
| 2 | Sensor IMU | MPU9265 (I2C `0x68`, 400 kHz) | Membaca percepatan & kecepatan sudut pitch |
| 3 | Motor Driver | L298N Dual H-Bridge | Menggerakkan 2 motor DC via sinyal PWM 20 kHz & kontrol arah (jumper `ENA`/`ENB` dilepas) |
| 4 | Aktuator | 2× Motor DC Gearbox + Roda | Penggerak bodi robot (M1 Kiri, M2 Kanan) |
| 5 | Sumber Daya | 4× Baterai AA 1,5 V (6,0 V Seri) | Catu daya langsung ke `VIN` ESP32 dan `+12V_IN` L298N (Common Ground) |

## 2. Arsitektur Sistem (Dual-Core FreeRTOS)

- **Core 0 — Wi-Fi AP & Web Server Remote:**
  - Membuka Access Point Wi-Fi dengan SSID **`Aaa`** dan password **`12345678`** pada IP **`192.168.4.1`**.
  - Menyediakan antarmuka remote HP berbasis HTTP (*press & hold*) untuk **Maju**, **Mundur**, **Kiri**, **Kanan**, **Stop**, **Kalibrasi IMU Otomatis**, dan **Tuning PID Live**.
- **Core 1 — Kontroler PID & Penyesuaian IMU Otomatis (200 Hz / `dt = 5 ms`):**
  - **Auto-Calibration saat nyala (1,5 detik / 300 sampel):** menghitung *gyro bias* (`g_gyroBiasY`) untuk menekan *drift* dan *zero-pitch offset* (`g_pitchZeroOffset`) agar posisi tegak fisik robot otomatis menjadi 0°.
  - **Complementary Filter:** menggabungkan 98% data giroskop dan 2% data akselerometer.
  - **Auto-Trim Dinamis:** menyesuaikan titik seimbang secara halus (±3°) saat robot diam agar tidak meluncur sendiri akibat ketidakseimbangan titik berat.
  - **Auto-Cutoff & Auto-Recovery:** mematikan motor otomatis saat sudut miring >45° (jatuh) dan mengaktifkan kembali kontrol PID saat robot ditegakkan (<15°).

## 3. Skematik Interkoneksi & Netlist Pin

Perbaikan dari skematik awal: jalur **SCL (Pin 3 IMU)** dipisahkan bersih langsung menuju `GPIO22` ESP32 (tidak lagi bersinggungan dengan titik sambungan `GND`).

| Dari (Komponen & Pin) | Ke (Komponen & Pin) | Jalur / Keterangan |
| :--- | :--- | :--- |
| IMU `VCC` | ESP32 `3V3` | Daya logika IMU 3,3 V |
| IMU `GND` | ESP32 `GND` | Common Ground |
| IMU `SCL` | ESP32 `GPIO22` (`D22`) | Bus I2C Clock (`0x68`, 400 kHz) |
| IMU `SDA` | ESP32 `GPIO21` (`D21`) | Bus I2C Data (`0x68`, 400 kHz) |
| ESP32 `GPIO25` (`D25`) | L298N `ENA*` | PWM 20 kHz Motor Kiri (`M1`) |
| ESP32 `GPIO26` (`D26`) | L298N `IN1` | Arah Motor Kiri (`M1`) |
| ESP32 `GPIO27` (`D27`) | L298N `IN2` | Arah Motor Kiri (`M1`) |
| ESP32 `GPIO14` (`D14`) | L298N `ENB*` | PWM 20 kHz Motor Kanan (`M2`) |
| ESP32 `GPIO32` (`D32`) | L298N `IN3` | Arah Motor Kanan (`M2`) |
| ESP32 `GPIO33` (`D33`) | L298N `IN4` | Arah Motor Kanan (`M2`) |
| L298N `OUT1` / `OUT2` | Motor Kiri `M1 (+)` / `M1 (-)` | Output H-Bridge Kanal A |
| L298N `OUT3` / `OUT4` | Motor Kanan `M2 (+)` / `M2 (-)` | Output H-Bridge Kanal B |
| Baterai 4× AA `(+)` | ESP32 `VIN` & L298N `+12V_IN` | Rail Daya `+6V_BAT` |
| Baterai 4× AA `(-)` | ESP32 `GND` & L298N `GND` | Common Ground |

## 4. Prosedur Pengoperasian Remote HP

1. Nyalakan robot sambil **tahan pada posisi tegak selama ±1,5 detik** hingga auto-kalibrasi IMU selesai.
2. Hubungkan Wi-Fi smartphone ke SSID **`Aaa`** dengan password **`12345678`**.
3. Buka browser HP dan akses **`http://192.168.4.1`**.
4. Tekan-tahan tombol **MAJU / MUNDUR / KIRI / KANAN** untuk menggerakkan robot (lepas jari untuk berhenti otomatis), gunakan **Kalibrasi IMU Otomatis** jika ingin menyetel ulang titik 0°, atau sesuaikan `Kp`, `Ki`, `Kd` secara langsung dari menu **Tuning PID Live**.
