# R2PB — Robot Pencari Buku Perpustakaan

Proyek **R2PB (Robot Pencari Buku Perpustakaan)** berbasis **ESP32** untuk
membantu pencarian dan pengantaran buku di perpustakaan. Robot bergerak
mengikuti lintasan, menerima target rak dari web melalui **Pusher WebSocket**,
berhenti di rak tujuan, lalu kembali ke BASE secara otomatis.

Repositori ini berisi:

- **Firmware ESP32** (C++ / Arduino Framework / PlatformIO) dengan arsitektur
  dual-core FreeRTOS: Core 0 untuk komunikasi IoT, Core 1 untuk navigasi.
- **Dashboard monitoring Python** (`test.py`, Tkinter) untuk visualisasi misi,
  telemetri, baterai, motor, sensor garis, dan mini-map lintasan.

---

## Fitur Utama

### Firmware ESP32

- **Navigasi multi-waypoint** dengan 4 rute (`A`, `B`, `C`, `D`) berbasis
  encoder dan gyroscope.
- **PD Controller** untuk menjaga robot berjalan lurus (`KP_STRAIGHT`,
  `KD_STRAIGHT`).
- **Kalibrasi sudut absolut (`ALIGN_GRID`)** dengan metode *verify-and-hold*:
  robot mengunci sudut ke grid `0° / 90° / 180° / -90°` dengan toleransi 1°.
- **Pivot 2-stage braking** untuk mengurangi overshoot saat berbelok.
- **Dynamic Auto-Reverse**: rute hanya ditulis untuk fase pergi; fase pulang
  dibaca otomatis secara terbalik (termasuk U-turn dan pembalikan arah pivot).
- **Validasi checkpoint ganda**: odometri encoder + 5 sensor garis TCRT5000.
- **Blind forward** setelah checkpoint dan saat keluar rak untuk sinkronisasi
  posisi.
- **Watchdog navigasi**: timeout drive, timeout pivot, dan validasi data IMU.
- **Emergency STOP** dari web pada state navigasi mana pun.
- **Komunikasi IoT**:
  - WiFi STA dengan auto-reconnect.
  - WebSocket SSL ke Pusher untuk menerima perintah rak.
  - HTTP heartbeat berkala berisi state, rute aktif, dan progres misi.
- **Arsitektur dual-core FreeRTOS** dengan queue antar-core.

### Dashboard Python (`test.py`)

- Tampilan monitoring tema gelap dengan status operasional robot.
- **Dual-power monitor**: baterai ESP32 (7.4V 2S) dan motor (14.8V 4S) beserta
  grafik volatilitas dan peringatan baterai lemah.
- **Simulasi pencarian buku** dari database lokal dan pemetaan ke rak tujuan.
- **Mini-map lintasan DFRobot** dengan animasi robot dan pencarian jalur BFS.
- Telemetri PWM motor kiri/kanan dan status 5 channel sensor garis.
- Panel monitor pesan API RX/TX, log terminal live, statistik misi, dan reset.
- Alur misi: cari buku → START MISSION → robot tiba di rak → konfirmasi buku
  diambil → robot kembali ke BASE.

> Catatan: `test.py` saat ini merupakan **simulator/dashboard standalone**.
> Data baterai, PWM, sensor, dan pergerakan robot disimulasikan di sisi Python
> dan belum terhubung langsung ke firmware ESP32.

---

## Arsitektur Sistem

```text
┌─────────────────────────┐        WebSocket (Pusher)        ┌──────────────────────────┐
│   Web / Dashboard       │ ───────────────────────────────▶ │  ESP32 — Core 0          │
│   (target rak / STOP)   │ ◀─────────────────────────────── │  Communicator            │
└─────────────────────────┘        HTTP Heartbeat            │  WiFi + WebSocket + HTTP │
                                                              └────────────┬─────────────┘
                                                                           │ FreeRTOS Queue
                                                                           ▼
                                                              ┌──────────────────────────┐
                                                              │  ESP32 — Core 1          │
                                                              │  Navigator (FSM)         │
                                                              │  Motor, Encoder, GY-25,  │
                                                              │  Sensor TCRT5000         │
                                                              └──────────────────────────┘
```

### Pembagian Core

| Core | Task | Prioritas | Stack | Periode |
|------|------|-----------|-------|---------|
| Core 0 | `taskCommunicator` | 1 | 10 KB | 50 ms (20 Hz) |
| Core 1 | `taskNavigator` | 2 | 6 KB | 10 ms (100 Hz) |

Komunikasi antar-core memakai dua FreeRTOS queue:

- `xCommandQueue` — Core 0 → Core 1 (perintah rute / `STOP`)
- `xStatusQueue` — Core 1 → Core 0 (state, rute aktif, progres)

`loop()` Arduino sengaja diparkir; seluruh logika berjalan di dalam task.

---

## Struktur Repositori

```text
R2PB-SEMESTER2/
├── platformio.ini              # Konfigurasi PlatformIO (board esp32dev)
├── include/
│   └── config.h                # Pin map, parameter kontrol, rute, kredensial
├── src/
│   └── main.cpp                # Firmware: motor, sensor, encoder, IMU, FSM, IoT
├── test.py                     # Dashboard monitoring & simulasi (Tkinter)
├── test/README                 # Placeholder test PlatformIO
├── lib/README                  # Placeholder library PlatformIO
├── .vscode/extensions.json     # Rekomendasi ekstensi PlatformIO IDE
├── R2PB v2.code-workspace      # Workspace VS Code (path lokal)
└── .gitignore
```

---

## Hardware dan Pin Mapping

Target board: **ESP32-WROOM-32D (ESP32 klasik)**, board PlatformIO `esp32dev`.

### Motor Driver L298N

| Fungsi | GPIO |
|--------|------|
| Motor kiri ENA (PWM) | 32 |
| Motor kiri IN1 | 33 |
| Motor kiri IN2 | 25 |
| Motor kanan IN3 | 26 |
| Motor kanan IN4 | 14 |
| Motor kanan ENB (PWM) | 27 |

- PWM memakai LEDC: channel 0 (kiri), channel 1 (kanan), frekuensi 1000 Hz,
  resolusi 8-bit (duty 0–255).
- Polaritas motor terpasang terbalik secara fisik sehingga perintah maju
  menggunakan nilai negatif pada `setMotor()`.

### Sensor Garis 5 Channel (TCRT5000)

| Sensor | GPIO |
|--------|------|
| S1 | 13 |
| S2 | 34 |
| S3 | 35 |
| S4 | 36 |
| S5 | 39 |

- Aktif saat level `LOW`.
- Dipakai untuk validasi checkpoint (dianggap valid jika kelima sensor aktif).

### Encoder JGA25-370

| Encoder | Pin A | Pin B |
|---------|-------|-------|
| Kiri | 18 | 23 |
| Kanan | 21 | 22 |

- Interrupt dipasang pada channel A masing-masing encoder.
- Pulsa dihitung secara kuadratur dan dilindungi critical section.

### IMU GY-25

| Fungsi | Pin / Nilai |
|--------|-------------|
| UART | Serial2 |
| RX2 (dari GY-25 TX) | 16 |
| TX2 (ke GY-25 RX) | 17 |
| Baudrate | 115200 |
| Format | ASCII `#YPR=Yaw,Pitch,Roll` |
| Timeout data | 1000 ms |

---

## Konfigurasi (`include/config.h`)

Semua pin, parameter kontrol, dan rute berada di `include/config.h`.

### Parameter Navigasi Utama

| Parameter | Nilai default | Keterangan |
|-----------|---------------|------------|
| `GYRO_OFFSET` | `15.0f` | Kompensasi pemasangan fisik sensor |
| `KP_STRAIGHT` | `12.5f` | Gain proporsional kemudi lurus |
| `KD_STRAIGHT` | `8.0f` | Gain derivatif kemudi lurus |
| `MOTOR_DRIVE_SPEED` | `180` | PWM berjalan |
| `ALIGN_SPEED_FIXED` | `125` | PWM koreksi sudut halus |
| `PIVOT_ROUGH_TOLERANCE_DEG` | `5.0f` | Ambang selesai pivot kasar |
| `ALIGN_LOCK_TOLERANCE_DEG` | `1.0f` | Toleransi sudut terkunci |
| `ALIGN_HOLD_MS` | `1000` | Waktu wajib bertahan di toleransi |
| `ALIGN_TIMEOUT_MS` | `2000` | Timeout mencari sudut grid |
| `ALIGN_SETTLE_MS` | `1000` | Jeda redam inersia |
| `BLIND_FORWARD_MS` | `500` | Maju ekstra setelah checkpoint |
| `CHECKPOINT_DELAY_MS` | `10000` | Jeda non-blocking di checkpoint |
| `ODOMETRY_ARM_THRESHOLD` | `0.30f` | Ambang aktifnya validasi sensor |
| `DRIVE_TIMEOUT_MS` | `8000` | Watchdog segmen maju |
| `PIVOT_TIMEOUT_MS` | `4000` | Watchdog pivot kasar |
| `HEARTBEAT_INTERVAL_MS` | `5000` | Interval heartbeat HTTP |

### Rute Navigasi (`ALL_ROUTES`)

Rute di array hanya berisi **fase pergi** (Start → Rak). Setelah checkpoint
rak selesai, firmware otomatis melakukan U-turn dan membaca rute terbalik untuk
fase pulang.

| Rute | Jumlah Node | Keterangan |
|------|-------------|------------|
| `A` | 7 | Belok pertama ke kanan (`-90°`) |
| `B` | 7 | Belok pertama ke kiri (`+90°`) |
| `C` | 13 | Rute memutar dengan beberapa belokan |
| `D` | 13 | Rute memutar dengan arah berlawanan dari C |

Setiap node memakai salah satu tipe perintah:

- `CMD_FORWARD_ENCODER` — maju berdasarkan target pulsa encoder.
- `CMD_PIVOT_GY25` — pivot relatif terhadap sudut grid absolut.
- `CMD_FORWARD_TO_RACK` — maju ke rak dengan validasi checkpoint ganda.

---

## Cara Kerja State Machine (FSM)

```text
IDLE
  │ perintah rute
  ▼
READ_NEXT_NODE ◀────────────────────────────┐
  │                                         │
  ├─ CMD_FORWARD_ENCODER ─▶ DRIVE_ENCODER ─┤
  │                              │          │
  │                              ▼          │
  │                         (opsional)      │
  │                         ALIGN_GRID      │
  │                                         │
  ├─ CMD_PIVOT_GY25 ─▶ PIVOT_GY25 ─▶ ALIGN_GRID ─┘
  │
  └─ CMD_FORWARD_TO_RACK ─▶ DRIVE_OPTICAL
                                   │ checkpoint tervalidasi
                                   ▼
                            CHECKPOINT_DELAY (10 s)
                                   │
                     ┌─────────────┴─────────────┐
                     ▼                           ▼
             U-Turn + fase pulang        checkpoint START selesai
                     │                           │
                     └──────▶ READ_NEXT_NODE ────┘
                                   │ index < 0
                                   ▼
                          U-Turn markas → IDLE
```

### State yang Tersedia

| State | Fungsi |
|-------|--------|
| `IDLE` | Menunggu perintah rute dari Core 0 |
| `READ_NEXT_NODE` | Membaca node rute aktif dan melakukan translasi saat fase pulang |
| `DRIVE_ENCODER` | Maju lurus dengan PD controller sampai target pulsa tercapai |
| `PIVOT_GY25` | Pivot kasar 2-stage braking menuju sudut target |
| `ALIGN_GRID` | Verify-and-hold sudut absolut ke grid 0/90/180/-90 |
| `DRIVE_OPTICAL` | Maju ke rak + validasi ganda odometri dan 5 sensor garis |
| `CHECKPOINT_DELAY` | Jeda non-blocking 10 detik di checkpoint |
| `ERROR` | Watchdog error; motor berhenti dan menunggu perintah reset |

### Dynamic Auto-Reverse

Saat fase pulang (`g_isReturning = true`), node rute dibaca dari indeks terakhir
ke indeks 0 dengan aturan translasi:

- `CMD_FORWARD_TO_RACK` → `CMD_FORWARD_ENCODER`
- `CMD_PIVOT_GY25` → sudut dikali `-1` (kiri ↔ kanan)
- Node indeks 0 diubah menjadi `CMD_FORWARD_TO_RACK` agar robot berhenti dan
  memvalidasi checkpoint START lagi.

Setelah rute pulang selesai, robot melakukan U-turn akhir untuk menghadap depan
sebelum kembali ke `IDLE`.

---

## Komunikasi IoT

### Perintah dari Web (WebSocket / Pusher)

- ESP32 terhubung ke WebSocket SSL Pusher dan subscribe ke channel
  `r2pb-channel`.
- Event yang diterima: `App\Events\RobotCommandSent` atau `RobotCommandSent`.
- Payload JSON bertingkat berisi field `kode_rak` (nama rute, misalnya `A`,
  `B`, `C`, `D`, atau `STOP`).
- Perintah diteruskan ke Core 1 melalui `xCommandQueue`.

### Heartbeat HTTP

Setiap 5 detik firmware mengirim `POST` ke endpoint heartbeat dengan header
`X-Robot-Key`. Body JSON berisi:

```json
{
  "device_id": "<ROBOT_DEVICE_ID>",
  "state": 0,
  "route_progress": 40,
  "active_route": "A"
}
```

`state` merupakan indeks enum `RobotState`.

---

## Menjalankan Proyek

### 1. Firmware ESP32 (PlatformIO)

Prasyarat:

- PlatformIO Core (`pio`) atau ekstensi PlatformIO IDE di VS Code.
- Board ESP32 devkit dengan koneksi USB.
- Library akan diunduh otomatis dari `platformio.ini`:
  - `bblanchon/ArduinoJson@^7.2.2`
  - `links2004/WebSockets@^2.6.1`

Perintah umum:

```bash
# Build firmware
pio run

# Upload ke board
pio run -t upload

# Monitor serial 115200 baud
pio device monitor -b 115200
```

Atau gunakan tombol Build / Upload / Monitor pada PlatformIO IDE.

### 2. Dashboard Python

Prasyarat: Python 3 dengan modul `tkinter`.

```bash
python3 test.py
```

Jika `tkinter` belum tersedia di Linux:

```bash
sudo apt install python3-tk
```

Dashboard membutuhkan lingkungan grafis (X11/Wayland).

---

## Alur Misi

1. ESP32 boot, Core 0 menghubungkan WiFi dan WebSocket; Core 1 menginisialisasi
   motor, sensor, encoder, dan IMU.
2. Web mengirim target rak (`kode_rak`) melalui Pusher atau `STOP` untuk darurat.
3. Core 1 menjalankan FSM rute: maju sesuai encoder, pivot dengan GY-25,
   penyikuan sudut absolut, dan berhenti di checkpoint rak.
4. Setelah checkpoint rak tervalidasi dan jeda 10 detik selesai, robot
   melakukan U-turn otomatis dan menjalankan rute pulang secara terbalik.
5. Robot berhenti di checkpoint START, U-turn akhir, lalu kembali ke `IDLE`.
6. Selama misi, Core 0 mengirim heartbeat status ke server.

---

## Keamanan dan Catatan Penting

- **Kredensial masih hardcoded** di `include/config.h`: SSID/password WiFi,
  `ROBOT_SECRET_KEY`, `PUSHER_APP_KEY`, dan `PUSHER_APP_SECRET`. Repositori ini
  publik, jadi segera **rotasi kredensial** dan pindahkan ke mekanisme rahasia
  (file `.env`, build flags, atau secrets) sebelum dipakai di produksi.
- Firmware memakai `secureClient.setInsecure()` pada heartbeat HTTPS sehingga
  validasi sertifikat TLS dilewati.
- Nilai `GYRO_OFFSET`, gain PD, kecepatan motor, dan target pulsa rute perlu
  dikalibrasi ulang sesuai kondisi fisik robot dan lintasan.
- `test.py` adalah simulator/dashboard UI dan belum membaca data serial atau API
  secara langsung dari ESP32.
- `R2PB v2.code-workspace` masih berisi path lokal Windows; sesuaikan path
  folder jika membuka workspace di mesin lain.
- Belum tersedia automated test; folder `test/` masih berisi placeholder
  PlatformIO. Verifikasi minimal dilakukan dengan `pio run` dan pengujian
  manual di lintasan.
