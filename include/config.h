#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// ============================================================
// NAVARA R2PB V2 — config.h  (REVISI: V6.6 STABLE + AUTO-REVERSE)
// Target Hardware : ESP32-WROOM-32D (ESP32 Klasik)
// Board PIO       : esp32dev
// Arsitektur      : 2-File System (config.h + main.cpp)
// Referensi       : mappingfixv2.ino (Hybrid Mapping Tool V6.6 STABLE)
//
// PERUBAHAN BESAR DARI VERSI SEBELUMNYA:
//   - GYRO_OFFSET (trim fisik pemasangan sensor) dikurangkan dari raw
//     yaw SEBELUM normalisasi, di imuUpdate().
//   - Kemudi maju: P-Controller -> PD-Controller (tambah KD_STRAIGHT).
//   - State BARU RobotState::ALIGN_GRID — "Verify-and-Hold": sebelum
//     MAJU dan setelah PIVOT KASAR, sasis dikunci ke grid absolut
//     (0/90/180/-90) dengan toleransi 1.0°, wajib bertahan 1000ms,
//     timeout 2000ms kalau hunting, lalu smart-delay 2000ms peredam
//     inersia (imuUpdate() tetap jalan selama delay ini).
//   - Pivot kasar: 2-stage braking (30°->setengah speed, 10°->60 flat,
//     5°->serahkan ke ALIGN_GRID).
//   - RobotState::RETURN_HOME/AT_DESTINATION masih TIDAK ADA (dihapus
//     sejak revisi sebelumnya). SEKARANG rute pulang juga tidak perlu
//     ditulis manual — FSM men-translasi & membaca array SECARA
//     TERBALIK secara otomatis (Dynamic Auto-Reverse). Lihat bagian 10.
// ============================================================

// ------------------------------------------------------------
// 1. PIN DEFINITIONS — MOTOR (SUDAH DISOLDER, JANGAN DIUBAH)
// ------------------------------------------------------------
#define MOTOR_LEFT_ENA   32   // PWM kiri  (LEDC channel)
#define MOTOR_LEFT_IN1   33
#define MOTOR_LEFT_IN2   25
#define MOTOR_RIGHT_IN3  26
#define MOTOR_RIGHT_IN4  14
#define MOTOR_RIGHT_ENB  27   // PWM kanan (LEDC channel)

// ------------------------------------------------------------
// 2. PIN DEFINITIONS — SENSOR OPTIK (5x TCRT5000, S1..S5)
// ------------------------------------------------------------
#define PIN_SENSOR_S1    13
#define PIN_SENSOR_S2    34
#define PIN_SENSOR_S3    35
#define PIN_SENSOR_S4    36
#define PIN_SENSOR_S5    39

#define SENSOR_ON_LEVEL  LOW  // "hitam" = LOW, sesuai mappingfixv2.ino

// ------------------------------------------------------------
// 2b. PIN DEFINITIONS — ENCODER (JGA25-370, kuadratur A/B per roda)
// ------------------------------------------------------------
#define ENCODER_KIRI_A    18
#define ENCODER_KIRI_B    23
#define ENCODER_KANAN_A   21
#define ENCODER_KANAN_B   22

// ------------------------------------------------------------
// 2c. PIN DEFINITIONS — IMU GY-25 (Hardware Serial2, MODE ASCII)
// ------------------------------------------------------------
#define IMU_RX2_PIN       16   // ESP32 RX2 <- GY-25 TX
#define IMU_TX2_PIN       17   // ESP32 TX2 -> GY-25 RX
#define IMU_BAUDRATE      115200
#define IMU_TIMEOUT_MS    1000 // Tanpa paket ASCII valid > ini -> ERROR

// Kompensasi pemasangan fisik sensor — dikurangkan dari raw yaw SEBELUM
// normalisasi -180..180 (Aturan 2). Nilai dari mappingfixv2.ino tervalidasi.
#define GYRO_OFFSET        15.0f

// ------------------------------------------------------------
// 3. LEDC PWM CONFIG — ESP32 Klasik (ledcSetup/ledcAttachPin/ledcWrite)
// ------------------------------------------------------------
#define LEDC_CH_LEFT      0
#define LEDC_CH_RIGHT     1
#define LEDC_FREQ_HZ      1000
#define LEDC_RESOLUTION   8      // 8-bit -> duty cycle 0..255

// ------------------------------------------------------------
// 4. KEMUDI MAJU — PD-Controller dari GY-25 (bukan lagi P-only)
// ------------------------------------------------------------
// error       = straightTargetYaw - currentYaw (dinormalisasi -180..180)
// deltaError  = error - lastStraightError
// steerCorr.  = (error * KP_STRAIGHT) + (deltaError * KD_STRAIGHT)
// leftPWM     = -mappingSpeed + steerCorrection
// rightPWM    = -mappingSpeed - steerCorrection
// Tanda MINUS pada mappingSpeed dipertahankan — motor terpasang
// terbalik secara fisik.
#define KP_STRAIGHT        12.5f
#define KD_STRAIGHT         8.0f

// ------------------------------------------------------------
// 4b. ALIGN_GRID — Verify-and-Hold ke Grid Absolut (Aturan 3)
// ------------------------------------------------------------
// Dipakai SEBELUM setiap perintah MAJU dan SETELAH fase kasar pivot
// selesai (error rough <= PIVOT_ROUGH_TOLERANCE_DEG).
#define PIVOT_ROUGH_TOLERANCE_DEG   5.0f  // Ambang selesai fase KASAR pivot -> serah ke ALIGN_GRID
#define ALIGN_LOCK_TOLERANCE_DEG    1.0f  // Verify-and-Hold: dianggap "terkunci" di bawah ini
#define ALIGN_HOLD_MS               1000  // Wajib bertahan dalam toleransi selama ini sebelum sah
#define ALIGN_TIMEOUT_MS            2000  // Kalau masih hunting setelah ini -> paksa lanjut
#define ALIGN_SETTLE_MS             1000  // Smart delay peredam inersia (imuUpdate() tetap jalan)

// ------------------------------------------------------------
// 5. MOTOR SPEED (duty cycle 0-255, sesuai LEDC_RESOLUTION = 8 bit)
// ------------------------------------------------------------
// CATATAN: mappingfixv2.ino HANYA punya SATU variabel "mappingSpeed"
// dipakai baik untuk maju (-mappingSpeed) MAUPUN kecepatan penuh awal
// pivot kasar sebelum 2-stage braking menurunkannya. MOTOR_PIVOT_SPEED
// terpisah dari revisi sebelumnya DIHAPUS — disatukan lagi ke sini
// supaya persis cocok dengan tool tervalidasi.
#define MOTOR_DRIVE_SPEED    180
#define ALIGN_SPEED_FIXED    125  // Kecepatan tetap koreksi ALIGN_GRID

// ------------------------------------------------------------
// 6. TIMING
// ------------------------------------------------------------
#define NAV_TASK_PERIOD_MS          10    // Core 1 (Navigator) = 100 Hz
#define COMM_TASK_PERIOD_MS         50    // Core 0 (Communicator) = 20 Hz
#define HEARTBEAT_INTERVAL_MS     5000    // Interval HTTP POST heartbeat ke Kios Web
#define CHECKPOINT_DELAY_MS      10000    // Jeda non-blocking di checkpoint (rak/start)
#define BLIND_FORWARD_MS          500    // [BARU] Durasi maju ekstra pasca-garis optik
#define WIFI_RECONNECT_INTERVAL_MS 5000
#define WS_RECONNECT_INTERVAL_MS   3000

#define ODOMETRY_ARM_THRESHOLD      0.30f // Failsafe validasi ganda: odometri mengunci sensor optik

// ------------------------------------------------------------
// 6b. WATCHDOG & SAFETY TIMEOUTS (tambahan di luar aturan literal,
// murni jaring pengaman — bisa dihapus kalau tidak diinginkan)
// ------------------------------------------------------------
#define DRIVE_TIMEOUT_MS          8000   // Maks waktu satu segmen DRIVE_* sebelum ERROR
#define PIVOT_TIMEOUT_MS          4000   // Maks waktu fase KASAR PIVOT_GY25 sebelum ERROR
                                          // (beda dari ALIGN_TIMEOUT_MS yang khusus fase halus)

// ------------------------------------------------------------
// 7. JARINGAN — WiFi, WebSocket (Pusher via WebSocketsClient/Links2004),
//    Heartbeat HTTP. TIDAK DIUBAH (Core 0 dikunci).
// ------------------------------------------------------------
#define WIFI_SSID          "bebek"
#define WIFI_PASSWORD      "bebekayam"

#define KIOS_WS_HOST        "ws-ap1.pusher.com"
#define KIOS_WS_PORT        443

#define HEARTBEAT_URL       "https://navara.tambakautoservice.com/api/robot/ping"
#define ROBOT_DEVICE_ID     "Navara01"
#define ROBOT_SECRET_KEY    "wahyudimpruy"

#define PUSHER_APP_ID       "2142566"
#define PUSHER_APP_KEY      "241e87a2fb86fa569a59"
#define PUSHER_APP_SECRET   "bf6564d065a1d8781fab"  // Tidak dipakai firmware (server-side only)
#define PUSHER_APP_CLUSTER  "ap1"
#define PUSHER_CHANNEL      "r2pb-channel"

// ------------------------------------------------------------
// 8. QUEUE CONFIG — Komunikasi Antar-Core (FreeRTOS Queue)
// ------------------------------------------------------------
#define COMMAND_QUEUE_LEN   5
#define STATUS_QUEUE_LEN    5

extern QueueHandle_t xCommandQueue;  // Core 0 -> Core 1
extern QueueHandle_t xStatusQueue;   // Core 1 -> Core 0

// ------------------------------------------------------------
// 9. STATE MACHINE & TIPE DATA BERSAMA
// ------------------------------------------------------------
// RobotState::ALIGN_GRID BARU (Aturan 3). RETURN_HOME/AT_DESTINATION
// tetap tidak ada (fase pulang kini otomatis via translasi, bukan state
// terpisah). RobotState::ERROR = tambahan watchdog di luar aturan literal.
enum class RobotState : uint8_t {
    IDLE,
    READ_NEXT_NODE,
    DRIVE_ENCODER,
    PIVOT_GY25,
    ALIGN_GRID,
    DRIVE_OPTICAL,
    CHECKPOINT_DELAY,
    ERROR
};

struct CommandMsg {
    char routeName[16];   // Cocok dengan parser main.cpp (cmd.routeName)
};

// URUTAN FIELD MENENTUKAN aggregate-init cachedStatus di main.cpp:
// { RobotState::IDLE, "-", 0 }.
struct StatusMsg {
    RobotState state;
    char       activeRouteName[16];
    uint8_t    routeProgress;
};

struct SensorData {
    bool raw[5];
    bool allActive;
};

// PivotState — dipakai PIVOT_GY25 untuk menyimpan target sudut fase kasar.
struct PivotState {
    float startYaw   = 0.0f;
    float targetYaw  = 0.0f;
    bool  initiated  = false;
};

// ------------------------------------------------------------
// 10. RUTE — MODEL MULTI-WAYPOINT + DYNAMIC AUTO-REVERSE (Aturan 4)
// ------------------------------------------------------------
enum CmdType {
    CMD_FORWARD_ENCODER,   // Maju (PD gyro-steer); berhenti saat avgPulse >= targetValue
    CMD_PIVOT_GY25,        // Pivot kasar + ALIGN_GRID; targetValue = sudut RELATIF (derajat)
    CMD_FORWARD_TO_RACK    // Maju (PD gyro-steer) + FAILSAFE VALIDASI GANDA -> CHECKPOINT_DELAY
};

struct RouteNode {
    CmdType cmdType;
    float   targetValue;
};

struct Route {
    char      name[10];
    RouteNode nodes[15];
    uint8_t   nodeCount;   // Panjang HANYA fase pergi — fase pulang dibaca terbalik otomatis
};

// !! CATATAN ARSITEKTUR — DYNAMIC AUTO-REVERSE (Aturan 4) !!
// Array di bawah HANYA berisi rute PERGI (Start -> Rak). Robot akan
// OTOMATIS:
//   1. Sampai node terakhir (harus CMD_FORWARD_TO_RACK) -> validasi
//      ganda -> CHECKPOINT_DELAY 10 detik -> lalu injeksi Pivot +180
//      absolut (U-Turn) -> ALIGN_GRID.
//   2. Setelah itu FSM membaca array yang SAMA secara TERBALIK
//      (nodeCount-1 turun ke 0), dengan translasi otomatis:
//        - CMD_FORWARD_TO_RACK -> CMD_FORWARD_ENCODER (jarak sama)
//        - CMD_PIVOT_GY25      -> sudut dikali -1.0f (kanan<->kiri)
//        - Index 0 (biasanya CMD_FORWARD_ENCODER) -> KHUSUS diubah
//          jadi CMD_FORWARD_TO_RACK, supaya robot berhenti & validasi
//          ganda lagi di kotak checkpoint START.
//   3. Index < 0 -> FSM kembali ke IDLE (STANDBY).
// TIDAK ADA LAGI kebutuhan menulis node rute pulang secara manual.
// Data di bawah (jarak 7533/1051 pulsa) adalah hasil pengukuran nyata
// Anda dengan mappingfixv2.ino untuk fase PERGI saja.

const Route ALL_ROUTES[] = {
    {
        "A",
        {
            {CMD_FORWARD_ENCODER, 800.0f},  // Maju lurus dari Start ke Simpang
            {CMD_PIVOT_GY25, -90.0f},         // Berputar ke kanan menghadap rak target
            {CMD_FORWARD_ENCODER, 3500.0f} ,
            {CMD_PIVOT_GY25, 90.0f}, 
            {CMD_FORWARD_ENCODER, 3900.0f} ,
            {CMD_PIVOT_GY25, -90.0f}, 
            {CMD_FORWARD_TO_RACK, 400.0f},
        },
        7
    },
    {
        "B",
        {
           {CMD_FORWARD_ENCODER, 800.0f},  // Maju lurus dari Start ke Simpang
            {CMD_PIVOT_GY25, 90.0f},         // Berputar ke kanan menghadap rak target
            {CMD_FORWARD_ENCODER, 3500.0f} ,
            {CMD_PIVOT_GY25, -90.0f}, 
            {CMD_FORWARD_ENCODER, 3900.0f} ,
            {CMD_PIVOT_GY25, 90.0f}, 
            {CMD_FORWARD_TO_RACK, 400.0f},
        },
        7
    },
    {
        "C",
        {
            {CMD_FORWARD_ENCODER, 1800.0f},  // Maju lurus dari Start ke Simpang
            {CMD_PIVOT_GY25, 90.0f},         // Berputar ke kanan menghadap rak target
            {CMD_FORWARD_ENCODER, 2100.0f} ,
            {CMD_PIVOT_GY25, -90.0f}, 
            {CMD_FORWARD_ENCODER, 5250.0f} ,
            {CMD_PIVOT_GY25, -90.0f}, 
            {CMD_FORWARD_ENCODER, 2150.0f},
            {CMD_PIVOT_GY25, 90.0f},
            {CMD_FORWARD_ENCODER, 1250.0f}, 
            {CMD_PIVOT_GY25, 90.0f},
            {CMD_FORWARD_ENCODER, 2000.0f},
            {CMD_PIVOT_GY25, -90.0f},
            {CMD_FORWARD_TO_RACK, 400.0f},

        },
        13
    },
    {
        "D",
        {
            {CMD_FORWARD_ENCODER, 1800.0f},  // Maju lurus dari Start ke Simpang
            {CMD_PIVOT_GY25, -90.0f},         // Berputar ke kanan menghadap rak target
            {CMD_FORWARD_ENCODER, 2100.0f} ,
            {CMD_PIVOT_GY25, 90.0f}, 
            {CMD_FORWARD_ENCODER, 5250.0f} ,
            {CMD_PIVOT_GY25, 90.0f}, 
            {CMD_FORWARD_ENCODER, 2150.0f},
            {CMD_PIVOT_GY25, -90.0f},
            {CMD_FORWARD_ENCODER, 1250.0f}, 
            {CMD_PIVOT_GY25, -90.0f},
            {CMD_FORWARD_ENCODER, 2000.0f},
            {CMD_PIVOT_GY25, 90.0f},
            {CMD_FORWARD_TO_RACK, 400.0f},

        },
        13

    },
};

const uint8_t NUM_ROUTES = 4;

#endif // CONFIG_H