#include <Arduino.h>
#include "config.h"

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>

// Library yang harus ditambahkan di platformio.ini (lib_deps):
//   links2004/WebSockets
//   bblanchon/ArduinoJson

// Tambahan untuk Core 1 (navigasi V6.6 STABLE + dual-validation):
#include <math.h>    // fabsf()
#include <stdlib.h>  // labs()

// ============================================================
// NAVARA R2PB V2 — main.cpp
// Core 0 : Communicator -> WiFi, WebSocket (Kios Web), Heartbeat HTTP
//          TIDAK DIUBAH dari versi Anda (webSocketEvent, taskCommunicator,
//          ensureWifiConnected, sendHeartbeat dipertahankan verbatim).
// Core 1 : Navigator    -> Algoritma V6.6 STABLE (Trim Offset,
//          PD-Controller, ALIGN_GRID Verify-and-Hold, 2-Stage Braking,
//          Dynamic Auto-Reverse). Referensi: mappingfixv2.ino
// ============================================================

// ------------------------------------------------------------
// GLOBAL HANDLES (dideklarasikan extern di config.h)
// ------------------------------------------------------------
QueueHandle_t xCommandQueue = nullptr;
QueueHandle_t xStatusQueue  = nullptr;

static WebSocketsClient wsClient;

// Urutan field StatusMsg: { state; activeRouteName[16]; routeProgress; }
static StatusMsg cachedStatus = { RobotState::IDLE, "-", 0 };

// ============================================================
// ROUTE LOOKUP — model multi-waypoint (fixed-size array per rute)
// ============================================================
static int8_t findRouteIndex(const char* name) {
    for (uint8_t i = 0; i < NUM_ROUTES; i++) {
        if (strcmp(ALL_ROUTES[i].name, name) == 0) return (int8_t)i;
    }
    return -1;
}

// ============================================================
// MOTOR DRIVER — L298N via LEDC PWM, polaritas SESUAI mappingfixv2.ino
// ============================================================
void motorDriverInit() {
    pinMode(MOTOR_LEFT_IN1, OUTPUT);
    pinMode(MOTOR_LEFT_IN2, OUTPUT);
    pinMode(MOTOR_RIGHT_IN3, OUTPUT);
    pinMode(MOTOR_RIGHT_IN4, OUTPUT);

    ledcSetup(LEDC_CH_LEFT,  LEDC_FREQ_HZ, LEDC_RESOLUTION);
    ledcSetup(LEDC_CH_RIGHT, LEDC_FREQ_HZ, LEDC_RESOLUTION);
    ledcAttachPin(MOTOR_LEFT_ENA,  LEDC_CH_LEFT);
    ledcAttachPin(MOTOR_RIGHT_ENB, LEDC_CH_RIGHT);

    ledcWrite(LEDC_CH_LEFT, 0);
    ledcWrite(LEDC_CH_RIGHT, 0);
}

void setMotor(int speedLeft, int speedRight) {
    bool leftForward  = (speedLeft  >= 0);
    bool rightForward = (speedRight >= 0);
    if (!leftForward)  speedLeft  = -speedLeft;
    if (!rightForward) speedRight = -speedRight;

    digitalWrite(MOTOR_LEFT_IN1,  leftForward  ? HIGH : LOW);
    digitalWrite(MOTOR_LEFT_IN2,  leftForward  ? LOW  : HIGH);
    digitalWrite(MOTOR_RIGHT_IN3, rightForward ? HIGH : LOW);
    digitalWrite(MOTOR_RIGHT_IN4, rightForward ? LOW  : HIGH);

    ledcWrite(LEDC_CH_LEFT,  constrain(speedLeft,  0, 255));
    ledcWrite(LEDC_CH_RIGHT, constrain(speedRight, 0, 255));
}

void stopMotor() {
    setMotor(0, 0);
}

// ============================================================
// SENSOR OPTIK — 5x TCRT5000 (S1..S5), CHECKPOINT-ONLY
// ============================================================
static const int SENSOR_PINS[5] = {
    PIN_SENSOR_S1, PIN_SENSOR_S2, PIN_SENSOR_S3, PIN_SENSOR_S4, PIN_SENSOR_S5
};

void checkpointSensorInit() {
    for (int i = 0; i < 5; i++) {
        pinMode(SENSOR_PINS[i], INPUT);
    }
}

SensorData readCheckpointSensors() {
    SensorData data;
    int activeCount = 0;
    for (int i = 0; i < 5; i++) {
        bool detected = (digitalRead(SENSOR_PINS[i]) == SENSOR_ON_LEVEL);
        data.raw[i] = detected;
        if (detected) activeCount++;
    }
    data.allActive = (activeCount == 5);
    return data;
}

// ============================================================
// ENCODER — JGA25-370, kuadratur A/B per roda
// ============================================================
static volatile long g_pulseKiri  = 0;
static volatile long g_pulseKanan = 0;
static portMUX_TYPE  g_encoderMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrEncoderKiri() {
    portENTER_CRITICAL_ISR(&g_encoderMux);
    if (digitalRead(ENCODER_KIRI_A) == digitalRead(ENCODER_KIRI_B)) g_pulseKiri++;
    else g_pulseKiri--;
    portEXIT_CRITICAL_ISR(&g_encoderMux);
}

void IRAM_ATTR isrEncoderKanan() {
    portENTER_CRITICAL_ISR(&g_encoderMux);
    if (digitalRead(ENCODER_KANAN_A) == digitalRead(ENCODER_KANAN_B)) g_pulseKanan++;
    else g_pulseKanan--;
    portEXIT_CRITICAL_ISR(&g_encoderMux);
}

void encoderInit() {
    pinMode(ENCODER_KIRI_A,  INPUT_PULLUP);
    pinMode(ENCODER_KIRI_B,  INPUT_PULLUP);
    pinMode(ENCODER_KANAN_A, INPUT_PULLUP);
    pinMode(ENCODER_KANAN_B, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENCODER_KIRI_A),  isrEncoderKiri,  CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_KANAN_A), isrEncoderKanan, CHANGE);
}

static long readPulseKiri() {
    portENTER_CRITICAL(&g_encoderMux);
    long v = g_pulseKiri;
    portEXIT_CRITICAL(&g_encoderMux);
    return v;
}
static long readPulseKanan() {
    portENTER_CRITICAL(&g_encoderMux);
    long v = g_pulseKanan;
    portEXIT_CRITICAL(&g_encoderMux);
    return v;
}
static void resetEncoders() {
    portENTER_CRITICAL(&g_encoderMux);
    g_pulseKiri  = 0;
    g_pulseKanan = 0;
    portEXIT_CRITICAL(&g_encoderMux);
}

// ============================================================
// IMU GY-25 — Parser ASCII "#YPR=Yaw,Pitch,Roll" + Trim Offset (Aturan 2)
// ============================================================
struct ImuState {
    float yaw          = 0.0f;
    bool  dataValid    = false;
    unsigned long lastUpdateMs = 0;
};
static ImuState g_imu;
static String   g_imuLineBuffer = "";

static float normalizeAngleDeg(float angle) {
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

void imuInit() {
    Serial2.begin(IMU_BAUDRATE, SERIAL_8N1, IMU_RX2_PIN, IMU_TX2_PIN);

    // Satu-kali saat boot task, sebelum masuk loop navigasi utama.
    vTaskDelay(pdMS_TO_TICKS(1000));
    Serial2.write(0xA5);
    Serial2.write(0x53);   // Paksa GY-25 ke MODE ASCII
    vTaskDelay(pdMS_TO_TICKS(100));

    g_imuLineBuffer = "";
}

void imuUpdate() {
    while (Serial2.available() > 0) {
        char c = (char)Serial2.read();
        if (c == '\n') {
            g_imuLineBuffer.trim();
            if (g_imuLineBuffer.startsWith("#YPR=")) {
                int equalIdx = g_imuLineBuffer.indexOf('=');
                int commaIdx = g_imuLineBuffer.indexOf(',', equalIdx);
                if (equalIdx != -1 && commaIdx != -1) {
                    float rawYaw = g_imuLineBuffer.substring(equalIdx + 1, commaIdx).toFloat();

                    // Aturan 2: Trim Offset — kurangi GYRO_OFFSET SEBELUM normalisasi
                    float correctedYaw = normalizeAngleDeg(rawYaw - GYRO_OFFSET);

                    g_imu.yaw          = correctedYaw;
                    g_imu.dataValid    = true;
                    g_imu.lastUpdateMs = millis();
                }
            }
            g_imuLineBuffer = "";
        } else {
            g_imuLineBuffer += c;
            if (g_imuLineBuffer.length() > 60) g_imuLineBuffer = "";
        }
    }
}

static bool imuIsFresh() {
    return g_imu.dataValid && (millis() - g_imu.lastUpdateMs < (unsigned long)IMU_TIMEOUT_MS);
}
static float imuGetYaw() {
    return g_imu.yaw;
}

// ============================================================
// SNAP-TO-GRID ABSOLUT (Aturan 3) — identik mappingfixv2.ino
// ============================================================
static float getNearestAbsoluteGrid(float yaw) {
    yaw = normalizeAngleDeg(yaw);
    if (yaw >= -45.0f && yaw < 45.0f)   return 0.0f;
    if (yaw >= 45.0f && yaw < 135.0f)   return 90.0f;
    if (yaw >= -135.0f && yaw < -45.0f) return -90.0f;
    return 180.0f;
}

// ============================================================
// STATE MACHINE — FSM Multi-Waypoint + Dynamic Auto-Reverse (Core 1)
// ============================================================
static int8_t  g_currentRouteIndex = -1;   // -1 = tidak ada rute aktif
static int8_t  g_currentNodeIndex  = 0;    // SIGNED — bisa < 0 sebagai penanda rute pulang selesai

static PivotState    g_pivot;
static float         g_straightTargetYaw = 0.0f;
static float         g_lastStraightError = 0.0f;   // Aturan 2: state D-term PD controller
static long          g_startPulseKiri    = 0;
static long          g_startPulseKanan   = 0;
static unsigned long g_stateEnteredMs    = 0;
static unsigned long g_checkpointStartMs = 0;

// --- Aturan 3: state ALIGN_GRID ---
static unsigned long g_alignStartMs      = 0;
static unsigned long g_alignSettleTimer  = 0;
static bool          g_alignIsSettling   = false;
static RobotState    g_stateAfterAlign   = RobotState::IDLE;

// --- Aturan 4: Dynamic Auto-Reverse ---
static bool g_isReturning           = false;
static bool g_pendingUTurn          = false;
static bool g_isInjectedUTurn       = false;
static bool g_pendingExitBlindDrive = false; // [BARU] Flag untuk memicu delay keluar rak
static bool g_pendingFinalUTurn     = false;

static const Route* getActiveRoute() {
    return (g_currentRouteIndex >= 0 && g_currentRouteIndex < (int8_t)NUM_ROUTES)
               ? &ALL_ROUTES[g_currentRouteIndex]
               : nullptr;
}

// Majukan/mundurkan currentNodeIndex sesuai fase (pergi = maju, pulang = mundur)
static void advanceNodeIndex() {
    if (g_isReturning) g_currentNodeIndex--;
    else g_currentNodeIndex++;
}

// Reset penuh semua flag navigasi — dipakai saat STOP, ERROR, atau rute baru dimulai
static void resetNavFlags() {
    g_isReturning           = false;
    g_pendingUTurn          = false;
    g_isInjectedUTurn       = false;
    g_alignIsSettling       = false;
    g_pendingExitBlindDrive = false; 
    g_pendingFinalUTurn     = false; // [PERBAIKAN] Wajib ditambahkan agar bisa putar balik di misi ke-2 dst!
}

// ------------------------------------------------------------
// STATE_IDLE
// ------------------------------------------------------------
RobotState handleIdle() {
    CommandMsg cmd;
    if (xQueueReceive(xCommandQueue, &cmd, 0) == pdTRUE) {
        if (strcmp(cmd.routeName, "STOP") == 0) {
            return RobotState::IDLE;
        }

        int8_t idx = findRouteIndex(cmd.routeName);
        if (idx < 0) {
            Serial.printf("[NAV][WARN] Rute tidak dikenal: '%s'\n", cmd.routeName);
            return RobotState::IDLE;
        }

        g_currentRouteIndex = idx;
        g_currentNodeIndex  = 0;
        resetNavFlags();
        Serial.printf("[NAV] Rute '%s' dimulai (%d node pergi).\n",
                      ALL_ROUTES[idx].name, ALL_ROUTES[idx].nodeCount);
        return RobotState::READ_NEXT_NODE;
    }
    return RobotState::IDLE;
}

// ------------------------------------------------------------
// STATE_READ_NEXT_NODE
// ------------------------------------------------------------
RobotState handleReadNextNode() {
    const Route* route = getActiveRoute();
    if (route == nullptr) return RobotState::IDLE;

    // --- Aturan 4.2: Injeksi U-Turn Otomatis (+180 absolut) ---
    if (g_pendingUTurn) {
        g_pendingUTurn    = false;
        g_isInjectedUTurn = true;
        Serial.println("[NAV] Injeksi U-Turn otomatis (+180 absolut)...");
        g_pivot.startYaw  = imuGetYaw();
        g_pivot.targetYaw = normalizeAngleDeg(getNearestAbsoluteGrid(imuGetYaw()) + 180.0f);
        g_pivot.initiated = true;
        g_stateEnteredMs  = millis();
        return RobotState::PIVOT_GY25;
    }

    // --- Aturan 4.4: fase pulang selesai (index < 0) ---
    if (g_isReturning && g_currentNodeIndex < 0) {
        if (!g_pendingFinalUTurn) {
            Serial.println("[NAV] Tiba di markas. Mengeksekusi U-Turn 180 derajat untuk persiapan misi selanjutnya...");
            g_pendingFinalUTurn = true;
            g_pivot.startYaw  = imuGetYaw();
            g_pivot.targetYaw = normalizeAngleDeg(getNearestAbsoluteGrid(imuGetYaw()) + 180.0f);
            g_pivot.initiated = true;
            g_isInjectedUTurn = true; // Supaya index tidak berubah
            g_stateEnteredMs  = millis();
            return RobotState::PIVOT_GY25; // Masuk ke fase putar
        } else {
            Serial.println("[NAV] U-Turn markas selesai. Robot menghadap depan. Kembali ke IDLE (STANDBY).");
            g_currentRouteIndex = -1;
            g_currentNodeIndex  = 0;
            resetNavFlags();
            return RobotState::IDLE;
        }
    }

    // --- Jaring pengaman: fase pergi habis tanpa CMD_FORWARD_TO_RACK ---
    if (!g_isReturning && g_currentNodeIndex >= (int8_t)route->nodeCount) {
        Serial.println("[NAV][WARN] Fase pergi habis tanpa CMD_FORWARD_TO_RACK — cek data rute.");
        g_currentRouteIndex = -1;
        g_currentNodeIndex  = 0;
        resetNavFlags();
        return RobotState::IDLE;
    }

    // --- Aturan 4.3: ambil node, TRANSLASI kalau sedang fase pulang ---
    RouteNode node = route->nodes[g_currentNodeIndex];
    if (g_isReturning) {
        if (node.cmdType == CMD_FORWARD_TO_RACK) {
            node.cmdType = CMD_FORWARD_ENCODER;          // jarak sama, tanpa checkpoint
        } else if (node.cmdType == CMD_PIVOT_GY25) {
            node.targetValue = -node.targetValue;         // kanan <-> kiri
        }
        // KHUSUS index 0: forward biasa -> checkpoint START (validasi ganda lagi)
        if (g_currentNodeIndex == 0 && node.cmdType == CMD_FORWARD_ENCODER) {
            node.cmdType = CMD_FORWARD_TO_RACK;
        }
    }

   switch (node.cmdType) {
        case CMD_FORWARD_ENCODER:
        case CMD_FORWARD_TO_RACK: {
            resetEncoders();
            g_startPulseKiri    = 0;
            g_startPulseKanan   = 0;
            g_lastStraightError = 0.0f;

            g_straightTargetYaw = getNearestAbsoluteGrid(imuGetYaw());
            RobotState nextDriveState = (node.cmdType == CMD_FORWARD_ENCODER)
                                      ? RobotState::DRIVE_ENCODER
                                      : RobotState::DRIVE_OPTICAL;

            // Logika: Hanya lakukan kalibrasi ALIGN_GRID pada langkah maju PERTAMA pergi, dan langkah maju PERTAMA pulang
            bool isFirstOutward = (!g_isReturning && g_currentNodeIndex == 0);
            bool isFirstReturn  = (g_isReturning && g_currentNodeIndex == (int8_t)route->nodeCount - 1);

            if (isFirstOutward || isFirstReturn) {
                Serial.println("[NAV] Memulai rute/pulang, melakukan kalibrasi lurus (ALIGN_GRID)...");
                g_stateAfterAlign = nextDriveState;
                g_alignStartMs = millis();
                return RobotState::ALIGN_GRID;
            } else {
                // Lewati kalibrasi lurus, langsung melaju ke titik berikutnya
                g_stateEnteredMs = millis(); 
                return nextDriveState;
            }
        }

        case CMD_PIVOT_GY25:
            g_pivot.startYaw  = imuGetYaw();
            g_pivot.targetYaw = normalizeAngleDeg(getNearestAbsoluteGrid(imuGetYaw()) + node.targetValue);
            g_pivot.initiated = true;
            g_stateEnteredMs  = millis();
            return RobotState::PIVOT_GY25;
    }

    return RobotState::READ_NEXT_NODE; // Fallback, tidak seharusnya tercapai
}

// ------------------------------------------------------------
// STATE_DRIVE_ENCODER  (CMD_FORWARD_ENCODER) — PD-Controller (Aturan 2)
// ------------------------------------------------------------
RobotState handleDriveEncoder() {
    const Route* route = getActiveRoute();
    if (route == nullptr) return RobotState::IDLE;

    if (!imuIsFresh()) {
        stopMotor();
        Serial.println("[NAV][ERROR] Data GY-25 basi/tidak valid saat DRIVE_ENCODER.");
        return RobotState::ERROR;
    }
    if (millis() - g_stateEnteredMs >= (unsigned long)DRIVE_TIMEOUT_MS) {
        stopMotor();
        Serial.println("[NAV][ERROR] Timeout DRIVE_ENCODER.");
        return RobotState::ERROR;
    }

    // ==========================================================
    // [FITUR BARU] BLIND OVERDRIVE KELUAR RAK (PRESISI PULANG)
    // ==========================================================
    if (g_pendingExitBlindDrive) {
        Serial.println("[NAV] Mengeksekusi Blind Forward Keluar Rak (500ms) untuk sinkronisasi jarak...");
        unsigned long blindStart = millis();
        g_lastStraightError = 0.0f; // Reset memori PD

        while (millis() - blindStart < (unsigned long)BLIND_FORWARD_MS) {
            imuUpdate(); // Wajib dikuras agar buffer Serial2 tidak menumpuk/lag

            float err = normalizeAngleDeg(g_straightTargetYaw - imuGetYaw());
            float dErr = err - g_lastStraightError;
            g_lastStraightError = err;

            float steer = (err * KP_STRAIGHT) + (dErr * KD_STRAIGHT);

            int lPWM  = (int)(-MOTOR_DRIVE_SPEED + steer);
            int rPWM  = (int)(-MOTOR_DRIVE_SPEED - steer);
            setMotor(lPWM, rPWM);

            vTaskDelay(pdMS_TO_TICKS(NAV_TASK_PERIOD_MS));
        }
        
        // Setelah selesai keluar rak 500ms, bersihkan encoder dan reset timer keamanan
        // agar perhitungan jarak rute pulang dimulai MURNI 0 DARI LUAR RAK.
        resetEncoders();
        g_startPulseKiri  = 0;
        g_startPulseKanan = 0;
        g_stateEnteredMs  = millis(); 
        g_pendingExitBlindDrive = false;
    }
    // ==========================================================

    long pKiri  = readPulseKiri()  - g_startPulseKiri;
    long pKanan = readPulseKanan() - g_startPulseKanan;
    long avgPulse = (labs(pKiri) + labs(pKanan)) / 2;

    float targetPulse = route->nodes[g_currentNodeIndex].targetValue;

    if ((float)avgPulse >= targetPulse) {
        stopMotor();
        Serial.printf("[NAV] Node %d (DRIVE_ENCODER) selesai, pulsa=%ld.\n", g_currentNodeIndex, avgPulse);
        advanceNodeIndex();
        return RobotState::READ_NEXT_NODE;
    }

    float error = normalizeAngleDeg(g_straightTargetYaw - imuGetYaw());
    float deltaError = error - g_lastStraightError;
    g_lastStraightError = error;

    float steerCorrection = (error * KP_STRAIGHT) + (deltaError * KD_STRAIGHT);

    int leftPWM  = (int)(-MOTOR_DRIVE_SPEED + steerCorrection);
    int rightPWM = (int)(-MOTOR_DRIVE_SPEED - steerCorrection);
    setMotor(leftPWM, rightPWM);

    return RobotState::DRIVE_ENCODER;
}

// ------------------------------------------------------------
// STATE_DRIVE_OPTICAL  (CMD_FORWARD_TO_RACK) — PD-Controller + Dual-Validation
// ------------------------------------------------------------
RobotState handleDriveOptical() {
    const Route* route = getActiveRoute();
    if (route == nullptr) return RobotState::IDLE;

    if (!imuIsFresh()) {
        stopMotor();
        Serial.println("[NAV][ERROR] Data GY-25 basi/tidak valid saat DRIVE_OPTICAL.");
        return RobotState::ERROR;
    }
    if (millis() - g_stateEnteredMs >= (unsigned long)DRIVE_TIMEOUT_MS) {
        stopMotor();
        Serial.println("[NAV][ERROR] Timeout DRIVE_OPTICAL — checkpoint tidak pernah tervalidasi.");
        return RobotState::ERROR;
    }

    long pKiri  = readPulseKiri()  - g_startPulseKiri;
    long pKanan = readPulseKanan() - g_startPulseKanan;
    long avgPulse = (labs(pKiri) + labs(pKanan)) / 2;

    float targetPulse = route->nodes[g_currentNodeIndex].targetValue;

    bool odometryArmed = ((float)avgPulse >= targetPulse * ODOMETRY_ARM_THRESHOLD);
    if (odometryArmed) {
        SensorData sensor = readCheckpointSensors();
        
        if (sensor.allActive) {
            Serial.println("[NAV] Checkpoint Optik Terdeteksi!");
            Serial.println("[NAV] Mengeksekusi Blind Forward 1.5 detik agar posisi sasis 'fresh'...");

            // ==========================================================
            // [FITUR BARU] BLIND OVERDRIVE + PD-CONTROLLER AKTIF
            // ==========================================================
            unsigned long blindStart = millis();
            while (millis() - blindStart < (unsigned long)BLIND_FORWARD_MS) {
                imuUpdate(); // Wajib dikuras agar buffer Serial2 tidak menumpuk/lag

                // Tetap kalkulasi error derajat agar 1.5 detik ekstra ini lurus sempurna
                float err = normalizeAngleDeg(g_straightTargetYaw - imuGetYaw());
                float dErr = err - g_lastStraightError;
                g_lastStraightError = err;

                float steer = (err * KP_STRAIGHT) + (dErr * KD_STRAIGHT);

                int lPWM  = (int)(-MOTOR_DRIVE_SPEED + steer);
                int rPWM  = (int)(-MOTOR_DRIVE_SPEED - steer);
                setMotor(lPWM, rPWM);

                // Sinkronisasi dengan frekuensi baca taskNavigator (10ms)
                vTaskDelay(pdMS_TO_TICKS(NAV_TASK_PERIOD_MS));
            }
            // ==========================================================

            stopMotor();
            Serial.printf("[NAV] Checkpoint tervalidasi ganda (odometri=%ld/%.0f, visual=OK).\n",
                    avgPulse, targetPulse);
            g_checkpointStartMs = millis();
            return RobotState::CHECKPOINT_DELAY;
        }
    }

    // Kalkulasi PD-Controller Reguler (Saat Mencari Garis)
    float error = normalizeAngleDeg(g_straightTargetYaw - imuGetYaw());
    float deltaError = error - g_lastStraightError;
    g_lastStraightError = error;

    float steerCorrection = (error * KP_STRAIGHT) + (deltaError * KD_STRAIGHT);

    int leftPWM  = (int)(-MOTOR_DRIVE_SPEED + steerCorrection);
    int rightPWM = (int)(-MOTOR_DRIVE_SPEED - steerCorrection);
    setMotor(leftPWM, rightPWM);

    return RobotState::DRIVE_OPTICAL;
}

// ------------------------------------------------------------
// STATE_PIVOT_GY25 — Fase KASAR, 2-Stage Braking (Aturan 5)
// ------------------------------------------------------------
RobotState handlePivotGy25() {
    if (!imuIsFresh()) {
        stopMotor();
        Serial.println("[NAV][ERROR] Data GY-25 basi/tidak valid saat PIVOT_GY25.");
        return RobotState::ERROR;
    }
    if (millis() - g_stateEnteredMs >= (unsigned long)PIVOT_TIMEOUT_MS) {
        stopMotor();
        Serial.println("[NAV][ERROR] Timeout fase kasar PIVOT_GY25.");
        return RobotState::ERROR;
    }

    float currentYaw = imuGetYaw();
    float error = normalizeAngleDeg(g_pivot.targetYaw - currentYaw);

    if (fabsf(error) <= PIVOT_ROUGH_TOLERANCE_DEG) {
        stopMotor();
        vTaskDelay(pdMS_TO_TICKS(300)); // Redam drift sisa

        if (!g_isInjectedUTurn) {
            advanceNodeIndex();
        }
        g_isInjectedUTurn = false;

        g_straightTargetYaw = getNearestAbsoluteGrid(imuGetYaw());
        g_stateAfterAlign   = RobotState::READ_NEXT_NODE;
        g_alignStartMs      = millis();
        Serial.println("[NAV] Fase Kasar Selesai. Memulai Penyikuan Mutlak (ALIGN_GRID)...");
        return RobotState::ALIGN_GRID;
    }

    // --- KEMBALIKAN LOGIKA PERSIS SEPERTI mappingfixv2.ino ---
    int dynamicSpeed = MOTOR_DRIVE_SPEED; 
    
    if (fabsf(error) < 30.0f) {
        dynamicSpeed = MOTOR_DRIVE_SPEED / 2; 
    }
    
    if (fabsf(error) < 10.0f) {
        dynamicSpeed = 125; // Tahap 2 Merayap (bertindak sebagai rem inersia)
    }

    if (error > 0.0f) {
        setMotor(dynamicSpeed, -dynamicSpeed);
    } else {
        setMotor(-dynamicSpeed, dynamicSpeed);
    }

    return RobotState::PIVOT_GY25;
}


// ------------------------------------------------------------
// STATE_ALIGN_GRID — Verify-and-Hold ke Grid Absolut (Aturan 3)
// ------------------------------------------------------------
RobotState handleAlignGrid() {
    if (!imuIsFresh()) {
        stopMotor();
        Serial.println("[NAV][ERROR] Data GY-25 basi/tidak valid saat ALIGN_GRID.");
        return RobotState::ERROR;
    }

    float error = normalizeAngleDeg(g_straightTargetYaw - imuGetYaw());

    // --- Kondisi A: Timeout paksa berhenti (hunting > 2 detik) ---
    if (millis() - g_alignStartMs >= (unsigned long)ALIGN_TIMEOUT_MS) {
        stopMotor();
        g_alignIsSettling = false;
        Serial.println("[NAV][ALIGN] Timeout! Sasis terus hunting -> paksa lanjut.");

        // Smart Delay peredam inersia
        unsigned long waitStart = millis();
        while (millis() - waitStart < (unsigned long)ALIGN_SETTLE_MS) {
            imuUpdate();
            vTaskDelay(pdMS_TO_TICKS(5));
        }

        if (g_stateAfterAlign == RobotState::DRIVE_ENCODER || g_stateAfterAlign == RobotState::DRIVE_OPTICAL) {
            g_lastStraightError = 0.0f;
            // [PERBAIKAN MUTLAK] Bersihkan sisa pulsa liar getaran tepat sebelum maju
            resetEncoders(); 
        }

        g_stateEnteredMs = millis(); 
        return g_stateAfterAlign;
    }

    // --- Kondisi B: Verify-and-Hold — siku terkunci dalam toleransi ---
    if (fabsf(error) <= ALIGN_LOCK_TOLERANCE_DEG) {
        stopMotor();
        if (!g_alignIsSettling) {
            g_alignIsSettling  = true;
            g_alignSettleTimer = millis();
        } else if (millis() - g_alignSettleTimer > (unsigned long)ALIGN_HOLD_MS) {
            g_alignIsSettling = false;
            Serial.println("[NAV][ALIGN] Siku terkunci mutlak! Meredam ayunan inersia...");

            unsigned long waitStart = millis();
            while (millis() - waitStart < (unsigned long)ALIGN_SETTLE_MS) {
                imuUpdate();
                vTaskDelay(pdMS_TO_TICKS(5));
            }

            if (g_stateAfterAlign == RobotState::DRIVE_ENCODER || g_stateAfterAlign == RobotState::DRIVE_OPTICAL) {
                g_lastStraightError = 0.0f;
                // [PERBAIKAN MUTLAK] Bersihkan sisa pulsa liar getaran tepat sebelum maju
                resetEncoders(); 
            }

            g_stateEnteredMs = millis(); 
            return g_stateAfterAlign;
        }
        return RobotState::ALIGN_GRID;
    }

    // --- Sasis melenceng keluar batas: batalkan pengawasan, koreksi ---
    g_alignIsSettling = false;
    if (error > 0.0f) {
        setMotor(ALIGN_SPEED_FIXED, -ALIGN_SPEED_FIXED);
    } else {
        setMotor(-ALIGN_SPEED_FIXED, ALIGN_SPEED_FIXED);
    }
    return RobotState::ALIGN_GRID;
}


// ------------------------------------------------------------
// STATE_CHECKPOINT_DELAY — Jeda Pasif Non-Blocking 10 Detik
// ------------------------------------------------------------
RobotState handleCheckpointDelay() {
    if (millis() - g_checkpointStartMs >= (unsigned long)CHECKPOINT_DELAY_MS) {
        Serial.println("[NAV] Jeda checkpoint 10 detik selesai.");

        if (!g_isReturning) {
            Serial.println("[NAV] Fase pergi selesai -> memulai U-Turn otomatis & fase pulang.");
            g_isReturning           = true;
            g_pendingUTurn          = true;
            g_pendingExitBlindDrive = true; // [BARU] Picu blind overdrive saat jalan pulang!
        } else {
            Serial.println("[NAV] Checkpoint START tervalidasi -> rute pulang selesai.");
            advanceNodeIndex(); 
        }
        return RobotState::READ_NEXT_NODE;
    }
    return RobotState::CHECKPOINT_DELAY;
}
// ------------------------------------------------------------
// STATE_ERROR (tambahan watchdog, di luar aturan literal)
// ------------------------------------------------------------
RobotState handleError() {
    stopMotor();
    CommandMsg cmd;
    if (xQueueReceive(xCommandQueue, &cmd, 0) == pdTRUE) {
        Serial.printf("[NAV][ERROR] Menerima perintah '%s', mereset ke IDLE.\n", cmd.routeName);
        g_currentRouteIndex = -1;
        g_currentNodeIndex  = 0;
        resetNavFlags();
        return RobotState::IDLE;
    }
    return RobotState::ERROR;
}

// ------------------------------------------------------------
// sendStatus — dipanggil tiap tick, melapor ke Core 0 via xStatusQueue
// ------------------------------------------------------------
static void sendStatus(RobotState state) {
    StatusMsg msg;
    msg.state = state;

    const Route* route = getActiveRoute();
    strncpy(msg.activeRouteName, route ? route->name : "-", sizeof(msg.activeRouteName) - 1);
    msg.activeRouteName[sizeof(msg.activeRouteName) - 1] = '\0';

    if (route != nullptr && route->nodeCount > 0) {
        int8_t idx = (g_currentNodeIndex < 0) ? 0 : g_currentNodeIndex;
        uint16_t pct = (uint16_t)idx * 100 / route->nodeCount;
        msg.routeProgress = (uint8_t)(pct > 100 ? 100 : pct);
    } else {
        msg.routeProgress = 0;
    }

    if (xQueueSend(xStatusQueue, &msg, 0) != pdTRUE) {
        StatusMsg discard;
        xQueueReceive(xStatusQueue, &discard, 0);
        xQueueSend(xStatusQueue, &msg, 0);
    }
}

// ------------------------------------------------------------
// taskNavigator — Core 1 entry point
// ------------------------------------------------------------
void taskNavigator(void* pvParameters) {
    (void) pvParameters;
    motorDriverInit();
    checkpointSensorInit();
    encoderInit();
    imuInit();

    RobotState currentState = RobotState::IDLE;
    TickType_t lastWake = xTaskGetTickCount();
    Serial.printf("[NAV] Task Navigator dimulai. Berjalan pada Core ID: %d\n", xPortGetCoreID());
    Serial.printf("[NAV] Sisa alokasi memori (Stack): %u bytes\n",
                  uxTaskGetStackHighWaterMark(nullptr) * sizeof(StackType_t));

    for (;;) {
        imuUpdate(); // Parser ASCII GY-25 + trim offset, non-blocking, tiap tick

        // --- STOP darurat: interupsi state APAPUN, prioritas tertinggi ---
        CommandMsg peeked;
        if (xQueuePeek(xCommandQueue, &peeked, 0) == pdTRUE) {
            if (strcmp(peeked.routeName, "STOP") == 0 && currentState != RobotState::IDLE) {
                CommandMsg discard;
                xQueueReceive(xCommandQueue, &discard, 0);
                stopMotor();
                g_currentRouteIndex = -1;
                g_currentNodeIndex  = 0;
                resetNavFlags();
                currentState = RobotState::IDLE;
                Serial.println("[NAV] STOP diterima -> emergency stop, kembali ke IDLE.");
            }
        }

        switch (currentState) {
            case RobotState::IDLE:             currentState = handleIdle();            break;
            case RobotState::READ_NEXT_NODE:   currentState = handleReadNextNode();     break;
            case RobotState::DRIVE_ENCODER:    currentState = handleDriveEncoder();     break;
            case RobotState::PIVOT_GY25:       currentState = handlePivotGy25();        break;
            case RobotState::ALIGN_GRID:       currentState = handleAlignGrid();        break;
            case RobotState::DRIVE_OPTICAL:    currentState = handleDriveOptical();     break;
            case RobotState::CHECKPOINT_DELAY: currentState = handleCheckpointDelay();  break;
            case RobotState::ERROR:            currentState = handleError();            break;
        }

        sendStatus(currentState);

        // vTaskDelayUntil -> periode 100 Hz presisi. CATATAN: ALIGN_GRID's
        // smart-delay 2 detik (imuUpdate()+vTaskDelay(5) inline) dan
        // CHECKPOINT_DELAY (non-blocking via re-entry state) BEDA pola —
        // ALIGN_GRID's smart-delay memang blocking taskNavigator selama
        // durasi itu (sesuai instruksi eksplisit), STOP darurat tidak
        // diproses selama jendela itu.
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(NAV_TASK_PERIOD_MS));
    }
}

// ============================================================
// KOMUNIKASI — Core 0 (Communicator)
// TIDAK DIUBAH dari versi Anda (ensureWifiConnected, webSocketEvent,
// sendHeartbeat, taskCommunicator dipertahankan verbatim).
// ============================================================
static unsigned long g_lastWifiAttemptMs = 0;

static void ensureWifiConnected() {
    if (WiFi.status() == WL_CONNECTED) return;
    unsigned long now = millis();
    if (now - g_lastWifiAttemptMs < WIFI_RECONNECT_INTERVAL_MS) return;
    g_lastWifiAttemptMs = now;
    Serial.println("[COMM] Menghubungkan ulang WiFi...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// ------------------------------------------------------------
// WebSocket Event Handler — satu callback gabungan (Links2004)
// ------------------------------------------------------------
static void webSocketEvent(WStype_t type, uint8_t * payload, size_t length) {
    switch (type) {

        case WStype_DISCONNECTED:
            Serial.println("[COMM] WebSocket terputus.");
            break;

        case WStype_CONNECTED: {
            Serial.printf("[COMM] WebSocket terhubung: %s\n", payload);
            // Langsung subscribe ke channel Pusher begitu gerbang terbuka
            String subMsg = String("{\"event\":\"pusher:subscribe\",\"data\":{\"channel\":\"")
                            + PUSHER_CHANNEL + "\"}}";
            wsClient.sendTXT(subMsg);
            Serial.println("[COMM] Permintaan Subscribe ke channel dikirim.");
            break;
        }

        case WStype_TEXT: {
            // --- Parsing envelope Pusher ---
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, payload, length);

            if (err) {
                Serial.printf("[COMM][WARN] JSON envelope tidak valid: %s\n", err.c_str());
                break;
            }

            const char* event = doc["event"] | "";
            Serial.printf("[COMM] Pusher event masuk: %s\n", event);

            // 1. Abaikan event sistem internal Pusher
            if (strncmp(event, "pusher:", 7) == 0 || strncmp(event, "pusher_internal:", 16) == 0) {
                // Opsional: Balas ping jika diperlukan oleh Pusher
                if (strcmp(event, "pusher:ping") == 0) {
                    wsClient.sendTXT("{\"event\":\"pusher:pong\",\"data\":{}}");
                }
                break;
            }

            // 2. Validasi nama event (Mendukung namespace Laravel App\Events\...)
            if (strcmp(event, "App\\Events\\RobotCommandSent") == 0 || strcmp(event, "RobotCommandSent") == 0) {

                // Ambil field "data" (Pusher mengirimnya sebagai string JSON bertingkat)
                const char* dataStr = doc["data"] | "";
                if (strlen(dataStr) == 0) {
                    Serial.println("[COMM][WARN] Payload data kosong.");
                    break;
                }

                // Ekstraksi Lapis Kedua (Membongkar inner JSON)
                JsonDocument dataDoc;
                err = deserializeJson(dataDoc, dataStr);

                if (err) {
                    Serial.printf("[COMM][WARN] Inner data JSON tidak valid: %s\n", err.c_str());
                    break;
                }

                // 3. PERBAIKAN KRUSIAL: Ubah "command" menjadi "kode_rak"
                const char* targetRak = dataDoc["kode_rak"] | "";

                if (strlen(targetRak) == 0) {
                    Serial.println("[COMM][WARN] Field 'kode_rak' kosong/tidak ada dalam payload, diabaikan.");
                    break;
                }

                // 4. Kirim perintah ke Navigator (Core 1) via FreeRTOS Queue
                CommandMsg cmd;
                strncpy(cmd.routeName, targetRak, sizeof(cmd.routeName) - 1);
                cmd.routeName[sizeof(cmd.routeName) - 1] = '\0';

                if (xQueueSend(xCommandQueue, &cmd, pdMS_TO_TICKS(10)) != pdTRUE) {
                    Serial.println("[COMM][WARN] xCommandQueue penuh, perintah dibuang.");
                } else {
                    Serial.printf("[COMM] Perintah diteruskan ke Navigator: %s\n", cmd.routeName);
                }
            }
            break;
        }

        case WStype_PING:
            Serial.println("[COMM] WS PING diterima.");
            break;

        case WStype_PONG:
            break;

        case WStype_ERROR:
            Serial.println("[COMM][ERROR] WebSocket error.");
            break;

        default:
            break;
    }
}

static void sendHeartbeat() {
    if (WiFi.status() != WL_CONNECTED) return;

    WiFiClientSecure secureClient;
    secureClient.setInsecure(); // HTTPS Insecure sesuai spesifikasi — skip validasi sertifikat

    HTTPClient https;
    if (!https.begin(secureClient, HEARTBEAT_URL)) {
        Serial.println("[COMM][WARN] HTTPS begin() gagal untuk heartbeat.");
        return;
    }
    https.addHeader("Content-Type", "application/json");
    https.addHeader("X-Robot-Key", ROBOT_SECRET_KEY);

    JsonDocument doc;
    doc["device_id"]      = ROBOT_DEVICE_ID;
    doc["state"]          = (int)cachedStatus.state;
    doc["route_progress"] = cachedStatus.routeProgress;
    doc["active_route"]   = cachedStatus.activeRouteName;

    String payload;
    serializeJson(doc, payload);

    int httpCode = https.POST(payload);
    if (httpCode > 0) {
        Serial.printf("[COMM] Heartbeat terkirim, HTTP %d\n", httpCode);
    } else {
        Serial.printf("[COMM][WARN] Heartbeat gagal: %s\n", https.errorToString(httpCode).c_str());
    }
    https.end();
}

void taskCommunicator(void* pvParameters) {
    (void) pvParameters;

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    // Tunggu koneksi WiFi awal (maks 15 detik)
    Serial.println("[COMM] Menunggu koneksi WiFi awal...");
    unsigned long wifiWaitStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiWaitStart < 15000) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[COMM] WiFi terhubung. IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("[COMM][WARN] WiFi belum terhubung, akan retry di loop.");
    }

    // --- Inisialisasi WebSocket (Links2004 — cukup sekali, auto-reconnect) ---
    String wsPath = String("/app/") + PUSHER_APP_KEY
                    + "?protocol=7&client=esp32&version=1.0.0";

    wsClient.onEvent(webSocketEvent);
    wsClient.setReconnectInterval(WS_RECONNECT_INTERVAL_MS);
    wsClient.beginSSL(KIOS_WS_HOST, KIOS_WS_PORT, wsPath.c_str(), "", "");

    Serial.printf("[COMM] WebSocket SSL dikonfigurasi: %s:%d%s\n",
                  KIOS_WS_HOST, KIOS_WS_PORT, wsPath.c_str());

    TickType_t lastHeartbeatTick = xTaskGetTickCount();
    Serial.printf("[COMM] Task Communicator dimulai. Berjalan pada Core ID: %d\n", xPortGetCoreID());
    Serial.printf("[COMM] Sisa alokasi memori (Stack): %u bytes\n", uxTaskGetStackHighWaterMark(nullptr) * sizeof(StackType_t));
    for (;;) {
        ensureWifiConnected();

        // Links2004: loop() menangani koneksi, reconnect, dan dispatch event
        wsClient.loop();

        // Tarik status terbaru dari Core 1 (kosongkan queue, ambil yang paling baru)
        StatusMsg status;
        while (xQueueReceive(xStatusQueue, &status, 0) == pdTRUE) {
            cachedStatus = status;
        }

        TickType_t now = xTaskGetTickCount();
        if (now - lastHeartbeatTick >= pdMS_TO_TICKS(HEARTBEAT_INTERVAL_MS)) {
            lastHeartbeatTick = now;
            sendHeartbeat();
        }

        vTaskDelay(pdMS_TO_TICKS(COMM_TASK_PERIOD_MS));
    }
}

// ============================================================
// ENTRY POINT
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(100); // Jeda satu-kali murni untuk stabilisasi port Serial saat boot
                // (di luar loop task, BUKAN pelanggaran aturan non-blocking runtime)

    xCommandQueue = xQueueCreate(COMMAND_QUEUE_LEN, sizeof(CommandMsg));
    xStatusQueue  = xQueueCreate(STATUS_QUEUE_LEN,  sizeof(StatusMsg));

    if (xCommandQueue == nullptr || xStatusQueue == nullptr) {
        Serial.println("[FATAL] Gagal membuat Queue FreeRTOS. Restart ESP32...");
        esp_restart();
    }

    xTaskCreatePinnedToCore(taskCommunicator, "Communicator", 10240, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(taskNavigator,    "Navigator",    6144, nullptr, 2, nullptr, 1);
}

void loop() {
    // Semua logika berjalan di dalam task FreeRTOS (Core 0 & Core 1).
    // loop() Arduino sengaja diparkir, tidak dipakai.
    vTaskDelay(portMAX_DELAY);
}