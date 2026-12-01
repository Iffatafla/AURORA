/*
  AURORA - PCB TX: Kalman Filter Anomaly Detector (L1-L4) + Pure CSV Logger + LoRa E32-900T30D
  =====================================================================================
  Board   : ESP32-WROOM-32D / 32E -> "ESP32 Dev Module"
  Core    : esp32 by Espressif 3.x (diuji untuk 3.3.11)
  Serial  : 115200 baud, line ending "Newline"
  Library : TIDAK perlu library tambahan

  Fitur Tambahan pada Versi Ini:
    1. Arsitektur Deteksi Anomali 4-Lapis (L1 - L4) On-Device berbasis Kalman Filter + NIS:
       - [L1] Validitas Data   : Deteksi I2C gagal, NaN, stuck value, & luar rentang fisik.
       - [L2] Batas Keselamatan: Deteksi cepat (1-3 sampel) Overvoltage, Low Batt, Overheat.
       - [L3] Kalman + NIS     : Estimasi state & Normalized Innovation Squared per subsistem.
       - [L4] Klasifikasi      : Keputusan 15 Anomaly Code berdasarkan konteks (duty, siang/malam, float).
    2. Mode Cetak CSV Murni (Pure CSV Logging Mode):
       - Aktif otomatis untuk kemudahan logging berjam-jam (Panel Surya + Baterai + Beban).
       - Ketika mode CSV murni aktif, pesan debug LoRa/PWM disembunyikan agar file log bersih 100%.
       - Ketik 'v' di Serial Monitor untuk berpindah antara Mode CSV Murni <-> Mode Tabel Telemetri.
       - Ketik 'header' untuk mencetak ulang baris judul kolom CSV.
    3. LoRa E32-900T30D (pasangan AURORA_RX_E32 / AURORA_RX_E32_proto):
       - CH 53 (915 MHz), air rate 2.4 kbps, FEC ON, 21 dBm, mode transparan alamat 0x0000.
       - Ketik 'c' = baca konfigurasi modul, 'w' = tulis ulang konfigurasi secara paksa.
*/

#include <Arduino.h>
#ifdef ARDUINO_ARCH_ESP32
#include <esp_system.h>
#endif
#include <Wire.h>
#include <math.h>
// Model L3 hasil identifikasi data nyata (kf_identify.py / pv_static.py, data 2-3 Nov 2026).
// File .h ini HARUS berada di folder sketch yang sama.
#include "kf_core.h"
#include "params_load.h"
#include "params_load_off.h"
#include "params_lamp_light.h"
#include "params_battery.h"
#include "params_pv_static.h"
void updateSoc();   // deklarasi awal (definisi di dekat buildCsvRow)
void startAdaptivePirMode();

// ================= Pin =================
const int PIN_SDA     = 21;
const int PIN_SCL     = 22;
const int PIN_LED_INT = 32;
const int PIN_PWM_HPL = 18;
const int PIN_BUZZ    = 23;
const int PIN_NTC5    = 33;
const int PIN_PIR     = 34;
const int PIN_SHORTED = 13;

const int PIN_LORA_RX  = 16;   // ESP RX  <- TXD modul
const int PIN_LORA_TX  = 17;   // ESP TX  -> RXD modul
const int PIN_LORA_M0  = 25;
const int PIN_LORA_M1  = 26;
const int PIN_LORA_AUX = 27;

// ================= Konfigurasi Alamat I2C INA219 =================
const uint8_t ADDR_INA_MAIN_DEFAULT = 0x44;
const uint8_t ADDR_INA_PV_DEFAULT   = 0x40;
const uint8_t ADDR_INA_BATT_DEFAULT = 0x41;

int addrInaMain = -1, addrInaPV = -1, addrInaBatt = -1;
int addrADS = -1, addrLM75 = -1;
// Pemetaan BH1750 sesuai hardware:
// - Index 0 (lux_amb  / Lingkungan)   : ADDR = VCC -> 0x5C
// - Index 1 (lux_lamp / Lampu LED HPL): ADDR = GND -> 0x23
const uint8_t ADDR_BH1750[2] = {0x5C, 0x23};
const uint8_t BH_AMB_MTREG   = 31;                                  // sensor lingkungan (lihat identifyDevices)
const float   LUX_AMB_MAX    = 65535.0f / 1.2f * 69.0f / BH_AMB_MTREG; // ~121.557 lux (batas jenuh)
bool hasBH[2] = {false, false};

// ================= Parameter Hardware =================
const float SHUNT_MAIN_OHM = 0.020f;   // R27 (Main SCC) = 20 mOhm
const float SHUNT_PV_OHM   = 0.020f;   // R18 (PV)       = 20 mOhm
const float SHUNT_BATT_OHM = 0.020f;   // R24 (BATT)     = 20 mOhm
const float VCC_NTC        = 3.30f;
const float R_PULLUP       = 33000.0f;   // pull-up 33 kOhm ke 3.3 V
const float NTC_R25        = 100000.0f;  // NTC 100 kOhm (pull-down ke GND) @ 25 C
const float NTC_BETA       = 3950.0f;

// ================= PWM / Timing =================
const int PWM_FREQ = 5000;
const int PWM_RES  = 10;               // Resolusi 10-bit (0..1023)
const int PWM_MAX  = (1 << PWM_RES) - 1;

const uint32_t READ_INTERVAL_MS   = 1000;
const uint32_t TOGGLE_PERIOD_MS   = 3000;
const uint32_t SWEEP_STEP_MS      = 50;
const uint32_t LORA_INTERVAL_MS   = 5000;
const uint32_t ACK_TIMEOUT_MS     = 3000;

// Langkah sesi logging otomatis (sesiD, sesiE, ...). Didefinisikan DI SINI (atas file) karena
// Arduino IDE membuat prototipe fungsi otomatis di bagian atas; tipe yang dipakai sebagai parameter
// fungsi harus sudah dikenal sebelum prototipe itu.
struct SeqStep { int16_t duty; uint16_t sec; int8_t mark; const char *say; };  // mark -2 = langkah senyap (tanpa buzzer/print)
// duty >= 0 : duty manual | -1 : mode a2 (PIR) | -10/-11/-12 : mode a3 (closed-loop) dengan level dipaksa
const int16_t STEP_CL_MOTION = -10;   // "gerakan"  -> setpoint SP_MOTION_W   (25 W)
const int16_t STEP_CL_COOL   = -11;   // "cooldown" -> setpoint SP_COOLDOWN_W (11 W)
const int16_t STEP_CL_STBY   = -12;   // "standby"  -> setpoint SP_STANDBY_W  (6,5 W)

// ================= Mode & State Kontrol Dimming =================
enum DimMode {
  MODE_MANUAL_PWM   = 0, // Manual 0..100% (dengan Soft-Ramp)
  MODE_TOGGLE       = 1, // Toggle 0% <-> 100% tiap 3 detik
  MODE_SWEEP        = 2, // Sweep 0% <-> 100%
  MODE_ADAPTIVE_SIM = 3, // Simulasi Adaptive Timer (10% -> 40% -> 20% -> 0%)
  MODE_ADAPTIVE_LUX = 4, // Adaptive TANPA PIR (murni berdasarkan BH1750 Ambient lux_amb)
  MODE_ADAPTIVE_PIR = 5, // Adaptive DENGAN PIR (berdasarkan BH1750 Ambient + gerakan PIR)
  MODE_CLOSED_LOOP  = 6, // Kendali daya closed-loop + derating suhu NTC3 (perintah clNN)
  MODE_PIR_CL       = 7  // Adaptive PIR + closed-loop: tiap level duty dijaga pada daya acuannya (a3)
};

DimMode  currentDimMode = MODE_MANUAL_PWM;
int      hplPercent     = 0;               // Nilai PWM aktual saat ini (0..100 %)
int      targetPercent  = 0;               // Target PWM yang dituju (Soft-Ramp)
uint32_t currentPwmRaw  = 0;
bool     gateOn         = false;
int      sweepDir       = 1;
int      adaptStage     = 0;
int      adaptTarget    = 20;

// Variabel state untuk Adaptive Dimming dengan PIR (MODE_ADAPTIVE_PIR)
uint32_t lastPirMotionMs = 0;
uint32_t lastSeenPirCount = 0;
bool     pirMotionActive = false;
// Batas duty maksimum demi keamanan lampu/driver (CC driver U8 tidak membatasi arus).
// SEMUA mode & sesi dibatasi ke nilai ini. Catatan: PWM hanya menurunkan daya RATA-RATA;
// arus puncak tetap dibatasi oleh setelan CV U8.
// =====================================================================
//   PENGATURAN CLOSED-LOOP (UBAH DI SINI SAJA) - dipakai mode a3 (PIR + closed-loop)
// =====================================================================
// Setpoint daya P_main [W] untuk tiap keadaan lampu. Bisa juga diubah saat jalan lewat Serial:
//   sp1=7   (standby)   sp2=12  (cooldown setelah gerakan)   sp3=25  (ada gerakan)
float SP_STANDBY_W  = 6.5f;    // tanpa gerakan (level standby)
float SP_COOLDOWN_W = 11.0f;   // 4 s setelah gerakan
float SP_MOTION_W   = 25.0f;   // ada gerakan (orang lewat)
const int   CL_DUTY_LIMIT   = 70;     // duty PWM maksimum yang boleh dipakai closed-loop [%]
const float CL_T_SOFT_START = 45.0f;  // mulai turunkan daya bertahap [C, NTC3 suhu lampu] (lampu murah: 6 Nov)
const float CL_T_SOFT_END   = 55.0f;  // di suhu ini setpoint tinggal CL_T_MIN_FRAC
const float CL_T_MIN_FRAC   = 0.40f;  // fraksi setpoint minimum saat panas
const float CL_T_CUTOFF     = 60.0f;  // >= ini: lampu ke standby
const float CL_DERATE_RATE  = 0.01f;  // perubahan faktor derating maks per detik (perlahan)
// ---------------------------------------------------------------------
//   PEREDUPAN BERTAHAP BERBASIS TEGANGAN BATERAI (masukan penguji no. 2 & 6)
// V_bat dirata-rata 60 s, hanya saat lampu menyala (tegangan berbeban).
// Turun level bila rata-rata < BAT_DOWN_V[i]; naik lagi hanya bila > BAT_DOWN_V[i] + BAT_HYS_V.
// Level: 0 normal 100% | 1 hemat 75% | 2 hemat 50% | 3 bertahan 25%. Di bawahnya SCC yang memutus beban (LVD).
// Angka ambang = perkiraan awal (BELUM divalidasi uji discharge). SCC putus beban di 11,2 V.
const float BAT_DOWN_V[3]  = {12.6f, 12.12f, 11.6f};
const float BAT_FRAC[4]    = {1.00f, 0.75f, 0.50f, 0.25f};
const float LAMP_MIN_W = 2.4f;   // batas bawah daya cabang lampu (~duty 6 %), C501 Pers. 2.11
const float BAT_HYS_V      = 0.3f;    // histeresis antar level (pengaman baterai, bukan label)
const int   BAT_AVG_S      = 60;      // panjang rata-rata
int   batLevel = 0;                   // level hemat aktif (dikirim sebagai bat_lvl)
float batAvgV  = NAN;                 // rata-rata V_bat berbeban 60 s
// =====================================================================

const int SESI_DUTY_MAX = 50;   // batas duty manual SAAT SESI (lampu baru 26 Nov: 50% = 25 W)
extern bool sessionActive;
const int DUTY_MAX = 40;
const int A2_MAX_DUTY = 47;   // 1 Des: level gerakan mode a2 (PIR open-loop) maks 47% (batas permintaan; ~26,0 W di 12,7 V menurut model statis)
const uint32_t PIR_FULL_MAX_MS = 45000;   // level penuh (gerakan) maks 45 s berturut-turut
const uint32_t PIR_REST_MS     = 60000;   // lalu standby paksa 60 s   // uji 1 Nov: >40% lampu mati (proteksi trip), 40% ~27 W P_main
// Duty standby (mode PIR, tanpa gerakan, malam).
const int standbyDuty = 10; // ~7 W P_main (uji 1 Nov)
const uint32_t PIR_HOLD_FULL_MS = 8000;    // Tahan 100% selama 8 detik sejak gerakan terakhir
const uint32_t PIR_COOLDOWN_MS  = 4000;    // Turun ke 20% selama 4 detik sebelum kembali Standby

// Kecepatan Soft-Ramp untuk mencegah inrush current / error saat lompat jauh (misal 0 -> 100)
// Naik/turun 2% setiap 40 ms (~2 detik dari 0% ke 100%, setara naik per 5% tiap 100 ms)
const uint32_t RAMP_INTERVAL_MS = 80;   // 2% tiap 80 ms: 25->100% ~3 s, 0->100% ~4 s. BERLAKU UNTUK SEMUA SESI & MODE
const int      RAMP_STEP_PCT    = 2;
uint32_t lastRampStep = 0;

// Mode output Serial: true = Hanya baris CSV murni (cocok untuk logging), false = Tabel telemetri
bool csvOnlyMode = true;

uint32_t lastToggle = 0, lastSweep = 0, lastAdaptState = 0, lastRead = 0, lastLoRa = 0;
volatile uint32_t pirRiseCount = 0;
uint32_t pirCountBase = 0;   // titik nol hitungan gerakan (perintah 'pr'); pirRiseCount sendiri tidak direset

struct Readings {
  float t    = 0.0f;                                        // Waktu berjalan (detik)
  float duty = 0.0f;                                        // Duty cycle (%)
  bool  mainOk = false; float mainV = 0, mainA = 0, mainW = 0;
  bool  pvOk   = false; float pvV   = 0, pvA   = 0, pvW   = 0;
  bool  battOk = false; float battV = 0, battA = 0, battW = 0, battAsq = 0;
  bool  lmOk   = false; float tBoard = NAN;
  float ntcV[5] = {NAN, NAN, NAN, NAN, NAN};
  float ntcT[5] = {NAN, NAN, NAN, NAN, NAN};
  bool  bhOk[2] = {false, false}; float lux[2] = {NAN, NAN};// lux[0]=lux_amb, lux[1]=lux_lamp
  int   pir   = 0;
  int   fault = 0;                                          // Kode anomali UTAMA (prioritas tertinggi, 0..14)
  const char *label = "NONE";                               // Label kode utama
  uint16_t faultMask = 0;                                   // SEMUA anomali aktif: bit k = kode k (0 = normal)
  bool  loraTx = false;                                     // baris ini diambil tepat setelah LoRa memancar
} data;

// LoRa statistik
HardwareSerial &LoRa = Serial2;
uint32_t txSeq = 0, txCount = 0, ackCount = 0;
uint32_t waitingAckSeq = 0, txTime = 0;
bool waitingAck = false;
String loraRxBuf;
uint32_t consecutiveLoraTimeout = 0;
// MODE LOGGING: false = kode 13 COMMUNICATION_FAULT tidak pernah dinaikkan (RX/dashboard tidak dinyalakan,
// atau konfigurasi LoRa gagal). Ubah ke true saat sistem lengkap (TX + RX + dashboard) dipakai.
const bool LORA_COMM_FAULT_ON = true;   // 30 Nov: diaktifkan lagi untuk deploy (false hanya untuk logging tanpa RX)
bool     loraTxFlag = false;   // 1 pada baris CSV berikutnya setelah LoRa memancar (untuk pipeline Python)

// =====================================================================
//        ARSITEKTUR DETEKSI ANOMALI 4-LAPIS (L1 - L4) ON-DEVICE
// =====================================================================

enum AnomalyCode {
  NONE                       = 0,  // 15. Normal (tidak ada anomali)
  PV_LOW_GENERATION          = 1,  // 1.  Cahaya terang tapi daya/arus PV rendah
  PV_SENSOR_FAULT            = 2,  // 2.  INA219 PV gagal baca / NaN / stuck / luar rentang fisik
  PV_ABNORMAL_VOLTAGE        = 3,  // 3.  Inovasi/NIS tegangan PV melonjak/anjlok tidak wajar
  BATTERY_LOW                = 4,  // 4.  Tegangan baterai di bawah batas aman (< V_BAT_LOW)
  BATTERY_ABNORMAL           = 5,  // 5.  NIS tegangan/arus baterai tinggi (drop/spike mendadak)
  BATTERY_OVERVOLTAGE        = 6,  // 6.  Tegangan baterai melebihi batas aman (> V_BAT_MAX)
  LAMP_FAULT                 = 7,  // 7.  Duty > 0 & daya masuk normal, tapi lux_lamp gelap / lampu mati
  LOAD_FAULT                 = 8,  // 8.  Duty > 0 tapi daya/arus beban (P_main) tidak sesuai model
  LOAD_LEAKAGE               = 9,  // 9.  Duty == 0 (mati) tapi masih ada arus/daya beban mengalir
  LIGHT_SENSOR_FAULT         = 10, // 10. Sensor BH1750 (amb/lamp) gagal baca / NaN / stuck
  THERMAL_ABNORMAL           = 11, // 11. Kenaikan suhu tidak wajar (NIS tinggi)
  THERMAL_OVERLIMIT          = 12, // 12. Suhu melewati batas keselamatan (> T_MAX_LIMIT)
  COMMUNICATION_FAULT        = 13, // 13. LoRa gagal transmisi / ACK timeout beruntun
  COMMUNICATION_DATA_INVALID = 14  // 14. Data sensor utama korup / gagal validasi paket
};

const char* getAnomalyLabel(AnomalyCode code) {
  switch (code) {
    case PV_LOW_GENERATION:          return "PV_LOW_GENERATION";
    case PV_SENSOR_FAULT:            return "PV_SENSOR_FAULT";
    case PV_ABNORMAL_VOLTAGE:        return "PV_ABNORMAL_VOLTAGE";
    case BATTERY_LOW:                return "BATTERY_LOW";
    case BATTERY_ABNORMAL:           return "BATTERY_ABNORMAL";
    case BATTERY_OVERVOLTAGE:        return "BATTERY_OVERVOLTAGE";
    case LAMP_FAULT:                 return "LAMP_FAULT";
    case LOAD_FAULT:                 return "LOAD_FAULT";
    case LOAD_LEAKAGE:               return "LOAD_LEAKAGE";
    case LIGHT_SENSOR_FAULT:         return "LIGHT_SENSOR_FAULT";
    case THERMAL_ABNORMAL:           return "THERMAL_ABNORMAL";
    case THERMAL_OVERLIMIT:          return "THERMAL_OVERLIMIT";
    case COMMUNICATION_FAULT:        return "COMMUNICATION_FAULT";
    case COMMUNICATION_DATA_INVALID: return "COMMUNICATION_DATA_INVALID";
    default:                         return "NONE";
  }
}

// ---------------- [L3] Struktur Kalman Filter 1D + NIS ----------------
struct KalmanNIS {
  float x;          // Estimasi state (x_hat)
  float P;          // Error covariance
  float Q;          // Process noise variance
  float R;          // Measurement noise variance
  float nu;         // Innovation / residual: nu = z - x_pred (bertanda + / -)
  float S;          // Innovation covariance: S = P_pred + R
  float nis;        // Normalized Innovation Squared: NIS = (nu * nu) / S
  bool  initialized;

  float update(float z, float u_expected = NAN) {
    if (!initialized) {
      x = isnan(u_expected) ? z : u_expected;
      P = R;
      nu = 0.0f; S = R; nis = 0.0f;
      initialized = true;
      return x;
    }

    // 1. Predict
    float x_pred = isnan(u_expected) ? x : (0.7f * x + 0.3f * u_expected);
    float P_pred = P + Q;

    // 2. Innovation & NIS
    nu  = z - x_pred;
    S   = P_pred + R;
    nis = (nu * nu) / S;

    // 3. Update (Soft-gating jika terjadi spike ekstrem agar state tidak rusak)
    float K = P_pred / S;
    if (nis > 25.0f) K *= 0.2f;
    x = x_pred + K * nu;
    P = (1.0f - K) * P_pred;
    return x;
  }

  void resetTo(float z) {
    if (!isnan(z)) {
      x = z; P = R; nu = 0.0f; S = R; nis = 0.0f; initialized = true;
    }
  }
};

// ---------------- [L1] Detektor Sensor Stuck (Nilai Membeku) ----------------
struct StuckDetector {
  float lastVal = NAN;
  int   sameCount = 0;

  bool checkStuck(float val, float eps, int maxRepeat) {
    if (isnan(val)) return false;
    if (!isnan(lastVal) && fabs(val - lastVal) <= eps) {
      sameCount++;
    } else {
      sameCount = 0;
      lastVal = val;
    }
    return (sameCount >= maxRepeat);
  }
};

// Instansiasi Kalman Filter per Subsistem (SUDAH DIKALIBRASI dari 740 sampel data Baseline PCB AURORA)
// Format: {x, P, Q (process noise), R (measurement noise), nu, S, nis, initialized}
KalmanNIS kfPvV      = {0, 1, 0.005f, 0.020f, 0, 1, 0, false}; // V_pv
KalmanNIS kfPvP      = {0, 1, 0.050f, 0.200f, 0, 1, 0, false}; // P_pv
KalmanNIS kfBattV    = {0, 1, 0.0002f,0.002f, 0, 1, 0, false}; // V_bat (sigma_noise ~ 0.005V)
KalmanNIS kfBattI    = {0, 1, 0.001f, 0.005f, 0, 1, 0, false}; // I_bat (termasuk pulsa LoRa TX +38mA tiap 5s)
KalmanNIS kfMainP    = {0, 1, 0.050f, 0.250f, 0, 1, 0, false}; // P_main (idle 1.47W, pulsa LoRa 1.93W)
KalmanNIS kfLuxLamp  = {0, 1, 1.000f, 5.000f, 0, 1, 0, false}; // Lux lampu BH1750 (0x23)
KalmanNIS kfTempBat  = {0, 1, 0.002f, 0.020f, 0, 1, 0, false}; // NTC #1 Baterai (sigma_step ~ 0.04 C)
KalmanNIS kfTempNtc3 = {0, 1, 0.002f, 0.020f, 0, 1, 0, false}; // NTC #3 Heatsink (sigma_step ~ 0.04 C)
KalmanNIS kfTempLm75 = {0, 1, 0.003f, 0.030f, 0, 1, 0, false}; // LM75B Board (resolusi 0.125 C)

StuckDetector stuckPvV, stuckBattV, stuckLuxAmb;

// ---------------- [L2] Safety Limits & Hysteresis (LFP 4S2P 12Ah & Panel 50W) ----------------
constexpr float VBAT_OV_ON   = 14.8f, VBAT_OV_OFF  = 14.6f;
constexpr float VBAT_LOW_ON  = 11.6f, VBAT_LOW_OFF = 12.0f; // = level hemat terakhir (25%); LVD SCC 11,2 V, LVR 12,8 V
constexpr float TBAT_MAX_ON  = 45.0f, TBAT_MAX_OFF = 42.0f;
constexpr float TCTRL_MAX_ON = 70.0f, TCTRL_MAX_OFF = 65.0f;
constexpr float VPV_MAX_ON   = 22.9f, VPV_MAX_OFF  = 22.4f;
constexpr float IPV_MAX      = 3.7f;
constexpr int   N_PERSIST    = 3;     // Persistensi tegangan & PV = 3 sampel; suhu = 1 sampel

// Konfigurasi Sensor Suhu yang Dipakai: NTC #1 (indeks 0 = Baterai) & NTC #3 (indeks 2 = Heatsink/SCC)
constexpr int   NTC_BATT_INDEX = 0;   // NTC #1 -> TBAT (45 C)
constexpr int   NTC_CTRL_INDEX = 2;   // NTC #3 -> TCTRL (70 C)

// Counter persistensi & status latch histeresis untuk [L2]
int  cntBattOV = 0, cntBattLow = 0, cntPvOver = 0;
bool latchBattOV = false, latchBattLow = false, latchPvOver = false;
bool latchTbatOver = false, latchTctrlOver = false;

int   rampSettlingSamples = 0; // Masa tenang 2 detik selama/setelah transisi dimming
float prevDutyKF = -1.0f;

// Parameter [L3] & [L4] (Dikalibrasi dari data Baseline CSV & Spesifikasi Lampu 30W)
const float NIS_THRESHOLD    = 9.0f;   // Ambang NIS = 9.0 (setara 3 sigma / Z = 3.0)
const float P_MAIN_IDLE_W    = 1.90f;  // 29 Nov: idle terukur 1,89-1,95 W (dulu 1,55)
// Daya idle board (ESP32+Sensor+LoRa) saat Duty = 0% (~1.47W - 1.93W)
const float NOMINAL_LAMP_W   = 52.9f;  // 29 Nov lampu baru: 0,529 W/% (dulu 45)
// Daya lampu ekstrapolasi ke duty 100% dari uji 1 Nov (10%=7 W, 40%=27 W P_main).
                                        // Hanya prior kasar; diganti parameter hasil identifikasi Kalman
const float NOMINAL_LAMP_LUX = 1082.0f; // 29 Nov lampu baru: 10,82 lux/% (dulu 1000)
// Ekspektasi lux lampu pada Duty 100% (Lux)

// =====================================================================
//      SIMULASI FAULT INJECTION VIA SERIAL (TANPA MERUSAK HARDWARE)
// =====================================================================
int      injectedFault     = 0;     // 0 = Normal (Sensor Asli), 1..14 = Injeksi Anomali 1..14
uint32_t faultStepCount    = 0;     // Counter sampel sejak fault diaktifkan
bool     autoFaultMode     = false; // Mode urutan otomatis f1 -> f14
uint32_t lastAutoFaultMs   = 0;
int      autoFaultStage    = 0;     // Genap = Normal (8 detik), Ganjil = Fault (10 detik)

// ---------------- Subsistem L3 teridentifikasi ----------------
Subsystem<LOAD_NU>       ssLoad(LOAD);           // z = P_main,  u = [duty, duty*(V_main-12,7)] (aktif duty >= 5%) v3 29 Nov
Subsystem<LOAD_OFF_NU>   ssLoadOff(LOAD_OFF);    // z = I_main,  u = V_main       (aktif duty < 1%, V_main > 5)
Subsystem<LAMP_LIGHT_NU> ssLamp(LAMP_LIGHT);     // z = lux_lamp,u = duty (aktif duty >= 5%) v3 29 Nov
const float BATT_DOMAIN_OFF_V = 12.0f;   // di bawah ini detektor BATTERY_ABNORMAL berhenti menilai
const float BATT_DOMAIN_ON_V  = 12.2f;   // di atas ini mulai menilai lagi (histeresis)
bool battOutDomain = false;
Subsystem<BATTERY_NU>    ssBatt(BATTERY);        // z = V_bat,   u = [I_bat, dI] (aktif V_main > 5) model v2
FlatlineDetector flatLoad(LOAD_FLAT_N), flatLamp(LAMP_LIGHT_FLAT_N), flatBatt(BATTERY_FLAT_N);
struct PvStaticState { int run = 0; bool flag = false; float exp = NAN, nu = 0, nis = NAN; int scanRun = 0; } pvS;

void clearAnomalyLatchesAndResetKF() {
  cntBattOV = cntBattLow = cntPvOver = 0;
  latchBattOV = latchBattLow = latchPvOver = false;
  latchTbatOver = latchTctrlOver = false;
  consecutiveLoraTimeout = 0;
  // Izinkan Kalman Filter menyesuaikan kembali ke nilai sensor asli pada pembacaan berikutnya
  kfPvV.initialized      = false;
  kfPvP.initialized      = false;
  kfBattV.initialized    = false;
  kfBattI.initialized    = false;
  kfMainP.initialized    = false;
  kfLuxLamp.initialized  = false;
  ssLoad.reset(); ssLoadOff.reset(); ssLamp.reset(); ssBatt.reset();
  flatLoad.reset(); flatLamp.reset(); flatBatt.reset();
  pvS = PvStaticState();
  kfTempBat.initialized  = false;
  kfTempNtc3.initialized = false;
  kfTempLm75.initialized = false;
}

void setFaultInjection(int code, bool fromAuto = false) {
  if (!fromAuto) autoFaultMode = false;
  injectedFault  = constrain(code, 0, 14);
  faultStepCount = 0;
  if (injectedFault == 0) {
    clearAnomalyLatchesAndResetKF();
    if (!csvOnlyMode) Serial.println(F(">> [FAULT INJECTION OFF] Kembali ke pembacaan sensor murni (NONE)"));
  } else {
    clearAnomalyLatchesAndResetKF();
    if (!csvOnlyMode) {
      Serial.printf(">> [FAULT INJECTION AKTIF] Kode #%d -> %s\n",
                    injectedFault, getAnomalyLabel((AnomalyCode)injectedFault));
    }
  }
}

void startAutoFaultTest() {
  autoFaultMode   = true;
  autoFaultStage  = 1; // Langsung mulai dari Fault #1 (PV_LOW_GENERATION)
  lastAutoFaultMs = millis();
  setFaultInjection(1, true);
  if (!csvOnlyMode) {
    Serial.println(F(">> [AUTO FAULT TEST AKTIF] Menguji kode f1 s/d f14 bergantian otomatis (10s Fault / 6s Normal)"));
  }
}

// Memodifikasi data sensor di memori sesaat sebelum masuk ke Lapisan L1-L4
void applyFaultInjection() {
  if (autoFaultMode) {
    uint32_t holdMs = (injectedFault > 0) ? 10000 : 6000; // 10 detik Fault, 6 detik Normal (jeda pemulihan)
    if (millis() - lastAutoFaultMs >= holdMs) {
      lastAutoFaultMs = millis();
      autoFaultStage++;
      if (autoFaultStage > 28) {
        // Selesai seluruh 14 anomali -> kembali ke Normal permanen
        autoFaultMode = false;
        setFaultInjection(0, true);
      } else if (autoFaultStage % 2 == 0) {
        setFaultInjection(0, true); // Jeda Normal di antara fault
      } else {
        int nextFault = (autoFaultStage + 1) / 2;
        setFaultInjection(nextFault, true);
      }
    }
  }

  if (injectedFault == 0) return;
  faultStepCount++;

  switch (injectedFault) {
    case PV_LOW_GENERATION: // f1: Siang terik (lux_amb tinggi), baterai belum penuh, tapi daya/tegangan PV anjlok
      data.bhOk[0] = true; data.lux[0] = 2500.0f;
      data.pvOk    = true; data.pvV    = 3.20f; data.pvA = 0.010f; data.pvW = 0.03f;
      kfPvV.resetTo(3.20f); // Jaga agar NIS PV tenang sehingga masuk ke PV_LOW_GENERATION (bukan abnormal voltage)
      break;

    case PV_SENSOR_FAULT: // f2: Sensor INA219 PV lepas / NaN (Ditangkap oleh [L1])
      data.pvOk = false; data.pvV = NAN; data.pvA = NAN; data.pvW = NAN;
      break;

    case PV_ABNORMAL_VOLTAGE: // f3: Siang hari, tegangan PV berfluktuasi tajam -> NIS PV > 9.0 (Ditangkap [L3]+[L4])
      data.bhOk[0] = true; data.lux[0] = 2200.0f;
      data.pvOk    = true;
      if (faultStepCount == 1) kfPvV.resetTo(14.0f);
      data.pvV = (faultStepCount % 2 == 1) ? 18.5f : 11.5f;
      data.pvA = 0.85f;
      data.pvW = data.pvV * data.pvA;
      break;

    case BATTERY_LOW: // f4: Tegangan baterai drop ke 10.65V (< 11.0V) -> Ditangkap [L2] setelah 3 sampel
      data.battOk = true;
      data.battV  = 10.65f;
      break;

    case BATTERY_ABNORMAL: // f5: Tegangan baterai mengalami spike/sag mendadak di zona aman -> NIS Bat > 9.0 ([L3]+[L4])
      data.battOk = true;
      if (faultStepCount == 1) kfBattV.resetTo(12.20f);
      data.battV = (faultStepCount % 2 == 1) ? 12.85f : 11.65f;
      break;

    case BATTERY_OVERVOLTAGE: // f6: Tegangan baterai melonjak ke 15.05V (> 14.8V) -> Ditangkap [L2] setelah 3 sampel
      data.battOk = true;
      data.battV  = 15.05f;
      break;

    case LAMP_FAULT: { // f7: Lampu diberi Duty >= 50%, daya listrik normal, TAPI lux_lamp gelap (LED putus/tertutup)
      if (data.duty < (float)DUTY_MAX) { data.duty = (float)DUTY_MAX; prevDutyKF = (float)DUTY_MAX; rampSettlingSamples = 0; }
      float expW   = P_MAIN_IDLE_W + (data.duty / 100.0f) * NOMINAL_LAMP_W;
      data.mainOk  = true; data.mainV = 12.0f; data.mainW = expW; data.mainA = expW / 12.0f;
      kfMainP.resetTo(expW);
      data.bhOk[1] = true;
      if (faultStepCount == 1) kfLuxLamp.resetTo(80.0f);
      data.lux[1]  = 0.5f; // Gelap padahal daya mengalir normal
      break;
    }

    case LOAD_FAULT: { // f8: Lampu diberi Duty >= 50%, tapi beban terbuka / arus putus (P_main drop ke idle)
      if (data.duty < (float)DUTY_MAX) { data.duty = (float)DUTY_MAX; prevDutyKF = (float)DUTY_MAX; rampSettlingSamples = 0; }
      float expW  = P_MAIN_IDLE_W + (data.duty / 100.0f) * NOMINAL_LAMP_W;
      if (faultStepCount == 1) kfMainP.resetTo(expW);
      data.mainOk = true; data.mainV = 12.0f; data.mainA = 0.123f; data.mainW = 1.47f;
      break;
    }

    case LOAD_LEAKAGE: // f9: Lampu mati (Duty 0%), tapi ada arus bocor besar (0.48A / 5.7W)
      data.duty   = 0.0f; prevDutyKF = 0.0f; rampSettlingSamples = 0;
      data.mainOk = true; data.mainV = 11.9f; data.mainA = 0.480f; data.mainW = 5.71f;
      kfMainP.resetTo(5.71f);
      break;

    case LIGHT_SENSOR_FAULT: // f10: Sensor BH1750 gagal dibaca / NaN (Ditangkap oleh [L1])
      data.bhOk[0] = false; data.lux[0] = NAN;
      break;

    case THERMAL_ABNORMAL: // f11: Suhu NTC1 naik mendadak (+2.5 C/sampel) tapi masih di bawah 45 C -> NIS Temp > 9.0
      if (faultStepCount == 1) kfTempBat.resetTo(28.5f);
      kfTempBat.x    = 28.5f; // Tahan referensi prediktor agar lonjakan terus menghasilkan inovasi positif besar
      data.ntcT[0]   = 33.5f + (faultStepCount % 4) * 1.2f; // 33.5 C .. 37.1 C (< 45 C)
      break;

    case THERMAL_OVERLIMIT: // f12: Suhu NTC1 melewati batas keselamatan TBAT_MAX_ON (47.5 C > 45.0 C) -> Ditangkap [L2]
      data.ntcT[0] = 47.5f;
      break;

    case COMMUNICATION_FAULT: // f13: Modul LoRa gagal memancarkan paket >= 3x berturut-turut
      consecutiveLoraTimeout = 4;
      break;

    case COMMUNICATION_DATA_INVALID: // f14: Kegagalan serentak bus sensor utama (Ditangkap [L1])
      data.battOk = false; data.mainOk = false; data.pvOk = false;
      data.battV  = NAN;   data.mainV  = NAN;   data.pvV  = NAN;
      break;
  }
}

void evaluateAnomalyLayers() {
  // Deteksi apakah PWM sedang proses transisi (Soft-Ramp) atau baru saja berubah
  bool isRamping   = (hplPercent != targetPercent);
  bool dutyChanged = (prevDutyKF >= 0.0f && fabs(data.duty - prevDutyKF) > 1.5f) || isRamping;   // langkah 1% (closed-loop) bukan transisi
  prevDutyKF = data.duty;

  if (dutyChanged) {
    rampSettlingSamples = 2; // Beri waktu 2 sampel (2 detik) setelah PWM stabil
    if (data.mainOk)  kfMainP.resetTo(data.mainW);
    if (data.bhOk[1]) kfLuxLamp.resetTo(data.lux[1]);
  } else if (rampSettlingSamples > 0) {
    rampSettlingSamples--;
    if (data.mainOk)  kfMainP.resetTo(data.mainW);
    if (data.bhOk[1]) kfLuxLamp.resetTo(data.lux[1]);
  }

  // Ambil suhu hanya dari 3 sensor yang terpasang: NTC #1 (Baterai), NTC #3 (Heatsink/Ctrl), dan LM75B (Board)
  float tBat  = (!isnan(data.ntcT[NTC_BATT_INDEX]) && data.ntcT[NTC_BATT_INDEX] > -20.0f && data.ntcT[NTC_BATT_INDEX] < 120.0f)
                ? data.ntcT[NTC_BATT_INDEX] : NAN;
  float tNtc3 = (!isnan(data.ntcT[NTC_CTRL_INDEX]) && data.ntcT[NTC_CTRL_INDEX] > -20.0f && data.ntcT[NTC_CTRL_INDEX] < 120.0f)
                ? data.ntcT[NTC_CTRL_INDEX] : NAN;
  float tLm75 = (data.lmOk && !isnan(data.tBoard) && data.tBoard > -20.0f && data.tBoard < 120.0f)
                ? data.tBoard : NAN;

  // tCtrl adalah nilai tertinggi antara LM75B dan NTC #3
  float tCtrl = tLm75;
  if (!isnan(tNtc3) && (isnan(tCtrl) || tNtc3 > tCtrl)) tCtrl = tNtc3;

  float maxTemp = tCtrl;
  if (!isnan(tBat) && (isnan(maxTemp) || tBat > maxTemp)) maxTemp = tBat;

  // ===================================================================
  // [L1] LAPISAN 1: VALIDITAS DATA (Gagal Baca, NaN, Stuck, Rentang Fisik)
  // ===================================================================
  bool pvValid    = data.pvOk   && !isnan(data.pvV)   && (data.pvV >= -0.5f  && data.pvV <= 32.0f);
  bool battValid  = data.battOk && !isnan(data.battV) && (data.battV >= 3.0f && data.battV <= 25.0f);
  bool mainValid  = data.mainOk && !isnan(data.mainV) && (data.mainW >= -1.0f && data.mainW <= 150.0f);
  bool ambValid   = data.bhOk[0] && !isnan(data.lux[0]) && (data.lux[0] >= 0.0f && data.lux[0] <= LUX_AMB_MAX + 1.0f);
  bool lampValid  = data.bhOk[1] && !isnan(data.lux[1]) && (data.lux[1] >= 0.0f && data.lux[1] <= 100000.0f);
  bool tempValid  = !isnan(maxTemp) && (maxTemp >= -10.0f && maxTemp <= 110.0f);

  // Deteksi stuck (khusus saat nilai tidak nol tapi membeku persis selama 120 sampel)
  if (pvValid && data.pvV > 1.0f && stuckPvV.checkStuck(data.pvV, 0.0001f, 120))       pvValid = false;
  // nilai jenuh (matahari sangat terik) BUKAN sensor rusak -> tidak dihitung sebagai stuck
  if (ambValid && data.lux[0] > 5.0f && data.lux[0] < 0.99f * LUX_AMB_MAX
      && stuckLuxAmb.checkStuck(data.lux[0], 0.001f, 180)) ambValid = false;

  // Hasil L1 DISIMPAN dulu, tidak langsung return: sensor yang rusak tidak boleh
  // menutupi alarm keselamatan L2 dari sensor lain yang masih valid (mis. BH1750 lepas
  // tidak boleh membuat THERMAL_OVERLIMIT hilang).

  // ===================================================================
  // [L3] UPDATE KALMAN FILTER + NIS - hanya dengan data yang VALID
  //      (data rusak tidak boleh masuk ke filter)
  // ===================================================================
  float expMainP   = P_MAIN_IDLE_W + (data.duty / 100.0f) * NOMINAL_LAMP_W;
  float expLuxLamp = (data.duty / 100.0f) * NOMINAL_LAMP_LUX;

  if (pvValid)   { kfPvV.update(data.pvV); kfPvP.update(data.pvW); }
  if (battValid) { kfBattV.update(data.battV); kfBattI.update(data.battA); }
  if (mainValid) kfMainP.update(data.mainW, expMainP);
  if (lampValid) kfLuxLamp.update(data.lux[1], expLuxLamp);
  if (!isnan(tBat))  kfTempBat.update(tBat);   // NTC #1 (Baterai)
  if (!isnan(tNtc3)) kfTempNtc3.update(tNtc3); // NTC #3 (Heatsink/Controller)
  if (!isnan(tLm75)) kfTempLm75.update(tLm75); // LM75B (Board PCB)

  // ---- L3 model teridentifikasi (sama persis dengan pipeline Python) ----
  // Sampel tepat sebelum & sesudah TX LoRa dilewati (lonjakan arus modul ~+25..60 mA), sama dengan
  // kolom lora_tx yang diperlebar ke baris -1 dan 0 di pipeline. Filter tetap memprediksi (predictOnly).
  bool txMask = data.loraTx || ((millis() - lastLoRa) >= (LORA_INTERVAL_MS - READ_INTERVAL_MS));
  float dutyF = data.duty / 100.0f;
  {   // load: aktif duty >= 0.05
    bool act = mainValid && dutyF >= 0.05f;
    if (!act) { ssLoad.reset(); flatLoad.reset(); }
    else { float u[LOAD_NU] = {dutyF, dutyF * (data.mainV - LOAD_VREF)}; flatLoad.update(data.mainA); ssLoad.push(txMask ? NAN : data.mainW, u); }
  }
  {   // load_off: aktif duty < 0.01 dan V_main > 5
    bool act = mainValid && dutyF < 0.01f && data.mainV > 5.0f;
    if (!act) ssLoadOff.reset();
    else { float u[1] = {data.mainV}; ssLoadOff.push(txMask ? NAN : data.mainA, u); }
  }
  {   // lamp_light: aktif duty >= 0.05 (butuh lux lampu & lux lingkungan valid)
    bool act = lampValid && dutyF >= 0.05f;
    if (!act) { ssLamp.reset(); flatLamp.reset(); }
    else { float u[LAMP_LIGHT_NU] = {dutyF}; flatLamp.update(data.lux[1]); ssLamp.push(data.lux[1], u); }
  }
  {   // battery: aktif V_main > 5
    bool act = battValid && mainValid && data.mainV > 5.0f;
    // 30 Nov: model baterai hanya valid untuk Vbat >= 12 V (domain latih). Histeresis 12.0 / 12.2 V.
    // Di bawahnya BATTERY_LOW + peredupan yang menangani; detektor NIS tidak dinilai (hindari alarm model-di-luar-domain).
    if (battValid && !isnan(data.battV)) {
      if (battOutDomain && data.battV > BATT_DOMAIN_ON_V) battOutDomain = false;
      else if (!battOutDomain && data.battV < BATT_DOMAIN_OFF_V) battOutDomain = true;
    }
    if (battOutDomain) act = false;
    // v2 (19 Nov): u = [I_bat, dI_bat]; lewati + reset filter saat sapuan MPPT atau lompatan arus > 1 A
    static float prevBattA = NAN; static int battSkip = 0;
    float dI = isnan(prevBattA) ? 0.0f : data.battA - prevBattA;
    if (battValid) prevBattA = data.battA;
    bool sweep = (data.pvOk && data.pvV >= 18.0f && data.pvA < 0.3f) || fabsf(dI) > BATTERY_SKIP_DI_A;
    if (sweep) battSkip = BATTERY_SKIP_N;
    if (!act) { ssBatt.reset(); flatBatt.reset(); prevBattA = NAN; }
    else if (battSkip > 0) { battSkip--; ssBatt.reset(); flatBatt.update(data.battA); }
    else { float u[BATTERY_NU] = {data.battA, dI}; flatBatt.update(data.battA); ssBatt.push(data.battV, u); }
  }

  // ===================================================================
  // [L2] LAPISAN 2: BATAS KESELAMATAN + HISTERESIS (Prioritas Tertinggi)
  //      - Suhu (TBAT & TCTRL) : Persistensi = 1 sampel
  //      - Tegangan & PV       : Persistensi = N_PERSIST (3 sampel)
  // ===================================================================

  // 1. Evaluasi Suhu Baterai (1 sampel untuk ON, histeresis turun di bawah TBAT_MAX_OFF)
  if (!isnan(tBat)) {
    if (tBat >= TBAT_MAX_ON)       latchTbatOver = true;
    else if (tBat <= TBAT_MAX_OFF) latchTbatOver = false;
  }

  // 2. Evaluasi Suhu Controller/Board (1 sampel untuk ON, histeresis turun di bawah TCTRL_MAX_OFF)
  if (!isnan(tCtrl)) {
    if (tCtrl >= TCTRL_MAX_ON)       latchTctrlOver = true;
    else if (tCtrl <= TCTRL_MAX_OFF) latchTctrlOver = false;
  }

  // 3. Evaluasi Battery Overvoltage (N_PERSIST = 3 sampel untuk ON, histeresis VBAT_OV_OFF)
  //    Tegangan/PV hanya dievaluasi bila sensornya valid (NaN tidak boleh dianggap aman/bahaya)
  if (!battValid) {
    cntBattOV = cntBattLow = 0;          // status latch dipertahankan sampai data valid lagi
  } else if (data.battV >= VBAT_OV_ON) {
    if (++cntBattOV >= N_PERSIST) latchBattOV = true;
  } else {
    cntBattOV = 0;
    if (data.battV <= VBAT_OV_OFF) latchBattOV = false;
  }

  // 4. Evaluasi Battery Low Voltage (N_PERSIST = 3 sampel untuk ON, histeresis VBAT_LOW_OFF)
  if (!battValid) {
    // dilewati (lihat di atas)
  } else if (data.battV <= VBAT_LOW_ON) {
    if (++cntBattLow >= N_PERSIST) latchBattLow = true;
  } else {
    cntBattLow = 0;
    if (data.battV >= VBAT_LOW_OFF) latchBattLow = false;
  }

  // 5. Evaluasi PV Overvoltage / Overcurrent (N_PERSIST = 3 sampel untuk ON, histeresis VPV_MAX_OFF)
  if (!pvValid) {
    cntPvOver = 0;
  } else if (data.pvV >= VPV_MAX_ON || data.pvA >= IPV_MAX) {
    if (++cntPvOver >= N_PERSIST) latchPvOver = true;
  } else {
    cntPvOver = 0;
    if (data.pvV <= VPV_MAX_OFF && data.pvA < IPV_MAX) latchPvOver = false;
  }

  // ===================================================================
  // KELUARAN MULTI-ANOMALI
  //   - SEMUA anomali yang aktif dicatat di data.faultMask (bit k = kode k)
  //   - data.fault / data.label = kode UTAMA, yaitu yang pertama di-raise
  //     sesuai urutan prioritas L2 > L1 > L3/L4 (urutan pemanggilan di bawah)
  //   - Cek L3/L4 hanya memakai sensor yang VALID, jadi sensor rusak tidak
  //     menghasilkan alarm turunan palsu, tapi juga tidak menutupi alarm lain.
  // ===================================================================
  data.fault = NONE;
  data.label = getAnomalyLabel(NONE);
  data.faultMask = 0;
  auto raise = [](AnomalyCode c) {
    data.faultMask |= (uint16_t)(1u << (int)c);
    if (data.fault == NONE) { data.fault = c; data.label = getAnomalyLabel(c); }
  };

  // [L2] keselamatan
  if (latchTbatOver || latchTctrlOver) raise(THERMAL_OVERLIMIT);
  if (latchBattOV)                     raise(BATTERY_OVERVOLTAGE);
  if (latchBattLow)                    raise(BATTERY_LOW);
  if (latchPvOver)                     raise(PV_ABNORMAL_VOLTAGE);

  // [L1] validitas (per sensor, boleh lebih dari satu)
  if (!battValid && !mainValid && !pvValid) raise(COMMUNICATION_DATA_INVALID);
  if (!pvValid)                             raise(PV_SENSOR_FAULT);
  if (!ambValid || !lampValid)              raise(LIGHT_SENSOR_FAULT);
  if (!battValid || !mainValid || !tempValid) raise(COMMUNICATION_DATA_INVALID);

  // ===================================================================
  // [L4] LAPISAN 4: KLASIFIKASI KONTEKSTUAL (Gabungan L3 + Konteks Operasi)
  // ===================================================================
  bool isDaytime   = ambValid && (data.lux[0] > 1000.0f); // Siang hari (butuh lux_amb valid)
  // Histeresis SCC Keeper1220: arus PV ditahan saat V_bat ~14.x V, pulih saat V_bat < 13.0 V.
  // Latch ini harus sama dengan scc_hold di convert_aurora.py.
  static int8_t sccHold = -1;                 // -1 = belum diketahui (baru boot)
  float vbNow = kfBattV.x;
  if (sccHold < 0)
    sccHold = (vbNow >= 14.0f || (vbNow >= 13.0f && data.pvA < 0.05f && data.lux[0] >= 2000.0f)) ? 1 : 0;
  else if (vbNow >= 14.0f) sccHold = 1;
  else if (vbNow < 13.0f)  sccHold = 0;   // Keeper1220 4S LiFePO4: resume 13.0 V
  bool isFloatFull = (sccHold == 1);          // SCC hold / baterai penuh

  // 1. Kebocoran arus beban saat lampu mati stabil
  // load_off: arus lebih BESAR dari prediksi saat lampu mati = bocor. Batas absolut 0.30 A sebagai cadangan.
  if (mainValid && rampSettlingSamples == 0 && data.duty == 0.0f
      && ((ssLoadOff.flag && ssLoadOff.kf.nu > 0.0f) || data.mainA > 0.30f))
    raise(LOAD_LEAKAGE);

  // 2. Beban & lampu saat menyala stabil (duty >= 5% dan soft-ramp selesai). Sama dengan run_all.py
  //    Dibuat LONGGAR (4 Nov): ambang NIS 1.5x val, 10 sampel berturut-turut, batas rasio lebar,
  //    Revisi 15 Nov: histeresis pelepasan DIHAPUS, alarm lepas begitu kondisinya hilang (persistence tetap).
  const int FAULT_RATIO_N   = 3;    // detik berturut-turut aturan rasio (29 Nov: 10 -> 3, latensi ~3-4 s, 0 alarm palsu di train/val/test)
  const float RATIO_P_C      = 1.19f;    // [W]        konstanta model statis P_main (29 Nov)
  const float RATIO_P_K      = 0.5286f;  // [W/%]
  const float RATIO_P_KV     = 0.1818f;  // [W/(% V)]
  const float RATIO_L_K      = 10.82f;   // [lux/%]
  const float RATIO_DUTY_MIN = 10.0f;    // [%] aturan rasio aktif mulai duty ini
  const float KF_GATE_FRAC   = 0.25f;    // gerbang besar-efek flag KF (fraksi nilai harapan)
  static int  loadRatioCnt = 0, lampRatioCnt = 0;
  static bool loadLatch = false, lampLatch = false;
  if (data.duty < 5.0f) {                       // lampu mati: tidak ada fault beban/lampu
    loadLatch = lampLatch = false; loadRatioCnt = lampRatioCnt = 0;
  } else if (rampSettlingSamples == 0) {        // saat transisi soft-ramp: status dipertahankan
    // Revisi 29 Nov (lampu BARU, fit dari sesiD_28Nov, cek di val/test/F1/F2):
    //   P_main ~ 1,19 + 0,5286 W/% x duty + 0,1818 x duty x (V_main - 12,7)   (40 % @12,7 V -> 22,3 W)
    //   lux_lamp ~ 10,82 lux/% x duty                                          (40 % -> 433 lux)
    //   Suku V wajib: daya lampu turun ~7 W per volt pada duty 40 % (11,46 V -> 13,3 W, prediksi 13,3 W).
    // Duty di atas 40 % dipotong ke 40 (belum ada data normal >40 % untuk lampu baru).
    // Aturan rasio berlaku mulai duty 10 % (dulu 20 %): pada 10 % lampu baru 7 W vs idle 1,9 W -> terpisah jelas.
    float dRef      = min(data.duty, 40.0f);
    float expPRatio = RATIO_P_C + RATIO_P_K * dRef + RATIO_P_KV * dRef * (data.mainV - LOAD_VREF);
    float expLRatio = RATIO_L_K * dRef;
    bool loadRatio = mainValid && dRef >= RATIO_DUTY_MIN && (data.mainW < (0.6f * expPRatio) || data.mainW > (2.0f * expPRatio));
    bool lampRatio = lampValid && dRef >= RATIO_DUTY_MIN && data.lux[1] < (0.3f * expLRatio);
    loadRatioCnt = loadRatio ? loadRatioCnt + 1 : 0;
    lampRatioCnt = lampRatio ? lampRatioCnt + 1 : 0;
    // Gerbang besar-efek (29 Nov): flag KF (signifikan secara statistik) baru jadi FAULT bila simpangannya
    // juga > KF_GATE_FRAC x nilai harapan (signifikan secara praktis). Tanpa gerbang, R/Q lampu baru sangat
    // kecil -> simpangan 7-15 % (tegangan turun, posisi sensor beda) sudah memicu LOAD/LAMP_FAULT palsu
    // (F1/F2 fase normal: 107 & 62 detik alarm palsu). Dengan gerbang 25 %: 0 detik.
    bool loadKF = ssLoad.flag && fabsf(ssLoad.kf.nu) > KF_GATE_FRAC * expPRatio;
    bool lampKF = ssLamp.flag && ssLamp.kf.nu < -KF_GATE_FRAC * expLRatio;
    bool loadRaw = mainValid && (loadKF || flatLoad.flag || loadRatioCnt >= FAULT_RATIO_N);
    // 30 Nov: flatline lux_lamp TIDAK lagi memicu LAMP_FAULT. Di standby a3 (duty tetap ~10 %) lux lampu baru
    //   bisa identik >300 s (log malam 30 Nov: 327 s) -> LAMP_FAULT palsu 28 s. Sensor beku tetap tertangkap
    //   oleh KF + aturan rasio begitu duty berubah (lux tidak ikut berubah -> residu besar).
    bool lampRaw = lampValid && (lampKF || lampRatioCnt >= FAULT_RATIO_N);
    loadLatch = loadRaw;
    lampLatch = lampRaw;
  }
  if (loadLatch) raise(LOAD_FAULT);
  if (lampLatch) raise(LAMP_FAULT);

  // 3. PV pada siang hari
  // Model PV statis: P_pv_exp = k*lux + c. Dilewati saat SCC menahan arus (isFloatFull) dan saat
  // sapuan MPPT (V_pv >= 18 V & I_pv < 0.2 A, maks 10 s; lebih lama dari itu = panel terlepas -> dinilai).
  bool pvScan = pvValid && data.pvV >= 18.0f && data.pvA < 0.2f;
  pvS.scanRun = pvScan ? pvS.scanRun + 1 : 0;
  bool pvAct = isDaytime && pvValid && data.lux[0] >= PV_LUX_MIN && !isFloatFull && !(pvScan && pvS.scanRun <= 10);
  if (pvAct) {
    float e  = PV_K * data.lux[0];
    pvS.exp  = e + PV_C;
    pvS.nu   = data.pvW - pvS.exp;
    pvS.nis  = pvS.nu * pvS.nu / (PV_S0SQ + PV_SRSQ * e * e);
    pvS.run  = (pvS.nis > PV_NIS_THR) ? pvS.run + 1 : 0;
    pvS.flag = (pvS.run >= PV_CONSEC);
  } else {
    pvS.run = 0; pvS.flag = false; pvS.nis = NAN; pvS.exp = NAN;
  }
  // Hanya residu NEGATIF (daya lebih rendah dari yang seharusnya) yang berarti PV_LOW_GENERATION
  if (pvS.flag && pvS.nu < 0.0f) raise(PV_LOW_GENERATION);

  // 4. Dinamika baterai
  if (battValid && !battOutDomain && (ssBatt.flag || flatBatt.flag))
    raise(BATTERY_ABNORMAL);

  // 5. Dinamika termal (kenaikan mendadak NTC #1, NTC #3, atau LM75B)
  // Revisi 4 Nov: NIS dummy terlalu sensitif (pemanasan lampu normal dianggap anomali).
  // Data 4 Nov: kenaikan NTC3 normal maks 9.3 C/menit (jendela 60 s), suhu maks 55 C.
  // THERMAL_ABNORMAL bila: laju naik NTC3 > 15 C/menit, ATAU NTC3 >= 60 C (peringatan sebelum
  // batas 70 C), ATAU suhu board LM75 >= 55 C. Dilepas dengan histeresis (laju < 10 C/menit, NTC3 < 57 C).
  static float tBuf[60]; static int tHead = 0, tCnt = 0; static bool thermLatch = false;
  float rate = NAN;
  if (!isnan(tNtc3)) {
    if (tCnt == 60) rate = tNtc3 - tBuf[tHead];         // kenaikan selama 60 s (C/menit)
    tBuf[tHead] = tNtc3; tHead = (tHead + 1) % 60; if (tCnt < 60) tCnt++;
  }
  bool thermOn  = (!isnan(rate) && rate > 15.0f) || (!isnan(tNtc3) && tNtc3 >= 60.0f) || (!isnan(tLm75) && tLm75 >= 55.0f);
  thermLatch = thermOn;   // revisi 15 Nov: tanpa histeresis pelepasan (persistence 3 s di bawah)
  if (thermLatch) raise(THERMAL_ABNORMAL);

  // 6. Kegagalan komunikasi LoRa
  if (LORA_COMM_FAULT_ON && consecutiveLoraTimeout >= 3) raise(COMMUNICATION_FAULT);

  // ===================================================================
  // Histeresis label DIHAPUS (15 Nov). Yang dipakai hanya PERSISTENCE (tunda-nyala).
  // Kode utama dihitung ulang dari mask dengan urutan prioritas L2 > L1 > L3/L4.
  // ===================================================================
  // PERSISTENCE (tunda-nyala) untuk kode yang sebelumnya langsung aktif dari 1 sampel:
  // sensor gagal baca (L1) dan batas absolut kebocoran arus. Harus 3 sampel berturut-turut.
  // Kode lain sudah punya persistensi sendiri (L2: 3 sampel, LOAD/LAMP: 10 s, PV: 5, dst.).
  const int PERSIST_ON_N = 3;
  static const uint8_t PERSIST_CODES[] = {PV_SENSOR_FAULT, LOAD_LEAKAGE, LIGHT_SENSOR_FAULT, THERMAL_ABNORMAL, COMMUNICATION_DATA_INVALID};
  static uint8_t onCnt[15] = {0};
  for (uint8_t c : PERSIST_CODES) {
    if (data.faultMask & (1u << c)) { if (onCnt[c] < 255) onCnt[c]++; }
    else onCnt[c] = 0;
    if (onCnt[c] < PERSIST_ON_N) data.faultMask &= (uint16_t)~(1u << c);
  }

  static const uint8_t PRIO[] = {12, 6, 4, 3, 14, 2, 10, 9, 8, 7, 1, 5, 11, 13};
  data.fault = NONE; data.label = getAnomalyLabel(NONE);
  for (uint8_t c : PRIO) if (data.faultMask & (1u << c)) { data.fault = c; data.label = getAnomalyLabel((AnomalyCode)c); break; }
}

// =====================================================================
//                              I2C Helper
// =====================================================================
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool i2cWrite16(uint8_t addr, uint8_t reg, uint16_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val >> 8);
  Wire.write(val & 0xFF);
  return Wire.endTransmission() == 0;
}

bool i2cWriteByte(uint8_t addr, uint8_t b) {
  Wire.beginTransmission(addr);
  Wire.write(b);
  return Wire.endTransmission() == 0;
}

bool i2cRead16(uint8_t addr, uint8_t reg, uint16_t &out) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 2) != 2) return false;
  out = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

// =====================================================================
//                     Scan & Identifikasi Device I2C
// =====================================================================
// INA219 config: BRNG 32 V, PGA /8 (320 mV), BADC & SADC = 128 sampel rata-rata, mode kontinu shunt+bus
const uint16_t INA_CFG_AVG = 0x3FFF;

void identifyDevices(bool silent = false) {
  addrInaMain = addrInaPV = addrInaBatt = addrADS = addrLM75 = -1;

  uint8_t detectedIna[8];
  int inaCount = 0;

  for (uint8_t a = 0x40; a <= 0x4F; a++) {
    if (!i2cPresent(a)) continue;
    uint16_t r0 = 0, r3 = 0;

    // 0x399F = default INA219 (1 sampel 532 us); INA_CFG_AVG = konfigurasi rata-rata 128 sampel milik kita
    if (i2cRead16(a, 0x00, r0) && (r0 == 0x399F || r0 == INA_CFG_AVG)) {
      // Rata-rata 128 sampel (~68 ms) agar riak PWM 5 kHz teredam. Dengan 1 sampel (532 us),
      // pembacaan arus beban PWM berfluktuasi beberapa watt (aliasing) -> NIS beban palsu.
      i2cWrite16(a, 0x00, INA_CFG_AVG);
      if (inaCount < 8) detectedIna[inaCount++] = a;
      continue;
    }

    if (!i2cRead16(a, 0x03, r3)) continue;
    if (r3 == 0x7FFF && addrADS < 0)                  addrADS = a;
    else if ((r3 & 0xFF80) == 0x5000 && addrLM75 < 0) addrLM75 = a;
  }

  for (int i = 0; i < inaCount; i++) {
    uint8_t a = detectedIna[i];
    if (a == ADDR_INA_MAIN_DEFAULT && addrInaMain < 0)      { addrInaMain = a; detectedIna[i] = 0; }
    else if (a == ADDR_INA_PV_DEFAULT && addrInaPV < 0)     { addrInaPV   = a; detectedIna[i] = 0; }
    else if (a == ADDR_INA_BATT_DEFAULT && addrInaBatt < 0) { addrInaBatt = a; detectedIna[i] = 0; }
  }

  for (int i = 0; i < inaCount; i++) {
    uint8_t a = detectedIna[i];
    if (a == 0) continue;
    if (addrInaMain < 0)      addrInaMain = a;
    else if (addrInaPV < 0)   addrInaPV   = a;
    else if (addrInaBatt < 0) addrInaBatt = a;
  }

  if (addrInaMain < 0 && i2cPresent(ADDR_INA_MAIN_DEFAULT)) addrInaMain = ADDR_INA_MAIN_DEFAULT;

  if (addrLM75 >= 0) {
    Wire.beginTransmission(addrLM75);
    Wire.write(0x01); Wire.write(0x00);
    Wire.endTransmission();
  }

  for (int i = 0; i < 2; i++) {
    hasBH[i] = i2cPresent(ADDR_BH1750[i]);
    if (hasBH[i]) {
      i2cWriteByte(ADDR_BH1750[i], 0x01);
      if (i == 0) {
        // Sensor LINGKUNGAN: MTreg = 31 (minimum) -> jangkauan ~121.000 lux.
        // Default (MTreg 69) jenuh di 54.612 lux; di siang terik nilai jenuh itu konstan
        // dan memicu detektor stuck -> LIGHT_SENSOR_FAULT palsu.
        i2cWriteByte(ADDR_BH1750[i], 0x40 | (BH_AMB_MTREG >> 5));
        i2cWriteByte(ADDR_BH1750[i], 0x60 | (BH_AMB_MTREG & 0x1F));
      }
      i2cWriteByte(ADDR_BH1750[i], 0x10);
    }
  }

  if (!silent) {
    auto pr = [](const char *name, int a) {
      if (a >= 0) Serial.printf("# %-12s -> 0x%02X\n", name, a);
      else        Serial.printf("# %-12s -> TIDAK TERDETEKSI\n", name);
    };
    Serial.println(F("# Identifikasi Perangkat I2C:"));
    pr("INA219 Main", addrInaMain);
    pr("INA219 PV",   addrInaPV);
    pr("INA219 BATT", addrInaBatt);
    pr("ADS1115",     addrADS);
    pr("LM75B",       addrLM75);
    pr("BH1750 Amb",  hasBH[0] ? ADDR_BH1750[0] : -1); // 0x5C (ADDR = VCC) -> Lingkungan
    pr("BH1750 Lamp", hasBH[1] ? ADDR_BH1750[1] : -1); // 0x23 (ADDR = GND) -> Lampu LED HPL
  }
}

void scanI2C() {
  Serial.println(F("\n# --- Scan I2C ---"));
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) { Serial.printf("# Ditemukan 0x%02X\n", a); n++; }
  }
  if (n == 0) Serial.println(F("# Tidak ada device! Cek pull-up SDA/SCL & 3.3V."));
  identifyDevices(false);
  Serial.println(F("# ----------------"));
}

// =====================================================================
//                              Sensor
// =====================================================================
bool readINA219(uint8_t addr, float shuntOhm, float &busV, float &currentA, float &powerW) {
  uint16_t rawShunt, rawBus;
  if (!i2cRead16(addr, 0x01, rawShunt)) return false;
  if (!i2cRead16(addr, 0x02, rawBus))   return false;

  float shuntmV = (int16_t)rawShunt * 0.01f;
  busV     = (rawBus >> 3) * 0.004f;
  currentA = (shuntmV / 1000.0f) / shuntOhm;
  powerW   = busV * currentA;
  return true;
}

bool readADS1115(uint8_t ch, float &volt) {
  if (addrADS < 0) return false;
  uint16_t cfg = 0x8000 | (0x4000 | ((uint16_t)ch << 12)) | 0x0200 | 0x0100 | 0x0080 | 0x0003;
  if (!i2cWrite16(addrADS, 0x01, cfg)) return false;
  uint32_t t0 = millis();
  uint16_t st;
  do {
    delay(2);
    if (!i2cRead16(addrADS, 0x01, st)) return false;
    if (millis() - t0 > 50) return false;
  } while (!(st & 0x8000));
  uint16_t raw;
  if (!i2cRead16(addrADS, 0x00, raw)) return false;
  volt = (int16_t)raw * (4.096f / 32768.0f);
  return true;
}

bool readLM75B(float &tempC) {
  if (addrLM75 < 0) return false;
  uint16_t raw;
  if (!i2cRead16(addrLM75, 0x00, raw)) return false;
  tempC = ((int16_t)raw >> 5) * 0.125f;
  return true;
}

bool readBH1750(int i, float &lux) {
  if (!hasBH[i]) return false;
  if (Wire.requestFrom((int)ADDR_BH1750[i], 2) != 2) return false;
  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  lux = raw / 1.2f;
  if (i == 0) lux *= 69.0f / BH_AMB_MTREG;   // datasheet: lux = raw/1.2 * (69/MTreg)
  return true;
}

float ntcTempC(float v) {
  if (isnan(v) || v <= 0.05f || v >= 3.10f) return NAN;
  float r = R_PULLUP * v / (VCC_NTC - v);
  float invT = 1.0f / 298.15f + log(r / NTC_R25) / NTC_BETA;
  return 1.0f / invT - 273.15f;
}

void IRAM_ATTR pirISR() { pirRiseCount++; }

void readAll() {
  data.t    = millis() / 1000.0f;
  data.duty = (float)hplPercent;

  // 1. Power Monitoring (Main SCC, PV, dan Battery)
  data.mainOk  = (addrInaMain >= 0) && readINA219(addrInaMain, SHUNT_MAIN_OHM, data.mainV, data.mainA, data.mainW);
  data.pvOk    = (addrInaPV   >= 0) && readINA219(addrInaPV,   SHUNT_PV_OHM,   data.pvV,   data.pvA,   data.pvW);
  data.battOk  = (addrInaBatt >= 0) && readINA219(addrInaBatt, SHUNT_BATT_OHM, data.battV, data.battA, data.battW);
  data.battAsq = data.battOk ? (data.battA * data.battA) : NAN;

  // 2. Sensor Suhu Board LM75B
  float t;
  data.lmOk = readLM75B(t);
  data.tBoard = data.lmOk ? t : NAN;

  // 3. Hanya NTC3 (ADS ch 2) = suhu heatsink LAMPU yang dibaca. NTC lain dikunci NAN.
  for (int i = 0; i < 5; i++) {
    data.ntcV[i] = NAN;
    data.ntcT[i] = NAN;
  }
  float vNtc3;
  if (readADS1115(2, vNtc3)) {
    data.ntcV[2] = vNtc3;
    data.ntcT[2] = ntcTempC(vNtc3); // NTC3
  }

  // 4. Sensor Cahaya BH1750 x2:
  //    i = 0 -> ADDR_BH1750[0] = 0x5C (VCC) -> data.lux[0] = lux_amb (Lingkungan)
  //    i = 1 -> ADDR_BH1750[1] = 0x23 (GND) -> data.lux[1] = lux_lamp (Lampu LED HPL)
  for (int i = 0; i < 2; i++) {
    float l;
    data.bhOk[i] = readBH1750(i, l);
    data.lux[i]  = data.bhOk[i] ? l : NAN;
  }

  // 5. Sensor Gerak PIR
  // PIR = 1 bila pin HIGH SEKARANG atau ada pulsa naik sejak pembacaan sebelumnya
  // (pulsa pendek di antara dua baris 1 Hz tidak lagi terlewat)
  static uint32_t lastPirCountLog = 0;
  uint32_t pc = pirRiseCount;
  data.pir = (digitalRead(PIN_PIR) || pc != lastPirCountLog) ? 1 : 0;
  lastPirCountLog = pc;

  data.loraTx = loraTxFlag;   // diambil sekali per baris, lalu direset (berlaku untuk CSV maupun tabel)
  loraTxFlag  = false;

  // 5.5. Injeksi Anomali via Serial (Jika sedang mode uji f1..f14 / fauto, tanpa merusak hardware)
  applyFaultInjection();

  // 6. Jalankan Deteksi Anomali 4-Lapis (L1 - L4) berbasis Kalman Filter + NIS
  evaluateAnomalyLayers();
  updateSoc();
}

void addField(String &s, bool ok, float v, int dec) {
  s += ',';
  if (!ok || isnan(v)) s += "NA";
  else s += String(v, dec);
}

// Gabungkan semua label aktif dari faultMask, dipisah '|', mis. "BATTERY_LOW|LAMP_FAULT"
String maskLabels(uint16_t m) {
  if (m == 0) return String("NONE");
  String out;
  for (int k = 1; k <= 14; k++) if (m & (1u << k)) {
    if (out.length()) out += '|';
    out += getAnomalyLabel((AnomalyCode)k);
  }
  return out;
}

// Susun baris CSV standar (23 kolom) untuk LoRa & Serial:
// t,duty,V_main,I_main,P_main,V_pv,I_pv,P_pv,V_bat,I_bat,I_bat_sq,NTC3,T_LM75,lux_amb,lux_lamp,PIR,fault,label
// ---------------------------------------------------------------------
// Rata-rata LoRa: setiap baris 1 Hz diakumulasi; paket LoRa (tiap 5 s) membawa RATA-RATA nilai
// analog selama jendela itu, OR semua anomali (fault_mask), dan kode utama = anomali berprioritas
// tertinggi yang muncul di jendela. CSV serial tetap 1 Hz mentah (dipakai pipeline Python).
// ---------------------------------------------------------------------
// ---------------------------------------------------------------------
// SOC sederhana: coulomb counting dari I_bat (INA baterai) + koreksi tegangan
//   - saat boot: tebakan awal dari tabel tegangan istirahat LiFePO4 4S (kasar, kurva LFP datar)
//   - tiap detik: SOC -= I_bat * dt / kapasitas   (I_bat positif = membuang muatan)
//   - koreksi: V_bat >= 14.0 V (SCC selesai mengisi) -> 100 %;  V_bat <= 11.5 V -> maks 5 %
// ---------------------------------------------------------------------
const float BATT_CAP_AH = 12.0f;               // 4S2P, 12 Ah
float    socPct   = NAN;
bool     socShow  = false;   // SOC belum tervalidasi -> default TIDAK ditampilkan/dikirim (perintah 'soc' untuk ganti)
uint32_t lastSocMs = 0;

float socFromOcv(float v) {                     // tegangan istirahat pack 4S -> SOC (%)
  const float V[] = {10.00f, 12.00f, 12.80f, 13.00f, 13.08f, 13.20f, 13.28f, 13.40f, 13.60f};
  const float P[] = {  0.0f,   5.0f,  10.0f,  20.0f,  30.0f,  50.0f,  70.0f,  90.0f, 100.0f};
  if (v <= V[0]) return 0.0f;
  for (int i = 1; i < 9; i++) if (v <= V[i]) return P[i-1] + (P[i] - P[i-1]) * (v - V[i-1]) / (V[i] - V[i-1]);
  return 100.0f;
}

void updateSoc() {
  if (!data.battOk || isnan(data.battV) || isnan(data.battA)) return;
  uint32_t now = millis();
  if (isnan(socPct)) { socPct = socFromOcv(data.battV); lastSocMs = now; return; }
  float dt = (now - lastSocMs) / 1000.0f;
  lastSocMs = now;
  socPct -= data.battA * dt / 3600.0f / BATT_CAP_AH * 100.0f;
  if (data.battV >= 14.0f) socPct = 100.0f;                    // SCC sudah mengisi penuh
  if (data.battV <= 11.5f && socPct > 5.0f) socPct = 5.0f;     // dekat pemutusan beban SCC (11.2 V)
  socPct = constrain(socPct, 0.0f, 100.0f);
}

String buildCsvRow();   // deklarasi awal (didefinisikan di bawah)
struct LoraAvg {
  int n = 0;
  double duty = 0, mainV = 0, mainA = 0, mainW = 0, pvV = 0, pvA = 0, pvW = 0,
         battV = 0, battA = 0, battAsq = 0, tBoard = 0, ntcT[5] = {0, 0, 0, 0, 0}, lux[2] = {0, 0};
  int nMain = 0, nPv = 0, nBatt = 0, nLm = 0, nNtc[5] = {0, 0, 0, 0, 0}, nLux[2] = {0, 0};
  int pir = 0; uint16_t mask = 0;
} loraAcc;

void loraAccumulate() {
  LoraAvg &a = loraAcc;
  a.n++; a.duty += data.duty;
  if (data.mainOk && !isnan(data.mainV)) { a.mainV += data.mainV; a.mainA += data.mainA; a.mainW += data.mainW; a.nMain++; }
  if (data.pvOk   && !isnan(data.pvV))   { a.pvV += data.pvV; a.pvA += data.pvA; a.pvW += data.pvW; a.nPv++; }
  if (data.battOk && !isnan(data.battV)) { a.battV += data.battV; a.battA += data.battA; a.battAsq += data.battAsq; a.nBatt++; }
  if (data.lmOk   && !isnan(data.tBoard)) { a.tBoard += data.tBoard; a.nLm++; }
  for (int i = 0; i < 5; i++) if (!isnan(data.ntcT[i])) { a.ntcT[i] += data.ntcT[i]; a.nNtc[i]++; }
  for (int i = 0; i < 2; i++) if (data.bhOk[i] && !isnan(data.lux[i])) { a.lux[i] += data.lux[i]; a.nLux[i]++; }
  a.pir |= data.pir;
  a.mask |= data.faultMask;
}

// Urutan prioritas sama dengan urutan raise() di evaluateAnomalyLayers (L2 > L1 > L3/L4)
const uint8_t FAULT_PRIORITY[] = {12, 6, 4, 3, 14, 2, 10, 9, 8, 7, 1, 5, 11, 13};

// Bangun baris LoRa dari rata-rata jendela, lalu reset akumulator
String buildLoraRow() {
  LoraAvg &a = loraAcc;
  if (a.n == 0) return buildCsvRow();          // belum ada data: pakai baris terakhir
  Readings saved = data;                        // pinjam formatter CSV dengan isi rata-rata
  data.duty = a.duty / a.n;
  data.mainOk = a.nMain > 0; if (data.mainOk) { data.mainV = a.mainV / a.nMain; data.mainA = a.mainA / a.nMain; data.mainW = a.mainW / a.nMain; }
  data.pvOk   = a.nPv > 0;   if (data.pvOk)   { data.pvV = a.pvV / a.nPv; data.pvA = a.pvA / a.nPv; data.pvW = a.pvW / a.nPv; }
  data.battOk = a.nBatt > 0; if (data.battOk) { data.battV = a.battV / a.nBatt; data.battA = a.battA / a.nBatt; data.battAsq = a.battAsq / a.nBatt; }
  data.lmOk   = a.nLm > 0;   data.tBoard = data.lmOk ? a.tBoard / a.nLm : NAN;
  for (int i = 0; i < 5; i++) data.ntcT[i] = a.nNtc[i] ? a.ntcT[i] / a.nNtc[i] : NAN;
  for (int i = 0; i < 2; i++) { data.bhOk[i] = a.nLux[i] > 0; data.lux[i] = data.bhOk[i] ? a.lux[i] / a.nLux[i] : NAN; }
  data.pir = a.pir;
  data.faultMask = a.mask;
  data.fault = NONE; data.label = getAnomalyLabel(NONE);
  for (uint8_t c : FAULT_PRIORITY) if (a.mask & (1u << c)) { data.fault = c; data.label = getAnomalyLabel((AnomalyCode)c); break; }
  String row = buildCsvRow();
  data = saved;
  loraAcc = LoraAvg();
  return row;
}

String buildCsvRow() {
  String row = String(data.t, 2);
  addField(row, true,        data.duty,    1); // duty
  addField(row, data.mainOk, data.mainV,   3); // V_main (3 desimal: LSB INA219 = 4 mV)
  addField(row, data.mainOk, data.mainA,   4); // I_main
  addField(row, data.mainOk, data.mainW,   3); // P_main
  addField(row, data.pvOk,   data.pvV,     3); // V_pv
  addField(row, data.pvOk,   data.pvA,     4); // I_pv
  addField(row, data.pvOk,   data.pvW,     3); // P_pv
  addField(row, data.battOk, data.battV,   3); // V_bat
  addField(row, data.battOk, data.battA,   4); // I_bat
  addField(row, data.battOk, data.battAsq, 4); // I_bat_sq
  addField(row, !isnan(data.ntcT[2]), data.ntcT[2], 1);   // NTC3 = suhu lampu
  addField(row, data.lmOk,    data.tBoard, 2); // T_LM75
  addField(row, data.bhOk[0], data.lux[0], 1); // lux_amb
  addField(row, data.bhOk[1], data.lux[1], 1); // lux_lamp
  row += "," + String(data.pir);               // PIR
  row += "," + String(data.fault);             // fault (0..14)
  row += "," + String(data.label);             // label (NONE / Anomaly Code)
  row += "," + String(data.faultMask);         // fault_mask: semua anomali aktif (bit k = kode k)
  return row;
}

// Cetak header CSV untuk mempermudah olah data di Excel / Python
void printCsvHeader() {
  Serial.println(F("t,duty,V_main,I_main,P_main,V_pv,I_pv,P_pv,V_bat,I_bat,I_bat_sq,NTC3,T_LM75,lux_amb,lux_lamp,PIR,fault,label,fault_mask,kf_Vbat,kf_Pmain,kf_Vpv,nis_batV,nis_mainP,nis_pvV,nis_temp,gt_fault,gt_label,lora_tx,soc,pir_cnt,bat_lvl"));
}

// Cetak baris CSV lengkap ke Serial Monitor (22 kolom utama + 7 kolom diagnostik Kalman/NIS + 2 kolom Ground Truth)
void printCsvSerial() {
  String line = buildCsvRow();
  float maxTempNis = max(kfTempBat.nis, max(kfTempNtc3.nis, kfTempLm75.nis));
  bool  lampOn = data.duty >= 5.0f;
  // kolom diagnostik (nama kolom tetap): estimasi & NIS dari model L3 teridentifikasi
  addField(line, ssBatt.kf.init, ssBatt.kf.x, 3);                                  // kf_Vbat
  addField(line, lampOn ? ssLoad.kf.init : ssLoadOff.kf.init,
           lampOn ? ssLoad.kf.x : ssLoadOff.kf.x, 3);                              // kf_Pmain (lampu mati: I_main)
  addField(line, !isnan(pvS.exp), pvS.exp, 2);                                     // kf_Vpv  (= P_pv yang diharapkan)
  addField(line, ssBatt.kf.init, ssBatt.lastNis, 2);                               // nis_batV
  addField(line, lampOn ? ssLoad.kf.init : ssLoadOff.kf.init,
           lampOn ? ssLoad.lastNis : ssLoadOff.lastNis, 2);                        // nis_mainP
  addField(line, !isnan(pvS.nis), pvS.nis, 2);                                     // nis_pvV (= NIS model PV)
  addField(line, (kfTempBat.initialized || kfTempNtc3.initialized || kfTempLm75.initialized), maxTempNis, 2);
  line += "," + String(injectedFault);
  line += "," + String(getAnomalyLabel((AnomalyCode)injectedFault));
  line += String(",") + (data.loraTx ? "1" : "0");   // lora_tx
  addField(line, socShow && !isnan(socPct), socPct, 1);   // soc (%) - NA bila tampilan SOC mati
  line += "," + String((unsigned long)(pirRiseCount - pirCountBase));  // pir_cnt: jumlah gerakan terdeteksi sejak boot
  line += "," + String(batLevel);                                      // bat_lvl: 0 normal .. 3 (25%)
  Serial.println(line);
}

void printFloatField(const char *key, bool ok, float val, int dec) {
  Serial.printf("%-12s : ", key);
  if (!ok || isnan(val)) Serial.println(F("NA"));
  else                   Serial.println(val, dec);
}

void printAll() {
  Serial.println(F("\n================ DATA TELEMETRI AURORA ================"));
  printFloatField("t",        true,        data.t,       2);
  printFloatField("duty",     true,        data.duty,    1);
  printFloatField("V_main",   data.mainOk, data.mainV,   2);
  printFloatField("I_main",   data.mainOk, data.mainA,   3);
  printFloatField("P_main",   data.mainOk, data.mainW,   2);
  printFloatField("V_pv",     data.pvOk,   data.pvV,     2);
  printFloatField("I_pv",     data.pvOk,   data.pvA,     3);
  printFloatField("P_pv",     data.pvOk,   data.pvW,     2);
  printFloatField("V_bat",    data.battOk, data.battV,   2);
  printFloatField("I_bat",    data.battOk, data.battA,   3);
  printFloatField("I_bat_sq", data.battOk, data.battAsq, 4);
  printFloatField("T_lampu",  !isnan(data.ntcT[2]), data.ntcT[2], 1);   // NTC3
  printFloatField("T_LM75",   data.lmOk,    data.tBoard, 2);
  printFloatField("lux_amb",  data.bhOk[0], data.lux[0], 1);
  printFloatField("lux_lamp", data.bhOk[1], data.lux[1], 1);
  Serial.printf("%-12s : %d\n", "PIR",      data.pir);
  if (socShow) printFloatField("SOC (%)",  !isnan(socPct), socPct, 1);
  Serial.printf("%-12s : %lu\n", "Gerakan PIR", (unsigned long)(pirRiseCount - pirCountBase));
  Serial.printf("%-12s : %d (%.0f%%)  Vbat60s=%.2f V\n", "Level hemat", batLevel, BAT_FRAC[batLevel] * 100.0f, batAvgV);
  Serial.printf("%-12s : %d (%s)\n", "fault (pred)", data.fault, data.label);
  Serial.printf("%-12s : %u -> %s\n", "semua aktif", data.faultMask, maskLabels(data.faultMask).c_str());
  Serial.printf("%-12s : %d (%s)\n", "gt_fault",     injectedFault, getAnomalyLabel((AnomalyCode)injectedFault));
  Serial.printf("NIS (Bat/Main/PV/Temp) : %.2f / %.2f / %.2f / %.2f\n",
                ssBatt.lastNis, (data.duty >= 5.0f ? ssLoad.lastNis : ssLoadOff.lastNis),
                isnan(pvS.nis) ? 0.0f : pvS.nis, max(kfTempBat.nis, max(kfTempNtc3.nis, kfTempLm75.nis)));
  Serial.println(F("-------------------------------------------------------"));
}

// =====================================================================
//         Aktuator: Sinkronisasi Penuh LED HPL (Q3) & LED Internal
// =====================================================================
void applySyncedPWM(int pct) {
  // Batas duty: DUTY_MAX untuk semua mode, kecuali closed-loop (boleh sampai CL_DUTY_LIMIT)
  bool clMode   = (currentDimMode == MODE_CLOSED_LOOP || currentDimMode == MODE_PIR_CL);
  int dutyCap   = clMode ? max(DUTY_MAX, CL_DUTY_LIMIT)
                         : (sessionActive ? SESI_DUTY_MAX : (currentDimMode == MODE_ADAPTIVE_PIR ? A2_MAX_DUTY : DUTY_MAX));   // a2 di luar sesi: maks A2_MAX_DUTY (47%)
  hplPercent    = constrain(pct, 0, dutyCap);
  currentPwmRaw = ((uint32_t)hplPercent * PWM_MAX) / 100;

  ledcWrite(PIN_PWM_HPL, currentPwmRaw);
  ledcWrite(PIN_LED_INT, currentPwmRaw);
}

void setManualPWM(int pct) {
  currentDimMode = MODE_MANUAL_PWM;
  targetPercent  = constrain(pct, 0, sessionActive ? SESI_DUTY_MAX : DUTY_MAX);
  if (!csvOnlyMode) {
    Serial.printf(">> [PWM MANUAL SOFT-RAMP] Target Duty = %d%% (Aktual sekarang: %d%%)\n",
                  targetPercent, hplPercent);
  }
}

void setGateToggleState(bool on) {
  gateOn        = on;
  targetPercent = on ? DUTY_MAX : 0;
  if (!csvOnlyMode) {
    Serial.printf(">> [%lu ms] [TOGGLE SOFT-RAMP] Target MOSFET LED HPL: %s (Target = %d%%)\n",
                  millis(), on ? "ON" : "OFF", targetPercent);
  }
}

void startToggleMode() {
  currentDimMode = MODE_TOGGLE;
  lastToggle = millis();
  if (!csvOnlyMode) Serial.println(F(">> Mode TOGGLE Aktif: ON/OFF selaras tiap 3 detik (dengan Soft-Ramp)"));
  setGateToggleState(false);
}

void startSweepMode() {
  currentDimMode = MODE_SWEEP;
  sweepDir = 1;
  lastSweep = millis();
  if (!csvOnlyMode) Serial.println(F(">> Mode AUTO-SWEEP Dimming Aktif: 0% <-> 100%"));
}

void startAdaptiveSimMode() {
  currentDimMode = MODE_ADAPTIVE_SIM;
  adaptStage     = 0;
  adaptTarget    = 20;
  targetPercent  = 20;
  lastAdaptState = millis();
  lastSweep      = millis();
  if (!csvOnlyMode) Serial.println(F(">> Mode ADAPTIVE SIMULASI (Timer) Aktif: 20% -> 100% -> 50% -> 0%"));
}

void startAdaptiveLuxMode() {
  currentDimMode = MODE_ADAPTIVE_LUX;
  if (!csvOnlyMode) {
    Serial.println(F(">> Mode ADAPTIVE TANPA PIR (Hanya BH1750 Ambient) Aktif!"));
    Serial.println(F("   (Semakin gelap lux_amb, duty cycle otomatis naik bertahap 0% -> 10% -> 20% -> 30% -> 40%)"));
  }
}

// ---------------------------------------------------------------------
// Kendali daya closed-loop (perintah 'clNN', mis. cl12 = target 12 W daya LAMPU = P_main - idle)
//  - tiap 5 s duty dikoreksi maks +-1 % (pelan, agar model Kalman beban tetap valid)
//  - suhu lampu NTC3 didahulukan: >=55 C target diturunkan linear (-50 % di 65 C),
//    >=65 C duty ke standby; NTC3 tidak terbaca -> closed-loop dimatikan
//  - duty dibatasi DUTY_MAX. Yang dikendalikan daya RATA-RATA (PWM), bukan arus puncak.
// ---------------------------------------------------------------------
const uint32_t CL_PERIOD_MS = 5000;
const float    CL_T_DERATE  = CL_T_SOFT_START, CL_T_CUT = CL_T_CUTOFF;
float    clTargetW = 0.0f;
int      clDuty = 0;
uint32_t clLastMs = 0;

void startClosedLoop(float targetW) {
  if (isnan(data.ntcT[NTC_CTRL_INDEX])) {
    Serial.println(F("# CL DITOLAK: NTC3 (suhu lampu) tidak terbaca, closed-loop butuh pengaman suhu"));
    return;
  }
  clTargetW = constrain(targetW, 1.0f, 40.0f);
  clDuty = hplPercent > 0 ? hplPercent : standbyDuty;
  currentDimMode = MODE_CLOSED_LOOP;
  targetPercent = clDuty;
  clLastMs = millis();
  Serial.printf("# CL AKTIF: target daya lampu %.1f W (maks duty %d%%). Ketik angka/mode lain untuk keluar\n", clTargetW, DUTY_MAX);
}

void updateClosedLoop() {
  if (millis() - clLastMs < CL_PERIOD_MS) return;
  clLastMs = millis();
  float T = data.ntcT[NTC_CTRL_INDEX];
  if (isnan(T)) {
    Serial.println(F("# CL BERHENTI: NTC3 hilang -> kembali ke duty standby manual"));
    setManualPWM(standbyDuty);
    return;
  }
  if (T >= CL_T_CUT) { clDuty = standbyDuty; targetPercent = clDuty; return; }
  float tgt = clTargetW;
  if (T > CL_T_DERATE) tgt *= 1.0f - 0.5f * (T - CL_T_DERATE) / (CL_T_CUT - CL_T_DERATE);
  if (!data.mainOk || isnan(data.mainW)) return;
  float pLamp = data.mainW - P_MAIN_IDLE_W;
  float err = tgt - pLamp;
  if (err > 0.3f)       clDuty += 1;            // deadband 0.3 W, langkah 1 %
  else if (err < -0.3f) clDuty -= 1;
  clDuty = constrain(clDuty, 0, CL_DUTY_LIMIT);
  targetPercent = clDuty;
}

// ---------------------------------------------------------------------
// Mode a3 = PIR + closed-loop. Logika PIR/cahaya memilih LEVEL duty (0/10/20/40 dst.), lalu
// closed-loop mengatur duty PWM sebenarnya agar P_main mencapai daya acuan level tsb.
// Acuan dari data 3 Nov (hardware normal/dingin): 10% -> 6.5 W, 20% -> 11 W, 30% -> 15.5 W, 40% -> 20 W.
// Koreksi berbentuk pengali (clMul) karena penurunan daya akibat panas bersifat proporsional.
// Pengaman suhu NTC3 sama dengan clNN: >=55 C acuan diturunkan, >=65 C ke standby, NTC3 NA -> tanpa CL.
// ---------------------------------------------------------------------
float clMul = 1.0f;                   // pengali koreksi duty (duty_pwm = level x clMul)
int   seqForcedLevel = -1;           // >= 0: level PIR dipaksa oleh langkah sesi closed-loop (a3); -1: normal
float clDerate = 1.0f;                // faktor derating suhu, berubah perlahan
float lastClSampleT = -1.0f;

// ---- Peredupan bertahap berbasis tegangan baterai ----
float batBuf[BAT_AVG_S]; int batN = 0, batIdx = 0;
float lastBatSampleT = -1.0f;

void updateBatLevel() {
  if (data.t == lastBatSampleT) return;           // sekali per sampel 1 Hz
  lastBatSampleT = data.t;
  if (!data.battOk || isnan(data.battV)) return;   // sensor invalid: level dipertahankan
  if (hplPercent <= 0) return;                     // hanya tegangan saat berbeban (siang/mati tidak dihitung)
  batBuf[batIdx] = data.battV; batIdx = (batIdx + 1) % BAT_AVG_S; if (batN < BAT_AVG_S) batN++;
  float sum = 0;
  for (int i = 0; i < batN; i++) sum += batBuf[i];
  batAvgV = sum / batN;
  if (batN < BAT_AVG_S) return;                                 // level normal perlu 60 s penuh
  int want = 0;
  for (int i = 0; i < 3; i++) if (batAvgV < BAT_DOWN_V[i]) want = i + 1;
  if (want > batLevel) batLevel = want;                         // turun level langsung
  else if (want < batLevel && batAvgV > BAT_DOWN_V[batLevel - 1] + BAT_HYS_V) batLevel--;  // naik satu level, dengan histeresis
}

// Siang (baterai diisi) mereset level setelah SCC mengisi: V_bat >= 13,4 V tanpa beban
void batLevelDayReset() {
  if (hplPercent == 0 && data.battOk && data.battV >= 13.4f && batLevel > 0) { batLevel = 0; batN = 0; batIdx = 0; }
}

// Setpoint menurut level yang dipilih logika PIR: 0 = mati, standbyDuty = standby, 20 = cooldown, DUTY_MAX = gerakan
float clSetpointW(int level) {
  if (level <= 0) return 0.0f;
  if (level >= DUTY_MAX)    return SP_MOTION_W;
  if (level > standbyDuty)  return SP_COOLDOWN_W;
  return SP_STANDBY_W;
}

int pirClDuty(int level) {
  if (level <= 0) return 0;
  float T = data.ntcT[NTC_CTRL_INDEX];
  if (isnan(T)) { clMul = 1.0f; clDerate = 1.0f; return level; }      // tanpa sensor suhu: open-loop, duty level biasa
  if (T >= CL_T_CUTOFF) { clDerate = CL_T_MIN_FRAC; return min(level, standbyDuty); }
  if (data.t != lastClSampleT) {                                       // satu koreksi per sampel 1 Hz
    lastClSampleT = data.t;
    // derating suhu: target faktor turun linear 1 -> CL_T_MIN_FRAC antara 45 dan 55 C, diubah perlahan
    float want = 1.0f;
    if (T > CL_T_SOFT_START)
      want = 1.0f - (1.0f - CL_T_MIN_FRAC) * min(1.0f, (T - CL_T_SOFT_START) / (CL_T_SOFT_END - CL_T_SOFT_START));
    clDerate += constrain(want - clDerate, -CL_DERATE_RATE, CL_DERATE_RATE);
    float lampW = (clSetpointW(level) - 1.7f) * BAT_FRAC[batLevel] * clDerate;   // f_bat & f_T hanya pada cabang lampu
    float ref   = 1.7f + max(lampW, LAMP_MIN_W);                                  // 1.7 W = konsumsi board
    // sensor cahaya lampu: bila lampu/beban dinyatakan rusak, JANGAN memaksa daya naik
    // Saat sesi logging (level dipaksa), JANGAN tahan kenaikan daya: model/aturan lampu masih milik lampu lama,
    // alarm LOAD/LAMP palsu akan mengunci closed-loop di bawah 25 W (diubah 26 Nov saat lampu diganti).
    bool lampBad = seqForcedLevel < 0 && (data.faultMask & ((1u << LAMP_FAULT) | (1u << LOAD_FAULT))) != 0;
    // 30 Nov: feed-forward dari model statis lampu baru saat level berubah (mis. standby -> gerakan),
    //   lalu koreksi integral lebih cepat. Dulu (gain 0,04, deadband 0,5 W) butuh >25 s ke 25 W,
    //   sementara level gerakan hanya ditahan maks 45 s (log 30 Nov: 22,7 -> 24,1 W dalam 20 s).
    //   P ~ 1,19 + 0,5286 d + 0,1818 d (V - 12,7)  ->  d_ff = (ref - 1,19) / (0,5286 + 0,1818 (V - 12,7))
    static int prevClLevel = -1;
    if (level != prevClLevel) {
      prevClLevel = level;
      float slope = 0.5286f + 0.1818f * ((data.mainOk && !isnan(data.mainV) ? data.mainV : 12.7f) - 12.7f);
      if (slope > 0.2f && !lampBad) clMul = ((ref - 1.19f) / slope) / (float)level;
    }
    if (data.mainOk && !isnan(data.mainW) && hplPercent == targetPercent) {
      float err = ref - data.mainW;
      if (lampBad && err > 0) err = 0;
      if (fabs(err) > 0.4f) clMul *= 1.0f + constrain(0.25f * err / ref, -0.08f, 0.08f);
    }
    clMul = constrain(clMul, 0.3f, (float)CL_DUTY_LIMIT / level);
  }
  return constrain((int)lroundf(level * clMul), 0, CL_DUTY_LIMIT);
}

void startPirClMode() {
  startAdaptivePirMode();
  currentDimMode = MODE_PIR_CL;
  clMul = 1.0f;
  Serial.printf("# MODE a3: PIR + closed-loop. Setpoint standby %.1f W, cooldown %.1f W, gerakan %.1f W (duty maks %d%%)\n", SP_STANDBY_W, SP_COOLDOWN_W, SP_MOTION_W, CL_DUTY_LIMIT);
  clDerate = 1.0f;
  if (isnan(data.ntcT[NTC_CTRL_INDEX])) Serial.println(F("# PERINGATAN: NTC3 tidak terbaca -> closed-loop nonaktif (open-loop) sampai sensor terbaca"));
}

void startAdaptivePirMode() {
  currentDimMode   = MODE_ADAPTIVE_PIR;
  lastSeenPirCount = pirRiseCount;
  pirMotionActive  = false;
  if (!csvOnlyMode) {
    Serial.println(F(">> Mode ADAPTIVE DENGAN PIR (BH1750 Ambient + Sensor PIR) Aktif!"));
    Serial.printf("   (Siang=0%% | Standby=%d%% | Ada Gerakan PIR=%d%% -> Cooldown 20%% -> Standby)\n", standbyDuty, A2_MAX_DUTY);
  }
}

// Hitung target PWM berdasarkan cahaya lingkungan BH1750 (ADDR=VCC / data.lux[0]) untuk Mode Tanpa PIR
int computeLuxOnlyTarget(float luxAmb) {
  if (isnan(luxAmb))     return 20;  // Fallback aman jika sensor belum siap
  if (luxAmb >= 150.0f)  return 0;   // Siang / Terang -> Lampu Mati (0%)
  if (luxAmb >= 80.0f)   return 10;  // Sore Terang    -> 10%
  if (luxAmb >= 35.0f)   return 20;  // Senja / Mendung-> 20%
  if (luxAmb >= 10.0f)   return 30;  // Malam Remang   -> 30%
  return DUTY_MAX;                   // Malam Gelap    -> DUTY_MAX (85%)
}

// Hitung target PWM berdasarkan BH1750 Ambient + Sensor Gerak PIR untuk Mode Dengan PIR
int computeLuxPirTarget(float luxAmb) {
  // Jika kondisi lingkungan masih terang (Siang >= 120 lux), lampu wajib OFF (0%)
  // Siang? Sensor cahaya utama; daya/tegangan panel surya sebagai umpan balik kedua:
  //  - lux valid: siang bila lux >= 120, ATAU panel jelas sedang terkena matahari (P_pv >= 5 W)
  //    (mis. sensor lux tertutup/kotor di siang hari -> lampu tetap mati)
  //  - lux tidak valid: siang bila V_pv >= 12 V atau P_pv >= 1 W (malam V_pv ~1.5 V)
  bool pvOkNow = data.pvOk && !isnan(data.pvV) && !isnan(data.pvW);
  bool isDay = !isnan(luxAmb)
               ? (luxAmb >= 120.0f || (pvOkNow && data.pvW >= 5.0f))
               : (pvOkNow && (data.pvV >= 12.0f || data.pvW >= 1.0f));
  if (isDay) {
    pirMotionActive = false;
    return 0;
  }

  // Cek apakah ada pemicu gerakan dari PIR (pin HIGH atau interrupt baru)
  uint32_t now = millis();
  if (digitalRead(PIN_PIR) == HIGH || pirRiseCount != lastSeenPirCount) {
    lastSeenPirCount = pirRiseCount;
    lastPirMotionMs  = now;
    pirMotionActive  = true;
  }

  // Jika baru ada gerakan dalam 8 detik terakhir -> level penuh
  // 28 Nov: level penuh maksimal PIR_FULL_MAX_MS berturut-turut (gerakan beruntun), lalu standby
  //         selama PIR_REST_MS walau ada gerakan, agar lampu tidak panas (log sesiE 27 Nov: 47 s di 40%).
  static uint32_t fullSince = 0, restUntil = 0;
  if (pirMotionActive) {
    uint32_t elapsed = now - lastPirMotionMs;
    if (elapsed <= PIR_HOLD_FULL_MS) {
      if ((int32_t)(restUntil - now) > 0) return standbyDuty;
      if (fullSince == 0) fullSince = now;
      if (now - fullSince > PIR_FULL_MAX_MS) {
        fullSince = 0; restUntil = now + PIR_REST_MS;
        Serial.println(F("# PIR: level penuh > 45 s berturut-turut, istirahat 60 s di standby (pengaman panas)"));
        return standbyDuty;
      }
      return DUTY_MAX;
    } else if (elapsed <= (PIR_HOLD_FULL_MS + PIR_COOLDOWN_MS)) {
      fullSince = 0;
      return 20; // Fase Cooldown 4 detik (20%)
    } else {
      pirMotionActive = false;
    }
  }

  // Kondisi Malam Standby (Tidak ada gerakan)
  fullSince = 0;
  return standbyDuty;
}

void beep(int times, int onMs = 100, int offMs = 100) {
  for (int i = 0; i < times; i++) {
    digitalWrite(PIN_BUZZ, HIGH); delay(onMs);
    digitalWrite(PIN_BUZZ, LOW);  if (i < times - 1) delay(offMs);
  }
}


// =====================================================================
//        SESI LOGGING OTOMATIS (untuk pipeline Python / Kalman)
// =====================================================================
// Ketik: sesiCL, sesiD, sesiD2, sesiE, sesiMalam (D+D2+E), sesiF1, sesiF2, sesiG   |   stop = hentikan sesi
// Setiap langkah: duty (atau -1 = mode a2), lama [detik], penanda fault, dan instruksi.
//   mark = -1 : tidak ada penanda
//   mark =  0 : AKHIR fault  (dicetak "#MARK,t,0")
//   mark >  0 : AWAL fault dengan kode tsb (dicetak "#MARK,t,kode")
// convert_aurora.py membaca baris #MARK untuk memberi label fault secara otomatis.
// Bunyi buzzer: 1x panjang = LAKUKAN aksi fault sekarang | 2x pendek = KEMBALIKAN normal |
//               1x pendek = ganti langkah | 3x = sesi selesai
// (struct SeqStep didefinisikan di bagian atas file - lihat catatan di sana)

// ---- Sesi MALAM (lampu hidup). Aturan keselamatan lampu (diminta 26 Nov):
//   * TIDAK ADA dua langkah berduty > 0 berurutan: setiap langkah disusul OFF (duty 0);
//   * langkah "panas" (duty 30/40/50 atau closed-loop 25 W) MAKSIMAL 45 s, disusul OFF 90 s;
//   * duty 10/20% maksimal 90 s, disusul OFF 30 s;
//   * "gerakan PIR" simulasi = OFF, lalu closed-loop a3 25 W selama 8 s, cooldown 11 W 4 s, lalu OFF lagi;
//   * pengaman suhu NTC3 (lihat updateSession): langkah panas ditahan sampai NTC3 <= 38 C, dipersingkat bila NTC3 >= 45 C.
#define SQ_OFF(s)    {0,(s),-1,nullptr}
#define SQ_LOW(d)    {(d),90,-1,nullptr}, {0,30,-1,nullptr}
#define SQ_HOT(d)    {(d),45,-1,nullptr}, {0,90,-1,nullptr}
#define SQ_CLM(t)    {STEP_CL_MOTION,(t),-1,nullptr}, {0,90,-1,nullptr}
#define SQ_PIR(gap)  {0,(gap),-2,nullptr}, {STEP_CL_MOTION,8,-2,nullptr}, {STEP_CL_COOL,4,-2,nullptr}
#define RND_A  SQ_OFF(60), SQ_LOW(10), SQ_LOW(20), SQ_HOT(30), SQ_HOT(40), SQ_CLM(45), SQ_HOT(50)
#define RND_B  SQ_CLM(45), SQ_HOT(40), SQ_HOT(30), SQ_LOW(20), SQ_LOW(10), SQ_HOT(50)
#define RND_C  SQ_LOW(20), SQ_CLM(30), SQ_LOW(10), SQ_HOT(40), SQ_HOT(50)
#define RND_D  SQ_LOW(10), SQ_HOT(30), SQ_CLM(30), SQ_LOW(20), SQ_HOT(40), SQ_HOT(50)
#define RND_E  SQ_HOT(40), SQ_LOW(10), SQ_CLM(45), SQ_LOW(20), SQ_HOT(50)

const SeqStep SEQ_CL[] = {   // UJI AWAL 25 W (~5 menit): pastikan lampu tidak trip dan duty yang dibutuhkan <= CL_DUTY_LIMIT
  {0,30,-1,"Uji awal 25 W: pantau duty, P_main, NTC3. Lampu harus tetap menyala (tidak trip)"},
  {STEP_CL_MOTION,30,-1,"Closed-loop 25 W (30 s)"}, {0,120,-1,"OFF 120 s (pendinginan)"},
  {STEP_CL_MOTION,45,-1,"Closed-loop 25 W (45 s)"}, {0,60,-1,nullptr}};
// Skema lama (dipulihkan 27 Nov atas permintaan, untuk kalibrasi ulang lampu baru): 200-210 s per level.
const SeqStep SEQ_D[] = {   // TRAIN malam (~45 menit; level 0/10/20/30/40)
  {0,210,-1,nullptr},{10,210,-1,nullptr},{DUTY_MAX,210,-1,nullptr},{10,210,-1,nullptr},{30,210,-1,nullptr},
  {20,210,-1,nullptr},{10,210,-1,nullptr},{DUTY_MAX,210,-1,nullptr},{0,210,-1,nullptr},{10,210,-1,nullptr},
  {30,210,-1,nullptr},{DUTY_MAX,210,-1,nullptr},{10,210,-1,nullptr}};
const SeqStep SEQ_D2[] = {  // VAL malam (~20 menit)
  {10,200,-1,nullptr},{30,200,-1,nullptr},{10,200,-1,nullptr},{DUTY_MAX,200,-1,nullptr},{20,200,-1,nullptr},{0,200,-1,nullptr}};
const SeqStep SEQ_E[] = {   // TEST malam (~40 menit): 20 menit urutan duty + 20 menit mode a2 dengan PIR SUNGGUHAN
  {DUTY_MAX,200,-1,nullptr},{10,200,-1,nullptr},{20,200,-1,nullptr},{30,200,-1,nullptr},{0,200,-1,nullptr},{10,200,-1,nullptr},
  {-1,1200,-1,"Mode a2 + PIR sungguhan 20 menit: lewat di depan PIR sesekali (jeda acak), catat jamnya"},
  {0,10,-1,nullptr}};
// F1/F2 (malam): duty > 0 MAKSIMAL 60 s berturut-turut; tiap sesi <= 15 menit. Aksi fisik (tutup sensor / cabut kabel)
// HANYA di langkah duty 0. F1: 60 s OFF di antara segmen ON (lampu tetap menyala saat sensor ditutup).
// F2: 45 s OFF; lampu hanya memanas di segmen "normal" (saat tercabut tidak ada beban lampu).
// F1/F2 v3 (29 Nov): fault lebih lama agar recall tidak dibatasi persistence 10 s.
//   duty 30: ON 60 s ; duty 40/50: ON 45 s (batas panas SEQ_HIGH_MAX_S). OFF 60 s di antara segmen ON.
//   Urutan 30,40,50,30,40,50 -> 6 fault, 6 normal, ~19 menit. Aksi fisik HANYA saat duty 0.
#define F1_LOOP(D,T) \
  {0,60,-1,"Duty 0%. TUTUP sensor lampu (BH1750 0x23), selesai dalam 40 s, tangan menjauh sebelum 60 s"}, \
  {D,T,7,"Duty " #D "%, sensor TERTUTUP (fault), jangan disentuh"}, \
  {0,60,0,"Duty 0%. BUKA tutup sensor lampu (sekaligus pendinginan)"}, \
  {D,T,-1,"Duty " #D "%, sensor TERBUKA (normal), jangan disentuh"}
#define F2_LOOP(D,T) \
  {0,60,-1,"Duty 0%. CABUT satu kabel lampu HPL, selesai dalam 40 s"}, \
  {D,T,8,"Duty " #D "%, kabel TERCABUT (fault), jangan disentuh"}, \
  {0,60,0,"Duty 0%. PASANG kembali kabel sampai kencang"}, \
  {D,T,-1,"Duty " #D "%, kabel terpasang (normal)"}
const SeqStep SEQ_F1[] = {  // LAMP_FAULT
  F1_LOOP(30,60), F1_LOOP(40,45), F1_LOOP(50,45), F1_LOOP(30,60), F1_LOOP(40,45), F1_LOOP(50,45), {0,10,-1,nullptr}};
const SeqStep SEQ_F2[] = {  // LOAD_FAULT
  F2_LOOP(30,60), F2_LOOP(40,45), F2_LOOP(50,45), F2_LOOP(30,60), F2_LOOP(40,45), F2_LOOP(50,45), {0,10,-1,nullptr}};
// sesiG (29 Nov): data NORMAL duty 50 % (mode orang lewat 25 W). Lampu jangan disentuh. ~21 menit.
//   Per putaran: OFF 60 -> 50 % 45 s -> OFF 60 -> closed-loop 25 W 45 s. 6 putaran.
#define G_LOOP {0,60,-1,nullptr}, {50,45,-1,nullptr}, {0,60,-1,nullptr}, {STEP_CL_MOTION,45,-1,nullptr}
const SeqStep SEQ_G[] = { G_LOOP, G_LOOP, G_LOOP, G_LOOP, G_LOOP, G_LOOP, {0,10,-1,nullptr}};

// ---- Sesi SIANG (lampu mati, duty 0) ----
const SeqStep SEQ_A[]  = {{0,2700,-1,"Sesi A (train siang) 45 menit: jangan sentuh alat"}};
const SeqStep SEQ_A2[] = {{0,1200,-1,"Sesi A2 (val siang) 20 menit: jangan sentuh alat"}};
const SeqStep SEQ_B[]  = {{0,1800,-1,"Sesi B (test siang) 30 menit: jangan sentuh alat"}};
const SeqStep SEQ_C[] = {   // PV_LOW_GENERATION fisik (~39 menit). Tutup PANEL saja, sensor lux JANGAN ditutup
  {0,180,-1,"Normal 3 menit (panel terbuka)"},
  {0,180,1,"TUTUP panel 25% (kardus) SEKARANG"},
  {0,180,0,"BUKA tutup panel"},
  {0,180,1,"TUTUP panel 50% SEKARANG"},
  {0,180,0,"BUKA tutup panel"},
  {0,180,1,"TUTUP panel 100% SEKARANG"},
  {0,180,0,"BUKA tutup panel"},
  {0,180,1,"TUTUP panel 25% SEKARANG"},
  {0,180,0,"BUKA tutup panel"},
  {0,180,1,"TUTUP panel 50% SEKARANG"},
  {0,180,0,"BUKA tutup panel"},
  {0,180,1,"TUTUP panel 100% SEKARANG"},
  {0,180,0,"BUKA tutup panel, sesi hampir selesai"}};

// ---- DEMO rekaman: jeda 10 s, duty awal 5 s, lalu duty akhir ditahan sampai 'stop' ----
const SeqStep SEQ_DEMO1[] = {{0,10,-1,"Demo 1: mulai dalam 10 detik"},{3,5,-1,"Duty 3%"},{10,65000,-1,"Duty 10% (ketik stop untuk selesai)"}};
const SeqStep SEQ_DEMO2[] = {{0,10,-1,"Demo 2: mulai dalam 10 detik"},{5,5,-1,"Duty 5%"},{15,65000,-1,"Duty 15% (ketik stop untuk selesai)"}};
const SeqStep SEQ_DEMO3[] = {{0,10,-1,"Demo 3: mulai dalam 10 detik"},{2,5,-1,"Duty 2%"},{12,65000,-1,"Duty 12% (ketik stop untuk selesai)"}};

// ---- DEMO (rekam video) ----
// demo1..demo3 : mulai di duty rendah, tahan 10 s, lalu naik dan TETAP di duty tinggi
// turun1..turun3: mulai di duty tinggi, tahan 15 s, lalu turun dan TETAP di duty rendah
// Tanpa buzzer. Ketik 'stop' atau angka duty untuk keluar.
const SeqStep DEMO1[]  = {{3,10,-1,"Demo: duty 3%, naik ke 10% dalam 10 s"},  {10,1,-1,nullptr}};
const SeqStep DEMO2[]  = {{5,10,-1,"Demo: duty 5%, naik ke 15% dalam 10 s"},  {15,1,-1,nullptr}};
const SeqStep DEMO3[]  = {{2,10,-1,"Demo: duty 2%, naik ke 12% dalam 10 s"},  {12,1,-1,nullptr}};
const SeqStep TURUN1[] = {{10,15,-1,"Demo: duty 10% selama 15 s, lalu turun ke 3%"}, {3,1,-1,nullptr}};
const SeqStep TURUN2[] = {{15,15,-1,"Demo: duty 15% selama 15 s, lalu turun ke 5%"}, {5,1,-1,nullptr}};
const SeqStep TURUN3[] = {{12,15,-1,"Demo: duty 12% selama 15 s, lalu turun ke 2%"}, {2,1,-1,nullptr}};
bool seqKeepDuty = false;   // true untuk demo: duty terakhir dipertahankan, tanpa buzzer

const SeqStep *seqSteps = nullptr;
int         seqLen = 0, seqIdx = -1;
uint32_t    seqStepStart = 0;
const char *seqName = "";
bool        sessionActive = false;

// Rangkaian sesi otomatis (sesiMalam = D -> D2 -> E, tanpa perlu mengetik di antaranya)
const SeqStep *chainSteps[4]; int chainLen[4]; const char *chainName[4];
int chainN = 0, chainPos = 0;

// Pengaman suhu lampu (NTC3) untuk SEMUA sesi
const int16_t  SEQ_HIGH_DUTY  = 40;      // langkah sesi dengan duty >= ini ...
const uint16_t SEQ_HIGH_MAX_S = 45;      // ... maksimal 45 s
const float    SEQ_START_MAX_C = 38.0f;     // langkah panas hanya dimulai bila NTC3 <= ini (suhu "dingin" log D 4 Nov)
const float    SEQ_ABORT_C     = 45.0f;     // NTC3 >= ini: langkah berduty dipersingkat (= awal derating closed-loop)
const uint32_t SEQ_HOLD_MAX_MS = 600000UL;  // menunggu dingin maksimal 10 menit, lewat itu sesi dibatalkan
bool           seqHolding = false;
uint32_t       seqHoldStart = 0, seqHoldMsg = 0;

bool stepIsCl(const SeqStep &st)  { return st.duty <= STEP_CL_MOTION && st.duty >= STEP_CL_STBY; }
bool stepIsHot(const SeqStep &st) { return st.sec >= 20 && (st.duty >= 30 || st.duty == STEP_CL_MOTION); }

void applySeqStep() {
  const SeqStep &st = seqSteps[seqIdx];
  char lbl[16];
  if (stepIsCl(st)) {
    seqForcedLevel = (st.duty == STEP_CL_MOTION) ? DUTY_MAX : (st.duty == STEP_CL_COOL ? 20 : standbyDuty);
    if (currentDimMode != MODE_PIR_CL) {              // clMul/clDerate dipertahankan antar langkah, seperti operasi a3 sebenarnya
      float m = clMul, d = clDerate;
      startPirClMode();
      clMul = m; clDerate = d;
    }
    snprintf(lbl, sizeof(lbl), "CL %.1fW", clSetpointW(seqForcedLevel));
  } else {
    seqForcedLevel = -1;
    if (st.duty >= 0) { setManualPWM(st.duty); snprintf(lbl, sizeof(lbl), "%d", (int)st.duty); }
    else              { startAdaptivePirMode(); snprintf(lbl, sizeof(lbl), "a2"); }
  }
  if (st.mark >= 0) Serial.printf("#MARK,%.2f,%d\n", millis() / 1000.0f, st.mark);
  if (st.mark != -2)
  Serial.printf("# SESI %s langkah %d/%d: duty=%s, %u s%s%s\n", seqName, seqIdx + 1, seqLen,
                lbl, (unsigned)st.sec,
                st.say ? " -> " : "", st.say ? st.say : "");
  if (seqKeepDuty || st.mark == -2) { /* demo / simulasi PIR: tanpa buzzer */ }
  else if (st.mark > 0)  beep(1, 400);
  else if (st.mark == 0) beep(2, 120, 120);
  else                   beep(1, 60);
}

int seqStartStep = 0;   // 28 Nov: langkah awal (0-based) untuk melanjutkan sesi yang terputus, mis. "sesiD 4"
void startSession(const SeqStep *steps, int n, const char *name) {
  int st = (seqStartStep > 0 && seqStartStep < n) ? seqStartStep : 0;
  seqStartStep = 0;
  seqSteps = steps; seqLen = n; seqIdx = st; seqName = name;
  if (st > 0) Serial.printf("# SESI %s DILANJUTKAN mulai langkah %d/%d\n", name, st + 1, n);
  sessionActive = true; seqStepStart = millis(); seqHolding = false;
  uint32_t total = 0;
  for (int i = 0; i < n; i++) total += steps[i].sec;
  Serial.printf("# SESI %s MULAI (%lu menit, belum termasuk jeda dingin). Ketik 'stop' untuk membatalkan.\n", name, (unsigned long)(total / 60));
  applySeqStep();
}

void stopSession(const char *why) {
  if (!sessionActive) return;
  sessionActive = false;
  chainN = 0; seqHolding = false; seqForcedLevel = -1;
  // bila sesi berhenti di tengah fault, tutup penandanya
  for (int i = seqIdx; i >= 0; i--) {
    if (seqSteps[i].mark > 0) { Serial.printf("#MARK,%.2f,0\n", millis() / 1000.0f); break; }
    if (seqSteps[i].mark == 0) break;
  }
  setManualPWM(0);
  Serial.printf("# SESI %s %s\n", seqName, why);
  beep(3, 120, 120);
}

void updateSession() {
  if (!sessionActive) return;
  const SeqStep &cur = seqSteps[seqIdx];
  float T = data.ntcT[NTC_CTRL_INDEX];
  // 28 Nov: langkah duty >= 40% dibatasi 45 s (ESP32 berulang kali reset saat 40% > ~50 s)
  uint32_t stepSec = (cur.duty >= SEQ_HIGH_DUTY && cur.sec > SEQ_HIGH_MAX_S) ? SEQ_HIGH_MAX_S : cur.sec;
  bool elapsed = millis() - seqStepStart >= stepSec * 1000UL;

  // Pengaman 1: lampu terlalu panas saat langkah berduty -> langkah dipersingkat (langkah berikutnya biasanya OFF)
  if (!seqHolding && !elapsed && stepIsHot(cur) && !isnan(T) && T >= SEQ_ABORT_C) {   // 28 Nov: hanya langkah panas (dulu langkah 10/20% ikut terlewat)
    Serial.printf("# SUHU: NTC3 %.1f C >= %.0f C, langkah %d dipersingkat\n", T, SEQ_ABORT_C, seqIdx + 1);
    elapsed = true;
  }
  if (!elapsed && !seqHolding) return;

  // Pengaman 2: langkah panas berikutnya baru dimulai setelah lampu dingin (NTC3 <= 38 C); lampu dimatikan selama menunggu
  int nxt = seqIdx + 1;
  if (nxt < seqLen && stepIsHot(seqSteps[nxt]) && (isnan(T) || T > SEQ_START_MAX_C)) {
    if (!seqHolding) {
      seqHolding = true; seqHoldStart = millis(); seqHoldMsg = 0;
      setManualPWM(0); seqForcedLevel = -1;
    }
    if (millis() - seqHoldStart > SEQ_HOLD_MAX_MS) {
      stopSession("DIBATALKAN: lampu tidak dingin (NTC3 > 38 C atau tidak terbaca) selama 10 menit");
      return;
    }
    if (millis() - seqHoldMsg >= 15000UL) {
      seqHoldMsg = millis();
      Serial.printf("# TUNGGU DINGIN: NTC3 %.1f C, mulai langkah %d bila <= %.0f C (lampu OFF)\n", T, nxt + 1, SEQ_START_MAX_C);
    }
    return;
  }
  seqHolding = false;
  seqStepStart = millis();
  if (++seqIdx >= seqLen) {
    seqIdx = seqLen - 1;
    if (seqKeepDuty) {                       // demo: berhenti tanpa mematikan lampu
      sessionActive = false;
      Serial.printf("# SESI %s SELESAI (duty dipertahankan)\n", seqName);
      return;
    }
    if (chainPos + 1 < chainN) {             // rangkaian: lanjut otomatis ke sesi berikutnya
      Serial.printf("# SESI %s SELESAI. Lanjut otomatis ke sesi %s\n", seqName, chainName[chainPos + 1]);
      beep(1, 300);
      chainPos++;
      startSession(chainSteps[chainPos], chainLen[chainPos], chainName[chainPos]);
      return;
    }
    stopSession("SELESAI - simpan file sekarang");
    return;
  }
  applySeqStep();
}

// =====================================================================
//                       LoRa EBYTE E32-900T30D
// =====================================================================
// Mode M0/M1 : 00 = normal (dipakai TX/RX), 11 = sleep (konfigurasi, wajib UART 9600 8N1)
// Parameter  : HEAD ADDH ADDL SPED CHAN OPTION (C0 = simpan permanen, C1 C1 C1 = baca)
// Frekuensi  : 862 MHz + CHAN x 1 MHz
// Paket      : maks. 58 byte per sub-paket, buffer 512 byte; paket AUR dipecah otomatis
// AUX        : LOW saat buffer belum habis. AUX HIGH TIDAK berarti pemancaran selesai,
//              sub-paket terakhir bisa masih di udara (manual E32, bagian 5.6.2)
// Penerima   : CHAN, SPED (air rate), dan FEC harus sama dengan nilai di bawah
//              (AURORA_RX_E32 / AURORA_RX_E32_proto)
const uint8_t LORA_ADDH    = 0x00;
const uint8_t LORA_ADDL    = 0x00;   // Mode transparan, 0x0000 = siaran ke semua modul sekanal
const uint8_t LORA_SPED    = 0x1A;   // 00 011 010 = 8N1, UART 9600, air rate 2.4 kbps
const uint8_t LORA_CHANNEL = 53;     // 0x35: 862 + 53 = 915 MHz
const uint8_t LORA_OPTION  = 0x47;   // 0 1 000 1 11 = transparan, push-pull, wake 250 ms, FEC ON, 21 dBm
                                     // Bit [1:0] daya: 00=30 dBm, 01=27 dBm, 10=24 dBm, 11=21 dBm
// true  = ACK timeout >= 3x berturut-turut memicu COMMUNICATION_FAULT (RX harus menyala saat sesi berjalan)
// false = logging TX tanpa RX tidak menghasilkan COMMUNICATION_FAULT
const bool LORA_ACK_FAULT = false;
bool loraCfgOk = false;              // false: parameter modul belum terbukti sesuai, TX tidak memancar

bool waitAux(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  uint32_t highSince = 0; bool high = false;
  while (millis() - t0 < timeoutMs) {
    if (digitalRead(PIN_LORA_AUX) == HIGH) {
      if (!high) { high = true; highSince = millis(); }
      if (millis() - highSince >= 3) return true;
    } else high = false;
    delay(1);
  }
  return false;
}

void loraSetMode(bool m0, bool m1) {
  waitAux(1000);
  digitalWrite(PIN_LORA_M0, m0);
  digitalWrite(PIN_LORA_M1, m1);
  delay(20);
  waitAux(1000);
  delay(20);
}

// Baca 6 byte parameter. Modul harus sudah berada di mode sleep (M0=1, M1=1).
bool loraReadParams(uint8_t *r) {
  while (LoRa.available()) LoRa.read();
  const uint8_t cmd[3] = {0xC1, 0xC1, 0xC1};
  LoRa.write(cmd, 3);
  LoRa.flush();
  int n = 0;
  uint32_t t0 = millis();
  while (n < 6 && millis() - t0 < 500) if (LoRa.available()) r[n++] = LoRa.read();
  return n == 6 && (r[0] == 0xC0 || r[0] == 0xC2);
}

bool loraParamsMatch(const uint8_t *r) {
  return r[1] == LORA_ADDH && r[2] == LORA_ADDL && r[3] == LORA_SPED
      && r[4] == LORA_CHANNEL && r[5] == LORA_OPTION;
}

void loraReadConfig() {
  Serial.println(F("\n# --- Konfigurasi LoRa E32-900T30D ---"));
  loraSetMode(1, 1);
  uint8_t r[6];
  bool ok = loraReadParams(r);

  // Versi modul: C3 C3 C3 (panjang balasan berbeda antar-revisi modul)
  const uint8_t verCmd[3] = {0xC3, 0xC3, 0xC3};
  uint8_t ver[8]; int nVer = 0;
  waitAux(1000);
  delay(50);
  while (LoRa.available()) LoRa.read();
  LoRa.write(verCmd, 3);
  LoRa.flush();
  uint32_t t0 = millis();
  while (nVer < 8 && millis() - t0 < 200) if (LoRa.available()) ver[nVer++] = LoRa.read();
  loraSetMode(0, 0);

  if (!ok) {
    Serial.println(F("# GAGAL membaca parameter. Cek wiring M0/M1/AUX/TX/RX dan daya modul."));
    return;
  }
  const char *baud[]  = {"1200","2400","4800","9600","19200","38400","57600","115200"};
  const char *air[]   = {"0.3k","1.2k","2.4k","4.8k","9.6k","19.2k","19.2k","19.2k"};
  const char *power[] = {"30 dBm","27 dBm","24 dBm","21 dBm"};
  Serial.printf("# Mentah     : %02X %02X %02X %02X %02X %02X\n", r[0], r[1], r[2], r[3], r[4], r[5]);
  Serial.printf("# Alamat     : 0x%02X%02X | UART: %s | Air: %sbps | CH: %d (%d MHz)\n",
                r[1], r[2], baud[(r[3] >> 3) & 7], air[r[3] & 7], r[4], 862 + r[4]);
  Serial.printf("# Mode       : %s | IO: %s | FEC: %s | Daya: %s\n",
                (r[5] & 0x80) ? "fixed" : "transparan", (r[5] & 0x40) ? "push-pull" : "open-drain",
                (r[5] & 0x04) ? "ON" : "OFF", power[r[5] & 3]);
  Serial.printf("# Sesuai kode: %s\n", loraParamsMatch(r) ? "YA" : "TIDAK");
  Serial.printf("# Statistik  : TX=%lu ACK=%lu timeout_beruntun=%lu\n", (unsigned long)txCount, (unsigned long)ackCount, (unsigned long)consecutiveLoraTimeout);
  Serial.print(F("# Versi      :"));
  for (int i = 0; i < nVer; i++) Serial.printf(" %02X", ver[i]);
  Serial.println();
}

// Parameter ditulis permanen (C0) hanya bila berbeda atau bila force = true,
// agar memori modul tidak ditulis setiap kali boot.
void loraWriteConfig(bool silent = false, bool force = false) {
  uint8_t r[6];
  loraSetMode(1, 1);
  bool ok = !force && loraReadParams(r) && loraParamsMatch(r);
  if (!ok) {
    waitAux(1000);   // beri jeda setelah balasan C1 sebelum perintah tulis (tanpa ini tulis saat boot bisa gagal)
    delay(100);
    while (LoRa.available()) LoRa.read();
    const uint8_t cmd[6] = {0xC0, LORA_ADDH, LORA_ADDL, LORA_SPED, LORA_CHANNEL, LORA_OPTION};
    LoRa.write(cmd, 6);
    LoRa.flush();
    uint32_t t0 = millis();
    while (millis() - t0 < 200) if (LoRa.available()) LoRa.read();  // buang balasan tulis
    waitAux(1000);
    delay(50);
    ok = loraReadParams(r) && loraParamsMatch(r);  // verifikasi lewat baca ulang
  }
  loraSetMode(0, 0);
  loraCfgOk = ok;
  if (!ok) Serial.println(F("# LORA CONFIG GAGAL: TX tidak memancar sampai parameter sesuai (ketik w untuk mencoba lagi)"));
  else if (!silent) Serial.println(F("# CONFIG_OK"));
  if (!silent) loraReadConfig();
}

uint8_t xorChecksum(const String &s) {
  uint8_t cs = 0;
  for (size_t i = 0; i < s.length(); i++) cs ^= (uint8_t)s[i];
  return cs;
}

// Format Paket LoRa tetap identik dengan sistem penerima:
// AUR,seq,t,duty,V_main,I_main,P_main,V_pv,I_pv,P_pv,V_bat,I_bat,I_bat_sq,NTC3,T_LM75,lux_amb,lux_lamp,PIR,fault,label,fault_mask,soc,pir_cnt,bat_lvl*CS
// fault_mask: bit k = kode anomali k aktif (dashboard: (mask >> k) & 1)
void loraSend() {
  if (!loraCfgOk) { consecutiveLoraTimeout++; return; }   // jangan memancar dengan parameter yang belum terbukti
  txSeq++;
  String p = "AUR," + String(txSeq) + "," + buildLoraRow();   // rata-rata 5 s
  addField(p, socShow && !isnan(socPct), socPct, 1);          // soc (%) - NA bila tampilan SOC mati (format payload tetap)
  p += "," + String((unsigned long)(pirRiseCount - pirCountBase));             // pir_cnt (jumlah gerakan sejak boot)
  p += "," + String(batLevel);                                                 // bat_lvl

  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X", xorChecksum(p));
  p += tail;

  if (!waitAux(500)) {
    consecutiveLoraTimeout++; // Hardware modul LoRa E32 sibuk / AUX stuck LOW
    if (!csvOnlyMode) Serial.println(F(">> LoRa: AUX LOW (modul sibuk), paket dibatalkan"));
    return;
  }
  LoRa.print(p);
  LoRa.print('\n');
  LoRa.flush();

  uint32_t tA = millis(); bool wentLow = false;
  while (millis() - tA < 100) if (digitalRead(PIN_LORA_AUX) == LOW) { wentLow = true; break; }
  uint32_t tLow = millis();
  if (wentLow) waitAux(3000);
  if (wentLow) loraTxFlag = true;   // AUX LOW = modul menerima data untuk dipancarkan (bukan bukti paket sampai)
  if (!LORA_ACK_FAULT) consecutiveLoraTimeout = 0; // Modul tidak stuck LOW saat waitAux(500)

  if (!csvOnlyMode) {
    if (wentLow) Serial.printf("   AUX LOW %lu ms (data dimasukkan ke RF; sub-paket terakhir mungkin masih dipancarkan)\n", millis() - tLow);
    else         Serial.println(F("   !! AUX tidak pernah LOW -> modul TIDAK memancarkan"));
  }

  txCount++;
  waitingAck = true; waitingAckSeq = txSeq; txTime = millis();
  if (!csvOnlyMode) {
    Serial.printf(">> LoRa TX #%lu (%d byte): %s\n", (unsigned long)txSeq, p.length() + 1, p.c_str());
  }
}

void loraPoll() {
  while (LoRa.available()) {
    char c = LoRa.read();
    if (c == '\n') {
      loraRxBuf.trim();
      if (loraRxBuf.startsWith("ACK,")) {
        uint32_t seq = loraRxBuf.substring(4).toInt();
        ackCount++;
        if (waitingAck && seq == waitingAckSeq) {
          if (LORA_ACK_FAULT) consecutiveLoraTimeout = 0;
          if (!csvOnlyMode) {
            Serial.printf("<< LoRa ACK #%lu diterima, RTT %lu ms\n",
                          (unsigned long)seq, millis() - txTime);
          }
          waitingAck = false;
        }
      } else if (loraRxBuf.length() && !csvOnlyMode) {
        Serial.printf("<< LoRa RX: %s\n", loraRxBuf.c_str());
      }
      loraRxBuf = "";
    } else if (loraRxBuf.length() < 220) {
      loraRxBuf += c;
    }
  }
  if (waitingAck && millis() - txTime > ACK_TIMEOUT_MS) {
    // Bawaan (LORA_ACK_FAULT = false): ACK timeout tidak menaikkan penghitung agar pengujian
    // mandiri tanpa board Receiver tidak dianggap COMMUNICATION_FAULT.
    if (LORA_ACK_FAULT) consecutiveLoraTimeout++;
    if (!csvOnlyMode) {
      Serial.printf("!! LoRa: ACK #%lu tidak diterima (timeout)\n",
                    (unsigned long)waitingAckSeq);
    }
    waitingAck = false;
  }
}

// =====================================================================
//                         Kontrol Serial Monitor
// =====================================================================
void printHelp() {
  Serial.println(F("\n# --- PERINTAH SERIAL MONITOR ---"));
  Serial.println(F("#  v        : Toggle Mode CSV Murni <-> Mode Tabel Telemetri"));
  Serial.println(F("#  header   : Cetak baris judul kolom CSV"));
  Serial.println(F("#  0..100   : Set Duty Cycle PWM Manual (0% s/d 100%)"));
  Serial.println(F("#  + / -    : Naikkan / turunkan Duty Cycle sebesar 5%"));
  Serial.println(F("#  a1 / lux : Mode Adaptive TANPA PIR (Hanya mengandalkan BH1750 Ambient)"));
  Serial.println(F("#  a2 / pir : Mode Adaptive DENGAN PIR (BH1750 Ambient + Sensor Gerak PIR)"));
  Serial.println(F("#  a3/pircl : Mode Adaptive PIR + closed-loop daya (setpoint di bagian PENGATURAN)"));
  Serial.println(F("#  sp1=W / sp2=W / sp3=W : ubah setpoint standby / cooldown / gerakan, mis. sp3=20"));
  Serial.println(F("#  clNN     : Kendali daya closed-loop tetap, mis. cl12 = lampu 12 W (butuh NTC3)"));
  Serial.println(F("#  pr       : Reset hitungan gerakan PIR"));
  Serial.println(F("#  soc      : Tampilkan / sembunyikan SOC (default: sembunyi, kolom berisi NA)"));
  Serial.println(F("#  a        : Mode Simulasi Adaptive Timer (10% -> 40% -> 20% -> 0%)"));
  Serial.println(F("#  d        : Mode Tes Auto-Sweep Dimming (0% <-> 100%)"));
  Serial.println(F("#  t        : Mode Toggle ON/OFF (0% <-> 100%) tiap 3 detik"));
  Serial.println(F("#  f0       : Matikan Simulasi Anomali (Kembali ke Sensor Asli / NONE)"));
  Serial.println(F("#  f1..f14  : Uji Injeksi Anomali Kode 1 s/d 14 via Software (Aman untuk Hardware!)"));
  Serial.println(F("#  fauto    : Uji Otomatis Berurutan seluruh Anomali f1 s/d f14 (10s Fault / 6s Normal)"));
  Serial.println(F("#  s        : Scan & identifikasi ulang bus I2C"));
  Serial.println(F("#  b        : Tes Buzzer (3x beep)"));
  Serial.println(F("#  l        : Paksa kirim paket data ke LoRa sekarang"));
  Serial.println(F("#  c        : Baca konfigurasi & versi modul LoRa E32"));
  Serial.println(F("#  w        : Tulis ulang konfigurasi LoRa E32 secara permanen"));
  Serial.println(F("#  demo1 / demo2 / demo3  : jeda 10 s, lalu 3->10% / 5->15% / 2->12% (stop = selesai)"));
  Serial.println(F("#  sesiA / sesiA2 / sesiB : sesi siang otomatis (train / val / test)"));
  Serial.println(F("#  sesiC    : fault PV fisik (tutup panel, ikuti buzzer)"));
  Serial.println(F("#  sesiD / sesiD2 / sesiE : sesi malam otomatis (train / val / test)"));
  Serial.println(F("#  sesiF1 / sesiF2       : sesi fault fisik LAMP / LOAD (ikuti bunyi buzzer)"));
  Serial.println(F("#  sesiG                 : normal duty 50% + closed-loop 25 W (~21 menit, jangan disentuh)"));
  Serial.println(F("#  demo1/demo2/demo3   : demo naik 3->10, 5->15, 2->12 (tahan 10 s dulu)"));
  Serial.println(F("#  turun1/turun2/turun3: demo turun 10->3, 15->5, 12->2 (tahan 15 s dulu)"));
  Serial.println(F("#  stop     : hentikan sesi otomatis"));
  Serial.println(F("#  h        : Tampilkan bantuan ini\n"));
}

bool isNumericString(const String &s) {
  if (s.length() == 0) return false;
  for (size_t i = 0; i < s.length(); i++) {
    if (!isDigit(s[i])) return false;
  }
  return true;
}

void handleSerial() {
  if (!Serial.available()) return;
  String in = Serial.readStringUntil('\n');
  in.trim();
  if (in.length() == 0) return;

  // Sesi logging otomatis
  if (in.equalsIgnoreCase("demo1")) { startSession(SEQ_DEMO1, 3, "DEMO1 (3% -> 10%)"); return; }
  if (in.equalsIgnoreCase("demo2")) { startSession(SEQ_DEMO2, 3, "DEMO2 (5% -> 15%)"); return; }
  if (in.equalsIgnoreCase("demo3")) { startSession(SEQ_DEMO3, 3, "DEMO3 (2% -> 12%)"); return; }
  if (in.equalsIgnoreCase("demo1"))  { seqKeepDuty = true; startSession(DEMO1,  2, "demo1 (3->10)");  return; }
  if (in.equalsIgnoreCase("demo2"))  { seqKeepDuty = true; startSession(DEMO2,  2, "demo2 (5->15)");  return; }
  if (in.equalsIgnoreCase("demo3"))  { seqKeepDuty = true; startSession(DEMO3,  2, "demo3 (2->12)");  return; }
  if (in.equalsIgnoreCase("turun1")) { seqKeepDuty = true; startSession(TURUN1, 2, "turun1 (10->3)"); return; }
  if (in.equalsIgnoreCase("turun2")) { seqKeepDuty = true; startSession(TURUN2, 2, "turun2 (15->5)"); return; }
  if (in.equalsIgnoreCase("turun3")) { seqKeepDuty = true; startSession(TURUN3, 2, "turun3 (12->2)"); return; }
  if (in.startsWith("sesi") || in.startsWith("SESI") || in.startsWith("Sesi")) seqKeepDuty = false;
  {  // "sesiD 4" / "sesiE 7": lanjutkan sesi dari langkah ke-N (nomor sesuai pesan "langkah N/..")
    int sp = in.indexOf(' ');
    if (sp > 0 && in.substring(0, 4).equalsIgnoreCase("sesi")) {
      int nStep = in.substring(sp + 1).toInt();
      if (nStep >= 1) { seqStartStep = nStep - 1; in = in.substring(0, sp); }
    }
  }
  if (in.equalsIgnoreCase("sesiA"))  { startSession(SEQ_A,  1, "A (train siang)"); return; }
  if (in.equalsIgnoreCase("sesiA2")) { startSession(SEQ_A2, 1, "A2 (val siang)"); return; }
  if (in.equalsIgnoreCase("sesiB"))  { startSession(SEQ_B,  1, "B (test siang)"); return; }
  if (in.equalsIgnoreCase("sesiC"))  { startSession(SEQ_C,  sizeof(SEQ_C) / sizeof(SEQ_C[0]), "C (fault PV)"); return; }
  if (in.equalsIgnoreCase("sesiCL")) { startSession(SEQ_CL, sizeof(SEQ_CL) / sizeof(SEQ_CL[0]), "CL (uji awal 25 W)"); return; }
  if (in.equalsIgnoreCase("sesiMalam")) {   // D -> D2 -> E berurutan otomatis (~85 menit)
    chainSteps[0] = SEQ_D;  chainLen[0] = sizeof(SEQ_D)  / sizeof(SEQ_D[0]);  chainName[0] = "D (train malam)";
    chainSteps[1] = SEQ_D2; chainLen[1] = sizeof(SEQ_D2) / sizeof(SEQ_D2[0]); chainName[1] = "D2 (val malam)";
    chainSteps[2] = SEQ_E;  chainLen[2] = sizeof(SEQ_E)  / sizeof(SEQ_E[0]);  chainName[2] = "E (test malam)";
    chainN = 3; chainPos = 0;
    startSession(chainSteps[0], chainLen[0], chainName[0]);
    return;
  }
  if (in.equalsIgnoreCase("sesiD"))  { startSession(SEQ_D,  sizeof(SEQ_D)  / sizeof(SEQ_D[0]),  "D (train malam)"); return; }
  if (in.equalsIgnoreCase("sesiD2")) { startSession(SEQ_D2, sizeof(SEQ_D2) / sizeof(SEQ_D2[0]), "D2 (val malam)"); return; }
  if (in.equalsIgnoreCase("sesiE"))  { startSession(SEQ_E,  sizeof(SEQ_E)  / sizeof(SEQ_E[0]),  "E (test malam)"); return; }
  if (in.equalsIgnoreCase("sesiG"))  { startSession(SEQ_G,  sizeof(SEQ_G)  / sizeof(SEQ_G[0]),  "G (normal duty 50)"); return; }
  if (in.equalsIgnoreCase("sesiF1")) { startSession(SEQ_F1, sizeof(SEQ_F1) / sizeof(SEQ_F1[0]), "F1 (LAMP_FAULT)"); return; }
  if (in.equalsIgnoreCase("sesiF2")) { startSession(SEQ_F2, sizeof(SEQ_F2) / sizeof(SEQ_F2[0]), "F2 (LOAD_FAULT)"); return; }
  if (in.equalsIgnoreCase("stop"))   { stopSession("DIBATALKAN"); return; }
  // Perintah lain (selain tampilan) saat sesi berjalan membatalkan sesi agar urutan tidak tercampur
  if (sessionActive && !in.equalsIgnoreCase("v") && !in.equalsIgnoreCase("header") && !in.equalsIgnoreCase("h")) {
    stopSession("DIBATALKAN oleh perintah manual");
  }

  if (in.equalsIgnoreCase("v")) {
    csvOnlyMode = !csvOnlyMode;
    if (csvOnlyMode) {
      printCsvHeader();
    } else {
      Serial.println(F(">> Mode Tabel Telemetri Aktif (ketik 'v' untuk kembali ke CSV Murni)"));
    }
  }
  else if (in.equalsIgnoreCase("header")) printCsvHeader();
  else if (in.equalsIgnoreCase("s")) scanI2C();
  else if ((in.startsWith("cl") || in.startsWith("CL")) && in.length() > 2) startClosedLoop(in.substring(2).toFloat());
  else if (in.equalsIgnoreCase("soc")) { socShow = !socShow; Serial.printf("# Tampilan SOC: %s\n", socShow ? "ON" : "OFF (dikirim NA)"); }
  else if (in.equalsIgnoreCase("pr")) { pirCountBase = pirRiseCount; Serial.println(F("# Hitungan gerakan PIR direset ke 0")); }
  else if (in.equalsIgnoreCase("t")) startToggleMode();
  else if (in.equalsIgnoreCase("d")) startSweepMode();
  else if (in.equalsIgnoreCase("a1") || in.equalsIgnoreCase("lux")) startAdaptiveLuxMode();
  else if (in.equalsIgnoreCase("a2") || in.equalsIgnoreCase("pir")) startAdaptivePirMode();
  else if (in.equalsIgnoreCase("a3") || in.equalsIgnoreCase("pircl")) startPirClMode();
  else if ((in.startsWith("sp1=") || in.startsWith("sp2=") || in.startsWith("sp3=")) && in.length() > 4) {
    float w = constrain(in.substring(4).toFloat(), 0.0f, 40.0f);
    if (in[2] == '1') SP_STANDBY_W = w; else if (in[2] == '2') SP_COOLDOWN_W = w; else SP_MOTION_W = w;
    Serial.printf("# Setpoint: standby %.1f W | cooldown %.1f W | gerakan %.1f W\n", SP_STANDBY_W, SP_COOLDOWN_W, SP_MOTION_W);
  }
  else if (in.equalsIgnoreCase("a")) startAdaptiveSimMode();
  else if (in.equalsIgnoreCase("fauto")) startAutoFaultTest();
  else if ((in.startsWith("f") || in.startsWith("F")) && isNumericString(in.substring(1))) {
    int fCode = in.substring(1).toInt();
    setFaultInjection(fCode, false);
  }
  else if (in == "+")                setManualPWM(targetPercent + 5);
  else if (in == "-")                setManualPWM(targetPercent - 5);
  else if (in.equalsIgnoreCase("b")) { beep(3, 200, 150); }
  else if (in.equalsIgnoreCase("l")) { readAll(); loraSend(); }
  else if (in.equalsIgnoreCase("c")) loraReadConfig();
  else if (in.equalsIgnoreCase("w")) loraWriteConfig(false, true);
  else if (in.equalsIgnoreCase("h")) printHelp();
  else if (isNumericString(in))      setManualPWM(in.toInt());
}

// =====================================================================
//                              Setup / Loop
// =====================================================================
void setup() {
  Serial.begin(115200);
#ifdef ARDUINO_ARCH_ESP32
  {  // 28 Nov: cetak penyebab reset (diagnosa ESP32 restart sendiri saat duty 40%)
    delay(300);
    esp_reset_reason_t rr = esp_reset_reason();
    const char *rs = rr == ESP_RST_POWERON ? "POWERON (catu baru menyala)" :
                     rr == ESP_RST_BROWNOUT ? "BROWNOUT (tegangan 3,3 V ESP32 turun!)" :
                     rr == ESP_RST_PANIC ? "PANIC (crash firmware)" :
                     (rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) ? "WATCHDOG (program macet)" :
                     rr == ESP_RST_SW ? "SOFTWARE" : rr == ESP_RST_EXT ? "EXTERNAL (pin EN / DTR serial)" : "LAIN";
    Serial.printf("# RESET REASON: %d = %s\n", (int)rr, rs);
  }
#endif
  delay(300);

  // IO13 mengalami short ke GND saat penyolderan -> WAJIB dikunci sebagai INPUT!
  pinMode(PIN_SHORTED, INPUT);

  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);

  pinMode(PIN_PIR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_PIR), pirISR, RISING);

  ledcAttach(PIN_LED_INT, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_PWM_HPL, PWM_FREQ, PWM_RES);
  applySyncedPWM(0);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_NTC5, ADC_11db);

  pinMode(PIN_LORA_M0, OUTPUT);
  pinMode(PIN_LORA_M1, OUTPUT);
  pinMode(PIN_LORA_AUX, INPUT_PULLUP);
  LoRa.begin(9600, SERIAL_8N1, PIN_LORA_RX, PIN_LORA_TX);
  loraSetMode(0, 0);
  loraWriteConfig(true);       // Senyap bila berhasil; pesan '#' hanya muncul bila gagal

  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  identifyDevices(true);       // Deteksi semua sensor secara senyap

  beep(2);
  // Mulai pada PWM 0% (Manual) agar aman saat pertama disambung ke Panel Surya + Baterai
  // Ketik angka 0..100, 't', 'd', atau 'a' kapan saja di Serial Monitor untuk mengubah mode PWM
  // Mode default saat boot: a3 = ADAPTIVE PIR + CLOSED-LOOP daya (standby 6,5 W / cooldown 11 W / gerakan 25 W).
  // Sesi logging / duty manual / mode lain dipilih lewat perintah Serial.
  applySyncedPWM(0);
  targetPercent = 0;
  startPirClMode();   // 30 Nov: mode default saat boot/reset = a3 (PIR + closed-loop, gerakan 25 W)
  lastLoRa = millis();

  // Langsung cetak header CSV pertama kali saat boot
  printCsvHeader();
}

void loop() {
  handleSerial();
  loraPoll();
  updateSession();

  if (currentDimMode == MODE_MANUAL_PWM) {
    // Soft-Ramp otomatis: meskipun diketik 0 -> 100 langsung, dinaikkan bertahap (5% tiap 100 ms)
    if (hplPercent != targetPercent && millis() - lastRampStep >= RAMP_INTERVAL_MS) {
      lastRampStep = millis();
      if (hplPercent < targetPercent) {
        applySyncedPWM(min(hplPercent + RAMP_STEP_PCT, targetPercent));
      } else {
        applySyncedPWM(max(hplPercent - RAMP_STEP_PCT, targetPercent));
      }
    }
  } else if (currentDimMode == MODE_TOGGLE) {
    if (millis() - lastToggle >= TOGGLE_PERIOD_MS) {
      lastToggle = millis();
      setGateToggleState(!gateOn);
    }
    if (hplPercent != targetPercent && millis() - lastRampStep >= RAMP_INTERVAL_MS) {
      lastRampStep = millis();
      if (hplPercent < targetPercent) applySyncedPWM(min(hplPercent + RAMP_STEP_PCT, targetPercent));
      else                            applySyncedPWM(max(hplPercent - RAMP_STEP_PCT, targetPercent));
    }
  } else if (currentDimMode == MODE_SWEEP) {
    if (millis() - lastSweep >= SWEEP_STEP_MS) {
      lastSweep = millis();
      int nextPct = hplPercent + sweepDir;
      if (nextPct >= DUTY_MAX) { nextPct = DUTY_MAX; sweepDir = -1; }
      if (nextPct <= 0)   { nextPct = 0;   sweepDir = 1;  }
      targetPercent = nextPct;
      applySyncedPWM(nextPct);
    }
  } else if (currentDimMode == MODE_ADAPTIVE_SIM) {
    const int targets[4]    = {10, DUTY_MAX, 20, 0};
    const uint32_t holds[4] = {4000, 5000, 4000, 3000};
    if (millis() - lastAdaptState >= holds[adaptStage]) {
      lastAdaptState = millis();
      adaptStage = (adaptStage + 1) % 4;
      adaptTarget = targets[adaptStage];
      targetPercent = adaptTarget;
    }
    if (millis() - lastSweep >= 25) {
      lastSweep = millis();
      if (hplPercent < adaptTarget)      applySyncedPWM(hplPercent + 1);
      else if (hplPercent > adaptTarget) applySyncedPWM(hplPercent - 1);
    }
  } else if (currentDimMode == MODE_ADAPTIVE_LUX) {
    // Mode Adaptive TANPA PIR (Hanya mengandalkan sensor BH1750 Ambient / data.lux[0])
    targetPercent = computeLuxOnlyTarget(data.lux[0]);
    if (hplPercent != targetPercent && millis() - lastRampStep >= RAMP_INTERVAL_MS) {
      lastRampStep = millis();
      if (hplPercent < targetPercent) applySyncedPWM(min(hplPercent + RAMP_STEP_PCT, targetPercent));
      else                            applySyncedPWM(max(hplPercent - RAMP_STEP_PCT, targetPercent));
    }
  } else if (currentDimMode == MODE_CLOSED_LOOP) {
    updateClosedLoop();
    if (hplPercent != targetPercent && millis() - lastRampStep >= RAMP_INTERVAL_MS) {
      lastRampStep = millis();
      if (hplPercent < targetPercent) applySyncedPWM(min(hplPercent + RAMP_STEP_PCT, targetPercent));
      else                            applySyncedPWM(max(hplPercent - RAMP_STEP_PCT, targetPercent));
    }
  } else if (currentDimMode == MODE_ADAPTIVE_PIR || currentDimMode == MODE_PIR_CL) {
    // Mode Adaptive DENGAN PIR (BH1750 Ambient + Sensor Gerak PIR); a3: + closed-loop daya
    int level = computeLuxPirTarget(data.lux[0]);
    if (seqForcedLevel >= 0) level = seqForcedLevel;                    // langkah sesi closed-loop: setpoint tetap
    // 1 Des: mode a2 (open-loop): level gerakan = A2_MAX_DUTY (47%) -- a3 tetap memakai level DUTY_MAX (setpoint 25 W).
    //   a2 tidak punya derating suhu -> bila NTC3 >= CL_T_SOFT_START (45 C) level gerakan kembali ke DUTY_MAX (40%).
    if (currentDimMode == MODE_ADAPTIVE_PIR && seqForcedLevel < 0 && level >= DUTY_MAX) {
      float Tn = data.ntcT[NTC_CTRL_INDEX];
      level = (!isnan(Tn) && Tn >= CL_T_SOFT_START) ? DUTY_MAX : A2_MAX_DUTY;
    }
    // 28 Nov: SELAMA SESI LOGGING peredupan baterai dikunci di level 0 (isi sesi tidak bergantung sisa baterai);
    // peredupan diuji terpisah lewat uji discharge di luar sesi.
    if (sessionActive) { batLevel = 0; batN = 0; batIdx = 0; }
    else { updateBatLevel(); batLevelDayReset(); }
    if (currentDimMode == MODE_PIR_CL) targetPercent = pirClDuty(level);
    else targetPercent = (level > 0) ? (int)lroundf(level * BAT_FRAC[batLevel]) : 0;   // open-loop: duty diskalakan
    if (hplPercent != targetPercent && millis() - lastRampStep >= RAMP_INTERVAL_MS) {
      lastRampStep = millis();
      if (hplPercent < targetPercent) applySyncedPWM(min(hplPercent + RAMP_STEP_PCT, targetPercent));
      else                            applySyncedPWM(max(hplPercent - RAMP_STEP_PCT, targetPercent));
    }
  }

  // Pembacaan periodik seluruh sensor + Deteksi Anomali Kalman L1-L4 + Output CSV
  if (millis() - lastRead >= READ_INTERVAL_MS) {
    lastRead = millis();
    readAll();
    loraAccumulate();
    if (csvOnlyMode) printCsvSerial();
    else             printAll();
  }

  // Pengiriman telemetri LoRa periodik
  if (millis() - lastLoRa >= LORA_INTERVAL_MS) {
    lastLoRa = millis();
    loraSend();
  }
}
