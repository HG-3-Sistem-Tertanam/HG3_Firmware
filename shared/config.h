#pragma once
#include <stdint.h>

// ============================================================================
// KONFIGURASI JARINGAN & HARDWARE (ISI SETELAH CEK M1)
// ============================================================================
// MAC Address ESP32 Node Utama (cek pakai WiFi.macAddress() di M1)
static const uint8_t MAC_NODE_UTAMA[6] = {0x88, 0x57, 0x21, 0x95, 0x2B, 0x48};

#define WIFI_CHANNEL        1      // Harus sama antara WiFi router & ESP-NOW
#define LCD_I2C_ADDR        0x27   // Cek pakai I2C scanner di M1 (umumnya 0x27 atau 0x3F)

// ============================================================================
// PIN MAPPING
// ============================================================================
// Node 1 (Udara, Gas, PIR)
#define PIN_N1_DHT          4
#define PIN_N1_GAS_AO       34     // ADC1 (wajib pembagi tegangan 10k/20k)
#define PIN_N1_PIR          27
#define PIN_N1_BOOT_BTN     0      // Tombol BOOT bawaan (tahan 3 s = kalibrasi baseline)

// Node 2 (Lantai & Tandon)
#define PIN_N2_SOIL_AO      34     // ADC1 (HW-390, catu 3V3)
#define PIN_N2_LEVEL_S      35     // ADC1 (ARD2-3025)
#define PIN_N2_LEVEL_PWR    25     // Kendali daya water level (lewat R 22-47 ohm)

// Node Utama (Aktuator & LCD)
#define PIN_MAIN_SDA        21
#define PIN_MAIN_SCL        22
#define PIN_MAIN_FAN_PWM    26     // MOSFET Fan (PWM)
#define PIN_MAIN_PUMP       25     // MOSFET Pompa (ON/OFF)
#define PIN_MAIN_SERVO      18     // Servo SG90
#define PIN_MAIN_BUZZER     23     // Buzzer via NPN
#define PIN_MAIN_BOOT_BTN   0      // Tombol BOOT bawaan (tekan <1 s = mute)

// ============================================================================
// AMBANG & PARAMETER KONTROL (ISI HASIL KALIBRASI M2 DI SINI)
// ============================================================================
// Suhu (DHT22) - [TARGET AWAL]
#define TEMP_HYST_ON        30.0f  // Fan & Servo ON
#define TEMP_HYST_OFF       28.0f  // Fan & Servo OFF
#define TEMP_PROP_SET       28.0f  // Setpoint proporsional
#define TEMP_PROP_FULL      36.0f  // Duty 100%
#define FAN_MIN_PWM_PCT     30     // Minimum duty agar fan tidak stall

// Gas (MQ-2, satuan ADC) - [BELUM FINAL: ISI SETELAH M2]
// Urutan wajib: G_WARN_OFF < G_WARN_ON < G_ALARM_OFF < G_ALARM_ON
#define GAS_WARN_OFF        1350
#define GAS_WARN_ON         1500
#define GAS_ALARM_OFF       1900
#define GAS_ALARM_ON        2200
#define GAS_BASE_MIN        200    // Batas bawah rata-rata udara bersih (B_min)
#define GAS_BASE_MAX        1200   // Batas atas rata-rata udara bersih (B_max)
#define GAS_BASE_SIGMA_MAX  50.0f  // Simpangan baku maks udara bersih
#define GAS_BASE_MARGIN_K   3.0f   // Margin verifikasi NVS saat boot (k * sigma)
#define GAS_WARMUP_MS       120000UL // 2 menit warm-up awal [USULAN]
#define GAS_WARMUP_TIMEOUT_MS 300000UL // 5 menit batas gagal warm-up (X) [USULAN]

// Lantai (HW-390, satuan ADC) - [BELUM FINAL: ISI SETELAH M2]
// Catatan: Cek arah ADC HW-390 saat M2 (umumnya makin basah -> ADC makin turun,
// atau sesuaikan fungsi isFloorWet() di eval_fsm jika terbalik)
#define SOIL_WET_THRESH     2200   // Ambang mulai dianggap lembap (M_wet)
#define SOIL_DRY_THRESH     2600   // Ambang pulih kering (M_dry)

// Reservoir / Tandon (ARD2-3025, satuan ADC) - [BELUM FINAL: ISI SETELAH M2]
// Umumnya makin rendah air -> ADC makin kecil
#define WATER_LOW_THRESH    800    // Ambang pompa langsung OFF (W_low)
#define WATER_RECOVER_THRESH 1100  // Ambang izin pompa ON kembali (W_recover)
#define WATER_STABILIZE_MS  10     // Waktu tunggu daya water level sebelum baca ADC

// ============================================================================
// WAKTU & DEBOUNCE
// ============================================================================
#define NODE_TIMEOUT_MS     10000UL // 10 s tidak ada paket -> node offline
#define RECOVERY_HOLD_MS    10000UL // 10 s kondisi aman sebelum turun status
#define PUMP_MIN_ON_MS      5000UL  // Minimum pompa ON (kecuali kondisi bahaya)
#define PUMP_MIN_OFF_MS     5000UL  // Minimum pompa OFF
#define MUTE_DURATION_MS    60000UL // Lama mute buzzer [USULAN D13]
#define BTN_DEBOUNCE_MS     40UL    // Debounce tombol BOOT
#define TRIG_COUNT_REQUIRED 3       // 3 paket baru berturut-turut untuk aktivasi
