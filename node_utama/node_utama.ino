#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <PubSubClient.h>
// ============================================================================
// KONFIGURASI & KONTRAK DATA (Gabungan common.h + config.h + state_types.h)
// ============================================================================
#define PACKET_VERSION 1

// Bitmask untuk field `flags` (uint16_t)
#define FLAG_DHT_ERROR        (1 << 0)  // Bit 0: DHT22 NaN atau di luar rentang
#define FLAG_GAS_WARMUP       (1 << 1)  // Bit 1: Gas atau baseline belum siap
#define FLAG_GAS_ERROR        (1 << 2)  // Bit 2: Gas tidak sah / timeout warmup
#define FLAG_SOIL_INVALID     (1 << 3)  // Bit 3: Sampel HW-390 tidak sah
#define FLAG_LEVEL_INVALID    (1 << 4)  // Bit 4: Sampel water level tidak sah
#define FLAG_SAMPLING_PARTIAL (1 << 5)  // Bit 5: Jumlah sampel kurang dari target

typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  node_id;    // 1 = Node Udara, 2 = Node Lantai & Air
    uint32_t seq;        // Nomor urut paket per sesi
    uint32_t uptime_ms;  // millis() saat paket dibuat
    uint16_t flags;      // Bitmask status kesiapan / error
} PacketHeader;

typedef struct __attribute__((packed)) {
    PacketHeader header;
    float    temp_c;
    float    rh;
    uint16_t gas_raw;
    uint16_t gas_baseline;
    uint8_t  pir;         // 0 atau 1
    uint16_t dht_age_ms;  // Umur pembacaan DHT22 terakhir (ms)
} Node1Packet;

typedef struct __attribute__((packed)) {
    PacketHeader header;
    uint16_t soil_adc;    // Rata-rata ADC HW-390 per 1 s
    uint16_t level_adc;   // Rata-rata ADC water level per 1 s
    uint16_t soil_n;      // Jumlah sampel valid soil
    uint16_t level_n;     // Jumlah sampel valid level
} Node2Packet;

// Jaringan & Hardware Node Utama
static const uint8_t MAC_NODE_UTAMA[6] = {0x88, 0x57, 0x21, 0x95, 0x2B, 0x48};
#define WIFI_CHANNEL          1         // Harus sama antara WiFi router & ESP-NOW
#define LCD_I2C_ADDR          0x27      // Umumnya 0x27 atau 0x3F

// Pin Mapping Node Utama (Aktuator & LCD I2C)
#define PIN_MAIN_SDA          21
#define PIN_MAIN_SCL          22
#define PIN_MAIN_FAN_PWM      26        // Relay / MOSFET Fan
#define PIN_MAIN_PUMP         25        // Relay / MOSFET Pompa (ON/OFF)
#define PIN_MAIN_SERVO        18        // Servo SG90
#define PIN_MAIN_BUZZER       23        // Buzzer via NPN
#define PIN_MAIN_BOOT_BTN     0         // Tombol BOOT bawaan (tekan <1 s = mute)

// Driver Aktuator: 1 = Modul Relay Active-LOW (LOW=ON, HIGH=OFF), 0 = MOSFET
#define USE_RELAY_ACTIVE_LOW  1

// Ambang & Parameter Kontrol (isi hasil kalibrasi M2 di sini)
#define TEMP_HYST_ON          30.0f     // Fan & Servo ON
#define TEMP_HYST_OFF         28.0f     // Fan & Servo OFF
#define TEMP_PROP_SET         28.0f     // Setpoint proporsional
#define TEMP_PROP_FULL        36.0f     // Duty 100%
#define FAN_MIN_PWM_PCT       30        // Minimum duty agar fan tidak stall

// Gas (MQ-2, satuan ADC): G_WARN_OFF < G_WARN_ON < G_ALARM_OFF < G_ALARM_ON
#define GAS_WARN_OFF          1350
#define GAS_WARN_ON           1500
#define GAS_ALARM_OFF         1900
#define GAS_ALARM_ON          2200

// Lantai (HW-390, satuan ADC) & Reservoir (ARD2-3025, satuan ADC)
#define SOIL_WET_THRESH       1000      // Ambang mulai dianggap lembap (M_wet)
#define SOIL_DRY_THRESH       2200      // Ambang pulih kering (M_dry)
#define WATER_LOW_THRESH      800       // Ambang pompa langsung OFF (W_low)
#define WATER_RECOVER_THRESH  1150      // Ambang izin pompa ON kembali (W_recover)

// Waktu & Debounce
#define NODE_TIMEOUT_MS       10000UL   // 10 s tidak ada paket -> node offline
#define RECOVERY_HOLD_MS      10000UL   // 10 s kondisi aman sebelum turun status
#define PUMP_MIN_ON_MS        5000UL    // Minimum pompa ON (kecuali kondisi bahaya)
#define PUMP_MIN_OFF_MS       5000UL    // Minimum pompa OFF
#define MUTE_DURATION_MS      60000UL   // Lama mute buzzer
#define BTN_DEBOUNCE_MS       40UL      // Debounce tombol BOOT
#define TRIG_COUNT_REQUIRED   3         // 3 paket baru berturut-turut untuk aktivasi

// State Types
enum SystemStatus : uint8_t {
    STATUS_WARMUP  = 0,
    STATUS_NORMAL  = 1,
    STATUS_WARNING = 2,
    STATUS_ALARM   = 3
};

enum ControlMode : uint8_t {
    MODE_HYSTERESIS   = 0,
    MODE_PROPORTIONAL = 1
};

typedef struct {
    uint8_t  raw[64];
    uint16_t len;
    uint32_t rx_ms;
} RxPacketItem;

typedef struct {
    SystemStatus status;
    bool         degraded;
    ControlMode  mode;

    bool     n1_online;
    bool     n2_online;
    uint32_t n1_last_rx_ms;
    uint32_t n2_last_rx_ms;
    uint32_t n1_last_seq;
    uint32_t n2_last_seq;
    uint32_t n1_last_uptime;
    uint32_t n2_last_uptime;
    bool     mqtt_connected;

    float    temp_c;
    float    rh;
    uint8_t  pir;
    bool     temp_valid;
    bool     cooling_req;
    bool     temp_failsafe;

    uint16_t gas_raw;
    uint16_t gas_baseline;
    bool     gas_ready;
    bool     gas_error;
    bool     gas_warning;
    bool     gas_alarm;

    uint16_t soil_adc;
    bool     soil_valid;
    bool     floor_wet;

    uint16_t level_adc;
    bool     level_valid;
    bool     water_low;
    bool     level_interlock;

    uint8_t  fan_duty_pct;
    uint8_t  servo_deg;
    bool     pump_on;
    bool     buzzer_on;
    bool     muted;
    uint32_t mute_until_ms;
} SystemState;

#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #define WIFI_SSID       "NAMA_WIFI_DISINI"
  #define WIFI_PASSWORD   "PASSWORD_WIFI_DISINI"
  #define MQTT_HOST       "broker.hivemq.com"
  #define MQTT_PORT       1883
  #define MQTT_USER       ""
  #define MQTT_PASSWORD   ""
  #define MQTT_PREFIX     "hg3/serverroom/"
#endif

// Set ke 1 untuk Mode Uji injeksi serial (M3 / TC-03). WAJIB 0 saat demo!
#define TEST_MODE_SERIAL 0

// ============================================================================
// OBJEK GLOBAL & RTOS HANDLES
// ============================================================================
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);
Servo flapServo;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

QueueHandle_t q_rx;
SemaphoreHandle_t stateMutex;
SystemState g_state;

// ============================================================================
// CALLBACK ESP-NOW (Hanya cek panjang & salin ke q_rx, tanpa kontrol/LCD)
// ============================================================================
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len < (int)sizeof(PacketHeader) || len > 64) return;
    RxPacketItem item;
    memcpy(item.raw, data, len);
    item.len   = (uint16_t)len;
    item.rx_ms = millis();
    xQueueSend(q_rx, &item, 0);
}

// ============================================================================
// HELPER VALIDASI REBOOT & URUTAN PAKET
// ============================================================================
bool acceptPacketSeq(uint32_t seq, uint32_t uptime_ms, uint32_t &last_seq, uint32_t &last_uptime) {
    if (last_seq == 0 && last_uptime == 0) {
        last_seq = seq;
        last_uptime = uptime_ms;
        return true;
    }
    // Deteksi reboot sah: uptime < 30 s dan lebih kecil dari paket sah sebelumnya
    if (uptime_ms < 30000UL && uptime_ms < last_uptime) {
        last_seq = seq;
        last_uptime = uptime_ms;
        return true;
    }
    // Tolak paket duplikat atau seq mundur saat uptime besar
    if (seq <= last_seq) {
        return false;
    }
    last_seq = seq;
    last_uptime = uptime_ms;
    return true;
}

// ============================================================================
// TASK EVALUASI & FSM (Core 1, Prioritas 4, 100 ms + q_rx)
// ============================================================================
void TaskEvaluasi(void *pv) {
    RxPacketItem item;

    // Counter aktivasi (3 paket baru berturut-turut) & timer pulih 10 s
    uint8_t  gas_warn_cnt = 0, gas_alarm_cnt = 0, floor_wet_cnt = 0, water_ok_cnt = 0;
    uint8_t  dht_err_cnt = 0;
    uint32_t gas_clear_since = 0, floor_clear_since = 0, all_clear_since = 0;
    bool     hyst_cooling = false;

    for (;;) {
        bool got_n1 = false, got_n2 = false;
        Node1Packet p1;
        Node2Packet p2;

        // Tunggu paket baru maksimal 100 ms agar evaluasi tetap periodik
        if (xQueueReceive(q_rx, &item, pdMS_TO_TICKS(100)) == pdTRUE) {
            PacketHeader *hdr = (PacketHeader *)item.raw;
            if (hdr->version == PACKET_VERSION) {
                if (hdr->node_id == 1 && item.len == sizeof(Node1Packet)) {
                    memcpy(&p1, item.raw, sizeof(Node1Packet));
                    got_n1 = true;
                } else if (hdr->node_id == 2 && item.len == sizeof(Node2Packet)) {
                    memcpy(&p2, item.raw, sizeof(Node2Packet));
                    got_n2 = true;
                }
            }
        }

        // Mode uji injeksi serial (format: "TEST T,GAS,SOIL,LEVEL\n")
#if TEST_MODE_SERIAL
        if (Serial.available()) {
            String line = Serial.readStringUntil('\n');
            line.trim();
            if (line.startsWith("TEST ")) {
                float t = 27.0f;
                int g = 500, s = 3000, l = 2000;
                if (sscanf(line.c_str() + 5, "%f,%d,%d,%d", &t, &g, &s, &l) == 4) {
                    p1.header.version = PACKET_VERSION;
                    p1.header.node_id = 1;
                    p1.header.seq = g_state.n1_last_seq + 1;
                    p1.header.uptime_ms = millis();
                    p1.header.flags = 0;
                    p1.temp_c = t; p1.rh = 55.0f; p1.gas_raw = g; p1.gas_baseline = 400; p1.pir = 0;

                    p2.header.version = PACKET_VERSION;
                    p2.header.node_id = 2;
                    p2.header.seq = g_state.n2_last_seq + 1;
                    p2.header.uptime_ms = millis();
                    p2.header.flags = 0;
                    p2.soil_adc = s; p2.level_adc = l; p2.soil_n = 50; p2.level_n = 50;
                    got_n1 = got_n2 = true;
                    Serial.printf("[TEST] Injeksi T=%.1f Gas=%d Soil=%d Level=%d\n", t, g, s, l);
                }
            }
        }
#endif

        uint32_t now = millis();
        bool log_n1 = false, log_n2 = false;
        xSemaphoreTake(stateMutex, portMAX_DELAY);

        // --- Proses Node 1 ---
        if (got_n1 && acceptPacketSeq(p1.header.seq, p1.header.uptime_ms, g_state.n1_last_seq, g_state.n1_last_uptime)) {
            log_n1 = true;
            g_state.n1_online     = true;
            g_state.n1_last_rx_ms = now;
            g_state.pir           = p1.pir;
            g_state.gas_raw       = p1.gas_raw;
            g_state.gas_baseline  = p1.gas_baseline;

            // Cabang 1: Suhu
            if ((p1.header.flags & FLAG_DHT_ERROR) || isnan(p1.temp_c)) {
                if (dht_err_cnt < 10) dht_err_cnt++;
                if (dht_err_cnt >= 3) {
                    g_state.temp_valid    = false;
                    g_state.temp_failsafe = true;
                }
            } else {
                dht_err_cnt           = 0;
                g_state.temp_c        = p1.temp_c;
                g_state.rh            = p1.rh;
                g_state.temp_valid    = true;
                g_state.temp_failsafe = false;
            }

            // Cabang 2: Gas
            g_state.gas_ready = !(p1.header.flags & FLAG_GAS_WARMUP) && !(p1.header.flags & FLAG_GAS_ERROR);
            g_state.gas_error = (p1.header.flags & FLAG_GAS_ERROR) != 0;

            if (g_state.gas_ready) {
                // Cek ALARM langsung
                if (p1.gas_raw >= GAS_ALARM_ON) {
                    if (gas_alarm_cnt < TRIG_COUNT_REQUIRED) gas_alarm_cnt++;
                    gas_clear_since = 0;
                } else {
                    gas_alarm_cnt = 0;
                }
                if (gas_alarm_cnt >= TRIG_COUNT_REQUIRED) {
                    g_state.gas_alarm   = true;
                    g_state.gas_warning = true;
                }

                // Cek WARNING
                if (p1.gas_raw >= GAS_WARN_ON) {
                    if (gas_warn_cnt < TRIG_COUNT_REQUIRED) gas_warn_cnt++;
                    gas_clear_since = 0;
                } else {
                    gas_warn_cnt = 0;
                }
                if (gas_warn_cnt >= TRIG_COUNT_REQUIRED) {
                    g_state.gas_warning = true;
                }

                // Pemulihan gas (histeresis turun + tahan 10 s)
                if (g_state.gas_alarm && p1.gas_raw < GAS_ALARM_OFF) {
                    if (gas_clear_since == 0) gas_clear_since = now;
                    if (now - gas_clear_since >= RECOVERY_HOLD_MS) {
                        g_state.gas_alarm = false;
                        gas_clear_since = 0;
                    }
                } else if (!g_state.gas_alarm && g_state.gas_warning && p1.gas_raw < GAS_WARN_OFF) {
                    if (gas_clear_since == 0) gas_clear_since = now;
                    if (now - gas_clear_since >= RECOVERY_HOLD_MS) {
                        g_state.gas_warning = false;
                        gas_clear_since = 0;
                    }
                }
            }
        }

        // --- Proses Node 2 ---
        if (got_n2 && acceptPacketSeq(p2.header.seq, p2.header.uptime_ms, g_state.n2_last_seq, g_state.n2_last_uptime)) {
            log_n2 = true;
            g_state.n2_online     = true;
            g_state.n2_last_rx_ms = now;

            // Cabang 3: Lantai (HW-390, makin basah -> ADC makin turun)
            if (p2.header.flags & FLAG_SOIL_INVALID) {
                g_state.soil_valid = false;
            } else {
                g_state.soil_valid = true;
                g_state.soil_adc   = p2.soil_adc;
                if (p2.soil_adc <= SOIL_WET_THRESH) {
                    if (floor_wet_cnt < TRIG_COUNT_REQUIRED) floor_wet_cnt++;
                    floor_clear_since = 0;
                    if (floor_wet_cnt >= TRIG_COUNT_REQUIRED) g_state.floor_wet = true;
                } else {
                    floor_wet_cnt = 0;
                    if (g_state.floor_wet && p2.soil_adc >= SOIL_DRY_THRESH) {
                        if (floor_clear_since == 0) floor_clear_since = now;
                        if (now - floor_clear_since >= RECOVERY_HOLD_MS) {
                            g_state.floor_wet = false;
                        }
                    }
                }
            }

            // Cabang 4: Level Air (ARD2-3025, makin rendah -> ADC makin turun)
            if (p2.header.flags & FLAG_LEVEL_INVALID) {
                g_state.level_valid     = false;
                g_state.level_interlock = true; // Cegah dry-run
                water_ok_cnt            = 0;
            } else {
                g_state.level_valid = true;
                g_state.level_adc   = p2.level_adc;
                if (p2.level_adc <= WATER_LOW_THRESH) {
                    // Air rendah -> langsung interlock tanpa tunggu 3 paket
                    g_state.water_low       = true;
                    g_state.level_interlock = true;
                    water_ok_cnt            = 0;
                } else if (p2.level_adc >= WATER_RECOVER_THRESH) {
                    if (water_ok_cnt < TRIG_COUNT_REQUIRED) water_ok_cnt++;
                    if (water_ok_cnt >= TRIG_COUNT_REQUIRED) {
                        g_state.water_low       = false;
                        g_state.level_interlock = false;
                    }
                }
            }
        }

        // --- Hitung Permintaan Pendinginan (Suhu / Fail-safe) ---
        if (!g_state.n1_online || g_state.temp_failsafe || !g_state.temp_valid) {
            g_state.fan_duty_pct = 100;
            g_state.servo_deg    = 90;
            g_state.cooling_req  = true;
        } else if (g_state.mode == MODE_HYSTERESIS) {
            if (g_state.temp_c >= TEMP_HYST_ON)       hyst_cooling = true;
            else if (g_state.temp_c <= TEMP_HYST_OFF) hyst_cooling = false;
            g_state.cooling_req  = hyst_cooling;
            g_state.fan_duty_pct = hyst_cooling ? 100 : 0;
            g_state.servo_deg    = hyst_cooling ? 90  : 0;
        } else {
            // Mode Proporsional
            if (g_state.temp_c <= TEMP_PROP_SET) {
                g_state.cooling_req  = false;
                g_state.fan_duty_pct = 0;
                g_state.servo_deg    = 0;
            } else {
                float pct = 100.0f * (g_state.temp_c - TEMP_PROP_SET) / (TEMP_PROP_FULL - TEMP_PROP_SET);
                if (pct > 100.0f) pct = 100.0f;
                if (pct > 0.0f && pct < FAN_MIN_PWM_PCT) pct = FAN_MIN_PWM_PCT;
                g_state.cooling_req  = true;
                g_state.fan_duty_pct = (uint8_t)pct;
                g_state.servo_deg    = (uint8_t)(pct * 0.9f);
            }
        }

        // --- Gabungkan Status Keseluruhan & DEGRADED ---
        bool any_warning = g_state.gas_warning || g_state.gas_error || g_state.floor_wet ||
                           g_state.water_low || !g_state.n1_online || !g_state.n2_online ||
                           g_state.temp_failsafe || !g_state.soil_valid || !g_state.level_valid;
        g_state.degraded = !g_state.n1_online || !g_state.n2_online ||
                           !g_state.temp_valid || g_state.gas_error ||
                           !g_state.soil_valid || !g_state.level_valid;

        if (g_state.gas_alarm) {
            g_state.status = STATUS_ALARM;
            all_clear_since = 0;
        } else if (any_warning) {
            g_state.status = STATUS_WARNING;
            all_clear_since = 0;
        } else if (!g_state.n1_online || !g_state.n2_online || !g_state.gas_ready) {
            g_state.status = STATUS_WARMUP;
        } else {
            if (g_state.status == STATUS_WARNING || g_state.status == STATUS_ALARM) {
                if (all_clear_since == 0) all_clear_since = now;
                if (now - all_clear_since >= RECOVERY_HOLD_MS) {
                    g_state.status = STATUS_NORMAL;
                    all_clear_since = 0;
                }
            } else {
                g_state.status = STATUS_NORMAL;
            }
        }

        xSemaphoreGive(stateMutex);

        if (log_n1) {
            Serial.printf("[RX N1] seq=%lu | T=%.1f C | RH=%.1f %% | Gas=%u (base=%u) | PIR=%u | flags=0x%02X\n",
                          p1.header.seq, p1.temp_c, p1.rh, p1.gas_raw, p1.gas_baseline, p1.pir, p1.header.flags);
        }
        if (log_n2) {
            Serial.printf("[RX N2] seq=%lu | Soil=%u (n=%u) | Level=%u (n=%u) | flags=0x%02X\n",
                          p2.header.seq, p2.soil_adc, p2.soil_n, p2.level_adc, p2.level_n, p2.header.flags);
        }
    }
}

// ============================================================================
// TASK HEALTH (Core 1, Prioritas 3, 100 ms)
// ============================================================================
void TaskHealth(void *pv) {
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(100));
        uint32_t now = millis();
        xSemaphoreTake(stateMutex, portMAX_DELAY);

        if (g_state.n1_online && (now - g_state.n1_last_rx_ms >= NODE_TIMEOUT_MS)) {
            g_state.n1_online     = false;
            g_state.temp_failsafe = true;
            g_state.degraded      = true;
            if (g_state.status < STATUS_WARNING) g_state.status = STATUS_WARNING;
        }
        if (g_state.n2_online && (now - g_state.n2_last_rx_ms >= NODE_TIMEOUT_MS)) {
            g_state.n2_online       = false;
            g_state.level_interlock = true; // Cegah pompa dry-run
            g_state.degraded        = true;
            if (g_state.status < STATUS_WARNING) g_state.status = STATUS_WARNING;
        }

        xSemaphoreGive(stateMutex);
    }
}

// Helper Relay 5V Active-LOW pada ESP32 3.3V:
// ON  = OUTPUT LOW (tarik ke GND)
// OFF = INPUT / High-Z (putus arus agar 5V-3.3V tidak bikin relay nyangkut ON)
inline void setRelayActiveLow(uint8_t pin, bool on) {
    if (on) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    } else {
        pinMode(pin, INPUT);
    }
}

// ============================================================================
// TASK AKTUATOR (Core 1, Prioritas 4, 100 ms) - Hanya task ini menulis pin!
// ============================================================================
void TaskAktuator(void *pv) {
    TickType_t lastWake = xTaskGetTickCount();
    uint32_t pump_last_change_ms = 0;
    bool     pump_state = false;
    uint32_t btn_down_ms = 0;
    bool     btn_was_down = false;

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(100));
        uint32_t now = millis();

        // Baca tombol BOOT (GPIO0) untuk mute singkat (< 1 s)
        bool btn_down = (digitalRead(PIN_MAIN_BOOT_BTN) == LOW);
        if (btn_down && !btn_was_down) {
            btn_down_ms = now;
        } else if (!btn_down && btn_was_down) {
            uint32_t dur = now - btn_down_ms;
            if (dur >= BTN_DEBOUNCE_MS && dur < 1000) {
                xSemaphoreTake(stateMutex, portMAX_DELAY);
                g_state.muted = !g_state.muted;
                g_state.mute_until_ms = now + MUTE_DURATION_MS;
                xSemaphoreGive(stateMutex);
            }
        }
        btn_was_down = btn_down;

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        uint8_t fan_pct  = g_state.fan_duty_pct;
        uint8_t srv_deg  = g_state.servo_deg;
        bool cool_req    = g_state.cooling_req;
        bool interlock   = g_state.level_interlock || !g_state.n2_online || !g_state.level_valid;
        bool want_buzzer = g_state.gas_alarm;
        if (g_state.muted && (int32_t)(now - g_state.mute_until_ms) >= 0) {
            g_state.muted = false;
        }
        bool is_muted = g_state.muted;
        xSemaphoreGive(stateMutex);

        // 1. Terapkan Fan & Servo
#if USE_RELAY_ACTIVE_LOW
        setRelayActiveLow(PIN_MAIN_FAN_PWM, (fan_pct > 0));
#else
        ledcWrite(PIN_MAIN_FAN_PWM, map(fan_pct, 0, 100, 0, 255));
#endif
        flapServo.write(srv_deg);

        // 2. Terapkan Interlock Pompa (4 syarat wajib ON; bahaya langsung OFF)
        if (interlock) {
            if (pump_state) {
                pump_state = false;
                pump_last_change_ms = now;
            }
        } else if (cool_req && !pump_state && (now - pump_last_change_ms >= PUMP_MIN_OFF_MS)) {
            pump_state = true;
            pump_last_change_ms = now;
        } else if (!cool_req && pump_state && (now - pump_last_change_ms >= PUMP_MIN_ON_MS)) {
            pump_state = false;
            pump_last_change_ms = now;
        }
#if USE_RELAY_ACTIVE_LOW
        setRelayActiveLow(PIN_MAIN_PUMP, pump_state);
#else
        digitalWrite(PIN_MAIN_PUMP, pump_state ? HIGH : LOW);
#endif

        // 3. Terapkan Buzzer
        bool buz = want_buzzer && !is_muted;
        digitalWrite(PIN_MAIN_BUZZER, buz ? HIGH : LOW);

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        g_state.pump_on   = pump_state;
        g_state.buzzer_on = buz;
        xSemaphoreGive(stateMutex);
    }
}

// ============================================================================
// HELPER FORMAT TAMPILAN LCD 16x2
// ============================================================================
// Fungsi lama (disimpan untuk nanti bila ingin kembali ke tampilan prioritas penuh)
void formatLcdLegacy(const SystemState &s, uint8_t page, char *l1, char *l2) {
    if (s.gas_alarm) {
        snprintf(l1, 17, "ALARM GAS!      ");
        snprintf(l2, 17, s.muted ? "MUTE (ALARM ON) " : "Buzzer ON       ");
    } else if (s.gas_warning) {
        snprintf(l1, 17, "GAS WARNING     ");
        snprintf(l2, 17, "ADC:%4u        ", s.gas_raw);
    } else if (s.water_low) {
        snprintf(l1, 17, "AIR RENDAH      ");
        snprintf(l2, 17, "Pompa OFF       ");
    } else if (!s.n2_online) {
        snprintf(l1, 17, "N2 OFFLINE      ");
        snprintf(l2, 17, "Pompa OFF       ");
    } else if (!s.n1_online) {
        snprintf(l1, 17, "N1 OFFLINE      ");
        snprintf(l2, 17, "Fan ON          ");
    } else if (!s.gas_ready) {
        snprintf(l1, 17, "WARMUP          ");
        snprintf(l2, 17, "GAS BELUM SIAP  ");
    } else if (s.floor_wet) {
        snprintf(l1, 17, "LANTAI LEMBAP   ");
        snprintf(l2, 17, "WARNING         ");
    } else {
        if (page == 0) {
            snprintf(l1, 17, "T:%4.1fC RH:%2.0f%% ", s.temp_c, s.rh);
            snprintf(l2, 17, "Gas:OK PIR:%u    ", s.pir);
        } else if (page == 1) {
            snprintf(l1, 17, "Lantai:KERING   ");
            snprintf(l2, 17, "Air:OK Pompa:%s", s.pump_on ? "ON " : "OFF");
        } else {
            snprintf(l1, 17, "Mode:%s MQTT:%s",
                     s.mode == MODE_HYSTERESIS ? "HIS" : "PRO",
                     s.mqtt_connected ? "OK " : "NO ");
            snprintf(l2, 17, "                ");
        }
    }
}

// Fungsi baru (Opsi 2): Baris 1 selalu tampilkan N1, N2 & State; Baris 2 penyebab/data
void formatLcdStatusBar(const SystemState &s, uint8_t page, char *l1, char *l2) {
    const char *stStr = "WARM";
    if (s.status == STATUS_NORMAL)       stStr = "NORM";
    else if (s.status == STATUS_WARNING) stStr = "WARN";
    else if (s.status == STATUS_ALARM)   stStr = "ALRM";

    snprintf(l1, 17, "N1:%s N2:%s %s",
             s.n1_online ? "ON" : "OF",
             s.n2_online ? "ON" : "OF",
             stStr);

    if (s.gas_alarm) {
        snprintf(l2, 17, s.muted ? "GAS ALARM! MUTE " : "GAS ALARM! BUZ:1");
    } else if (!s.n1_online && !s.n2_online) {
        snprintf(l2, 17, "N1&N2 OFFLINE   ");
    } else if (!s.n1_online) {
        snprintf(l2, 17, "N1 OFFLINE F:ON ");
    } else if (!s.n2_online) {
        snprintf(l2, 17, "N2 OFFLINE P:OFF");
    } else if (s.water_low) {
        snprintf(l2, 17, "AIR RENDAH P:OFF");
    } else if (s.gas_warning) {
        snprintf(l2, 17, "GAS WARN G:%4u ", s.gas_raw);
    } else if (s.floor_wet) {
        snprintf(l2, 17, "LANTAI LEMBAP   ");
    } else if (s.degraded) {
        snprintf(l2, 17, "SENSOR ERR (DEG)");
    } else if (!s.gas_ready) {
        snprintf(l2, 17, "GAS BELUM SIAP  ");
    } else {
        if (page == 0) {
            snprintf(l2, 17, "T:%4.1fC RH:%2.0f P%u", s.temp_c, s.rh, s.pir);
        } else if (page == 1) {
            snprintf(l2, 17, "S:%4u L:%4u   ", s.soil_adc, s.level_adc);
        } else {
            snprintf(l2, 17, "G:%4u F:%u P%u M%u",
                     s.gas_raw, s.fan_duty_pct > 0 ? 1 : 0,
                     s.pump_on ? 1 : 0, s.mqtt_connected ? 1 : 0);
        }
    }
}

// ============================================================================
// TASK DISPLAY LCD 16x2 (Core 1, Prioritas 2, 500 ms)
// ============================================================================
void TaskDisplay(void *pv) {
    TickType_t lastWake = xTaskGetTickCount();
    uint8_t page = 0;
    uint32_t last_page_ms = 0;

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(500));
        uint32_t now = millis();
        bool do_serial_summary = false;
        if (now - last_page_ms >= 2000UL) {
            page = (page + 1) % 3;
            last_page_ms = now;
            do_serial_summary = true;
        }

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        SystemState s = g_state;
        xSemaphoreGive(stateMutex);

        char l1[17], l2[17];
        // Pakai formatLcdStatusBar (Opsi 2); ganti ke formatLcdLegacy() jika ingin kembali
        formatLcdStatusBar(s, page, l1, l2);

        lcd.setCursor(0, 0);
        lcd.print(l1);
        lcd.setCursor(0, 1);
        lcd.print(l2);

        // Ringkasan debug lengkap ke Serial Monitor tiap 2 detik
        if (do_serial_summary) {
            const char *stName = "WARMUP";
            if (s.status == STATUS_NORMAL)       stName = "NORMAL";
            else if (s.status == STATUS_WARNING) stName = "WARNING";
            else if (s.status == STATUS_ALARM)   stName = "ALARM";

            Serial.println("================ [STATUS NODE UTAMA] ================");
            Serial.printf("LCD L1 : [%s]\n", l1);
            Serial.printf("LCD L2 : [%s]\n", l2);
            Serial.printf("State  : %s | Degraded=%s | Mode=%s | WiFi=%s (ch=%d) | MQTT=%s\n",
                          stName, s.degraded ? "YES" : "NO",
                          s.mode == MODE_HYSTERESIS ? "HIS" : "PRO",
                          WiFi.status() == WL_CONNECTED ? "OK" : "NO", WiFi.channel(),
                          s.mqtt_connected ? "OK" : "NO");
            Serial.printf("Node 1 : %s | T=%.1fC RH=%.0f%% (valid=%u,fs=%u) | Gas=%u (rdy=%u,warn=%u,alrm=%u) | PIR=%u\n",
                          s.n1_online ? "ONLINE " : "OFFLINE",
                          s.temp_c, s.rh, s.temp_valid, s.temp_failsafe,
                          s.gas_raw, s.gas_ready, s.gas_warning, s.gas_alarm, s.pir);
            Serial.printf("Node 2 : %s | Soil=%u (valid=%u,wet=%u) | Level=%u (valid=%u,low=%u,lock=%u)\n",
                          s.n2_online ? "ONLINE " : "OFFLINE",
                          s.soil_adc, s.soil_valid, s.floor_wet,
                          s.level_adc, s.level_valid, s.water_low, s.level_interlock);
            Serial.printf("Aktuat : Fan=%u%% | Servo=%udeg | Pump=%s | Buzzer=%s (mute=%u)\n",
                          s.fan_duty_pct, s.servo_deg,
                          s.pump_on ? "ON" : "OFF",
                          s.buzzer_on ? "ON" : "OFF", s.muted);
            Serial.println("=====================================================");
        }
    }
}

// ============================================================================
// TASK MQTT & WIFI (Core 0, Prioritas 2, 1 s)
// ============================================================================
void mqttCallback(char *topic, byte *payload, unsigned int length) {
    String msg;
    for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
    msg.trim();

    if (String(topic) == String(MQTT_PREFIX) + "cmd/mode") {
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        if (msg == "hysteresis")        g_state.mode = MODE_HYSTERESIS;
        else if (msg == "proportional") g_state.mode = MODE_PROPORTIONAL;
        xSemaphoreGive(stateMutex);
    }
}

void TaskMqtt(void *pv) {
    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setBufferSize(512);
    mqtt.setCallback(mqttCallback);

    uint32_t backoff_ms = 1000;
    uint32_t last_try_ms = 0;
    uint32_t last_pub_ms = 0;

    for (;;) {
        uint32_t now = millis();

        if (WiFi.status() != WL_CONNECTED) {
            xSemaphoreTake(stateMutex, portMAX_DELAY);
            g_state.mqtt_connected = false;
            xSemaphoreGive(stateMutex);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!mqtt.connected()) {
            xSemaphoreTake(stateMutex, portMAX_DELAY);
            g_state.mqtt_connected = false;
            xSemaphoreGive(stateMutex);

            if (now - last_try_ms >= backoff_ms) {
                last_try_ms = now;
                String lwtTopic = String(MQTT_PREFIX) + "system/online";
                if (mqtt.connect("HG3_MainNode", MQTT_USER, MQTT_PASSWORD, lwtTopic.c_str(), 1, true, "offline")) {
                    mqtt.publish(lwtTopic.c_str(), "online", true);
                    mqtt.subscribe((String(MQTT_PREFIX) + "cmd/mode").c_str(), 1);
                    backoff_ms = 1000;
                } else {
                    backoff_ms = min((uint32_t)30000, backoff_ms * 2);
                }
            }
        } else {
            mqtt.loop();
            xSemaphoreTake(stateMutex, portMAX_DELAY);
            g_state.mqtt_connected = true;
            SystemState s = g_state;
            xSemaphoreGive(stateMutex);

            if (now - last_pub_ms >= 1000UL) {
                last_pub_ms = now;
                char buf[256];
                snprintf(buf, sizeof(buf),
                         "{\"temp_c\":%.1f,\"rh\":%.0f,\"gas_raw\":%u,\"pir\":%u,\"n1_on\":%s}",
                         s.temp_c, s.rh, s.gas_raw, s.pir, s.n1_online ? "true" : "false");
                mqtt.publish((String(MQTT_PREFIX) + "node1/telemetry").c_str(), buf);

                snprintf(buf, sizeof(buf),
                         "{\"soil_adc\":%u,\"level_adc\":%u,\"n2_on\":%s}",
                         s.soil_adc, s.level_adc, s.n2_online ? "true" : "false");
                mqtt.publish((String(MQTT_PREFIX) + "node2/telemetry").c_str(), buf);

                snprintf(buf, sizeof(buf),
                         "{\"fan\":%u,\"servo\":%u,\"pump\":%s,\"buzzer\":%s,\"mode\":\"%s\"}",
                         s.fan_duty_pct, s.servo_deg, s.pump_on ? "true" : "false",
                         s.buzzer_on ? "true" : "false",
                         s.mode == MODE_HYSTERESIS ? "hysteresis" : "proportional");
                mqtt.publish((String(MQTT_PREFIX) + "actuator/state").c_str(), buf);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);

    // Output aman saat boot (SC-01): Pompa OFF, Buzzer OFF, Fan ON, Servo buka
    pinMode(PIN_MAIN_BUZZER, OUTPUT);
    digitalWrite(PIN_MAIN_BUZZER, LOW);
    pinMode(PIN_MAIN_BOOT_BTN, INPUT_PULLUP);

#if USE_RELAY_ACTIVE_LOW
    setRelayActiveLow(PIN_MAIN_PUMP, false);    // Pompa OFF saat boot
    setRelayActiveLow(PIN_MAIN_FAN_PWM, true);  // Fan ON aman saat boot
#else
    pinMode(PIN_MAIN_PUMP, OUTPUT);
    digitalWrite(PIN_MAIN_PUMP, LOW);           // MOSFET: LOW = Pompa OFF
    ledcAttach(PIN_MAIN_FAN_PWM, 25000, 8);
    ledcWrite(PIN_MAIN_FAN_PWM, 255);           // MOSFET: Fan ON aman saat boot
#endif

    flapServo.attach(PIN_MAIN_SERVO);
    flapServo.write(90);              // Flap terbuka aman saat boot

    Wire.begin(PIN_MAIN_SDA, PIN_MAIN_SCL);
    lcd.init();
    lcd.backlight();

    // State awal
    memset(&g_state, 0, sizeof(g_state));
    g_state.status          = STATUS_WARMUP;
    g_state.mode            = MODE_HYSTERESIS;
    g_state.level_interlock = true; // Interlock aktif sampai data level sah
    g_state.fan_duty_pct    = 100;
    g_state.servo_deg       = 90;

    // WiFi + ESP-NOW pada channel yang sama
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.print("[UTAMA] MAC Address: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[UTAMA] Gagal init ESP-NOW!");
        return;
    }
    esp_now_register_recv_cb(OnDataRecv);

    q_rx       = xQueueCreate(10, sizeof(RxPacketItem));
    stateMutex = xSemaphoreCreateMutex();

    xTaskCreatePinnedToCore(TaskEvaluasi, "Eval",     4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(TaskAktuator, "Aktuator", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(TaskHealth,   "Health",   2048, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(TaskDisplay,  "Display",  4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(TaskMqtt,     "MQTT",     4096, NULL, 2, NULL, 0);
}

void loop() {
    vTaskDelete(NULL);
}
