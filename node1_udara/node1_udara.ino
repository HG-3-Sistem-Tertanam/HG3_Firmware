#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <DHT.h>

// ============================================================================
// KONFIGURASI NODE 1 (Gabungan common.h + config.h)
// ============================================================================
#define PACKET_VERSION 1

// Bitmask untuk field `flags` (uint16_t)
#define FLAG_DHT_ERROR        (1 << 0)  // Bit 0: DHT22 NaN atau di luar rentang
#define FLAG_GAS_WARMUP       (1 << 1)  // Bit 1: Gas atau baseline belum siap
#define FLAG_GAS_ERROR        (1 << 2)  // Bit 2: Gas tidak sah / timeout warmup
#define FLAG_SOIL_INVALID     (1 << 3)  // Bit 3: Sampel HW-390 tidak sah
#define FLAG_LEVEL_INVALID    (1 << 4)  // Bit 4: Sampel water level tidak sah
#define FLAG_SAMPLING_PARTIAL (1 << 5)  // Bit 5: Jumlah sampel kurang dari target

// MAC Address ESP32 Node Utama (isi setelah cek WiFi.macAddress() di M1)
static const uint8_t MAC_NODE_UTAMA[6] = {0x88, 0x57, 0x21, 0x95, 0x2B, 0x48};
#define WIFI_CHANNEL          1         // Harus sama dengan Node Utama & WiFi

// Pin Mapping Node 1
#define PIN_N1_DHT            15         // DHT22 DATA (+ pull-up 10k ke 3V3 jika polos)
#define PIN_N1_GAS_AO         34        // MQ-2 AO (lewat pembagi tegangan 10k/20k)
#define PIN_N1_PIR            27        // PIR HC-SR501 OUT
#define PIN_N1_BOOT_BTN       0         // Tombol BOOT bawaan (tahan 3 s = kalibrasi baseline)

// Parameter Kalibrasi Gas MQ-2 (sesuaikan setelah uji M2)
#define GAS_BASE_MIN          10        // Batas bawah rata-rata udara bersih (disesuaikan dgn MQ-2 aktual)
#define GAS_BASE_MAX          1200      // Batas atas rata-rata udara bersih
#define GAS_BASE_SIGMA_MAX    50.0f     // Simpangan baku maks udara bersih
#define GAS_WARMUP_MS         120000UL  // 2 menit warm-up awal
#define GAS_WARMUP_TIMEOUT_MS 300000UL  // 5 menit batas gagal warm-up

// ============================================================================
// STRUKTUR PAKET ESP-NOW (Harus identik dengan Node Utama)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  node_id;    // 1 = Node Udara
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

struct GasBaselineData {
    uint16_t value;
    bool     valid;
};

// ============================================================================
// OBJEK GLOBAL & RTOS HANDLES
// ============================================================================
#define DHTTYPE DHT22
DHT dht(PIN_N1_DHT, DHTTYPE);
Preferences prefs;

QueueHandle_t q_tx;
volatile bool tx_done = false;
volatile bool tx_ok   = false;

// ============================================================================
// CALLBACK ESP-NOW
// ============================================================================
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
    tx_ok   = (status == ESP_NOW_SEND_SUCCESS);
    tx_done = true;
}

// ============================================================================
// HELPER BASELINE GAS (NVS)
// ============================================================================
struct GasBaselineData loadBaselineFromNVS() {
    GasBaselineData res = {0, false};
    prefs.begin("hg3_gas", true);
    uint16_t val = prefs.getUShort("base", 0);
    uint16_t chk = prefs.getUShort("chk", 0);
    prefs.end();

    if (val >= GAS_BASE_MIN && val <= GAS_BASE_MAX && chk == (val ^ 0xA55A)) {
        res.value = val;
        res.valid = true;
    }
    return res;
}

void saveBaselineToNVS(uint16_t val) {
    prefs.begin("hg3_gas", false);
    prefs.putUShort("base", val);
    prefs.putUShort("chk", val ^ 0xA55A);
    prefs.end();
}

// ============================================================================
// TASK SAMPLING (Core 1, 500 ms)
// ============================================================================
void TaskSample(void *pv) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(500);

    uint32_t seq = 0;
    uint8_t  dht_cycle = 0;
    float    last_temp = NAN;
    float    last_rh   = NAN;
    uint32_t last_dht_ok_ms = 0;
    bool     dht_ever_ok = false;

    GasBaselineData base = loadBaselineFromNVS();
    bool     gas_ready = false;
    bool     gas_error = false;
    bool     measuring_base = false;
    uint32_t base_sum = 0;
    uint64_t base_sq_sum = 0;
    uint16_t base_count = 0;
    uint32_t base_start_ms = 0;
    uint32_t cal_timeout_ref = 0;

    uint32_t btn_press_start = 0;
    bool     btn_active = false;

    for (;;) {
        vTaskDelayUntil(&lastWake, period);
        uint32_t now = millis();
        uint16_t flags = 0;

        // 1. Baca DHT22 setiap 4 siklus (2 detik)
        if (dht_cycle == 0) {
            float t = dht.readTemperature();
            float h = dht.readHumidity();
            if (!isnan(t) && !isnan(h) && t >= -40.0f && t <= 80.0f && h >= 0.0f && h <= 100.0f) {
                last_temp = t;
                last_rh   = h;
                last_dht_ok_ms = now;
                dht_ever_ok = true;
            } else {
                flags |= FLAG_DHT_ERROR;
            }
        }
        dht_cycle = (dht_cycle + 1) % 4;
        if (!dht_ever_ok || (now - last_dht_ok_ms > 6000)) {
            flags |= FLAG_DHT_ERROR;
        }

        // 2. Baca Gas MQ-2 & PIR
        uint16_t gas_raw = analogRead(PIN_N1_GAS_AO);
        uint8_t  pir     = digitalRead(PIN_N1_PIR) ? 1 : 0;

        // 3. Cek tombol BOOT (GPIO0) tahan 3 detik untuk kalibrasi ulang
        if (digitalRead(PIN_N1_BOOT_BTN) == LOW) {
            if (!btn_active) {
                btn_active = true;
                btn_press_start = now;
            } else if ((now - btn_press_start >= 3000) && (now >= GAS_WARMUP_MS) && !measuring_base) {
                Serial.println("[N1] BOOT ditahan 3s -> Mulai kalibrasi ulang baseline...");
                measuring_base = true;
                gas_ready = false;
                gas_error = false;
                base_sum = 0;
                base_sq_sum = 0;
                base_count = 0;
                base_start_ms = now;
                cal_timeout_ref = now;
                btn_press_start = now + 10000;
            }
        } else {
            btn_active = false;
        }

        // 4. Logika Warm-up & Baseline Gas (60 s)
        if (now < GAS_WARMUP_MS) {
            flags |= FLAG_GAS_WARMUP;
        } else if (!gas_ready && !gas_error) {
            if (now - cal_timeout_ref > GAS_WARMUP_TIMEOUT_MS) {
                gas_error = true;
                flags |= FLAG_GAS_ERROR;
                Serial.println("[N1] ERR-02: Timeout warm-up/baseline gas!");
            } else if (!measuring_base && base.valid) {
                gas_ready = true;
                Serial.printf("[N1] Baseline NVS dipakai: %u\n", base.value);
            } else {
                if (!measuring_base) {
                    measuring_base = true;
                    base_sum = 0;
                    base_sq_sum = 0;
                    base_count = 0;
                    base_start_ms = now;
                    Serial.println("[N1] Mengukur baseline gas 60 detik...");
                }
                base_sum += gas_raw;
                base_sq_sum += (uint64_t)gas_raw * gas_raw;
                base_count++;

                if (now - base_start_ms >= 60000UL && base_count > 0) {
                    float mean = (float)base_sum / base_count;
                    float var  = ((float)base_sq_sum / base_count) - (mean * mean);
                    float sd   = (var > 0) ? sqrtf(var) : 0.0f;

                    if (mean >= GAS_BASE_MIN && mean <= GAS_BASE_MAX && sd <= GAS_BASE_SIGMA_MAX) {
                        base.value = (uint16_t)(mean + 0.5f);
                        base.valid = true;
                        gas_ready  = true;
                        measuring_base = false;
                        saveBaselineToNVS(base.value);
                        Serial.printf("[N1] Baseline baru diterima & disimpan: %u (sd=%.2f)\n", base.value, sd);
                    } else {
                        Serial.printf("[N1] Baseline ditolak (mean=%.1f, sd=%.1f). Ulangi...\n", mean, sd);
                        base_sum = 0;
                        base_sq_sum = 0;
                        base_count = 0;
                        base_start_ms = now;
                    }
                }
                if (!gas_ready) flags |= FLAG_GAS_WARMUP;
            }
        } else if (gas_error) {
            flags |= FLAG_GAS_ERROR;
        }

        // 5. Bentuk paket dan kirim ke Queue TX (overwrite agar data selalu terbaru)
        Node1Packet pkt;
        pkt.header.version   = PACKET_VERSION;
        pkt.header.node_id   = 1;
        pkt.header.seq       = ++seq;
        pkt.header.uptime_ms = now;
        pkt.header.flags     = flags;
        pkt.temp_c           = last_temp;
        pkt.rh               = last_rh;
        pkt.gas_raw          = gas_raw;
        pkt.gas_baseline     = base.valid ? base.value : 0;
        pkt.pir              = pir;
        pkt.dht_age_ms       = dht_ever_ok ? (uint16_t)min((uint32_t)65535, now - last_dht_ok_ms) : 65535;

        Serial.printf("[N1] Suhu: %.1f C | RH: %.1f %% | Gas: %u | PIR: %u | Flags: 0x%02X\n",
                      last_temp, last_rh, gas_raw, pir, flags);

        xQueueOverwrite(q_tx, &pkt);
    }
}

// ============================================================================
// TASK TX ESP-NOW (Core 0)
// ============================================================================
void TaskTx(void *pv) {
    Node1Packet pkt;
    for (;;) {
        if (xQueueReceive(q_tx, &pkt, portMAX_DELAY) == pdTRUE) {
            for (int attempt = 0; attempt < 3; attempt++) {
                tx_done = false;
                esp_err_t res = esp_now_send(MAC_NODE_UTAMA, (uint8_t *)&pkt, sizeof(pkt));
                if (res == ESP_OK) {
                    uint32_t t0 = millis();
                    while (!tx_done && (millis() - t0 < 50)) {
                        vTaskDelay(pdMS_TO_TICKS(2));
                    }
                    if (tx_done && tx_ok) break;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
    }
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    pinMode(PIN_N1_PIR, INPUT);
    pinMode(PIN_N1_BOOT_BTN, INPUT_PULLUP);
    analogReadResolution(12);
    dht.begin();

    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.print("[N1] MAC Address: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[N1] Gagal init ESP-NOW!");
        return;
    }
    esp_now_register_send_cb(OnDataSent);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, MAC_NODE_UTAMA, 6);
    peer.channel = WIFI_CHANNEL;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    q_tx = xQueueCreate(1, sizeof(Node1Packet));

    xTaskCreatePinnedToCore(TaskSample, "N1_Sample", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(TaskTx,     "N1_Tx",     4096, NULL, 2, NULL, 0);
}

void loop() {
    vTaskDelete(NULL);
}
