#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "common.h"
#include "config.h"

QueueHandle_t q_tx;
QueueHandle_t q_mon;
volatile bool tx_done = false;
volatile bool tx_ok   = false;

typedef struct {
    uint32_t seq;
    uint16_t soil_adc;
    uint16_t level_adc;
    uint16_t n_samples;
    uint16_t flags;
} MonitorLog;

void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
    tx_ok   = (status == ESP_NOW_SEND_SUCCESS);
    tx_done = true;
}

// ============================================================================
// TASK SAMPLING (Core 1, 20 ms -> rata-rata tiap 1 detik)
// ============================================================================
void TaskSampling(void *pv) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);

    uint32_t seq = 0;
    uint32_t soil_sum = 0;
    uint32_t level_sum = 0;
    uint16_t soil_n = 0;
    uint16_t level_n = 0;
    uint32_t window_start = millis();

    for (;;) {
        vTaskDelayUntil(&lastWake, period);

        // 1. Baca HW-390 (ADC1)
        uint16_t soil_val = analogRead(PIN_N2_SOIL_AO);
        if (soil_val <= 4095) {
            soil_sum += soil_val;
            soil_n++;
        }

        // 2. Baca Water Level ARD2-3025 dengan kendali daya GPIO25
        digitalWrite(PIN_N2_LEVEL_PWR, HIGH);
        vTaskDelay(pdMS_TO_TICKS(WATER_STABILIZE_MS));
        uint16_t lvl_val = analogRead(PIN_N2_LEVEL_S);
        digitalWrite(PIN_N2_LEVEL_PWR, LOW);

        if (lvl_val <= 4095) {
            level_sum += lvl_val;
            level_n++;
        }

        // 3. Setiap 1 detik, hitung rata-rata & kirim ke Queue TX
        uint32_t now = millis();
        if (now - window_start >= 1000UL) {
            uint16_t flags = 0;
            if (soil_n == 0)  flags |= FLAG_SOIL_INVALID;
            if (level_n == 0) flags |= FLAG_LEVEL_INVALID;
            if (soil_n < 40 || level_n < 40) flags |= FLAG_SAMPLING_PARTIAL;

            Node2Packet pkt;
            pkt.header.version   = PACKET_VERSION;
            pkt.header.node_id   = 2;
            pkt.header.seq       = ++seq;
            pkt.header.uptime_ms = now;
            pkt.header.flags     = flags;
            pkt.soil_adc         = (soil_n > 0) ? (uint16_t)(soil_sum / soil_n) : 0;
            pkt.level_adc        = (level_n > 0) ? (uint16_t)(level_sum / level_n) : 0;
            pkt.soil_n           = soil_n;
            pkt.level_n          = level_n;

            xQueueOverwrite(q_tx, &pkt);

            MonitorLog logMsg = {seq, pkt.soil_adc, pkt.level_adc, level_n, flags};
            xQueueSend(q_mon, &logMsg, 0);

            soil_sum = 0;
            level_sum = 0;
            soil_n = 0;
            level_n = 0;
            window_start = now;
        }
    }
}

// ============================================================================
// TASK TX ESP-NOW (Core 0)
// ============================================================================
void TaskTx(void *pv) {
    Node2Packet pkt;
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
// TASK MONITOR SERIAL (Core 1, prioritas rendah)
// ============================================================================
void TaskMonitor(void *pv) {
    MonitorLog logMsg;
    for (;;) {
        if (xQueueReceive(q_mon, &logMsg, portMAX_DELAY) == pdTRUE) {
            Serial.printf("[N2] seq=%lu soil_adc=%u level_adc=%u n=%u flags=0x%02X\n",
                          logMsg.seq, logMsg.soil_adc, logMsg.level_adc, logMsg.n_samples, logMsg.flags);
        }
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_N2_LEVEL_PWR, OUTPUT);
    digitalWrite(PIN_N2_LEVEL_PWR, LOW);
    analogReadResolution(12);

    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.print("[N2] MAC Address: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[N2] Gagal init ESP-NOW!");
        return;
    }
    esp_now_register_send_cb(OnDataSent);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, MAC_NODE_UTAMA, 6);
    peer.channel = WIFI_CHANNEL;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    q_tx  = xQueueCreate(1, sizeof(Node2Packet));
    q_mon = xQueueCreate(5, sizeof(MonitorLog));

    xTaskCreatePinnedToCore(TaskSampling, "N2_Sample", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(TaskTx,       "N2_Tx",     4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(TaskMonitor,  "N2_Mon",    2048, NULL, 1, NULL, 1);
}

void loop() {
    vTaskDelete(NULL);
}
