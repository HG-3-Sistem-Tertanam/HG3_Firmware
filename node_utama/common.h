#pragma once
#include <stdint.h>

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
