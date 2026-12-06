#pragma once
#include <stdint.h>
#include <stdbool.h>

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
    // Status keseluruhan & penanda
    SystemStatus status;
    bool         degraded;
    ControlMode  mode;

    // Koneksi & kesegaran node
    bool     n1_online;
    bool     n2_online;
    uint32_t n1_last_rx_ms;
    uint32_t n2_last_rx_ms;
    uint32_t n1_last_seq;
    uint32_t n2_last_seq;
    uint32_t n1_last_uptime;
    uint32_t n2_last_uptime;
    bool     mqtt_connected;

    // Data & status cabang 1: Suhu & Udara (Node 1)
    float    temp_c;
    float    rh;
    uint8_t  pir;
    bool     temp_valid;
    bool     cooling_req;
    bool     temp_failsafe;

    // Data & status cabang 2: Gas (Node 1)
    uint16_t gas_raw;
    uint16_t gas_baseline;
    bool     gas_ready;
    bool     gas_error;
    bool     gas_warning;
    bool     gas_alarm;

    // Data & status cabang 3: Lantai (Node 2)
    uint16_t soil_adc;
    bool     soil_valid;
    bool     floor_wet;

    // Data & status cabang 4: Reservoir & Pompa (Node 2)
    uint16_t level_adc;
    bool     level_valid;
    bool     water_low;
    bool     level_interlock; // true = pompa dilarang ON

    // Output aktuator terkini
    uint8_t  fan_duty_pct;    // 0..100
    uint8_t  servo_deg;       // 0..90
    bool     pump_on;
    bool     buzzer_on;
    bool     muted;
    uint32_t mute_until_ms;
} SystemState;
