#pragma once

// Salin file ini menjadi `secrets.h` di folder `node_utama/`
// JANGAN pernah commit `secrets.h` ke Git!

#define WIFI_SSID       "NAMA_WIFI_DISINI"
#define WIFI_PASSWORD   "PASSWORD_WIFI_DISINI"

#define MQTT_HOST       "broker.hivemq.com"
#define MQTT_PORT       1883
#define MQTT_USER       ""
#define MQTT_PASSWORD   ""
#define MQTT_PREFIX     "hg3/serverroom/"