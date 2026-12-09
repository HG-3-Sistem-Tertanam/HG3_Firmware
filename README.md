# Smart Server Room Monitor — Firmware Home Group 3 (SINAM 2026/2027)

Repositori ini berisi firmware untuk prototipe sistem pemantauan dan pendinginan ruang server mini menggunakan **3 node ESP32**, **FreeRTOS**, **ESP-NOW** (komunikasi lokal antarnode), dan **WiFi + MQTT** (pelaporan ke dashboard).

Kontrol lokal, aktuator, LCD, buzzer, dan interlock keselamatan **tetap berjalan** meskipun koneksi WiFi atau broker MQTT terputus.

**Anggota Kelompok:**
* **Hadyan Fachri** (`2306245030`) — Peran A: Node Sensor 1 & kalibrasi gas
* **Khansa Dinda Arya Putri** (`2406496063`) — Peran B: Node Sensor 2 & kalibrasi media lantai/reservoir
* **Humam Al Labib** (`2206081755`) — Peran C: Node Utama, aktuator, LCD & MQTT

---

## 1. Struktur Folder & Fungsi Setiap File

Setiap node memiliki folder sketch Arduino IDE masing-masing agar bisa di-*compile* dan di-*upload* secara terpisah ke 3 board ESP32.

```text
HG3_Firmware/
├── .gitignore
├── README.md
├── shared/
│   ├── common.h                  # Referensi master struct paket ESP-NOW & bitmask flags
│   └── config.h                  # Referensi master pin mapping, MAC/WiFi channel, & ambang kalibrasi
├── node1_udara/
│   └── node1_udara.ino           # Firmware tunggal Node 1 (DHT22, MQ-2, PIR, NVS baseline, ESP-NOW TX)
├── node2_lantai_air/
│   └── node2_lantai_air.ino      # Firmware tunggal Node 2 (HW-390, ARD2-3025, rata-rata 1s, ESP-NOW TX)
└── node_utama/
    ├── node_utama.ino            # Firmware tunggal Node Utama (ESP-NOW RX, FSM, Aktuator, LCD, MQTT)
    └── secrets.example.h         # Template kredensial WiFi & MQTT (salin ke secrets.h)
```

### Penjelasan Fungsi File
| File | Fungsi |
| :--- | :--- |
| `node1_udara/node1_udara.ino` | Firmware mandiri Node 1 (sudah menggabungkan `common.h` + `config.h`). Membaca MQ-2 & PIR tiap 500 ms, DHT22 tiap 2 s, mengelola *warm-up* & *baseline* gas di NVS (kalibrasi ulang via tahan `BOOT` 3 s), lalu mengirim paket ke Node Utama lewat ESP-NOW. |
| `node2_lantai_air/node2_lantai_air.ino` | Firmware mandiri Node 2 (sudah menggabungkan `common.h` + `config.h`). Membaca HW-390 dan water level ARD2-3025 (catu langsung `3V3`) tiap 20 ms, menghitung rata-rata 1 s, lalu mengirim paket lewat ESP-NOW. |
| `node_utama/node_utama.ino` | Firmware mandiri Node Utama (sudah menggabungkan `common.h` + `config.h` + `state_types.h`). Menerima paket ESP-NOW ke `q_rx`, mengevaluasi 4 cabang kondisi (`TaskEvaluasi`), cek timeout 10 s (`TaskHealth`), kendali aktuator Relay/MOSFET & interlock pompa (`TaskAktuator`), LCD 16×2 (`TaskDisplay`), dan MQTT (`TaskMqtt`). |
| `node_utama/secrets.example.h` | Template untuk membuat `secrets.h` (berisi `WIFI_SSID`, `WIFI_PASSWORD`, `MQTT_HOST`, dll.). File `secrets.h` otomatis diabaikan oleh `.gitignore`. |
| `shared/common.h` & `shared/config.h` | File referensi master kontrak paket & konfigurasi. Pastikan setiap perubahan `struct` atau `MAC_NODE_UTAMA` tetap identik di ketiga file `.ino`. |

---

## 2. Pin Mapping Lengkap (ESP32 WROOM-32)

> **Aturan Wajib Wiring:**
> 1. **Satukan semua GND** (ketiga ESP32, semua modul sensor, supply 5 V eksternal, dan supply 12 V).
> 2. **Jangan memasukkan sinyal 5 V langsung ke pin GPIO ESP32** (maksimal 3,3 V).
> 3. Semua sensor analog wajib memakai **ADC1 (`GPIO32–39`)** karena ADC2 tidak bisa dipakai bersamaan dengan WiFi/ESP-NOW.
> 4. **Tombol `BOOT` (`GPIO0`)** adalah *pin strapping*: jangan sambungkan kabel lain ke `GPIO0`, dan **jangan ditekan saat menyalakan ESP32 atau menekan `EN`**.

### Node Sensor 1 (Udara, Gas, PIR)
| Komponen | Pin Modul | GPIO ESP32 | Arah | Catatan Pemasangan |
| :--- | :--- | :---: | :--- | :--- |
| **DHT22** | `DATA` | `15` (`D15`) | Input | Catu `3V3` & `GND`. Pasang resistor pull-up `10 kΩ` ke `3V3` bila memakai sensor polos 4 pin (modul 3 pin umumnya sudah punya). |
| **Gas MQ-2** | `AO` | `34` | Analog (ADC1) | Heater dicatu `5 V (VIN)`. Output `AO` **wajib lewat pembagi tegangan `10 kΩ / 20 kΩ`** (atau `10 kΩ` + `10 kΩ` seri) agar tegangan ke `GPIO34` `≤ 3,3 V`. |
| **PIR HC-SR501** | `OUT` | `27` | Input | Catu `5 V`. Ukur tegangan `OUT` di M1 sebelum disambung (`≤ 3,3 V`). Setel trimpot `Time` & `Sens` minimum dulu. |
| **Tombol Kalibrasi** | `BOOT` | `0` | Input | Bawaan papan ESP32 (`INPUT_PULLUP`). Tahan **3 detik** (setelah warm-up) untuk ukur ulang baseline gas. |

### Node Sensor 2 (Lantai & Reservoir)
| Komponen | Pin Modul | GPIO ESP32 | Arah | Catatan Pemasangan |
| :--- | :--- | :---: | :--- | :--- |
| **HW-390 (Kapasitif)** | `AOUT` | `34` | Analog (ADC1) | Catu `3V3` & `GND`. Bagian sensor disisipkan pada spons tipis di titik lantai; konektor dijaga tetap kering. |
| **Water Level ARD2-3025** | `S` | `35` | Analog (ADC1) | Catu **langsung dari `3V3`** & `GND` (tanpa kendali daya `GPIO25`). Dipasang tegak di batas minimum aman inlet pompa. |

### Node Utama (Otak, Aktuator, LCD)
| Komponen | Pin Modul | GPIO ESP32 | Arah | Catatan Pemasangan |
| :--- | :--- | :---: | :--- | :--- |
| **LCD 16×2 I2C** | `SDA` / `SCL` | `21` / `22` | I2C | Catu `5 V` & `GND` (modul `PCF8574`, alamat default `0x27`). Pastikan tegangan pull-up `SDA`/`SCL` di sisi ESP32 `≤ 3,3 V`. |
| **Fan DC 5 V** | `IN` Relay *(atau Gate MOSFET)* | `26` | Output | Pakai Relay Active-LOW (`USE_RELAY_ACTIVE_LOW 1`, terminal **`COM`–`NO`**) + supply `5 V` eksternal terpisah. *(Jika pindah ke MOSFET PWM, set `USE_RELAY_ACTIVE_LOW 0`).* |
| **Pompa Diafragma 12 V** | `IN` Relay *(atau Gate MOSFET)* | `25` | Output ON/OFF | Pakai Relay Active-LOW (`USE_RELAY_ACTIVE_LOW 1`, terminal **`COM`–`NO`**) + supply `12 V` eksternal terpisah. |
| **Servo SG90** | Sinyal (oranye) | `18` | Output PWM | Catu `5 V` eksternal + kapasitor `470–1000 µF` di rel `5 V` dekat servo. |
| **Buzzer Piezo** | Basis NPN | `23` | Output | Lewat resistor `1 kΩ` ke basis transistor NPN, emitor ke GND, buzzer `+` ke `5 V`. |
| **Tombol Mute** | `BOOT` | `0` | Input | Bawaan papan ESP32 (`INPUT_PULLUP`). Tekan singkat `< 1 s` untuk membisukan buzzer (status tetap aktif). |

---

## 3. Arsitektur FreeRTOS, Alur Logika & MQTT

### Pembagian Core & Task
* **Core 0 (Jaringan):** `TaskTx` (Node 1 & 2), `OnDataRecv` callback ESP-NOW, dan `TaskMqtt` (Node Utama).
* **Core 1 (Kontrol & Sensor):** `TaskSample` / `TaskSampling`, `TaskEvaluasi` (100 ms + `q_rx`), `TaskHealth` (timeout 10 s), `TaskAktuator` (100 ms), dan `TaskDisplay` (500 ms).

### Logika Inti Node Utama
1. **Kontrol Suhu (2 Mode):**
   * **Histeresis (default):** Fan ON & Servo `90°` saat `T ≥ 30 °C`; OFF & `0°` saat `T ≤ 28 °C`.
   * **Proporsional:** `duty = clamp(12.5 × (T - 28), 0, 100)%` (minimum `30%` bila `> 0` agar fan tidak macet), sudut servo `0–90°` linear.
2. **Interlock Pompa (4 Syarat Wajib ON):**
   * Pompa hanya menyala jika: (1) ada permintaan pendinginan (`cooling_req`), (2) interlock level lepas, (3) Node 2 online dengan data level sah & segar, dan (4) minimum waktu OFF (`5 s`) terpenuhi.
   * Jika air rendah, level invalid, atau Node 2 offline -> **pompa langsung OFF seketika**.
3. **Anti-Flapping:**
   * Aktivasi `GAS WARNING`, `GAS ALARM`, dan `LANTAI LEMBAP` butuh **3 paket baru berturut-turut**.
   * Pemulihan turun status butuh kondisi aman bertahan **10 detik** dengan ambang pemulihan berbeda.
4. **Tampilan LCD 16×2 (`formatLcdStatusBar` aktif; `formatLcdLegacy` tersimpan):**
   * **Baris 1 (Tetap):** `N1:ON/OF N2:ON/OF <STATE>` (`WARM`, `NORM`, `WARN`, `ALRM`).
   * **Baris 2:** Menampilkan penyebab bahaya/warning tertinggi (`GAS ALARM!`, `N1/N2 OFFLINE`, `AIR RENDAH P:OFF`, `GAS WARN`, `LANTAI LEMBAP`, `SENSOR ERR`) atau 3 halaman data sensor & aktuator bergilir tiap 2 s saat `NORMAL`.

### Topik MQTT (`prefix: hg3/serverroom/`)
| Topik | Arah | Isi |
| :--- | :--- | :--- |
| `node1/telemetry` | Publish (1 s) | `temp_c`, `rh`, `gas_raw`, `pir`, `n1_on` |
| `node2/telemetry` | Publish (1 s) | `soil_adc`, `level_adc`, `n2_on` |
| `actuator/state` | Publish (1 s) | `fan`, `servo`, `pump`, `buzzer`, `mode` |
| `system/online` | Publish (LWT, retained) | `"online"` atau `"offline"` |
| `cmd/mode` | Subscribe | `"hysteresis"` atau `"proportional"` |

---

## 4. Panduan Instalasi & Cara Menjalankan

### A. Persiapan Arduino IDE & Library
1. Pastikan **ESP32 Board Package** (Espressif) sudah terinstal di Arduino IDE.
2. Instal library berikut lewat **Library Manager** (`Sketch -> Include Library -> Manage Libraries`):
   * **Node 1:** `DHT sensor library` (Adafruit) + `Adafruit Unified Sensor`
   * **Node Utama:** `LiquidCrystal I2C`, `ESP32Servo`, `PubSubClient`

### B. Langkah 1 — Konfigurasi Jaringan & MAC Address
1. **MAC Address Node Utama** sudah diisi di ketiga file `.ino`: **`88:57:21:95:2B:48`** (`{0x88, 0x57, 0x21, 0x95, 0x2B, 0x48}`).
2. Buat file `secrets.h` di dalam folder `node_utama/` dengan menyalin `secrets.example.h`, lalu isi `WIFI_SSID`, `WIFI_PASSWORD`, dan `MQTT_HOST` (broker publik termudah: `"broker.hivemq.com"`, port `1883`, `MQTT_USER ""`, `MQTT_PASSWORD ""`).
3. Pastikan **`WIFI_CHANNEL`** sama di ketiga file `.ino` (jika Node Utama konek ke router/hotspot, samakan dengan channel router tersebut).

### C. Langkah 2 — Kalibrasi Nilai Ambang Sensor (M2)
Angka ambang di bagian atas `node1_udara.ino` dan `node_utama.ino` masih nilai awal (*placeholder*). Setelah uji sensor fisik, perbarui konstanta berikut:
* **MQ-2:** `GAS_BASE_MIN`, `GAS_BASE_MAX`, `GAS_BASE_SIGMA_MAX`, `GAS_WARN_OFF`, `GAS_WARN_ON`, `GAS_ALARM_OFF`, `GAS_ALARM_ON`.
* **HW-390:** `SOIL_WET_THRESH`, `SOIL_DRY_THRESH`.
* **ARD2-3025:** `WATER_LOW_THRESH`, `WATER_RECOVER_THRESH`.

### D. Langkah 3 — Setting & Upload di Arduino IDE
Buka masing-masing file `.ino` (`node1_udara.ino`, `node2_lantai_air.ino`, `node_utama.ino`) lalu gunakan setting berikut di menu **Tools**:
* **Board:** `ESP32 Dev Module`
* **Flash Mode:** `DIO` *(hindari `QIO` agar tidak bootloop/simbol acak)*
* **Upload Speed:** `115200` *(stabil untuk kabel USB-C / CH340 / CP2102)*
* **Port:** pilih `COM...` yang sesuai
* Saat muncul `Connecting...`, **tahan tombol `BOOT`** di board ESP32 hingga tulisan `Writing at 0x00010000...` muncul.

### E. Mode Uji Tanpa Sensor (`TEST_MODE_SERIAL`)
Untuk menguji logika FSM, kontrol suhu, LCD, dan interlock pompa di **Node Utama** sebelum Node 1/2 selesai dirakit:
1. Di `node_utama/node_utama.ino`, ubah `#define TEST_MODE_SERIAL 0` menjadi `1`, lalu upload.
2. Buka Serial Monitor (`115200 baud`) dan kirim perintah format:
   ```text
   TEST 31.5,500,3000,2000
   ```
   *(Urutan: `suhu_C, gas_adc, soil_adc, level_adc`)*.
3. **Penting:** Kembalikan `#define TEST_MODE_SERIAL 0` sebelum demo resmi!
