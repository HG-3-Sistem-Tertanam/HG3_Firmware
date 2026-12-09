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
│   ├── common.h                  # Master kontrak struct paket ESP-NOW & bitmask flags
│   └── config.h                  # Master pin mapping, MAC/WiFi channel, & ambang kalibrasi
├── node1_udara/
│   ├── node1_udara.ino           # Firmware Node 1 (DHT22, MQ-2, PIR, NVS baseline, ESP-NOW TX)
│   ├── common.h                  # Salinan dari shared/common.h
│   └── config.h                  # Salinan dari shared/config.h
├── node2_lantai_air/
│   ├── node2_lantai_air.ino      # Firmware Node 2 (HW-390, ARD2-3025, rata-rata 1s, ESP-NOW TX)
│   ├── common.h                  # Salinan dari shared/common.h
│   └── config.h                  # Salinan dari shared/config.h
└── node_utama/
    ├── node_utama.ino            # Firmware Node Utama (ESP-NOW RX, FSM, Aktuator, LCD, MQTT)
    ├── state_types.h             # Definisi enum status/mode & struct SystemState (dilindungi mutex)
    ├── secrets.example.h         # Template kredensial WiFi & MQTT
    ├── common.h                  # Salinan dari shared/common.h
    └── config.h                  # Salinan dari shared/config.h
```

### Penjelasan Fungsi File
| File | Fungsi |
| :--- | :--- |
| `shared/common.h` | Mendefinisikan `PacketHeader`, `Node1Packet`, `Node2Packet`, dan bitmask `FLAG_*` (`DHT_ERROR`, `GAS_WARMUP`, `GAS_ERROR`, `SOIL_INVALID`, `LEVEL_INVALID`, `SAMPLING_PARTIAL`). **Harus identik di ketiga node.** |
| `shared/config.h` | Menyimpan seluruh nomor pin GPIO, `MAC_NODE_UTAMA`, `WIFI_CHANNEL`, `LCD_I2C_ADDR`, serta konstanta ambang sensor & waktu agar tidak di-*hardcode* di logika. |
| `node1_udara.ino` | Membaca MQ-2 & PIR tiap 500 ms, DHT22 tiap 2 s, mengelola *warm-up* & *baseline* gas di NVS (atau kalibrasi ulang lewat tahan tombol `BOOT` 3 detik), lalu mengirim paket ke Node Utama lewat ESP-NOW. |
| `node2_lantai_air.ino` | Membaca HW-390 dan water level ARD2-3025 (dengan kendali daya `GPIO25` agar probe tidak cepat korosi) tiap 20 ms, menghitung rata-rata 1 detik, lalu mengirim paket lewat ESP-NOW. |
| `node_utama.ino` | Menerima paket ESP-NOW ke antrean `q_rx`, mengevaluasi 4 cabang kondisi (`TaskEvaluasi`), memantau timeout node 10 s (`TaskHealth`), mengendalikan aktuator & interlock pompa (`TaskAktuator`), menampilkan prioritas status di LCD 16×2 (`TaskDisplay`), dan publish ke MQTT (`TaskMqtt`). |
| `state_types.h` | Menyimpan tipe data `SystemStatus` (`WARMUP`, `NORMAL`, `WARNING`, `ALARM`), `ControlMode` (`HYSTERESIS`, `PROPORTIONAL`), dan `SystemState`. |
| `secrets.example.h` | Template untuk membuat `secrets.h` (berisi SSID WiFi, password, host & kredensial MQTT). File `secrets.h` otomatis diabaikan oleh `.gitignore`. |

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
| **HW-390 (Kapasitif)** | `AOUT` | `34` | Analog (ADC1) | Catu `3V3`. Bagian sensor disisipkan pada spons tipis di titik lantai; konektor dijaga tetap kering. |
| **Water Level ARD2-3025** | `S` | `35` | Analog (ADC1) | Dipasang tegak di batas minimum aman inlet pompa. |
| **Daya Water Level** | `+` | `25` | Output | Lewat resistor `22–47 Ω` (atau transistor/load switch). `HIGH` -> tunggu `10 ms` -> baca ADC -> `LOW`. |

### Node Utama (Otak, Aktuator, LCD)
| Komponen | Pin Modul | GPIO ESP32 | Arah | Catatan Pemasangan |
| :--- | :--- | :---: | :--- | :--- |
| **LCD 16×2 I2C** | `SDA` / `SCL` | `21` / `22` | I2C | Catu `5 V`. Pastikan tegangan pull-up `SDA`/`SCL` di sisi ESP32 `≤ 3,3 V`. |
| **Fan DC 5 V** | Gate MOSFET | `26` | Output PWM | Seri gate `100 Ω`, pull-down gate `10 kΩ` ke GND, dioda flyback paralel fan, catu `5 V` eksternal. |
| **Pompa Diafragma 12 V** | Gate MOSFET | `25` | Output ON/OFF | Rangkaian driver sama seperti fan, dioda flyback paralel pompa, catu `12 V` terpisah. |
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
4. **Prioritas LCD 16×2:**
   * `1. Gas ALARM` > `2. Air Rendah / Invalid` > `3. Node Offline / Suhu Error / Warmup` > `4. Lantai Lembap` > `5. Telemetry Normal (3 halaman bergilir tiap 2 s)`.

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

### B. Langkah 1 — Konfigurasi Jaringan & Alamat Hardware (M1)
1. Buat file `secrets.h` di dalam folder `node_utama/` dengan menyalin `secrets.example.h`, lalu isi `WIFI_SSID`, `WIFI_PASSWORD`, dan `MQTT_HOST`.
2. Cek **MAC Address** ESP32 Node Utama (bisa lihat dari Serial Monitor `[UTAMA] MAC Address: ...` saat pertama kali dinyalakan) dan cek alamat I2C LCD (`0x27` atau `0x3F`).
3. Masukkan nilai tersebut ke `shared/config.h`:
   * `MAC_NODE_UTAMA`
   * `WIFI_CHANNEL` (samakan dengan channel router WiFi yang dipakai)
   * `LCD_I2C_ADDR`

### C. Langkah 2 — Kalibrasi Nilai Ambang Sensor (M2)
Angka ambang di `config.h` saat ini masih nilai awal (*placeholder*). Setelah hardware siap, catat nilai ADC nyata dari Serial Monitor lalu perbarui di `shared/config.h`:
* **MQ-2:** `GAS_BASE_MIN`, `GAS_BASE_MAX`, `GAS_BASE_SIGMA_MAX`, `GAS_WARN_OFF`, `GAS_WARN_ON`, `GAS_ALARM_OFF`, `GAS_ALARM_ON`.
* **HW-390:** `SOIL_WET_THRESH`, `SOIL_DRY_THRESH` (verifikasi juga apakah nilai ADC turun atau naik saat basah).
* **ARD2-3025:** `WATER_LOW_THRESH`, `WATER_RECOVER_THRESH`.

### D. Langkah 3 — Sinkronisasi & Upload
Setiap kali mengubah `shared/common.h` atau `shared/config.h`, **salin ulang** kedua file tersebut ke `node1_udara/`, `node2_lantai_air/`, dan `node_utama/` (atau jalankan di PowerShell dari folder `HG3_Firmware`):
```powershell
Copy-Item "shared\*" "node1_udara\" -Force
Copy-Item "shared\*" "node2_lantai_air\" -Force
Copy-Item "shared\*" "node_utama\" -Force
```
Setelah itu, buka masing-masing file `.ino` di Arduino IDE, pilih board **ESP32 Dev Module**, dan upload ke ESP32 yang sesuai.

### E. Mode Uji Tanpa Sensor (`TEST_MODE_SERIAL`)
Untuk menguji logika FSM, kontrol suhu, LCD, dan interlock pompa di **Node Utama** sebelum Node 1/2 selesai dirakit:
1. Di `node_utama/node_utama.ino`, ubah `#define TEST_MODE_SERIAL 0` menjadi `1`, lalu upload.
2. Buka Serial Monitor (`115200 baud`) dan kirim perintah format:
   ```text
   TEST 31.5,500,3000,2000
   ```
   *(Urutan: `suhu_C, gas_adc, soil_adc, level_adc`)*.
3. **Penting:** Kembalikan `#define TEST_MODE_SERIAL 0` sebelum demo resmi!
