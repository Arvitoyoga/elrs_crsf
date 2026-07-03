# ELRS CRSF Reader — ESP32-C3 (ESP-IDF)

Membaca receiver ExpressLRS via protokol CRSF (420000 baud).

## Struktur Project

```
elrs_crsf/
├── CMakeLists.txt
├── sdkconfig.defaults
└── main/
    ├── CMakeLists.txt
    ├── main.c              ← Entry point & monitor task
    ├── crsf.c              ← Driver CRSF (parser + decoder)
    └── include/
        └── crsf.h          ← Public API
```

## Wiring

```
ELRS Receiver       ESP32-C3
─────────────       ────────
TX          ──────► GPIO20 (UART1 RX)
RX          ◄──────  GPIO21 (UART1 TX)  [opsional, telemetry]
GND         ──────   GND
5V          ──────   5V
```

> Pastikan receiver ELRS sudah di-bind ke transmitter dan output diset ke **CRSF**.

## Build & Flash

```bash
idf.py set-target esp32c3
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

## Konfigurasi Pin

Edit di `main/main.c`:

```c
#define CRSF_UART_PORT    UART_NUM_1
#define CRSF_RX_PIN       20
#define CRSF_TX_PIN       21
```

## Channel Mapping (Default ELRS/EdgeTX)

| Channel | Fungsi     | Index |
|---------|-----------|-------|
| CH1     | Roll      | 0     |
| CH2     | Pitch     | 1     |
| CH3     | Throttle  | 2     |
| CH4     | Yaw       | 3     |
| CH5     | ARM       | 4     |
| CH6     | FlightMode| 5     |

## API

```c
// Inisialisasi
crsf_init(UART_NUM_1, rx_pin, tx_pin);
crsf_start_task(10, -1);

// Baca RC
crsf_rc_data_t rc;
crsf_get_rc(&rc);
uint16_t roll_us = crsf_to_us(rc.channels[0]);   // 1000-2000 µs
float    roll_f  = crsf_to_float(rc.channels[0]); // -1.0 to +1.0

// Failsafe
if (crsf_failsafe()) { /* handle signal loss */ }

// Link stats
crsf_link_stats_t link;
crsf_get_link_stats(&link);  // RSSI, LQ, SNR

// Battery (jika dikirim transmitter)
crsf_battery_t bat;
crsf_get_battery(&bat);  // voltage, current, mAh, %
```

## Nilai CRSF

| CRSF Value | Artinya    | µs   |
|-----------|-----------|------|
| 172       | Minimum   | 1000 |
| 992       | Center    | 1500 |
| 1811      | Maximum   | 2000 |

## Integrasi Flight Controller

Gunakan `crsf_to_us()` untuk PWM output, atau `crsf_to_float()` untuk input PID controller:

```c
float throttle = crsf_to_float(rc.channels[CH_THROTTLE]);
// throttle range: 0.0 (stick bawah) sampai +1.0 (stick atas)
```
