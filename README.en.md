# Fabric_imu

<p align="center">
  <a href="README.md">中文</a> | <strong>English</strong>
</p>

A portable measurement system based on a 9-axis IMU, designed to quantify fabric softness. The project covers the full pipeline from circuit design, enclosure modeling and embedded programming to host computer data processing software.

During a measurement the device is placed on the fabric and the tilting platform is raised slowly. A sudden change in acceleration marks the onset of sliding, and the critical slope angle is recorded as a quantitative indicator of fabric softness. The slope angle under steady sliding is then derived from gravity and acceleration, giving a comparable pair of values.

<div align="center">
    <img src="assets/3d_model.jpg" width="500" alt="Assembled device"/>
</div>

## [Demo](https://www.bilibili.com/video/BV1wqMF64Ent/)

<div align="center">
    <img src="assets/demo.webp" width="500" alt="Measurement demo"/>
</div>

## System Overview

```
┌──────────────────┐   I2C 400kHz   ┌──────────────┐
│ MPU6050 (6-axis) │───────────────▶│              │
│ QMC5883L (mag)   │                │  ESP32-C2    │  BLE   ┌────────────────┐
└──────────────────┘                │  DCM fusion  │───────▶│  PyQt5 host SW │
┌──────────────────┐   I2C          │  FreeRTOS    │  GATT  │  plot/record   │
│ SSD1306 OLED     │◀──────────────▶│              │        │  Excel export  │
└──────────────────┘                └──────────────┘        └────────────────┘
              ▲ battery ADC / buzzer / deep-sleep low-voltage protection
```

## Hardware Design

### Control Circuit

The main controller is an **ESP32-C2**, split into a control board and an expansion board for modular design.

- **Control Board** — carries the MCU and the 9-axis sensors (MPU6050 + QMC5883L), runs the attitude fusion, and breaks out spare GPIO for expansion.

<div align="center">
  <table>
    <tr>
      <td><img src="assets/imu_board_top.png" width="300" alt="Control Board Top"/></td>
      <td><img src="assets/imu_board_3d.png" width="300" alt="Control Board 3D View"/></td>
    </tr>
    <tr>
      <td align="center">Top View</td>
      <td align="center">3D View</td>
    </tr>
  </table>
</div>

- **Expansion Board** — integrates USB-to-serial, a 0.96" OLED, Li-ion charging/discharging management and a buzzer; supplies power and the user interface.

<div align="center">
  <table>
    <tr>
      <td><img src="assets/mother_board_top.png" width="300" alt="Expansion Board Top"/></td>
      <td><img src="assets/mother_board_3d.png" width="300" alt="Expansion Board 3D View"/></td>
    </tr>
    <tr>
      <td align="center">Top View</td>
      <td align="center">3D View</td>
    </tr>
  </table>
</div>

### Pin and Resource Map

| Function | Interface | Pin / Parameter |
| --- | --- | --- |
| MPU6050 (accel + gyro) | I2C 400 kHz | SDA 18 / SCL 10, address `0x69` |
| QMC5883L (3-axis magnetometer) | I2C 400 kHz | SDA 18 / SCL 10, address `0x0D` |
| SSD1306 OLED 128×64 | bit-banged I2C | SDA 5 / SCL 4, address `0x3C` |
| Buzzer | LEDC (PWM) | GPIO 1, 4 kHz |
| Battery sensing | ADC1 | GPIO 0, 1:3 divider, low-voltage threshold 3300 mV |

### Hardware Files

Schematics, PCB projects and layouts live in [`hardware/`](hardware):

| File | Description |
| --- | --- |
| `hardware/SCH_imu_board.pdf` / `SCH_mother_board.pdf` | Control / expansion board schematics |
| `hardware/ProPrj_imu_board_pcb.epro2` / `ProPrj_mother_board_pcb.epro2` | JLC EDA Pro PCB projects |
| `hardware/imgs/` | Board 3D and PCB layout renders |

## Embedded Firmware

The firmware is built on the Arduino framework plus **FreeRTOS**. Each responsibility runs as its own task and tasks cooperate through event groups and task notifications instead of blocking waits.

| Task | Priority | Period | Responsibility |
| --- | --- | --- | --- |
| `DCM` | 4 | 5 ms | Read raw 9-axis data, run DCM fusion, publish attitude/accel snapshot |
| `BLE` | 3 | event driven | Maintain GATT services, connection state and advertising; update characteristics |
| `OLED` | 2 | event driven | Render BLE state, battery and attitude (≤4 Hz) |
| `Battery` | 1 | 30 s | Sample battery via ADC, report it, trigger low-voltage protection |
| `Monitor` | 1 | 1 s | Print per-task CPU usage and free stack over serial (disabled by default) |

- **Attitude estimation** — [AHRS](firmware/AHRS.c) DCM (direction cosine matrix) fuses accelerometer, gyroscope and magnetometer data. The integration step comes from a measured `esp_timer` delta, so scheduler jitter does not accumulate drift.
- **Data path** — sensor data is shared through a double-buffered snapshot guarded by a critical section; the DCM task notifies the BLE and OLED tasks, keeping latency low.
- **BLE protocol** — the IMU characteristic always carries 24 bytes of little-endian `float32 × 6` (roll, pitch, yaw in degrees; acceleration in m/s²). Writing `0x01` to the control characteristic starts fusion and `0x00` stops it; fusion is suspended whenever no client is connected to save power.
- **Display** — LVGL (1 bpp monochrome configuration) renders three views on the 128×64 OLED: disconnected, idle and attitude.
- **Low-voltage protection** — battery voltage is checked at boot and periodically; below 3300 mV the device beeps and enters deep sleep to avoid over-discharging the Li-ion cell.

### Build and Flash

1. Install the ESP32 Arduino Core (`BLEDevice`, FreeRTOS and `esp_sleep` components included);
2. Install the Arduino libraries `MPU6050`, `QMC5883LCompass` and `lvgl`;
3. Open [`firmware/ESP32C2-IMU.ino`](firmware/ESP32C2-IMU.ino), select an ESP32-C2 target board, then compile and upload. Serial baud rate is 115200.

## Host Software

A **PyQt5 + matplotlib** desktop application talking to the device over BLE; sources are in [`gui/`](gui).

<div align="center">
    <img src="assets/gui.png" width="500" alt="GUI Interface"/>
</div>

Features:

- **Scan and connect** — `bleak` scans for and connects to the device while a background thread polls the IMU characteristic (about 50 Hz); the UI thread only refreshes.
- **Self-calibration** — averages 20 samples to obtain roll / pitch and 3-axis accelerometer offsets, which are subtracted from live data.
- **Live waveforms** — accelerometer and slope-angle curves over a 10 s sliding window with Savitzky-Golay smoothing.
- **Sliding detection and logging** — a change in acceleration above the configured threshold marks sliding, then the critical slope angle (angle 1) and steady-sliding slope angle (angle 2) are appended to the table with a beep.
- **Export** — one-click Excel export via `openpyxl`, either overwriting or appending.

### Run

```bash
cd gui
pip install -r requirements.txt
python main.py
```

Package into a single executable:

```bash
pyinstaller main.spec
```

> Note: the host software currently targets Windows (audible prompts use `winsound`). Other platforms need that part replaced.

## Repository Layout

```
fabric_imu/
├── assets/        # README images and demo media
├── firmware/      # ESP32-C2 firmware (Arduino + FreeRTOS)
│   ├── ESP32C2-IMU.ino   # main: task scheduling, BLE, sensors
│   ├── AHRS.c/.h         # 9-axis DCM attitude estimation
│   ├── oled.cpp/.h       # SSD1306 driver (bit-banged I2C)
│   └── ui.cpp/.h         # LVGL interface
├── gui/           # PyQt5 host software
├── hardware/      # schematics, PCB projects, layouts
├── README.md
└── README.en.md
```
