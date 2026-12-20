# MicroRover-4WD — Native ESP-IDF Firmware (`ESP32-S3`)

Pure **Espressif ESP-IDF v5.x (C + FreeRTOS)** firmware for the **Seeed Studio XIAO ESP32-S3** controlling **`4× 12V N20`** motors (`HG7881` 4-channel driver) with **`MPU6050`** `200 Hz` gyro heading-hold and **3 simultaneous teleop modes**:
1. **Wi-Fi SoftAP + WebSocket Touch Joystick** (`http://192.168.4.1/`)
2. **ESP-NOW Low-Latency Binary Packet Control** (`APSTA` mode, channel `1`)
3. **USB-C Serial Bench CLI** (`USB_SERIAL_JTAG`, `test`, `drive`, `imu`, `cal`, `estop`)

---

## Wiring Diagram

![MicroRover-4WD Wiring Diagram](../docs/images/wiring_diagram.png)

---

## Pinout Wiring (`Seeed Studio XIAO ESP32-S3`)

| XIAO Pin | ESP32-S3 GPIO | Connected Signal | Subsystem |
| :---: | :---: | :--- | :--- |
| `D0` | `GPIO1` | `HG7881 A1` (`FL IN1`) | Front-Left Motor |
| `D1` | `GPIO2` | `HG7881 A2` (`FL IN2`) | Front-Left Motor |
| `D2` | `GPIO3` | `HG7881 B1` (`FR IN1`) | Front-Right Motor |
| `D3` | `GPIO4` | `HG7881 B2` (`FR IN2`) | Front-Right Motor |
| `D4` | `GPIO5` | `MPU6050 SDA` (`400 kHz`) | IMU Sensor |
| `D5` | `GPIO6` | `MPU6050 SCL` (`400 kHz`) | IMU Sensor |
| `D6` | `GPIO43` | `HG7881 C1` (`RL IN1`) | Rear-Left Motor |
| `D7` | `GPIO44` | `HG7881 C2` (`RL IN2`) | Rear-Left Motor |
| `D8` | `GPIO7` | `HG7881 D1` (`RR IN1`) | Rear-Right Motor |
| `D9` | `GPIO8` | `HG7881 D2` (`RR IN2`) | Rear-Right Motor |
| `D10` | `GPIO9` | Spare / Optional `ADC1` Divider | `3S` VBAT Sense |

> **Power Notes:**
> - `3S 18650` (`11.1–12.6 V`) → `KCD1-11` rocker switch → `HG7881 + / -` (`12 V` N20 motors run at full scale `MOTOR_MAX_DUTY_SCALE = 1.0`).
> - Switched `3S` → `MP1584 5V Buck` → `XIAO ESP32-S3 5V` & `MPU6050 VCC`.
> - Console uses hardware `USB_SERIAL_JTAG` (`GPIO19/20`), leaving `D6/D7` (`GPIO43/44`) free for PWM.

---

## Build & Flash (`ESP-IDF v5.2+`)

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```
*(In VS Code, install the official **Espressif ESP-IDF** extension, select `esp32s3`, and click **Build, Flash and Monitor**.)*

---

## Control Interfaces

### 1. USB-C Serial CLI (Bench Bring-Up)
Open `idf.py monitor` (or any serial terminal) and type:
- `test fl 0.45 600` — spin Front-Left wheel forward at `45%` duty for `600 ms` (check polarity; flip `MOTOR_INV_*` in `main/board_pins.h` if reversed)
- `drive 0.14 0.0` — drive forward at `0.14 m/s` (`350 ms` fail-safe timeout auto-stops)
- `imu` / `cal` — inspect `MPU6050` readings or re-zero stationary gyro bias
- `hold 0|1` — toggle closed-loop `MPU6050` yaw-rate hold
- `estop` — immediate halt

### 2. Wi-Fi Touch Joystick (`http://192.168.4.1/`)
- Connect phone/laptop to Wi-Fi SSID **`MicroRover-4WD`** (password **`micro1234`**).
- Open `http://192.168.4.1/` for the live virtual touch joystick, **MPU6050 Hold** toggle, **E-STOP** button, and real-time telemetry.

### 3. ESP-NOW Binary Teleop (`main/teleop_espnow.h`)
Send `rover_espnow_cmd_t` (`12` bytes, `magic = 0x5234`, `linear_mps`, `turn_rps`, `flags`, `crc8`) on Wi-Fi channel `1` to the rover's STA MAC (printed at boot in serial logs).
