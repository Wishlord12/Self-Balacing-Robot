# Self-Balancing Inverted Pendulum Robot (ESP32-S3 • C++ • SCADA Modbus TCP/IP)

Embedded C++ firmware built with **PlatformIO** for an **ESP32-S3** (`esp32-s3-devkitc-1`) self-balancing two-wheeled inverted pendulum robot. Combines dual-core real-time motor pulse generation, a 200 Hz IMU-driven PID control loop, Bluetooth Low Energy (BLE) mobile control, and industrial **SCADA supervision/tuning over Wi-Fi (Modbus TCP/IP)**.

---

## Key Engineering Features

- **Dual-Core Real-Time Architecture (ESP32-S3):**
  - **Core 0 (`TareaMotores`):** Runs a custom non-blocking stepper pulse generator (`RobotStepper`, `IRAM_ATTR`) using microsecond half-period toggling to eliminate step-timing jitter and loop bottlenecks.
  - **Core 1:** Executes IMU sensor acquisition, closed-loop PID stabilization, BLE control, and Modbus TCP/IP telemetry.
- **200 Hz Closed-Loop Stabilization (`5 ms` sample time):**
  - Reads pitch angle and angular velocity from an **MPU6050** 6-axis IMU via I2C.
  - Combines `PID_v1` control with direct gyroscope derivative damping (`kd_gyro`) and non-volatile parameter storage in Flash (`Preferences`).
- **SCADA Telemetry & Remote PID Tuning (Modbus TCP/IP):**
  - Integrated Wi-Fi Modbus TCP/IP server compatible with **Haiwell SCADA**:
    - **Coils:** Directional movement commands (Forward, Backward, Left, Right).
    - **Holding Registers:** Live remote tuning of `Setpoint`, `Kp`, `Ki`, `Kd`, and motion intensity.
    - **Input Registers:** Real-time telemetry for tilt angle, PID output, motor RPM, setpoint, and battery percentage.
- **BLE Mobile Interface & Peripherals:**
  - Smartphone control via **RemoteXY (BLE)**, IR/target sensor integration, and RGB state feedback (`Adafruit NeoPixel`).

---

## Tech Stack & Hardware

| Component | Technology / Specification |
| :--- | :--- |
| **MCU** | ESP32-S3 (`esp32-s3-devkitc-1`, 16 MB Flash, PSRAM) |
| **Language & Build** | C++ / PlatformIO (Arduino framework) |
| **Actuators** | Dual Stepper Motors (custom `RobotStepper` non-blocking driver) |
| **Sensors** | `MPU6050` IMU (I2C), IR sensor |
| **Communications** | Wi-Fi **Modbus TCP/IP** (Haiwell SCADA) & **BLE** (RemoteXY) |
| **Control** | 200 Hz PID + Gyro derivative compensation + Flash `Preferences` |

---

## Repository Structure

```text
├── platformio.ini         # ESP32-S3 board config, partitions & library dependencies
└── src/
    ├── main.cpp           # Dual-core tasks, 200 Hz PID loop, BLE & Modbus TCP/IP map
    ├── RobotStepper.h     # Custom non-blocking stepper motor driver interface
    └── RobotStepper.cpp   # IRAM high-frequency pulse generator implementation
```

## Build & Flash (PlatformIO)

```bash
# Build firmware
pio run

# Upload firmware to ESP32-S3
pio run --target upload

# Open serial monitor (115200 baud)
pio device monitor
```

---

## Resumen en Español

Firmware embebido en **C++ (PlatformIO)** sobre **ESP32-S3** para el control en tiempo real de un robot autobalanceado (péndulo invertido). Implementa generación de pulsos no bloqueante dedicada en el **Core 0** para motores paso a paso (`RobotStepper`), lazo de control **PID a 200 Hz** con sensor inercial **MPU6050** y almacenamiento en memoria Flash, control móvil vía **Bluetooth Low Energy (BLE)** e integración con **SCADA Haiwell mediante Modbus TCP/IP sobre Wi-Fi** para telemetría y sintonización remota de ganancias PID en vivo.
