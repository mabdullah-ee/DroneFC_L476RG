# Real-Time Quadcopter Flight Controller Using STM32 NUCLEO-L476RG

Deterministic 250 Hz quadcopter flight controller firmware built on the **STM32 NUCLEO-L476RG** (ARM Cortex-M4, 80 MHz).

**Team:** Mohammad Abdullah (2023324), M Rayan Ur Rehman Khan (2023281), Ali Husnain Tariq (2023097) — Embedded Systems (CEP), GIKI

![Quadcopter Prototype](Docs/img1.jpeg.jpeg)

## Key Features
- **250 Hz Control Loop:** Cycle-accurate timing using ARM Cortex-M4 `DWT->CYCCNT` with `dt <= 0.02f` safety clamping.
- **MPU6050 IMU Integration:** Fast-Mode `I2C1` (400 kHz), 2000-sample stationary calibration, and complementary filter sensor fusion.
- **Flash-Persistent Calibration:** Calibration offsets stored in internal Flash at `0x080FF800` (Bank 2, Page 255), guarded by magic word `0xCAFEBABE`.
- **Hardware-Inverted S.BUS Receiver:** Decodes S.BUS frames on `USART1_RX` (`PA10`, 100 kbps, 8E2) using internal `RXINV`, an interrupt-driven 128-byte ring buffer, and EMI error recovery via `HAL_UART_ErrorCallback()`.
- **3-Axis PID + Heading-Hold Yaw:** Dual-mode yaw control with `MAX_TILT_ANGLE = 12.0°` and X-configuration motor mixing.
- **ESC PWM Output:** 50 Hz ESC PWM (`1000–2000 µs`, 1 µs resolution) driven by `TIM3`.
- **Multi-Stage Failsafe:** Arming interlocks, short-glitch hold (100–1500 ms), and controlled-descent failsafe (>1500 ms) on RC signal loss.

## Hardware Pin Mapping
| Function | Peripheral | Pin | Nucleo Header | Notes |
| :--- | :--- | :--- | :--- | :--- |
| Front Right Motor (CW) | `TIM3_CH1` | `PA6` | CN10 Pin 13 | 50 Hz ESC PWM (1000–2000 µs) |
| Front Left Motor (CCW) | `TIM3_CH2` | `PA7` | CN10 Pin 15 | 50 Hz ESC PWM (1000–2000 µs) |
| Rear Right Motor (CCW) | `TIM3_CH3` | `PB0` | CN7 Pin 34 | 50 Hz ESC PWM (1000–2000 µs) |
| Rear Left Motor (CW) | `TIM3_CH4` | `PB1` | CN10 Pin 24 | 50 Hz ESC PWM (1000–2000 µs) |
| MPU6050 SCL / SDA | `I2C1` | `PB8` / `PB9` | CN10 Pins 3, 5 | 400 kHz Fast Mode |
| S.BUS Receiver Signal | `USART1_RX` | `PA10` | CN10 Pin 33 | 100 kbps, 8E2, hardware `RXINV` |
| Debug UART / CLI | `USART2` | `PA2` / `PA3` | ST-LINK VCP | 115200 bps, 8N1 |

## Build & Flash (Keil uVision)
1. Open `MDK-ARM/DroneFC_L476RG.uvprojx` in **Keil µVision**.
2. In **Options for Target → Target**, ensure **Use MicroLIB** is enabled (required for `fputc` `printf` redirection over `USART2`).
3. Build the project and flash onto the **STM32 NUCLEO-L476RG** via the onboard ST-LINK.
4. Connect a serial terminal to the ST-LINK Virtual COM Port at **115200 bps (8N1)** while disarmed to inspect telemetry or trigger stationary IMU calibration (`'x'`).
