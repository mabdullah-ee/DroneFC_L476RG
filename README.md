# Real-Time Quadcopter Flight Controller (STM32 NUCLEO-L476RG)

Deterministic 250 Hz quadcopter flight controller firmware built on the **STM32 NUCLEO-L476RG** (ARM Cortex-M4, 80 MHz) for the Embedded Systems Complex Engineering Problem (CEP) at GIK Institute.

**Team Members:**
- Mohammad Abdullah (2023324)
- M Rayan Ur Rehman Khan (2023281)
- Ali Husnain Tariq (2023097)

![Quadcopter Prototype](Docs/img1.jpeg)

## Key Features
- **250 Hz Control Loop:** Cycle-accurate timing using ARM Cortex-M4 `DWT->CYCCNT` with `dt <= 0.02f` safety clamping.
- **MPU6050 IMU Integration:** Fast-Mode I2C1 (400 kHz), 2000-sample stationary calibration, and complementary filter sensor fusion.
- **Flash-Persistent Calibration:** Offsets stored in Bank 2, Page 255 (`0x080FF800`) guarded by magic word `0xCAFEBABE`.
- **Hardware-Inverted S.BUS Receiver:** Decodes Microzone MC7RE frames on `USART1_RX` (PA10, 100 kbps, 8E2) using internal `RXINV`, interrupt-driven 128-byte ring buffer, and EMI error recovery (`HAL_UART_ErrorCallback`).
- **3-Axis PID + Heading-Hold Yaw:** Dual-mode yaw control with `MAX_TILT_ANGLE = 12.0°` and X-configuration motor mixing.
- **Motor Control & Failsafe:** 50 Hz ESC PWM (1000–2000 µs, 1 µs resolution) via `TIM3`, arming interlocks, glitch hold (100–1500 ms), and controlled-descent failsafe (>1500 ms).

## Hardware Pin Mapping
| Function | Peripheral | Pin | Nucleo Header | Notes |
| :--- | :--- | :--- | :--- | :--- |
| Front Right (CW) | `TIM3_CH1` | PA6 | CN10 Pin 13 | 50 Hz PWM |
| Front Left (CCW) | `TIM3_CH2` | PA7 | CN10 Pin 15 | 50 Hz PWM |
| Rear Right (CCW) | `TIM3_CH3` | PB0 | CN7 Pin 34 | 50 Hz PWM |
| Rear Left (CW) | `TIM3_CH4` | PB1 | CN10 Pin 24 | 50 Hz PWM |
| MPU6050 SCL / SDA | `I2C1` | PB8 / PB9 | CN10 Pins 3, 5 | 400 kHz Fast Mode |
| S.BUS Signal | `USART1_RX` | PA10 | CN10 Pin 33 | 100 kbps, 8E2, RXINV |
| Debug CLI | `USART2` | PA2 / PA3 | ST-LINK VCP | 115200 bps, 8N1 |

## Build & Flash
1. Open the project in **Keil µVision** (ensure **Use MicroLIB** is enabled for `fputc` printf redirection).
2. Compile and flash onto the **STM32 NUCLEO-L476RG** via ST-LINK.
3. Open a serial terminal at **115200 bps (8N1)** while disarmed to view telemetry or send `'x'` for stationary IMU calibration.
