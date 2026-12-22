/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// ==========================================
// 1. CONSTANTS & LIMITS
// ==========================================
#define PWM_MIN       1000
#define PWM_IDLE      1100
#define PWM_MAX       2000
#define MAX_THROTTLE  1850
#define MAX_TILT_ANGLE 12.0f

#define PI_F          3.14159265359f

// Failsafe settings
#define FAILSAFE_TIMEOUT_MS 1500
#define FAILSAFE_THROTTLE   1450

// Flash storage page (Last 2KB page of STM32L476RG 1MB Flash, Bank 2)
#define FLASH_CAL_ADDR      0x080FF800UL
#define FLASH_CAL_PAGE      255
#define FLASH_CAL_MAGIC     0xCAFEBABEUL

typedef struct {
  uint32_t magic;
  float ap;
  float ar;
  float gp;
  float gr;
  float gy;
  uint32_t pad; // Keep 8-byte aligned
} MPU_CalData_t;

// ==========================================
// 2. MPU6050 VARIABLES
// ==========================================
#define MPU_ADDR (0x68 << 1) // HAL expects 7-bit address shifted left by 1
float pitch = 0.0f, roll = 0.0f;
int16_t ax = 0, ay = 0, az = 0;
int16_t gx = 0, gy = 0, gz = 0;
float gyroPitchRate_cal = 0.0f, gyroRollRate_cal = 0.0f;
float accelPitch_cal = 0.0f, accelRoll_cal = 0.0f;
float gyroYawRate = 0.0f, gyroYawRate_cal = 0.0f;
float yawAngle = 0.0f, targetYaw = 0.0f;
uint32_t lastCycles = 0;

// ==========================================
// 3. S.BUS & RC VARIABLES (Interrupt Ring Buffer)
// ==========================================
#define SBUS_BUF_SIZE 128
volatile uint8_t sbusRxByte = 0;
volatile uint8_t sbusRing[SBUS_BUF_SIZE];
volatile uint16_t sbusHead = 0, sbusTail = 0;

uint8_t sbusData[25];
uint16_t channels[18];
bool sbusArmed = false;
bool armWarningMessage = false;
bool failsafeActive = false;
bool signalLostNow = false;
uint32_t lastValidSBUS = 0;
int lastGoodThrottle = 1000;

// Serial Monitor RX ring buffer (USART2)
#define CLI_BUF_SIZE 64
volatile uint8_t cliRxByte = 0;
volatile uint8_t cliRing[CLI_BUF_SIZE];
volatile uint16_t cliHead = 0, cliTail = 0;

// ==========================================
// 4. PID CONTROLLER & ESC SCALE VARIABLES
// ==========================================
float Kp_pitch = 1.40f, Ki_pitch = 0.08f, Kd_pitch = 0.20f;
float Kp_roll  = 1.40f, Ki_roll  = 0.08f, Kd_roll  = 0.20f;
float Kp_yaw   = 1.50f, Ki_yaw   = 0.05f, Kd_yaw   = 0.05f;

float fr_scale = 1.0f;

float pitch_error = 0, pitch_previous_error = 0, pitch_integral = 0;
float roll_error = 0,  roll_previous_error = 0,  roll_integral = 0;
float yaw_error = 0,   yaw_previous_error = 0,   yaw_integral = 0;

float pidPitch_out = 0, pidRoll_out = 0, pidYaw_out = 0;
int pwmFL = PWM_MIN, pwmFR = PWM_MIN, pwmRL = PWM_MIN, pwmRR = PWM_MIN;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Redirect printf to USART2 (ST-LINK USB Serial Monitor) for Keil + MicroLIB
int fputc(int ch, FILE *f) {
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart2, &c, 1, 10);
  return ch;
}

// Microsecond cycle counter initialization (ARM DWT CYCCNT)
static inline void DWT_Init(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline float constrain_f(float val, float min_v, float max_v) {
  if (val < min_v) return min_v;
  if (val > max_v) return max_v;
  return val;
}

static inline int constrain_i(int val, int min_v, int max_v) {
  if (val < min_v) return min_v;
  if (val > max_v) return max_v;
  return val;
}

static inline int map_i(int x, int in_min, int in_max, int out_min, int out_max) {
  return (int)((int32_t)(x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min);
}

int applyDeadband(int value, int deadband) {
  if (abs(value) < deadband) return 0;
  return (value > 0) ? (value - deadband) : (value + deadband);
}

// UART Interrupt Callbacks
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    uint16_t next = (sbusHead + 1) % SBUS_BUF_SIZE;
    if (next != sbusTail) {
      sbusRing[sbusHead] = sbusRxByte;
      sbusHead = next;
    }
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&sbusRxByte, 1);
  } else if (huart->Instance == USART2) {
    uint16_t next = (cliHead + 1) % CLI_BUF_SIZE;
    if (next != cliTail) {
      cliRing[cliHead] = cliRxByte;
      cliHead = next;
    }
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&cliRxByte, 1);
  }
}

// Clear UART noise/overrun errors and keep RX interrupts alive
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&sbusRxByte, 1);
  } else if (huart->Instance == USART2) {
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&cliRxByte, 1);
  }
}

uint16_t sbusAvailable(void) {
  return (SBUS_BUF_SIZE + sbusHead - sbusTail) % SBUS_BUF_SIZE;
}

uint8_t sbusPeek(void) {
  return sbusRing[sbusTail];
}

uint8_t sbusRead(void) {
  uint8_t b = sbusRing[sbusTail];
  sbusTail = (sbusTail + 1) % SBUS_BUF_SIZE;
  return b;
}

bool readSBUS(void) {
  bool gotGoodFrame = false;
  while (sbusAvailable() >= 25) {
    if (sbusPeek() != 0x0F) {
      sbusRead();
      continue;
    }
    for (int i = 0; i < 25; i++) sbusData[i] = sbusRead();
    if (sbusData[24] != 0x00) continue;

    uint8_t flags = sbusData[23];
    bool frameLost = (flags & 0x04) || (flags & 0x08);
    if (frameLost) {
      signalLostNow = true;
      continue;
    }

    uint16_t ch0 = ((sbusData[1] | sbusData[2] << 8) & 0x07FF);
    uint16_t ch1 = ((sbusData[2] >> 3 | sbusData[3] << 5) & 0x07FF);
    uint16_t ch2 = ((sbusData[3] >> 6 | sbusData[4] << 2 | sbusData[5] << 10) & 0x07FF);
    uint16_t ch3 = ((sbusData[5] >> 1 | sbusData[6] << 7) & 0x07FF);
    uint16_t ch4 = ((sbusData[6] >> 4 | sbusData[7] << 4) & 0x07FF);

    int mappedThr = map_i(ch2, 172, 1811, 1000, MAX_THROTTLE);
    if (sbusArmed && (lastGoodThrottle - mappedThr > 250) && ch2 <= 180) {
      signalLostNow = true;
      continue;
    }

    channels[0] = ch0;
    channels[1] = ch1;
    channels[2] = ch2;
    channels[3] = ch3;
    channels[4] = ch4;

    lastGoodThrottle = mappedThr;
    lastValidSBUS = HAL_GetTick();
    signalLostNow = false;
    gotGoodFrame = true;
  }
  return gotGoodFrame;
}

// ==========================================
// FLASH STORAGE (STM32 equivalent of ESP32 Preferences.h)
// ==========================================
void loadMPUCalibration(void) {
  MPU_CalData_t *stored = (MPU_CalData_t *)FLASH_CAL_ADDR;
  if (stored->magic == FLASH_CAL_MAGIC) {
    accelPitch_cal    = stored->ap;
    accelRoll_cal     = stored->ar;
    gyroPitchRate_cal = stored->gp;
    gyroRollRate_cal  = stored->gr;
    gyroYawRate_cal   = stored->gy;
    printf("Loaded Saved MPU Calibration -> Accel(%.2f, %.2f) Gyro(%.2f, %.2f, %.2f)\r\n",
           accelPitch_cal, accelRoll_cal, gyroPitchRate_cal, gyroRollRate_cal, gyroYawRate_cal);
  } else {
    printf("[WARNING] No saved MPU calibration found! Place flat and press 'x' to calibrate.\r\n");
  }
}

void saveMPUCalibration(void) {
  MPU_CalData_t data;
  data.magic = FLASH_CAL_MAGIC;
  data.ap = accelPitch_cal;
  data.ar = accelRoll_cal;
  data.gp = gyroPitchRate_cal;
  data.gr = gyroRollRate_cal;
  data.gy = gyroYawRate_cal;
  data.pad = 0;

  HAL_FLASH_Unlock();
  FLASH_EraseInitTypeDef eraseInit = {0};
  uint32_t pageError = 0;
  eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
  eraseInit.Banks     = FLASH_BANK_2;
  eraseInit.Page      = FLASH_CAL_PAGE;
  eraseInit.NbPages   = 1;

  if (HAL_FLASHEx_Erase(&eraseInit, &pageError) == HAL_OK) {
    uint64_t *src = (uint64_t *)&data;
    uint32_t addr = FLASH_CAL_ADDR;
    for (uint32_t i = 0; i < (sizeof(MPU_CalData_t) / 8); i++) {
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + (i * 8), src[i]);
    }
  }
  HAL_FLASH_Lock();
}

// ==========================================
// MPU6050 FUNCTIONS
// ==========================================
void mpuWriteReg(uint8_t reg, uint8_t val) {
  uint8_t buf[2] = {reg, val};
  HAL_I2C_Master_Transmit(&hi2c1, MPU_ADDR, buf, 2, 10);
}

void calibrateMPU6050(void) {
  printf("\r\nCalibrating MPU6050... DO NOT MOVE THE DRONE!\r\n");
  float gyroPitchSum = 0, gyroRollSum = 0, gyroYawSum = 0;
  float accelPitchSum = 0, accelRollSum = 0;
  int numReadings = 2000;
  uint8_t raw[14];

  for (int i = 0; i < numReadings; i++) {
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x3B, I2C_MEMADD_SIZE_8BIT, raw, 14, 10) == HAL_OK) {
      ax = (int16_t)(raw[0] << 8 | raw[1]);
      ay = (int16_t)(raw[2] << 8 | raw[3]);
      az = (int16_t)(raw[4] << 8 | raw[5]);
      gx = (int16_t)(raw[8] << 8 | raw[9]);
      gy = (int16_t)(raw[10] << 8 | raw[11]);
      gz = (int16_t)(raw[12] << 8 | raw[13]);

      accelPitchSum += -(atan2f((float)-ax, (float)az) * 180.0f / PI_F);
      accelRollSum  += atan2f((float)ay, (float)az) * 180.0f / PI_F;

      gyroPitchSum  += -(gy / 65.5f);
      gyroRollSum   += (gx / 65.5f);
      gyroYawSum    += -(gz / 65.5f);
    }
    HAL_Delay(3);
  }

  accelPitch_cal    = accelPitchSum / numReadings;
  accelRoll_cal     = accelRollSum / numReadings;
  gyroPitchRate_cal = gyroPitchSum / numReadings;
  gyroRollRate_cal  = gyroRollSum / numReadings;
  gyroYawRate_cal   = gyroYawSum / numReadings;

  saveMPUCalibration();

  pitch = 0.0f;
  roll  = 0.0f;
  yawAngle = 0.0f;
  targetYaw = 0.0f;

  printf("Calibration Complete & Saved Permanently to Flash!\r\n\r\n");
  HAL_Delay(500);
}

void readMPU6050(float dt) {
  uint8_t raw[14];
  if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x3B, I2C_MEMADD_SIZE_8BIT, raw, 14, 5) == HAL_OK) {
    ax = (int16_t)(raw[0] << 8 | raw[1]);
    ay = (int16_t)(raw[2] << 8 | raw[3]);
    az = (int16_t)(raw[4] << 8 | raw[5]);
    gx = (int16_t)(raw[8] << 8 | raw[9]);
    gy = (int16_t)(raw[10] << 8 | raw[11]);
    gz = (int16_t)(raw[12] << 8 | raw[13]);

    float raw_accelPitch = (-(atan2f((float)-ax, (float)az) * 180.0f / PI_F)) - accelPitch_cal;
    float raw_accelRoll  = (atan2f((float)ay, (float)az) * 180.0f / PI_F) - accelRoll_cal;

    static float filtered_accelPitch = 0.0f;
    static float filtered_accelRoll = 0.0f;
    filtered_accelPitch = (0.05f * raw_accelPitch) + (0.95f * filtered_accelPitch);
    filtered_accelRoll  = (0.05f * raw_accelRoll)  + (0.95f * filtered_accelRoll);

    float gyroPitchRate = -(gy / 65.5f) - gyroPitchRate_cal;
    float gyroRollRate  = (gx / 65.5f) - gyroRollRate_cal;
    gyroYawRate         = -(gz / 65.5f) - gyroYawRate_cal;

    pitch    = 0.995f * (pitch + gyroPitchRate * dt) + 0.005f * filtered_accelPitch;
    roll     = 0.995f * (roll + gyroRollRate * dt)   + 0.005f * filtered_accelRoll;
    yawAngle += gyroYawRate * dt;
  } else {
    if (!sbusArmed) {
      printf("[ERROR] MPU6050 I2C Read Failed!\r\n");
    }
  }
}

void tunePID(void) {
  while (cliHead != cliTail) {
    char c = (char)cliRing[cliTail];
    cliTail = (cliTail + 1) % CLI_BUF_SIZE;

    float p_step = 0.2f;
    float i_step = 0.05f;
    float d_step = 0.05f;

    switch (c) {
      case 'q': Kp_pitch += p_step; break;
      case 'a': Kp_pitch -= p_step; break;
      case 'w': Ki_pitch += i_step; break;
      case 's': Ki_pitch -= i_step; break;
      case 'e': Kd_pitch += d_step; break;
      case 'd': Kd_pitch -= d_step; break;

      case 'r': Kp_roll += p_step; break;
      case 'f': Kp_roll -= p_step; break;
      case 't': Ki_roll += i_step; break;
      case 'g': Ki_roll -= i_step; break;
      case 'y': Kd_roll += d_step; break;
      case 'h': Kd_roll -= d_step; break;

      case 'u': Kp_yaw += p_step; break;
      case 'j': Kp_yaw -= p_step; break;

      case 'z': fr_scale += 0.02f; break;
      case 'c': fr_scale -= 0.02f; break;

      case 'x':
        if (!sbusArmed) {
          calibrateMPU6050();
          lastCycles = DWT->CYCCNT;
        } else {
          printf("\r\n[ERROR] Disarm the drone before recalibrating!\r\n\r\n");
        }
        break;
    }

    if (Kp_pitch < 0) Kp_pitch = 0;
    if (Ki_pitch < 0) Ki_pitch = 0;
    if (Kd_pitch < 0) Kd_pitch = 0;
    if (Kp_roll < 0)  Kp_roll = 0;
    if (Ki_roll < 0)  Ki_roll = 0;
    if (Kd_roll < 0)  Kd_roll = 0;
    if (Kp_yaw < 0)   Kp_yaw = 0;
    fr_scale = constrain_f(fr_scale, 0.05f, 1.00f);
  }
}

static inline void writeMotors(int fr, int fl, int rr, int rl) {
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, fr); // PA6 = FR (CW)
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, fl); // PA7 = FL (CCW)
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, rr); // PB0 = RR (CCW)
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, rl); // PB1 = RL (CW)
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  DWT_Init();

  // Start UART RX Interrupts for S.BUS (USART1) and Serial Monitor (USART2)
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&sbusRxByte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&cliRxByte, 1);

  // Initialize MPU6050 registers identically to ESP32
  mpuWriteReg(0x6B, 0x00); // Wake up
  mpuWriteReg(0x1A, 0x06); // DLPF ~5Hz
  mpuWriteReg(0x1C, 0x10); // Accel ±8g
  mpuWriteReg(0x1B, 0x08); // Gyro ±500 dps

  loadMPUCalibration();

  // Start TIM3 50Hz PWM on all 4 ESC channels
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  writeMotors(PWM_MIN, PWM_MIN, PWM_MIN, PWM_MIN);
  HAL_Delay(1000);

  const uint32_t loopIntervalCycles = 4000U * (SystemCoreClock / 1000000U); // 4000 us = 250 Hz
  lastCycles = DWT->CYCCNT;
  lastValidSBUS = HAL_GetTick();

  printf("=========================================\r\n");
  printf("STM32 Flight Controller Ready (Safe Failsafe).\r\n");
  printf("FR Scale -> Up(z +0.02) Down(c -0.02)\r\n");
  printf("Pitch    -> P(q/a) I(w/s) D(e/d)\r\n");
  printf("Roll     -> P(r/f) I(t/g) D(y/h)\r\n");
  printf("Yaw      -> P(u/j) | Save New Cal (x)\r\n");
  printf("=========================================\r\n");

  uint32_t lastPrint = 0;
  int currentThrottle = 1000;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    tunePID();

    uint32_t currentCycles = DWT->CYCCNT;
    uint32_t elapsedCycles = currentCycles - lastCycles;

    if (elapsedCycles >= loopIntervalCycles) { // Exact 250 Hz control loop (wrap-safe)
      float dt = (float)elapsedCycles / (float)SystemCoreClock;
      if (dt > 0.02f) dt = 0.02f; // Hard clamp: prevent dt spike
      lastCycles = currentCycles;

      readMPU6050(dt);
      readSBUS();

      uint32_t timeSinceSignal = HAL_GetTick() - lastValidSBUS;
      failsafeActive = (timeSinceSignal > FAILSAFE_TIMEOUT_MS);

      float setpointPitch = 0.0f;
      float setpointRoll  = 0.0f;
      float setpointYaw   = 0.0f;

      if (failsafeActive) {
        setpointPitch = 0.0f;
        setpointRoll  = 0.0f;
        setpointYaw   = 0.0f;
        if (lastGoodThrottle > FAILSAFE_THROTTLE) {
          currentThrottle = FAILSAFE_THROTTLE;
        } else {
          currentThrottle = lastGoodThrottle;
        }
      } else if (signalLostNow || timeSinceSignal > 100) {
        setpointPitch = 0.0f;
        setpointRoll  = 0.0f;
        setpointYaw   = 0.0f;
        currentThrottle = lastGoodThrottle;
      } else {
        int rawRoll  = map_i(channels[0], 172, 1811, -300, 300);
        int rawPitch = map_i(channels[1], 172, 1811, 300, -300);
        int rawYaw   = map_i(channels[3], 172, 1811, -300, 300);
        int auxArm   = map_i(channels[4], 172, 1811, 1000, 2000);

        currentThrottle = lastGoodThrottle;
        setpointPitch   = applyDeadband(rawPitch, 15) * (MAX_TILT_ANGLE / 300.0f);
        setpointRoll    = applyDeadband(rawRoll, 15)  * (MAX_TILT_ANGLE / 300.0f);
        setpointYaw     = applyDeadband(rawYaw, 15)   * 0.5f;

        bool switchArmed = (auxArm > 1500);
        if (switchArmed) {
          if (!sbusArmed) {
            if (currentThrottle < 1200) {
              sbusArmed = true;
              armWarningMessage = false;
              targetYaw = yawAngle;
            } else {
              armWarningMessage = true;
            }
          }
        } else {
          sbusArmed = false;
          armWarningMessage = false;
          pitch_integral = 0; roll_integral = 0; yaw_integral = 0;
          pitch_previous_error = 0; roll_previous_error = 0; yaw_previous_error = 0;
          targetYaw = yawAngle;
        }
      }

      if (sbusArmed && currentThrottle > 1050) {
        if (currentThrottle < 1180) {
          pitch_integral = 0;
          roll_integral  = 0;
          yaw_integral   = 0;
          targetYaw = yawAngle;
        }

        // PITCH PID
        pitch_error = setpointPitch - pitch;
        pitch_integral += pitch_error * dt;
        pitch_integral = constrain_f(pitch_integral, -400.0f, 400.0f);
        float pitch_derivative = (pitch_error - pitch_previous_error) / dt;
        pidPitch_out = (Kp_pitch * pitch_error) + (Ki_pitch * pitch_integral) + (Kd_pitch * pitch_derivative);
        pitch_previous_error = pitch_error;

        // ROLL PID
        roll_error = setpointRoll - roll;
        roll_integral += roll_error * dt;
        roll_integral = constrain_f(roll_integral, -400.0f, 400.0f);
        float roll_derivative = (roll_error - roll_previous_error) / dt;
        pidRoll_out = (Kp_roll * roll_error) + (Ki_roll * roll_integral) + (Kd_roll * roll_derivative);
        roll_previous_error = roll_error;

        // YAW PID (Heading Hold when stick centered, Rate Control when stick moved)
        if (setpointYaw == 0.0f) {
          yaw_error = targetYaw - yawAngle;
        } else {
          yaw_error = setpointYaw - gyroYawRate;
          targetYaw = yawAngle;
        }
        yaw_integral += yaw_error * dt;
        yaw_integral = constrain_f(yaw_integral, -400.0f, 400.0f);
        float yaw_derivative = (yaw_error - yaw_previous_error) / dt;
        pidYaw_out = (Kp_yaw * yaw_error) + (Ki_yaw * yaw_integral) + (Kd_yaw * yaw_derivative);
        yaw_previous_error = yaw_error;

        // MOTOR MIXING (FR/RL = CW, FL/RR = CCW)
        pwmFL = (int)(currentThrottle + pidPitch_out + pidRoll_out + pidYaw_out); // CCW (PA7)
        pwmFR = (int)(currentThrottle + pidPitch_out - pidRoll_out - pidYaw_out); // CW  (PA6)
        pwmRL = (int)(currentThrottle - pidPitch_out + pidRoll_out - pidYaw_out); // CW  (PB1)
        pwmRR = (int)(currentThrottle - pidPitch_out - pidRoll_out + pidYaw_out); // CCW (PB0)

        // Scale down Front-Right (PA6) airplane ESC above PWM_IDLE
        if (pwmFR > PWM_IDLE) {
          pwmFR = PWM_IDLE + (int)((pwmFR - PWM_IDLE) * fr_scale);
        }

        pwmFL = constrain_i(pwmFL, PWM_IDLE, PWM_MAX);
        pwmFR = constrain_i(pwmFR, PWM_IDLE, PWM_MAX);
        pwmRL = constrain_i(pwmRL, PWM_IDLE, PWM_MAX);
        pwmRR = constrain_i(pwmRR, PWM_IDLE, PWM_MAX);
      } else if (sbusArmed) {
        pidPitch_out = pidRoll_out = pidYaw_out = 0.0f;
        pwmFL = pwmFR = pwmRL = pwmRR = PWM_IDLE;
      } else {
        pidPitch_out = pidRoll_out = pidYaw_out = 0.0f;
        pwmFL = pwmFR = pwmRL = pwmRR = PWM_MIN;
      }

      writeMotors(pwmFR, pwmFL, pwmRR, pwmRL);
    }

    // Only print telemetry while disarmed so blocking UART never disrupts the 250 Hz flight loop
    if (!sbusArmed && (HAL_GetTick() - lastPrint > 300)) {
      lastPrint = HAL_GetTick();

      const char *armStatus = "DISARMED";
      if (failsafeActive) armStatus = "FAILSAFE";
      else if (armWarningMessage) armStatus = "WARNING";

      printf("[%s] FR:%.2f | Thr:%d | P(%.2f,%.2f,%.2f) R(%.2f,%.2f,%.2f) Y(%.2f,%.2f,%.2f) | Ang P:%.1f R:%.1f\r\n",
             armStatus, fr_scale, currentThrottle,
             Kp_pitch, Ki_pitch, Kd_pitch,
             Kp_roll,  Ki_roll,  Kd_roll,
             Kp_yaw,   Ki_yaw,   Kd_yaw,
             pitch, roll);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00F12981;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 79;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999; // 20,000 us = 50 Hz
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 100000;
  huart1.Init.WordLength = UART_WORDLENGTH_9B;
  huart1.Init.StopBits = UART_STOPBITS_2;
  huart1.Init.Parity = UART_PARITY_EVEN;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXINVERT_INIT;
  huart1.AdvancedInit.RxPinLevelInvert = UART_ADVFEATURE_RXINV_ENABLE;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */