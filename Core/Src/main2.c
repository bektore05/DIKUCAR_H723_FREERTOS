/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <stdarg.h>

#include "bmi160.h"
#include "bmp3.h"
#include "u8g2.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* --- UKF & MATH TYPES --- */
#define STATE_DIM 16
#define MEAS_DIM 7
#define SIGMA_COUNT (2 * STATE_DIM + 1)



typedef struct {
    float data[STATE_DIM];
} Vector_t;

typedef struct {
    float data[STATE_DIM][STATE_DIM];
} Matrix_t;

typedef struct {
    // State Vector and Covariance
    Vector_t x;
    Matrix_t P;

    // Sigma Points
    float X_sigma[STATE_DIM][SIGMA_COUNT];
    float Z_sigma[MEAS_DIM][SIGMA_COUNT];

    // UKF Weights
    float Wm[SIGMA_COUNT]; // Mean weights
    float Wc[SIGMA_COUNT]; // Covariance weights

    // UKF Parameters (Added these lines)
    float alpha;
    float beta;
    float kappa;
    float lambda;

} UKF_Handle_t;

typedef struct {
    float ax, ay, az;
    float gx, gy, gz;
    float mx, my, mz;
    float altitude;
    uint8_t mag_fresh;   // 1 when mx/my/mz updated this cycle
    uint8_t baro_fresh;  // 1 when altitude updated this cycle
} SensorData_t;

typedef struct {
    float prev_out;
    float alpha;
} LPF_State_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LOOP_FREQ_HZ 1000
#define DT (1.0f / (float)LOOP_FREQ_HZ)
#define QMC5883P_ADDR (0x0D << 1)
#define OLED_ADDR     (0x3C << 1)

/* CS Pins */
#define BMI160_CS_GPIO  GPIOA
#define BMI160_CS_PIN   GPIO_PIN_4
#define BMP388_CS_GPIO  GPIOC
#define BMP388_CS_PIN   GPIO_PIN_0


#define GRAVITY 9.80665f

/* Math Constants */
#ifndef PI
#define PI 3.14159265f
#endif

#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.2957795f
#endif

/* OLED Pins (SPI3) */

#define OLED_DC_GPIO    GPIOF
#define OLED_DC_PIN     GPIO_PIN_12
#define OLED_RES_GPIO   GPIOF
#define OLED_RES_PIN    GPIO_PIN_13
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CORDIC_HandleTypeDef hcordic;

I2C_HandleTypeDef hi2c1;

LPTIM_HandleTypeDef hlptim1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for FilterTask */
osThreadId_t FilterTaskHandle;
const osThreadAttr_t FilterTask_attributes = {
  .name = "FilterTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for CommTask */
osThreadId_t CommTaskHandle;
const osThreadAttr_t CommTask_attributes = {
  .name = "CommTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for GUITask */
osThreadId_t GUITaskHandle;
const osThreadAttr_t GUITask_attributes = {
  .name = "GUITask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for mtx_state */
osMutexId_t mtx_stateHandle;
const osMutexAttr_t mtx_state_attributes = {
  .name = "mtx_state"
};
/* Definitions for sem_heartbeat */
osSemaphoreId_t sem_heartbeatHandle;
const osSemaphoreAttr_t sem_heartbeat_attributes = {
  .name = "sem_heartbeat"
};
/* Definitions for sem_imu_ready */
osSemaphoreId_t sem_imu_readyHandle;
const osSemaphoreAttr_t sem_imu_ready_attributes = {
  .name = "sem_imu_ready"
};
/* USER CODE BEGIN PV */
 UKF_Handle_t g_ukf;
 SensorData_t g_sensorData;
 struct bmi160_dev g_bmi160;
 struct bmp3_dev g_bmp388;

/* --- Magnetometer reference & calibration --- */
static float g_mag_ref_w[3] = {1.0f, 0.0f, 0.0f};
static uint8_t g_mag_ref_inited = 0;
// Hard-iron offsets (set after calibration). Units: same as g_sensorData.mx/my/mz.
static float g_mag_bias[3] = {0.0f, 0.0f, 0.0f};

/* Filter States */
 LPF_State_t lpf_ax, lpf_ay, lpf_az;
 LPF_State_t lpf_gx, lpf_gy, lpf_gz;
 u8g2_t u8g2;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_LPTIM1_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_CORDIC_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void *argument);
void StartSensorTask(void *argument);
void StartFilterTask(void *argument);
void StartCommTask(void *argument);
void StartGUITask(void *argument);

/* USER CODE BEGIN PFP */
/* BMI160 Glue */
int8_t BMI160_SPI_Read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
int8_t BMI160_SPI_Write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
void BMI160_Delay(uint32_t period);

BMP3_INTF_RET_TYPE bmp3_interface_spi_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr);
BMP3_INTF_RET_TYPE bmp3_interface_spi_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr);
void bmp3_interface_delay_us(uint32_t period, void *intf_ptr);

/* QMC & OLED */
void QMC5883P_Init(void);
void QMC5883P_Read(float *mx, float *my, float *mz);

uint8_t u8x8_byte_stm32_hw_spi(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);
uint8_t u8x8_gpio_and_delay_stm32(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);



/* Math */
void UKF_Init(UKF_Handle_t *ukf);
void UKF_Predict(UKF_Handle_t *ukf, float dt, float gx, float gy, float gz);
void UKF_Update(UKF_Handle_t *ukf, SensorData_t *meas);
void Cholesky(int n, float A[n][n], float L[n][n]);          // <--- MISSING
void Matrix_Invert(int n, float A[n][n], float dst[n][n]);
float Cordic_Sin(float angle);
float Cordic_Cos(float angle);
float Cordic_Atan2(float y, float x);
void LPF_Init(LPF_State_t *lpf, float cutoff_freq, float dt);
float LPF_Apply(LPF_State_t *lpf, float input);
float PressureToAltitude(float pressure_pa);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/* ====== ASCII telemetry formatting for BLE NUS bridge ======
   Python expects newline-terminated ASCII lines:
     Q:w,x,y,z,alt\n
   Do NOT use printf %f (often disabled in newlib-nano); use lightweight ftoa.
*/
static inline char* _append_u32(char *p, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; } while (v);
    while (n--) { *p++ = tmp[n]; }
    return p;
}

static inline char* _append_i32(char *p, int32_t v)
{
    if (v < 0) { *p++ = '-'; v = -v; }
    return _append_u32(p, (uint32_t)v);
}

static inline char* _append_f6(char *p, float f)
{
    if (!isfinite(f)) { *p++='0'; return p; }

    if (f < 0.0f) { *p++='-'; f = -f; }

    int32_t ip = (int32_t)f;
    float frac_f = f - (float)ip;
    uint32_t frac = (uint32_t)(frac_f * 1000000.0f + 0.5f); // 6 decimals with rounding

    if (frac >= 1000000U) { frac = 0U; ip += 1; }

    p = _append_u32(p, (uint32_t)ip);
    *p++ = '.';

    // leading zeros for 6-digit frac
    uint32_t div = 100000U;
    for (int i = 0; i < 6; i++) {
        uint32_t d = frac / div;
        *p++ = (char)('0' + d);
        frac -= d * div;
        div /= 10U;
    }
    return p;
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_LPTIM1_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_USART1_UART_Init();
  MX_CORDIC_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  /* 3. QMC5883 Init */
  QMC5883P_Init();

  /* 4. OLED Init */
  u8g2_Setup_sh1106_128x64_noname_f(&u8g2, U8G2_R0, u8x8_byte_stm32_hw_spi, u8x8_gpio_and_delay_stm32);
  u8g2_InitDisplay(&u8g2);
  u8g2_SetPowerSave(&u8g2, 0);
  u8g2_ClearBuffer(&u8g2);
  u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
  u8g2_DrawStr(&u8g2, 0, 10, "Booting...");
  u8g2_SendBuffer(&u8g2);


  /* --- BMI160 Init --- */
    g_bmi160.id=0; g_bmi160.intf=BMI160_SPI_INTF; g_bmi160.read=BMI160_SPI_Read;
    g_bmi160.write=BMI160_SPI_Write; g_bmi160.delay_ms=BMI160_Delay;

    if(bmi160_init(&g_bmi160) == BMI160_OK) {
        g_bmi160.accel_cfg.odr = BMI160_ACCEL_ODR_1600HZ;
        g_bmi160.accel_cfg.range = BMI160_ACCEL_RANGE_4G;
        g_bmi160.accel_cfg.bw = BMI160_ACCEL_BW_NORMAL_AVG4;
        g_bmi160.gyro_cfg.odr = BMI160_GYRO_ODR_1600HZ;
        g_bmi160.gyro_cfg.range = BMI160_GYRO_RANGE_2000_DPS;
        g_bmi160.gyro_cfg.bw = BMI160_GYRO_BW_NORMAL_MODE;
        if(bmi160_set_sens_conf(&g_bmi160) == BMI160_OK) {
            printf("BMI160 OK\r\n");
        } else {
            printf("BMI160 Config Failed\r\n");
        }
    } else {
        printf("BMI160 Init Failed\r\n");
    }

    /* --- 1. BMP388 Init (Bosch API) --- */
      g_bmp388.intf = BMP3_SPI_INTF;
      g_bmp388.read = bmp3_interface_spi_read;
      g_bmp388.write = bmp3_interface_spi_write;
      g_bmp388.delay_us = bmp3_interface_delay_us;
      g_bmp388.intf_ptr = &hspi2; // Not used in glue, we use global hspi2

      int8_t rslt = bmp3_init(&g_bmp388);

      if(rslt == BMP3_OK) {
          struct bmp3_settings settings = {0};

          // Select settings to configure
          settings.press_en = BMP3_ENABLE;
          settings.temp_en = BMP3_ENABLE;
          settings.odr_filter.press_os = BMP3_OVERSAMPLING_4X;
          settings.odr_filter.temp_os = BMP3_OVERSAMPLING_2X;
          settings.odr_filter.odr = BMP3_ODR_50_HZ;
          settings.odr_filter.iir_filter = BMP3_IIR_FILTER_COEFF_3;

          uint16_t settings_sel = BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_EN | BMP3_SEL_PRESS_OS | BMP3_SEL_TEMP_OS | BMP3_SEL_ODR | BMP3_SEL_IIR_FILTER;

          rslt = bmp3_set_sensor_settings(settings_sel, &settings, &g_bmp388);

          if (rslt == BMP3_OK) {
              // Set Power Mode to Normal
              settings.op_mode = BMP3_MODE_NORMAL;
              rslt = bmp3_set_op_mode(&settings, &g_bmp388);
              if(rslt == BMP3_OK) printf("BMP388 OK\r\n");
              else printf("BMP388 Mode Fail: %d\r\n", rslt);
          } else {
              printf("BMP388 Conf Fail: %d\r\n", rslt);
          }
      } else {
          printf("BMP388 Init Fail: %d\r\n", rslt);
      }

      UKF_Init(&g_ukf);
      LPF_Init(&lpf_ax, 40.0f, DT); LPF_Init(&lpf_ay, 40.0f, DT); LPF_Init(&lpf_az, 40.0f, DT);
      LPF_Init(&lpf_gx, 80.0f, DT); LPF_Init(&lpf_gy, 80.0f, DT); LPF_Init(&lpf_gz, 80.0f, DT);


  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of mtx_state */
  mtx_stateHandle = osMutexNew(&mtx_state_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of sem_heartbeat */
  sem_heartbeatHandle = osSemaphoreNew(1, 0, &sem_heartbeat_attributes);

  /* creation of sem_imu_ready */
  sem_imu_readyHandle = osSemaphoreNew(1, 0, &sem_imu_ready_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of FilterTask */
  FilterTaskHandle = osThreadNew(StartFilterTask, NULL, &FilterTask_attributes);

  /* creation of CommTask */
  CommTaskHandle = osThreadNew(StartCommTask, NULL, &CommTask_attributes);

  /* creation of GUITask */
  GUITaskHandle = osThreadNew(StartGUITask, NULL, &GUITask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  HAL_LPTIM_Counter_Start_IT(&hlptim1, 328);
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 44;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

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
  hi2c1.Init.Timing = 0x60404E72;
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
  * @brief LPTIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPTIM1_Init(void)
{

  /* USER CODE BEGIN LPTIM1_Init 0 */

  /* USER CODE END LPTIM1_Init 0 */

  /* USER CODE BEGIN LPTIM1_Init 1 */

  /* USER CODE END LPTIM1_Init 1 */
  hlptim1.Instance = LPTIM1;
  hlptim1.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
  hlptim1.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV1;
  hlptim1.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
  hlptim1.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
  hlptim1.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
  hlptim1.Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
  hlptim1.Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
  hlptim1.Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;
  if (HAL_LPTIM_Init(&hlptim1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPTIM1_Init 2 */

  /* USER CODE END LPTIM1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 0x0;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi2.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi2.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi2.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi2.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi2.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi2.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi2.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES_TXONLY;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 0x0;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi3.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi3.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi3.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi3.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi3.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi3.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi3.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi3.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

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
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BMP388_CS_GPIO_Port, BMP388_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, OLED_CS_Pin|OLED_DC_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OLED_RES_GPIO_Port, OLED_RES_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : BMP388_CS_Pin */
  GPIO_InitStruct.Pin = BMP388_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(BMP388_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BMI160_CS_Pin */
  GPIO_InitStruct.Pin = BMI160_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(BMI160_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : OLED_CS_Pin OLED_DC_Pin OLED_RES_Pin */
  GPIO_InitStruct.Pin = OLED_CS_Pin|OLED_DC_Pin|OLED_RES_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* -------------------------------------------------------------------------- */
/* SMALL MATH HELPERS                                                         */
/* -------------------------------------------------------------------------- */
static inline void normalize3(float *x, float *y, float *z)
{
    float n = sqrtf((*x)*(*x) + (*y)*(*y) + (*z)*(*z));
    if (n > 1e-9f) {
        float inv = 1.0f / n;
        *x *= inv; *y *= inv; *z *= inv;
    }
}

static inline void quat_normalize(float *q0, float *q1, float *q2, float *q3)
{
    float n = sqrtf((*q0)*(*q0) + (*q1)*(*q1) + (*q2)*(*q2) + (*q3)*(*q3));
    if (n > 1e-9f) {
        float inv = 1.0f / n;
        *q0 *= inv; *q1 *= inv; *q2 *= inv; *q3 *= inv;
    }
}

/* Quaternion assumed to represent rotation Body -> World (DCM = R(q)).
   This helper rotates a World-frame vector into Body-frame: v_b = R(q)^T * v_w. */
static inline void quat_rotate_world_to_body(float q0, float q1, float q2, float q3,
                                            float vx, float vy, float vz,
                                            float *ox, float *oy, float *oz)
{
    float xx = q1*q1, yy = q2*q2, zz = q3*q3;
    float xy = q1*q2, xz = q1*q3, yz = q2*q3;
    float wx = q0*q1, wy = q0*q2, wz = q0*q3;

    // R^T * v
    *ox = (1.0f - 2.0f*(yy + zz))*vx + 2.0f*(xy + wz)*vy + 2.0f*(xz - wy)*vz;
    *oy = 2.0f*(xy - wz)*vx + (1.0f - 2.0f*(xx + zz))*vy + 2.0f*(yz + wx)*vz;
    *oz = 2.0f*(xz + wy)*vx + 2.0f*(yz - wx)*vy + (1.0f - 2.0f*(xx + yy))*vz;
}

/* Body -> World: v_w = R(q) * v_b */
static inline void quat_rotate_body_to_world(float q0, float q1, float q2, float q3,
                                            float vx, float vy, float vz,
                                            float *ox, float *oy, float *oz)
{
    float xx = q1*q1, yy = q2*q2, zz = q3*q3;
    float xy = q1*q2, xz = q1*q3, yz = q2*q3;
    float wx = q0*q1, wy = q0*q2, wz = q0*q3;

    // R * v
    *ox = (1.0f - 2.0f*(yy + zz))*vx + 2.0f*(xy - wz)*vy + 2.0f*(xz + wy)*vz;
    *oy = 2.0f*(xy + wz)*vx + (1.0f - 2.0f*(xx + zz))*vy + 2.0f*(yz - wx)*vz;
    *oz = 2.0f*(xz - wy)*vx + 2.0f*(yz + wx)*vy + (1.0f - 2.0f*(xx + yy))*vz;
}

void UKF_Init(UKF_Handle_t *ukf) {
    memset(ukf, 0, sizeof(UKF_Handle_t));

    // Re-acquire magnetic reference after a reset
    g_mag_ref_inited = 0;
    // 1. Initialize State (Quaternion Identity)
    ukf->x.data[6] = 1.0f;

    // 2. Initialize P (Diagonal uncertainty)
    for(int i=0; i<STATE_DIM; i++) ukf->P.data[i][i] = 0.1f;

    // 3. Set Parameters (Wan & Van der Merwe) [cite: 1712, 1713]
    ukf->alpha = 0.1f;  // Small positive value (0.1 is safer than 0.001 for floats)
    ukf->beta  = 2.0f;  // Optimal for Gaussian
    ukf->kappa = 0.0f;

    // 4. Calculate Lambda and Weights
    ukf->lambda = (ukf->alpha * ukf->alpha) * (STATE_DIM + ukf->kappa) - STATE_DIM;
    float c = STATE_DIM + ukf->lambda;

    ukf->Wm[0] = ukf->lambda / c;
    // Critical Fix: Wc[0] must include Beta [cite: 1710]
    ukf->Wc[0] = ukf->Wm[0] + (1.0f - ukf->alpha*ukf->alpha + ukf->beta);

    for(int i=1; i<SIGMA_COUNT; i++) {
        ukf->Wm[i] = 1.0f / (2.0f * c);
        ukf->Wc[i] = ukf->Wm[i];
    }
}

void UKF_Predict(UKF_Handle_t *ukf, float dt, float gx, float gy, float gz) {
    // 1. STATIC Memory to prevent Stack Overflow
    static float L[STATE_DIM][STATE_DIM];
    float c = sqrtf(STATE_DIM + ukf->lambda);

    // 2. Cholesky Decomposition
    Cholesky(STATE_DIM, ukf->P.data, L);

    // 3. Generate Sigma Points
    for(int j=0; j<STATE_DIM; j++) ukf->X_sigma[j][0] = ukf->x.data[j];

    for(int i=0; i<STATE_DIM; i++) {
        for(int j=0; j<STATE_DIM; j++) {
            ukf->X_sigma[j][i+1]           = ukf->x.data[j] + c * L[j][i];
            ukf->X_sigma[j][i+1+STATE_DIM] = ukf->x.data[j] - c * L[j][i];
        }
    }

    // 4. PHYSICS PROPAGATION (The Missing Link)
    for(int i=0; i<SIGMA_COUNT; i++) {
        float *x = &ukf->X_sigma[0][i]; // Ptr to column

        // --- A. Position/Velocity Integration ---
        x[0] += x[3] * dt; // Px += Vx * dt
        x[1] += x[4] * dt;
        x[2] += x[5] * dt;

        // --- B. Quaternion Integration using Gyro Control Input ---
        float q0 = x[6], q1 = x[7], q2 = x[8], q3 = x[9];
        // Correct Gyro with estimated bias (indices 10,11,12)
        float wx = gx - x[10];
        float wy = gy - x[11];
        float wz = gz - x[12];

        // q_dot = 0.5 * q * omega
        float dq0 = 0.5f * (-q1*wx - q2*wy - q3*wz);
        float dq1 = 0.5f * ( q0*wx - q3*wy + q2*wz);
        float dq2 = 0.5f * ( q3*wx + q0*wy - q1*wz);
        float dq3 = 0.5f * (-q2*wx + q1*wy + q0*wz);

        x[6] += dq0 * dt; x[7] += dq1 * dt; x[8] += dq2 * dt; x[9] += dq3 * dt;

        // Normalize Sigma Point Quaternion to maintain validity
        float norm = sqrtf(x[6]*x[6] + x[7]*x[7] + x[8]*x[8] + x[9]*x[9]);
        if(norm > 1e-9f) {
            float inv = 1.0f/norm;
            x[6]*=inv; x[7]*=inv; x[8]*=inv; x[9]*=inv;
        }
    }

    // 5. Recombine Mean
    memset(ukf->x.data, 0, sizeof(Vector_t));
    for(int i=0; i<SIGMA_COUNT; i++) {
        for(int j=0; j<STATE_DIM; j++) {
            ukf->x.data[j] += ukf->Wm[i] * ukf->X_sigma[j][i];
        }
    }

    // 6. Normalize Mean Quaternion (Essential!)
    float q0 = ukf->x.data[6], q1 = ukf->x.data[7], q2 = ukf->x.data[8], q3 = ukf->x.data[9];
    float norm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if(norm > 1e-6f) {
        float inv = 1.0f / norm;
        ukf->x.data[6] *= inv; ukf->x.data[7] *= inv; ukf->x.data[8] *= inv; ukf->x.data[9] *= inv;
    }

    // 7. Recombine Covariance & Add Process Noise (Q)
    memset(ukf->P.data, 0, sizeof(Matrix_t));
    for(int i=0; i<SIGMA_COUNT; i++) {
        float diff[STATE_DIM];
        for(int j=0; j<STATE_DIM; j++) diff[j] = ukf->X_sigma[j][i] - ukf->x.data[j];

        for(int r=0; r<STATE_DIM; r++) {
            for(int c=0; c<=r; c++) {
                float val = ukf->Wc[i] * diff[r] * diff[c];
                ukf->P.data[r][c] += val;
                if(r != c) ukf->P.data[c][r] += val;
            }
        }
    }

    // --- TUNING: AGGRESSIVE PROCESS NOISE (Q) ---
    // Increase Quaternion noise to force filter to listen to sensors
    ukf->P.data[6][6] += 0.01f;
    ukf->P.data[7][7] += 0.01f;
    ukf->P.data[8][8] += 0.01f;
    ukf->P.data[9][9] += 0.01f;

    // Add small noise to others
    for(int i=0; i<6; i++) ukf->P.data[i][i] += 0.001f; // Pos/Vel
    for(int i=10; i<16; i++) ukf->P.data[i][i] += 1e-6f; // Biases
}
/* UKF_Update remains efficient using quaternion rotation without Trig */
void UKF_Update(UKF_Handle_t *ukf, SensorData_t *meas) {
    // 1. STATIC Memory to prevent Stack Overflow
    static float z_mean[MEAS_DIM];
    static float S[MEAS_DIM][MEAS_DIM];
    static float Pxz[STATE_DIM][MEAS_DIM];
    static float S_inv[MEAS_DIM][MEAS_DIM];
    static float K[STATE_DIM][MEAS_DIM];
    static float KS[STATE_DIM][MEAS_DIM];
    static float y[MEAS_DIM];
    static float z_actual[MEAS_DIM];

    memset(z_mean, 0, sizeof(z_mean));
    memset(S, 0, sizeof(S));
    memset(Pxz, 0, sizeof(Pxz));
    memset(K, 0, sizeof(K));
    memset(KS, 0, sizeof(KS));

    // 2. Predict Measurements
    for(int i=0; i<SIGMA_COUNT; i++) {
        float *x = &ukf->X_sigma[0][i];

        // --- Measurement Model H(x) ---
        // Gravity Vector in World Frame is [0, 0, G]
        // We need to rotate it by conjugate quaternion to Body Frame
        float q0=x[6], q1=x[7], q2=x[8], q3=x[9];

        // Expected Gravity (Normalized)
        float gx = 2.0f * (q1*q3 - q0*q2);
        float gy = 2.0f * (q0*q1 + q2*q3);
        float gz = 1.0f - 2.0f * (q1*q1 + q2*q2);

        // Z_accel = Linear_Accel + Gravity (Simplified: Z=Gravity)
        ukf->Z_sigma[0][i] = -gx * 9.81f; // Accel X
        ukf->Z_sigma[1][i] = -gy * 9.81f; // Accel Y
        ukf->Z_sigma[2][i] = -gz * 9.81f; // Accel Z

        // Magnetometer: predict unit magnetic field in body frame from a world reference vector.
// If reference not initialized yet, keep zeros (and the update will be effectively disabled via R inflation).
float mbx = 0.0f, mby = 0.0f, mbz = 0.0f;
if (g_mag_ref_inited) {
    quat_rotate_world_to_body(q0, q1, q2, q3,
                              g_mag_ref_w[0], g_mag_ref_w[1], g_mag_ref_w[2],
                              &mbx, &mby, &mbz);
    normalize3(&mbx, &mby, &mbz);
}
ukf->Z_sigma[3][i] = mbx;
ukf->Z_sigma[4][i] = mby;
ukf->Z_sigma[5][i] = mbz;

        // Altitude
        ukf->Z_sigma[6][i] = x[2]; // Pos Z

        for(int j=0; j<MEAS_DIM; j++) z_mean[j] += ukf->Wm[i] * ukf->Z_sigma[j][i];
    }

    // 3. Covariance & Cross-Covariance
    for(int i=0; i<SIGMA_COUNT; i++) {
        float z_diff[MEAS_DIM];
        float x_diff[STATE_DIM];

        for(int j=0; j<MEAS_DIM; j++) z_diff[j] = ukf->Z_sigma[j][i] - z_mean[j];
        for(int j=0; j<STATE_DIM; j++) x_diff[j] = ukf->X_sigma[j][i] - ukf->x.data[j];

        float w = ukf->Wc[i];
        for(int r=0; r<MEAS_DIM; r++) {
            for(int k=0; k<MEAS_DIM; k++) S[r][k] += w * z_diff[r] * z_diff[k];
        }
        for(int r=0; r<STATE_DIM; r++) {
            for(int k=0; k<MEAS_DIM; k++) Pxz[r][k] += w * x_diff[r] * z_diff[k];
        }
    }

    // 4. Add Measurement Noise (R)
// Accel noise (m/s^2)^2
for(int i=0; i<3; i++) S[i][i] += 0.64f;

// Magnetometer noise uses normalized vectors, so noise is dimensionless.
// If mag isn't fresh or reference not set, inflate R to effectively disable mag update this cycle.
float mag_R = (meas->mag_fresh && g_mag_ref_inited) ? 0.01f : 1e6f;
for(int i=3; i<6; i++) S[i][i] += mag_R;

// Barometer noise (m^2). If not fresh, disable it.
float baro_R = meas->baro_fresh ? 2.25f : 1e6f;
S[6][6] += baro_R;

    // 5. Kalman Gain
    Matrix_Invert(MEAS_DIM, S, S_inv);

    for(int r=0; r<STATE_DIM; r++) {
        for(int c=0; c<MEAS_DIM; c++) {
            for(int k=0; k<MEAS_DIM; k++) K[r][c] += Pxz[r][k] * S_inv[k][c];
        }
    }

    // 6. Update State
    z_actual[0]=meas->ax; z_actual[1]=meas->ay; z_actual[2]=meas->az;

// Magnetometer: use unit vector after hard-iron correction.
float mx = meas->mx - g_mag_bias[0];
float my = meas->my - g_mag_bias[1];
float mz = meas->mz - g_mag_bias[2];
normalize3(&mx, &my, &mz);
z_actual[3]=mx; z_actual[4]=my; z_actual[5]=mz;

z_actual[6]=meas->altitude;

    for(int i=0; i<MEAS_DIM; i++) y[i] = z_actual[i] - z_mean[i];

    for(int i=0; i<STATE_DIM; i++) {
        for(int j=0; j<MEAS_DIM; j++) ukf->x.data[i] += K[i][j] * y[j];
    }


    // Normalize quaternion after measurement update (critical for stability)
    {
        float q0 = ukf->x.data[6], q1 = ukf->x.data[7], q2 = ukf->x.data[8], q3 = ukf->x.data[9];
        quat_normalize(&q0, &q1, &q2, &q3);
        // Enforce unique hemisphere to avoid sign flips in streaming visualization
        if (q0 < 0.0f) { q0=-q0; q1=-q1; q2=-q2; q3=-q3; }
        ukf->x.data[6]=q0; ukf->x.data[7]=q1; ukf->x.data[8]=q2; ukf->x.data[9]=q3;
    }

    // 7. Update P (Force Symmetry)
    for(int r=0; r<STATE_DIM; r++) {
        for(int c=0; c<MEAS_DIM; c++) {
            for(int k=0; k<MEAS_DIM; k++) KS[r][c] += K[r][k] * S[k][c];
        }
    }
    for(int r=0; r<STATE_DIM; r++) {
        for(int c=0; c<STATE_DIM; c++) {
            float val = 0;
            for(int k=0; k<MEAS_DIM; k++) val += KS[r][k] * K[c][k];
            ukf->P.data[r][c] -= val;
        }
    }
    // Force P symmetry
    for(int r=0; r<STATE_DIM; r++) {
        for(int c=r+1; c<STATE_DIM; c++) {
            float avg = (ukf->P.data[r][c] + ukf->P.data[c][r]) * 0.5f;
            ukf->P.data[r][c] = avg; ukf->P.data[c][r] = avg;
        }
    }
}



 void Cholesky(int n, float A[n][n], float L[n][n]) {
     memset(L, 0, n * n * sizeof(float)); // Clear output
     for (int i = 0; i < n; i++) {
         for (int j = 0; j <= i; j++) {
             float sum = 0;
             for (int k = 0; k < j; k++) {
                 sum += L[i][k] * L[j][k];
             }

             if (i == j) {
                 float val = A[i][i] - sum;
                 // FIX: Numerical stability check
                 if (val <= 0.0f) val = 1e-9f;
                 L[i][j] = sqrtf(val);
             } else {
                 L[i][j] = (A[i][j] - sum) / L[j][j];
             }
         }
     }
 }

 void Matrix_Invert(int n, float A[n][n], float dst[n][n]) {
     float temp[n][2 * n];

     // Create Augmented Matrix [A | I]
     for (int i = 0; i < n; i++) {
         for (int j = 0; j < n; j++) temp[i][j] = A[i][j];
         for (int j = n; j < 2 * n; j++) temp[i][j] = (i == (j - n)) ? 1.0f : 0.0f;
     }

     // Gauss-Jordan Elimination
     for (int i = 0; i < n; i++) {
         float pivot = temp[i][i];
         if (fabsf(pivot) < 1e-9f) pivot = 1e-9f; // Prevent Div/0

         for (int j = 0; j < 2 * n; j++) temp[i][j] /= pivot;

         for (int k = 0; k < n; k++) {
             if (k != i) {
                 float factor = temp[k][i];
                 for (int j = 0; j < 2 * n; j++) temp[k][j] -= factor * temp[i][j];
             }
         }
     }

     // Extract Inverse
     for (int i = 0; i < n; i++) {
         for (int j = 0; j < n; j++) dst[i][j] = temp[i][j + n];
     }
 }

/* -------------------------------------------------------------------------- */
/* CORDIC DRIVERS                                                             */
/* -------------------------------------------------------------------------- */

/* Returns SIN(angle) using CORDIC. Input in Radians. */
 float Cordic_Sin(float angle) {
    int32_t in_q31, out_q31;
    // Scale: angle * (2^31 / PI)
    // 683565248.0f approx (2^31 / PI)
    in_q31 = (int32_t)(angle * 683565248.0f);

    // CORRECTED MACRO: CORDIC_FUNCTION_SINE
    hcordic.Instance->CSR = CORDIC_FUNCTION_SINE | CORDIC_PRECISION_6CYCLES | CORDIC_SCALE_0 |
                            CORDIC_NBWRITE_1 | CORDIC_NBREAD_1 | CORDIC_INSIZE_32BITS | CORDIC_OUTSIZE_32BITS;
    hcordic.Instance->WDATA = in_q31;
    out_q31 = hcordic.Instance->RDATA;
    return (float)out_q31 / 2147483648.0f;
}

/* Returns COS(angle) using CORDIC. */
 float Cordic_Cos(float angle) {
    int32_t in_q31, out_q31;
    in_q31 = (int32_t)(angle * 683565248.0f);

    // CORRECTED MACRO: CORDIC_FUNCTION_COSINE
    hcordic.Instance->CSR = CORDIC_FUNCTION_COSINE | CORDIC_PRECISION_6CYCLES | CORDIC_SCALE_0 |
                            CORDIC_NBWRITE_1 | CORDIC_NBREAD_1 | CORDIC_INSIZE_32BITS | CORDIC_OUTSIZE_32BITS;
    hcordic.Instance->WDATA = in_q31;
    out_q31 = hcordic.Instance->RDATA;
    return (float)out_q31 / 2147483648.0f;
}

/* Returns ATAN2(y, x) using CORDIC PHASE function. */
 float Cordic_Atan2(float y, float x) {
    // Phase operation: Input (x, y), Output (Phase, Modulus)

    // Scale down inputs to ensure they don't overflow q1.31 range if > 1.0
    float max_val = (fabsf(x) > fabsf(y)) ? fabsf(x) : fabsf(y);
    if(max_val > 0.99f) { x /= (max_val + 0.1f); y /= (max_val + 0.1f); }

    int32_t x_q31 = (int32_t)(x * 2147483648.0f);
    int32_t y_q31 = (int32_t)(y * 2147483648.0f);
    int32_t out_phase;

    // CORRECTED MACRO: CORDIC_FUNCTION_PHASE
    hcordic.Instance->CSR = CORDIC_FUNCTION_PHASE | CORDIC_PRECISION_6CYCLES | CORDIC_SCALE_0 |
                            CORDIC_NBWRITE_2 | CORDIC_NBREAD_1 | CORDIC_INSIZE_32BITS | CORDIC_OUTSIZE_32BITS;

    hcordic.Instance->WDATA = x_q31; // Primary Arg (x)
    hcordic.Instance->WDATA = y_q31; // Secondary Arg (y)
    out_phase = hcordic.Instance->RDATA; // Reads Phase

    // Output is scaled by PI. (i.e., 1.0 = PI, -1.0 = -PI)
    // Convert: out * PI / 2^31
    return ((float)out_phase / 2147483648.0f) * PI;
}

/* -------------------------------------------------------------------------- */
/* PERIPHERAL DRIVERS                                                         */
/* -------------------------------------------------------------------------- */

/* QMC5883P */
void QMC5883P_Init(void) {
    uint8_t cmd[2];
    // Reset
    cmd[0] = 0x0A; cmd[1] = 0x80;
    HAL_I2C_Master_Transmit(&hi2c1, QMC5883P_ADDR, cmd, 2, 100);
    HAL_Delay(10);
    // Config: OSR=512, RNG=8G, ODR=50Hz, Continuous
    cmd[0] = 0x09; cmd[1] = 0x1D;
    HAL_I2C_Master_Transmit(&hi2c1, QMC5883P_ADDR, cmd, 2, 100);
}

void QMC5883P_Read(float *mx, float *my, float *mz) {
    uint8_t reg = 0x00;
    uint8_t raw[6];
    if(HAL_I2C_Master_Transmit(&hi2c1, QMC5883P_ADDR, &reg, 1, 10) == HAL_OK) {
        HAL_I2C_Master_Receive(&hi2c1, QMC5883P_ADDR, raw, 6, 10);
        int16_t x = (int16_t)(raw[1]<<8 | raw[0]);
        int16_t y = (int16_t)(raw[3]<<8 | raw[2]);
        int16_t z = (int16_t)(raw[5]<<8 | raw[4]);
        *mx = (float)x / 3000.0f;
        *my = (float)y / 3000.0f;
        *mz = (float)z / 3000.0f;
    }
}


/* -------------------------------------------------------------------------- */
/* SENSOR GLUE CODES (FIXED)                                                  */
/* -------------------------------------------------------------------------- */

/* BMI160 Glue: Manually Handle Dummy Byte */
int8_t BMI160_SPI_Read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
    // Buffer: [RegAddr | 0x80] + [Data...]
    // NO DUMMY BYTE for BMI160
    uint8_t tx_buff[len + 1];
    uint8_t rx_buff[len + 1];

    // Safety check for stack overflow
    if (len > 64) return -1;

    memset(tx_buff, 0, len + 1);

    // Set Read Bit (Bit 7)
    tx_buff[0] = reg_addr | 0x80;

    HAL_GPIO_WritePin(BMI160_CS_GPIO, BMI160_CS_PIN, GPIO_PIN_RESET);

    // Single atomic transaction
    // Length = 1 (Command) + len (Data)
    if(HAL_SPI_TransmitReceive(&hspi1, tx_buff, rx_buff, len + 1, 100) != HAL_OK) {
        HAL_GPIO_WritePin(BMI160_CS_GPIO, BMI160_CS_PIN, GPIO_PIN_SET);
        return -1;
    }

    HAL_GPIO_WritePin(BMI160_CS_GPIO, BMI160_CS_PIN, GPIO_PIN_SET);

    // Copy data starting from index 1 (Index 0 is the garbage received during Command)
    memcpy(data, &rx_buff[1], len);

    return 0;
}

int8_t BMI160_SPI_Write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
    HAL_GPIO_WritePin(BMI160_CS_GPIO, BMI160_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, &reg_addr, 1, 10);
    HAL_SPI_Transmit(&hspi1, data, len, 10);
    HAL_GPIO_WritePin(BMI160_CS_GPIO, BMI160_CS_PIN, GPIO_PIN_SET);
    return 0;
}
void BMI160_Delay(uint32_t period) { HAL_Delay(period); }

BMP3_INTF_RET_TYPE bmp3_interface_spi_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr) {
    /* FIXED LOGIC:
       The Bosch API requests 'len' bytes.
       However, the BMP388 hardware ALWAYS sends a Dummy Byte first.
       The Bosch API *automatically* handles this by requesting 'len + dummy_byte'
       (usually len + 1) in its higher-level functions if we configure it correctly.

       BUT, for safety and direct control:
       We assume the API requests exactly 'len' bytes of DATA.
       So we must read 'len + 1' bytes from SPI, and discard the first one.

       Wait! Bosch API logic:
       If dev->intf == SPI, the API sets dev->dummy_byte = 1.
       Then it calls read(..., len + dev->dummy_byte).
       So if we want 1 byte of data, API asks for 2.
       The hardware sends [Dummy, Data].
       So we should simply read ALL bytes requested by the API directly into the buffer.
       The API will then ignore buf[0] (dummy) and use buf[1] (data).
    */

    uint8_t tx_byte = reg_addr | 0x80;

    HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_RESET);

    // 1. Send Register Address
    if(HAL_SPI_Transmit(&hspi2, &tx_byte, 1, 100) != HAL_OK) {
        HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_SET);
        return BMP3_E_COMM_FAIL;
    }

    // 2. Read 'len' bytes directly.
    // The hardware sends Dummy byte first, then Data.
    // The Bosch API expects this structure in the buffer if dummy_byte=1.
    if(HAL_SPI_Receive(&hspi2, reg_data, len, 100) != HAL_OK) {
        HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_SET);
        return BMP3_E_COMM_FAIL;
    }

    HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_SET);
    return BMP3_INTF_RET_SUCCESS;
}

BMP3_INTF_RET_TYPE bmp3_interface_spi_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr) {
    uint8_t tx_byte = reg_addr & 0x7F; // Bit 7 = 0 for Write

    HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_RESET);

    // Send Register Address
    if(HAL_SPI_Transmit(&hspi2, &tx_byte, 1, 100) != HAL_OK) {
        HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_SET);
        return BMP3_E_COMM_FAIL;
    }

    // Send Data
    if(HAL_SPI_Transmit(&hspi2, (uint8_t*)reg_data, len, 100) != HAL_OK) {
        HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_SET);
        return BMP3_E_COMM_FAIL;
    }

    HAL_GPIO_WritePin(BMP388_CS_GPIO, BMP388_CS_PIN, GPIO_PIN_SET);
    return BMP3_INTF_RET_SUCCESS;
}

void bmp3_interface_delay_us(uint32_t period, void *intf_ptr) {
    // Basic microseconds delay loop or HAL_Delay(1) if period > 1000
    if (period < 1000) {
        // Approximate spin loop for 550MHz core.
        // 1us approx 550 cycles? Safe to over-delay.
        volatile uint32_t count = period * 100;
        while(count--);
    } else {
        HAL_Delay(period / 1000);
    }
}

/* Math Helpers */
void LPF_Init(LPF_State_t *lpf, float cutoff_freq, float dt) {
    float rc = 1.0f / (6.2831853f * cutoff_freq);
    lpf->alpha = dt / (rc + dt); lpf->prev_out = 0.0f;
}
float LPF_Apply(LPF_State_t *lpf, float input) {
    float out = lpf->prev_out + lpf->alpha * (input - lpf->prev_out);
    lpf->prev_out = out; return out;
}
float PressureToAltitude(float pressure_pa) {
    return 44330.0f * (1.0f - powf((pressure_pa / 101325.0f), 0.1903f));
}

uint8_t u8x8_byte_stm32_hw_spi(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
  switch (msg) {
    case U8X8_MSG_BYTE_SEND:
      // Send data via SPI3
      HAL_SPI_Transmit(&hspi3, (uint8_t *) arg_ptr, arg_int, 1000);
      break;
    case U8X8_MSG_BYTE_INIT:
      // SPI3 already initialized by HAL
      break;
    case U8X8_MSG_BYTE_SET_DC:
      HAL_GPIO_WritePin(OLED_DC_GPIO, OLED_DC_PIN, (arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET));
      break;
    case U8X8_MSG_BYTE_START_TRANSFER:
      // No CS to lower
      break;
    case U8X8_MSG_BYTE_END_TRANSFER:
      // No CS to raise
      break;
    default:
      return 0;
  }
  return 1;
}

uint8_t u8x8_gpio_and_delay_stm32(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
  switch (msg) {
    case U8X8_MSG_GPIO_AND_DELAY_INIT:
      // GPIOs inited by MX
      break;
    case U8X8_MSG_DELAY_MILLI:
      HAL_Delay(arg_int);
      break;
    case U8X8_MSG_DELAY_10MICRO:
      for(volatile int i=0; i< (arg_int * 200); i++);
      break;
    case U8X8_MSG_GPIO_DC:
      HAL_GPIO_WritePin(OLED_DC_GPIO, OLED_DC_PIN, (arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET));
      break;
    case U8X8_MSG_GPIO_RESET:
      HAL_GPIO_WritePin(OLED_RES_GPIO, OLED_RES_PIN, (arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET));
      break;
    case U8X8_MSG_GPIO_CS:
      // No CS pin to control, ignore this message
      break;
    default:
      return 0;
  }
  return 1;
}

void HAL_LPTIM_AutoReloadMatchCallback(LPTIM_HandleTypeDef *hlptim)
{
    if (hlptim->Instance == LPTIM1) {
        osSemaphoreRelease(sem_heartbeatHandle);
    }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  uint8_t mag_div = 0;
  uint8_t baro_div = 0;
  uint8_t bmi_data[12]; // Buffer for Accel+Gyro
  const float kPI = 3.14159265f;
  const float kGravity = 9.80665f;
  /* Infinite loop */
  for(;;)
  {
    // 1. Wait for 1ms Heartbeat (from LPTIM ISR)
    osSemaphoreAcquire(sem_heartbeatHandle, osWaitForever);

    // 2. Fast Read: BMI160 (SPI1)
    // Read 12 bytes starting from Register 0x0C (GYR_X_L)
    BMI160_SPI_Read(0, 0x0C, bmi_data, 12);

    int16_t gx_raw = (int16_t)(bmi_data[1] << 8 | bmi_data[0]);
    int16_t gy_raw = (int16_t)(bmi_data[3] << 8 | bmi_data[2]);
    int16_t gz_raw = (int16_t)(bmi_data[5] << 8 | bmi_data[4]);
    int16_t ax_raw = (int16_t)(bmi_data[7] << 8 | bmi_data[6]);
    int16_t ay_raw = (int16_t)(bmi_data[9] << 8 | bmi_data[8]);
    int16_t az_raw = (int16_t)(bmi_data[11] << 8 | bmi_data[10]);

    // Conversion Factors
    float kGyr = (2000.0f / 32768.0f) * (kPI / 180.0f);
    float kAcc = (4.0f / 32768.0f) * kGravity;

    // 3. Update Global Data (Protected)
    osMutexAcquire(mtx_stateHandle, osWaitForever);


    // Mark slow sensors as stale by default; set to 1 only when updated this cycle
    g_sensorData.mag_fresh = 0;
    g_sensorData.baro_fresh = 0;
    g_sensorData.gx = LPF_Apply(&lpf_gx, gx_raw * kGyr);
    g_sensorData.gy = LPF_Apply(&lpf_gy, gy_raw * kGyr);
    g_sensorData.gz = LPF_Apply(&lpf_gz, gz_raw * kGyr);
    g_sensorData.ax = LPF_Apply(&lpf_ax, ax_raw * kAcc);
    g_sensorData.ay = LPF_Apply(&lpf_ay, ay_raw * kAcc);
    g_sensorData.az = LPF_Apply(&lpf_az, az_raw * kAcc);

    // 4. Slow Read: Magnetometer (50Hz -> Every 20 ticks)
    if(++mag_div >= 20) {
        float mx, my, mz;
        QMC5883P_Read(&mx, &my, &mz);
        g_sensorData.mx = mx;
        g_sensorData.my = my;
        g_sensorData.mz = mz;
        g_sensorData.mag_fresh = 1;
        mag_div = 0;
    }

    // 5. Slow Read: Barometer (50Hz -> Every 20 ticks)
    if(++baro_div >= 20) {
        struct bmp3_data data = {0};
        // Using global hspi2 inside the wrapper
        bmp3_get_sensor_data(BMP3_PRESS, &data, &g_bmp388);
        g_sensorData.altitude = PressureToAltitude(data.pressure);
        g_sensorData.baro_fresh = 1;
        baro_div = 0;
    }

    osMutexRelease(mtx_stateHandle);

    // 6. Signal Filter Task to run
    osSemaphoreRelease(sem_imu_readyHandle);
  }
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartFilterTask */
/**
* @brief Function implementing the FilterTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFilterTask */
void StartFilterTask(void *argument)
{
  /* USER CODE BEGIN StartFilterTask */
	SensorData_t local_meas;
	  const float kDT = DT; // 1 kHz (driven by 1 ms heartbeat)

  /* Infinite loop */
  for(;;)
  {
    // Wait for Semaphore from LPTIM/SensorTask
	    osSemaphoreAcquire(sem_imu_readyHandle, osWaitForever);

	    // Get Data
	    if(osMutexAcquire(mtx_stateHandle, 100) == osOK) {
	        local_meas = g_sensorData;
	        osMutexRelease(mtx_stateHandle);
	    }

	    // Safety: Reset if NaN detected
	    if(isnan(g_ukf.x.data[0]) || isnan(g_ukf.x.data[6])) {
	        UKF_Init(&g_ukf);
	    }

	    // Protect Filter Step
	    if(osMutexAcquire(mtx_stateHandle, 100) == osOK) {
	        // PASS GYRO AS CONTROL INPUT
	        UKF_Predict(&g_ukf, kDT, local_meas.gx, local_meas.gy, local_meas.gz);

	        // MEASUREMENT UPDATE

// Initialize world-frame magnetic reference when we see the first fresh mag sample.
// This makes the mag measurement model physically meaningful: m_body ~= R(q)^T * m_world.
if (!g_mag_ref_inited && local_meas.mag_fresh) {
    float mbx = local_meas.mx - g_mag_bias[0];
    float mby = local_meas.my - g_mag_bias[1];
    float mbz = local_meas.mz - g_mag_bias[2];
    normalize3(&mbx, &mby, &mbz);

    float q0 = g_ukf.x.data[6], q1 = g_ukf.x.data[7], q2 = g_ukf.x.data[8], q3 = g_ukf.x.data[9];
    quat_normalize(&q0, &q1, &q2, &q3);

    float mwx, mwy, mwz;
    quat_rotate_body_to_world(q0, q1, q2, q3, mbx, mby, mbz, &mwx, &mwy, &mwz);
    normalize3(&mwx, &mwy, &mwz);

    g_mag_ref_w[0] = mwx; g_mag_ref_w[1] = mwy; g_mag_ref_w[2] = mwz;
    g_mag_ref_inited = 1;
}
            UKF_Update(&g_ukf, &local_meas);

	        osMutexRelease(mtx_stateHandle);
	    }
  }
  /* USER CODE END StartFilterTask */
}

/* USER CODE BEGIN Header_StartCommTask */
/**
* @brief Function implementing the CommTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCommTask */
void StartCommTask(void *argument)
{
  /* USER CODE BEGIN StartCommTask */

  // Python BLE visualizer expects ASCII telemetry via the ESP32S3 NUS bridge:
  //   "Q:w,x,y,z,alt"
  // The BLE stack may fragment the line; Python reassembles using ''.
  char line[128];

  for (;;)
  {
    osDelay(20); // ~50 Hz

    float w, x, y, z, alt;

    // Keep mutex hold time very short: just copy out latest values.
    if (osMutexAcquire(mtx_stateHandle, 2) == osOK)
    {
      w   = g_ukf.x.data[6];
      x   = g_ukf.x.data[7];
      y   = g_ukf.x.data[8];
      z   = g_ukf.x.data[9];
      alt = g_sensorData.altitude;
      osMutexRelease(mtx_stateHandle);
    }
    else
    {
      continue;
    }

    // Format ASCII without relying on printf float support.
    char *p = line;
    *p++ = 'Q'; *p++ = ':';
    p = _append_f6(p, w);   *p++ = ',';
    p = _append_f6(p, x);   *p++ = ',';
    p = _append_f6(p, y);   *p++ = ',';
    p = _append_f6(p, z);   *p++ = ',';
    p = _append_f6(p, alt); *p++ = ',';

    const uint16_t len = (uint16_t)(p - line);
    HAL_UART_Transmit(&huart1, (uint8_t*)line, len, 20);
  }

  /* USER CODE END StartCommTask */
}

/* USER CODE BEGIN Header_StartGUITask */
/**
* @brief Function implementing the GUITask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGUITask */
void StartGUITask(void *argument)
{
  /* USER CODE BEGIN StartGUITask */
  char buf[32];
  float q0, q1, q2, q3, alt;
  const float kRadToDeg = 57.2957795f;

  /* Infinite loop */
  for(;;)
  {
    // Run at ~15Hz (66ms)
    osDelay(66);

    // 1. Get State
    if (osMutexAcquire(mtx_stateHandle, 10) == osOK) {
        q0 = g_ukf.x.data[6];
        q1 = g_ukf.x.data[7];
        q2 = g_ukf.x.data[8];
        q3 = g_ukf.x.data[9];
        alt = g_sensorData.altitude;
        osMutexRelease(mtx_stateHandle);
    } else {
        continue;
    }

    // 2. Convert to Euler (Approximation for Display)
    float roll  = atan2f(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * kRadToDeg;
    float pitch = asinf(2.0f*(q0*q2 - q3*q1)) * RAD_TO_DEG;
    float yaw   = atan2f(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * kRadToDeg;

    // 3. Draw to OLED
    u8g2_ClearBuffer(&u8g2);

    sprintf(buf, "R: %6.2f", roll);
    u8g2_DrawStr(&u8g2, 0, 10, buf);

    sprintf(buf, "P: %6.2f", pitch);
    u8g2_DrawStr(&u8g2, 0, 24, buf);

    sprintf(buf, "Y: %6.2f", yaw);
    u8g2_DrawStr(&u8g2, 0, 38, buf);

    sprintf(buf, "Alt: %5.1f m", alt);
    u8g2_DrawStr(&u8g2, 0, 52, buf);

    u8g2_SendBuffer(&u8g2);
  }
  /* USER CODE END StartGUITask */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_64KB;
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress = 0x08000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_1MB;
  MPU_InitStruct.AccessPermission = MPU_REGION_PRIV_RO_URO;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER2;
  MPU_InitStruct.BaseAddress = 0x20000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_128KB;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER3;
  MPU_InitStruct.BaseAddress = 0x24000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_512KB;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER4;
  MPU_InitStruct.BaseAddress = 0x30000000;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER6;
  MPU_InitStruct.BaseAddress = 0x40000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_512MB;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER7;
  MPU_InitStruct.BaseAddress = 0x00000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_32B;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
